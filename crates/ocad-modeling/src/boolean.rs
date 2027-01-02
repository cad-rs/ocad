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

use std::collections::{BTreeMap, BTreeSet};

use nalgebra::{Point3, Vector3};
use ocad_brep::{Body, Curve3, EdgeGeometry, Surface};
use ocad_build::BodyBuilder;
use ocad_geom::{Curve2, ParamCurve2};
use ocad_geomalgo::SectionCurve;
use ocad_kernel::fast_path::{self, PathId};
use ocad_math::Tolerances;
use ocad_topo::{EdgeUse, FaceId, Loop, Sense, SolidId, VertexId};
use ocad_topoalgo::{ClassifyCache, PointClass, classify_point_in_body};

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
pub(crate) struct Side(pub(crate) u8);

impl Side {
    /// The first operand.
    pub(crate) const A: Side = Side(0);
    /// The second operand.
    pub(crate) const B: Side = Side(1);

    /// The other operand of a pair.
    fn other(self) -> Side {
        match self {
            Side::A => Side::B,
            _ => Side::A,
        }
    }

    fn body<'a>(self, a: &'a Body, b: &'a Body) -> &'a Body {
        match self {
            Side::A => a,
            _ => b,
        }
    }
}

// ---------------------------------------------------------------------------
// Stage 0: the no-intersection dispatch. Operands whose boundaries cross
// nowhere need no section work: a positive bounding gap proves them apart,
// a nesting box plus agreeing probes on both sides proves the containment.
// The dispatch serves only what is proved or doubly witnessed; anything
// less falls through to the section pipeline below untouched — a refused
// reading never becomes a guessed result.
// ---------------------------------------------------------------------------

/// How two operands lie when their boundaries cross nowhere.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Relation {
    /// The interiors are disjoint.
    Apart,
    /// A lies inside B.
    AInB,
    /// B lies inside A.
    BInA,
}

/// Probe verdicts of one operand's boundary points against the other.
#[derive(Debug, Default, Clone, Copy)]
struct ProbeTally {
    inside: usize,
    outside: usize,
    boundary: usize,
}

/// Stage 0: settle the operation from the operands' spatial relation, or
/// leave the whole pipeline to the section stages (`Ok(None)`).
fn relation_dispatch(
    op: BoolOp,
    a: &Body,
    b: &Body,
    t: &Tolerances,
) -> Result<Option<Body>, BoolError> {
    // The dispatch's arms address whole bodies (clone, merge); a multi-solid
    // operand is outside the single-body contract.
    if a.topo().len_solids() != 1 || b.topo().len_solids() != 1 {
        return Ok(None);
    }
    let (Some(bounds_a), Some(bounds_b)) = (operand_bounds(a), operand_bounds(b)) else {
        return Ok(None);
    };
    // A positive gap on some axis is a proof: the operands are apart, the
    // operation serves from the relation table directly.
    if aabbs_clear_gap(bounds_a, bounds_b, t.linear) {
        crate::trace!("relation", "bbox gap proves the operands apart");
        return serve_relation(op, Relation::Apart, a, b, t);
    }
    // A nesting box is the cheap containment gate; the probes decide, and
    // a probe reading that contradicts the nesting refuses the dispatch.
    let nest_a_in_b = aabb_encloses(bounds_a, bounds_b, t.linear);
    let nest_b_in_a = aabb_encloses(bounds_b, bounds_a, t.linear);
    if !(nest_a_in_b || nest_b_in_a) {
        return Ok(None);
    }
    let Some(rel) = probe_relation(a, b, t) else {
        return Ok(None);
    };
    let consistent = match rel {
        Relation::Apart => false,
        Relation::AInB => nest_a_in_b,
        Relation::BInA => nest_b_in_a,
    };
    if !consistent {
        crate::trace!(
            "relation",
            "probe reading {rel:?} contradicts the nesting; refusing"
        );
        return Ok(None);
    }
    crate::trace!("relation", "probes settle the operands {rel:?}");
    serve_relation(op, rel, a, b, t)
}

/// The relation table for a settled relation. An empty result is a legal
/// outcome here (the reference's no-intersection arms serve it directly);
/// the pipeline's empty-result rejection governs rebuilt shells only.
fn serve_relation(
    op: BoolOp,
    rel: Relation,
    a: &Body,
    b: &Body,
    t: &Tolerances,
) -> Result<Option<Body>, BoolError> {
    let body = match (op, rel) {
        (BoolOp::Cut, Relation::Apart) => a.clone(),
        (BoolOp::Fuse, Relation::Apart) => merged_disjoint(a, b)?,
        (BoolOp::Common, Relation::Apart) => Body::new(),
        (BoolOp::Cut, Relation::AInB) => Body::new(),
        (BoolOp::Fuse, Relation::AInB) => b.clone(),
        (BoolOp::Common, Relation::AInB) => a.clone(),
        // The tool lies fully inside A: the cut is A with the tool's skin
        // mirrored into it as the cavity wall — no section work exists,
        // the reference's contained-cut construction.
        (BoolOp::Cut, Relation::BInA) => contained_cut_hollow(a, b)?,
        (BoolOp::Fuse, Relation::BInA) => a.clone(),
        (BoolOp::Common, Relation::BInA) => b.clone(),
    };
    // Non-empty fast-path results are exact copies or closed merges; the
    // closure caliber still runs as the honest guard.
    if body.solid_faces(SolidId(0)).is_ok() {
        validate(&body, t, false)?;
    }
    Ok(Some(body))
}

/// The body's exact bounding box over the plane/cylinder operand family:
/// line edges bound by their samples, circle edges by the full arc's
/// extent box. Any other curve or a wireless face refuses the dispatch
/// (`None`) — the box is the proof's premise, so it may not over-cut.
fn operand_bounds(body: &Body) -> Option<(Point3<f64>, Point3<f64>)> {
    let mut bounds: Option<(Point3<f64>, Point3<f64>)> = None;
    for face in faces_of(body) {
        let loops = body.topo().face_loops(face)?;
        if loops.is_empty() {
            return None;
        }
        for uses in loops {
            for use_ in &uses.uses {
                let geometry = body.edge(use_.edge).ok()?;
                let face_bounds = edge_geometry_bounds(&geometry.curve)?;
                bounds = Some(match bounds {
                    Some((min, max)) => (min.inf(&face_bounds.0), max.sup(&face_bounds.1)),
                    None => face_bounds,
                });
            }
        }
    }
    bounds
}

/// Bounds of one edge's carried geometry: a line by its endpoint samples,
/// a circle by the full arc's extent (an over-approximation of a partial
/// arc, which keeps the containment gate conservative). Any other curve
/// kind refuses.
fn edge_geometry_bounds(curve: &Curve3) -> Option<(Point3<f64>, Point3<f64>)> {
    match curve {
        Curve3::Line(l) => {
            let (a, b) = (l.point(0.0), l.point(1.0));
            Some((a.inf(&b), a.sup(&b)))
        }
        Curve3::Circle(c) => {
            let center = c.center();
            // |cos u * u_dir + sin u * v_dir| peaks at sqrt(ux^2 + vx^2)
            // per axis, so the extent is exact for any axis.
            let extent = |axis: &Vector3<f64>| {
                let ux = c.x_dir().dot(axis);
                let vx = c.y_dir().dot(axis);
                (ux * ux + vx * vx).sqrt() * c.radius()
            };
            let (dx, dy, dz) = (
                extent(&Vector3::new(1.0, 0.0, 0.0)),
                extent(&Vector3::new(0.0, 1.0, 0.0)),
                extent(&Vector3::new(0.0, 0.0, 1.0)),
            );
            Some((
                Point3::new(center.x - dx, center.y - dy, center.z - dz),
                Point3::new(center.x + dx, center.y + dy, center.z + dz),
            ))
        }
        _ => None,
    }
}

/// Whether two boxes clear by more than `margin` on some axis — a real
/// positive gap, not a touch.
fn aabbs_clear_gap(
    a: (Point3<f64>, Point3<f64>),
    b: (Point3<f64>, Point3<f64>),
    margin: f64,
) -> bool {
    b.0.x - a.1.x > margin
        || a.0.x - b.1.x > margin
        || b.0.y - a.1.y > margin
        || a.0.y - b.1.y > margin
        || b.0.z - a.1.z > margin
        || a.0.z - b.1.z > margin
}

/// Whether `inner`'s box sits inside `outer`'s within `margin` on every
/// axis.
fn aabb_encloses(
    inner: (Point3<f64>, Point3<f64>),
    outer: (Point3<f64>, Point3<f64>),
    margin: f64,
) -> bool {
    inner.0.x >= outer.0.x - margin
        && inner.0.y >= outer.0.y - margin
        && inner.0.z >= outer.0.z - margin
        && inner.1.x <= outer.1.x + margin
        && inner.1.y <= outer.1.y + margin
        && inner.1.z <= outer.1.z + margin
}

/// The containment probes of one body: face-interior points first (the
/// window centers that actually land on the body's own boundary — a
/// center off the trim is not a boundary point and is skipped), then the
/// vertices. The reference's ordering: the seam and vertex samples are
/// the likeliest to sit on a touch, so the interior witnesses answer
/// first.
fn probe_points(body: &Body, t: &Tolerances) -> Option<Vec<Point3<f64>>> {
    let mut probes = Vec::new();
    for face in faces_of(body) {
        let Some(win) = face_uv_window(body, face, t) else {
            continue;
        };
        let geometry = body.face(face).ok()?;
        let Ok(point) = ocad_topoalgo::uv_to_surface_point(
            &geometry.surface,
            (win.0 + win.1) / 2.0,
            (win.2 + win.3) / 2.0,
        ) else {
            continue;
        };
        // A probe is a boundary point of its own body; a window center
        // that landed off the trim is not one and says nothing.
        let mut cache = ClassifyCache::new();
        if matches!(
            classify_point_in_body(body, point, t, &mut cache),
            Ok(PointClass::OnBoundary)
        ) {
            probes.push(point);
        }
    }
    for vertex in vertices_of(body) {
        probes.push(vertex_point(body, vertex).ok()?);
    }
    Some(probes)
}

/// Classify one body's probes against the other. A classification failure
/// (unsupported face kind, exhausted rays) refuses the dispatch.
fn probe_tally(probes: &[Point3<f64>], other: &Body, t: &Tolerances) -> Option<ProbeTally> {
    // The probe budget keeps a wide body from flooding the classifier;
    // the suite operands settle within a handful.
    let mut tally = ProbeTally::default();
    let mut cache = ClassifyCache::new();
    for &p in probes.iter().take(48) {
        match classify_point_in_body(other, p, t, &mut cache) {
            Ok(PointClass::Inside) => tally.inside += 1,
            Ok(PointClass::Outside) => tally.outside += 1,
            Ok(PointClass::OnBoundary) => tally.boundary += 1,
            Err(_) => return None,
        }
    }
    Some(tally)
}

/// The relation the probes decide: one side's witnesses strictly inside
/// the other with none outside, and the reverse witnesses strictly
/// outside with none inside. Any boundary probe means the boundaries
/// meet — contact belongs to the section pipeline, not this dispatch.
/// Disagreement or no decisive probes refuse (return `None`) rather than
/// guess.
fn probe_relation(a: &Body, b: &Body, t: &Tolerances) -> Option<Relation> {
    let ta = probe_tally(&probe_points(a, t)?, b, t)?;
    let tb = probe_tally(&probe_points(b, t)?, a, t)?;
    crate::trace!(
        "relation",
        "probes a->b in {} out {} on {}; b->a in {} out {} on {}",
        ta.inside,
        ta.outside,
        ta.boundary,
        tb.inside,
        tb.outside,
        tb.boundary
    );
    if ta.boundary > 0 || tb.boundary > 0 {
        return None;
    }
    match (ta.inside > 0, ta.outside > 0, tb.inside > 0, tb.outside > 0) {
        // A's witnesses outside B, B's inside A: B lies in A.
        (false, true, true, false) => Some(Relation::BInA),
        // A's witnesses inside B, B's outside A: A lies in B.
        (true, false, false, true) => Some(Relation::AInB),
        _ => None,
    }
}

/// The empty-result falsification guard: an empty rebuilt result is legal
/// only where the operation's keep set holds no witness material. A
/// witness point of one operand classifying into the keep set refutes
/// the empty answer — the intersection stage missed material, and the
/// silent empty becomes a typed loss instead.
fn material_lost(op: BoolOp, a: &Body, b: &Body, t: &Tolerances) -> bool {
    let inside = |inner: &Body, outer: &Body| {
        probe_tally(&probe_points(inner, t).unwrap_or_default(), outer, t)
            .is_some_and(|tally| tally.inside > 0)
    };
    match op {
        // A union of non-empty operands is never empty.
        BoolOp::Fuse => true,
        BoolOp::Common => {
            // Either operand's witnesses inside the other refute it.
            inside(a, b) || inside(b, a)
        }
        BoolOp::Cut => {
            // A's witnesses outside the tool refute it: the cut keeps them.
            probe_tally(&probe_points(a, t).unwrap_or_default(), b, t)
                .is_some_and(|tally| tally.outside > 0)
        }
    }
}

/// Two provably disjoint bodies fuse into one body over one shell: both
/// operands' faces copied with their ids remapped, the shell carries the
/// coarser of the two tolerances. The single-shell form keeps the volume
/// identity (the solid measures its shell's faces, and two closed
/// components sum).
fn merged_disjoint(a: &Body, b: &Body) -> Result<Body, BoolError> {
    let mut body = Body::new();
    let mut uses = append_operand(&mut body, a, false)?;
    uses.extend(append_operand(&mut body, b, false)?);
    let shell = body.add_shell(uses, operand_shell_tolerance(a, b)?);
    body.add_solid(shell)
        .ok_or_else(|| BoolError::InvalidResult("merged solid rejected".into()))?;
    Ok(body)
}

/// Bodies proved apart from one another, fused into one body over one
/// shell with no section work, as two apart operands fuse (`Ok(None)`
/// unless there are two bodies or more, each one solid with no cavity and
/// bounded by lines and circles, and every pair's bounds clear by a gap).
///
/// A cut by many disjoint tools, as a plate drilled with a pattern of
/// holes, is one cut by their fusion: one section pass over the target
/// instead of one per tool, each pass over a target that has grown by
/// every hole before it.
pub fn fuse_disjoint(bodies: &[&Body], t: &Tolerances) -> Result<Option<Body>, BoolError> {
    if bodies.len() < 2 {
        return Ok(None);
    }
    let mut boxes = Vec::with_capacity(bodies.len());
    for body in bodies {
        let one_solid = body.topo().len_solids() == 1
            && body
                .solid(SolidId(0))
                .is_ok_and(|solid| solid.voids.is_empty());
        let Some(bounds) = one_solid.then(|| operand_bounds(body)).flatten() else {
            return Ok(None);
        };
        boxes.push(bounds);
    }
    // A sweep along x: once a box starts past another's end, every later
    // box does too, and clears it on x.
    let mut order: Vec<usize> = (0..boxes.len()).collect();
    order.sort_by(|&i, &j| boxes[i].0.x.total_cmp(&boxes[j].0.x).then(i.cmp(&j)));
    for (k, &i) in order.iter().enumerate() {
        for &j in &order[k + 1..] {
            if boxes[j].0.x - boxes[i].1.x > t.linear {
                break;
            }
            if !aabbs_clear_gap(boxes[i], boxes[j], t.linear) {
                return Ok(None);
            }
        }
    }
    let mut body = Body::new();
    let mut uses = Vec::new();
    let mut tolerance: f64 = 0.0;
    for operand in bodies {
        uses.extend(append_operand(&mut body, operand, false)?);
        let solid = operand.solid(SolidId(0)).map_err(|_| BoolError::Missing)?;
        let shell = operand
            .shell_tolerance(solid.shell)
            .map_err(|_| BoolError::Missing)?;
        tolerance = tolerance.max(shell);
    }
    let shell = body.add_shell(uses, tolerance);
    body.add_solid(shell)
        .ok_or_else(|| BoolError::InvalidResult("fused solid rejected".into()))?;
    validate(&body, t, false)?;
    Ok(Some(body))
}

/// The coarser of the two operands' solid shell tolerances (a copy or a
/// merge inherits the coarser of the shells it carries).
fn operand_shell_tolerance(a: &Body, b: &Body) -> Result<f64, BoolError> {
    let of = |body: &Body| -> Result<f64, BoolError> {
        let solid = body.solid(SolidId(0)).map_err(|_| BoolError::Missing)?;
        body.shell_tolerance(solid.shell)
            .map_err(|_| BoolError::Missing)
    };
    Ok(of(a)?.max(of(b)?))
}

/// A cut whose tool lies fully inside A: A with the tool's skin mirrored
/// into it as the cavity wall. A's faces copy as they are; the tool's
/// faces copy with every loop traversal reversed (the material side turns
/// into the void — the same orientation the rebuild gives the cut's kept
/// tool-side regions). One shell carries both closed components, so the
/// volume identity reads A minus the tool directly.
fn contained_cut_hollow(a: &Body, b: &Body) -> Result<Body, BoolError> {
    let mut body = Body::new();
    let mut uses = append_operand(&mut body, a, false)?;
    uses.extend(append_operand(&mut body, b, true)?);
    let shell = body.add_shell(uses, operand_shell_tolerance(a, b)?);
    body.add_solid(shell)
        .ok_or_else(|| BoolError::InvalidResult("hollow solid rejected".into()))?;
    Ok(body)
}

/// Copy `src`'s solid into `dst` with every id remapped, returning the
/// copied face uses in source order. `invert` mirrors the material side:
/// every edge use flips and each loop's traversal reverses (the cavity
/// wall's orientation — the removed tool walls the hole it left).
fn append_operand(
    dst: &mut Body,
    src: &Body,
    invert: bool,
) -> Result<Vec<ocad_topo::FaceUse>, BoolError> {
    let face_uses: Vec<ocad_topo::FaceUse> = src
        .solid_faces(SolidId(0))
        .map_err(|_| BoolError::Missing)?
        .to_vec();
    let mut vertex_map = Vec::with_capacity(src.topo().len_vertices());
    for index in 0..src.topo().len_vertices() {
        let point = src
            .point(VertexId(index as u32))
            .map_err(|_| BoolError::Missing)?;
        vertex_map.push(dst.add_vertex(point));
    }
    let mut edge_map = Vec::with_capacity(src.topo().len_edges());
    for index in 0..src.topo().len_edges() {
        let edge = ocad_topo::EdgeId(index as u32);
        let geometry = src.edge(edge).map_err(|_| BoolError::Missing)?;
        let start = vertex_map[src.topo().edge_start(edge).ok_or(BoolError::Missing)?.0 as usize];
        let end = vertex_map[src.topo().edge_end(edge).ok_or(BoolError::Missing)?.0 as usize];
        let copied = if geometry.degenerated {
            dst.add_degenerated_edge(end, geometry.tolerance)
        } else {
            dst.add_edge(
                start,
                end,
                geometry.curve.clone(),
                geometry.range,
                geometry.tolerance,
            )
        };
        edge_map.push(copied.ok_or(BoolError::Missing)?);
    }
    let mut uses = Vec::with_capacity(face_uses.len());
    for face_use in &face_uses {
        let geometry = src.face(face_use.face).map_err(|_| BoolError::Missing)?;
        let loops: Vec<Loop> = src
            .topo()
            .face_loops(face_use.face)
            .ok_or(BoolError::Missing)?
            .iter()
            .map(|loop_| {
                let mut uses: Vec<EdgeUse> = loop_
                    .uses
                    .iter()
                    .map(|use_| EdgeUse {
                        edge: edge_map[use_.edge.0 as usize],
                        sense: if invert {
                            use_.sense.flipped()
                        } else {
                            use_.sense
                        },
                    })
                    .collect();
                if invert {
                    uses.reverse();
                }
                Loop { uses }
            })
            .collect();
        let face = dst.add_face(
            loops,
            geometry.surface.clone(),
            geometry.sense != invert,
            geometry.tolerance,
        );
        for pcurve in &geometry.pcurves {
            dst.add_face_pcurve(
                face,
                ocad_brep::Pcurve {
                    edge: edge_map[pcurve.edge.0 as usize],
                    curve: pcurve.curve.clone(),
                    range: pcurve.range,
                    sense: pcurve.sense,
                },
            )
            .map_err(|_| BoolError::Missing)?;
        }
        if let Some(window) = geometry.window {
            dst.set_face_window(face, Some(window))
                .map_err(|_| BoolError::Missing)?;
        }
        uses.push(ocad_topo::FaceUse {
            face,
            sense: face_use.sense,
        });
    }
    Ok(uses)
}

/// Boolean entry point: returns a new solid, inputs untouched.
/// Whether the two bodies carry spherical faces on one common carrier.
pub(crate) fn shares_sphere_carrier(a: &Body, b: &Body) -> bool {
    let spheres = |body: &Body| -> Vec<ocad_geom::Sphere> {
        faces_of(body)
            .into_iter()
            .filter_map(|face| body.face(face).ok())
            .filter_map(|g| match &g.surface {
                Surface::Sphere(s) => Some(s.clone()),
                _ => None,
            })
            .collect()
    };
    let sa = spheres(a);
    let sb = spheres(b);
    sa.iter().any(|x| {
        sb.iter().any(|y| {
            let eps = 1.0e-8 * x.radius().abs().max(y.radius().abs()).max(1.0);
            (x.center() - y.center()).norm() <= eps && (x.radius() - y.radius()).abs() <= eps
        })
    })
}

/// Solid containment on a shared spherical carrier: when every sampled
/// boundary point of one operand lies inside-or-on the other and the
/// reverse does not hold, the common/fuse result is the operand itself.
pub(crate) fn same_carrier_solid_containment(
    op: BoolOp,
    a: &Body,
    b: &Body,
    t: &Tolerances,
) -> Option<Body> {
    if !matches!(op, BoolOp::Common | BoolOp::Fuse | BoolOp::Cut) {
        return None;
    }
    if a.topo().len_solids() != 1 || b.topo().len_solids() != 1 {
        return None;
    }
    if !shares_sphere_carrier(a, b) {
        return None;
    }
    let pa = probe_points(a, t)?;
    let pb = probe_points(b, t)?;
    if pa.is_empty() || pb.is_empty() {
        return None;
    }
    let ta = probe_tally(&pa, b, t)?;
    let tb = probe_tally(&pb, a, t)?;
    let (a_inside, a_outside) = (ta.inside, ta.outside);
    let (b_inside, b_outside) = (tb.inside, tb.outside);
    if b_outside == 0 && b_inside > 0 && a_outside > 0 {
        return match op {
            BoolOp::Common => Some(b.clone()),
            BoolOp::Fuse => Some(a.clone()),
            BoolOp::Cut => cut_contained_same_carrier(a, b, t),
        };
    }
    if a_outside == 0 && a_inside > 0 && b_outside > 0 {
        return Some(match op {
            BoolOp::Common => a.clone(),
            BoolOp::Fuse => b.clone(),
            BoolOp::Cut => Body::new(),
        });
    }
    None
}

fn same_carrier_surface(a: &Surface, b: &Surface, t: &Tolerances) -> bool {
    match (a, b) {
        (Surface::Sphere(sa), Surface::Sphere(sb)) => {
            let eps = 1.0e-8 * sa.radius().max(sb.radius()).max(1.0);
            (sa.center() - sb.center()).norm() <= eps && (sa.radius() - sb.radius()).abs() <= eps
        }
        (Surface::Plane(pa), Surface::Plane(pb)) => {
            let na = pa.normal();
            let nb = pb.normal();
            if na.dot(&nb) < 1.0 - t.angular {
                return false;
            }
            let offset = na.dot(&(pa.origin() - pb.origin()));
            offset.abs() <= 1.0e-7 * pa.origin().coords.norm().max(1.0)
        }
        _ => false,
    }
}

fn remap_loop(
    loop_: &Loop,
    emap: &BTreeMap<ocad_topo::EdgeId, ocad_topo::EdgeId>,
    reverse: bool,
) -> Option<Loop> {
    let mut uses: Vec<EdgeUse> = loop_
        .uses
        .iter()
        .map(|use_| {
            Some(EdgeUse {
                edge: *emap.get(&use_.edge)?,
                sense: use_.sense,
            })
        })
        .collect::<Option<Vec<_>>>()?;
    if reverse {
        uses.reverse();
        for use_ in uses.iter_mut() {
            use_.sense = use_.sense.flipped();
        }
    }
    Some(Loop { uses })
}

/// Copies one source edge into `builder` through the vertex map.
fn copy_edge_into(
    src: &Body,
    edge: ocad_topo::EdgeId,
    builder: &mut BodyBuilder,
    vmap: &BTreeMap<VertexId, VertexId>,
    t: &Tolerances,
) -> Option<ocad_topo::EdgeId> {
    let geometry = src.edge(edge).ok()?;
    let start = src.topo().edge_start(edge)?;
    let end = src.topo().edge_end(edge)?;
    if geometry.degenerated {
        builder.add_degenerated_edge(vmap[&start], t).ok()
    } else {
        builder
            .add_edge_unchecked(
                geometry.curve.clone(),
                geometry.range,
                vmap[&start],
                vmap[&end],
                geometry.tolerance,
            )
            .ok()
    }
}

fn copy_body_geometry(
    src: &Body,
    builder: &mut BodyBuilder,
    t: &Tolerances,
) -> Option<(
    BTreeMap<VertexId, VertexId>,
    BTreeMap<ocad_topo::EdgeId, ocad_topo::EdgeId>,
)> {
    let mut vmap = BTreeMap::new();
    for index in 0..src.topo().len_vertices() as u32 {
        let vertex = VertexId(index);
        vmap.insert(vertex, builder.add_vertex(src.point(vertex).ok()?));
    }
    let mut emap = BTreeMap::new();
    for index in 0..src.topo().len_edges() as u32 {
        let edge = ocad_topo::EdgeId(index);
        emap.insert(edge, copy_edge_into(src, edge, builder, &vmap, t)?);
    }
    Some((vmap, emap))
}

/// Cut a tool strictly inside the object while the two solids share a
/// carrier face: the tool face boundary becomes a hole in the matching
/// object face, and the tool's remaining faces close the cavity.
fn cut_contained_same_carrier(a: &Body, b: &Body, t: &Tolerances) -> Option<Body> {
    let a_faces = a.solid_faces(SolidId(0)).ok()?;
    let b_faces = b.solid_faces(SolidId(0)).ok()?;
    let mut builder = BodyBuilder::new();
    let (_, a_edges) = copy_body_geometry(a, &mut builder, t)?;
    let (_, b_edges) = copy_body_geometry(b, &mut builder, t)?;
    let mut consumed = vec![false; b_faces.len()];
    let mut out_faces = Vec::new();
    for a_use in a_faces {
        let ga = a.face(a_use.face).ok()?;
        let a_loops = a.topo().face_loops(a_use.face)?;
        let mut matched = None;
        for (bi, b_use) in b_faces.iter().enumerate() {
            if consumed[bi] {
                continue;
            }
            let gb = b.face(b_use.face).ok()?;
            if !same_carrier_surface(&ga.surface, &gb.surface, t) {
                continue;
            }
            let b_loops = b.topo().face_loops(b_use.face)?;
            let mut samples = Vec::new();
            for loop_ in b_loops {
                let mut counts: BTreeMap<ocad_topo::EdgeId, usize> = BTreeMap::new();
                for use_ in &loop_.uses {
                    *counts.entry(use_.edge).or_default() += 1;
                }
                for use_ in &loop_.uses {
                    if counts.get(&use_.edge).copied().unwrap_or(0) > 1 {
                        continue;
                    }
                    let edge = b.edge(use_.edge).ok()?;
                    if edge.degenerated {
                        continue;
                    }
                    for k in 1..=8 {
                        let param = edge.range.0 + (edge.range.1 - edge.range.0) * k as f64 / 9.0;
                        if let Ok(p) = edge.curve.point(param) {
                            samples.push(p);
                        }
                    }
                }
            }
            if samples.is_empty() {
                continue;
            }
            let strictly_inside = samples.iter().all(|&p| {
                ocad_topoalgo::surface_to_uv(&ga.surface, p)
                    .ok()
                    .and_then(|(u, v)| ocad_topoalgo::point_in_domain(a, a_use.face, u, v, t).ok())
                    == Some(ocad_topoalgo::DomainSide::Inside)
            });
            if !strictly_inside {
                return None;
            }
            matched = Some(bi);
            break;
        }
        let mut loops: Vec<Loop> = a_loops
            .iter()
            .map(|l| remap_loop(l, &a_edges, false))
            .collect::<Option<Vec<_>>>()?;
        let mut outer = ga.outer.clone();
        if let Some(bi) = matched {
            consumed[bi] = true;
            let b_loops = b.topo().face_loops(b_faces[bi].face)?;
            loops.extend(
                b_loops
                    .iter()
                    .map(|l| remap_loop(l, &b_edges, true))
                    .collect::<Option<Vec<_>>>()?,
            );
            outer.resize(loops.len(), false);
        }
        let face = builder.add_face_unchecked(ga.surface.clone(), ga.sense, loops, t);
        builder.set_face_outer(face, outer).ok()?;
        out_faces.push(ocad_topo::FaceUse {
            face,
            sense: a_use.sense,
        });
    }
    for (bi, b_use) in b_faces.iter().enumerate() {
        if consumed[bi] {
            continue;
        }
        let gb = b.face(b_use.face).ok()?;
        let b_loops = b.topo().face_loops(b_use.face)?;
        let loops = b_loops
            .iter()
            .map(|l| remap_loop(l, &b_edges, true))
            .collect::<Option<Vec<_>>>()?;
        let face = builder.add_face_unchecked(gb.surface.clone(), !gb.sense, loops, t);
        out_faces.push(ocad_topo::FaceUse {
            face,
            sense: b_use.sense,
        });
    }
    let mut shell_t = *t;
    shell_t.linear = operand_shell_tolerance(a, b).ok()?;
    let shell = builder.add_shell(out_faces, &shell_t).ok()?;
    builder.add_solid(shell).ok()?;
    Some(builder.build())
}

/// Whether the containing patch's seam edge runs through the contained
/// patch away from that patch's own seam: the imprint then cuts the
/// contained face, so the containment clone is not the reference result.
fn sheet_seam_imprint_needed(
    host: &Body,
    host_face: FaceId,
    contained: &Body,
    contained_face: FaceId,
    t: &Tolerances,
) -> Option<bool> {
    let seam_edges = |body: &Body, face: FaceId| -> Option<Vec<(Curve3, (f64, f64))>> {
        let loops = body.topo().face_loops(face)?;
        let mut counts: BTreeMap<ocad_topo::EdgeId, usize> = BTreeMap::new();
        for loop_ in loops {
            for use_ in &loop_.uses {
                *counts.entry(use_.edge).or_default() += 1;
            }
        }
        let mut out = Vec::new();
        for (edge, count) in counts {
            if count <= 1 {
                continue;
            }
            let geometry = body.edge(edge).ok()?;
            if geometry.degenerated {
                continue;
            }
            out.push((geometry.curve.clone(), geometry.range));
        }
        Some(out)
    };
    let host_seams = seam_edges(host, host_face)?;
    let contained_seams = seam_edges(contained, contained_face)?;
    let geometry = contained.face(contained_face).ok()?;
    let scale = match &geometry.surface {
        Surface::Sphere(sphere) => sphere.radius().max(1.0),
        _ => 1.0,
    };
    let tol = 1.0e-7 * scale;
    for (curve, range) in host_seams {
        for k in 1..=8 {
            let param = range.0 + (range.1 - range.0) * k as f64 / 9.0;
            let Ok(point) = curve.point(param) else {
                continue;
            };
            let Ok((u, v)) = ocad_topoalgo::surface_to_uv(&geometry.surface, point) else {
                continue;
            };
            if ocad_topoalgo::point_in_domain(contained, contained_face, u, v, t)
                != Ok(ocad_topoalgo::DomainSide::Inside)
            {
                continue;
            }
            let coincident = contained_seams.iter().any(|(other, other_range)| {
                ocad_geom::project::curve_closest_point(other, *other_range, point)
                    .is_ok_and(|(_, distance)| distance <= tol)
            });
            if !coincident {
                return Some(true);
            }
        }
    }
    Some(false)
}

/// Single-face sheet containment on one spherical carrier: when no
/// boundary crosses and one patch lies wholly inside the other, the
/// common/fuse result is the contained/larger face itself.
fn sheet_same_carrier_containment(op: BoolOp, a: &Body, b: &Body, t: &Tolerances) -> Option<Body> {
    if !matches!(op, BoolOp::Common | BoolOp::Fuse | BoolOp::Cut) {
        return None;
    }
    if faces_of(a).len() != 1 || faces_of(b).len() != 1 {
        return None;
    }
    if a.topo().len_solids() > 0 || b.topo().len_solids() > 0 {
        return None;
    }
    let fa = faces_of(a)[0];
    let fb = faces_of(b)[0];
    let ga = a.face(fa).ok()?;
    let gb = b.face(fb).ok()?;
    let (Surface::Sphere(sa), Surface::Sphere(sb)) = (&ga.surface, &gb.surface) else {
        return None;
    };
    let eps = 1.0e-8 * sa.radius().max(sb.radius()).max(1.0);
    if (sa.center() - sb.center()).norm() > eps || (sa.radius() - sb.radius()).abs() > eps {
        return None;
    }
    let strict_inside = |body: &Body, face: FaceId, p: Point3<f64>| -> Option<bool> {
        let geometry = body.face(face).ok()?;
        let (u, v) = ocad_topoalgo::surface_to_uv(&geometry.surface, p).ok()?;
        match ocad_topoalgo::point_in_domain(body, face, u, v, t) {
            Ok(ocad_topoalgo::DomainSide::Inside) => Some(true),
            Ok(_) => Some(false),
            Err(_) => None,
        }
    };
    let boundary_samples = |body: &Body, face: FaceId| -> Option<Vec<Point3<f64>>> {
        let loops = body.topo().face_loops(face)?;
        let mut pts = Vec::new();
        for uses in loops {
            let mut counts: BTreeMap<ocad_topo::EdgeId, usize> = BTreeMap::new();
            for use_ in &uses.uses {
                *counts.entry(use_.edge).or_default() += 1;
            }
            for use_ in &uses.uses {
                if counts.get(&use_.edge).copied().unwrap_or(0) > 1 {
                    continue;
                }
                let edge = body.edge(use_.edge).ok()?;
                if edge.degenerated {
                    continue;
                }
                for k in 1..=8 {
                    let param = edge.range.0 + (edge.range.1 - edge.range.0) * k as f64 / 9.0;
                    if let Ok(p) = edge.curve.point(param) {
                        pts.push(p);
                    }
                }
            }
        }
        Some(pts)
    };
    let pa = boundary_samples(a, fa)?;
    let pb = boundary_samples(b, fb)?;
    if pa.is_empty() || pb.is_empty() {
        return None;
    }
    let b_in_a = pb.iter().all(|&p| strict_inside(a, fa, p).unwrap_or(false));
    let a_in_b = pa.iter().all(|&p| strict_inside(b, fb, p).unwrap_or(false));
    let a_has_out = pa.iter().any(|&p| strict_inside(b, fb, p) == Some(false));
    let b_has_out = pb.iter().any(|&p| strict_inside(a, fa, p) == Some(false));
    if b_in_a && a_has_out && !a_in_b {
        if matches!(op, BoolOp::Common | BoolOp::Fuse)
            && sheet_seam_imprint_needed(a, fa, b, fb, t)?
        {
            return None;
        }
        return Some(match op {
            BoolOp::Common => b.clone(),
            BoolOp::Fuse => a.clone(),
            BoolOp::Cut => cut_sheet_hole(a, fa, b, fb, t)?,
        });
    }
    if a_in_b && b_has_out && !b_in_a {
        if matches!(op, BoolOp::Common | BoolOp::Fuse)
            && sheet_seam_imprint_needed(b, fb, a, fa, t)?
        {
            return None;
        }
        return Some(match op {
            BoolOp::Common => a.clone(),
            BoolOp::Fuse => b.clone(),
            BoolOp::Cut => Body::new(),
        });
    }
    None
}

/// Copies one sheet face's loops into `builder`, returning the remapped
/// loops. `reverse` flips every loop's traversal (the hole sense of an
/// enclosed sheet boundary).
fn copy_sheet_loops(
    src: &Body,
    face: FaceId,
    builder: &mut BodyBuilder,
    reverse: bool,
    t: &Tolerances,
) -> Option<Vec<Loop>> {
    let loops = src.topo().face_loops(face)?;
    let mut vmap: BTreeMap<VertexId, VertexId> = BTreeMap::new();
    for index in 0..src.topo().len_vertices() as u32 {
        let vertex = VertexId(index);
        let point = src.point(vertex).ok()?;
        vmap.insert(vertex, builder.add_vertex(point));
    }
    let mut emap: BTreeMap<ocad_topo::EdgeId, ocad_topo::EdgeId> = BTreeMap::new();
    let mut out = Vec::with_capacity(loops.len());
    for loop_ in loops {
        let mut uses = Vec::with_capacity(loop_.uses.len());
        for use_ in &loop_.uses {
            let edge = if let Some(&mapped) = emap.get(&use_.edge) {
                mapped
            } else {
                let mapped = copy_edge_into(src, use_.edge, builder, &vmap, t)?;
                emap.insert(use_.edge, mapped);
                mapped
            };
            uses.push(EdgeUse {
                edge,
                sense: use_.sense,
            });
        }
        out.push(Loop { uses });
    }
    if reverse {
        for loop_ in out.iter_mut() {
            loop_.uses.reverse();
            for use_ in loop_.uses.iter_mut() {
                use_.sense = use_.sense.flipped();
            }
        }
    }
    Some(out)
}

/// Cuts an enclosed same-carrier sheet patch out of the outer sheet: one
/// face carrying the outer loops plus the inner boundary loops reversed as
/// holes.
fn cut_sheet_hole(
    outer: &Body,
    outer_face: FaceId,
    inner: &Body,
    inner_face: FaceId,
    t: &Tolerances,
) -> Option<Body> {
    let geometry = outer.face(outer_face).ok()?;
    let mut builder = BodyBuilder::new();
    let mut loops = copy_sheet_loops(outer, outer_face, &mut builder, false, t)?;
    let holes = copy_sheet_loops(inner, inner_face, &mut builder, true, t)?;
    loops.extend(holes);
    let mut outer_flags = geometry.outer.clone();
    outer_flags.resize(loops.len(), false);
    let face = builder.add_face_unchecked(geometry.surface.clone(), geometry.sense, loops, t);
    builder.set_face_outer(face, outer_flags).ok()?;
    Some(builder.build())
}

/// Coincident spherical faces need a parametrization whose poles and seam
/// avoid their boundaries; the carrier is invariant under rotating its
/// frame, so re-frame each shared carrier once before the arrangement.
/// Replaces spline faces that carry exact lower-tier closed forms: affine
/// planar patches become their plane (the parametrization equals the plane
/// uv frame), and linear-in-v patches become linear extrusions of their
/// v=0 iso curve. The 3D surface is unchanged; other spline faces stay.
fn canonicalize_planar_splines(body: &Body) -> Option<Body> {
    let mut out = body.clone();
    let mut changed = false;
    for face in faces_of(body) {
        let Ok(geometry) = body.face(face) else {
            continue;
        };
        let Surface::Spline(spline) = &geometry.surface else {
            continue;
        };
        if let Some(plane) = spline.planar_view() {
            out.set_face_surface(face, Surface::Plane(plane)).ok()?;
            changed = true;
            continue;
        }
        if let Some(extrusion) = spline_linear_extrusion(spline) {
            out.set_face_surface(face, Surface::Extrusion(extrusion))
                .ok()?;
            changed = true;
        }
    }
    changed.then_some(out)
}

/// The linear extrusion of a spline patch that is affine along `v` (its
/// iso-v curves are translates of the `v = v_min` curve by one constant
/// step); the patch's `v` domain is sampled at quarter points to reject
/// merely nearly-linear patches.
fn spline_linear_extrusion(
    spline: &ocad_geom::BSplineSurface,
) -> Option<ocad_brep::ExtrusionSurface> {
    let ((u0, u1), (v0, v1)) = spline.domain();
    if !(u0.is_finite() && u1.is_finite() && v0.is_finite() && v1.is_finite() && u1 > u0 && v1 > v0)
    {
        return None;
    }
    const N: usize = 8;
    let mut step: Option<nalgebra::Vector3<f64>> = None;
    let mut scale = 1.0f64;
    for k in 0..=N {
        let u = u0 + (u1 - u0) * k as f64 / N as f64;
        let p0 = spline.point(u, v0).ok()?;
        let p1 = spline.point(u, v1).ok()?;
        scale = scale.max(p0.coords.norm()).max(p1.coords.norm());
        let d = (p1 - p0) / (v1 - v0);
        match step {
            None => step = Some(d),
            Some(s0) => {
                if (d - s0).norm() > 1.0e-7 * scale.max(s0.norm()) {
                    return None;
                }
            }
        }
        for frac in [0.25, 0.5, 0.75] {
            let vm = v0 + frac * (v1 - v0);
            let pm = spline.point(u, vm).ok()?;
            let want = p0 + (vm - v0) * step?;
            if (pm - want).norm() > 1.0e-7 * scale {
                return None;
            }
        }
    }
    let dir = step?;
    if dir.norm() <= 1.0e-12 {
        return None;
    }
    let iso = spline.iso_curve_v(v0).ok()?;
    ocad_brep::ExtrusionSurface::try_new(Curve3::Spline(iso), dir).ok()
}

fn rebase_sphere_frames(a: &Body, b: &Body, t: &Tolerances) -> Option<(Body, Body)> {
    use ocad_geom::Sphere;
    let faces_with_sphere = |body: &Body| -> Vec<(FaceId, Sphere)> {
        let mut out = Vec::new();
        for face in faces_of(body) {
            if let Ok(g) = body.face(face)
                && let Surface::Sphere(sphere) = &g.surface
            {
                out.push((face, sphere.clone()));
            }
        }
        out
    };
    let fa = faces_with_sphere(a);
    let fb = faces_with_sphere(b);
    if fa.is_empty() || fb.is_empty() {
        return None;
    }
    let scale = |s: &Sphere| s.radius().abs().max(1.0);
    let same = |x: &Sphere, y: &Sphere| {
        let eps = 1.0e-8 * scale(x).max(scale(y));
        (x.center() - y.center()).norm() <= eps && (x.radius() - y.radius()).abs() <= eps
    };
    let mut groups: Vec<Sphere> = Vec::new();
    for (_, s) in fa.iter().chain(fb.iter()) {
        if !groups.iter().any(|g| same(g, s)) {
            groups.push(s.clone());
        }
    }
    groups.retain(|g| fa.iter().any(|(_, s)| same(g, s)) && fb.iter().any(|(_, s)| same(g, s)));
    if groups.is_empty() {
        return None;
    }
    let mut ra = a.clone();
    let mut rb = b.clone();
    let mut changed = false;
    for group in &groups {
        let center = group.center();
        let radius = group.radius();
        // All boundary sample directions of this carrier's faces.
        let mut dirs: Vec<nalgebra::Vector3<f64>> = Vec::new();
        for body in [a, b] {
            for face in faces_of(body) {
                let Ok(g) = body.face(face) else { continue };
                let Surface::Sphere(sphere) = &g.surface else {
                    continue;
                };
                if !same(sphere, group) {
                    continue;
                }
                if g.window.is_some() {
                    continue;
                }
                let Some(loops) = body.topo().face_loops(face) else {
                    continue;
                };
                for uses in loops {
                    for use_ in &uses.uses {
                        let Ok(edge) = edge_geometry(body, use_.edge) else {
                            continue;
                        };
                        if edge.degenerated {
                            continue;
                        }
                        for k in 0..=16 {
                            let param =
                                edge.range.0 + (edge.range.1 - edge.range.0) * k as f64 / 16.0;
                            if let Ok(p) = edge.curve.point(param) {
                                let q = (p - center) / radius;
                                if q.norm() > 0.5 {
                                    dirs.push(q);
                                }
                            }
                        }
                    }
                }
            }
        }
        if dirs.is_empty() {
            continue;
        }
        // Fibonacci directions: pick the z pole farthest from all samples.
        let mut best_z = nalgebra::Vector3::new(0.0, 0.0, 1.0);
        let mut best_margin = -1.0f64;
        let count = 96usize;
        let golden = std::f64::consts::PI * (3.0 - 5.0_f64.sqrt());
        for i in 0..count {
            let z = (i as f64 + 0.5) / count as f64;
            let r = (1.0 - z * z).max(0.0).sqrt();
            let theta = golden * i as f64;
            let cand = nalgebra::Vector3::new(r * theta.cos(), r * theta.sin(), z);
            let margin = dirs
                .iter()
                .map(|q| 1.0 - q.dot(&cand).abs())
                .fold(f64::INFINITY, f64::min);
            if margin > best_margin {
                best_margin = margin;
                best_z = cand;
            }
        }
        // In-plane reference frame for the z pole, then place the seam
        // direction in the largest azimuth gap of the boundary samples.
        let helper = if best_z.x.abs() < 0.9 {
            nalgebra::Vector3::new(1.0, 0.0, 0.0)
        } else {
            nalgebra::Vector3::new(0.0, 1.0, 0.0)
        };
        let u0 = best_z.cross(&helper).normalize();
        let v0 = best_z.cross(&u0).normalize();
        let mut az: Vec<f64> = dirs
            .iter()
            .map(|q| {
                ocad_math::deterministic::atan2(q.dot(&v0), q.dot(&u0))
                    .rem_euclid(std::f64::consts::TAU)
            })
            .collect();
        az.sort_by(f64::total_cmp);
        let mut gap_start = 0.0f64;
        let mut gap_size = -1.0f64;
        for i in 0..az.len() {
            let a0 = az[i];
            let a1 = if i + 1 < az.len() {
                az[i + 1]
            } else {
                az[0] + std::f64::consts::TAU
            };
            if a1 - a0 > gap_size {
                gap_size = a1 - a0;
                gap_start = a0;
            }
        }
        let seam_az = gap_start + 0.5 * gap_size;
        let x_dir = (seam_az.cos() * u0 + seam_az.sin() * v0).normalize();
        let y_dir = best_z.cross(&x_dir).normalize();
        let Ok(frame) = Sphere::try_new(center, x_dir, y_dir, best_z, radius) else {
            continue;
        };
        let replacement = Surface::Sphere(frame);
        for (target, source) in [(&mut ra, a), (&mut rb, b)] {
            for face in faces_of(source) {
                let Ok(g) = source.face(face) else { continue };
                let Surface::Sphere(sphere) = &g.surface else {
                    continue;
                };
                if same(sphere, group) && g.window.is_none() {
                    let _ = target.set_face_surface(face, replacement.clone());
                    changed = true;
                }
            }
        }
    }
    if changed {
        let _ = t;
        Some((ra, rb))
    } else {
        None
    }
}

/// What an operation gives when an operand is empty, such as the common part
/// of two solids apart; `None` when neither is.
pub(crate) fn with_an_empty_operand(op: BoolOp, a: &Body, b: &Body) -> Option<Body> {
    let empty = |body: &Body| body.topo().len_faces() == 0;
    match (op, empty(a), empty(b)) {
        (_, false, false) => None,
        (BoolOp::Fuse, true, _) => Some(b.clone()),
        (BoolOp::Fuse | BoolOp::Cut, false, true) => Some(a.clone()),
        _ => Some(Body::new()),
    }
}

pub fn boolean(op: BoolOp, a: &Body, b: &Body, t: &Tolerances) -> Result<Body, BoolError> {
    if let Some(body) = with_an_empty_operand(op, a, b) {
        return Ok(body);
    }
    if let Some(body) = crate::lower_dim::boolean(op, a, b, t)? {
        return Ok(body);
    }
    let turned = (
        crate::ball_frame::turned_clear_of(a, b),
        crate::ball_frame::turned_clear_of(b, a),
    );
    let (a, b) = (
        turned.0.as_ref().unwrap_or(a),
        turned.1.as_ref().unwrap_or(b),
    );
    let rebased = rebase_sphere_frames(a, b, t);
    let (a_ref, b_ref) = match &rebased {
        Some((ra, rb)) => (ra, rb),
        None => (a, b),
    };
    let canonical_a = fast_path::attempt(PathId::PlanarSplinesInBoolean, || {
        canonicalize_planar_splines(a_ref)
    });
    let canonical_b = fast_path::attempt(PathId::PlanarSplinesInBoolean, || {
        canonicalize_planar_splines(b_ref)
    });
    let (a, b) = (
        canonical_a.as_ref().unwrap_or(a_ref),
        canonical_b.as_ref().unwrap_or(b_ref),
    );
    if let Some(body) = fast_path::attempt(PathId::SheetSameCarrier, || {
        sheet_same_carrier_containment(op, a, b, t)
    }) {
        return Ok(body);
    }
    // Stage 0 — the no-intersection dispatch: apart or contained operands
    // never reach the section work.
    if let Some(body) =
        fast_path::attempt_result(PathId::BooleanRelation, || relation_dispatch(op, a, b, t))?
    {
        return Ok(body);
    }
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
    let a_sheet = a.topo().len_solids() == 0;
    let b_sheet = b.topo().len_solids() == 0;
    let mixed_sheet_result =
        (matches!(op, BoolOp::Common | BoolOp::Cut) && a_sheet != b_sheet) || (a_sheet && b_sheet);
    let body = rebuild(op, a, b, &split, &regions, t, false, mixed_sheet_result)?;
    // Stage 4.5 — the empty-result falsification guard: an empty rebuilt
    // shell is refuted when witnesses place material in the operation's
    // keep set (the reference's material-lost check): the intersection
    // stage missed it, and the loss surfaces as a typed error instead of
    // a silent empty. The stage-0 dispatch's empties are proved, not
    // rebuilt, and never reach this.
    if body
        .solid_faces(SolidId(0))
        .is_ok_and(|faces| faces.is_empty())
        && material_lost(op, a, b, t)
    {
        return Err(BoolError::InvalidResult(
            "empty result loses material the witnesses place in the keep set".into(),
        ));
    }
    // The volume identity steers the shell-inversion retry; the swept
    // faces' volume integrals are not carried yet, so a result touching
    // a non-analytic face keeps the walk's own orientation (recorded
    // divergence: no exact-volume identity on the swept subset yet).
    // A sheet result (the reference's face-operand rule) leaves the
    // identity entirely: a trimmed face piece measures no volume.
    let volume = if mixed_sheet_result {
        f64::NAN
    } else {
        match ocad_topoalgo::solid_volume(&body, SolidId(0), t) {
            Ok(v) => v,
            Err(ocad_topoalgo::MeasureError::Unsupported) => f64::NAN,
            Err(ocad_topoalgo::MeasureError::Missing) => return Err(BoolError::Missing),
        }
    };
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
        let body = rebuild(op, a, b, &split, &regions, t, true, mixed_sheet_result)?;
        // Stage 5 — validate: closed shell, consistent edge use, positive
        // exact volume.
        validate(&body, t, false)?;
        return Ok(body);
    }
    // Stage 5 — validate: closed shell, consistent edge use (a sheet
    // result's boundary edges ride once).
    validate(&body, t, mixed_sheet_result)?;
    Ok(body)
}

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
/// The curve's actual maximum deviation from its bordering faces'
/// surfaces (the reference's ComputeTolerance shape): sample the curve,
/// project each sample onto every bordering face, and take the largest
/// miss. March-interpolated sections sit deflection-scale off the true
/// intersection, so membership probes on them gate at this distance.
fn section_reached(
    curve: &SectionCurve,
    faces: &[(Side, FaceId)],
    a: &Body,
    b: &Body,
    t: &Tolerances,
) -> f64 {
    let sample = |param: f64| -> Option<Point3<f64>> {
        match curve {
            SectionCurve::Line(l) => Some(l.point(param)),
            SectionCurve::Circle(c) => Some(c.point(param)),
            SectionCurve::Ellipse(e) => Some(e.point(param)),
            SectionCurve::Parabola(p) => Some(p.point(param)),
            SectionCurve::Hyperbola(h) => Some(h.point(param)),
            SectionCurve::Spline(s) => s.point(param).ok(),
        }
    };
    // Closed-form sections (the analytic ladder's lines and circles, the
    // conics) are exact: only march-interpolated splines deviate.
    let (lo, hi) = match curve {
        SectionCurve::Line(_)
        | SectionCurve::Circle(_)
        | SectionCurve::Ellipse(_)
        | SectionCurve::Parabola(_)
        | SectionCurve::Hyperbola(_) => return 0.0,
        SectionCurve::Spline(s) => s.domain(),
    };
    let mut reached = 0.0f64;
    // Dense: the deviation varies along the curve (curvature regions
    // peak locally), and a sparse scan misses the peaks that the
    // membership probes then trip over.
    for k in 0..=128 {
        let param = lo + (hi - lo) * k as f64 / 128.0;
        let Some(p) = sample(param) else {
            continue;
        };
        for (side, face) in faces {
            let body = side.body(a, b);
            let Ok(geometry) = body.face(*face) else {
                continue;
            };
            if let Ok((u, v)) = ocad_topoalgo::surface_to_uv(&geometry.surface, p) {
                if let Ok(foot) = ocad_topoalgo::uv_to_surface_point(&geometry.surface, u, v) {
                    reached = reached.max((foot - p).norm());
                }
            }
        }
    }
    // The floor scales with the pair's own size (the march's convergence
    // tolerance is t.linear.max(1e-10 * extent)): walked points are only
    // on-pair within that, and narrow local projection bumps (a wall's
    // profile wiggle) sit between any fixed-rate samples - the measured
    // max alone under-reports. The union bbox diagonal is the same
    // extent scale the march derives its tolerance from.
    let mut lo = Point3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
    let mut hi = Point3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
    for (side, face) in faces {
        let body = side.body(a, b);
        if let Some((bmin, bmax)) = face_bounds(body, *face, t) {
            lo = lo.inf(&bmin);
            hi = hi.sup(&bmax);
        }
    }
    let extent = (hi - lo).norm();
    reached.max(1.0e-10 * extent)
}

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
        SectionCurve::Ellipse(e) => SectionCurve::Ellipse(e),
        SectionCurve::Parabola(par) => SectionCurve::Parabola(par),
        SectionCurve::Hyperbola(hyp) => SectionCurve::Hyperbola(hyp),
        SectionCurve::Spline(sp) => SectionCurve::Spline(sp),
    }
}

/// The edge arc's parameter window on the canonical section curve.
fn arc_window(curve: &SectionCurve, source: &Curve3, range: (f64, f64)) -> Option<(f64, f64)> {
    match (curve, source) {
        (SectionCurve::Line(l), Curve3::Line(_)) => {
            let p0 = source.point(range.0).ok()?;
            let p1 = source.point(range.1).ok()?;
            let d = l.derivative();
            let w0 = (p0 - l.point(0.0)).dot(&d);
            let w1 = (p1 - l.point(0.0)).dot(&d);
            Some((w0.min(w1), w0.max(w1)))
        }
        (SectionCurve::Circle(c), Curve3::Circle(src)) => {
            let p0 = source.point(range.0).ok()?;
            let v = p0 - c.center();
            let start = ocad_math::deterministic::atan2(v.dot(&c.y_dir()), v.dot(&c.x_dir()));
            let sign = if src.normal().dot(&c.normal()) >= 0.0 {
                1.0
            } else {
                -1.0
            };
            let span = range.1 - range.0;
            let end = start + sign * span;
            Some((start.min(end), start.max(end)))
        }
        _ => None,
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
    /// The curve's actual maximum deviation from its bordering faces'
    /// surfaces (the reached tolerance, the reference's ComputeTolerance):
    /// the march interpolates walked points, so the interpolation sits
    /// deflection-scale off the true intersection, and every membership
    /// probe on the curve must gate at this distance, not at the
    /// point-coincidence tolerance.
    reached: f64,
    /// The source edge's arc window on the canonical curve (same-domain
    /// boundary imprints carry only their edge's extent, not the whole
    /// carrier).
    window: Option<(f64, f64)>,
    /// Boundary vertices of the source edge, as canonical curve params.
    fixed_breaks: Vec<f64>,
    /// Pair arc tolerance: the sum of the two bordering face tolerances
    /// (the reference face-face solver's `TolArc`).
    tolerance: f64,
    /// Multiple-point vertex parameters on periodic analytic section
    /// curves (the reference's cylinder/cylinder tangent nodes).
    nodes: Vec<f64>,
}

/// End point metadata of one trimmed section piece (point and tolerance).
type PieceEndMeta = ((Point3<f64>, f64), (Point3<f64>, f64));
/// One boundary crossing candidate: section parameter, edge point, tolerance.
type BoundaryBreak = (f64, Point3<f64>, f64);
/// Boundary breaks and their candidate points.
type BoundaryBreaks = (Vec<f64>, Vec<BoundaryBreak>);

/// The stored tolerance of one face (the reference face tolerance).
fn face_tolerance(body: &Body, face: FaceId, t: &Tolerances) -> f64 {
    body.face(face)
        .map(|geometry| geometry.tolerance)
        .unwrap_or(t.linear)
}

/// The reference face-face arc tolerance: the sum of the two face
/// tolerances (`myTol = myTolF1 + myTolF2`).
fn arc_tolerance(a: &Body, face_a: FaceId, b: &Body, face_b: FaceId, t: &Tolerances) -> f64 {
    face_tolerance(a, face_a, t) + face_tolerance(b, face_b, t)
}

/// One trimmed piece of a section curve, inside every bordering face.
#[derive(Debug, Clone)]
pub(crate) struct SectionPiece {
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
/// The stored table pcurve of one piece on one face (parametric image).
#[derive(Debug, Clone)]
struct PiecePcurve {
    curve: Curve2,
    twin: Option<Curve2>,
    range: (f64, f64),
    /// Pcurve parameters at the piece's raw start and end.
    param_range: (f64, f64),
}

#[derive(Debug, Clone)]
pub(crate) struct EdgePiece {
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
    /// Edge tolerance carried by this piece.
    tolerance: f64,
}

/// Stage 2 output: the global vertex pool and the global piece table.
/// Piece index `i < sections.len()` addresses `sections[i]`, otherwise
/// `edges[i - sections.len()]`.
#[derive(Debug, Default)]
pub(crate) struct Split {
    pub(crate) points: Vec<Point3<f64>>,
    /// Per-vertex tolerance (the reference topology vertex tolerance, grown
    /// to the actual curve-point mismatch by the same update rule the
    /// reference applies when attaching vertices to section edges).
    point_tols: Vec<f64>,
    pub(crate) section_curves: Vec<SectionCurve>,
    /// Each section curve's edge tolerance, aligned with `section_curves`.
    pub(crate) section_tolerances: Vec<f64>,
    /// Each section curve's reached tolerance (the interpolation
    /// deflection scale its endpoints ride at), aligned with
    /// `section_curves`.
    pub(crate) section_reached: Vec<f64>,
    pub(crate) sections: Vec<SectionPiece>,
    pub(crate) edges: Vec<EdgePiece>,
    /// Table pcurves per `(global piece index, side, face)`.
    pcurves: BTreeMap<(usize, Side, FaceId), PiecePcurve>,
}

impl Split {
    pub(crate) fn point(&self, id: usize) -> Point3<f64> {
        self.points[id]
    }

    pub(crate) fn point_tolerance(&self, id: usize) -> f64 {
        self.point_tols.get(id).copied().unwrap_or(0.0)
    }

    pub(crate) fn piece_curve(&self, piece: usize) -> Curve3 {
        if piece < self.sections.len() {
            match &self.section_curves[self.sections[piece].section] {
                SectionCurve::Line(l) => Curve3::Line(l.clone()),
                SectionCurve::Circle(c) => Curve3::Circle(c.clone()),
                SectionCurve::Ellipse(e) => Curve3::Ellipse(e.clone()),
                SectionCurve::Parabola(par) => Curve3::Parabola(par.clone()),
                SectionCurve::Hyperbola(hyp) => Curve3::Hyperbola(hyp.clone()),
                SectionCurve::Spline(sp) => Curve3::Spline(sp.clone()),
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

    /// Tolerance of one stored piece (section edges by their curve row,
    /// source edges by their own edge tolerance).
    pub(crate) fn piece_tolerance(&self, piece: usize) -> f64 {
        if piece < self.sections.len() {
            self.section_tolerances
                .get(self.sections[piece].section)
                .copied()
                .unwrap_or(1.0e-9)
        } else {
            self.edges[piece - self.sections.len()].tolerance
        }
    }

    /// The global point ends of one piece (sections first, then edges).
    pub(crate) fn piece_ends(&self, piece: usize) -> (usize, usize) {
        if piece < self.sections.len() {
            self.sections[piece].ends_v
        } else {
            self.edges[piece - self.sections.len()].ends
        }
    }

    /// Finds or inserts a vertex at `p` (linear scan; pools are small).
    fn vertex(&mut self, p: Point3<f64>, t: &Tolerances) -> usize {
        self.vertex_with_tolerance(p, t.linear, t)
    }

    fn vertex_with_tolerance(&mut self, p: Point3<f64>, tol: f64, t: &Tolerances) -> usize {
        let confusion = reference_confusion(t);
        for (id, existing) in self.points.iter().enumerate() {
            let distance = (existing - p).norm();
            let allowed = tol + self.point_tols[id] + confusion;
            if distance <= allowed {
                if tol > self.point_tols[id] {
                    self.point_tols[id] = tol;
                }
                return id;
            }
        }
        self.points.push(p);
        self.point_tols.push(tol);
        self.points.len() - 1
    }
}

type BoundaryArcs = Vec<Vec<(f64, f64)>>;

/// Stage 1 (face pairs through the closed-form dispatch, section curves
/// trimmed, edge-face hits collected) fused with stage 2 (vertex pool and
/// piece tables) so the piece numbering is fixed at construction.
fn intersect_and_split(a: &Body, b: &Body, t: &Tolerances) -> Result<Split, BoolError> {
    let mut section_data: Vec<SectionData> = Vec::new();
    let mut edge_cuts: BTreeMap<(Side, ocad_topo::EdgeId), Vec<f64>> = BTreeMap::new();
    let mut boundary_cache: [BTreeMap<FaceId, BoundaryArcs>; 2] =
        [BTreeMap::new(), BTreeMap::new()];

    // Face pairs: bounding-box overlap, then the closed-form dispatch.
    for face_a in faces_of(a) {
        for face_b in faces_of(b) {
            if !face_boxes_overlap(a, face_a, b, face_b, t) {
                continue;
            }
            // The four-way pair dispatch: the exact analytic ladder for
            // quadric pairs, the implicit walk for mixed pairs, the joint
            // walk for swept pairs (both carriers through their face
            // ports; docs/tech-selection.md §60).
            let surface_a = a
                .face(face_a)
                .map_err(|_| BoolError::Missing)?
                .surface
                .clone();
            let surface_b = b
                .face(face_b)
                .map_err(|_| BoolError::Missing)?
                .surface
                .clone();
            let window_a = face_uv_window(a, face_a, t);
            let window_b = face_uv_window(b, face_b, t);
            let extrusion_plane = match (&surface_a, &surface_b) {
                (Surface::Extrusion(ext), Surface::Plane(plane)) => {
                    ocad_topoalgo::extrusion_plane_curves(ext, plane, t)
                }
                (Surface::Plane(plane), Surface::Extrusion(ext)) => {
                    ocad_topoalgo::extrusion_plane_curves(ext, plane, t)
                }
                _ => None,
            };
            if let Some(curves) = extrusion_plane {
                for curve in curves {
                    let curve = canonical_section(curve);
                    let faces = [(Side::A, face_a), (Side::B, face_b)];
                    if let Some(existing) = section_data.iter_mut().find(|s| s.curve == curve) {
                        for pair in faces {
                            if !existing.faces.contains(&pair) {
                                existing.faces.push(pair);
                            }
                        }
                    } else {
                        section_data.push(SectionData {
                            curve,
                            faces: faces.to_vec(),
                            same_domain: false,
                            reached: 0.0,
                            window: None,
                            fixed_breaks: Vec::new(),
                            tolerance: arc_tolerance(a, face_a, b, face_b, t),
                            nodes: Vec::new(),
                        });
                    }
                }
                continue;
            }
            let result = match (
                surface_a.analytic_primitive(),
                surface_b.analytic_primitive(),
            ) {
                // The exact analytic ladder stays windowless (its
                // sections are whole curves the stage trims afterwards;
                // the windows steer only the marching tiers).
                (Some(x), Some(y)) => ocad_geomalgo::intersect_analytic(&x, &y, t)
                    .map_err(|e| BoolError::UnsupportedGeometry(e.to_string()))?,
                (Some(x), None) => {
                    let mut port =
                        crate::port::FacePort::for_surface(&surface_b).ok_or_else(|| {
                            BoolError::UnsupportedGeometry("swept face carrier".into())
                        })?;
                    if let Some(win) = window_b {
                        port.with_uv_window(((win.0, win.1), (win.2, win.3)));
                    }
                    let arcs = boundary_cache[1]
                        .entry(face_b)
                        .or_insert_with(|| {
                            ocad_topoalgo::domain::face_boundary_uv_arcs(b, face_b, 33)
                        })
                        .clone();
                    port.with_boundary_arcs(arcs);
                    ocad_geomalgo::march_imp_param(&x, &port, t)
                        .map_err(|e| BoolError::UnsupportedGeometry(e.to_string()))?
                }
                (None, Some(y)) => {
                    let mut port =
                        crate::port::FacePort::for_surface(&surface_a).ok_or_else(|| {
                            BoolError::UnsupportedGeometry("swept face carrier".into())
                        })?;
                    if let Some(win) = window_a {
                        port.with_uv_window(((win.0, win.1), (win.2, win.3)));
                    }
                    let arcs = boundary_cache[0]
                        .entry(face_a)
                        .or_insert_with(|| {
                            ocad_topoalgo::domain::face_boundary_uv_arcs(a, face_a, 33)
                        })
                        .clone();
                    port.with_boundary_arcs(arcs);
                    ocad_geomalgo::march_imp_param(&y, &port, t)
                        .map_err(|e| BoolError::UnsupportedGeometry(e.to_string()))?
                }
                (None, None) => {
                    let mut port_a =
                        crate::port::FacePort::for_surface(&surface_a).ok_or_else(|| {
                            BoolError::UnsupportedGeometry("swept face carrier".into())
                        })?;
                    let mut port_b =
                        crate::port::FacePort::for_surface(&surface_b).ok_or_else(|| {
                            BoolError::UnsupportedGeometry("swept face carrier".into())
                        })?;
                    if let Some(win) = window_a {
                        port_a.with_uv_window(((win.0, win.1), (win.2, win.3)));
                    }
                    if let Some(win) = window_b {
                        port_b.with_uv_window(((win.0, win.1), (win.2, win.3)));
                    }
                    let arcs_a = boundary_cache[0]
                        .entry(face_a)
                        .or_insert_with(|| {
                            ocad_topoalgo::domain::face_boundary_uv_arcs(a, face_a, 33)
                        })
                        .clone();
                    let arcs_b = boundary_cache[1]
                        .entry(face_b)
                        .or_insert_with(|| {
                            ocad_topoalgo::domain::face_boundary_uv_arcs(b, face_b, 33)
                        })
                        .clone();
                    port_a.with_boundary_arcs(arcs_a);
                    port_b.with_boundary_arcs(arcs_b);
                    ocad_geomalgo::march_param_pair(&port_a, &port_b, t)
                        .map_err(|e| BoolError::UnsupportedGeometry(e.to_string()))?
                }
            };
            let sheet_pair =
                a.solid_faces(SolidId(0)).is_err() || b.solid_faces(SolidId(0)).is_err();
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
                        (
                            surface_a.analytic_primitive(),
                            surface_b.analytic_primitive()
                        ),
                        (
                            Some(ocad_geom::AnalyticSurface::Plane(_)),
                            Some(ocad_geom::AnalyticSurface::Plane(_))
                        ) | (
                            Some(ocad_geom::AnalyticSurface::Cylinder(_)),
                            Some(ocad_geom::AnalyticSurface::Cylinder(_))
                        ) | (
                            Some(ocad_geom::AnalyticSurface::Sphere(_)),
                            Some(ocad_geom::AnalyticSurface::Sphere(_))
                        )
                    );
                    if !same_domain {
                        return Err(BoolError::DegenerateContact(format!(
                            "coincident surfaces: faces {face_a:?} (A) and {face_b:?} (B)"
                        )));
                    }
                    for (edge_side, edge_face) in [(Side::A, face_a), (Side::B, face_b)] {
                        let own = edge_side.body(a, b);
                        let host = match edge_side {
                            Side::A => (Side::B, face_b),
                            _ => (Side::A, face_a),
                        };
                        let Some(loops) = own.topo().face_loops(edge_face) else {
                            continue;
                        };
                        for uses in loops {
                            let mut edge_counts: BTreeMap<ocad_topo::EdgeId, usize> =
                                BTreeMap::new();
                            for use_ in &uses.uses {
                                *edge_counts.entry(use_.edge).or_default() += 1;
                            }
                            let mut seen_edges: BTreeSet<ocad_topo::EdgeId> = BTreeSet::new();
                            for use_ in &uses.uses {
                                if !sheet_pair
                                    && edge_counts.get(&use_.edge).copied().unwrap_or(0) > 1
                                {
                                    continue;
                                }
                                if !seen_edges.insert(use_.edge) {
                                    continue;
                                }
                                let geometry = edge_geometry(own, use_.edge)?;
                                if geometry.degenerated
                                    || (geometry.range.1 - geometry.range.0).abs() <= t.linear
                                {
                                    continue;
                                }
                                let section_curve = match &geometry.curve {
                                    Curve3::Line(l) => SectionCurve::Line(l.clone()),
                                    Curve3::Circle(c) => SectionCurve::Circle(c.clone()),
                                    _ => continue,
                                };
                                let section_curve = canonical_section(section_curve);
                                let window =
                                    arc_window(&section_curve, &geometry.curve, geometry.range);
                                let mut fixed_breaks = Vec::new();
                                if sheet_pair {
                                    for param in [geometry.range.0, geometry.range.1] {
                                        if let Ok(point) = geometry.curve.point(param)
                                            && let Some(raw) =
                                                raw_section_param(&section_curve, point, t)
                                        {
                                            fixed_breaks.push(raw);
                                        }
                                    }
                                }
                                if let Some(existing) = section_data
                                    .iter_mut()
                                    .find(|s| s.curve == section_curve && s.window == window)
                                {
                                    if !existing.faces.contains(&host) {
                                        existing.faces.push(host);
                                    }
                                    // A same-domain contributor makes the
                                    // whole section strict: its imprint
                                    // pieces ride faces' boundaries.
                                    existing.same_domain = true;
                                    existing.fixed_breaks.extend(fixed_breaks.clone());
                                    existing.tolerance = existing.tolerance.max(arc_tolerance(
                                        own,
                                        edge_face,
                                        host.0.body(a, b),
                                        host.1,
                                        t,
                                    ));
                                } else {
                                    section_data.push(SectionData {
                                        curve: section_curve,
                                        faces: vec![host],
                                        same_domain: true,
                                        reached: 0.0,
                                        window,
                                        fixed_breaks,
                                        tolerance: arc_tolerance(
                                            own,
                                            edge_face,
                                            host.0.body(a, b),
                                            host.1,
                                            t,
                                        ),
                                        nodes: Vec::new(),
                                    });
                                }
                            }
                        }
                    }
                }
                ocad_geomalgo::SurfacePairResult::Regions(_) => {
                    // The region boundary output only exists for the
                    // windowed section callers; the windowless boolean
                    // solve keeps the same-domain contact semantics.
                    return Err(BoolError::DegenerateContact(format!(
                        "coincident region: faces {face_a:?} (A) and {face_b:?} (B)"
                    )));
                }
                ocad_geomalgo::SurfacePairResult::Points(_) => {
                    return Err(BoolError::DegenerateContact(format!(
                        "point contact: faces {face_a:?} (A) and {face_b:?} (B)"
                    )));
                }
                ocad_geomalgo::SurfacePairResult::Tangent(curves)
                | ocad_geomalgo::SurfacePairResult::Curves(curves)
                | ocad_geomalgo::SurfacePairResult::Mixed { curves, points: _ } => {
                    let pair_tol = arc_tolerance(a, face_a, b, face_b, t);
                    let pair_nodes = match (
                        surface_a.analytic_primitive(),
                        surface_b.analytic_primitive(),
                    ) {
                        (Some(x), Some(y)) => {
                            ocad_geomalgo::cylinder_cylinder_ellipse_nodes(&x, &y, t)
                        }
                        _ => None,
                    };
                    for curve in curves {
                        let curve = canonical_section(curve);
                        let nodes = if matches!(curve, SectionCurve::Ellipse(_)) {
                            pair_nodes.map(|n| n.to_vec()).unwrap_or_default()
                        } else {
                            Vec::new()
                        };
                        // A curve shared by several faces of one operand
                        // (split walls) is one section with merged faces.
                        if let Some(existing) = section_data.iter_mut().find(|s| s.curve == curve) {
                            for pair in [(Side::A, face_a), (Side::B, face_b)] {
                                if !existing.faces.contains(&pair) {
                                    existing.faces.push(pair);
                                }
                            }
                            existing.tolerance = existing.tolerance.max(pair_tol);
                            for node in &nodes {
                                if !existing.nodes.iter().any(|p| (p - node).abs() <= t.linear) {
                                    existing.nodes.push(*node);
                                }
                            }
                            existing.reached = existing.reached.max(section_reached(
                                &existing.curve,
                                &existing.faces,
                                a,
                                b,
                                t,
                            ));
                        } else {
                            let reached = section_reached(
                                &curve,
                                &[(Side::A, face_a), (Side::B, face_b)],
                                a,
                                b,
                                t,
                            );
                            section_data.push(SectionData {
                                curve,
                                faces: vec![(Side::A, face_a), (Side::B, face_b)],
                                same_domain: false,
                                reached,
                                window: None,
                                fixed_breaks: Vec::new(),
                                tolerance: pair_tol,
                                nodes,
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
            if geometry.degenerated {
                continue;
            }
            for face in faces_of(other) {
                if !edge_face_boxes_overlap(own, edge, other, face, t) {
                    continue;
                }
                if let Ok(other_face) = other.face(face)
                    && edge_lies_on_surface(&other_face.surface, &geometry, t)
                {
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
    let mut piece_end_meta: Vec<PieceEndMeta> = Vec::new();
    let mut section_curves: Vec<SectionCurve> = Vec::new();
    let mut section_tolerances: Vec<f64> = Vec::new();
    let mut section_reached: Vec<f64> = Vec::new();
    let mut section_vertex_tols: Vec<f64> = Vec::new();
    for (index, section) in section_data.iter().enumerate() {
        let (mut breaks, boundary_candidates) = section_boundary_breaks(section, a, b, t)?;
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
        let domains = section_face_domains(a, b, section);
        let mut trimmed = trim_section(section, &breaks, a, b, t, &domains)?;
        for piece in &mut trimmed {
            piece.section = index;
            // The merged face list belongs to the whole curve; each piece
            // sits only on the faces its own midpoint lies in (the two
            // halves of a split wall carry disjoint faces).
            let mid_param = (piece.range.0 + piece.range.1) / 2.0;
            let mid = match &section.curve {
                SectionCurve::Line(l) => l.point(mid_param),
                SectionCurve::Circle(c) => c.point(mid_param),
                SectionCurve::Ellipse(e) => e.point(mid_param),
                SectionCurve::Parabola(par) => par.point(mid_param),
                SectionCurve::Hyperbola(hyp) => hyp.point(mid_param),
                SectionCurve::Spline(sp) => sp.point(mid_param).unwrap_or_default(),
            };
            let gate = t.linear.max(section.reached);
            piece.faces = section
                .faces
                .iter()
                .enumerate()
                .filter(|(i, (side, face))| {
                    let body = side.body(a, b);
                    if section.same_domain {
                        inside_face_strict(body, *face, mid, t)
                    } else {
                        inside_face_cached(
                            body,
                            *face,
                            mid,
                            gate,
                            domains.get(*i).and_then(|d| d.as_ref()),
                        )
                    }
                })
                .map(|(_, pair)| *pair)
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
            "section {index} {:?}: section.faces {:?} breaks {} {:?} kept {} ranges {:?} faces {:?}",
            section.curve,
            section.faces,
            breaks.len(),
            breaks,
            trimmed.len(),
            trimmed.iter().map(|p| p.range).collect::<Vec<_>>(),
            trimmed.iter().map(|p| p.faces.clone()).collect::<Vec<_>>(),
        );
        if !trimmed.is_empty() {
            section_curves.push(section.curve.clone());
            section_reached.push(section.reached);
            let vertex_tol = section
                .faces
                .iter()
                .map(|(side, face)| face_tolerance(side.body(a, b), *face, t))
                .fold(t.linear, f64::max);
            section_vertex_tols.push(vertex_tol);
            section_tolerances.push(vertex_tol.max(t.linear));
            // Re-index into the compacted curve table.
            let curve_index = section_curves.len() - 1;
            for piece in &mut trimmed {
                piece.section = curve_index;
            }
            let periodic_curve = matches!(
                section.curve,
                SectionCurve::Circle(_) | SectionCurve::Ellipse(_)
            );
            let duplicate_tol = curve_vertex_duplicate_tolerance(t);
            let base_tol = section_vertex_tols
                .last()
                .copied()
                .unwrap_or(t.linear)
                .max(reference_confusion(t));
            for piece in &mut trimmed {
                let mut meta = ((piece.ends.0, base_tol), (piece.ends.1, base_tol));
                for which in 0..2usize {
                    let param = if which == 0 {
                        piece.range.0
                    } else {
                        piece.range.1
                    };
                    let curve_end = if which == 0 {
                        piece.ends.0
                    } else {
                        piece.ends.1
                    };
                    let mut best: Option<(Point3<f64>, f64)> = None;
                    for &(bparam, bpoint, btol) in &boundary_candidates {
                        let param_diff = if periodic_curve {
                            let tau = std::f64::consts::TAU;
                            let a = param.rem_euclid(tau);
                            let b = bparam.rem_euclid(tau);
                            let diff = (a - b).abs();
                            diff.min(tau - diff)
                        } else {
                            (param - bparam).abs()
                        };
                        if param_diff > duplicate_tol {
                            continue;
                        }
                        let replace = best.is_none_or(|(bp, _)| {
                            (curve_end - bpoint).norm() < (curve_end - bp).norm()
                        });
                        if replace {
                            best = Some((bpoint, btol));
                        }
                    }
                    if let Some((bpoint, btol)) = best {
                        let actual_tol = btol.max((curve_end - bpoint).norm()).max(base_tol);
                        if which == 0 {
                            piece.ends.0 = bpoint;
                            meta.0 = (bpoint, actual_tol);
                        } else {
                            piece.ends.1 = bpoint;
                            meta.1 = (bpoint, actual_tol);
                        }
                    }
                }
                piece_end_meta.push(meta);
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

    // Stage 2: global vertex pool + piece tables. The pool welds at the
    // BREP tolerance scale: original shared vertices re-evaluated from
    // adjacent edge curves can differ by a few ulps above the strict
    // linear tolerance while staying inside each edge's own tolerance.
    let mut split = Split::default();
    let confusion = reference_confusion(t);
    let pool_t = Tolerances {
        linear: confusion,
        angular: t.angular,
    };
    for side in [Side::A, Side::B] {
        let own = side.body(a, b);
        for vertex in vertices_of(own) {
            let p = vertex_point(own, vertex)?;
            split.vertex(p, &pool_t);
        }
    }
    split.section_curves = section_curves;
    split.section_tolerances = section_tolerances;
    split.section_reached = section_reached;
    for (mut piece, meta) in pieces.into_iter().zip(piece_end_meta) {
        let vertex_tol = section_vertex_tols
            .get(piece.section)
            .copied()
            .unwrap_or(confusion)
            .max(confusion);
        let piece_t = Tolerances {
            linear: vertex_tol,
            angular: t.angular,
        };
        let end0 = split.vertex_with_tolerance(meta.0.0, meta.0.1.max(vertex_tol), &piece_t);
        let end1 = split.vertex_with_tolerance(meta.1.0, meta.1.1.max(vertex_tol), &piece_t);
        piece.ends = (meta.0.0, meta.1.0);
        piece.ends_v = (end0, end1);
        split.sections.push(piece);
    }
    for side in [Side::A, Side::B] {
        let own = side.body(a, b);
        for edge in edges_of(own) {
            let geometry = edge_geometry(own, edge)?;
            if geometry.degenerated {
                let vertex = own.topo().edge_start(edge).ok_or(BoolError::Missing)?;
                let p = vertex_point(own, vertex)?;
                let end = split.vertex(p, &pool_t);
                split.edges.push(EdgePiece {
                    curve: geometry.curve.clone(),
                    edge,
                    side,
                    range: geometry.range,
                    ends: (end, end),
                    tolerance: geometry.tolerance.max(pool_t.linear),
                });
                continue;
            }
            // The piece ranges saturate into the curve's own domain: the
            // dumps' edge ranges can carry one rounding step past the
            // carried knots, and the endpoint evaluations must land on
            // the curve (the reference's MakeEdge tolerates the same
            // PConfusion slack instead of rewriting the stored range).
            let (dom_lo, dom_hi) = geometry.curve.domain();
            let clamp_domain = matches!(
                geometry.curve,
                Curve3::Spline(_) | Curve3::Trimmed(_) | Curve3::Offset(_)
            );
            let sat = |x: f64| -> f64 {
                if clamp_domain && dom_lo.is_finite() && dom_hi.is_finite() {
                    x.clamp(dom_lo, dom_hi)
                } else {
                    x
                }
            };
            let mut params = vec![sat(geometry.range.0), sat(geometry.range.1)];
            // Cut params ride the edge's declared range (the reference's
            // split-edge construction keeps pave params in the edge
            // range): a degenerated edge's zero range absorbs them all.
            let (rlo, rhi) = (geometry.range.0, geometry.range.1);
            params.extend(
                edge_cuts
                    .get(&(side, edge))
                    .into_iter()
                    .flatten()
                    .map(|x| x.clamp(rlo, rhi)),
            );
            params.sort_by(|x, y| x.total_cmp(y));
            dedup_params(&mut params, t);
            let edge_start_point = own
                .topo()
                .edge_start(edge)
                .and_then(|vertex| vertex_point(own, vertex).ok());
            let edge_end_point = own
                .topo()
                .edge_end(edge)
                .and_then(|vertex| vertex_point(own, vertex).ok());
            for pair in params.windows(2) {
                let point_at_edge_param = |param: f64| -> Result<Point3<f64>, BoolError> {
                    if (param - geometry.range.0).abs() <= t.linear {
                        if let Some(p) = edge_start_point {
                            return Ok(p);
                        }
                    }
                    if (param - geometry.range.1).abs() <= t.linear {
                        if let Some(p) = edge_end_point {
                            return Ok(p);
                        }
                    }
                    geometry.curve.point(param).map_err(|_| BoolError::Missing)
                };
                let p0 = point_at_edge_param(pair[0])?;
                let p1 = point_at_edge_param(pair[1])?;
                let end0 = split.vertex(p0, &pool_t);
                let end1 = split.vertex(p1, &pool_t);
                split.edges.push(EdgePiece {
                    curve: geometry.curve.clone(),
                    edge,
                    side,
                    range: (pair[0], pair[1]),
                    ends: (end0, end1),
                    tolerance: geometry.tolerance.max(pool_t.linear),
                });
            }
        }
    }
    Ok(split)
}

/// The reference curve-vertex duplicate tolerance
/// (1000 times the reference parametric confusion).
fn curve_vertex_duplicate_tolerance(t: &Tolerances) -> f64 {
    1000.0 * t.linear
}

/// The reference line-constructor domain tolerance
/// (35 times the reference parametric confusion).
fn line_constructor_tolerance(t: &Tolerances) -> f64 {
    35.0 * t.linear
}

/// The reference geometric confusion tolerance
/// (100 times the reference parametric confusion).
fn reference_confusion(t: &Tolerances) -> f64 {
    100.0 * t.linear
}

fn section_curve_point(curve: &SectionCurve, param: f64) -> Point3<f64> {
    match curve {
        SectionCurve::Line(line) => line.point(param),
        SectionCurve::Circle(circle) => circle.point(param),
        SectionCurve::Ellipse(ellipse) => ellipse.point(param),
        SectionCurve::Parabola(parabola) => parabola.point(param),
        SectionCurve::Hyperbola(hyperbola) => hyperbola.point(param),
        SectionCurve::Spline(spline) => spline.point(param).unwrap_or_default(),
    }
}

/// Breaks of one section curve against the boundary edges of both faces:
/// each face boundary arc is intersected with the other face's support
/// quadric (the reference arc-on-boundary search), and the exact boundary
/// point is projected onto the section curve (the reference line fit).
fn section_boundary_breaks(
    section: &SectionData,
    a: &Body,
    b: &Body,
    t: &Tolerances,
) -> Result<BoundaryBreaks, BoolError> {
    let mut breaks = Vec::new();
    let mut boundary = Vec::new();
    let tol_arc = section.tolerance.max(t.linear);
    if section.same_domain {
        // A same-domain section is the partner's boundary imprint: trim it
        // against the host faces' boundary edges by edge/edge intersection
        // (the reference PaveFiller's edge-edge stage for same-domain faces).
        for (side, face) in &section.faces {
            let body = side.body(a, b);
            let Some(loops) = body.topo().face_loops(*face) else {
                continue;
            };
            let sheet_pair =
                a.solid_faces(SolidId(0)).is_err() || b.solid_faces(SolidId(0)).is_err();
            let periodic = sheet_pair
                && body.face(*face).ok().is_some_and(|geometry| {
                    let (period_u, period_v) =
                        ocad_topoalgo::projection::surface_periods(&geometry.surface);
                    period_u > 0.0 || period_v > 0.0
                });
            for uses in loops {
                let mut edge_uses: BTreeMap<ocad_topo::EdgeId, usize> = BTreeMap::new();
                for use_ in &uses.uses {
                    *edge_uses.entry(use_.edge).or_default() += 1;
                }
                for use_ in &uses.uses {
                    if !periodic && edge_uses.get(&use_.edge).copied().unwrap_or(0) > 1 {
                        continue;
                    }
                    let geometry = edge_geometry(body, use_.edge)?;
                    if geometry.degenerated
                        || (geometry.range.1 - geometry.range.0).abs() <= t.linear
                    {
                        continue;
                    }
                    let points = match (&section.curve, &geometry.curve) {
                        (
                            SectionCurve::Spline(_)
                            | SectionCurve::Ellipse(_)
                            | SectionCurve::Parabola(_)
                            | SectionCurve::Hyperbola(_),
                            _,
                        )
                        | (
                            _,
                            Curve3::Spline(_)
                            | Curve3::Ellipse(_)
                            | Curve3::Parabola(_)
                            | Curve3::Hyperbola(_),
                        ) => {
                            sampled_pair_points(&section.curve, &geometry.curve, geometry.range, t)
                        }
                        (SectionCurve::Line(_), Curve3::Line(_)) => {
                            let line_t = Tolerances {
                                linear: t.linear,
                                angular: t.angular.max(1.0e-8),
                            };
                            hit_points(ocad_geomalgo::curve_curve(
                                &section_lc(&section.curve)?,
                                &edge_lc(&geometry.curve)?,
                                &line_t,
                            ))
                        }
                        _ => hit_points(ocad_geomalgo::curve_curve(
                            &section_lc(&section.curve)?,
                            &edge_lc(&geometry.curve)?,
                            t,
                        )),
                    };
                    for point in points {
                        let Some(edge_param) = param_on_edge(&geometry, point, t) else {
                            continue;
                        };
                        let Ok(boundary_point) = geometry.curve.point(edge_param) else {
                            continue;
                        };
                        if let Some(raw) = raw_section_param(&section.curve, point, t) {
                            let curve_point = section_curve_point(&section.curve, raw);
                            let distance = (curve_point - boundary_point).norm();
                            breaks.push(raw);
                            boundary.push((raw, boundary_point, tol_arc.max(distance)));
                        }
                    }
                }
            }
        }
        breaks.extend(section.fixed_breaks.iter().copied());
        breaks.extend(section.nodes.iter().copied());
        return Ok((breaks, boundary));
    }
    let root_t = Tolerances {
        linear: tol_arc,
        angular: t.angular.max(1.0e-8),
    };
    let point_on_surface = |surface: &Surface, point: Point3<f64>| -> bool {
        let Ok((u, v)) = ocad_topoalgo::surface_to_uv(surface, point) else {
            return false;
        };
        surface
            .point(u, v)
            .is_ok_and(|foot| (foot - point).norm() <= tol_arc)
    };
    for (own_index, (side, face)) in section.faces.iter().enumerate() {
        let own = side.body(a, b);
        let Some(loops) = own.topo().face_loops(*face) else {
            continue;
        };
        for (other_index, (other_side, other_face)) in section.faces.iter().enumerate() {
            if own_index == other_index || side == other_side {
                continue;
            }
            let other = other_side.body(a, b);
            let other_surface = &other
                .face(*other_face)
                .map_err(|_| BoolError::Missing)?
                .surface;
            for uses in loops.iter() {
                for use_ in &uses.uses {
                    let geometry = edge_geometry(own, use_.edge)?;
                    if geometry.degenerated
                        || (geometry.range.1 - geometry.range.0).abs() <= t.linear
                    {
                        continue;
                    }
                    let mut points: Vec<Point3<f64>> =
                        curve_surface_hits(&geometry, other_surface, &root_t)?
                            .into_iter()
                            .map(|(_, point)| point)
                            .collect();
                    for param in [geometry.range.0, geometry.range.1] {
                        if let Ok(point) = geometry.curve.point(param)
                            && point_on_surface(other_surface, point)
                            && !points.iter().any(|q| (*q - point).norm() <= tol_arc)
                        {
                            points.push(point);
                        }
                    }
                    for point in points {
                        if let Some(raw) = raw_section_param(&section.curve, point, &root_t) {
                            let curve_point = section_curve_point(&section.curve, raw);
                            let distance = (curve_point - point).norm();
                            breaks.push(raw);
                            boundary.push((raw, point, tol_arc.max(distance)));
                        }
                    }
                }
            }
        }
    }
    breaks.extend(section.fixed_breaks.iter().copied());
    breaks.extend(section.nodes.iter().copied());
    Ok((breaks, boundary))
}

/// The intersection points of two generic curves (the closed-form
/// curve-curve tier hosts lines and circles only): a span-scaled
/// sample pairing brackets each crossing, then a least-norm Newton on
/// the two parameters refines it; candidates surviving within the
/// linear tolerance dedup by position.
fn sampled_pair_points(
    a: &SectionCurve,
    b: &Curve3,
    b_range: (f64, f64),
    t: &Tolerances,
) -> Vec<Point3<f64>> {
    let a_curve = match a {
        SectionCurve::Line(l) => Curve3::Line(l.clone()),
        SectionCurve::Circle(c) => Curve3::Circle(c.clone()),
        SectionCurve::Ellipse(e) => Curve3::Ellipse(e.clone()),
        SectionCurve::Parabola(p) => Curve3::Parabola(p.clone()),
        SectionCurve::Hyperbola(h) => Curve3::Hyperbola(h.clone()),
        SectionCurve::Spline(s) => Curve3::Spline(s.clone()),
    };
    let sample = |curve: &Curve3, window: (f64, f64)| -> (Vec<Point3<f64>>, Vec<f64>) {
        let domain = window;
        let spans = match curve {
            Curve3::Spline(s) => s.knots().len().saturating_sub(1),
            _ => 1,
        };
        let n = (spans * 4).clamp(32, 256);
        let mut points = Vec::with_capacity(n + 1);
        let mut params = Vec::with_capacity(n + 1);
        for k in 0..=n {
            let u = domain.0 + (domain.1 - domain.0) * k as f64 / n as f64;
            if let Ok(p) = curve.point(u) {
                points.push(p);
                params.push(u);
            }
        }
        (points, params)
    };
    let (a_pts, _a_params) = sample(&a_curve, a_curve.domain());
    let (b_pts, _b_params) = sample(b, b_range);
    if a_pts.is_empty() || b_pts.is_empty() {
        return Vec::new();
    }
    // The coarse pairing radius: both curves' sample pitches (a
    // crossing wider than a pitch pair still shows as a minimum, the
    // refinement handles the approach).
    let spacing = |pts: &[Point3<f64>]| -> f64 {
        let mut total = 0.0;
        for pair in pts.windows(2) {
            total += (pair[1] - pair[0]).norm();
        }
        total / (pts.len().saturating_sub(1)) as f64
    };
    let radius = spacing(&a_pts).max(spacing(&b_pts)) * 2.0;
    // Candidate seeds: sample pairs within the radius.
    let a_domain = a_curve.domain();
    let b_domain = b_range;
    let refine = |u0: f64, v0: f64| -> Option<(f64, f64, Point3<f64>)> {
        let (mut u, mut v) = (u0, v0);
        // Damped descent on the pair distance: the least-norm Newton
        // step, capped at half the current residual (the rank-deficient
        // near-parallel stretches take huge undamped jumps), with the
        // best iterate kept for the return.
        let mut best = (u, v, f64::INFINITY, None::<Point3<f64>>);
        for _ in 0..40 {
            let (Ok(pa), Ok(pb)) = (a_curve.point(u), b.point(v)) else {
                break;
            };
            let r = pa - pb;
            let norm = r.norm();
            if norm < best.2 {
                best = (u, v, norm, Some(pa));
            }
            if norm <= t.linear {
                return Some((u, v, pa));
            }
            let (Ok(du_a), Ok(du_b)) = (a_curve.derivative(u), b.derivative(v)) else {
                break;
            };
            // Least-norm step: du = (J^T J)^-1 (-J^T r) with J = [a', -b'].
            let j00 = du_a.x;
            let j01 = -du_b.x;
            let j10 = du_a.y;
            let j11 = -du_b.y;
            let j20 = du_a.z;
            let j21 = -du_b.z;
            let m00 = j00 * j00 + j10 * j10 + j20 * j20;
            let m01 = j00 * j01 + j10 * j11 + j20 * j21;
            let m11 = j01 * j01 + j11 * j11 + j21 * j21;
            let det = m00 * m11 - m01 * m01;
            if det.abs() <= 1.0e-30 {
                break;
            }
            let x0 = -(j00 * r.x + j10 * r.y + j20 * r.z);
            let x1 = -(j01 * r.x + j11 * r.y + j21 * r.z);
            let s0 = (m11 * x0 - m01 * x1) / det;
            let s1 = (m00 * x1 - m01 * x0) / det;
            let scale = (0.5 * norm) / (s0 * s0 + s1 * s1).sqrt().max(1.0e-30);
            let cap = scale.min(1.0);
            u = (u + s0 * cap).clamp(a_domain.0, a_domain.1);
            v = (v + s1 * cap).clamp(b_domain.0, b_domain.1);
        }
        if best.2 <= t.linear {
            best.3.map(|p| (best.0, best.1, p))
        } else {
            None
        }
    };
    let mut out: Vec<Point3<f64>> = Vec::new();
    let nearest: Vec<(usize, f64)> = a_pts
        .iter()
        .map(|pa| {
            let mut best_j = 0usize;
            let mut best_d = f64::INFINITY;
            for (j, q) in b_pts.iter().enumerate() {
                let d = (q - pa).norm();
                if d < best_d {
                    best_d = d;
                    best_j = j;
                }
            }
            (best_j, best_d)
        })
        .collect();
    // Coincident/near-coincident stretches: a continuum of refined points
    // is noise; emit only the stretch ends. The sample-to-sample distance
    // is too coarse on offset grids, so confirm with the exact curve
    // projection for the candidate seeds.
    let overlap_tol = t.linear.max(1.0e-7) * 10.0;
    let near: Vec<bool> = nearest
        .iter()
        .enumerate()
        .map(|(i, &(_, d))| {
            if d > radius {
                return false;
            }
            ocad_geom::project::curve_closest_point(b, b_range, a_pts[i])
                .is_ok_and(|(_, exact)| exact <= overlap_tol)
        })
        .collect();
    let mut coincident = vec![false; a_pts.len()];
    let mut i = 0usize;
    while i < a_pts.len() {
        if !near[i] {
            i += 1;
            continue;
        }
        let start = i;
        while i + 1 < a_pts.len() && near[i + 1] {
            i += 1;
        }
        let end = i;
        if end - start >= 2 {
            for c in &mut coincident[start..=end] {
                *c = true;
            }
            for k in [start, end] {
                let p = a_pts[k];
                if !out.iter().any(|q| (*q - p).norm() <= t.linear * 4.0) {
                    out.push(p);
                }
            }
        }
        i += 1;
    }
    for i in 0..a_pts.len() {
        if coincident[i] {
            continue;
        }
        let (best_j, best_d) = nearest[i];
        if best_d > radius {
            continue;
        }
        let fa = i as f64 / (a_pts.len() - 1).max(1) as f64;
        let ua = a_domain.0 + (a_domain.1 - a_domain.0) * fa;
        let fb = best_j as f64 / (b_pts.len() - 1).max(1) as f64;
        let vb = b_domain.0 + (b_domain.1 - b_domain.0) * fb;
        let Some((_, _, p)) = refine(ua, vb) else {
            continue;
        };
        if !out.iter().any(|q| (q - p).norm() <= t.linear * 4.0) {
            out.push(p);
        }
    }
    out
}

/// World points carried by one curve-curve hit.
fn hit_points(hit: ocad_geomalgo::CurveCurveHit) -> Vec<Point3<f64>> {
    match hit {
        ocad_geomalgo::CurveCurveHit::None | ocad_geomalgo::CurveCurveHit::Overlap => Vec::new(),
        ocad_geomalgo::CurveCurveHit::Point(p) => vec![p.point],
        ocad_geomalgo::CurveCurveHit::Two(both) => both.iter().map(|p| p.point).collect(),
    }
}

fn section_lc(curve: &SectionCurve) -> Result<ocad_geomalgo::LineOrCircle<'_>, BoolError> {
    match curve {
        SectionCurve::Line(l) => Ok(ocad_geomalgo::curve_curve::LineOrCircle::Line(l)),
        SectionCurve::Circle(c) => Ok(ocad_geomalgo::curve_curve::LineOrCircle::Circle(c)),
        // Conic and spline sections ride the swept-pair marches now; the
        // generic (sampled) boundary-break arm they need is the next
        // slice's entry point — honest rejection until it lands.
        SectionCurve::Ellipse(_)
        | SectionCurve::Parabola(_)
        | SectionCurve::Hyperbola(_)
        | SectionCurve::Spline(_) => Err(BoolError::UnsupportedGeometry(
            "spline sections in the boolean path".into(),
        )),
    }
}

fn edge_lc(curve: &Curve3) -> Result<ocad_geomalgo::LineOrCircle<'_>, BoolError> {
    match curve {
        Curve3::Line(l) => Ok(ocad_geomalgo::curve_curve::LineOrCircle::Line(l)),
        Curve3::Circle(c) => Ok(ocad_geomalgo::curve_curve::LineOrCircle::Circle(c)),
        // Spline and conic operand edges ride the swept-pair marches
        // now; the generic (sampled) boundary-break arm they need is the
        // next slice's entry point — honest rejection until it lands.
        Curve3::Ellipse(_) | Curve3::Parabola(_) | Curve3::Hyperbola(_) | Curve3::Spline(_) => Err(
            BoolError::UnsupportedGeometry("spline edges in the boolean path".into()),
        ),
        // A trimmed carrier keeps its basis parameterization; the edge
        // carries the effective range, so the closed-form tier reads the
        // basis directly.
        Curve3::Trimmed(trimmed) => edge_lc(&trimmed.basis),
        Curve3::Offset(_) => Err(BoolError::UnsupportedGeometry(
            "compound edge carriers in the boolean path".into(),
        )),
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
        SectionCurve::Ellipse(e) => {
            let major = e.major_radius();
            let minor = e.minor_radius();
            if !(major.is_finite() && minor.is_finite() && major > 0.0 && minor > 0.0) {
                return None;
            }
            let rel = p - e.center();
            let cx = rel.dot(&e.x_dir()) / major;
            let sy = rel.dot(&e.y_dir()) / minor;
            let param = ocad_math::deterministic::atan2(sy, cx).rem_euclid(std::f64::consts::TAU);
            ((e.point(param) - p).norm() <= t.linear).then_some(param)
        }
        // March-carried spline sections: the projection the conic arms
        // never needed (sampled bracket + Newton onto the carrier).
        SectionCurve::Spline(sp) => {
            let foot = project_on_curve(&Curve3::Spline(sp.clone()), sp.domain(), p, t)?;
            let on = (sp.point(foot).ok()? - p).norm() <= t.linear;
            on.then_some(foot)
        }
        SectionCurve::Parabola(_) | SectionCurve::Hyperbola(_) => None,
    }
}

/// The closest parameter of a world point on a generic curve (the
/// projection the closed forms answer in their own algebra): a
/// span-scaled sample bracket, then Newton on the squared distance
/// with the iterate clamped into the domain. `None` when the foot
/// lands beyond `tol` of the point.
fn project_on_curve(
    curve: &Curve3,
    domain: (f64, f64),
    p: Point3<f64>,
    t: &Tolerances,
) -> Option<f64> {
    if domain.1 <= domain.0 {
        return None;
    }
    let spans = match curve {
        Curve3::Spline(s) => s.knots().len().saturating_sub(1),
        _ => 1,
    };
    let samples = (spans * 8).clamp(32, 512);
    let dist = |u: f64| -> Option<f64> { curve.point(u).ok().map(|q| (q - p).norm_squared()) };
    let mut best_u = domain.0;
    let mut best = dist(best_u)?;
    for k in 1..=samples {
        let u = domain.0 + (domain.1 - domain.0) * k as f64 / samples as f64;
        let value = dist(u)?;
        if value < best {
            best = value;
            best_u = u;
        }
    }
    // Newton on f(u) = 2 (c(u) - p) . c'(u), bracketed by the best
    // sample's neighborhood.
    let pitch = (domain.1 - domain.0) / samples as f64;
    let mut u = best_u;
    for _ in 0..24 {
        let c = curve.point(u).ok()?;
        let d1 = curve.derivative(u).ok()?;
        let f = (c - p).dot(&d1);
        let d2 = curve.second_derivative(u).ok()?;
        let fp = d1.dot(&d1) + (c - p).dot(&d2);
        if fp.abs() <= 1.0e-30 {
            break;
        }
        let step = (-f / fp).clamp(-pitch, pitch);
        u = (u + step).clamp(domain.0, domain.1);
        if step.abs() <= 1.0e-14 * (domain.1 - domain.0) {
            break;
        }
    }
    let foot = curve.point(u).ok()?;
    ((foot - p).norm() <= t.linear).then_some(u)
}

/// Trims one section curve at its breaks into pieces inside both faces.
fn trim_section(
    section: &SectionData,
    breaks: &[f64],
    a: &Body,
    b: &Body,
    t: &Tolerances,
    domains: &[Option<ocad_topoalgo::SweptFaceDomain>],
) -> Result<Vec<SectionPiece>, BoolError> {
    let curve = &section.curve;
    let point_at = |param: f64| match curve {
        SectionCurve::Line(l) => l.point(param),
        SectionCurve::Circle(c) => c.point(param),
        SectionCurve::Ellipse(e) => e.point(param),
        SectionCurve::Parabola(par) => par.point(param),
        SectionCurve::Hyperbola(hyp) => hyp.point(param),
        SectionCurve::Spline(sp) => sp.point(param).unwrap_or_default(),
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
            // Conic/spline sections are intersection-command outputs;
            // the boolean trim path never sees them.
            SectionCurve::Ellipse(_)
            | SectionCurve::Parabola(_)
            | SectionCurve::Hyperbola(_)
            | SectionCurve::Spline(_) => *p,
        })
        .collect();
    cuts.sort_by(|x, y| x.total_cmp(y));
    dedup_params(&mut cuts, t);
    // Curve-derived probes gate at the section's reached tolerance.
    let gate = t.linear.max(section.reached);
    let inside_every = |param: f64| -> bool {
        inside_faces_gate(a, b, &section.faces, point_at(param), gate, domains)
    };
    match curve {
        SectionCurve::Parabola(_) | SectionCurve::Hyperbola(_) => {
            // The open conic sections carry no boolean trim window yet:
            // they contribute no pieces.
            return Ok(pieces);
        }
        SectionCurve::Circle(_) | SectionCurve::Ellipse(_) => {
            let tau = std::f64::consts::TAU;
            let radius = match curve {
                SectionCurve::Circle(circle) => circle.radius(),
                SectionCurve::Ellipse(ellipse) => ellipse.major_radius(),
                _ => 0.0,
            };
            // The reference line constructor rejects conic sections whose
            // radius is below the arc tolerance (RejectMicroCircle).
            if radius < line_constructor_tolerance(t) {
                return Ok(pieces);
            }
            let duplicate_tol = curve_vertex_duplicate_tolerance(t);
            let mut verts: Vec<f64> = breaks.iter().map(|param| param.rem_euclid(tau)).collect();
            // Circle and ellipse GLine vertices always include parameter 0
            // (and its 2*pi duplicate).
            verts.push(0.0);
            verts.sort_by(|x, y| x.total_cmp(y));
            verts.dedup_by(|a, b| (*a - *b).abs() <= duplicate_tol);
            if let (Some(first), Some(last)) = (verts.first().copied(), verts.last().copied())
                && first + tau - last <= duplicate_tol
            {
                verts.pop();
            }
            if let Some((w0, w1)) = section.window
                && w1 - w0 < tau - t.angular
            {
                let mut params = vec![w0, w1];
                for cut in &verts {
                    let k = ((w0 - *cut) / tau).ceil();
                    for delta in [0.0, 1.0] {
                        let candidate = *cut + (k + delta) * tau;
                        if candidate > w0 + duplicate_tol && candidate < w1 - duplicate_tol {
                            params.push(candidate);
                        }
                    }
                }
                params.sort_by(|x, y| x.total_cmp(y));
                params.dedup_by(|a, b| (*a - *b).abs() <= duplicate_tol);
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
                return Ok(pieces);
            }
            if verts.is_empty() {
                return Ok(pieces);
            }
            for i in 0..verts.len() {
                let a = verts[i];
                let b = if i + 1 < verts.len() {
                    verts[i + 1]
                } else {
                    verts[0] + tau
                };
                if b - a <= duplicate_tol {
                    continue;
                }
                let mid = 0.5 * (a + b);
                if inside_every(mid) {
                    pieces.push(SectionPiece {
                        section: usize::MAX,
                        range: (a, b),
                        ends: (point_at(a), point_at(b)),
                        ends_v: (usize::MAX, usize::MAX),
                        faces: section.faces.clone(),
                    });
                }
            }
        }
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
            if let Some((w0, w1)) = section.window {
                lo = lo.max(w0);
                hi = hi.min(w1);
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
        SectionCurve::Spline(sp) => {
            // The march sections carry chord-length domains; the window
            // is the carrier's own domain, cut at the breaks (the same
            // interval shape as the line arm) plus the membership
            // signature's bisected transitions: the march's stop points
            // sit off the face boundary (~1e-2 in this corpus), so the
            // boundary-pair refinement alone misses the true crossings
            // and the membership predicate decides where the curve
            // leaves the faces.
            let (lo, hi) = sp.domain();
            if hi <= lo {
                return Ok(pieces);
            }
            let mut params = vec![lo];
            params.extend(cuts.iter().copied().filter(|p| *p > lo && *p < hi));
            params.extend(membership_signature_cuts(sp, a, b, section, t, domains));
            params.push(hi);
            params.sort_by(|x, y| x.total_cmp(y));
            dedup_params(&mut params, t);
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
    }
    Ok(pieces)
}

/// The membership signature's cut parameters for one spline section:
/// a span-scaled sample scan of the bordering faces' membership along
/// the whole carrier domain, with a bisection at every inside/outside
/// transition refining the crossing to the linear tolerance. The trim
/// boundary the pair-intersection fast path cannot reach (its stop
/// points sit off the boundary) shows up here as an ordinary sign
/// change of the predicate.
fn membership_signature_cuts(
    sp: &ocad_geom::BSplineCurve,
    a: &Body,
    b: &Body,
    section: &SectionData,
    t: &Tolerances,
    domains: &[Option<ocad_topoalgo::SweptFaceDomain>],
) -> Vec<f64> {
    let (lo, hi) = sp.domain();
    if hi <= lo {
        return Vec::new();
    }
    let spans = sp.knots().len().saturating_sub(1);
    let n = (spans * 4).clamp(48, 256);
    let inside = |param: f64, domains: &[Option<ocad_topoalgo::SweptFaceDomain>]| -> Option<bool> {
        let p = sp.point(param).ok()?;
        for (i, (side, face)) in section.faces.iter().enumerate() {
            let body = side.body(a, b);
            let hit = match &domains[i] {
                Some(domain) => {
                    let surface = &body.face(*face).ok()?.surface;
                    let (u, v) = ocad_topoalgo::surface_to_uv(surface, p).ok()?;
                    // The off-surface gate rides the cached-domain path
                    // too (the projection's foot must carry the point;
                    // see `inside_face`).
                    if let Ok(foot) = ocad_topoalgo::uv_to_surface_point(surface, u, v) {
                        if (foot - p).norm() > t.linear.max(section.reached) {
                            return Some(false);
                        }
                    }
                    !matches!(
                        domain.classify(u, v, t),
                        Ok(ocad_topoalgo::DomainSide::Outside)
                    )
                }
                None => inside_face_gate(body, *face, p, t.linear.max(section.reached)),
            };
            if !hit {
                return Some(false);
            }
        }
        Some(true)
    };
    let mut cuts = Vec::new();
    let mut prev = lo;
    let mut prev_inside = inside(lo, domains);
    for k in 1..=n {
        let param = lo + (hi - lo) * k as f64 / n as f64;
        let Some(current_inside) = inside(param, domains) else {
            // An unevaluable sample cannot witness a transition; restart
            // the comparison from the next evaluable sample.
            prev = param;
            prev_inside = None;
            continue;
        };
        if prev_inside == Some(current_inside) || prev_inside.is_none() {
            prev = param;
            prev_inside = Some(current_inside);
            continue;
        }
        // Transition between prev (last evaluable state) and param:
        // bisect on the membership predicate to the tolerance.
        let mut outside = if prev_inside == Some(false) {
            (prev, param)
        } else {
            (param, prev)
        };
        let mut mid = (outside.0 + outside.1) / 2.0;
        while sp
            .point(outside.1)
            .is_ok_and(|q| sp.point(mid).is_ok_and(|m| (m - q).norm() > t.linear))
        {
            let inside_mid = inside(mid, domains);
            if inside_mid == Some(true) {
                outside.1 = mid;
            } else {
                outside.0 = mid;
            }
            mid = (outside.0 + outside.1) / 2.0;
        }
        cuts.push(mid);
        prev = param;
        prev_inside = Some(current_inside);
    }
    cuts
}

/// Query-independent face-domain caches for one section's bordering faces
/// when their carrier runs the sampled chain machinery.
fn section_face_domains(
    a: &Body,
    b: &Body,
    section: &SectionData,
) -> Vec<Option<ocad_topoalgo::SweptFaceDomain>> {
    section
        .faces
        .iter()
        .map(|(side, face)| {
            let body = side.body(a, b);
            ocad_topoalgo::SweptFaceDomain::new(body, *face).ok()
        })
        .collect()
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
/// side (a section piece sits on one half of a split wall, not on all),
/// gating at a caller-supplied off-surface distance (the section's
/// reached tolerance for curve-derived probes).
fn inside_faces_gate(
    a: &Body,
    b: &Body,
    faces: &[(Side, FaceId)],
    point: Point3<f64>,
    gate: f64,
    domains: &[Option<ocad_topoalgo::SweptFaceDomain>],
) -> bool {
    let mut saw_side = false;
    for side in [Side::A, Side::B] {
        let has_side = faces.iter().any(|(s, _)| *s == side);
        if !has_side {
            continue;
        }
        saw_side = true;
        let own = side.body(a, b);
        let hit = faces.iter().enumerate().any(|(i, (s, face))| {
            if *s != side {
                return false;
            }
            inside_face_cached(
                own,
                *face,
                point,
                gate,
                domains.get(i).and_then(|d| d.as_ref()),
            )
        });
        if !hit {
            return false;
        }
    }
    saw_side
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
/// The point's uv on the face, unwrapped onto the cylinder wall's own
/// branch (the seam vertices' raw u carries ± whole-period noise).
fn face_uv_on_branch(body: &Body, face: FaceId, point: Point3<f64>) -> Option<(f64, f64)> {
    let geometry = body.face(face).ok()?;
    let (u, v) = ocad_topoalgo::surface_to_uv(&geometry.surface, point).ok()?;
    let u = if matches!(geometry.surface, Surface::Cylinder(_)) {
        unwrap_near(u, cylinder_face_u_base(body, face))
    } else {
        u
    };
    Some((u, v))
}

pub(crate) fn inside_face(body: &Body, face: FaceId, point: Point3<f64>, t: &Tolerances) -> bool {
    inside_face_gate(body, face, point, t.linear)
}

/// [`inside_face`] at a caller-supplied off-surface gate: points derived
/// from a march-interpolated section sit deflection-scale off the true
/// surfaces, so their membership gates at the curve's reached tolerance
/// (the reference's ComputeTolerance) instead of the point-coincidence
/// tolerance.
fn inside_face_gate(body: &Body, face: FaceId, point: Point3<f64>, gate: f64) -> bool {
    inside_face_with(body, face, point, gate, None)
}

/// The cached-domain face membership: same off-surface gate and uv query
/// as [`inside_face_gate`], reusing a prebuilt chain table when the carrier
/// has one.
fn inside_face_cached(
    body: &Body,
    face: FaceId,
    point: Point3<f64>,
    gate: f64,
    domain: Option<&ocad_topoalgo::SweptFaceDomain>,
) -> bool {
    inside_face_with(body, face, point, gate, domain)
}

fn inside_face_with(
    body: &Body,
    face: FaceId,
    point: Point3<f64>,
    gate: f64,
    domain: Option<&ocad_topoalgo::SweptFaceDomain>,
) -> bool {
    let Some((u, v)) = face_uv_on_branch(body, face, point) else {
        return false;
    };
    let Ok(geometry) = body.face(face) else {
        return false;
    };
    // Off-surface rejection (the reference's IsPointInFace distance gate):
    // the projection's foot must carry the point. A march section's end
    // past the carrier's natural extent projects into the trimmed domain
    // but sits far off the surface - without the gate such a point reads
    // Inside and the section's true boundary crossings never bisect.
    if let Ok(foot) = ocad_topoalgo::uv_to_surface_point(&geometry.surface, u, v) {
        if (foot - point).norm() > gate {
            return false;
        }
    }
    let t = Tolerances {
        linear: gate,
        angular: Tolerances::spike().angular,
    };
    let side = match domain {
        Some(domain) => domain.classify(u, v, &t),
        None => ocad_topoalgo::point_in_domain(body, face, u, v, &t),
    };
    !matches!(side, Ok(ocad_topoalgo::DomainSide::Outside))
}

/// The strict companion of [`inside_face`]: the face's trimmed domain
/// *interior* only. Same-domain sections ride the partner's boundary, and
/// a piece landing on the host's own boundary would duplicate the
/// boundary ring in the arrangement instead of splitting its interior.
fn inside_face_strict(body: &Body, face: FaceId, point: Point3<f64>, t: &Tolerances) -> bool {
    let Some((u, v)) = face_uv_on_branch(body, face, point) else {
        return false;
    };
    matches!(
        ocad_topoalgo::point_in_domain(body, face, u, v, t),
        Ok(ocad_topoalgo::DomainSide::Inside)
    )
}

/// Edge-face hit parameters (slice: line-plane, line-cylinder,
/// circle-plane).
/// Whether every sampled point of an edge lies on the carrier surface
/// (the coincident-carrier edge-contact case: the edge contributes an
/// imprint section, not transversal edge-face hits).
fn edge_lies_on_surface(surface: &Surface, edge: &EdgeGeometry, t: &Tolerances) -> bool {
    let tol = (t.linear * 1000.0).max(1.0e-7);
    for k in 0..=4 {
        let param = ocad_topoalgo::projection::parameter_at(edge.range, k, 4);
        let Ok(p) = edge.curve.point(param) else {
            return false;
        };
        let Ok((u, v)) = ocad_topoalgo::surface_to_uv(surface, p) else {
            return false;
        };
        let Ok(q) = surface.point(u, v) else {
            return false;
        };
        if (q - p).norm() > tol {
            return false;
        }
    }
    true
}

/// Raw intersections of one edge curve with one support surface (no face
/// domain filter). This is the curve/surface root search the reference
/// runs on a face boundary arc against the other face's support quadric
/// (docs/tech-selection.md §176): exact closed forms where the carriers
/// allow them, the implicit level root finder otherwise.
fn curve_surface_hits(
    geometry: &EdgeGeometry,
    surface: &Surface,
    t: &Tolerances,
) -> Result<Vec<(f64, Point3<f64>)>, BoolError> {
    let mut hits: Vec<(f64, Point3<f64>)> = Vec::new();
    let range = geometry.range;
    let mut push = |param: f64, q: Point3<f64>| {
        if !param.is_finite() {
            return;
        }
        if hits
            .iter()
            .any(|(existing, _)| (existing - param).abs() <= t.linear)
        {
            return;
        }
        hits.push((param, q));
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
            let w = line.point(0.0) - cyl.origin();
            let d = line.derivative();
            let dw = d - d.dot(&cyl.axis()) * cyl.axis();
            let ww = w - w.dot(&cyl.axis()) * cyl.axis();
            let qa = dw.norm_squared();
            let qb = 2.0 * dw.dot(&ww);
            let qc = ww.norm_squared() - cyl.radius() * cyl.radius();
            if qa > t.linear * t.linear {
                let disc = qb * qb - 4.0 * qa * qc;
                let s0 = -qb / (2.0 * qa);
                let min_value = qa * s0 * s0 + qb * s0 + qc;
                let tangent_band = 2.0 * cyl.radius() * t.linear + t.linear * t.linear;
                if disc >= 0.0 {
                    let root = disc.sqrt();
                    for s in [(-qb - root) / (2.0 * qa), (-qb + root) / (2.0 * qa)] {
                        push(s, line.point(s));
                    }
                } else if min_value <= tangent_band {
                    push(s0, line.point(s0));
                }
            }
        }
        (Curve3::Circle(circle), Surface::Cylinder(cyl)) => {
            // A circle in a plane perpendicular to the cylinder axis keeps a
            // constant axis distance: it lies on the carrier or misses it.
            if circle.normal().cross(&cyl.axis()).norm() > t.angular {
                let analytic = surface
                    .analytic()
                    .ok_or_else(|| BoolError::UnsupportedGeometry("analytic face".into()))?;
                implicit_polling_hits(&geometry.curve, geometry.range, &analytic, &mut push, t)?;
            }
        }
        (Curve3::Circle(circle), Surface::Plane(plane)) => {
            // n . radial(theta) = n_u cos(theta) + n_v sin(theta) = offset.
            let n = plane.normal();
            let offset = (circle.center() - plane.origin()).dot(&n);
            let n_u = n.dot(&circle.x_dir());
            let n_v = n.dot(&circle.y_dir());
            let n_perp = (n_u * n_u + n_v * n_v).sqrt();
            if n_perp > t.angular {
                let ratio = offset / (circle.radius() * n_perp);
                let tangent_band = t.linear / (circle.radius() * n_perp).max(t.linear);
                if ratio.abs() <= 1.0 + tangent_band {
                    let base = ocad_math::deterministic::acos(ratio.clamp(-1.0, 1.0));
                    let phi = ocad_math::deterministic::atan2(n_v, n_u);
                    for angle in [phi + base, phi - base] {
                        let wrapped = angle.rem_euclid(std::f64::consts::TAU);
                        push(wrapped, circle.point(wrapped));
                    }
                }
            }
        }
        (
            _,
            surface @ (Surface::Plane(_)
            | Surface::Cylinder(_)
            | Surface::Cone(_)
            | Surface::Sphere(_)
            | Surface::Torus(_)),
        ) => {
            let analytic = surface
                .analytic()
                .ok_or_else(|| BoolError::UnsupportedGeometry("analytic face".into()))?;
            implicit_polling_hits(&geometry.curve, geometry.range, &analytic, &mut push, t)?;
        }
        (_, surface @ (Surface::Extrusion(_) | Surface::Revolution(_) | Surface::Spline(_))) => {
            swept_face_hits(surface, &geometry.curve, geometry.range, &mut push, t)?;
        }
        _ => {
            return Err(BoolError::UnsupportedGeometry(format!(
                "edge-face pair with {surface:?}"
            )));
        }
    }
    let period = match &geometry.curve {
        Curve3::Circle(_) | Curve3::Ellipse(_) => Some(std::f64::consts::TAU),
        _ => None,
    };
    if let Some(period) = period {
        for (param, point) in &mut hits {
            let mid = 0.5 * (range.0 + range.1);
            let turns = ((mid - *param) / period).round();
            let shifted = *param + turns * period;
            if shifted >= range.0 - t.linear && shifted <= range.1 + t.linear {
                *param = shifted;
                if let Ok(p) = geometry.curve.point(shifted) {
                    *point = p;
                }
            }
        }
        hits.retain(|(param, _)| *param >= range.0 - t.linear && *param <= range.1 + t.linear);
    } else {
        hits.retain(|(param, _)| *param >= range.0 - t.linear && *param <= range.1 + t.linear);
    }
    Ok(hits)
}

fn edge_face_hits(
    geometry: &EdgeGeometry,
    other: &Body,
    face: FaceId,
    t: &Tolerances,
) -> Result<Vec<f64>, BoolError> {
    let surface = &other.face(face).map_err(|_| BoolError::Missing)?.surface;
    let (t0, t1) = geometry.range;
    let mut params = Vec::new();
    for (param, q) in curve_surface_hits(geometry, surface, t)? {
        if param > t0 + t.linear && param < t1 - t.linear && inside_face(other, face, q, t) {
            params.push(param);
        }
    }
    Ok(params)
}

/// The implicit level roots on a curve range: the reference boundary
/// search's all-roots shape (`math_FunctionAllRoots` with at least 100
/// samples on the arc): sign changes are bracketed by sampling and
/// bisected, tangential touches are local minima of the distance-scaled
/// implicit level and are refined by golden-section minimization.
fn implicit_polling_hits(
    curve: &Curve3,
    range: (f64, f64),
    analytic: &ocad_geom::AnalyticSurface,
    push: &mut dyn FnMut(f64, Point3<f64>),
    t: &Tolerances,
) -> Result<(), BoolError> {
    let level = |param: f64| -> Result<(f64, f64), BoolError> {
        let p = curve.point(param).map_err(|_| BoolError::Missing)?;
        let (f, grad) = ocad_geomalgo::implicit_value_gradient(analytic, p)
            .ok_or_else(|| BoolError::UnsupportedGeometry("implicit form of the face".into()))?;
        let scale = grad.norm();
        let dist = if scale > 0.0 { f / scale } else { f };
        Ok((dist, scale))
    };
    let samples = match curve {
        Curve3::Spline(s) => {
            let spans = s.knots().len().saturating_sub(1);
            (spans * 4).max(100)
        }
        _ => 100,
    };
    let span = range.1 - range.0;
    if !(span.is_finite() && span > 0.0) {
        return Ok(());
    }
    let tol = t.linear;
    let mut params: Vec<(f64, f64)> = Vec::with_capacity(samples + 1);
    for k in 0..=samples {
        let param = range.0 + span * k as f64 / samples as f64;
        if curve.point(param).is_err() {
            continue;
        }
        let Ok((f, _)) = level(param) else { continue };
        if f.abs() <= tol {
            let mut found = false;
            for (existing, _) in params.iter_mut() {
                if (param - *existing).abs() <= t.linear {
                    found = true;
                    break;
                }
            }
            if !found {
                params.push((param, f));
            }
        }
    }
    // Sign-change roots between the sampled grid points.
    let mut prev: Option<(f64, f64)> = None;
    for k in 0..=samples {
        let param = range.0 + span * k as f64 / samples as f64;
        let Ok((value, _)) = level(param) else {
            prev = None;
            continue;
        };
        if let Some((prev_t, prev_f)) = prev {
            if prev_f != 0.0 && value != 0.0 && (prev_f > 0.0) != (value > 0.0) {
                let (mut lo, mut hi) = (prev_t, param);
                let (mut f_lo, mut f_hi) = (prev_f, value);
                let mut root = 0.5 * (lo + hi);
                for _ in 0..80 {
                    root = 0.5 * (lo + hi);
                    let Ok((mid_f, _)) = level(root) else { break };
                    if mid_f.abs() <= tol {
                        break;
                    }
                    if (f_lo > 0.0) != (mid_f > 0.0) {
                        hi = root;
                        f_hi = mid_f;
                    } else {
                        lo = root;
                        f_lo = mid_f;
                    }
                }
                let _ = f_hi;
                if !params
                    .iter()
                    .any(|(existing, _)| (existing - root).abs() <= t.linear)
                {
                    params.push((root, 0.0));
                }
            }
        }
        prev = Some((param, value));
    }
    // Tangential touches: local minima of |distance| below the tolerance.
    let mut vals: Vec<(f64, f64)> = Vec::with_capacity(samples + 1);
    for k in 0..=samples {
        let param = range.0 + span * k as f64 / samples as f64;
        if let Ok((value, _)) = level(param) {
            vals.push((param, value.abs()));
        }
    }
    for i in 1..vals.len().saturating_sub(1) {
        let (p0, d0) = vals[i - 1];
        let (_p1, d1) = vals[i];
        let (p2, d2) = vals[i + 1];
        if d1 <= d0 && d1 <= d2 && d1 <= tol {
            let (mut lo, mut hi) = (p0, p2);
            let phi = 0.5 * (5.0f64.sqrt() - 1.0);
            let abs_level =
                |u: f64| -> f64 { level(u).map(|(v, _)| v.abs()).unwrap_or(f64::INFINITY) };
            let mut x1 = hi - phi * (hi - lo);
            let mut x2 = lo + phi * (hi - lo);
            let mut f1 = abs_level(x1);
            let mut f2 = abs_level(x2);
            for _ in 0..80 {
                if f1 < f2 {
                    hi = x2;
                    x2 = x1;
                    f2 = f1;
                    x1 = hi - phi * (hi - lo);
                    f1 = abs_level(x1);
                } else {
                    lo = x1;
                    x1 = x2;
                    f1 = f2;
                    x2 = lo + phi * (hi - lo);
                    f2 = abs_level(x2);
                }
                if hi - lo <= t.linear {
                    break;
                }
            }
            let root = 0.5 * (lo + hi);
            let value = abs_level(root);
            if value <= tol
                && !params
                    .iter()
                    .any(|(existing, _)| (existing - root).abs() <= t.linear)
            {
                params.push((root, 0.0));
            }
        }
    }
    params.sort_by(|a, b| a.0.total_cmp(&b.0));
    for (param, _) in params {
        if let Ok(p) = curve.point(param) {
            push(param, p);
        }
    }
    Ok(())
}

/// One swept surface's parametric evaluation bundle: the finite window
/// axes, the point, the two partials, and the unit normal.
type SweptSurfaceEval<'a> = (
    (f64, f64),
    (f64, f64),
    &'a dyn Fn(f64, f64) -> Result<Point3<f64>, BoolError>,
    &'a dyn Fn(f64, f64) -> Result<(nalgebra::Vector3<f64>, nalgebra::Vector3<f64>), BoolError>,
    &'a dyn Fn(f64, f64) -> Option<nalgebra::Vector3<f64>>,
);

/// The swept faces' hit parameters: a 3-unknown Newton on the parametric
/// system `edge(t) = surface(u, v)`, seeded from the edge's samples
/// (each seed is the sample's uv projection), clamped into the surface's
/// domain, and gated on transversality — a riding edge (tangent plane
/// parallel) belongs to the overlap machinery, not to the crossing set.
/// Hits land in the same border predicate as the closed forms.
fn swept_face_hits(
    surface: &Surface,
    curve: &Curve3,
    range: (f64, f64),
    push: &mut dyn FnMut(f64, Point3<f64>),
    t: &Tolerances,
) -> Result<(), BoolError> {
    // The surface's parametric evaluation and its two partials.
    let (domain_u, domain_v, point, partials, unit_normal): SweptSurfaceEval<'_> = match surface {
        Surface::Extrusion(s) => {
            let (u0, u1) = s.u_domain();
            (
                (u0, u1),
                (f64::NEG_INFINITY, f64::INFINITY),
                &|u: f64, v: f64| s.point(u, v).map_err(|_| BoolError::Missing),
                &|u: f64, _v: f64| {
                    Ok((
                        s.u_derivative(u).map_err(|_| BoolError::Missing)?,
                        s.v_derivative(),
                    ))
                },
                &|u: f64, _v: f64| {
                    s.u_derivative(u)
                        .ok()
                        .map(|du| du.cross(&s.v_derivative()).normalize())
                },
            )
        }
        Surface::Revolution(s) => {
            let (u0, u1) = (0.0, std::f64::consts::TAU);
            (
                (u0, u1),
                s.v_domain(),
                &|u: f64, v: f64| s.point(u, v).map_err(|_| BoolError::Missing),
                &|u: f64, v: f64| {
                    Ok((
                        s.u_derivative(u, v).map_err(|_| BoolError::Missing)?,
                        s.v_derivative(u, v).map_err(|_| BoolError::Missing)?,
                    ))
                },
                &|u: f64, v: f64| match (s.u_derivative(u, v), s.v_derivative(u, v)) {
                    (Ok(du), Ok(dv)) => Some(du.cross(&dv).normalize()),
                    _ => None,
                },
            )
        }
        Surface::Spline(s) => {
            let ((u0, u1), (v0, v1)) = s.domain();
            (
                (u0, u1),
                (v0, v1),
                &|u: f64, v: f64| s.point(u, v).map_err(|_| BoolError::Missing),
                &|u: f64, v: f64| {
                    Ok((
                        s.u_derivative(u, v).map_err(|_| BoolError::Missing)?,
                        s.v_derivative(u, v).map_err(|_| BoolError::Missing)?,
                    ))
                },
                &|u: f64, v: f64| match (s.u_derivative(u, v), s.v_derivative(u, v)) {
                    (Ok(du), Ok(dv)) => Some(du.cross(&dv).normalize()),
                    _ => None,
                },
            )
        }
        _ => return Err(BoolError::UnsupportedGeometry("swept face".into())),
    };
    // Seeds and Newton refine per edge sample.
    let samples = match curve {
        Curve3::Spline(s) => {
            let spans = s.knots().len().saturating_sub(1);
            (spans * 4).clamp(16, 256)
        }
        _ => 64,
    };
    let mut accepted: Vec<f64> = Vec::new();
    for k in 0..=samples {
        let t_seed = ocad_topoalgo::projection::parameter_at(range, k, samples);
        let Ok(seed_point) = curve.point(t_seed) else {
            continue;
        };
        let Ok((seed_u, seed_v)) = ocad_topoalgo::surface_to_uv(surface, seed_point) else {
            continue;
        };
        // Newton on (t, u, v): residual = edge(t) - surface(u, v).
        let (mut ct, mut cu, mut cv) = (t_seed, seed_u, seed_v);
        let mut converged = false;
        for _ in 0..24 {
            let Ok(p_edge) = curve.point(ct) else {
                break;
            };
            let Ok(p_surf) = point(cu, cv) else {
                break;
            };
            let r = p_edge - p_surf;
            if r.norm() <= t.linear {
                converged = true;
                break;
            }
            let Ok(e1) = curve.derivative(ct) else {
                break;
            };
            let Ok((su, sv)) = partials(cu, cv) else {
                break;
            };
            // J = [e'(t), -S_u, -S_v]; solve J * delta = -r (3x3,
            // partial pivots).
            let mut m = [
                [e1.x, -su.x, -sv.x],
                [e1.y, -su.y, -sv.y],
                [e1.z, -su.z, -sv.z],
            ];
            let rhs = [-r.x, -r.y, -r.z];
            let Some(delta) = solve3(&mut m, &rhs) else {
                break;
            };
            ct += delta[0];
            cu += delta[1];
            cv += delta[2];
            // Keep the iterate in the domain: the edge parameter and the
            // finite axes clamp; the revolution's angular axis wraps.
            ct = ct.clamp(range.0, range.1);
            cu = if matches!(surface, Surface::Revolution(_)) {
                cu.rem_euclid(std::f64::consts::TAU)
            } else {
                cu.clamp(domain_u.0, domain_u.1)
            };
            cv = cv.clamp(domain_v.0, domain_v.1);
        }
        if !converged {
            continue;
        }
        // Transversality gate: the edge's tangent must pierce the
        // surface's tangent plane (a riding edge repeats per sample and
        // is the overlap machinery's object).
        let Some(n) = unit_normal(cu, cv) else {
            continue;
        };
        let Ok(e1) = curve.derivative(ct) else {
            continue;
        };
        let speed = e1.norm();
        if speed <= 1.0e-30 || e1.dot(&n).abs() <= speed * t.angular {
            continue;
        }
        if accepted.iter().any(|a| (a - ct).abs() <= t.linear) {
            continue;
        }
        accepted.push(ct);
        let Ok(p) = point(cu, cv) else {
            continue;
        };
        push(ct, p);
    }
    Ok(())
}

/// Solves a 3x3 system by Gaussian elimination with partial pivoting
/// (the Newton step's small dense solve).
fn solve3(m: &mut [[f64; 3]; 3], rhs: &[f64; 3]) -> Option<[f64; 3]> {
    let mut a = *m;
    let mut b = *rhs;
    for col in 0..3 {
        let pivot = (col..3).fold(col, |best, row| {
            if a[row][col].abs() > a[best][col].abs() {
                row
            } else {
                best
            }
        });
        if a[pivot][col].abs() <= 1.0e-30 {
            return None;
        }
        a.swap(col, pivot);
        b.swap(col, pivot);
        for row in 0..3 {
            if row == col {
                continue;
            }
            let f = a[row][col] / a[col][col];
            let pivot_row = a[col];
            for (k, ak) in a[row].iter_mut().enumerate() {
                *ak -= f * pivot_row[k];
            }
            b[row] -= f * b[col];
        }
    }
    Some([b[0] / a[0][0], b[1] / a[1][1], b[2] / a[2][2]])
}

/// The shared test-body builders (one box, one cylinder of revolution),
/// hoisted for the numeric-tier and stage tests.
#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
pub(crate) mod test_bodies {
    use super::*;
    use ocad_geom::{Circle3, Cylinder, Line3, Plane};
    use ocad_topo::{Loop, Sense};

    pub(crate) fn cylinder_body(cx: f64, cy: f64, r: f64, z0: f64, z1: f64) -> ocad_brep::Body {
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

    pub(crate) fn unit_box(lo: [f64; 3], hi: [f64; 3]) -> ocad_brep::Body {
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
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod numeric_tier_tests {
    use super::*;
    use ocad_geom::{Circle3, Line3};

    /// One edge geometry over the full range of the carried curve.
    fn edge_of(curve: Curve3) -> EdgeGeometry {
        let range = curve.domain();
        EdgeGeometry {
            curve,
            range,
            tolerance: 1.0e-7,
            degenerated: false,
        }
    }

    /// The polling tier on an oblique circle against the cylinder wall:
    /// the exact crossings the old closed form honestly rejected.
    #[test]
    fn polling_finds_the_oblique_circle_cylinder_crossings() {
        let t = Tolerances::spike();
        let body = test_bodies::cylinder_body(0.0, 0.0, 10.0, -5.0, 5.0);
        // A circle of radius 6 centered at (8, 0, 0.5), its plane tilted
        // 15 degrees off the horizontal: the ring reaches from radius 2
        // to 14 from the axis, so it pierces the wall twice, both
        // crossings inside the wall band.
        let n = nalgebra::Vector3::new(0.0, (15f64).to_radians().sin(), (15f64).to_radians().cos());
        let x = nalgebra::Vector3::new(1.0, 0.0, 0.0);
        let x = x - n * x.dot(&n);
        let x = x.normalize();
        let y = n.cross(&x);
        let circle = Circle3::try_new(Point3::new(8.0, 0.0, 0.5), x, y, 6.0).unwrap();
        let geometry = EdgeGeometry {
            curve: Curve3::Circle(circle),
            range: (0.0, std::f64::consts::TAU),
            tolerance: 1.0e-7,
            degenerated: false,
        };
        // The builder splits the wall into two half faces; the two
        // crossings sit one per half.
        let mut params: Vec<f64> = Vec::new();
        for face in [FaceId(0), FaceId(1)] {
            params.extend(edge_face_hits(&geometry, &body, face, &t).expect("hits"));
        }
        params.sort_by(|a, b| a.total_cmp(b));
        assert_eq!(params.len(), 2, "two wall crossings, got {params:?}");
        for got in &params {
            let q = geometry.curve.point(*got).unwrap();
            let radial = (q.x * q.x + q.y * q.y).sqrt();
            assert!((radial - 10.0).abs() < 1.0e-4, "crossing radius {radial}");
        }
    }

    /// The polling tier on a spline edge through a box face: the two
    /// transversal crossings.
    #[test]
    fn polling_finds_the_spline_plane_crossings() {
        let t = Tolerances::spike();
        let body = test_bodies::unit_box([-5.0, -5.0, -1.0], [5.0, 5.0, 1.0]);
        // The top face z = 1 pierced by a wiggly spline running along x.
        let poles = [
            nalgebra::Vector4::new(-6.0, 0.0, 2.5, 1.0),
            nalgebra::Vector4::new(-3.0, 1.0, 0.0, 1.0),
            nalgebra::Vector4::new(0.0, -1.0, -1.5, 1.0),
            nalgebra::Vector4::new(3.0, 1.0, 0.5, 1.0),
            nalgebra::Vector4::new(6.0, 0.0, 2.0, 1.0),
        ];
        let knots: Vec<f64> = [0.0; 4].into_iter().chain([0.5]).chain([1.0; 4]).collect();
        let spline = ocad_geom::BSplineCurve::try_new(3, knots, poles.to_vec()).unwrap();
        let geometry = edge_of(Curve3::Spline(spline));
        // The box's top face is the last face the builder adds; find it
        // by its plane normal.
        let faces = faces_of(&body);
        let mut face = None;
        for candidate in faces {
            if let Ok(g) = body.face(candidate) {
                if let Surface::Plane(p) = &g.surface {
                    if p.normal().z > 0.9 {
                        face = Some(candidate);
                    }
                }
            }
        }
        let face = face.expect("top face");
        let params = edge_face_hits(&geometry, &body, face, &t).expect("hits");
        assert_eq!(params.len(), 2, "two plane crossings, got {params:?}");
    }

    /// The swept Newton on a line against an extruded circle: entry and
    /// exit through the tube wall.
    #[test]
    fn swept_newton_finds_the_extrusion_crossings() {
        let t = Tolerances::spike();
        let basis = Circle3::try_new(
            Point3::new(0.0, 0.0, 0.0),
            nalgebra::Vector3::new(1.0, 0.0, 0.0),
            nalgebra::Vector3::new(0.0, 1.0, 0.0),
            10.0,
        )
        .unwrap();
        let extrusion = ocad_brep::ExtrusionSurface {
            basis: Curve3::Circle(basis),
            dir: nalgebra::Vector3::new(0.0, 0.0, 1.0),
        };
        let surface = Surface::Extrusion(extrusion);
        let line = Line3::try_new(
            Point3::new(-20.0, 0.0, 3.0),
            nalgebra::Vector3::new(1.0, 0.0, 0.0),
        )
        .unwrap();
        let geometry = EdgeGeometry {
            curve: Curve3::Line(line),
            range: (-25.0, 35.0),
            tolerance: 1.0e-7,
            degenerated: false,
        };
        let mut params: Vec<f64> = Vec::new();
        let mut push = |param: f64, _q: Point3<f64>| params.push(param);
        swept_face_hits(&surface, &geometry.curve, geometry.range, &mut push, &t).expect("hits");
        params.sort_by(|a, b| a.total_cmp(b));
        assert_eq!(params.len(), 2, "two wall crossings, got {params:?}");
        for (expected, got) in [(10.0, params[0]), (30.0, params[1])] {
            assert!(
                (got - expected).abs() < 1.0e-4,
                "crossing {got} vs {expected}"
            );
        }
    }

    /// The swept Newton on a line against a revolution face (a line
    /// basis offset from the axis sweeps a cone-like band): entry and
    /// exit.
    #[test]
    fn swept_newton_finds_the_revolution_crossings() {
        let t = Tolerances::spike();
        // Basis: a segment from (3, 0, -1) to (3, 0, 1) swept about the
        // z axis — a cylinder of radius 3, height band [-1, 1]. The
        // trimmed carrier keeps the basis parameters (no re-base), so
        // its domain is the segment's finite window.
        let line = Line3::try_new(
            Point3::new(3.0, 0.0, -1.0),
            nalgebra::Vector3::new(0.0, 0.0, 1.0),
        )
        .unwrap();
        let basis = Curve3::Trimmed(Box::new(ocad_brep::TrimmedCurve3 {
            basis: Curve3::Line(line),
            u1: -1.0,
            u2: 1.0,
            sense: true,
        }));
        let revolution = ocad_brep::RevolutionSurface::try_new(
            basis,
            Point3::new(0.0, 0.0, 0.0),
            nalgebra::Vector3::new(0.0, 0.0, 1.0),
        )
        .unwrap();
        let surface = Surface::Revolution(revolution);
        let line = Line3::try_new(
            Point3::new(-20.0, 0.0, 0.0),
            nalgebra::Vector3::new(1.0, 0.0, 0.0),
        )
        .unwrap();
        let geometry = EdgeGeometry {
            curve: Curve3::Line(line),
            range: (-25.0, 40.0),
            tolerance: 1.0e-7,
            degenerated: false,
        };
        let mut params: Vec<f64> = Vec::new();
        let mut push = |param: f64, _q: Point3<f64>| params.push(param);
        swept_face_hits(&surface, &geometry.curve, geometry.range, &mut push, &t).expect("hits");
        params.sort_by(|a, b| a.total_cmp(b));
        assert_eq!(params.len(), 2, "two wall crossings, got {params:?}");
        for (expected, got) in [(17.0, params[0]), (23.0, params[1])] {
            assert!(
                (got - expected).abs() < 1.0e-4,
                "crossing {got} vs {expected}"
            );
        }
    }
}

/// Parameter of a world point on an edge's curve, if within range.
fn param_on_edge(geometry: &EdgeGeometry, p: Point3<f64>, t: &Tolerances) -> Option<f64> {
    param_on_edge_within(geometry, p, t.linear)
}

/// [`param_on_edge`] at a caller-supplied acceptance distance: the
/// boundary-snap correspondence of a march section's end works at the
/// walk's own reach (the reference's PutToBoundary tolerance), not at
/// the point-coincidence tolerance.
fn param_on_edge_within(geometry: &EdgeGeometry, p: Point3<f64>, gate: f64) -> Option<f64> {
    // Conic edges answer through the same closest-parameter walk (their
    // parametrizations are smooth and monotone along the arc).
    let param = match &geometry.curve {
        Curve3::Ellipse(_) | Curve3::Parabola(_) | Curve3::Hyperbola(_) => None,
        Curve3::Trimmed(_) | Curve3::Offset(_) => None,
        Curve3::Spline(_) => project_on_curve(
            &geometry.curve,
            geometry.range,
            p,
            &Tolerances {
                linear: gate,
                angular: 0.0,
            },
        ),
        Curve3::Line(line) => {
            let d = line.derivative();
            let s = (p - line.point(0.0)).dot(&d);
            if (line.point(s) - p).norm() <= gate {
                Some(s)
            } else {
                None
            }
        }
        Curve3::Circle(c) => raw_section_param(
            &SectionCurve::Circle(c.clone()),
            p,
            &Tolerances {
                linear: gate,
                angular: 0.0,
            },
        ),
    }?;
    let param = if matches!(geometry.curve, Curve3::Circle(_)) {
        let tau = std::f64::consts::TAU;
        let mid = 0.5 * (geometry.range.0 + geometry.range.1);
        let base = ((mid - param) / tau).round();
        let mut found = None;
        for delta in [-1.0, 0.0, 1.0] {
            let candidate = param + (base + delta) * tau;
            if candidate >= geometry.range.0 - gate && candidate <= geometry.range.1 + gate {
                found = Some(candidate);
                break;
            }
        }
        found?
    } else {
        if param < geometry.range.0 - gate || param > geometry.range.1 + gate {
            return None;
        }
        param
    };
    Some(param.clamp(geometry.range.0, geometry.range.1))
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
    /// Global vertex ids of the ends (start, end), oriented along the
    /// face's own traversal.
    ends: (usize, usize),
    /// Uv positions of the ends (start, end).
    uv: ((f64, f64), (f64, f64)),
    /// Unit uv tangent leaving the start end.
    dir: (f64, f64),
    /// Unit uv tangent arriving at the end along the traversal.
    dir_to: (f64, f64),
    /// The piece's own curve payload (for area corrections).
    curve: Curve3,
    /// The piece's param range (for arc extents).
    range: (f64, f64),
    /// Whether this face's traversal runs along the *raw* edge direction
    /// (true for section pieces, whose ends are already raw). Walk flags
    /// are uv-frame flags; rebuild needs them translated back to raw
    /// orientations.
    face_forward: bool,
    /// Whether the uv data came from a stored table pcurve.
    pcurve_backed: bool,
    /// Signed curvature of the uv image at the traversal start.
    curvature: f64,
}

/// One traced cycle of the face arrangement, with its signed uv area.
#[derive(Debug, Clone)]
pub(crate) struct Cycle {
    pub(crate) uses: Vec<(usize, bool)>,
    pub(crate) area: f64,
}

/// A grouped region: one positive outer cycle plus its contained holes.
pub(crate) struct Region {
    pub(crate) face: FaceId,
    pub(crate) side: Side,
    pub(crate) cycles: Vec<Cycle>,
    /// Cycles formed by an edge walked forward and backward inside the
    /// face: they bound no area but carry the face's interior edges.
    pub(crate) internal_cycles: Vec<Cycle>,
    pub(crate) sample: Point3<f64>,
    /// Sign of the operand face's outer loop winding in its uv frame
    /// (computed before the per-face normalization), when the loop encloses
    /// area; `None` for degenerate zero-area rings.
    raw_loop_sign: Option<f64>,
}

fn classify_regions(
    op: BoolOp,
    a: &Body,
    b: &Body,
    split: &Split,
    t: &Tolerances,
) -> Result<Vec<Region>, BoolError> {
    collect_regions(Some(op), &[a, b], split, t)
}

/// Intrinsic geometric surface normal (pointing away from the solid's
/// axis or center) for the closed-form surfaces the orientation anchor
/// runs on. `None` for carriers whose parametrization normal already
/// serves.
pub(crate) fn geometric_surface_normal(
    surface: &Surface,
    point: Point3<f64>,
) -> Option<Vector3<f64>> {
    match surface {
        Surface::Plane(s) => Some(s.normal()),
        Surface::Cylinder(s) => {
            let d = point - s.origin();
            let v = d.dot(&s.axis());
            let radial = d - v * s.axis();
            (radial.norm() > 1.0e-14).then(|| radial.normalize())
        }
        Surface::Cone(s) => {
            let d = point - s.apex();
            let v = d.dot(&s.axis());
            let radial = d - v * s.axis();
            if radial.norm() <= 1.0e-14 {
                return None;
            }
            let radial = radial.normalize();
            let angle = s.semi_angle();
            Some(radial * angle.cos() - s.axis() * angle.sin())
        }
        Surface::Sphere(s) => {
            let d = point - s.center();
            (d.norm() > 1.0e-14).then(|| d.normalize())
        }
        Surface::Torus(s) => {
            let d = point - s.center();
            let x = d.dot(&s.x_dir());
            let y = d.dot(&s.y_dir());
            let z = d.dot(&s.z_dir());
            let rho = x.hypot(y);
            if rho <= 1.0e-14 {
                return None;
            }
            let radial = (x * s.x_dir() + y * s.y_dir()) / rho;
            Some(
                radial * ((rho - s.major_radius()) / s.minor_radius())
                    + s.z_dir() * (z / s.minor_radius()),
            )
        }
        _ => None,
    }
}

pub(crate) fn all_regions(
    bodies: &[Body],
    split: &Split,
    t: &Tolerances,
) -> Result<Vec<Region>, BoolError> {
    let bodies: Vec<&Body> = bodies.iter().collect();
    collect_regions(None, &bodies, split, t)
}

fn collect_regions(
    op: Option<BoolOp>,
    bodies: &[&Body],
    split: &Split,
    t: &Tolerances,
) -> Result<Vec<Region>, BoolError> {
    // The reference's dimension rule for a face operand against a solid
    // (COMMON keeps the face's IN pieces, CUT the OUT pieces): the
    // result is a sheet of face-side pieces only — the solid's own faces
    // never contribute regions, so its side is not walked at all.
    let mixed_sheet_side = match op {
        Some(BoolOp::Common | BoolOp::Cut) => {
            let a_sheet = bodies[0].solid_faces(SolidId(0)).is_err();
            let b_sheet = bodies[1].solid_faces(SolidId(0)).is_err();
            match (a_sheet, b_sheet) {
                (true, false) => Some(Side::A),
                (false, true) => Some(Side::B),
                _ => None,
            }
        }
        _ => None,
    };
    let mut regions = Vec::new();
    let mut caches: [ClassifyCache; 2] = [ClassifyCache::new(), ClassifyCache::new()];
    let solid_side_to_skip = mixed_sheet_side.map(Side::other);
    for (side, &own) in (0u8..).map(Side).zip(bodies) {
        if solid_side_to_skip == Some(side) {
            continue;
        }
        // The faces' domain tables, built once for all the samples of a
        // face's regions (a drilled plate's face holds one per hole).
        let domains = std::cell::RefCell::new(ocad_topoalgo::FaceDomainCache::new());
        for face in faces_of(own) {
            let (mut pieces, raw_loop_sign) = face_uv_pieces(own, side, face, split, t)?;
            if pieces.is_empty() {
                continue;
            }
            // The DCEL walk joins closed pieces into band orbits and keeps
            // periodic seam branches as distinct nodes.
            let face_surface = own
                .face(face)
                .map_err(|_| BoolError::Missing)?
                .surface
                .clone();
            let periods = ocad_topoalgo::projection::surface_periods(&face_surface);
            // A pcurve-less closed ring spanning a period still occupies two
            // distinct seam branches; collapse it and its band boundary
            // folds onto one line.
            let closed_branch = pieces.iter().any(|p| {
                p.ends.0 == p.ends.1
                    && ((periods.0 > 0.0 && (p.uv.1.0 - p.uv.0.0).abs() > 0.5 * periods.0)
                        || (periods.1 > 0.0 && (p.uv.1.1 - p.uv.0.1).abs() > 0.5 * periods.1))
            });
            let sheet_own = own.solid_faces(SolidId(0)).is_err();
            let closed_wall = wall_has_seam(own, face, &face_surface);
            let branch_nodes = closed_wall
                || pieces.iter().any(|p| p.pcurve_backed)
                || (sheet_own && closed_branch);
            leave_past_gaps(&mut pieces, split.sections.len(), &face_surface);
            let cycles = wire_walk_dcel(
                &format!("{side:?} face {face:?}"),
                &pieces,
                periods,
                branch_nodes,
            )?;
            let cycles = split_backtrack_cycles(cycles, &pieces);
            let cycles = split_touching_cycles(cycles, &pieces, periods);
            let mut cycles = with_areas(own, face, split, &cycles, &pieces)?;
            normalize_face_cycles(&mut cycles, t);
            crate::trace!(
                "regions",
                "{side:?} face {face:?}: pieces {} cycles {:?} ends {:?}",
                pieces.len(),
                cycles
                    .iter()
                    .map(|c| (
                        c.uses.iter().map(|u| (u.0, u.1)).collect::<Vec<_>>(),
                        c.area
                    ))
                    .collect::<Vec<_>>(),
                pieces
                    .iter()
                    .map(|p| (p.piece, p.ends, p.uv))
                    .collect::<Vec<_>>()
            );
            let surface = own
                .face(face)
                .map_err(|_| BoolError::Missing)?
                .surface
                .clone();
            // Interior edges surface as zero-area back-and-forth cycles:
            // keep their midpoint so each one lands on the region that
            // contains it.
            let internal_candidates: Vec<(Cycle, Option<(f64, f64)>)> = cycles
                .iter()
                .filter(|cycle| {
                    cycle.uses.len() == 2
                        && cycle.uses[0].0 == cycle.uses[1].0
                        && cycle.uses[0].1 != cycle.uses[1].1
                })
                .map(|cycle| {
                    let uv = cycle
                        .uses
                        .first()
                        .and_then(|&(index, _)| pieces.get(index))
                        .and_then(|piece| piece_witness_point(piece).ok())
                        .and_then(|p| ocad_topoalgo::surface_to_uv(&surface, p).ok());
                    (cycle.clone(), uv)
                })
                .collect();
            let groups = group_cycles(&cycles, &pieces, &surface, t)?;
            // A cell of one cycle walked along the face's own boundary
            // pieces only, all one way, lies on the same side of the face as
            // every other such cell walked that way: the face's boundary
            // pieces share its traversal, and no piece runs inside the cell.
            // The first such cell is sampled and judged in full; the rest
            // follow its verdict when it lies off the face. A hole's disc is
            // the common case, and judging each disc against every loop of
            // the face made a cut through a plate of n holes cost n² domain
            // tests.
            let mut off_face_walk: Option<bool> = None;
            let boundary_walk = |group: &[Cycle]| -> Option<bool> {
                let [cycle] = group else {
                    return None;
                };
                let first = cycle.uses.first()?.1;
                cycle
                    .uses
                    .iter()
                    .all(|&(index, forward)| {
                        forward == first
                            && pieces
                                .get(index)
                                .is_some_and(|p| p.piece >= split.sections.len())
                    })
                    .then_some(first)
            };
            for group in groups {
                let walk = boundary_walk(&group);
                if walk.is_some() && walk == off_face_walk {
                    continue;
                }
                let polygon_uv = region_interior_uv(&group, &pieces, &surface);
                let mut sample_uv = polygon_uv;
                let inside_own = |uv: Option<(f64, f64)>| -> bool {
                    uv.is_some_and(|(u, v)| {
                        domains.borrow_mut().point_in_domain(own, face, u, v, t)
                            != Ok(ocad_topoalgo::DomainSide::Outside)
                    })
                };
                // A lone closed-piece cycle's polygon sample is its
                // unambiguous interior point; the tangent nudge can cross
                // the rim into an adjacent region and keep a boundary-hole
                // twin that the face domain rejects.
                let single_closed_piece = group.len() == 1 && group[0].uses.len() == 1 && {
                    let (piece, _) = group[0].uses[0];
                    pieces.get(piece).is_some_and(|up| up.ends.0 == up.ends.1)
                };
                if !inside_own(sample_uv) && !single_closed_piece {
                    let left_uv = group
                        .first()
                        .and_then(|c| left_of_cycle(c, &pieces, &surface, 0.5, t).ok());
                    if inside_own(left_uv) {
                        sample_uv = left_uv;
                    }
                }
                if !inside_own(sample_uv) {
                    let sphere_uv = group
                        .first()
                        .and_then(|c| sphere_loop_interior_uv(own, face, c, &pieces, &surface, t));
                    if inside_own(sphere_uv) {
                        sample_uv = sphere_uv;
                    }
                }
                if !inside_own(sample_uv) {
                    // Off the face after every way of sampling it.
                    if walk.is_some() && off_face_walk.is_none() {
                        off_face_walk = walk;
                    }
                    continue;
                }
                let keep = match op {
                    Some(op) => {
                        let other = bodies[side.other().0 as usize];
                        region_kept(op, own, other, side, face, &group, &pieces, t, &mut caches)?
                    }
                    None => true,
                };
                if keep {
                    let sample = sample_uv
                        .and_then(|(u, v)| ocad_topoalgo::uv_to_surface_point(&surface, u, v).ok())
                        .unwrap_or_else(Point3::origin);
                    let group_contains = |point: (f64, f64)| -> bool {
                        let Some(outer) = group.first() else {
                            return false;
                        };
                        if !uv_even_odd(point, outer, &pieces, &surface) {
                            return false;
                        }
                        !group
                            .iter()
                            .skip(1)
                            .any(|hole| uv_even_odd(point, hole, &pieces, &surface))
                    };
                    let internal_cycles: Vec<Cycle> = internal_candidates
                        .iter()
                        .filter_map(|(cycle, uv)| {
                            uv.filter(|&point| group_contains(point))?;
                            Some(Cycle {
                                uses: cycle
                                    .uses
                                    .iter()
                                    .map(|&(index, forward)| {
                                        let uv_piece = &pieces[index];
                                        (uv_piece.piece, forward == uv_piece.face_forward)
                                    })
                                    .collect(),
                                area: cycle.area,
                            })
                        })
                        .collect();
                    // Cycle uses carry this face's uv-array indexes; the
                    // region addresses pieces globally from here on.
                    regions.push(Region {
                        face,
                        side,
                        cycles: group
                            .into_iter()
                            .map(|cycle| Cycle {
                                uses: cycle
                                    .uses
                                    .into_iter()
                                    .map(|(index, forward)| {
                                        let uv_piece = &pieces[index];
                                        // Walk flags live in the face's uv
                                        // frame; edges are stored raw.
                                        (uv_piece.piece, forward == uv_piece.face_forward)
                                    })
                                    .collect(),
                                area: cycle.area,
                            })
                            .collect(),
                        internal_cycles,
                        sample,
                        raw_loop_sign,
                    });
                }
            }
        }
    }
    // Shell consistency: a piece shared between two regions must be
    // traversed once forward and once backward across them. Per-face ring
    // signs cannot know the shared-piece graph, so conflicts are resolved
    // by a fixpoint sweep: whenever both users of a piece agree in
    // direction, the later region flips wholesale (every cycle together,
    // preserving the outer/hole relationship) and the sweep restarts. A
    // consistently orientable partition converges; the iteration bound
    // keeps a degenerate self-canceling piece from spinning the sweep.
    let mut sweep_iters = 0usize;
    while op.is_some() && sweep_iters < 64 {
        sweep_iters += 1;
        let mut piece_dir: BTreeMap<usize, bool> = BTreeMap::new();
        let mut conflict_at: Option<usize> = None;
        for (region_index, region) in regions.iter().enumerate() {
            for cycle in &region.cycles {
                for (piece, forward) in &cycle.uses {
                    match piece_dir.get(piece) {
                        Some(&first) if first == *forward => {
                            conflict_at = Some(region_index);
                        }
                        Some(_) => {}
                        None => {
                            piece_dir.insert(*piece, *forward);
                        }
                    }
                }
                if conflict_at.is_some() {
                    break;
                }
            }
            if conflict_at.is_some() {
                break;
            }
        }
        let Some(region_index) = conflict_at else {
            break;
        };
        if sweep_iters >= 64 {
            crate::trace!("regions", "orientation sweep hit cap");
        }
        flip_cycles(&mut regions[region_index].cycles);
    }
    // Absolute orientation anchor, the first level of the reference's
    // two-level contract (BuilderFace orients rings within the face frame;
    // the solid stage re-orients whole faces): the sweep above fixes only
    // *relative* piece consistency and flips regions with no anchor, so
    // every region's outer cycle is pinned here to the operand's loop
    // winding in its uv frame. Planar loops follow the face's own sense
    // and seam-only spherical loops have no boundary winding to trust, so
    // planes and spheres fall back to the outward frame sign. Rebuild then
    // composes the operation's material-side flip on this known sign.
    for region in regions.iter_mut() {
        let own = bodies[region.side.0 as usize];
        let geometry = own.face(region.face).map_err(|_| BoolError::Missing)?;
        let mut found: Option<(Vector3<f64>, Vector3<f64>)> = None;
        'pieces: for cycle in &region.cycles {
            for &(piece, _) in &cycle.uses {
                let curve = split.piece_curve(piece);
                let range = split.piece_range(piece);
                let mid = 0.5 * (range.0 + range.1);
                let Ok(p) = curve.point(mid) else { continue };
                let Ok((u, v)) = ocad_topoalgo::surface_to_uv(&geometry.surface, p) else {
                    continue;
                };
                let Ok((du, dv)) = geometry.surface.derivatives(u, v) else {
                    continue;
                };
                let area_normal = du.cross(&dv);
                if area_normal.norm() <= 1.0e-14 {
                    continue;
                }
                let surface_normal =
                    geometric_surface_normal(&geometry.surface, p).unwrap_or(area_normal);
                found = Some((area_normal, surface_normal));
                break 'pieces;
            }
        }
        let Some((area_normal, surface_normal)) = found else {
            return Err(BoolError::UnsupportedGeometry(
                "orientation of non-analytic face".into(),
            ));
        };
        let target = match region.raw_loop_sign {
            Some(sign) if !matches!(geometry.surface, Surface::Sphere(_) | Surface::Plane(_)) => {
                sign
            }
            _ => {
                if effective_face_sense(own, region.face) {
                    surface_normal.dot(&area_normal).signum()
                } else {
                    -1.0
                }
            }
        };
        let outer_sign = region.cycles.first().map_or(0.0, |c| {
            if c.area.abs() > FLAT_AREA {
                c.area.signum()
            } else {
                // The sign of a flat band's area is rounding.
                band_winding(split, &geometry.surface, c).unwrap_or(c.area.signum())
            }
        });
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

/// The uv area below which a cycle reads as a band folded onto its seam.
const FLAT_AREA: f64 = 1.0e-9;

/// The way a cycle round a periodic carrier turns in its uv frame: the sign
/// of `-∮ v du` along the pieces as they are walked. The seam adds nothing,
/// so the turn counts whatever period each rim was placed in. `None` when
/// the cycle does not turn round the carrier.
fn band_winding(split: &Split, surface: &Surface, cycle: &Cycle) -> Option<f64> {
    const STEPS: usize = 32;
    let period = ocad_topoalgo::projection::surface_periods(surface).0;
    let mut area = 0.0;
    for &(piece, forward) in &cycle.uses {
        let (curve, range) = (split.piece_curve(piece), split.piece_range(piece));
        let mut last: Option<(f64, f64)> = None;
        for k in 0..=STEPS {
            let at = range.0 + (range.1 - range.0) * k as f64 / STEPS as f64;
            let uv = ocad_topoalgo::surface_to_uv(surface, curve.point(at).ok()?).ok()?;
            if let Some(from) = last {
                let step = 0.5 * (uv.1 + from.1) * wrap_half_period(uv.0 - from.0, period);
                area += if forward { -step } else { step };
            }
            last = Some(uv);
        }
    }
    (area.abs() > FLAT_AREA).then(|| area.signum())
}

/// Normalizes a 2D vector to a unit direction, falling back to `fallback`
/// when the vector is degenerate.
fn unit_or(v: (f64, f64), fallback: (f64, f64)) -> (f64, f64) {
    let n = (v.0 * v.0 + v.1 * v.1).sqrt();
    if n.is_finite() && n > 1.0e-14 {
        (v.0 / n, v.1 / n)
    } else {
        fallback
    }
}

/// Selects the branch of a stored pcurve for a traversal sense, following
/// the table's high/low branch convention.
fn select_pcurve_branch(pc: &PiecePcurve, sense: Sense) -> &Curve2 {
    let Some(twin) = &pc.twin else {
        return &pc.curve;
    };
    let (lo, hi) = (pc.range.0.min(pc.range.1), pc.range.0.max(pc.range.1));
    let mid = 0.5 * (lo + hi);
    let (Ok(a), Ok(b)) = (pc.curve.value(mid), twin.value(mid)) else {
        return &pc.curve;
    };
    let twin_is_high = if (b.x - a.x).abs() >= (b.y - a.y).abs() {
        b.x >= a.x
    } else {
        b.y >= a.y
    };
    if sense.is_forward() == twin_is_high {
        twin
    } else {
        &pc.curve
    }
}

/// A vertex and which of its images on a periodic face is meant.
type ImageNode = (usize, usize);

/// The nodes at the two ends of every piece. Images of one vertex a turn
/// apart, or at different longitudes of a pole, are different nodes; images
/// that differ by the pieces' own error are one, wherever they lie.
fn image_nodes(pieces: &[UvPiece], periods: (f64, f64)) -> Vec<(ImageNode, ImageNode)> {
    const SAME_IMAGE: f64 = 1.0e-5;
    let near = |a: f64, b: f64, period: f64| period <= 0.0 || (a - b).abs() <= SAME_IMAGE * period;
    let mut images: BTreeMap<usize, Vec<(f64, f64)>> = BTreeMap::new();
    let mut node = |vertex: usize, uv: (f64, f64)| {
        let known = images.entry(vertex).or_default();
        let found = known
            .iter()
            .position(|at| near(at.0, uv.0, periods.0) && near(at.1, uv.1, periods.1));
        let image = found.unwrap_or_else(|| {
            known.push(uv);
            known.len() - 1
        });
        (vertex, image)
    };
    pieces
        .iter()
        .map(|p| (node(p.ends.0, p.uv.0), node(p.ends.1, p.uv.1)))
        .collect()
}

/// Gives a section that ends beside its vertex, not on it, the direction it
/// has once well past the gap. Where a face is narrow, a gap within tolerance
/// is wide in the parameters, and the section's own tangent there can point
/// to the wrong side of the edges it has to be sorted among.
fn leave_past_gaps(pieces: &mut [UvPiece], sections: usize, surface: &Surface) {
    const NOTICED: f64 = 1.0e-4;
    const WELL_PAST: f64 = 8.0;
    let apart = |a: (f64, f64), b: (f64, f64)| (a.0 - b.0).hypot(a.1 - b.1);
    let corners: Vec<(usize, (f64, f64))> = pieces
        .iter()
        .filter(|p| p.piece >= sections)
        .flat_map(|p| [(p.ends.0, p.uv.0), (p.ends.1, p.uv.1)])
        .collect();
    for piece in pieces.iter_mut().filter(|p| p.piece < sections) {
        let chord = apart(piece.uv.0, piece.uv.1);
        let leaving = |vertex: usize, uv: (f64, f64), last: bool| {
            let (corner, gap) = corners
                .iter()
                .filter(|(at, _)| *at == vertex)
                .map(|&(_, place)| (place, apart(place, uv)))
                .min_by(|a, b| a.1.total_cmp(&b.1))?;
            if gap <= NOTICED * chord || WELL_PAST * gap >= chord {
                return None;
            }
            let mut along = piece_uv_samples(piece, surface, 8);
            if last {
                along.reverse();
            }
            let past = along
                .into_iter()
                .find(|&uv| apart(uv, corner) >= WELL_PAST * gap)?;
            let reach = apart(past, corner);
            Some(((past.0 - corner.0) / reach, (past.1 - corner.1) / reach))
        };
        let from = leaving(piece.ends.0, piece.uv.0, false);
        let to = leaving(piece.ends.1, piece.uv.1, true);
        piece.dir = from.unwrap_or(piece.dir);
        piece.dir_to = to.map_or(piece.dir_to, |(u, v)| (-u, -v));
    }
}

/// Moves each hole of a periodic face by whole periods to where the outer
/// loop was unwrapped. A loop the outer one does not span on an axis, such
/// as the far rim of a band, stays where it is on that axis.
fn holes_into_window(
    pieces: &mut [UvPiece],
    loops: &[(usize, usize)],
    outer: usize,
    periods: (f64, f64),
) {
    let span = |pieces: &[UvPiece], axis: usize| {
        pieces
            .iter()
            .flat_map(|p| [p.uv.0, p.uv.1])
            .map(|uv| if axis == 0 { uv.0 } else { uv.1 })
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), x| {
                (lo.min(x), hi.max(x))
            })
    };
    let Some(&(from, len)) = loops.get(outer) else {
        return;
    };
    for (axis, period) in [(0, periods.0), (1, periods.1)] {
        if period <= 0.0 {
            continue;
        }
        let (lo, hi) = span(&pieces[from..from + len], axis);
        let slack = 1.0e-9 * period;
        for (index, &(start, count)) in loops.iter().enumerate() {
            if index == outer || count == 0 {
                continue;
            }
            let hole = &mut pieces[start..start + count];
            let (low, high) = span(hole, axis);
            let shift = (0.5 * (lo + hi - low - high) / period).round() * period;
            if shift == 0.0 || low + shift < lo - slack || high + shift > hi + slack {
                continue;
            }
            for uv in hole.iter_mut().flat_map(|p| [&mut p.uv.0, &mut p.uv.1]) {
                let x = if axis == 0 { &mut uv.0 } else { &mut uv.1 };
                *x += shift;
            }
        }
    }
}

/// The middle of a section's stored image on one of its faces.
fn pcurve_middle(split: &Split, index: usize, side: Side, face: FaceId) -> Option<(f64, f64)> {
    let pc = split.pcurves.get(&(index, side, face))?;
    let at = 0.5 * (pc.param_range.0 + pc.param_range.1);
    pc.curve.value(at).ok().map(|p| (p.x, p.y))
}

/// Builds one uv piece from a stored table pcurve. `forward` says whether
/// the traversal runs along the piece's raw parameter direction; `sense`
/// selects the pcurve branch for boundary uses (the section pieces pass
/// `None` and read the primary branch).
fn pcurve_uv_piece(
    split: &Split,
    index: usize,
    side: Side,
    face: FaceId,
    forward: bool,
    use_sense: Option<Sense>,
) -> Option<UvPiece> {
    let pc = split.pcurves.get(&(index, side, face))?;
    let (ends, piece_range) = if index < split.sections.len() {
        (split.sections[index].ends_v, split.sections[index].range)
    } else {
        let e = &split.edges[index - split.sections.len()];
        (e.ends, e.range)
    };
    let curve = match use_sense {
        Some(sense) => select_pcurve_branch(pc, sense),
        None => &pc.curve,
    };
    let (q_start, q_end) = if (piece_range.1 - piece_range.0).abs() <= 1.0e-14
        && (pc.param_range.1 - pc.param_range.0).abs() <= 1.0e-14
        && (pc.range.1 - pc.range.0).abs() > 1.0e-14
    {
        (pc.range.0.min(pc.range.1), pc.range.0.max(pc.range.1))
    } else {
        pc.param_range
    };
    let (Ok(p_start), Ok(p_end)) = (curve.value(q_start), curve.value(q_end)) else {
        return None;
    };
    let (Ok(d_start), Ok(d_end)) = (curve.d1(q_start), curve.d1(q_end)) else {
        return None;
    };
    let dd_start = curve.second_derivative(q_start);
    let dd_end = curve.second_derivative(q_end);
    let dir_sign = if q_end + 1.0e-14 >= q_start {
        1.0
    } else {
        -1.0
    };
    let raw_vel_start = (d_start.x * dir_sign, d_start.y * dir_sign);
    let raw_vel_end = (d_end.x * dir_sign, d_end.y * dir_sign);
    let chord = (p_end.x - p_start.x, p_end.y - p_start.y);
    let tan_start = unit_or(raw_vel_start, chord);
    let tan_end = unit_or(raw_vel_end, chord);
    let (uv_from, uv_to, dir, dir_to, vel, acc) = if forward {
        (
            (p_start.x, p_start.y),
            (p_end.x, p_end.y),
            tan_start,
            tan_end,
            raw_vel_start,
            (dd_start.x, dd_start.y),
        )
    } else {
        (
            (p_end.x, p_end.y),
            (p_start.x, p_start.y),
            (-tan_end.0, -tan_end.1),
            (-tan_start.0, -tan_start.1),
            (-raw_vel_end.0, -raw_vel_end.1),
            (dd_end.x, dd_end.y),
        )
    };
    let speed = vel.0.hypot(vel.1);
    let curvature = if speed > 1.0e-14 {
        (vel.0 * acc.1 - vel.1 * acc.0) / (speed * speed * speed)
    } else {
        0.0
    };
    let oriented_ends = if forward { ends } else { (ends.1, ends.0) };
    Some(UvPiece {
        piece: index,
        ends: oriented_ends,
        uv: (uv_from, uv_to),
        dir,
        dir_to,
        curve: split.piece_curve(index),
        range: piece_range,
        face_forward: forward,
        pcurve_backed: true,
        curvature,
    })
}

/// The uv pieces of one face: boundary sub-pieces plus section pieces
/// bordering the face.
fn face_uv_pieces(
    own: &Body,
    side: Side,
    face: FaceId,
    split: &Split,
    t: &Tolerances,
) -> Result<(Vec<UvPiece>, Option<f64>), BoolError> {
    let (pieces, raw_loop_sign) = face_uv_pieces_raw(own, side, face, split, t)?;
    let pieces = drop_redundant_sections(pieces, split, t);
    Ok((
        drop_boundary_duplicate_sections(pieces, split),
        raw_loop_sign,
    ))
}

/// Drops section pieces whose geometry duplicates another piece of the
/// same face. The split table can hold the same intersection curve from
/// several coincident face pairs, split at different vertices; keeping
/// both copies breaks the arrangement's DCEL. Boundary pieces win over
/// sections, a finer section partition wins over a coarser one, and
/// exact duplicates keep the lower piece index.
fn drop_redundant_sections(pieces: Vec<UvPiece>, split: &Split, t: &Tolerances) -> Vec<UvPiece> {
    let ns = split.sections.len();
    if !pieces.iter().any(|p| p.piece < ns) {
        return pieces;
    }
    let tol = (t.linear.max(1.0e-9) * 10.0).max(1.0e-7);
    let span = |p: &UvPiece| (p.range.1 - p.range.0).abs();
    let samples = |p: &UvPiece| -> Vec<Point3<f64>> {
        let (lo, hi) = if p.range.0 <= p.range.1 {
            (p.range.0, p.range.1)
        } else {
            (p.range.1, p.range.0)
        };
        (0..=8)
            .filter_map(|k| {
                let param = lo + (hi - lo) * k as f64 / 8.0;
                p.curve.point(param).ok()
            })
            .collect()
    };
    let ordered = |p: &UvPiece| {
        if p.range.0 <= p.range.1 {
            (p.range.0, p.range.1)
        } else {
            (p.range.1, p.range.0)
        }
    };
    // A box that holds each piece's curve: a sample beyond it by more than
    // the tolerance is not covered, and needs no projection. Each sample
    // of each section was otherwise projected on every piece of the face,
    // quadratic in the holes of a drilled plate.
    let boxes: Vec<Option<(Point3<f64>, Point3<f64>)>> = pieces
        .iter()
        .map(|p| {
            let (lo, hi) = ordered(p);
            curve_span_box(&p.curve, lo, hi)
        })
        .collect();
    let covers_within = |j: usize, p: Point3<f64>, tol: f64| -> bool {
        if let Some((low, high)) = boxes[j]
            && (0..3).any(|axis| p[axis] < low[axis] - tol || p[axis] > high[axis] + tol)
        {
            return false;
        }
        ocad_geom::project::curve_closest_point(&pieces[j].curve, ordered(&pieces[j]), p)
            .is_ok_and(|(_, dist)| dist <= tol)
    };
    let covers = |j: usize, p: Point3<f64>| covers_within(j, p, tol);
    let sample_sets: Vec<Vec<Point3<f64>>> = pieces.iter().map(samples).collect();
    let piece_covers = |i: usize, j: usize| -> bool {
        !sample_sets[i].is_empty() && sample_sets[i].iter().all(|&p| covers(j, p))
    };
    let mut drop = vec![false; pieces.len()];
    for ci in 0..pieces.len() {
        if pieces[ci].piece >= ns {
            continue;
        }
        let samples_i = &sample_sets[ci];
        if samples_i.is_empty() {
            continue;
        }
        let borders = || (0..pieces.len()).filter(|&j| pieces[j].piece >= ns);
        let boundary_cover = samples_i.iter().all(|&p| borders().any(|j| covers(j, p)));
        // Between two vertices of the boundary that the edges beside it do not
        // join, a section parts a sliver off: those vertices were found apart.
        let parts_sliver = || {
            let inner = &samples_i[1..samples_i.len() - 1];
            let meets = |j: usize, end: usize| pieces[j].ends.0 == end || pieces[j].ends.1 == end;
            let ends = pieces[ci].ends;
            let strict = t.linear.max(1.0e-7);
            ends.0 != ends.1
                && [ends.0, ends.1]
                    .iter()
                    .all(|&end| borders().any(|j| meets(j, end)))
                && [ends.0, ends.1].iter().any(|&end| {
                    !borders().any(|j| meets(j, end) && inner.iter().any(|&p| covers(j, p)))
                })
                && !(inner.iter()).all(|&p| borders().any(|j| covers_within(j, p, strict)))
        };
        if boundary_cover && samples_i.len() > 2 && parts_sliver() {
            continue;
        }
        if boundary_cover {
            drop[ci] = true;
            continue;
        }
        let mut all_covered = true;
        let mut coverers: Vec<usize> = Vec::new();
        for &p in samples_i {
            let mut found = None;
            for j in 0..pieces.len() {
                if j == ci || pieces[j].piece >= ns || drop[j] {
                    continue;
                }
                if covers(j, p) {
                    found = Some(j);
                    break;
                }
            }
            match found {
                Some(j) => {
                    if !coverers.contains(&j) {
                        coverers.push(j);
                    }
                }
                None => {
                    all_covered = false;
                    break;
                }
            }
        }
        if all_covered && !coverers.is_empty() {
            let span_i = span(&pieces[ci]);
            let finest = coverers
                .iter()
                .map(|&j| span(&pieces[j]))
                .fold(0.0f64, f64::max);
            if finest < span_i - tol {
                drop[ci] = true;
                continue;
            }
            for &j in &coverers {
                if (span(&pieces[j]) - span_i).abs() <= tol
                    && piece_covers(ci, j)
                    && piece_covers(j, ci)
                    && (pieces[j].piece < pieces[ci].piece
                        || (pieces[j].piece == pieces[ci].piece && j < ci))
                {
                    drop[ci] = true;
                    break;
                }
            }
        }
    }
    pieces
        .into_iter()
        .enumerate()
        .filter(|(i, _)| !drop[*i])
        .map(|(_, p)| p)
        .collect()
}

/// A section piece that retraces an existing boundary edge piece of the
/// same face (the section curve ran along a face boundary edge, e.g. a
/// sphere seam meridian when a tangent section coincides with it) adds a
/// duplicate edge to the arrangement; keep only the boundary edge.
fn drop_boundary_duplicate_sections(pieces: Vec<UvPiece>, split: &Split) -> Vec<UvPiece> {
    let mid_point =
        |p: &UvPiece| -> Option<Point3<f64>> { p.curve.point(0.5 * (p.range.0 + p.range.1)).ok() };
    type EdgePieceKey = (
        (usize, usize),
        std::mem::Discriminant<Curve3>,
        Option<Point3<f64>>,
    );
    let edge_pieces: Vec<EdgePieceKey> = pieces
        .iter()
        .filter(|p| p.piece >= split.sections.len())
        .map(|p| (p.ends, std::mem::discriminant(&p.curve), mid_point(p)))
        .collect();
    if edge_pieces.is_empty() {
        return pieces;
    }
    pieces
        .into_iter()
        .filter(|p| {
            if p.piece < split.sections.len() {
                let disc = std::mem::discriminant(&p.curve);
                let mid = mid_point(p);
                let duplicate = edge_pieces.iter().any(|(ends, edge_disc, edge_mid)| {
                    (*ends == p.ends || (ends.0 == p.ends.1 && ends.1 == p.ends.0))
                        && *edge_disc == disc
                        && match (edge_mid, mid) {
                            (Some(a), Some(b)) => (*a - b).norm() <= 1.0e-8,
                            _ => false,
                        }
                });
                if duplicate {
                    return false;
                }
            }
            true
        })
        .collect()
}

fn face_uv_pieces_raw(
    own: &Body,
    side: Side,
    face: FaceId,
    split: &Split,
    t: &Tolerances,
) -> Result<(Vec<UvPiece>, Option<f64>), BoolError> {
    let geometry = own.face(face).map_err(|_| BoolError::Missing)?;
    let surface = geometry.surface.clone();
    let outer_loop_index = geometry
        .outer
        .iter()
        .position(|&is_outer| is_outer)
        .unwrap_or(0);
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
    let mut loop_ranges: Vec<(usize, usize)> = Vec::new();
    if split
        .pcurves
        .keys()
        .any(|&(_, piece_side, piece_face)| piece_side == side && piece_face == face)
    {
        let mut ok = true;
        let loops = own.topo().face_loops(face).ok_or(BoolError::Missing)?;
        let (period_u, period_v) = ocad_topoalgo::projection::surface_periods(&surface);
        for uses in loops.iter() {
            let mut loop_pieces = Vec::new();
            for use_ in &uses.uses {
                let Some(indices) = pieces_of_edge.get(&use_.edge) else {
                    continue;
                };
                let mut indices = indices.clone();
                if !use_.sense.is_forward() {
                    indices.reverse();
                }
                for index in indices {
                    match pcurve_uv_piece(
                        split,
                        index,
                        side,
                        face,
                        use_.sense.is_forward(),
                        Some(use_.sense),
                    ) {
                        Some(piece) => loop_pieces.push(piece),
                        None => {
                            ok = false;
                            break;
                        }
                    }
                }
                if !ok {
                    break;
                }
            }
            if !ok {
                break;
            }
            if period_u > 0.0 && loop_pieces.len() > 1 {
                let is_pole_degenerate = |p: &UvPiece| -> bool {
                    p.piece
                        .checked_sub(split.sections.len())
                        .is_some_and(|i| own.edge(split.edges[i].edge).is_ok_and(|g| g.degenerated))
                };
                // The runs of pole pieces, from each one's first.
                let n = loop_pieces.len();
                let on_pole: Vec<bool> = loop_pieces.iter().map(is_pole_degenerate).collect();
                let pole_runs: Vec<Vec<usize>> = (0..n)
                    .filter(|&i| on_pole[i] && !on_pole[(i + n - 1) % n])
                    .map(|i| {
                        (i..i + n)
                            .map(|k| k % n)
                            .take_while(|&k| on_pole[k])
                            .collect()
                    })
                    .collect();
                // The loop closes: what it winds round the axis elsewhere,
                // it unwinds at its poles.
                let turned = |pieces: &[UvPiece], of: &[usize]| -> f64 {
                    of.iter()
                        .map(|&k| pieces[k].uv.1.0 - pieces[k].uv.0.0)
                        .sum()
                };
                let elsewhere: Vec<usize> = (0..n).filter(|&k| !on_pole[k]).collect();
                let mut winding = turned(&loop_pieces, &elsewhere);
                for run in &pole_runs {
                    let mut delta = turned(&loop_pieces, run);
                    if (winding - delta).abs() < (winding + delta).abs() - 1.0e-12 {
                        for &k in run {
                            reverse_uv_piece(&mut loop_pieces[k]);
                        }
                        for (k, &from) in run.iter().enumerate().take(run.len() / 2) {
                            loop_pieces.swap(from, run[run.len() - 1 - k]);
                        }
                        delta = -delta;
                    }
                    winding += delta;
                }
                for i in 1..loop_pieces.len() {
                    let prev_u = loop_pieces[i - 1].uv.1.0;
                    let cur_u = loop_pieces[i].uv.0.0;
                    let turns = ((prev_u - cur_u) / period_u).round();
                    if turns != 0.0 {
                        let shift = turns * period_u;
                        loop_pieces[i].uv.0.0 += shift;
                        loop_pieces[i].uv.1.0 += shift;
                    }
                }
                // Pole-edge UV runs: the degenerate boundary pieces at a
                // periodic surface's pole have ambiguous longitude; place
                // each run of them to connect the adjacent seam copies so
                // the face loop closes in UV.
                for run in &pole_runs {
                    let prev_u = loop_pieces[(run[0] + n - 1) % n].uv.1.0;
                    let next_idx = (run[0] + run.len()) % n;
                    let next_u = loop_pieces[next_idx].uv.0.0;
                    let widths: Vec<f64> = run
                        .iter()
                        .map(|&i| (loop_pieces[i].uv.1.0 - loop_pieces[i].uv.0.0).abs())
                        .collect();
                    let total_width: f64 = widths.iter().sum();
                    if total_width <= 1.0e-12 {
                        continue;
                    }
                    let mut delta = next_u - prev_u;
                    // A pole is gone round once at most: the pieces up to
                    // the next pole were unrolled a turn too far.
                    let turns = ((delta.abs() - 1.0e-9) / period_u).floor();
                    if turns >= 1.0 {
                        let back = -turns * period_u * delta.signum();
                        delta += back;
                        let mut idx = next_idx;
                        while !on_pole[idx] {
                            let end = loop_pieces[idx].uv.1.0;
                            loop_pieces[idx].uv.0.0 += back;
                            loop_pieces[idx].uv.1.0 += back;
                            idx = (idx + 1) % n;
                            // Unrolling began at the first piece: it stays
                            // where the last one does not reach it.
                            if idx == 0 && (loop_pieces[0].uv.0.0 - end).abs() > 0.5 * period_u {
                                break;
                            }
                        }
                    }
                    if delta.abs() <= 1.0e-9 {
                        let stored: f64 = run
                            .iter()
                            .map(|&i| loop_pieces[i].uv.1.0 - loop_pieces[i].uv.0.0)
                            .sum();
                        delta = stored;
                    }
                    // The pieces part where a cut comes to the pole, at its
                    // longitude; where that is not known, by their widths.
                    let joints: Vec<f64> = run[..run.len() - 1]
                        .iter()
                        .map(|&i| loop_pieces[i].uv.1.0)
                        .collect();
                    let places = pole_places(&joints, prev_u, delta, period_u);
                    let mut cumulative = 0.0;
                    for (k, &pi) in run.iter().enumerate() {
                        let shared = |k: usize, reached: f64| match &places {
                            Some(places) if k > 0 && k < run.len() => places[k - 1],
                            _ => prev_u + delta * (reached / total_width),
                        };
                        let u0 = shared(k, cumulative);
                        cumulative += widths[k];
                        let u1 = shared(k + 1, cumulative);
                        loop_pieces[pi].uv.0.0 = u0;
                        loop_pieces[pi].uv.1.0 = u1;
                        let straight =
                            uv_dir_straight(loop_pieces[pi].uv.0, loop_pieces[pi].uv.1, t);
                        loop_pieces[pi].dir = straight;
                        loop_pieces[pi].dir_to = straight;
                    }
                }
                let min_u = loop_pieces
                    .iter()
                    .flat_map(|p| [p.uv.0.0, p.uv.1.0])
                    .fold(f64::INFINITY, f64::min);
                let turns = (min_u / period_u + 1.0e-9).floor();
                if turns.is_finite() && turns != 0.0 {
                    let shift = -turns * period_u;
                    for piece in &mut loop_pieces {
                        piece.uv.0.0 += shift;
                        piece.uv.1.0 += shift;
                    }
                }
            }
            if period_v > 0.0 && loop_pieces.len() > 1 {
                let mut last_v: Option<f64> = None;
                for p in loop_pieces.iter_mut() {
                    if let Some(prev) = last_v {
                        let turns = ((prev - p.uv.0.1) / period_v).round();
                        if turns != 0.0 {
                            let shift = turns * period_v;
                            p.uv.0.1 += shift;
                            p.uv.1.1 += shift;
                        }
                    }
                    last_v = Some(p.uv.1.1);
                }
                // A meridian has no points off its own domain, where a torus
                // or a periodic spline wraps by itself.
                if let Surface::Revolution(turned) = &surface {
                    let least = loop_pieces
                        .iter()
                        .flat_map(|p| [p.uv.0.1, p.uv.1.1])
                        .fold(f64::INFINITY, f64::min);
                    let turns = ((least - turned.v_domain().0) / period_v + 1.0e-9).floor();
                    if turns.is_finite() {
                        for p in &mut loop_pieces {
                            p.uv.0.1 -= turns * period_v;
                            p.uv.1.1 -= turns * period_v;
                        }
                    }
                }
            }
            let start = pieces.len();
            pieces.extend(loop_pieces);
            loop_ranges.push((start, pieces.len() - start));
        }
        if ok {
            holes_into_window(
                &mut pieces,
                &loop_ranges,
                outer_loop_index,
                (period_u, period_v),
            );
            let mut sections: Vec<UvPiece> = Vec::new();
            for (index, piece) in split.sections.iter().enumerate() {
                if !piece
                    .faces
                    .iter()
                    .any(|(piece_side, f)| *piece_side == side && *f == face)
                {
                    continue;
                }
                match pcurve_uv_piece(split, index, side, face, true, None) {
                    Some(mut up) => {
                        // A fit's end tangent is carried off where the curve
                        // turns sharply beside a pole; the section's own is
                        // exact.
                        let fitted = split
                            .pcurves
                            .get(&(index, side, face))
                            .is_some_and(|pc| matches!(pc.curve, Curve2::Spline(_)));
                        if fitted {
                            let (from, to) = piece.range;
                            up.dir = uv_tangent(&surface, &up.curve, from).unwrap_or(up.dir);
                            up.dir_to = uv_tangent(&surface, &up.curve, to).unwrap_or(up.dir_to);
                        }
                        sections.push(up);
                    }
                    None => {
                        ok = false;
                        break;
                    }
                }
            }
            if ok && (period_u > 0.0 || period_v > 0.0) && !sections.is_empty() {
                let mut vertex_uv: BTreeMap<usize, Vec<(f64, f64)>> = BTreeMap::new();
                for piece in &pieces {
                    vertex_uv.entry(piece.ends.0).or_default().push(piece.uv.0);
                    vertex_uv.entry(piece.ends.1).or_default().push(piece.uv.1);
                }
                // The face's window in its own parameters: the boundary
                // loops' range.
                let mut window_lo = (f64::INFINITY, f64::INFINITY);
                let mut window_hi = (f64::NEG_INFINITY, f64::NEG_INFINITY);
                for &(start, len) in &loop_ranges {
                    for p in &pieces[start..start + len] {
                        window_lo.0 = window_lo.0.min(p.uv.0.0).min(p.uv.1.0);
                        window_hi.0 = window_hi.0.max(p.uv.0.0).max(p.uv.1.0);
                        window_lo.1 = window_lo.1.min(p.uv.0.1).min(p.uv.1.1);
                        window_hi.1 = window_hi.1.max(p.uv.0.1).max(p.uv.1.1);
                    }
                }
                for section in &mut sections {
                    let mut shift = (0.0, 0.0);
                    let mut found = (false, false);
                    // A section ends on boundary vertices; each image of an
                    // end vertex offers a whole-period shift. A vertex on a
                    // seam has an image on each side of the window, and the
                    // section belongs on the side its middle lies on: the
                    // shift that brings the middle into the window wins,
                    // the least shift among those, and the least of all
                    // where none does (a section crossing a seam of a torus
                    // otherwise met its own vertex on the far copy). The
                    // middle is the image's own: that of the two ends lies
                    // on the seam itself where both of them do.
                    let middle_uv = pcurve_middle(split, section.piece, side, face);
                    for axis in 0..2 {
                        let period = if axis == 0 { period_u } else { period_v };
                        if period <= 0.0 {
                            continue;
                        }
                        let pick = |uv: (f64, f64)| if axis == 0 { uv.0 } else { uv.1 };
                        let (lo, hi) = (pick(window_lo), pick(window_hi));
                        let middle = middle_uv
                            .map_or_else(|| 0.5 * (pick(section.uv.0) + pick(section.uv.1)), pick);
                        let slack = 1.0e-9 * period;
                        let mut best: Option<(bool, f64)> = None;
                        for (vertex, uv) in [
                            (section.ends.0, section.uv.0),
                            (section.ends.1, section.uv.1),
                        ] {
                            let Some(candidates) = vertex_uv.get(&vertex) else {
                                continue;
                            };
                            for candidate in candidates {
                                let k = ((pick(*candidate) - pick(uv)) / period).round() * period;
                                let inside = lo.is_finite()
                                    && middle + k >= lo - slack
                                    && middle + k <= hi + slack;
                                let better = match best {
                                    None => true,
                                    Some((was_inside, was)) => {
                                        (inside && !was_inside)
                                            || (inside == was_inside && k.abs() < was.abs())
                                    }
                                };
                                if better {
                                    best = Some((inside, k));
                                }
                            }
                        }
                        if let Some((_, k)) = best {
                            if axis == 0 {
                                shift.0 = k;
                                found.0 = true;
                            } else {
                                shift.1 = k;
                                found.1 = true;
                            }
                        }
                    }
                    if !found.0 || !found.1 {
                        let mut loop_lo = (f64::INFINITY, f64::INFINITY);
                        let mut loop_hi = (f64::NEG_INFINITY, f64::NEG_INFINITY);
                        for &(start, len) in &loop_ranges {
                            for p in &pieces[start..start + len] {
                                loop_lo.0 = loop_lo.0.min(p.uv.0.0).min(p.uv.1.0);
                                loop_hi.0 = loop_hi.0.max(p.uv.0.0).max(p.uv.1.0);
                                loop_lo.1 = loop_lo.1.min(p.uv.0.1).min(p.uv.1.1);
                                loop_hi.1 = loop_hi.1.max(p.uv.0.1).max(p.uv.1.1);
                            }
                        }
                        if period_u > 0.0 && !found.0 && loop_lo.0.is_finite() {
                            let loop_center = 0.5 * (loop_lo.0 + loop_hi.0);
                            let sec_center = 0.5 * (section.uv.0.0 + section.uv.1.0);
                            shift.0 = ((loop_center - sec_center) / period_u).round() * period_u;
                        }
                        if period_v > 0.0 && !found.1 && loop_lo.1.is_finite() {
                            let loop_center = 0.5 * (loop_lo.1 + loop_hi.1);
                            let sec_center = 0.5 * (section.uv.0.1 + section.uv.1.1);
                            shift.1 = ((loop_center - sec_center) / period_v).round() * period_v;
                        }
                    }
                    if shift.0.abs() > 1.0e-9 || shift.1.abs() > 1.0e-9 {
                        section.uv.0.0 += shift.0;
                        section.uv.1.0 += shift.0;
                        section.uv.0.1 += shift.1;
                        section.uv.1.1 += shift.1;
                    }
                }
            }
            pieces.extend(sections);
        }
        if ok {
            let mut outer_sign: Option<f64> = None;
            for (loop_index, (start, len)) in loop_ranges.iter().copied().enumerate() {
                let area = ring_uv_area(&surface, &pieces[start..start + len]);
                if loop_index == outer_loop_index && area.abs() > 1.0e-12 {
                    outer_sign = Some(area.signum());
                }
                if area < 0.0 {
                    reverse_loop_pieces(&mut pieces[start..start + len]);
                }
            }
            return Ok((pieces, outer_sign));
        }
        pieces.clear();
        loop_ranges.clear();
    }
    // A periodic wall's ring (the revolution face's two seam copies plus a
    // closed rim circle, the full cylinder wall's seam plus closed rims
    // alike): per-vertex uv propagation would fold both copies onto one u
    // branch and collapse the whole ring onto the seam line, and a
    // mid-point anchor pins a closed piece's two ends onto one branch (its
    // ends are one 3D point — no anchor can express the span). The
    // reference resolves this with per-copy pcurves; the faces without a
    // pcurve pipeline answer the same through loop-order uv continuation:
    // every use's uv is whole-period shifted off the previous use's end,
    // and a full-turn piece's far end unwraps along the edge itself.
    //
    // The continuation regime takes the faces whose ring wraps the whole
    // period — a ring carrying a full-turn closed piece (the revolution
    // faces by construction). A partial-period wall (a seam-split half) is
    // served by the arc-midpoint seam fix instead: its imprint sections
    // belong inside the face's own uv window, which the continuation's
    // ring-centered anchor does not know.
    let loops = own.topo().face_loops(face).ok_or(BoolError::Missing)?;
    // The continuation regime reads the face's own EDGES, not the split
    // pieces: a wall plane crossing the whole height cuts the rim circles
    // into arcs whose pieces no longer close, while the edges still do —
    // and the loop-order continuation handles the wrap through the shared
    // arc vertices naturally.
    let full_turn_ring = own.topo().face_loops(face).is_some_and(|loops| {
        loops.iter().any(|loop_| {
            loop_.uses.iter().any(|use_| {
                own.edge(use_.edge).is_ok_and(|g| {
                    matches!(g.curve, Curve3::Circle(_))
                        && g.range.1 - g.range.0 >= std::f64::consts::TAU - t.angular
                }) && own.topo().edge_start(use_.edge) == own.topo().edge_end(use_.edge)
            })
        })
    });
    let has_seam_edge = own.topo().face_loops(face).is_some_and(|loops| {
        loops.iter().any(|loop_| {
            let mut counts: BTreeMap<ocad_topo::EdgeId, usize> = BTreeMap::new();
            for use_ in &loop_.uses {
                *counts.entry(use_.edge).or_default() += 1;
            }
            counts.values().any(|&count| count > 1)
        })
    });
    let period_u = ocad_topoalgo::projection::surface_periods(&surface).0;
    let closed_wall = wall_has_seam(own, face, &surface);
    let cursor_face = closed_wall
        || matches!(surface, Surface::Revolution(_))
        || (matches!(surface, Surface::Cylinder(_) | Surface::Sphere(_))
            && (full_turn_ring || has_seam_edge));
    let seam_fix_face = matches!(surface, Surface::Cylinder(_)) && !cursor_face;
    let mut assigned: BTreeMap<usize, f64> = BTreeMap::new();
    let mut cursor_u: Option<f64> = None;
    let mut cursor_vertex: Option<usize> = None;
    let solid_own = own.solid_faces(SolidId(0)).is_ok();
    for uses in loops.iter() {
        let mut loop_edge_counts: BTreeMap<ocad_topo::EdgeId, usize> = BTreeMap::new();
        for use_ in &uses.uses {
            *loop_edge_counts.entry(use_.edge).or_default() += 1;
        }
        let mut loop_pieces: Vec<UvPiece> = Vec::new();
        for use_ in &uses.uses {
            if solid_own
                && matches!(surface, Surface::Sphere(_))
                && loop_edge_counts.get(&use_.edge).copied().unwrap_or(0) > 1
            {
                continue;
            }
            let Some(indices) = pieces_of_edge.get(&use_.edge) else {
                continue;
            };
            // A split edge contributes its pieces in ascending param
            // order; a backward use walks them in reverse.
            let mut indices = indices.clone();
            if !use_.sense.is_forward() {
                indices.reverse();
            }
            for index in indices {
                let piece = &split.edges[index - split.sections.len()];
                let (uv0, uv1) = (
                    to_uv_raw(split.point(piece.ends.0))?,
                    to_uv_raw(split.point(piece.ends.1))?,
                );
                let (from, to, mut uv_from, mut uv_to) = if use_.sense.is_forward() {
                    (piece.ends.0, piece.ends.1, uv0, uv1)
                } else {
                    (piece.ends.1, piece.ends.0, uv1, uv0)
                };
                // Whether the stored image runs the edge's own raw
                // direction; the closed-turn unwrap below re-anchors it and
                // overrides the flag.
                let mut face_forward_override: Option<bool> = None;
                if cursor_face {
                    // Chain continuation: the loop is connected, so the
                    // piece starting at the chain's last vertex takes the
                    // chain's uv EXACTLY — the raw u of a shared seam
                    // vertex carries ± whole-period noise (the stored 3D
                    // sits at atan2's branch cut), and a round()-anchored
                    // shift re-derives the branch from the noisy raw,
                    // which lands ±1 turn off at the half-period wrap
                    // boundary. Only a chain restart (a piece whose start
                    // vertex the chain never visited) falls back to the
                    // nearest-branch shift.
                    if let (Some(cursor), Some(vertex)) = (cursor_u, cursor_vertex) {
                        if from == vertex {
                            uv_from.0 = cursor;
                        } else {
                            shift_uv_branch(&mut uv_from, cursor, period_u);
                        }
                    }
                    // The seam vertices' raw u carries ± whole-period noise
                    // (the stored 3D sits at atan2's branch cut): a
                    // non-turning piece's far end takes the branch nearest
                    // its near end.
                    {
                        let mut u = uv_to.0;
                        while u - uv_from.0 > 0.5 * period_u {
                            u -= period_u;
                        }
                        while uv_from.0 - u > 0.5 * period_u {
                            u += period_u;
                        }
                        uv_to.0 = u;
                    }
                    let closed_turn = piece.ends.0 == piece.ends.1
                        && matches!(&piece.curve, Curve3::Circle(_))
                        && piece.range.1 - piece.range.0 >= std::f64::consts::PI;
                    let mut stored_raw_forward = use_.sense.is_forward();
                    // Every circle piece on a cylinder wall unwraps along
                    // its own edge: an arc cut by rulings can wrap half the
                    // period, its raw end sits on the far branch, and the
                    // nearest-branch rule would fold the true span onto the
                    // chord across the branch cut — the sector orbit's uv
                    // then tears and the rotational order reads garbage.
                    // The unwrap carries the true span (and with it the
                    // piece's true chord direction). The closed-turn arm
                    // alone is the revolution faces' standing form.
                    let unwrap_arc = !closed_turn
                        && matches!(surface, Surface::Cylinder(_) | Surface::Sphere(_))
                        && matches!(&piece.curve, Curve3::Circle(_));
                    // A closed full-turn piece unwraps FORWARD from its own
                    // range whatever the loop's use sense — its span is the
                    // ring's winding, which the ring normalization signs
                    // later. An open arc unwraps along its TRAVERSAL leg:
                    // unwrapping a backward-traversed arc forward-from-
                    // range.0 returns the far end of the wrong leg (the arc
                    // collapses onto its own start and the chain's cursor
                    // runs away down the loop).
                    if closed_wall && !matches!(&piece.curve, Curve3::Line(_)) {
                        if let Some(far) = unwrap_uv_along(
                            &surface,
                            &piece.curve,
                            piece.range,
                            uv_from,
                            stored_raw_forward,
                        ) {
                            // The vertex's own parameter on that branch:
                            // every piece there must name the same node.
                            shift_uv_branch(&mut uv_to, far.0, period_u);
                        }
                    } else if closed_turn || unwrap_arc {
                        // A full-turn cylinder rim unwraps along its loop
                        // traversal so opposite rims of a band close the
                        // parameter rectangle.
                        let sheet_own = own.solid_faces(SolidId(0)).is_err();
                        let cylinder_closed =
                            sheet_own && matches!(surface, Surface::Cylinder(_)) && closed_turn;
                        let unwrap_forward = if cylinder_closed {
                            use_.sense.is_forward()
                        } else {
                            closed_turn || use_.sense.is_forward()
                        };
                        if let Some(far) = unwrap_uv_along(
                            &surface,
                            &piece.curve,
                            piece.range,
                            uv_from,
                            unwrap_forward,
                        ) {
                            uv_to = far;
                            if matches!(surface, Surface::Cylinder(_)) && closed_turn {
                                stored_raw_forward = if cylinder_closed {
                                    use_.sense.is_forward()
                                } else {
                                    true
                                };
                            }
                        }
                    }
                    cursor_u = Some(uv_to.0);
                    cursor_vertex = Some(to);
                    face_forward_override = Some(stored_raw_forward);
                }
                let piece_forward =
                    face_forward_override.unwrap_or_else(|| use_.sense.is_forward());
                let dir = piece_uv_tangent(&surface, &piece.curve, piece.range, piece_forward, t)
                    .unwrap_or_else(|| uv_dir_straight(uv_from, uv_to, t));
                let dir_to =
                    piece_uv_tangent_end(&surface, &piece.curve, piece.range, piece_forward, t)
                        .unwrap_or_else(|| uv_dir_straight(uv_from, uv_to, t));
                if from == to && matches!(piece.curve, Curve3::Line(_)) {
                    let mid = 0.5 * (piece.range.0 + piece.range.1);
                    if let Ok(p_mid) = piece.curve.point(mid)
                        && (p_mid - split.point(from)).norm() <= 1.0e-7
                    {
                        continue;
                    }
                }
                loop_pieces.push(UvPiece {
                    piece: index,
                    ends: (from, to),
                    uv: (uv_from, uv_to),
                    dir,
                    dir_to,
                    curve: piece.curve.clone(),
                    range: piece.range,
                    face_forward: piece_forward,
                    pcurve_backed: false,
                    curvature: 0.0,
                });
            }
        }
        if seam_fix_face {
            seam_fix_pieces(&mut loop_pieces, &surface, true, &mut assigned, t);
        }
        let start = pieces.len();
        pieces.extend(loop_pieces);
        loop_ranges.push((start, pieces.len() - start));
    }
    crate::trace!(
        "sections",
        "face {side:?} {face:?}: split.sections {} matched {}",
        split.sections.len(),
        split
            .sections
            .iter()
            .filter(|piece| piece
                .faces
                .iter()
                .any(|(piece_side, f)| *piece_side == side && *f == face))
            .count()
    );
    let sections_start = pieces.len();
    // The rings' unwrapped u window (mean endpoint), the anchor the
    // section pieces shift into on a periodic face.
    let ring_u_center = if closed_wall && sections_start > 0 {
        let ends = pieces.iter().flat_map(|p| [p.uv.0.0, p.uv.1.0]);
        let (lo, hi) = ends.fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), u| {
            (lo.min(u), hi.max(u))
        });
        Some(0.5 * (lo + hi))
    } else if cursor_face && sections_start > 0 {
        let mut total = 0.0;
        let mut count = 0usize;
        for piece in &pieces[..sections_start] {
            total += piece.uv.0.0 + piece.uv.1.0;
            count += 2;
        }
        (count > 0).then_some(total / count as f64)
    } else {
        None
    };
    for (index, piece) in split.sections.iter().enumerate() {
        if !piece
            .faces
            .iter()
            .any(|(piece_side, f)| *piece_side == side && *f == face)
        {
            continue;
        }
        let (mut uv0, mut uv1) = (
            to_uv_raw(split.point(piece.ends_v.0))?,
            to_uv_raw(split.point(piece.ends_v.1))?,
        );
        let curve = split.piece_curve(index);
        if cursor_face {
            // The near end joins the ring's unwrapped window; the far end
            // unwraps along the section itself — a seam-crossing section
            // keeps its true span (per-endpoint shifts would fold one of
            // its ends onto the wrong branch).
            if let Some(center) = ring_u_center {
                shift_uv_branch(&mut uv0, center, period_u);
            }
            match unwrap_uv_along(&surface, &curve, piece.range, uv0, true) {
                Some(far) if closed_wall => {
                    shift_uv_branch(&mut uv1, far.0, period_u);
                    if let Some(center) = ring_u_center {
                        let mut mid = (0.5 * (uv0.0 + uv1.0), 0.0);
                        let from = mid.0;
                        shift_uv_branch(&mut mid, center, period_u);
                        uv0.0 += mid.0 - from;
                        uv1.0 += mid.0 - from;
                    }
                }
                Some(far) => uv1 = far,
                None => shift_uv_branch(&mut uv1, uv0.0, period_u),
            }
        }
        // Center each section image in the face's principal period window;
        // section pieces cut at the seam must not sit on a neighbouring
        // branch from the other operand's frame.
        if own.solid_faces(SolidId(0)).is_err() && period_u > 0.0 {
            let span = uv1.0 - uv0.0;
            if span.abs() <= period_u + 1.0e-9 {
                let mid = 0.5 * (uv0.0 + uv1.0);
                let turns = ((0.5 * period_u - mid) / period_u).round();
                let shift = turns * period_u;
                uv0.0 += shift;
                uv1.0 += shift;
            }
        }
        let dir = uv_dir_of_curve(&surface, &curve, piece.range, uv0, uv1, t)?;
        let dir_to = piece_uv_tangent_end(&surface, &curve, piece.range, true, t)
            .unwrap_or_else(|| uv_dir_straight(uv0, uv1, t));
        pieces.push(UvPiece {
            piece: index,
            ends: piece.ends_v,
            uv: (uv0, uv1),
            dir,
            dir_to,
            curve,
            range: piece.range,
            face_forward: true,
            pcurve_backed: false,
            curvature: 0.0,
        });
    }
    if seam_fix_face {
        seam_fix_pieces(
            &mut pieces[sections_start..],
            &surface,
            true,
            &mut assigned,
            t,
        );
    }
    // Normalize every ring to counter-clockwise in the face's uv frame:
    // STEP winds rings freely between faces of one solid, and a clockwise
    // ring mirrors the whole arrangement's partition - the walk then
    // traces the material regions with reversed orientation. The sign
    // comes from the pieces' own loop-order uv.
    let mut outer_sign: Option<f64> = None;
    for (loop_index, (start, len)) in loop_ranges.iter().copied().enumerate() {
        let area = ring_uv_area(&surface, &pieces[start..start + len]);
        if loop_index == outer_loop_index && area.abs() > 1.0e-12 {
            outer_sign = Some(area.signum());
        }
        if area < 0.0 {
            reverse_loop_pieces(&mut pieces[start..start + len]);
        }
    }
    Ok((pieces, outer_sign))
}

/// Whether a swept wall runs all the way round and holds its seam twice, away
/// from any pole. The two uses then need nodes of their own: they leave the
/// same vertex the same way, and only their `u` tells them apart.
fn wall_has_seam(own: &Body, face: FaceId, surface: &Surface) -> bool {
    match surface {
        Surface::Extrusion(_) => ocad_topoalgo::projection::surface_periods(surface).0 > 0.0,
        Surface::Revolution(_) => {
            let loops = own.topo().face_loops(face).unwrap_or(&[]);
            let mut met = BTreeSet::new();
            let mut twice = false;
            for use_ in loops.iter().flat_map(|loop_| &loop_.uses) {
                let on_pole = own.edge(use_.edge).map_or(true, |edge| {
                    edge.degenerated
                        || [edge.range.0, edge.range.1].iter().any(|&end| {
                            edge.curve
                                .point(end)
                                .is_ok_and(|p| ocad_topoalgo::on_revolution_axis(surface, p))
                        })
                });
                if on_pole {
                    return false;
                }
                twice |= !met.insert(use_.edge);
            }
            twice
        }
        _ => false,
    }
}

/// Shifts one uv pair's u by whole periods onto the branch nearest
/// `target` (the loop-order continuation rule).
fn shift_uv_branch(uv: &mut (f64, f64), target: f64, period: f64) {
    let turns = ((target - uv.0) / period).round();
    if turns.abs() > 1.0e-9 {
        uv.0 += turns * period;
    }
}

/// The far end of one full-turn uv piece: samples the edge in raw
/// parameter order and unwraps sample-to-sample from the near end's
/// branch, so the end carries the turn count the edge actually traveled
/// (the closed rim circle of a full-turn revolution ring ends one period
/// from its start, seam samples included).
fn unwrap_uv_along(
    surface: &Surface,
    curve: &Curve3,
    range: (f64, f64),
    uv_from: (f64, f64),
    forward: bool,
) -> Option<(f64, f64)> {
    const SAMPLES: usize = 32;
    // Sample in the TRAVERSAL direction: a backward use runs the edge from
    // its range end to its start, and unwrapping it forward-from-range.0
    // returns the far end of the wrong leg (the arc collapses onto its own
    // start and the chain's cursor runs away down the loop).
    let (t_from, t_to) = if forward {
        (range.0, range.1)
    } else {
        (range.1, range.0)
    };
    let period = ocad_topoalgo::projection::surface_periods(surface).0;
    let mut last = uv_from;
    for k in 1..=SAMPLES {
        let step = k as f64 / SAMPLES as f64;
        let tt = t_from + (t_to - t_from) * step;
        let p = curve.point(tt).ok()?;
        let (raw_u, v) = ocad_topoalgo::surface_to_uv(surface, p).ok()?;
        let u = last.0 + wrap_half_period(raw_u - last.0, period);
        last = (u, v);
    }
    Some(last)
}

/// A u difference wrapped into half a period to either side: the
/// branch-nearest form of the step between two raw parameter values. An
/// axis without a period keeps it.
fn wrap_half_period(du: f64, period: f64) -> f64 {
    if period <= 0.0 {
        return du;
    }
    let mut du = du % period;
    if du > 0.5 * period {
        du -= period;
    }
    if du < -0.5 * period {
        du += period;
    }
    du
}

/// The unit direction in which a curve on `surface` runs through its
/// parameters at `at`. `None` where the surface's map drops rank.
fn uv_tangent(surface: &Surface, curve: &Curve3, at: f64) -> Option<(f64, f64)> {
    let (u, v) = ocad_topoalgo::surface_to_uv(surface, curve.point(at).ok()?).ok()?;
    let (du, dv) = surface.derivatives(u, v).ok()?;
    let along = curve.derivative(at).ok()?;
    let (a, b, c) = (du.dot(&du), du.dot(&dv), dv.dot(&dv));
    let (p, q) = (du.dot(&along), dv.dot(&along));
    let det = a * c - b * b;
    if det <= 1.0e-18 * a.max(c).powi(2) {
        return None;
    }
    let way = nalgebra::Vector2::new(p * c - q * b, q * a - p * b).try_normalize(0.0)?;
    Some((way.x, way.y))
}

/// The unit uv tangent leaving a piece's traversal start: the uv chord of
/// a tiny step along the traversal direction. The end-to-end chord of an
/// arc that wraps half the period points across the branch cut and cannot
/// order a rotation — the reference wire builder's vertex entries carry
/// the tangent angle at the vertex for exactly this reason. The direction
/// is frame-invariant under whole-period shifts, so the raw branch serves.
fn piece_uv_tangent(
    surface: &Surface,
    curve: &Curve3,
    range: (f64, f64),
    forward: bool,
    t: &Tolerances,
) -> Option<(f64, f64)> {
    piece_uv_tangent_at(surface, curve, range, forward, false, t)
}

/// The same tangent sampled near the end of the traversal.
fn piece_uv_tangent_end(
    surface: &Surface,
    curve: &Curve3,
    range: (f64, f64),
    forward: bool,
    t: &Tolerances,
) -> Option<(f64, f64)> {
    piece_uv_tangent_at(surface, curve, range, forward, true, t)
}

fn piece_uv_tangent_at(
    surface: &Surface,
    curve: &Curve3,
    range: (f64, f64),
    forward: bool,
    at_end: bool,
    t: &Tolerances,
) -> Option<(f64, f64)> {
    if span_is_zero(range) {
        return None;
    }
    let (t_from, t_to) = if forward {
        (range.0, range.1)
    } else {
        (range.1, range.0)
    };
    let span = t_to - t_from;
    let (ta, tb) = if at_end {
        (
            t_from + span * (1.0 - 2.0e-3),
            t_from + span * (1.0 - 1.0e-3),
        )
    } else {
        (t_from + span * 1.0e-3, t_from + span * 2.0e-3)
    };
    let p0 = curve.point(ta).ok()?;
    let p1 = curve.point(tb).ok()?;
    let uv0 = ocad_topoalgo::surface_to_uv(surface, p0).ok()?;
    let uv1 = ocad_topoalgo::surface_to_uv(surface, p1).ok()?;
    let period = ocad_topoalgo::projection::surface_periods(surface).0;
    let du = wrap_half_period(uv1.0 - uv0.0, period);
    Some(uv_dir_straight(uv0, (uv0.0 + du, uv1.1), t))
}

/// Whether a param range carries no traversal (a degenerated edge).
fn span_is_zero(range: (f64, f64)) -> bool {
    (range.1 - range.0).abs() <= 1.0e-12
}

/// One ring's uv winding for the partial-period walls: arcs first (their
/// own 3D midpoints fix the face's unwrapped frame — the two halves of a
/// split wall share their seam vertices, so rulings alone cannot), then
/// rulings propagate through shared vertices.
fn seam_fix_pieces(
    pieces: &mut [UvPiece],
    surface: &Surface,
    periodic: bool,
    assigned: &mut BTreeMap<usize, f64>,
    t: &Tolerances,
) {
    if !periodic {
        return;
    }
    // Arc pieces first: an iso-v arc's own 3D midpoint fixes the face's
    // unwrapped frame (the two halves of a split wall share their seam
    // vertices, so rulings alone cannot).
    pieces.sort_by_key(|p| !matches!(p.curve, Curve3::Circle(_)));
    let tau = std::f64::consts::TAU;
    for piece in pieces.iter_mut() {
        // Keep the piece's own ends close together; arcs wrap around
        // their own 3D midpoint (its lateral angle picks the branch).
        if let (Curve3::Circle(c), Surface::Cylinder(cyl)) = (&piece.curve, surface) {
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
        // Adopt the ring-assigned branch for every end vertex exactly:
        // the anchor may pick a branch one whole turn off the ring's, and
        // the two ends can need *different* turns - a turns-shift on the
        // whole piece cannot express that, and mixed branches cancel the
        // ring's uv area downstream.
        if let Some(u) = assigned.get(&piece.ends.0) {
            piece.uv.0.0 = *u;
        }
        if let Some(u) = assigned.get(&piece.ends.1) {
            piece.uv.1.0 = *u;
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
        // The direction must agree with the *fixed* uv: pieces whose raw
        // image crossed the seam had their direction computed on wrapped
        // coordinates and point backwards otherwise, which reorders every
        // turn they take in the wire walk. The tangent (not the chord) —
        // the whole-period arcs' chords point across the branch.
        piece.dir = piece_uv_tangent(surface, &piece.curve, piece.range, piece.face_forward, t)
            .unwrap_or_else(|| uv_dir_straight(piece.uv.0, piece.uv.1, t));
        piece.dir_to =
            piece_uv_tangent_end(surface, &piece.curve, piece.range, piece.face_forward, t)
                .unwrap_or_else(|| uv_dir_straight(piece.uv.0, piece.uv.1, t));
    }
}

/// One ring's signed uv area from its built pieces (order-independent for
/// a closed ring): chord shoelace plus the plane-circle segment
/// corrections, all in the built (traversal) direction. The correction's
/// delta is the raw parameter advance of that direction (`face_forward`),
/// not the stored uv order.
fn reverse_uv_piece(piece: &mut UvPiece) {
    let (d0, d1) = (piece.dir, piece.dir_to);
    piece.ends = (piece.ends.1, piece.ends.0);
    piece.uv = (piece.uv.1, piece.uv.0);
    piece.dir = (-d1.0, -d1.1);
    piece.dir_to = (-d0.0, -d0.1);
    piece.face_forward = !piece.face_forward;
    piece.curvature = -piece.curvature;
}

fn reverse_loop_pieces(pieces: &mut [UvPiece]) {
    pieces.reverse();
    for piece in pieces.iter_mut() {
        reverse_uv_piece(piece);
    }
}

/// Twice the signed planar area of one unwrapped uv polyline on a
/// periodic carrier. A sphere cycle that winds around a pole is closed
/// through that pole so the seam cut does not dominate the winding.
fn uv_polyline_twice_area(poly: &[(f64, f64)], sphere: bool) -> f64 {
    let mut twice = 0.0;
    for pair in poly.windows(2) {
        let (a, b) = (pair[0], pair[1]);
        twice += a.0 * b.1 - b.0 * a.1;
    }
    let (Some(&first), Some(&last)) = (poly.first(), poly.last()) else {
        return 0.0;
    };
    let winding = if sphere {
        ((last.0 - first.0) / std::f64::consts::TAU).round() as i64
    } else {
        0
    };
    if winding != 0 {
        let pole = if winding > 0 {
            std::f64::consts::FRAC_PI_2
        } else {
            -std::f64::consts::FRAC_PI_2
        };
        twice += last.0 * pole - last.1 * last.0;
        twice += last.0 * pole - pole * first.0;
        twice += first.0 * first.1 - pole * first.0;
    } else {
        twice += last.0 * first.1 - last.1 * first.0;
    }
    twice
}

fn ring_uv_area(surface: &Surface, pieces: &[UvPiece]) -> f64 {
    if matches!(surface, Surface::Sphere(_)) {
        let tau = std::f64::consts::TAU;
        let mut polyall: Vec<(f64, f64)> = Vec::new();
        for piece in pieces {
            let mut poly = piece_uv_polyline(piece, surface);
            if let (Some(&prev), Some(&first)) = (polyall.last(), poly.first()) {
                let shift = ((prev.0 - first.0) / tau).round() * tau;
                if shift != 0.0 {
                    for p in poly.iter_mut() {
                        p.0 += shift;
                    }
                }
            }
            polyall.extend(poly);
        }
        return uv_polyline_twice_area(&polyall, true) / 2.0;
    }
    if let Some(area) = ring_line_integral(surface, pieces) {
        return area;
    }
    let mut twice = 0.0;
    for piece in pieces {
        let (a, b) = (piece.uv.0, piece.uv.1);
        twice += a.0 * b.1 - b.0 * a.1;
        if let (Surface::Plane(plane), Curve3::Circle(c)) = (surface, &piece.curve) {
            // The stored uv runs along the face loop, whose relation to the
            // raw curve direction is `face_forward`.
            let delta = if piece.face_forward {
                piece.range.1 - piece.range.0
            } else {
                piece.range.0 - piece.range.1
            };
            twice += ocad_topoalgo::planar_arc_twice_area(c, delta, &plane.normal());
        }
    }
    twice / 2.0
}

/// A ring's signed uv area as `-∮ v du` along its curves. `None` leaves the
/// ring to the chords between its vertices: a plane's circles are corrected
/// exactly there, `v` names one place where it is periodic only while each
/// piece begins where the last ended, and a ring open in `u` lacks the side
/// that would close it.
///
/// `du` along a piece depends neither on its period copy nor on its place in
/// the ring, which `seam_fix_pieces` reorders. A long section can bow past
/// its chord far enough to turn the sign, so the samples are doubled until
/// the area clears the change the last doubling made.
fn ring_line_integral(surface: &Surface, pieces: &[UvPiece]) -> Option<f64> {
    let chained = || {
        let ends = pieces.iter().zip(pieces.iter().cycle().skip(1));
        ends.into_iter().all(|(piece, next)| {
            let (from, to) = (piece.uv.1, next.uv.0);
            (from.0 - to.0).hypot(from.1 - to.1) <= 1.0e-5
        })
    };
    if matches!(surface, Surface::Plane(_))
        || (ocad_topoalgo::projection::surface_periods(surface).1 > 0.0 && !chained())
    {
        return None;
    }
    let v0 = pieces.first()?.uv.0.1;
    let mut last: Option<f64> = None;
    for refine in [1, 2, 4, 8, 16] {
        let (mut area, mut turn) = (0.0, 0.0);
        for piece in pieces {
            for pair in piece_uv_samples(piece, surface, refine).windows(2) {
                let du = pair[1].0 - pair[0].0;
                area -= (0.5 * (pair[0].1 + pair[1].1) - v0) * du;
                turn += du;
            }
        }
        if turn.abs() > 1.0e-6 {
            return None;
        }
        if last.is_some_and(|coarse: f64| area.abs() > 2.0 * (area - coarse).abs()) {
            return Some(area);
        }
        last = Some(area);
    }
    None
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
    range: (f64, f64),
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
        _ => Ok(piece_uv_tangent(surface, curve, range, true, t)
            .unwrap_or_else(|| uv_dir_straight(uv_from, uv_to, t))),
    }
}

/// Traces closed cycles over directed uv pieces with the reference rule:
/// at each node take the smallest clockwise turn from the reversed
/// incoming direction (the reference's wire splitter, clockwise-angle
/// rule); every traced face keeps its interior on the left. The regime
/// for the partial-period walls, whose pieces never wrap a full period.
#[allow(clippy::needless_range_loop)]
#[cfg(test)]
fn wire_walk_greedy(label: &str, pieces: &[UvPiece]) -> Result<Vec<Vec<(usize, bool)>>, BoolError> {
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
            (-piece.dir_to.0, -piece.dir_to.1)
        }
    };
    let arrival_dir = |he: usize| {
        let piece = &pieces[he / 2];
        if he.is_multiple_of(2) {
            piece.dir_to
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
            let travel = arrival_dir(current);
            let back = angle_of((-travel.0, -travel.1));
            let mut best: Option<usize> = None;
            let mut best_turn = f64::INFINITY;
            for candidate in 0..(2 * n) {
                if candidate == current ^ 1 || used[candidate] || chain.contains(&candidate) {
                    continue;
                }
                // Reference wire-splitter rule: the candidates
                // are the ways out of the current node only; the smallest
                // clockwise turn from the reversed incoming direction
                // picks among them.
                if ends_of(candidate).0 != node {
                    continue;
                }
                let turn = (back - angle_of(dir_of(candidate))).rem_euclid(std::f64::consts::TAU);
                if turn < best_turn {
                    best_turn = turn;
                    best = Some(candidate);
                }
            }
            let Some(next) = best else {
                return Err(BoolError::Undecidable(format!(
                    "wire walk stuck: face {label}, node {node}, chain {} of {} pieces",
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
                .map(|&he| (he / 2, he.is_multiple_of(2)))
                .collect::<Vec<(usize, bool)>>(),
        );
    }
    Ok(loops)
}

/// Traces the faces of the uv subdivision as orbits of a successor
/// bijection (the reference's DCEL face trace): the successor of a
/// half-edge is the entry before its twin in the twin's start vertex's
/// angle-ascending outgoing list. Every half-edge lies on exactly one
/// orbit, so no greedy walk can steal a later region's pieces — the
/// defect of the min-angle walk this replaces, and the defect that broke
/// the whole-turn band's rim welding.
///
/// Divergence from the reference, recorded: this stack's walls carry a
/// seam edge, whose two uses land on two period copies of the same split
/// piece (u and u + 2pi). The copies are one logical half-edge, so the
/// trace runs over deduplicated representatives — one per (split piece,
/// raw direction) — which removes the parallel-copy ties that funnel a
/// rotation into the wrong copy. A seam piece's two uses then appear in
/// the band orbit as the one edge used twice, and the whole-wall
/// out-and-back the copies would otherwise form never exists.
#[allow(clippy::needless_range_loop)]
fn wire_walk_dcel(
    label: &str,
    pieces: &[UvPiece],
    periods: (f64, f64),
    branch_nodes: bool,
) -> Result<Vec<Vec<(usize, bool)>>, BoolError> {
    let n = pieces.len();
    let uv_ends_of = |he: usize| {
        let piece = &pieces[he / 2];
        if he.is_multiple_of(2) {
            piece.uv
        } else {
            (piece.uv.1, piece.uv.0)
        }
    };
    let nodes = image_nodes(pieces, if branch_nodes { periods } else { (0.0, 0.0) });
    let start_node = |he: usize| -> ImageNode {
        let (from, to) = nodes[he / 2];
        if he.is_multiple_of(2) { from } else { to }
    };
    let dir_of = |he: usize| {
        let piece = &pieces[he / 2];
        if he.is_multiple_of(2) {
            piece.dir
        } else {
            (-piece.dir_to.0, -piece.dir_to.1)
        }
    };
    // Whether the half-edge runs the split piece's own raw direction: the
    // stored order matches the raw direction exactly on a forward use, and
    // on a backward use the stored direction is the raw reverse.
    let raw_forward = |he: usize| he.is_multiple_of(2) == pieces[he / 2].face_forward;
    let angle_of = |d: (f64, f64)| ocad_math::deterministic::atan2(d.1, d.0);

    // Logical half-edges: one representative per (split piece, raw
    // direction). The representative is the first half-edge in the array,
    // deterministic.
    let mut rep_of: Vec<usize> = vec![usize::MAX; 2 * n];
    if branch_nodes {
        for he in 0..(2 * n) {
            rep_of[he] = he;
        }
    } else {
        let mut first_of_key: BTreeMap<(usize, bool), usize> = BTreeMap::new();
        for he in 0..(2 * n) {
            let key = (pieces[he / 2].piece, raw_forward(he));
            let rep = *first_of_key.entry(key).or_insert(he);
            rep_of[he] = rep;
        }
    }

    let effective_angle_of = |he: usize| -> f64 {
        let tau = std::f64::consts::TAU;
        let theta = angle_of(dir_of(he)).rem_euclid(tau);
        let (from, to) = uv_ends_of(he);
        let chord = (to.0 - from.0, to.1 - from.1);
        let clen = chord.0.hypot(chord.1);
        let mut delta = 0.0;
        if clen > 1.0e-14 {
            let psi = angle_of(chord).rem_euclid(tau);
            delta = psi - theta;
            while delta > std::f64::consts::PI {
                delta -= tau;
            }
            while delta < -std::f64::consts::PI {
                delta += tau;
            }
        }
        let kappa = if he.is_multiple_of(2) {
            pieces[he / 2].curvature
        } else {
            -pieces[he / 2].curvature
        };
        let kappa_term = 1.0e-8 * (kappa / (1.0 + kappa.abs()));
        (theta + 1.0e-3 * delta + kappa_term).rem_euclid(tau)
    };
    // Outgoing representatives per vertex, ascending by departure angle.
    // A tiny chord-direction perturbation resolves tangential ties (an
    // arc tangent to a straight boundary edge) without disturbing any
    // resolved angular gap.
    // A closed piece whose uv image and curve interior both collapse onto
    // one point is a zero-length loop: it carries no area and its
    // arbitrary tangent would otherwise occupy an angular slot at the
    // vertex and hijack face traversal. A genuine closed curve shares its
    // endpoints in uv but keeps an interior point away from them.
    let collapsed_loop = |pi: usize| -> bool {
        let piece = &pieces[pi];
        if piece.ends.0 != piece.ends.1
            || (piece.uv.1.0 - piece.uv.0.0).hypot(piece.uv.1.1 - piece.uv.0.1) > 1.0e-12
        {
            return false;
        }
        let mid = 0.5 * (piece.range.0 + piece.range.1);
        let (dom_lo, dom_hi) = piece.curve.domain();
        let dom_span = (dom_hi - dom_lo).abs();
        let span = (piece.range.1 - piece.range.0).abs();
        let tiny_slice = dom_span.is_finite() && dom_span > 0.0 && span <= dom_span * 1.0e-8;
        if tiny_slice {
            return true;
        }
        match (piece.curve.point(piece.range.0), piece.curve.point(mid)) {
            (Ok(a), Ok(b)) => (a - b).norm() <= 1.0e-9,
            _ => false,
        }
    };
    let mut outgoing: BTreeMap<ImageNode, Vec<usize>> = BTreeMap::new();
    for he in 0..(2 * n) {
        if rep_of[he] == he && !collapsed_loop(he / 2) {
            outgoing.entry(start_node(he)).or_default().push(he);
        }
    }
    for list in outgoing.values_mut() {
        list.sort_by(|&a, &b| {
            effective_angle_of(a)
                .total_cmp(&effective_angle_of(b))
                .then(a.cmp(&b))
        });
    }
    let mut position: BTreeMap<usize, usize> = BTreeMap::new();
    for list in outgoing.values() {
        for (index, &he) in list.iter().enumerate() {
            position.insert(he, index);
        }
    }

    // Successor of one representative: the entry before its twin in the
    // twin's start vertex's list (the twin starts at this half-edge's end
    // vertex). The predecessor wraps cyclically.
    let successor_of = |he: usize| -> usize {
        let twin = rep_of[he ^ 1];
        let list = &outgoing[&start_node(twin)];
        let index = position[&twin];
        list[(index + list.len() - 1) % list.len()]
    };

    // Orbits of the successor bijection = the faces of the subdivision.
    let mut visited = vec![false; 2 * n];
    let mut loops = Vec::new();
    for start in 0..(2 * n) {
        if visited[start] || rep_of[start] != start || collapsed_loop(start / 2) {
            continue;
        }
        let mut orbit = Vec::new();
        let mut current = start;
        loop {
            visited[current] = true;
            orbit.push(current);
            current = successor_of(current);
            if current == start {
                break;
            }
            if visited[current] {
                // The successor is a bijection, so reentry means degenerate
                // node data; the orbit is discarded defensively.
                break;
            }
            if orbit.len() > 2 * n {
                return Err(BoolError::Undecidable(format!(
                    "wire walk overrun: face {label}, {} of {} pieces",
                    orbit.len(),
                    n
                )));
            }
        }
        if current != start {
            continue;
        }
        loops.push(
            orbit
                .iter()
                .map(|&he| (he / 2, he.is_multiple_of(2)))
                .collect::<Vec<(usize, bool)>>(),
        );
    }
    Ok(loops)
}

/// Splits an immediate forward/backward use pair of one edge into its own
/// wire, matching the reference wire splitter's standalone slit loops.
fn split_backtrack_cycles(
    cycles: Vec<Vec<(usize, bool)>>,
    pieces: &[UvPiece],
) -> Vec<Vec<(usize, bool)>> {
    let directed = |(pi, forward): (usize, bool)| {
        let ends = pieces[pi].ends;
        if forward { ends } else { (ends.1, ends.0) }
    };
    let raw_forward = |(pi, forward): (usize, bool)| forward == pieces[pi].face_forward;
    let inverse = |a: (usize, bool), b: (usize, bool)| {
        pieces[a.0].piece == pieces[b.0].piece
            && raw_forward(a) != raw_forward(b)
            && directed(a).0 == directed(b).1
            && directed(a).1 == directed(b).0
    };
    let mut out = Vec::new();
    for cycle in cycles {
        let mut work = cycle.clone();
        let mut loops = Vec::new();
        loop {
            let n = work.len();
            if n < 2 {
                break;
            }
            let mut found = None;
            for i in 0..n {
                let j = (i + 1) % n;
                if inverse(work[i], work[j]) {
                    found = Some((i, j));
                    break;
                }
            }
            let Some((i, j)) = found else {
                break;
            };
            if n == 2 {
                loops.push(work.clone());
                work.clear();
                break;
            }
            if j == i + 1 {
                let first = work.remove(i);
                let second = work.remove(i);
                loops.push(vec![first, second]);
            } else {
                let Some(last) = work.pop() else { break };
                let first = work.remove(0);
                loops.push(vec![last, first]);
            }
        }
        if !work.is_empty() {
            loops.push(work);
        } else if loops.is_empty() {
            loops.push(cycle);
        }
        out.extend(loops);
    }
    out
}

/// Splits a traced cycle at repeated seam-branch nodes into the simple
/// boundary loops the reference wires preserve (touching outer and hole
/// boundaries stay separate wires; periodic copies keep distinct nodes).
fn split_touching_cycles(
    cycles: Vec<Vec<(usize, bool)>>,
    pieces: &[UvPiece],
    periods: (f64, f64),
) -> Vec<Vec<(usize, bool)>> {
    let ends_of = image_nodes(pieces, periods);
    let mut out = Vec::new();
    for cycle in cycles {
        let mut path: Vec<(usize, bool)> = Vec::new();
        let mut nodes: Vec<ImageNode> = Vec::new();
        let mut index: BTreeMap<ImageNode, usize> = BTreeMap::new();
        let mut loops = Vec::new();
        let mut valid = true;
        for &(pi, forward) in &cycle {
            let (from, to) = ends_of[pi];
            let (n0, n1) = if forward { (from, to) } else { (to, from) };
            if nodes.is_empty() {
                nodes.push(n0);
                index.insert(n0, 0);
            } else if nodes.last().copied() != Some(n0) {
                valid = false;
                break;
            }
            if n0 == n1 {
                loops.push(vec![(pi, forward)]);
                continue;
            }
            if let Some(&pos) = index.get(&n1) {
                path.push((pi, forward));
                let sub = path.split_off(pos);
                if !sub.is_empty() {
                    loops.push(sub);
                }
                nodes.truncate(pos + 1);
                index.clear();
                for (i, &node) in nodes.iter().enumerate() {
                    index.insert(node, i);
                }
            } else {
                path.push((pi, forward));
                let pos = nodes.len();
                nodes.push(n1);
                index.insert(n1, pos);
            }
        }
        if !valid || !path.is_empty() || loops.is_empty() {
            out.push(cycle);
        } else {
            out.extend(loops);
        }
    }
    out
}

/// Signed uv area per traced cycle (chord shoelace + exact circular
/// segment corrections for arcs that curve in uv).
fn with_areas(
    own: &Body,
    face: FaceId,
    split: &Split,
    cycles: &[Vec<(usize, bool)>],
    pieces: &[UvPiece],
) -> Result<Vec<Cycle>, BoolError> {
    let geometry = own.face(face).map_err(|_| BoolError::Missing)?;
    let surface = geometry.surface.clone();
    let sphere = matches!(surface, Surface::Sphere(_));
    let mut out = Vec::with_capacity(cycles.len());
    for cycle in cycles {
        let mut twice = 0.0;
        if let Surface::Plane(plane) = &surface {
            for &(piece, forward) in cycle {
                let uv_piece = &pieces[piece];
                if let Curve3::Circle(c) = &uv_piece.curve {
                    let (a, b) = if forward {
                        (uv_piece.uv.0, uv_piece.uv.1)
                    } else {
                        (uv_piece.uv.1, uv_piece.uv.0)
                    };
                    twice += a.0 * b.1 - b.0 * a.1;
                    let along_raw = forward == uv_piece.face_forward;
                    let span = split.piece_range(uv_piece.piece);
                    let delta = if along_raw {
                        span.1 - span.0
                    } else {
                        span.0 - span.1
                    };
                    twice += ocad_topoalgo::planar_arc_twice_area(c, delta, &plane.normal());
                } else {
                    let mut poly = piece_uv_polyline(uv_piece, &surface);
                    if !forward {
                        poly.reverse();
                    }
                    for pair in poly.windows(2) {
                        let (a, b) = (pair[0], pair[1]);
                        twice += a.0 * b.1 - b.0 * a.1;
                    }
                }
            }
        } else {
            let mut polyall: Vec<(f64, f64)> = Vec::new();
            let period = ocad_topoalgo::projection::surface_periods(&surface).0;
            // A band round the carrier runs its seam out and back and keeps
            // its zero area, which the exterior test of
            // `normalize_face_cycles` relies on.
            let mut walked = BTreeSet::new();
            let band = !cycle
                .iter()
                .all(|&(piece, _)| walked.insert(pieces[piece].piece));
            let turns_u = sphere || (!band && period > 0.0);
            for &(piece, forward) in cycle {
                let uv_piece = &pieces[piece];
                let mut poly = piece_uv_polyline(uv_piece, &surface);
                if !forward {
                    poly.reverse();
                }
                if turns_u && let (Some(&prev), Some(&first)) = (polyall.last(), poly.first()) {
                    let gap = prev.0 - first.0;
                    let shift = (gap / period).round() * period;
                    // A loop across the seam holds pieces of either branch;
                    // read apart, its area came out wrong even in sign. Off
                    // a sphere only a whole turn is such a change of branch:
                    // at a cone's apex the longitude jumps by any amount.
                    if shift != 0.0 && (sphere || (gap - shift).abs() <= 1.0e-6) {
                        for p in poly.iter_mut() {
                            p.0 += shift;
                        }
                    }
                }
                polyall.extend(poly);
            }
            twice = uv_polyline_twice_area(&polyall, sphere);
        }
        out.push(Cycle {
            uses: cycle.clone(),
            area: twice / 2.0,
        });
    }
    Ok(out)
}

/// Reverses one group of traced cycles wholesale: every cycle flips
/// traversal, keeping the outer/hole relationship intact.
fn flip_cycles(cycles: &mut [Cycle]) {
    for cycle in cycles {
        cycle.area = -cycle.area;
        cycle.uses.reverse();
        for use_ in cycle.uses.iter_mut() {
            use_.1 = !use_.1;
        }
    }
}

/// Normalizes one face's traced cycles so the material regions wind
/// positive: drops the exterior boundary and reorients a fully mirrored
/// partition.
///
/// The walk traces every half-edge once, so a face's partition is one
/// DCEL decomposition - but which side of it comes out positive depends
/// on how the operand's loop uses happened to orient the pieces. Two
/// structural facts hold regardless:
/// - the *exterior* boundary (the whole-face ring) has no twin in the
///   partition and its area equals the sum of the region areas;
/// - a partition whose every cycle is negative is the exact mirror of
///   its positive twin and flips wholesale.
fn normalize_face_cycles(cycles: &mut Vec<Cycle>, t: &Tolerances) {
    if cycles.len() < 2 {
        return;
    }
    let total: f64 = cycles.iter().map(|c| c.area.abs()).sum();
    if total <= t.linear {
        return;
    }
    let tol = total * 1e-6;
    let exterior = (0..cycles.len()).position(|i| {
        let a = cycles[i].area.abs();
        // Covers the union: twice its area is the whole partition area,
        // and an exterior has no twin of equal |area| in the partition.
        (2.0 * a - total).abs() <= tol
            && !cycles
                .iter()
                .enumerate()
                .any(|(j, c)| j != i && (c.area.abs() - a).abs() <= tol)
    });
    if let Some(i) = exterior {
        cycles.remove(i);
    }
    if cycles.iter().all(|c| c.area < 0.0) {
        flip_cycles(cycles);
    }
}

/// The longitudes `joints` of a pole's cuts, each moved by whole periods into
/// the stretch of `delta` from `from`; `None` unless they follow each other
/// along it, apart from its ends and one another.
fn pole_places(joints: &[f64], from: f64, delta: f64, period: f64) -> Option<Vec<f64>> {
    /// Below this a stretch of the pole is no width at all, radians.
    const SLACK: f64 = 1.0e-6;
    let mut reached = 0.0;
    let mut places = Vec::with_capacity(joints.len());
    for joint in joints {
        let along = ((joint - from) * delta.signum()).rem_euclid(period);
        if along <= reached + SLACK || along >= delta.abs() - SLACK {
            return None;
        }
        reached = along;
        places.push(from + along * delta.signum());
    }
    Some(places)
}

/// Whether a surface point sits at a sphere's pole, a cone's apex or where a
/// torus meets its own axis, where there is no longitude to read.
fn on_pole(surface: &Surface, p: Point3<f64>) -> bool {
    let s = match surface {
        Surface::Sphere(s) => s,
        Surface::Cone(s) => {
            return (p - s.apex()).norm() <= 1.0e-10 * (1.0 + p.coords.norm());
        }
        Surface::Torus(s) => {
            let d = p - s.center();
            let radial = d.dot(&s.x_dir()).hypot(d.dot(&s.y_dir()));
            return radial <= 1.0e-10 * (1.0 + p.coords.norm());
        }
        _ => return false,
    };
    let d = p - s.center();
    let polar = d.dot(&s.z_dir()).abs();
    let radial = d.norm();
    radial > 1.0e-14 && (polar - radial).abs() <= 1.0e-9 * radial.max(s.radius())
}

/// Samples one uv piece as a polyline in the piece's stored uv orientation.
fn piece_uv_polyline(uv_piece: &UvPiece, surface: &Surface) -> Vec<(f64, f64)> {
    piece_uv_samples(uv_piece, surface, 1)
}

/// [`piece_uv_polyline`] with `refine` times its spans on curved pieces.
fn piece_uv_samples(uv_piece: &UvPiece, surface: &Surface, refine: usize) -> Vec<(f64, f64)> {
    let (a, b) = (uv_piece.uv.0, uv_piece.uv.1);
    let (raw_a, raw_b) = if uv_piece.face_forward {
        (a, b)
    } else {
        (b, a)
    };
    if uv_piece.ends.0 == uv_piece.ends.1 && matches!(uv_piece.curve, Curve3::Line(_)) {
        return vec![a, b];
    }
    let (period_u, period_v) = ocad_topoalgo::projection::surface_periods(surface);
    let range = uv_piece.range;
    let span = range.1 - range.0;
    if span.abs() <= 1.0e-14 {
        return vec![a, b];
    }
    let samples = match &uv_piece.curve {
        Curve3::Line(_) => 1usize,
        Curve3::Circle(_) => 32usize * refine,
        _ => 16usize * refine,
    };
    let mut points = Vec::with_capacity(samples + 1);
    let mut prev_u = raw_a.0;
    let mut prev_v = raw_a.1;
    for k in 0..=samples {
        let frac = k as f64 / samples as f64;
        let param = range.0 + span * frac;
        let Some(p) = uv_piece.curve.point(param).ok() else {
            return vec![a, b];
        };
        if on_pole(surface, p) {
            let uv = if k == 0 {
                raw_a
            } else if k == samples {
                raw_b
            } else {
                (
                    raw_a.0 + (raw_b.0 - raw_a.0) * frac,
                    raw_a.1 + (raw_b.1 - raw_a.1) * frac,
                )
            };
            prev_u = uv.0;
            prev_v = uv.1;
            points.push(uv);
            continue;
        }
        let Some((mut u, mut v)) =
            ocad_topoalgo::surface_to_uv_seeded(surface, p, Some((prev_u, prev_v))).ok()
        else {
            return vec![a, b];
        };
        if period_u > 0.0 {
            u += ((prev_u - u) / period_u).round() * period_u;
        }
        if period_v > 0.0 {
            v += ((prev_v - v) / period_v).round() * period_v;
        }
        prev_u = u;
        prev_v = v;
        points.push((u, v));
    }
    if !uv_piece.face_forward {
        points.reverse();
    }
    if points.len() > 1 {
        if period_u > 0.0 {
            let shift = ((a.0 - points[0].0) / period_u).round() * period_u;
            for p in &mut points {
                p.0 += shift;
            }
        }
        if period_v > 0.0 {
            let shift = ((a.1 - points[0].1) / period_v).round() * period_v;
            for p in &mut points {
                p.1 += shift;
            }
        }
    }
    points
}

/// Flattens one cycle into a closed uv polygon in traversal order.
fn cycle_uv_polygon(cycle: &Cycle, pieces: &[UvPiece], surface: &Surface) -> Vec<(f64, f64)> {
    let mut polygon: Vec<(f64, f64)> = Vec::new();
    let push = |polygon: &mut Vec<(f64, f64)>, p: (f64, f64)| {
        if let Some(last) = polygon.last() {
            if (last.0 - p.0).hypot(last.1 - p.1) <= 1.0e-12 {
                return;
            }
        }
        polygon.push(p);
    };
    let period_u = ocad_topoalgo::projection::surface_periods(surface).0;
    for &(piece_index, forward) in &cycle.uses {
        let Some(uv_piece) = pieces.get(piece_index) else {
            continue;
        };
        let mut poly = piece_uv_polyline(uv_piece, surface);
        if !forward {
            poly.reverse();
        }
        if period_u > 0.0
            && let (Some(last), Some(first)) = (polygon.last(), poly.first())
        {
            let shift = ((last.0 - first.0) / period_u).round() * period_u;
            if shift != 0.0 {
                for p in poly.iter_mut() {
                    p.0 += shift;
                }
            }
        }
        for p in poly {
            push(&mut polygon, p);
        }
    }
    if polygon.len() > 1
        && let (Some(&first), Some(&last)) = (polygon.first(), polygon.last())
    {
        if matches!(surface, Surface::Sphere(_)) && period_u > 0.0 {
            let winding = ((last.0 - first.0) / period_u).round() as i64;
            if winding != 0 {
                let pole = if winding > 0 {
                    std::f64::consts::FRAC_PI_2
                } else {
                    -std::f64::consts::FRAC_PI_2
                };
                push(&mut polygon, (last.0, pole));
                push(&mut polygon, (first.0, pole));
            }
        }
        if polygon.len() > 1
            && let (Some(&first), Some(&last)) = (polygon.first(), polygon.last())
            && (first.0 - last.0).hypot(first.1 - last.1) <= 1.0e-12
        {
            polygon.pop();
        }
    }
    polygon
}

/// A uv witness just inside the oriented boundary loop on a spherical
/// carrier, found by stepping to both sides in 3D and keeping the side
/// that lies inside the face's trimmed domain.
fn sphere_loop_interior_uv(
    body: &Body,
    face: FaceId,
    cycle: &Cycle,
    pieces: &[UvPiece],
    surface: &Surface,
    t: &Tolerances,
) -> Option<(f64, f64)> {
    let Surface::Sphere(sphere) = surface else {
        return None;
    };
    let center = sphere.center();
    let radius = sphere.radius();
    for &(piece_index, forward) in &cycle.uses {
        let Some(piece) = pieces.get(piece_index) else {
            continue;
        };
        let span = (piece.range.1 - piece.range.0).abs();
        if span <= t.linear {
            continue;
        }
        let mid = 0.5 * (piece.range.0 + piece.range.1);
        let Ok(p) = piece.curve.point(mid) else {
            continue;
        };
        let Ok(deriv) = piece.curve.derivative(mid) else {
            continue;
        };
        let deriv = if forward == piece.face_forward {
            deriv
        } else {
            -deriv
        };
        let q = (p - center) / radius;
        if q.norm() <= 0.5 {
            continue;
        }
        let q = q.normalize();
        let tangent = deriv - q * deriv.dot(&q);
        let tn = tangent.norm();
        if tn <= 1.0e-12 {
            continue;
        }
        let tangent = tangent / tn;
        let left = q.cross(&tangent);
        let arc = span * radius * 0.05;
        let eps = (arc / radius.max(1.0)).clamp(1.0e-4, 1.0e-3);
        let q_off = (q * eps.cos() + left * eps.sin()).normalize();
        let candidate = center + q_off * radius;
        if let Ok((u, v)) = ocad_topoalgo::surface_to_uv(surface, candidate)
            && matches!(
                ocad_topoalgo::point_in_domain(body, face, u, v, t),
                Ok(ocad_topoalgo::DomainSide::Inside)
            )
        {
            return Some((u, v));
        }
    }
    None
}

/// Picks a point strictly inside the uv region bounded by `group` (outer
/// cycle first, holes after): scanline midpoints and the boundary centroid
/// are candidates, and the one farthest from every boundary chord wins.
/// The scanline gaps past which [`region_interior_uv`] samples only the
/// widest.
const INTERIOR_SCANLINES: usize = 64;

fn region_interior_uv(
    group: &[Cycle],
    pieces: &[UvPiece],
    surface: &Surface,
) -> Option<(f64, f64)> {
    let polygons: Vec<Vec<(f64, f64)>> = group
        .iter()
        .map(|cycle| cycle_uv_polygon(cycle, pieces, surface))
        .filter(|poly| poly.len() >= 3)
        .collect();
    if polygons.is_empty() {
        return None;
    }
    let mut ys: Vec<f64> = polygons
        .iter()
        .flat_map(|poly| poly.iter().map(|p| p.1))
        .filter(|y| y.is_finite())
        .collect();
    if ys.len() < 2 {
        return None;
    }
    ys.sort_by(f64::total_cmp);
    ys.dedup_by(|a, b| (*a - *b).abs() <= 1.0e-12);
    let segments: Vec<((f64, f64), (f64, f64))> = polygons
        .iter()
        .flat_map(|poly| (0..poly.len()).map(move |i| (poly[i], poly[(i + 1) % poly.len()])))
        .collect();
    let inside = |p: (f64, f64)| -> bool {
        let mut parity = false;
        for poly in &polygons {
            for i in 0..poly.len() {
                let (a, b) = (poly[i], poly[(i + 1) % poly.len()]);
                if (a.1 > p.1) != (b.1 > p.1) {
                    let x = a.0 + (p.1 - a.1) * (b.0 - a.0) / (b.1 - a.1);
                    if x > p.0 {
                        parity = !parity;
                    }
                }
            }
        }
        parity
    };
    let clearance = |p: (f64, f64)| -> f64 {
        segments
            .iter()
            .map(|&(a, b)| {
                let (dx, dy) = (b.0 - a.0, b.1 - a.1);
                let len2 = dx * dx + dy * dy;
                let t = if len2 > 0.0 {
                    (((p.0 - a.0) * dx + (p.1 - a.1) * dy) / len2).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                let q = (a.0 + t * dx, a.1 + t * dy);
                (p.0 - q.0).hypot(p.1 - q.1)
            })
            .fold(f64::INFINITY, f64::min)
    };
    // One scanline between each two neighbouring heights, each crossing
    // every segment, is quadratic in the region's size: a plate face with
    // hundreds of holes spent most of a cut here. Past `INTERIOR_SCANLINES`
    // gaps, only the midlines of the widest gaps are scanned (the widest gaps
    // hold the roomiest cells), each offering its widest interval; below it
    // every gap and every interval is a candidate, as always.
    let capped = ys.len() > INTERIOR_SCANLINES + 1;
    let lines: Vec<f64> = if capped {
        let mut gaps: Vec<(f64, usize)> = ys
            .windows(2)
            .enumerate()
            .map(|(index, pair)| (pair[1] - pair[0], index))
            .collect();
        gaps.sort_by(|a, b| b.0.total_cmp(&a.0).then(a.1.cmp(&b.1)));
        let mut chosen: Vec<usize> = gaps
            .iter()
            .take(INTERIOR_SCANLINES)
            .map(|&(_, index)| index)
            .collect();
        chosen.sort_unstable();
        chosen
            .into_iter()
            .map(|index| 0.5 * (ys[index] + ys[index + 1]))
            .collect()
    } else {
        ys.windows(2)
            .map(|pair| 0.5 * (pair[0] + pair[1]))
            .collect()
    };
    let mut candidates: Vec<(f64, f64)> = Vec::new();
    for y in lines {
        let mut xs: Vec<f64> = Vec::new();
        for poly in &polygons {
            for i in 0..poly.len() {
                let (a, b) = (poly[i], poly[(i + 1) % poly.len()]);
                if (a.1 > y) != (b.1 > y) {
                    let x = a.0 + (y - a.1) * (b.0 - a.0) / (b.1 - a.1);
                    if x.is_finite() {
                        xs.push(x);
                    }
                }
            }
        }
        xs.sort_by(f64::total_cmp);
        let intervals = xs
            .chunks_exact(2)
            .filter(|pair| pair[1] - pair[0] > 0.0)
            .map(|pair| (0.5 * (pair[0] + pair[1]), pair[1] - pair[0]));
        if capped {
            if let Some((x, _)) = intervals.fold(None, |best: Option<(f64, f64)>, (x, w)| {
                if best.is_none_or(|(_, bw)| w > bw) {
                    Some((x, w))
                } else {
                    best
                }
            }) {
                candidates.push((x, y));
            }
        } else {
            candidates.extend(intervals.map(|(x, _)| (x, y)));
        }
    }
    if candidates.is_empty() {
        let outer = &polygons[0];
        let centroid = (
            outer.iter().map(|p| p.0).sum::<f64>() / outer.len() as f64,
            outer.iter().map(|p| p.1).sum::<f64>() / outer.len() as f64,
        );
        candidates.push(centroid);
    }
    let mut best: Option<((f64, f64), f64)> = None;
    for candidate in candidates {
        if !candidate.0.is_finite() || !candidate.1.is_finite() || !inside(candidate) {
            continue;
        }
        let clear = clearance(candidate);
        if best.is_none_or(|(_, c)| clear > c) {
            best = Some((candidate, clear));
        }
    }
    best.map(|(p, _)| p)
}

/// Groups cycles into regions: positive cycles are outers, negative cycles
/// are holes of the smallest containing positive cycle, negatives with no
/// container bound the infinite face and are dropped. A cycle's mirror twin
/// (the same pieces walked the other way) never contains it — one boundary
/// is not a hole of itself.
///
/// A cycle of one closed piece alone is not a region candidate when the
/// face carries other pieces AND the piece's uv image is degenerate — a
/// full turn at constant v (a wall's rim or section circle: the loop
/// bounds no uv area, the cells live on both sides of the piece, and the
/// self-cycle would re-use the piece a third time). A closed piece whose
/// uv image encloses real area (the hole rim of a planar face) stands.
fn group_cycles(
    cycles: &[Cycle],
    pieces: &[UvPiece],
    surface: &Surface,
    t: &Tolerances,
) -> Result<Vec<Vec<Cycle>>, BoolError> {
    let multi_piece_face = pieces.len() > 1;
    let redundant = |cycle: &Cycle| {
        (cycle.uses.len() == 2
            && cycle.uses[0].0 == cycle.uses[1].0
            && cycle.uses[0].1 != cycle.uses[1].1)
            || (multi_piece_face && cycle.uses.len() == 1 && {
                let (piece, _) = cycle.uses[0];
                let uv = &pieces[piece];
                pieces[piece].ends.0 == pieces[piece].ends.1
                    && (uv.uv.0.1 - uv.uv.1.1).abs() <= t.linear
                    && (uv.uv.1.0 - uv.uv.0.0).abs() >= std::f64::consts::PI
            })
    };
    // A band round the carrier runs its seam out and back and reads zero
    // area: the sign is rounding, and it bounds material either way.
    let flat_band = |cycle: &Cycle| {
        let mut walked = BTreeSet::new();
        cycle.area.abs() <= FLAT_AREA
            && !cycle
                .uses
                .iter()
                .all(|&(piece, _)| walked.insert(pieces[piece].piece))
    };
    let mut outers: Vec<usize> = Vec::new();
    let mut holes: Vec<usize> = Vec::new();
    for (index, cycle) in cycles.iter().enumerate() {
        if redundant(cycle) {
            continue;
        }
        if cycle.area > 0.0 || flat_band(cycle) {
            outers.push(index);
        } else {
            holes.push(index);
        }
    }
    // A circle is one in the parameters, too, only on a plane.
    let flat = matches!(surface, Surface::Plane(_));
    let circle_uv = |cycle: &Cycle| -> Option<((f64, f64), f64)> {
        if !flat || cycle.uses.len() != 1 {
            return None;
        }
        let (piece, _) = cycle.uses[0];
        let up = pieces.get(piece)?;
        if up.ends.0 != up.ends.1 {
            return None;
        }
        let Curve3::Circle(circle) = &up.curve else {
            return None;
        };
        let center = ocad_topoalgo::surface_to_uv(surface, circle.center()).ok()?;
        let rim = up.uv.0;
        let radius = (rim.0 - center.0).hypot(rim.1 - center.1);
        (radius > t.linear).then_some((center, radius))
    };
    let mut groups: Vec<Vec<Cycle>> = outers.iter().map(|&i| vec![cycles[i].clone()]).collect();
    let container = |hole: usize, sample: (f64, f64)| -> Option<usize> {
        let mut best: Option<(usize, f64)> = None;
        for (group_index, &outer) in outers.iter().enumerate() {
            if share_piece(&cycles[hole], &cycles[outer]) {
                continue;
            }
            // Two circles nest by their exact radial relation: a witness
            // nudged off a hole rim can cross a thin annular gap (the
            // coincident-radius walls) and would drop the hole.
            let contained = if let (Some((hc, hr)), Some((oc, or))) =
                (circle_uv(&cycles[hole]), circle_uv(&cycles[outer]))
            {
                (hc.0 - oc.0).hypot(hc.1 - oc.1) + hr <= or + t.linear
            } else if flat && cycles[outer].uses.len() == 1 {
                let (piece, _) = cycles[outer].uses[0];
                let up = &pieces[piece];
                if up.ends.0 == up.ends.1
                    && let Curve3::Circle(circle) = &up.curve
                {
                    if let Ok(center) = ocad_topoalgo::surface_to_uv(surface, circle.center()) {
                        let rim = up.uv.0;
                        let radius = (rim.0 - center.0).hypot(rim.1 - center.1);
                        if radius > t.linear {
                            (sample.0 - center.0).hypot(sample.1 - center.1) < radius
                        } else {
                            uv_even_odd(sample, &cycles[outer], pieces, surface)
                        }
                    } else {
                        uv_even_odd(sample, &cycles[outer], pieces, surface)
                    }
                } else {
                    uv_even_odd(sample, &cycles[outer], pieces, surface)
                }
            } else {
                uv_even_odd(sample, &cycles[outer], pieces, surface)
            };
            if contained {
                let area = cycles[outer].area;
                if best.is_none_or(|(_, a)| area < a) {
                    best = Some((group_index, area));
                }
            }
        }
        best.map(|(group_index, _)| group_index)
    };
    for &hole in &holes {
        let beside = |part: f64| {
            let sample = left_of_cycle(&cycles[hole], pieces, surface, part, t);
            sample.map(|sample| container(hole, sample))
        };
        let mut found = beside(0.5)?;
        if found.is_none() {
            // The first place may be the one where the hole touches the
            // outline from inside.
            found = beside(0.31)?;
            if beside(0.73)? != found {
                found = None;
            }
        }
        if let Some(group_index) = found {
            groups[group_index].push(cycles[hole].clone());
        }
        // No container: the cycle bounds the infinite face; drop it. Its
        // positive twin (the mirror outer — the disc cell of a through
        // hole) is a genuine region here: whether it survives is the
        // operation's decision (region_kept), not grouping's.
    }
    Ok(groups)
}

/// Whether two cycles walk a piece in common. The face on the other side of
/// one of a hole's pieces cannot be the face that holds the hole.
fn share_piece(a: &Cycle, b: &Cycle) -> bool {
    let walked: BTreeSet<usize> = a.uses.iter().map(|&(piece, _)| piece).collect();
    b.uses.iter().any(|(piece, _)| walked.contains(piece))
}

/// A witness point inside the face area one cycle bounds: just left of the
/// first non-degenerate piece, `part` of the way along it. A cycle of closed pieces alone
/// (a full-circle rim) has no chord to nudge off, so its witness is the
/// projected curve center — the one point every rim traversal encloses.
fn left_of_cycle(
    cycle: &Cycle,
    pieces: &[UvPiece],
    surface: &Surface,
    part: f64,
    t: &Tolerances,
) -> Result<(f64, f64), BoolError> {
    if cycle.uses.is_empty() {
        return Err(BoolError::Undecidable("empty cycle".into()));
    }
    // The witness rides the actual piece mid-image (a curved arc's chord
    // midpoint falls inside the arc and misclassifies the cycle side),
    // nudged to the left of the traversal tangent by a fraction of the
    // piece's own uv extent; a fixed offset jumps across micro edges at
    // tangencies and misclassifies adjacent cycles.
    let piece_eps = |uv_piece: &UvPiece| -> f64 {
        let (a, b) = (uv_piece.uv.0, uv_piece.uv.1);
        let mut extent = (b.0 - a.0).hypot(b.1 - a.1);
        if extent <= 1.0e-12 {
            let poly = piece_uv_polyline(uv_piece, surface);
            if let (Some(first), Some(second)) = (poly.first(), poly.last()) {
                extent = extent.max((second.0 - first.0).hypot(second.1 - first.1));
            }
        }
        (extent * 1.0e-3).clamp(1.0e-10, 1.0e-4)
    };
    let chord_witness = |uv_piece: &UvPiece, forward: bool| -> Option<(f64, f64)> {
        let (a, b) = if forward {
            (uv_piece.uv.0, uv_piece.uv.1)
        } else {
            (uv_piece.uv.1, uv_piece.uv.0)
        };
        let d = (b.0 - a.0, b.1 - a.1);
        let n = d.0.hypot(d.1);
        if n <= 1.0e-12 {
            return None;
        }
        let mid = (0.5 * (a.0 + b.0), 0.5 * (a.1 + b.1));
        let left = (-d.1 / n, d.0 / n);
        let eps = piece_eps(uv_piece);
        Some((mid.0 + left.0 * eps, mid.1 + left.1 * eps))
    };
    for &(piece_index, forward) in &cycle.uses {
        let Some(uv_piece) = pieces.get(piece_index) else {
            continue;
        };
        if span_is_zero(uv_piece.range) {
            if let Some(w) = chord_witness(uv_piece, forward) {
                return Ok(w);
            }
            continue;
        }
        let (start_param, end_param) = if uv_piece.face_forward {
            (uv_piece.range.0, uv_piece.range.1)
        } else {
            (uv_piece.range.1, uv_piece.range.0)
        };
        let (t_from, t_to) = if forward {
            (start_param, end_param)
        } else {
            (end_param, start_param)
        };
        let span = t_to - t_from;
        let tm = t_from + part * span;
        let Some(p_mid) = uv_piece.curve.point(tm).ok() else {
            continue;
        };
        let Some((mut u_mid, mut v_mid)) = ocad_topoalgo::surface_to_uv(surface, p_mid).ok() else {
            continue;
        };
        let poly = {
            let mut poly = piece_uv_polyline(uv_piece, surface);
            if !forward {
                poly.reverse();
            }
            poly
        };
        let anchor = poly
            .get((poly.len() as f64 * part) as usize)
            .copied()
            .or_else(|| poly.first().copied())
            .or(Some(if forward {
                uv_piece.uv.0
            } else {
                uv_piece.uv.1
            }))
            .unwrap_or((u_mid, v_mid));
        let (period_u, period_v) = ocad_topoalgo::projection::surface_periods(surface);
        if period_u > 0.0 {
            u_mid += ((anchor.0 - u_mid) / period_u).round() * period_u;
        }
        if period_v > 0.0 {
            v_mid += ((anchor.1 - v_mid) / period_v).round() * period_v;
        }
        let dt = span * 1.0e-4;
        let tangent = (|| -> Option<(f64, f64)> {
            let pa = uv_piece.curve.point(tm - dt).ok()?;
            let pb = uv_piece.curve.point(tm + dt).ok()?;
            let (mut ua, mut va) = ocad_topoalgo::surface_to_uv(surface, pa).ok()?;
            let (mut ub, mut vb) = ocad_topoalgo::surface_to_uv(surface, pb).ok()?;
            if period_u > 0.0 {
                ua += ((u_mid - ua) / period_u).round() * period_u;
                ub += ((u_mid - ub) / period_u).round() * period_u;
            }
            if period_v > 0.0 {
                va += ((v_mid - va) / period_v).round() * period_v;
                vb += ((v_mid - vb) / period_v).round() * period_v;
            }
            let du = ub - ua;
            let dv = vb - va;
            let len = du.hypot(dv);
            (len > 1.0e-14).then_some((du / len, dv / len))
        })();
        if let Some((du, dv)) = tangent {
            let left = (-dv, du);
            let eps = piece_eps(uv_piece);
            return Ok((u_mid + left.0 * eps, v_mid + left.1 * eps));
        }
        if let Some(w) = chord_witness(uv_piece, forward) {
            return Ok(w);
        }
    }
    let polygon = cycle_uv_polygon(cycle, pieces, surface);
    if polygon.len() >= 3 {
        for i in 0..polygon.len() {
            let a = polygon[i];
            let b = polygon[(i + 1) % polygon.len()];
            let d = (b.0 - a.0, b.1 - a.1);
            let n = (d.0 * d.0 + d.1 * d.1).sqrt();
            if n <= t.linear {
                continue;
            }
            let mid = (0.5 * (a.0 + b.0), 0.5 * (a.1 + b.1));
            let left = (-d.1 / n, d.0 / n);
            let eps = (n * 1.0e-3).clamp(1.0e-10, 1.0e-4);
            return Ok((mid.0 + left.0 * eps, mid.1 + left.1 * eps));
        }
    }
    for &(piece, _) in &cycle.uses {
        if let Curve3::Circle(c) = &pieces[piece].curve {
            let center = ocad_topoalgo::surface_to_uv(surface, c.center())
                .map_err(|_| BoolError::UnsupportedGeometry("witness uv".into()))?;
            if cycle.area >= 0.0 {
                return Ok(center);
            }
            let uv = &pieces[piece].uv;
            let point = uv.0;
            let rx = point.0 - center.0;
            let ry = point.1 - center.1;
            let r = (rx * rx + ry * ry).sqrt();
            if r > t.linear {
                let scale = (r + 1.0e-3 * r.max(1.0)) / r;
                return Ok((center.0 + rx * scale, center.1 + ry * scale));
            }
            return Ok(center);
        }
    }
    Err(BoolError::Undecidable("degenerate cycle witness".into()))
}

/// The witness 3D point of one uv piece: the mid-parameter point, except a
/// closed full-turn circle piece. The rim's mid-parameter point sits on the
/// rim itself, and the witness's eps offsets ride the partner's wall there
/// — the closed-rim witness takes the circle's center instead, the one
/// point the traversal encloses (the same construction [`left_of_cycle`]
/// falls back to).
fn piece_witness_point(piece: &UvPiece) -> Result<Point3<f64>, BoolError> {
    let closed_turn = piece.ends.0 == piece.ends.1
        && matches!(&piece.curve, Curve3::Circle(_))
        && piece.range.1 - piece.range.0 >= std::f64::consts::PI;
    match &piece.curve {
        Curve3::Circle(c) if closed_turn => Ok(c.center()),
        _ => piece
            .curve
            .point((piece.range.0 + piece.range.1) / 2.0)
            .map_err(|_| BoolError::Missing),
    }
}

/// Even-odd containment of a uv point against one cycle's sampled uv polygon.
fn uv_even_odd(point: (f64, f64), cycle: &Cycle, pieces: &[UvPiece], surface: &Surface) -> bool {
    let polygon = cycle_uv_polygon(cycle, pieces, surface);
    if polygon.len() < 3 {
        return false;
    }
    let mut crossings = 0usize;
    for i in 0..polygon.len() {
        let a = polygon[i];
        let b = polygon[(i + 1) % polygon.len()];
        if (a.1 > point.1) != (b.1 > point.1) {
            let s = (point.1 - a.1) / (b.1 - a.1);
            let u_hit = a.0 + s * (b.0 - a.0);
            if u_hit > point.0 {
                crossings += 1;
            }
        }
    }
    crossings % 2 == 1
}

/// Whether a point on a sheet operand's carrier lies inside one of its
/// faces' trimmed domains.
fn sheet_contains_point(body: &Body, p: Point3<f64>, t: &Tolerances) -> Result<bool, BoolError> {
    let tol = (t.linear.max(1.0e-9) * 100.0).max(1.0e-7);
    for face in faces_of(body) {
        let geometry = body.face(face).map_err(|_| BoolError::Missing)?;
        let Ok((u, v)) = ocad_topoalgo::surface_to_uv(&geometry.surface, p) else {
            continue;
        };
        let Ok(q) = geometry.surface.point(u, v) else {
            continue;
        };
        if (q - p).norm() > tol {
            continue;
        }
        let loops = body.topo().face_loops(face);
        if loops.is_none_or(|loops| loops.is_empty()) {
            if let Some((u0, u1, v0, v1)) = geometry.window {
                if u >= u0 - tol && u <= u1 + tol && v >= v0 - tol && v <= v1 + tol {
                    return Ok(true);
                }
                continue;
            }
            return Ok(true);
        }
        match ocad_topoalgo::point_in_domain(body, face, u, v, t) {
            Ok(ocad_topoalgo::DomainSide::Inside) | Ok(ocad_topoalgo::DomainSide::OnBoundary) => {
                return Ok(true);
            }
            Ok(ocad_topoalgo::DomainSide::Outside) => {}
            Err(ocad_topoalgo::DomainError::Missing) => return Err(BoolError::Missing),
            Err(_) => {}
        }
    }
    Ok(false)
}

/// The operation's keep table for one region boundary: does the result
/// keep material on this region's material side (`other_point` = the
/// classification of that side against the other operand)? Boundary
/// answers are the callers' concern (a piece on the other operand's
/// boundary cannot decide and is skipped).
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

/// Whether another body carries a face on the same local carrier as
/// `surface` at `point` (supports mixed representations such as a
/// converted spline plane and its analytic plane).
fn body_has_same_carrier_at(
    body: &Body,
    surface: &Surface,
    point: Point3<f64>,
    t: &Tolerances,
) -> bool {
    let tol = t.linear.max(1.0e-7);
    let Ok((u, v)) = ocad_topoalgo::surface_to_uv(surface, point) else {
        return false;
    };
    let Ok((du, dv)) = surface.derivatives(u, v) else {
        return false;
    };
    let n_own = du.cross(&dv);
    let n_own_norm = n_own.norm();
    if n_own_norm <= 1.0e-14 {
        return false;
    }
    faces_of(body).into_iter().any(|face| {
        let Ok(g) = body.face(face) else {
            return false;
        };
        let Ok((ou, ov)) = ocad_topoalgo::surface_to_uv(&g.surface, point) else {
            return false;
        };
        let Ok(q) = g.surface.point(ou, ov) else {
            return false;
        };
        if (q - point).norm() > tol {
            return false;
        }
        let Ok((du2, dv2)) = g.surface.derivatives(ou, ov) else {
            return false;
        };
        let n_other = du2.cross(&dv2);
        let n_other_norm = n_other.norm();
        if n_other_norm <= 1.0e-14 {
            return false;
        }
        n_own.cross(&n_other).norm() <= 1.0e-7 * n_own_norm * n_other_norm
    })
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
    caches: &mut [ClassifyCache; 2],
) -> Result<bool, BoolError> {
    let Some(outer) = group.first() else {
        return Ok(false);
    };
    let geometry = own.face(face).map_err(|_| BoolError::Missing)?;
    // Deep enough to clear the classifier's boundary-tolerance regime
    // (1e-9: probes at 1e-8 sit in its rim-retry degeneracies), shallow
    // enough to stay well inside the region.
    let eps = 1.0e-4;
    let hug = 1.0e-6;
    let own_cache = side.0 as usize;
    let other_cache = 1 - own_cache;
    let mut state = |own_probe: bool,
                     body: &Body,
                     p: Point3<f64>|
     -> Result<PointClass, BoolError> {
        let cache = &mut caches[if own_probe { own_cache } else { other_cache }];
        classify_point_in_body(body, p, t, cache).map_err(|e| match e {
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
    // The sheet operand's arm (the face-operand dimension rule): a face
    // holds no material side of its own, so there is no own-operand
    // probe — the region survives where the other (solid) operand's
    // material side answers the operation's keep table at an on-surface
    // witness just inside the region boundary. Pieces riding the other
    // operand's boundary yield no witness and hand the decision to the
    // next piece or the centroid fallback.
    let own_sheet = own.topo().len_solids() == 0;
    let other_sheet = other.topo().len_solids() == 0;
    if own_sheet && other_sheet && matches!(op, BoolOp::Common | BoolOp::Cut | BoolOp::Fuse) {
        let witness_uv = left_of_cycle(outer, pieces, &geometry.surface, 0.5, t)?;
        let witness =
            ocad_topoalgo::uv_to_surface_point(&geometry.surface, witness_uv.0, witness_uv.1)
                .map_err(|_| BoolError::UnsupportedGeometry("sheet witness uv".into()))?;
        let inside_other = sheet_contains_point(other, witness, t)?;
        // The reference's general-fuse rule keeps every split piece of the
        // first operand plus the second operand's outside pieces; the
        // overlap is represented by the first operand's piece, as the
        // same-domain representative choice does for split sheets.
        let keep = match op {
            BoolOp::Common => side == Side::A && inside_other,
            BoolOp::Cut => side == Side::A && !inside_other,
            BoolOp::Fuse => side == Side::A || !inside_other,
        };
        crate::trace!(
            "kept",
            "sheet-sheet {side:?} {face:?}: inside_other {inside_other} -> {keep}"
        );
        return Ok(keep);
    }
    if matches!(op, BoolOp::Common | BoolOp::Cut) && own_sheet {
        if let Some((u, v)) = region_interior_uv(group, pieces, &geometry.surface)
            && let Ok(witness) = ocad_topoalgo::uv_to_surface_point(&geometry.surface, u, v)
            && let other_state = state(false, other, witness)?
            && other_state != PointClass::OnBoundary
        {
            let decision = op_keeps(op, side, other_state);
            crate::trace!(
                "kept",
                "sheet {side:?} {face:?}: interior decided {decision}"
            );
            return Ok(decision);
        }
        let mut sheet_decision: Option<bool> = None;
        for &(piece, forward) in &outer.uses {
            let uv_piece = &pieces[piece];
            let (a, b) = if forward {
                (uv_piece.uv.0, uv_piece.uv.1)
            } else {
                (uv_piece.uv.1, uv_piece.uv.0)
            };
            let d = (b.0 - a.0, b.1 - a.1);
            let n = (d.0 * d.0 + d.1 * d.1).sqrt();
            if n <= t.linear {
                continue;
            }
            // The on-curve mid-parameter witness (see the solid flow).
            let mid_param = (uv_piece.range.0 + uv_piece.range.1) / 2.0;
            let mid_uv = match uv_piece
                .curve
                .point(mid_param)
                .ok()
                .and_then(|p| ocad_topoalgo::surface_to_uv(&geometry.surface, p).ok())
            {
                Some(raw) => {
                    let mid_x = match &geometry.surface {
                        Surface::Cylinder(_) | Surface::Revolution(_) => {
                            let tau = std::f64::consts::TAU;
                            let mut du = (raw.0 - a.0) % tau;
                            if du > std::f64::consts::PI {
                                du -= tau;
                            }
                            if du < -std::f64::consts::PI {
                                du += tau;
                            }
                            a.0 + du
                        }
                        _ => raw.0,
                    };
                    (mid_x, raw.1)
                }
                None => ((a.0 + b.0) / 2.0, (a.1 + b.1) / 2.0),
            };
            let sample_uv = (mid_uv.0 - d.1 / n * hug, mid_uv.1 + d.0 / n * hug);
            let witness =
                ocad_topoalgo::uv_to_surface_point(&geometry.surface, sample_uv.0, sample_uv.1)
                    .map_err(|_| BoolError::UnsupportedGeometry("witness uv".into()))?;
            match state(false, other, witness)? {
                PointClass::OnBoundary => continue,
                other_state => {
                    sheet_decision = Some(op_keeps(op, side, other_state));
                }
            }
            break;
        }
        if let Some(decision) = sheet_decision {
            crate::trace!(
                "kept",
                "sheet {side:?} {face:?}: witness decided {decision}"
            );
            return Ok(decision);
        }
        // Centroid fallback: the region's parametric midpoints, the same
        // witness the solid flow falls back to, classified against the
        // other operand directly (no material side to find on a sheet).
        let mut uv_sum = (0.0, 0.0);
        let mut count = 0usize;
        for &(piece, _) in &outer.uses {
            let uv_piece = &pieces[piece];
            let mid3d = piece_witness_point(uv_piece)?;
            let mid = ocad_topoalgo::surface_to_uv(&geometry.surface, mid3d)
                .map_err(|_| BoolError::UnsupportedGeometry("witness uv".into()))?;
            let tau = std::f64::consts::TAU;
            let mut du = (mid.0 - uv_piece.uv.0.0).rem_euclid(tau);
            if du > std::f64::consts::PI {
                du -= tau;
            }
            uv_sum.0 += uv_piece.uv.0.0 + du;
            uv_sum.1 += mid.1;
            count += 1;
        }
        if count == 0 {
            return Ok(false);
        }
        let witness_uv = (uv_sum.0 / count as f64, uv_sum.1 / count as f64);
        let witness =
            ocad_topoalgo::uv_to_surface_point(&geometry.surface, witness_uv.0, witness_uv.1)
                .map_err(|_| BoolError::UnsupportedGeometry("witness uv".into()))?;
        let decision = match state(false, other, witness)? {
            PointClass::OnBoundary => false,
            other_state => op_keeps(op, side, other_state),
        };
        crate::trace!(
            "kept",
            "sheet {side:?} {face:?}: fallback decided {decision}"
        );
        return Ok(decision);
    }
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
    let offset_for = |p: &Point3<f64>| -> Result<Vector3<f64>, BoolError> {
        match (&geometry.surface, own.face(face)) {
            (Surface::Plane(s), _) => Ok(own.face_outward_normal(face, s.normal())),
            (Surface::Cylinder(s), _) => {
                let d = p - s.origin();
                let radial = d - d.dot(&s.axis()) * s.axis();
                Ok(own.face_outward_normal(face, radial.normalize()))
            }
            (Surface::Sphere(s), _) => {
                let radial = p - s.center();
                if radial.norm() <= 1.0e-14 {
                    return Err(BoolError::UnsupportedGeometry("sphere axis point".into()));
                }
                Ok(own.face_outward_normal(face, radial.normalize()))
            }
            // The swept kinds the boolean's march tiers carry: the
            // outward normal at the point's own parametric foot — the
            // domain mapper answers the foot, the shared derivative
            // table the frame. The analytic kinds keep their carriers
            // (widening the arm changed standing classification
            // behavior in the corpus).
            (Surface::Extrusion(_) | Surface::Revolution(_) | Surface::Torus(_), _) => {
                let (u, v) = ocad_topoalgo::surface_to_uv(&geometry.surface, *p)
                    .map_err(|_| BoolError::UnsupportedGeometry("uv of face".into()))?;
                let (du, dv) = geometry
                    .surface
                    .derivatives(u, v)
                    .map_err(|_| BoolError::UnsupportedGeometry("frame of face".into()))?;
                let n = du.cross(&dv) * ocad_topoalgo::frame_sign(&geometry.surface);
                if n.norm() <= 1.0e-300 {
                    return Err(BoolError::UnsupportedGeometry("degenerate frame".into()));
                }
                Ok(own.face_outward_normal(face, n.normalize()))
            }
            _ => Err(BoolError::UnsupportedGeometry("non-analytic face".into())),
        }
    };
    if matches!(geometry.surface, Surface::Sphere(_))
        && let Some((u, v)) =
            sphere_loop_interior_uv(own, face, outer, pieces, &geometry.surface, t)
        && let Ok(sample) = ocad_topoalgo::uv_to_surface_point(&geometry.surface, u, v)
        && body_has_same_carrier_at(other, &geometry.surface, sample, t)
        && let Ok(offset) = offset_for(&sample)
    {
        let other_in = state(false, other, sample - eps * offset)?;
        let other_out = state(false, other, sample + eps * offset)?;
        let own_in = state(true, own, sample - eps * offset)?;
        let (material_other, void_other) = if own_in == PointClass::Inside {
            (other_in, other_out)
        } else {
            (other_out, other_in)
        };
        if material_other == PointClass::Inside && void_other == PointClass::Outside {
            let keep = match op {
                BoolOp::Cut => false,
                BoolOp::Fuse | BoolOp::Common => side == Side::A,
            };
            crate::trace!(
                "kept",
                "same-surface overlap {side:?} {face:?}: keep the A copy, drop the B copy"
            );
            return Ok(keep);
        }
    }
    // A face region whose boundary rides the other operand's surfaces
    // (e.g. a wedge slice bounded by the other wedge's planes and the
    // shared sphere) has no boundary-piece witness clear of that boundary.
    // A point inside the region answers the material-side question away
    // from those edges.
    if matches!(op, BoolOp::Fuse) {
        let interior_uv = region_interior_uv(group, pieces, &geometry.surface)
            .or_else(|| sphere_loop_interior_uv(own, face, outer, pieces, &geometry.surface, t));
        if let Some((u, v)) = interior_uv
            && let Ok(witness) = ocad_topoalgo::uv_to_surface_point(&geometry.surface, u, v)
        {
            match state(false, other, witness)? {
                PointClass::Inside => {
                    crate::trace!(
                        "kept",
                        "drop {side:?} {face:?}: fuse region interior inside other"
                    );
                    return Ok(false);
                }
                PointClass::Outside => {
                    crate::trace!(
                        "kept",
                        "keep {side:?} {face:?}: fuse region interior outside other"
                    );
                    return Ok(true);
                }
                PointClass::OnBoundary => {
                    if body_has_same_carrier_at(other, &geometry.surface, witness, t)
                        && let Ok(offset) = offset_for(&witness)
                    {
                        let inward = witness - eps * offset;
                        let outward = witness + eps * offset;
                        let other_in = state(false, other, inward)?;
                        let other_out = state(false, other, outward)?;
                        let own_in = state(true, own, inward)?;
                        let (material_other, void_other) = if own_in == PointClass::Inside {
                            (other_in, other_out)
                        } else {
                            (other_out, other_in)
                        };
                        if material_other == PointClass::Inside && void_other == PointClass::Outside
                        {
                            let keep = side == Side::A;
                            crate::trace!(
                                "kept",
                                "same-surface overlap via interior {side:?} {face:?}: {keep}"
                            );
                            return Ok(keep);
                        }
                    }
                }
            }
        }
    }
    if !matches!(op, BoolOp::Fuse) {
        let interior_uv = region_interior_uv(group, pieces, &geometry.surface)
            .or_else(|| sphere_loop_interior_uv(own, face, outer, pieces, &geometry.surface, t));
        if let Some((u, v)) = interior_uv
            && let Ok(witness) = ocad_topoalgo::uv_to_surface_point(&geometry.surface, u, v)
            && let Ok(offset) = offset_for(&witness)
        {
            let inward = witness - eps * offset;
            let outward = witness + eps * offset;
            let in_inward = state(true, own, inward)?;
            let in_outward = state(true, own, outward)?;
            if let Some((probe, void_probe)) = match (in_inward, in_outward) {
                (PointClass::Inside, PointClass::Outside) => Some((inward, outward)),
                (PointClass::Outside, PointClass::Inside) => Some((outward, inward)),
                _ => None,
            } {
                let other_state = state(false, other, probe)?;
                if other_state != PointClass::OnBoundary {
                    let other_void = state(false, other, void_probe)?;
                    if other_state == PointClass::Inside
                        && other_void == PointClass::Outside
                        && body_has_same_carrier_at(other, &geometry.surface, witness, t)
                    {
                        let keep = match op {
                            BoolOp::Cut => false,
                            BoolOp::Fuse | BoolOp::Common => side == Side::A,
                        };
                        crate::trace!(
                            "kept",
                            "same-surface overlap via interior {side:?} {face:?}: {keep}"
                        );
                        return Ok(keep);
                    }
                    let keep = op_keeps(op, side, other_state);
                    crate::trace!(
                        "kept",
                        "face {side:?} {face:?}: interior decided {keep} ({other_state:?})"
                    );
                    return Ok(keep);
                }
            }
        }
    }
    let mut kept_decision: Option<bool> = None;
    for &(piece, forward) in &outer.uses {
        let uv_piece = &pieces[piece];
        let (a, b) = if forward {
            (uv_piece.uv.0, uv_piece.uv.1)
        } else {
            (uv_piece.uv.1, uv_piece.uv.0)
        };
        let d = (b.0 - a.0, b.1 - a.1);
        let n = (d.0 * d.0 + d.1 * d.1).sqrt();
        if n <= (4.0 * eps).max(t.linear) {
            continue;
        }
        // The witness sits ON the piece: the mid-parameter curve point. The
        // uv-endpoint midpoint of an arc wrapping half the period is its
        // chord's middle, which can ride the other operand's boundary plane
        // (a wall plane cutting a cap through its chord) and answer a
        // location-dependent probe. The u alignment wraps only on the
        // periodic surfaces — a plane's uv is already honest.
        let mid_param = (uv_piece.range.0 + uv_piece.range.1) / 2.0;
        let mid_uv = match uv_piece
            .curve
            .point(mid_param)
            .ok()
            .and_then(|p| ocad_topoalgo::surface_to_uv(&geometry.surface, p).ok())
        {
            Some(raw) => {
                let mid_x = match &geometry.surface {
                    Surface::Cylinder(_) | Surface::Revolution(_) => {
                        let tau = std::f64::consts::TAU;
                        let mut du = (raw.0 - a.0) % tau;
                        if du > std::f64::consts::PI {
                            du -= tau;
                        }
                        if du < -std::f64::consts::PI {
                            du += tau;
                        }
                        a.0 + du
                    }
                    _ => raw.0,
                };
                (mid_x, raw.1)
            }
            None => ((a.0 + b.0) / 2.0, (a.1 + b.1) / 2.0),
        };
        let sample_uv = (mid_uv.0 - d.1 / n * hug, mid_uv.1 + d.0 / n * hug);
        let sample =
            ocad_topoalgo::uv_to_surface_point(&geometry.surface, sample_uv.0, sample_uv.1)
                .map_err(|_| BoolError::UnsupportedGeometry("witness uv".into()))?;
        let offset = offset_for(&sample)?;
        // All three operations probe the two face offsets first: material
        // classifications of the other operand just inside and just
        // outside the region.
        let other_in = state(false, other, sample - eps * offset)?;
        let other_out = state(false, other, sample + eps * offset)?;
        // One classify answers the own material side: a valid solid
        // holds material on exactly one side of the face.
        let own_in = state(true, own, sample - eps * offset)?;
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
        if material_other == PointClass::Inside
            && void_other == PointClass::Outside
            && !matches!(geometry.surface, Surface::Sphere(_))
            && body_has_same_carrier_at(other, &geometry.surface, sample, t)
        {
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
        // A piece midpoint riding the other operand's boundary (a
        // strip region whose every edge is a section curve on the other
        // solid's wall) gives a location-dependent answer: the eps offset
        // straddles that boundary, so one side classifies inside and the
        // other outside regardless of the region's own nature. The piece is
        // no witness; the interior fallback decides instead.
        if other_in != other_out {
            continue;
        }
        let in_outward = state(true, own, sample + eps * offset)?;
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
        match state(false, other, material_point)? {
            PointClass::OnBoundary => continue,
            other_state => {
                let keep = op_keeps(op, side, other_state);
                if !keep && op == BoolOp::Common && kept_decision.is_none() {
                    // A boundary piece riding the other operand's face can
                    // read outside for a face whose interior is inside;
                    // keep scanning remaining pieces before rejecting.
                    kept_decision = Some(false);
                    continue;
                }
                kept_decision = Some(keep);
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
    for &(piece, _) in &outer.uses {
        let uv_piece = &pieces[piece];
        let mid3d = piece_witness_point(uv_piece)?;
        let mid = ocad_topoalgo::surface_to_uv(&geometry.surface, mid3d)
            .map_err(|_| BoolError::UnsupportedGeometry("witness uv".into()))?;
        let tau = std::f64::consts::TAU;
        let mut du = (mid.0 - uv_piece.uv.0.0).rem_euclid(tau);
        if du > std::f64::consts::PI {
            du -= tau;
        }
        uv_sum.0 += uv_piece.uv.0.0 + du;
        uv_sum.1 += mid.1;
        count += 1;
    }
    if count == 0 {
        return Ok(false);
    }
    let mut witness_uv = (uv_sum.0 / count as f64, uv_sum.1 / count as f64);
    if let Some(sphere_uv) = sphere_loop_interior_uv(own, face, outer, pieces, &geometry.surface, t)
    {
        witness_uv = sphere_uv;
    }
    let witness = ocad_topoalgo::uv_to_surface_point(&geometry.surface, witness_uv.0, witness_uv.1)
        .map_err(|_| BoolError::UnsupportedGeometry("witness uv".into()))?;
    let offset = offset_for(&witness)?;
    let outward = witness + eps * offset;
    let inward = witness - eps * offset;
    // Material side of the own operand: exactly one of the two offsets -
    // a region where neither holds is a hole opening (its both sides lie
    // outside the operand) and is dropped.
    let in_inward = state(true, own, inward)?;
    let in_outward = state(true, own, outward)?;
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
    match state(false, other, probe)? {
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

/// Whether two canonical weld curves describe the same line segment or
/// circular arc (periodic parameter offsets and rounding leave canonical
/// origins a few ulps apart, so equality is geometric).
fn weld_curves_match(a: &SectionCurve, b: &SectionCurve, tol: f64) -> bool {
    match (a, b) {
        (SectionCurve::Line(_), SectionCurve::Line(_)) => true,
        (SectionCurve::Circle(ca), SectionCurve::Circle(cb)) => {
            (ca.center() - cb.center()).norm() <= tol
                && (ca.radius() - cb.radius()).abs() <= tol
                && ca.normal().cross(&cb.normal()).norm() <= tol
        }
        _ => false,
    }
}

#[allow(clippy::too_many_arguments)]
fn rebuild(
    op: BoolOp,
    a: &Body,
    b: &Body,
    split: &Split,
    regions: &[Region],
    t: &Tolerances,
    flip_all: bool,
    sheet_result: bool,
) -> Result<Body, BoolError> {
    if regions.is_empty() {
        return Ok(Body::new());
    }
    let mut builder = BodyBuilder::new();
    // Pool index -> result vertex id, collected at add time: the mapping
    // is by construction, never by order convention.
    let mut vertex_ids: Vec<VertexId> = Vec::with_capacity(split.points.len());
    for point in &split.points {
        vertex_ids.push(builder.add_vertex(*point));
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
    let mut degenerate_edges: BTreeMap<(usize, u32, usize), ocad_topo::EdgeId> = BTreeMap::new();
    for (region_index, region) in regions.iter().enumerate() {
        let own = region.side.body(a, b);
        let geometry = own.face(region.face).map_err(|_| BoolError::Missing)?;
        let mut face_degenerate: Vec<usize> = Vec::new();
        if let Some(loops) = own.topo().face_loops(region.face) {
            for lp in loops {
                for use_ in &lp.uses {
                    if !own.edge(use_.edge).is_ok_and(|g| g.degenerated) {
                        continue;
                    }
                    for ep in &split.edges {
                        if ep.side == region.side
                            && ep.edge == use_.edge
                            && ep.ends.0 == ep.ends.1
                            && !face_degenerate.contains(&ep.ends.0)
                        {
                            face_degenerate.push(ep.ends.0);
                        }
                    }
                }
            }
        }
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
            let mut uses = Vec::new();
            for &(piece, forward) in &cycle.uses {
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
                        let weld_key = weld_key
                            .filter(|canonical| {
                                matches!(canonical, SectionCurve::Line(_) | SectionCurve::Circle(_))
                            })
                            .map(|canonical| {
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
                                    // The filter above keeps lines and
                                    // circles only.
                                    _ => unreachable!(),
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
                                    const WELD_TOL: f64 = 1.0e-7;
                                    let same_segment =
                                        weld_curves_match(stored_curve, &key.0, WELD_TOL)
                                            && match (stored_mid, &key.2) {
                                                (Some(a), Some(b)) => (*a - *b).norm() <= WELD_TOL,
                                                _ => false,
                                            };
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
                                // The section piece's endpoints land on the
                                // shared vertex pool at the section's own
                                // reached scale (pole-touching ends sit at
                                // 1e-5 level) — the built edge carries that
                                // honest tolerance, as the reference's
                                // built edges do.
                                let mut piece_t = *t;
                                piece_t.linear = t.linear.max(1.0e-7);
                                if piece < split.sections.len() {
                                    piece_t.linear = piece_t
                                        .linear
                                        .max(split.section_reached[split.sections[piece].section]);
                                }
                                // A picked-up boundary snap can leave the
                                // section end a sagitta off the exact
                                // intersection curve; carry that gap on the
                                // built edge like the reference's built-edge
                                // tolerance.
                                if let (Ok(q0), Ok(q1)) =
                                    (curve.point(range.0), curve.point(range.1))
                                {
                                    let gap = (q0 - split.point(v0))
                                        .norm()
                                        .max((q1 - split.point(v1)).norm());
                                    if gap > piece_t.linear {
                                        piece_t.linear = gap * (1.0 + 1.0e-9) + 1.0e-12;
                                    }
                                }
                                let id = builder
                                    .add_edge(
                                        curve.clone(),
                                        range,
                                        vertex_ids[v0],
                                        vertex_ids[v1],
                                        &piece_t,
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
                    sense: ocad_topo::Sense::from_bool(if invert != weld_flip {
                        !forward
                    } else {
                        forward
                    }),
                });
            }
            for &v in &face_degenerate {
                let touches = cycle.uses.iter().any(|&(piece, _)| {
                    let (a, b) = split.piece_ends(piece);
                    a == v || b == v
                });
                if !touches {
                    continue;
                }
                let key = (region_index, region.face.0, v);
                let deg_edge = if let Some(&id) = degenerate_edges.get(&key) {
                    id
                } else {
                    let id = builder
                        .add_degenerated_edge(vertex_ids[v], t)
                        .map_err(|e| {
                            BoolError::InvalidResult(format!("degenerate edge rejected: {e}"))
                        })?;
                    degenerate_edges.insert(key, id);
                    id
                };
                let mut pos = uses.len();
                for (i, &(piece, forward)) in cycle.uses.iter().enumerate() {
                    let (v0, v1) = split.piece_ends(piece);
                    let (start, end) = if forward { (v0, v1) } else { (v1, v0) };
                    if start == v {
                        pos = i;
                        break;
                    }
                    if end == v {
                        pos = i + 1;
                        break;
                    }
                }
                uses.insert(
                    pos.min(uses.len()),
                    EdgeUse {
                        edge: deg_edge,
                        sense: ocad_topo::Sense::Forward,
                    },
                );
            }
            if invert {
                uses.reverse();
            }
            loops.push(Loop { uses });
        }
        // `sense` states which way the loops run about the surface normal:
        // a face whose loops turn round turns with them.
        let face = builder
            .add_face(
                geometry.surface.clone(),
                geometry.sense != invert,
                loops.clone(),
                t,
            )
            .map_err(|e| {
                BoolError::InvalidResult(format!(
                    "face {:?} side {:?} rejected: {e}",
                    region.face, region.side
                ))
            })?;
        out_faces.push(face);
    }
    if sheet_result {
        return Ok(builder.build());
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

fn validate(body: &Body, _t: &Tolerances, sheet_result: bool) -> Result<(), BoolError> {
    let solids = body.topo().len_solids();
    let faces: Vec<FaceId> = if solids == 0 {
        faces_of(body)
    } else {
        let mut set = BTreeSet::new();
        for index in 0..solids as u32 {
            if let Ok(uses) = body.solid_faces(SolidId(index)) {
                for use_ in uses {
                    set.insert(use_.face);
                }
            }
        }
        set.into_iter().collect()
    };
    // An empty result is legal once the material-lost guard has passed;
    // the relation arms and the pipeline's empty cut both serve it.
    if faces.is_empty() {
        return Ok(());
    }
    // Every edge exactly once per direction: a closed, consistently
    // oriented shell.
    let mut uses: BTreeMap<ocad_topo::EdgeId, Vec<(ocad_topo::FaceId, bool)>> = BTreeMap::new();
    for face in faces {
        for use_ in body.topo().iter_face_edge_uses(face) {
            uses.entry(use_.edge)
                .or_default()
                .push((face, use_.sense.is_forward()));
        }
    }
    // Every edge exactly twice with opposite traversal directions: a
    // closed shell must be consistently oriented. A sheet result (the
    // reference's face-operand rule) is an open shell: boundary edges ride
    // once, region-separating seams twice in opposite directions.
    for (edge, entries) in &uses {
        let forward = entries.iter().filter(|(_, f)| *f).count();
        let backward = entries.len() - forward;
        let degenerate = body.edge(*edge).is_ok_and(|g| g.degenerated);
        let ok = if sheet_result {
            // A sheet result is a compound of faces: the reference accepts
            // any number of faces sharing a boundary edge as long as the
            // traversal directions balance; a single use is a free rim.
            (entries.len() == 1) || forward == backward
        } else if degenerate {
            (entries.len() == 1) || (entries.len() == 2 && forward == 1 && backward == 1)
        } else {
            entries.len() == 2 && forward == 1 && backward == 1
        };
        if !ok {
            return Err(BoolError::InvalidResult(format!(
                "edge {edge:?} used {forward}+{backward} times, expected {} uses: {entries:?}",
                if sheet_result { "1 or balanced" } else { "1+1" }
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

/// The face's effective outward orientation: its own `sense` composed with
/// the shell face-use orientation that references it. Restored B-rep shapes
/// carry reversed face instances on the shell while the face row stays
/// forward; folding the use into the effective sense keeps loop windings and
/// surface normals consistent with the operand's actual boundary.
pub(crate) fn effective_face_sense(body: &Body, face: FaceId) -> bool {
    let base = body.face(face).is_ok_and(|g| g.sense);
    for sid in 0..body.topo().len_shells() as u32 {
        if let Some(uses) = body.topo().shell_faces(ocad_topo::ShellId(sid))
            && let Some(use_) = uses.iter().find(|u| u.face == face)
        {
            return base ^ !use_.sense.is_forward();
        }
    }
    base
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
    // A wireless face (the reference's untrimmed carrier) carries no edge
    // ring to bound from: its pair scan runs against an open box — the
    // infinite bounds pair with everything, and the exact section tests
    // behind the scan filter the false positives (the §27.2 registration
    // rule for untrimmed faces).
    let bordered = body
        .topo()
        .face_loops(face)
        .is_some_and(|loops| loops.iter().any(|uses| !uses.uses.is_empty()));
    if !bordered {
        return Some((
            Point3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY),
            Point3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY),
        ));
    }
    let loops = body.topo().face_loops(face).unwrap_or_default();
    let mut bounds: Option<(Point3<f64>, Point3<f64>)> = None;
    for uses in loops {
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

/// The face's own uv reach: the sampled uv bounding box of its boundary
/// edges (`None` for a wireless face — the carrier's natural window is
/// the honest reach there). The swept faces project through the domain
/// mapper; the analytic ones answer through their closed uv forms.
pub(crate) fn face_uv_window(
    body: &Body,
    face: FaceId,
    t: &Tolerances,
) -> Option<(f64, f64, f64, f64)> {
    let geometry = body.face(face).ok()?;
    let loops = body.topo().face_loops(face)?;
    let bordered = loops.iter().any(|uses| !uses.uses.is_empty());
    if !bordered {
        return None;
    }
    let mut window: Option<(f64, f64, f64, f64)> = None;
    let mut grow = |u: f64, v: f64| {
        window = match window {
            Some((u0, u1, v0, v1)) => Some((u0.min(u), u1.max(u), v0.min(v), v1.max(v))),
            None => Some((u, u, v, v)),
        };
    };
    // A seam-crossing ring edge's raw u samples fold at atan2's branch
    // cut (the full-turn rim's last sample reads u~0 next to 3pi/2),
    // truncating the bbox - the reference's UVBounds answers from the
    // stored pcurves, which carry the wrapped coordinates; without
    // pcurves the wrap extends the axis to its natural full range.
    let mut u_wraps = false;
    for uses in loops {
        for use_ in &uses.uses {
            let Ok(edge) = body.edge(use_.edge) else {
                continue;
            };
            let mut prev_u: Option<f64> = None;
            for s in [0.0, 0.25, 0.5, 0.75, 1.0] {
                let param = edge.range.0 + s * (edge.range.1 - edge.range.0);
                let Ok(p) = edge.curve.point(param) else {
                    continue;
                };
                let Ok((u, v)) = ocad_topoalgo::surface_to_uv(&geometry.surface, p) else {
                    return None;
                };
                if let Some(pu) = prev_u {
                    if (u - pu).abs() > std::f64::consts::PI {
                        u_wraps = true;
                    }
                }
                prev_u = Some(u);
                grow(u, v);
            }
        }
    }
    let (u0, u1, v0, v1) = window?;
    // A degenerate box (a face whose whole ring projects onto one uv
    // point) widens by the tolerance so the walkers keep a nonzero seed
    // region; otherwise the window is the exact ring bbox - the
    // reference's member domain is the face's own UV bounds with no
    // padding (the solve box carries the overshoot room instead).
    let pad_u = (u1 - u0 <= t.linear * 2.0).then_some(t.linear * 2.0);
    let pad_v = (v1 - v0 <= t.linear * 2.0).then_some(t.linear * 2.0);
    let (mut wu0, mut wu1, mut wv0, mut wv1) = (
        u0 - pad_u.unwrap_or(0.0),
        u1 + pad_u.unwrap_or(0.0),
        v0 - pad_v.unwrap_or(0.0),
        v1 + pad_v.unwrap_or(0.0),
    );
    // The window never exceeds the carrier's evaluable domain (the
    // reference walks the natural UV rectangles): a prediction clamped
    // past the natural bound makes the surface evaluation fail and the
    // walk dies mid-face instead of ending on the boundary.
    let natural = match &geometry.surface {
        Surface::Revolution(s) => ((0.0, std::f64::consts::TAU), s.v_domain()),
        Surface::Extrusion(s) => (s.u_domain(), (f64::NEG_INFINITY, f64::INFINITY)),
        Surface::Spline(s) => s.domain(),
        _ => (
            (f64::NEG_INFINITY, f64::INFINITY),
            (f64::NEG_INFINITY, f64::INFINITY),
        ),
    };
    if natural.0.0.is_finite() && natural.0.1.is_finite() {
        wu0 = wu0.max(natural.0.0);
        wu1 = wu1.min(natural.0.1);
    }
    if natural.1.0.is_finite() && natural.1.1.is_finite() {
        wv0 = wv0.max(natural.1.0);
        wv1 = wv1.min(natural.1.1);
    }
    if u_wraps && natural.0.0.is_finite() && natural.0.1.is_finite() {
        // The seam wrap restores the axis's full natural range (the
        // reference's full-period face bounds).
        wu0 = natural.0.0;
        wu1 = natural.0.1;
    }
    if wu0 >= wu1 || wv0 >= wv1 {
        return None;
    }
    Some((wu0, wu1, wv0, wv1))
}

/// Conservative world bounds of an edge (9 samples).
fn edge_bounds(
    body: &Body,
    edge: ocad_topo::EdgeId,
    _t: &Tolerances,
) -> Option<(Point3<f64>, Point3<f64>)> {
    let geometry = body.edge(edge).ok()?;
    // An unevaluable sample (a stated edge range beyond the curve's own
    // domain — the restore-semantics gap of §60.3) answers the open box:
    // the pair scan must over-include rather than silently drop real
    // geometry.
    let mut min = Point3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
    let mut max = Point3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
    for s in [0.0, 0.125, 0.25, 0.375, 0.5, 0.625, 0.75, 0.875, 1.0] {
        let param = geometry.range.0 + s * (geometry.range.1 - geometry.range.0);
        let Ok(p) = geometry.curve.point(param) else {
            return Some((
                Point3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY),
                Point3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY),
            ));
        };
        min = min.inf(&p);
        max = max.sup(&p);
    }
    Some((min, max))
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod wire_walk_tests {
    use super::*;
    use nalgebra::Vector3;
    use ocad_geom::Line3;

    /// One straight-in-uv piece for the walk tests (payload line unused by
    /// the walk itself).
    fn piece(
        index: usize,
        from: usize,
        to: usize,
        uv_from: (f64, f64),
        uv_to: (f64, f64),
    ) -> UvPiece {
        let (du, dv) = (uv_to.0 - uv_from.0, uv_to.1 - uv_from.1);
        let n = (du * du + dv * dv).sqrt();
        let dir = if n <= 1e-12 {
            (1.0, 0.0)
        } else {
            (du / n, dv / n)
        };
        UvPiece {
            piece: index,
            ends: (from, to),
            uv: (uv_from, uv_to),
            dir,
            dir_to: dir,
            curve: Curve3::Line(
                Line3::try_new(
                    Point3::new(uv_from.0, uv_from.1, 0.0),
                    Vector3::new(1.0, 0.0, 0.0),
                )
                .unwrap(),
            ),
            range: (0.0, 1.0),
            face_forward: true,
            pcurve_backed: false,
            curvature: 0.0,
        }
    }

    /// A closed-in-uv piece (full circle rim, both ends on one vertex) for
    /// the interior-disc fixture: a circle centered on the uv point, so
    /// the grouping witness can fall back to its projected center.
    fn closed_piece(index: usize, vertex: usize, uv: (f64, f64)) -> UvPiece {
        UvPiece {
            piece: index,
            ends: (vertex, vertex),
            uv: (uv, uv),
            dir: (1.0, 0.0),
            dir_to: (1.0, 0.0),
            curve: Curve3::Circle(
                ocad_geom::Circle3::try_new(
                    Point3::new(uv.0, uv.1, 0.0),
                    Vector3::new(1.0, 0.0, 0.0),
                    Vector3::new(0.0, 1.0, 0.0),
                    0.4,
                )
                .unwrap(),
            ),
            range: (0.0, 1.0),
            face_forward: true,
            pcurve_backed: false,
            curvature: 0.0,
        }
    }

    #[test]
    fn interior_disc_groups_as_region_and_hole() {
        // The through-hole face structure: a square ring plus an interior
        // disc rim, no shared vertices, so the walk yields four cycles —
        // the ring and the disc, each with its mirror twin. The groups
        // must be [ring outer + disc hole] and [disc region]: the disc's
        // positive twin is the genuine disc cell whose keeping is the
        // operation's decision (region_kept), not something grouping may
        // drop. Dropping it tore the through-hole results (the cylinder
        // cap regions vanished and the result shell lost the disc pieces).
        let pieces = vec![
            piece(0, 0, 1, (0.0, 0.0), (1.0, 0.0)),
            piece(1, 1, 2, (1.0, 0.0), (1.0, 1.0)),
            piece(2, 2, 3, (1.0, 1.0), (0.0, 1.0)),
            piece(3, 3, 0, (0.0, 1.0), (0.0, 0.0)),
            closed_piece(4, 9, (0.7, 0.5)),
        ];
        let disc_area = std::f64::consts::PI * 0.16;
        let cycles = vec![
            Cycle {
                uses: vec![(0, true), (1, true), (2, true), (3, true)],
                area: 1.0,
            },
            Cycle {
                uses: vec![(0, false), (3, false), (2, false), (1, false)],
                area: -1.0,
            },
            Cycle {
                uses: vec![(4, true)],
                area: disc_area,
            },
            Cycle {
                uses: vec![(4, false)],
                area: -disc_area,
            },
        ];
        let surface = Surface::Plane(
            ocad_geom::Plane::try_new(
                Point3::new(0.0, 0.0, 0.0),
                Vector3::new(1.0, 0.0, 0.0),
                Vector3::new(0.0, 1.0, 0.0),
            )
            .unwrap(),
        );
        let groups = group_cycles(&cycles, &pieces, &surface, &Tolerances::spike()).unwrap();
        assert_eq!(groups.len(), 2, "ring-with-hole group + disc group");
        let ring_group = groups
            .iter()
            .find(|g| (g[0].area - 1.0).abs() < 1e-9)
            .expect("ring outer group");
        assert_eq!(ring_group.len(), 2, "ring outer + disc hole");
        assert!((ring_group[1].area + disc_area).abs() < 1e-9, "disc hole");
        let disc_group = groups
            .iter()
            .find(|g| (g[0].area - disc_area).abs() < 1e-9)
            .expect("the disc cell must survive grouping");
        assert_eq!(disc_group.len(), 1, "disc region has no holes");
    }

    #[test]
    fn probe_rectangle_walks_both_directions() {
        // The axis-aligned rectangle the as1 probe failed on: every side
        // has a parallel twin at another node, so node-blind continuation
        // jumps between them instead of closing. The reference rule
        // yields the face twice — once per direction — covering every
        // half-edge exactly once.
        let pieces = vec![
            piece(4, 0, 3, (-40.0, 20.0), (140.0, 20.0)),
            piece(3, 3, 2, (140.0, 20.0), (140.0, 0.0)),
            piece(2, 2, 1, (140.0, 0.0), (-40.0, 0.0)),
            piece(1, 1, 0, (-40.0, 0.0), (-40.0, 20.0)),
        ];
        let loops = wire_walk_greedy("test rectangle", &pieces).unwrap();
        assert_eq!(loops.len(), 2, "face loop + reversed twin");
        let mut uses: Vec<usize> = Vec::new();
        for loop_ in &loops {
            assert_eq!(loop_.len(), 4);
            uses.extend(loop_.iter().map(|&(p, _)| p));
        }
        uses.sort();
        assert_eq!(uses, [0, 0, 1, 1, 2, 2, 3, 3]);
        let forward = loops.iter().any(|l| l.iter().all(|&(_, f)| f));
        let backward = loops.iter().any(|l| l.iter().all(|&(_, f)| !f));
        assert!(forward && backward, "one all-forward, one all-backward");
    }

    #[test]
    fn touching_rectangles_do_not_mix() {
        // Two rectangles sharing exactly one corner: the degree-4 node
        // dispatches by the clockwise-turn rule (face on the left), so
        // each rectangle walks its own positive cycle and the combined
        // exterior walks as one negative cycle — no bleed between them.
        let pieces = vec![
            piece(0, 0, 1, (0.0, 0.0), (1.0, 0.0)),
            piece(1, 1, 2, (1.0, 0.0), (1.0, 1.0)),
            piece(2, 2, 3, (1.0, 1.0), (0.0, 1.0)),
            piece(3, 3, 0, (0.0, 1.0), (0.0, 0.0)),
            piece(4, 2, 4, (1.0, 1.0), (2.0, 1.0)),
            piece(5, 4, 5, (2.0, 1.0), (2.0, 2.0)),
            piece(6, 5, 6, (2.0, 2.0), (1.0, 2.0)),
            piece(7, 6, 2, (1.0, 2.0), (1.0, 1.0)),
        ];
        let loops = wire_walk_greedy("test touching", &pieces).unwrap();
        assert_eq!(loops.len(), 3, "rect1 + rect2 + combined exterior");
        let total: usize = loops.iter().map(|l| l.len()).sum();
        assert_eq!(total, 16, "every half-edge exactly once");
        let rect1 = loops
            .iter()
            .any(|l| l.len() == 4 && l.iter().all(|&(p, f)| [0, 1, 2, 3].contains(&p) && f));
        let rect2 = loops
            .iter()
            .any(|l| l.len() == 4 && l.iter().all(|&(p, f)| [4, 5, 6, 7].contains(&p) && f));
        assert!(rect1 && rect2, "each rectangle walks forward as one loop");
    }

    /// Builds a box `x0..x1, y0..y1, z0..z1`. With `backward_loops` the
    /// face loops run clockwise around the outward normal and `sense` is
    /// false - the shape the STEP loader produces for flipped faces.
    fn box_body(lo: [f64; 3], hi: [f64; 3], backward_loops: bool) -> ocad_brep::Body {
        use ocad_geom::{Line3, Plane};
        let t = Tolerances::spike();
        let corners = [
            [lo[0], lo[1], lo[2]],
            [hi[0], lo[1], lo[2]],
            [hi[0], lo[1], hi[2]],
            [lo[0], lo[1], hi[2]],
            [lo[0], hi[1], lo[2]],
            [hi[0], hi[1], lo[2]],
            [hi[0], hi[1], hi[2]],
            [lo[0], hi[1], hi[2]],
        ];
        let mut b = BodyBuilder::new();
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
            let pa = Point3::new(corners[a][0], corners[a][1], corners[a][2]);
            let pc = Point3::new(corners[c][0], corners[c][1], corners[c][2]);
            let dir = (pc - pa).normalize();
            let len = (pc - pa).norm();
            let e = b
                .add_edge(
                    Curve3::Line(Line3::try_new(pa, dir).unwrap()),
                    (0.0, len),
                    v[a],
                    v[c],
                    &t,
                )
                .unwrap();
            edges.push(e);
        }
        let edge_of = |a: usize, c: usize| -> (ocad_topo::EdgeId, bool) {
            for (i, &(x, y)) in pairs.iter().enumerate() {
                if (x == a && y == c) || (x == c && y == a) {
                    return (edges[i], x == a && y == c);
                }
            }
            unreachable!("box edge {a}-{c}");
        };
        // (loop order, outward direction of this box face).
        let quads: [([usize; 4], [f64; 3]); 6] = [
            ([3, 2, 1, 0], [0.0, -1.0, 0.0]),
            ([4, 5, 6, 7], [0.0, 1.0, 0.0]),
            ([0, 1, 5, 4], [0.0, 0.0, -1.0]),
            ([1, 2, 6, 5], [1.0, 0.0, 0.0]),
            ([2, 3, 7, 6], [0.0, 0.0, 1.0]),
            ([3, 0, 4, 7], [-1.0, 0.0, 0.0]),
        ];
        let corner = |i: usize| Point3::new(corners[i][0], corners[i][1], corners[i][2]);
        let mut faces = Vec::new();
        for (order, outward) in quads {
            let mut uses = Vec::new();
            let mut chain = order;
            if backward_loops {
                chain.reverse();
            }
            // edge_of's flag already reads "traverses chain order".
            for win in chain.windows(2) {
                let (e, forward) = edge_of(win[0], win[1]);
                uses.push(EdgeUse {
                    edge: e,
                    sense: ocad_topo::Sense::from_bool(forward),
                });
            }
            let (e, forward) = edge_of(chain[3], chain[0]);
            uses.push(EdgeUse {
                edge: e,
                sense: ocad_topo::Sense::from_bool(forward),
            });
            // The plane comes from the chain's own corners, so the
            // parametrization follows the stored traversal and the loops
            // always wind +uv around it; `sense` then just records whether
            // that param normal is the true outward (as the loader does).
            // The reversed chain keeps the use flags mostly backward
            // against the edge storage - the STEP-style stress.
            let origin = corner(chain[0]);
            let u = (corner(chain[1]) - origin).normalize();
            let w = (corner(chain[3]) - origin).normalize();
            let outward = Vector3::new(outward[0], outward[1], outward[2]);
            let sense = u.cross(&w).dot(&outward) > 0.0;
            let face = b
                .add_face(
                    ocad_brep::Surface::Plane(Plane::try_new(origin, u, w).unwrap()),
                    sense,
                    vec![Loop { uses }],
                    &t,
                )
                .unwrap();
            faces.push(face);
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

    #[test]
    fn cut_two_boxes_end_to_end() {
        let t = Tolerances::spike();
        // Plate 4 x 2 x 2 minus a tool box standing through its top.
        let plate = box_body([0.0, 0.0, 0.0], [4.0, 2.0, 2.0], false);
        let tool = box_body([1.0, 0.5, 1.0], [3.0, 2.5, 3.0], false);
        let result = boolean(BoolOp::Cut, &plate, &tool, &t).expect("cut");
        let volume = ocad_topoalgo::solid_volume(&result, SolidId(0), &t).unwrap();
        assert!((volume - 13.0).abs() < 1e-9, "volume {volume}");
    }

    /// Every plane face's outline runs counter-clockwise about its outward
    /// normal and every hole the other way.
    fn loops_agree_with_senses(body: &Body) {
        for index in 0..body.topo().len_faces() as u32 {
            let face = FaceId(index);
            let geometry = body.face(face).unwrap();
            let Surface::Plane(plane) = &geometry.surface else {
                continue;
            };
            let n = body.face_outward_normal(face, plane.normal());
            for (k, &outer) in geometry.outer.iter().enumerate() {
                let area = ocad_topoalgo::domain::planar_loop_area_along(body, face, k, n).unwrap();
                assert_eq!(area > 0.0, outer, "face {index} loop {k}: area {area}");
            }
        }
    }

    #[test]
    fn a_cut_turns_the_tool_faces_it_keeps() {
        // The tool's walls kept by a cut face the hole they leave: their
        // loops turn round, and their sense with them.
        let t = Tolerances::spike();
        let block = |origin: [f64; 3], size: [f64; 3]| {
            ocad_build::prim::box_solid(origin, size[0], size[1], size[2]).unwrap()
        };
        let plate = block([0.0, 0.0, 0.0], [4.0, 2.0, 2.0]);
        loops_agree_with_senses(&plate);
        let pocket = block([1.0, 0.5, 1.0], [2.0, 1.0, 2.0]);
        let result = boolean(BoolOp::Cut, &plate, &pocket, &t).expect("cut");
        loops_agree_with_senses(&result);
        // A tool wholly inside leaves a closed cavity, faced alike.
        let inner = block([1.0, 0.5, 0.5], [2.0, 1.0, 1.0]);
        let hollow = boolean(BoolOp::Cut, &plate, &inner, &t).expect("cut");
        loops_agree_with_senses(&hollow);
        let volume = ocad_topoalgo::solid_volume(&hollow, SolidId(0), &t).unwrap();
        assert!((volume - 14.0).abs() < 1e-9, "volume {volume}");
    }

    #[test]
    fn cut_with_backward_face_uses_rebuilds() {
        // Same cut with the plate's loops loaded backward (STEP-style
        // flipped faces): the region rebuild must translate the walk's
        // uv-frame flags back to raw edge orientations.
        let t = Tolerances::spike();
        let plate = box_body([0.0, 0.0, 0.0], [4.0, 2.0, 2.0], true);
        let tool = box_body([1.0, 0.5, 1.0], [3.0, 2.5, 3.0], false);
        let result = boolean(BoolOp::Cut, &plate, &tool, &t).expect("cut");
        let volume = ocad_topoalgo::solid_volume(&result, SolidId(0), &t).unwrap();
        assert!((volume - 13.0).abs() < 1e-9, "volume {volume}");
    }

    #[test]
    fn closed_piece_forms_its_own_loop() {
        // A piece with both ends on one vertex (full circle) closes
        // immediately in both directions; the remaining rectangle walks
        // as two loops, one per direction.
        let pieces = vec![
            piece(0, 7, 7, (3.0, 0.0), (3.0, 0.0)),
            piece(1, 0, 1, (0.0, 0.0), (1.0, 0.0)),
            piece(2, 1, 2, (1.0, 0.0), (1.0, 1.0)),
            piece(3, 2, 3, (1.0, 1.0), (0.0, 1.0)),
            piece(4, 3, 0, (0.0, 1.0), (0.0, 0.0)),
        ];
        let loops = wire_walk_greedy("test closed", &pieces).unwrap();
        assert_eq!(loops.len(), 4, "closed piece fwd+rev, rectangle fwd+rev");
        assert!(loops.iter().any(|l| l == &vec![(0, true)]));
        assert!(loops.iter().any(|l| l == &vec![(0, false)]));
        let rect = loops
            .iter()
            .find(|l| l.len() == 4 && l.iter().all(|&(_, f)| f))
            .expect("rectangle forward loop");
        let rect_pieces: std::collections::BTreeSet<usize> = rect.iter().map(|&(p, _)| p).collect();
        assert_eq!(rect_pieces, [1, 2, 3, 4].into_iter().collect());
    }

    /// A two-half-circle rim whose parent loop used the edges backward
    /// (STEP-style flipped faces): `face_forward = false` on both pieces.
    /// The traversal is the circle run clockwise (uv area −πr²), whatever
    /// flag encodes it — the arc-segment correction's parameter delta must
    /// come from the *raw* direction of the traversal, never from the walk
    /// flag alone (which is frame-relative when the parent use was backward).
    fn backward_rim_fixture() -> (ocad_brep::Body, FaceId, Split, Vec<UvPiece>) {
        let t = Tolerances::spike();
        let r = 5.0;
        let circle = ocad_geom::Circle3::try_new(
            Point3::new(30.0, 10.0, 0.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            r,
        )
        .unwrap();
        let va = Point3::new(25.0, 10.0, 0.0); // angle pi
        let vb = Point3::new(35.0, 10.0, 0.0); // angle 0 / tau
        let mut b = BodyBuilder::new();
        let v0 = b.add_vertex(va);
        let v1 = b.add_vertex(vb);
        let e0 = b
            .add_edge(
                Curve3::Circle(circle.clone()),
                (0.0, std::f64::consts::PI),
                v1,
                v0,
                &t,
            )
            .unwrap();
        let e1 = b
            .add_edge(
                Curve3::Circle(circle.clone()),
                (std::f64::consts::PI, std::f64::consts::TAU),
                v0,
                v1,
                &t,
            )
            .unwrap();
        let face = b
            .add_face(
                ocad_brep::Surface::Plane(
                    ocad_geom::Plane::try_new(
                        Point3::new(0.0, 0.0, 0.0),
                        Vector3::new(1.0, 0.0, 0.0),
                        Vector3::new(0.0, 1.0, 0.0),
                    )
                    .unwrap(),
                ),
                true,
                vec![Loop {
                    uses: vec![
                        EdgeUse {
                            edge: e0,
                            sense: Sense::Reversed,
                        },
                        EdgeUse {
                            edge: e1,
                            sense: Sense::Reversed,
                        },
                    ],
                }],
                &t,
            )
            .unwrap();
        let mut split = Split::default();
        split.points.push(va);
        split.points.push(vb);
        split.edges.push(EdgePiece {
            curve: Curve3::Circle(circle.clone()),
            edge: e0,
            side: Side::A,
            range: (0.0, std::f64::consts::PI),
            ends: (1, 0),
            tolerance: 1.0e-9,
        });
        split.edges.push(EdgePiece {
            curve: Curve3::Circle(circle.clone()),
            edge: e1,
            side: Side::A,
            range: (std::f64::consts::PI, std::f64::consts::TAU),
            ends: (0, 1),
            tolerance: 1.0e-9,
        });
        // Face-loop traversal of the rim runs the parameters descending
        // (backward parent uses), so `face_forward` is false while the walk
        // may still traverse either way.
        let pieces = vec![
            UvPiece {
                piece: 0,
                ends: (0, 1),
                uv: ((25.0, 10.0), (35.0, 10.0)),
                dir: (1.0, 0.0),
                dir_to: (1.0, 0.0),
                curve: Curve3::Circle(circle.clone()),
                range: (0.0, std::f64::consts::PI),
                face_forward: false,
                pcurve_backed: false,
                curvature: 0.0,
            },
            UvPiece {
                piece: 1,
                ends: (1, 0),
                uv: ((35.0, 10.0), (25.0, 10.0)),
                dir: (-1.0, 0.0),
                dir_to: (-1.0, 0.0),
                curve: Curve3::Circle(circle),
                range: (std::f64::consts::PI, std::f64::consts::TAU),
                face_forward: false,
                pcurve_backed: false,
                curvature: 0.0,
            },
        ];
        (b.build(), face, split, pieces)
    }

    #[test]
    fn backward_loaded_rim_keeps_true_area() {
        // Walk flags `true` along face-loop orientation = parameters run
        // descending = the circle winds clockwise = area −πr².
        let (body, face, split, pieces) = backward_rim_fixture();
        let cycles =
            with_areas(&body, face, &split, &[vec![(0, true), (1, true)]], &pieces).unwrap();
        let expected = -std::f64::consts::PI * 25.0;
        assert!(
            (cycles[0].area - expected).abs() < 1e-9,
            "area {} vs {expected}",
            cycles[0].area
        );
        // Same ring from the pre-walk normalization path.
        let surface = body.face(face).unwrap().surface.clone();
        let area = ring_uv_area(&surface, &pieces);
        assert!(
            (area - expected).abs() < 1e-9,
            "ring area {area} vs {expected}"
        );
    }

    #[test]
    fn forward_loaded_rim_keeps_true_area() {
        // Mirror traversal on the same backward-loaded fixture: the walk
        // runs against the face-loop orientation, so the parameters ascend
        // (0 -> pi -> tau) and the circle winds counter-clockwise.
        let (body, face, split, pieces) = backward_rim_fixture();
        let cycles = with_areas(
            &body,
            face,
            &split,
            &[vec![(0, false), (1, false)]],
            &pieces,
        )
        .unwrap();
        let expected = std::f64::consts::PI * 25.0;
        assert!(
            (cycles[0].area - expected).abs() < 1e-9,
            "area {} vs {expected}",
            cycles[0].area
        );
    }
}

/// Staged tests (the rcad pavefiller_stage_tests idea): run the pipeline
/// up to each stage boundary and assert a frozen, hand-verified contract
/// for that stage's output — the first diverging stage names itself.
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
        let result =
            rebuild(BoolOp::Common, &a, &b, &split, &regions, &t, false, false).expect("rebuild");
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
    use ocad_geom::{Circle3, Cylinder, Line3, Plane};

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
}

/// Builds the builder-stage piece table from a finished split engine.
/// A box holding the curve over `[lo, hi]`, where its type gives one
/// ([`ocad_topoalgo::curve_bounds`]).
pub(crate) fn curve_span_box(
    curve: &Curve3,
    lo: f64,
    hi: f64,
) -> Option<(Point3<f64>, Point3<f64>)> {
    ocad_topoalgo::curve_bounds(curve, (lo, hi)).map(|bounds| (bounds.min, bounds.max))
}

pub(crate) fn split_table_to_split(
    engine: &ocad_topoalgo::SplitEngine,
    t: &Tolerances,
) -> Result<Split, BoolError> {
    table_split::split_from_engine(engine, t)
}

/// Converts a finished split table into the modeling split pieces.
mod table_split {
    use super::*;
    use ocad_topoalgo::{RowId, RowKind, SegmentId, SplitEngine};

    fn curve3_to_section(c: &Curve3) -> Result<SectionCurve, BoolError> {
        match c {
            Curve3::Line(l) => Ok(SectionCurve::Line(l.clone())),
            Curve3::Circle(c) => Ok(SectionCurve::Circle(c.clone())),
            Curve3::Ellipse(e) => Ok(SectionCurve::Ellipse(e.clone())),
            Curve3::Parabola(p) => Ok(SectionCurve::Parabola(p.clone())),
            Curve3::Hyperbola(h) => Ok(SectionCurve::Hyperbola(h.clone())),
            Curve3::Spline(sp) => Ok(SectionCurve::Spline(sp.clone())),
            Curve3::Trimmed(tr) => curve3_to_section(&tr.basis),
            other => Err(BoolError::UnsupportedGeometry(format!(
                "section curve {other:?}"
            ))),
        }
    }

    fn map_piece_param_range(
        table: &ocad_topoalgo::SplitTable,
        entry_edge: RowId,
        entry_range: (f64, f64),
        orig_row: RowId,
        piece_vs: (RowId, RowId),
        piece_curve: &Curve3,
        piece_range: (f64, f64),
    ) -> (f64, f64) {
        if entry_edge == orig_row {
            return piece_range;
        }
        let entry_row = table.row(entry_edge);
        if entry_row.sub_rows.len() >= 2 {
            let (a, b) = (entry_row.sub_rows[0], entry_row.sub_rows[1]);
            if (a, b) == piece_vs {
                return entry_range;
            }
            if (b, a) == piece_vs {
                return (entry_range.1, entry_range.0);
            }
        }
        let Some(entry_curve) = table.edge_curve(entry_edge) else {
            return piece_range;
        };
        let window = (
            entry_range.0.min(entry_range.1),
            entry_range.0.max(entry_range.1),
        );
        let project = |p: Point3<f64>| -> Option<f64> {
            ocad_geom::project::curve_closest_point(entry_curve, window, p)
                .ok()
                .map(|(t, _)| t)
        };
        let (Ok(p0), Ok(p1)) = (
            piece_curve.point(piece_range.0),
            piece_curve.point(piece_range.1),
        ) else {
            return piece_range;
        };
        let (Some(q0), Some(q1)) = (project(p0), project(p1)) else {
            return piece_range;
        };
        if (p0 - p1).norm() > 1.0e-9 || (q0 - q1).abs() > 1.0e-9 {
            return (q0, q1);
        }
        let mid = 0.5 * (piece_range.0 + piece_range.1);
        let Ok(pm) = piece_curve.point(mid) else {
            return (q0, q1);
        };
        let Some(qm) = project(pm) else {
            return (q0, q1);
        };
        let (Ok(ds), Ok(de)) = (piece_curve.derivative(mid), entry_curve.derivative(qm)) else {
            return (q0, q1);
        };
        let span = 0.5 * (window.1 - window.0);
        if ds.dot(&de) >= 0.0 {
            (qm - span, qm + span)
        } else {
            (qm + span, qm - span)
        }
    }

    /// Whether a stretch of a curve whose ends went into one vertex is only
    /// what lay between them, and not a loop: its middle is no further off
    /// than its other end.
    fn is_crumb(curve: &Curve3, range: (f64, f64)) -> bool {
        let at = |s: f64| curve.point(s).ok();
        let (Some(a), Some(b)) = (at(range.0), at(range.1)) else {
            return false;
        };
        let middle = at(0.5 * (range.0 + range.1));
        middle.is_some_and(|m| a != b && (m - a).norm() <= (b - a).norm())
    }

    pub(super) fn split_from_engine(
        engine: &SplitEngine,
        t: &Tolerances,
    ) -> Result<Split, BoolError> {
        let table = &engine.table;
        let mut split = Split::default();
        let mut edge_piece_rows: Vec<RowId> = Vec::new();
        let mut sec_piece_rows: Vec<RowId> = Vec::new();
        let mut edge_piece_vs: Vec<(RowId, RowId)> = Vec::new();
        let mut edge_piece_orig: Vec<RowId> = Vec::new();
        let mut sec_piece_vs: Vec<(RowId, RowId)> = Vec::new();
        let mut vmap = std::collections::BTreeMap::<RowId, usize>::new();
        let mut point_of =
            |split: &mut Split, table: &ocad_topoalgo::SplitTable, row: RowId| -> usize {
                let r = table.resolve_same_surface(row);
                if let Some(&i) = vmap.get(&r) {
                    return i;
                }
                let p = table.vertex_point(r);
                let i = split.points.len();
                split.points.push(p);
                split.point_tols.push(table.tolerance_of(r).max(t.linear));
                vmap.insert(r, i);
                i
            };
        // source edge segments
        for i in 0..table.nb_source() {
            let row = RowId(i as u32);
            let sr = table.row(row);
            if sr.kind != RowKind::Edge {
                continue;
            }
            let side = Side(sr.operand);
            let Some(curve) = sr.curve.clone() else {
                continue;
            };
            let segs = table.segments_of(row);
            if segs.is_empty() {
                let Some(range) = sr.edge_range else { continue };
                let Some(curve) = table.edge_curve(row).cloned() else {
                    continue;
                };
                let (v0, v1) = if sr.sub_rows.len() == 1 {
                    (sr.sub_rows[0], sr.sub_rows[0])
                } else if sr.sub_rows.len() >= 2 {
                    (sr.sub_rows[0], sr.sub_rows[1])
                } else {
                    continue;
                };
                let p0 = point_of(&mut split, table, v0);
                let p1 = point_of(&mut split, table, v1);
                split.edges.push(EdgePiece {
                    curve,
                    edge: ocad_topo::EdgeId(sr.source),
                    side,
                    range,
                    ends: (p0, p1),
                    tolerance: table.tolerance_of(row).max(t.linear),
                });
                edge_piece_rows.push(row);
                edge_piece_vs.push((v0, v1));
                edge_piece_orig.push(row);
                continue;
            }
            for &sid in segs {
                let seg = table.segment(sid);
                let mut range = (seg.first.parameter, seg.last.parameter);
                let mut vs = (seg.first.vertex, seg.last.vertex);
                if range.0 > range.1 {
                    range = (range.1, range.0);
                    vs = (vs.1, vs.0);
                }
                let p0 = point_of(&mut split, table, vs.0);
                let p1 = point_of(&mut split, table, vs.1);
                if p0 == p1 && sr.flag.is_none() && is_crumb(&curve, range) {
                    continue;
                }
                let edge_tol = table
                    .tolerance_of(seg.edge.unwrap_or(row))
                    .max(table.tolerance_of(row))
                    .max(t.linear);
                split.edges.push(EdgePiece {
                    curve: curve.clone(),
                    edge: ocad_topo::EdgeId(sr.source),
                    side,
                    range,
                    ends: (p0, p1),
                    tolerance: edge_tol,
                });
                edge_piece_rows.push(seg.edge.unwrap_or(row));
                edge_piece_vs.push(vs);
                edge_piece_orig.push(row);
            }
        }
        // internal booked segments -> section pieces keyed by segment id
        let mut sec_segs =
            std::collections::BTreeMap::<SegmentId, Vec<(Side, ocad_topo::FaceId)>>::new();
        for i in 0..table.nb_source() {
            let frow = RowId(i as u32);
            let fr = table.row(frow);
            if fr.kind != RowKind::Face {
                continue;
            }
            let side = Side(fr.operand);
            let Some(sides) = table.sides_of(frow) else {
                continue;
            };
            for &sid in sides.blocks_in.iter().chain(sides.blocks_sc.iter()) {
                let entry = sec_segs.entry(sid).or_default();
                let pair = (side, ocad_topo::FaceId(fr.source));
                if !entry.contains(&pair) {
                    entry.push(pair);
                }
            }
        }
        for (sid, faces) in sec_segs {
            let seg = table.segment(sid);
            let Some(edge_row) = seg.edge else { continue };
            let Some(curve) = table.edge_curve(edge_row).cloned() else {
                continue;
            };
            let mut range = seg.range();
            let mut vs = seg.indices();
            if range.0 > range.1 {
                range = (range.1, range.0);
                vs = (vs.1, vs.0);
            }
            let p0 = point_of(&mut split, table, vs.0);
            let p1 = point_of(&mut split, table, vs.1);
            if p0 == p1 && is_crumb(&curve, range) {
                continue;
            }
            // Section intervals inherit the domain expansion's tolerance
            // overhang; trim them back to the endpoint vertices when both
            // sit on the carrier so coincident section curves from adjacent
            // face pairs normalize to the same range.
            let vertex_tol = table
                .tolerance_of(vs.0)
                .max(table.tolerance_of(vs.1))
                .max(1.0e-7);
            let span = range.1 - range.0;
            if span > 1.0e-12 && vs.0 != vs.1 {
                let project = |p: Point3<f64>| {
                    ocad_geom::project::curve_closest_point(&curve, range, p)
                        .ok()
                        .filter(|(_, distance)| *distance <= vertex_tol)
                        .map(|(parameter, _)| parameter)
                };
                if let (Some(t0), Some(t1)) = (project(split.points[p0]), project(split.points[p1]))
                    && t0 <= t1
                    && t0 - range.0 > 1.0e-12
                    && range.1 - t1 > 1.0e-12
                    && (t0 - range.0).abs() <= 8.0 * vertex_tol
                    && (t1 - range.1).abs() <= 8.0 * vertex_tol
                {
                    range = (t0, t1);
                }
            }
            let curve_idx = split.section_curves.len();
            split.section_curves.push(curve3_to_section(&curve)?);
            split
                .section_tolerances
                .push(table.tolerance_of(edge_row).max(t.linear));
            split.section_reached.push(table.tolerance_of(edge_row));
            split.sections.push(SectionPiece {
                section: curve_idx,
                range,
                ends: (split.points[p0], split.points[p1]),
                ends_v: (p0, p1),
                faces,
            });
            sec_piece_rows.push(edge_row);
            sec_piece_vs.push(vs);
        }
        // Split edge pieces at every section vertex lying on their span so
        // the region graph and the built edges share the same paves.
        {
            let tol = t.linear.max(1.0e-7);
            let points = split.points.clone();
            let old_edges = std::mem::take(&mut split.edges);
            let old_rows = std::mem::take(&mut edge_piece_rows);
            let old_vs = std::mem::take(&mut edge_piece_vs);
            let old_orig = std::mem::take(&mut edge_piece_orig);
            for (index, piece) in old_edges.into_iter().enumerate() {
                let (lo, hi) = if piece.range.0 <= piece.range.1 {
                    (piece.range.0, piece.range.1)
                } else {
                    (piece.range.1, piece.range.0)
                };
                let span = hi - lo;
                let mut cuts: Vec<(f64, usize)> = Vec::new();
                // A pole's edge is one point: its curve only holds the place.
                let is_pole = table.row(old_orig[index]).flag.is_some();
                if span > 1.0e-12 && !is_pole {
                    // As where the builder splits its used pieces: a box
                    // round the piece rules out the far points first.
                    let reach = super::curve_span_box(&piece.curve, lo, hi);
                    for (vid, &pt) in points.iter().enumerate() {
                        if vid == piece.ends.0 || vid == piece.ends.1 {
                            continue;
                        }
                        if let Some((low, high)) = reach
                            && (0..3).any(|axis| {
                                pt[axis] < low[axis] - tol || pt[axis] > high[axis] + tol
                            })
                        {
                            continue;
                        }
                        if let Ok((param, dist)) =
                            ocad_geom::project::curve_closest_point(&piece.curve, (lo, hi), pt)
                            && dist <= tol
                            && param > lo + span * 1.0e-9
                            && param < hi - span * 1.0e-9
                        {
                            cuts.push((param, vid));
                        }
                    }
                    cuts.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
                    cuts.dedup_by(|a, b| (a.0 - b.0).abs() <= span * 1.0e-9);
                }
                if cuts.is_empty() {
                    split.edges.push(piece);
                    edge_piece_rows.push(old_rows[index]);
                    edge_piece_vs.push(old_vs[index]);
                    edge_piece_orig.push(old_orig[index]);
                    continue;
                }
                let mut chain: Vec<(f64, usize)> = Vec::with_capacity(cuts.len() + 2);
                chain.push((piece.range.0, piece.ends.0));
                if piece.range.0 <= piece.range.1 {
                    chain.extend(cuts.iter().copied());
                } else {
                    chain.extend(cuts.iter().rev().copied());
                }
                chain.push((piece.range.1, piece.ends.1));
                for pair in chain.windows(2) {
                    let (ta, va) = pair[0];
                    let (tb, vb) = pair[1];
                    if (tb - ta).abs() <= 1.0e-12 {
                        continue;
                    }
                    split.edges.push(EdgePiece {
                        curve: piece.curve.clone(),
                        edge: piece.edge,
                        side: piece.side,
                        range: (ta, tb),
                        ends: (va, vb),
                        tolerance: piece.tolerance,
                    });
                    edge_piece_rows.push(old_rows[index]);
                    edge_piece_vs.push(old_vs[index]);
                    edge_piece_orig.push(old_orig[index]);
                }
            }
        }
        {
            let ns = split.sections.len();
            let mut piece_orig: Vec<RowId> = Vec::with_capacity(ns + split.edges.len());
            let mut piece_vs: Vec<(RowId, RowId)> = Vec::with_capacity(ns + split.edges.len());
            for i in 0..ns {
                piece_orig.push(sec_piece_rows[i]);
                piece_vs.push(sec_piece_vs[i]);
            }
            for i in 0..split.edges.len() {
                piece_orig.push(edge_piece_orig[i]);
                piece_vs.push(edge_piece_vs[i]);
            }
            let piece_geom = |split: &Split, idx: usize| -> (Curve3, (f64, f64)) {
                if idx < ns {
                    let p = &split.sections[idx];
                    (split.piece_curve(idx), p.range)
                } else {
                    let e = &split.edges[idx - ns];
                    (e.curve.clone(), e.range)
                }
            };
            let mut row_to_pieces: std::collections::BTreeMap<RowId, Vec<usize>> =
                std::collections::BTreeMap::new();
            for (i, row) in sec_piece_rows.iter().enumerate() {
                row_to_pieces.entry(*row).or_default().push(i);
            }
            for (i, row) in edge_piece_rows.iter().enumerate() {
                row_to_pieces.entry(*row).or_default().push(ns + i);
            }
            let mut row_to_pieces_any: std::collections::BTreeMap<RowId, Vec<usize>> =
                row_to_pieces.clone();
            for (i, row) in sec_piece_rows.iter().enumerate() {
                let src = table.original_edge_of(*row);
                row_to_pieces_any.entry(src).or_default().push(i);
            }
            for (i, row) in edge_piece_orig.iter().enumerate() {
                row_to_pieces_any.entry(*row).or_default().push(ns + i);
            }
            for entry in table.pcurves() {
                let Some(face_row) = table
                    .row(entry.face)
                    .kind
                    .eq(&RowKind::Face)
                    .then_some(entry.face)
                else {
                    continue;
                };
                let fr = table.row(face_row);
                let side = Side(fr.operand);
                let face_id = ocad_topo::FaceId(fr.source);
                let indices: Vec<usize> = row_to_pieces
                    .get(&entry.edge)
                    .or_else(|| row_to_pieces_any.get(&entry.edge))
                    .cloned()
                    .unwrap_or_default();
                for idx in indices {
                    let piece_belongs = if idx < ns {
                        split.sections[idx].faces.iter().any(|(s, _)| *s == side)
                    } else {
                        split.edges[idx - ns].side == side
                    };
                    if !piece_belongs {
                        continue;
                    }
                    let (curve3, piece_range) = piece_geom(&split, idx);
                    let param_range = map_piece_param_range(
                        table,
                        entry.edge,
                        entry.range,
                        piece_orig[idx],
                        piece_vs[idx],
                        &curve3,
                        piece_range,
                    );
                    // A shared split row can be parameterized on the other
                    // operand's curve; reject a table pcurve whose midpoint does
                    // not image the piece's actual 3D curve (synthesis projects
                    // the piece instead).
                    let surface = engine
                        .bodies
                        .get(fr.operand as usize)
                        .and_then(|body| body.face(face_id).ok())
                        .map(|g| g.surface.clone());
                    let valid = surface.as_ref().is_none_or(|surface| {
                        let tol = table.tolerance_of(entry.edge).max(t.linear).max(1.0e-9) * 50.0;
                        (0..=4).all(|k| {
                            let tp = ocad_topoalgo::projection::parameter_at(piece_range, k, 4);
                            let Some(p3) = curve3.point(tp).ok() else {
                                return false;
                            };
                            let tq = ocad_topoalgo::projection::parameter_at(param_range, k, 4);
                            let Some(uv) = entry.curve.value(tq).ok() else {
                                return false;
                            };
                            surface
                                .point(uv.x, uv.y)
                                .ok()
                                .is_some_and(|p| (p - p3).norm() <= tol)
                        })
                    });
                    if !valid {
                        continue;
                    }
                    split
                        .pcurves
                        .entry((idx, side, face_id))
                        .or_insert(PiecePcurve {
                            curve: entry.curve.clone(),
                            twin: entry.twin.clone(),
                            range: entry.range,
                            param_range,
                        });
                }
            }
            // Synthesize pcurves for boundary edges the table phase never
            // booked (untouched seam edges and whole faces left out of the
            // face books): project the piece's curve onto the face surface.
            let mut faces: Vec<(RowId, Side, ocad_topo::FaceId, u8)> = Vec::new();
            for i in 0..table.nb_source() {
                let r = RowId(i as u32);
                let rr = table.row(r);
                if rr.kind == RowKind::Face {
                    let side = Side(rr.operand);
                    faces.push((r, side, ocad_topo::FaceId(rr.source), rr.operand));
                }
            }
            for (frow, side, face_id, operand) in faces {
                let Some(body) = engine.bodies.get(operand as usize) else {
                    continue;
                };
                let Ok(geo) = body.face(face_id) else {
                    continue;
                };
                let Some(loops) = body.topo().face_loops(face_id) else {
                    continue;
                };
                let mut use_count: std::collections::BTreeMap<ocad_topo::EdgeId, usize> =
                    std::collections::BTreeMap::new();
                for lp in loops {
                    for use_ in &lp.uses {
                        *use_count.entry(use_.edge).or_insert(0) += 1;
                    }
                }
                for lp in body.topo().face_loops(face_id).into_iter().flatten() {
                    for use_ in &lp.uses {
                        let srow = table.edge_row(operand, use_.edge);
                        let Some(indices) = row_to_pieces
                            .get(&srow)
                            .or_else(|| row_to_pieces_any.get(&srow))
                        else {
                            continue;
                        };
                        let seam = use_count.get(&use_.edge).copied().unwrap_or(0) >= 2;
                        for &idx in indices {
                            if split.pcurves.contains_key(&(idx, side, face_id)) {
                                continue;
                            }
                            let (curve3, range) = piece_geom(&split, idx);
                            if body.edge(use_.edge).is_ok_and(|g| g.degenerated) {
                                let (e0, _) = split.piece_ends(idx);
                                let point = split.point(e0);
                                if let Ok((_, v)) =
                                    ocad_topoalgo::surface_to_uv(&geo.surface, point)
                                    && let Ok(line) = ocad_geom::Line2::try_new(
                                        nalgebra::Point2::new(0.0, v),
                                        nalgebra::Vector2::new(1.0, 0.0),
                                    )
                                {
                                    let span = (range.1 - range.0).abs();
                                    let range_pc = if span <= 1.0e-14 {
                                        (0.0, std::f64::consts::TAU)
                                    } else {
                                        range
                                    };
                                    split.pcurves.entry((idx, side, face_id)).or_insert(
                                        PiecePcurve {
                                            curve: Curve2::Line(line),
                                            twin: None,
                                            range: range_pc,
                                            param_range: range_pc,
                                        },
                                    );
                                }
                                continue;
                            }
                            let target =
                                ocad_topoalgo::projection::fit_target(table.tolerance_of(srow));
                            let projected = ocad_topoalgo::projection::project_curve(
                                &geo.surface,
                                &curve3,
                                range,
                                target,
                            );
                            let Some(image) = projected else {
                                let (period_u, _) =
                                    ocad_topoalgo::projection::surface_periods(&geo.surface);
                                if period_u > 0.0 && {
                                    let (e0, e1) = split.piece_ends(idx);
                                    e0 == e1 && (range.1 - range.0).abs() <= 1.0e-14
                                } {
                                    let (e0, _) = split.piece_ends(idx);
                                    let point = split.point(e0);
                                    if let Ok((_, v)) =
                                        ocad_topoalgo::surface_to_uv(&geo.surface, point)
                                        && let Ok(line) = ocad_geom::Line2::try_new(
                                            nalgebra::Point2::new(0.0, v),
                                            nalgebra::Vector2::new(1.0, 0.0),
                                        )
                                    {
                                        split.pcurves.entry((idx, side, face_id)).or_insert(
                                            PiecePcurve {
                                                curve: Curve2::Line(line),
                                                twin: None,
                                                range: (0.0, period_u),
                                                param_range: (0.0, period_u),
                                            },
                                        );
                                    }
                                }
                                continue;
                            };
                            let (period_u, period_v) =
                                ocad_topoalgo::projection::surface_periods(&geo.surface);
                            let mut pc = PiecePcurve {
                                curve: image.curve.clone(),
                                twin: None,
                                range,
                                param_range: range,
                            };
                            if seam && (period_u > 0.0 || period_v > 0.0) {
                                let mid = 0.5 * (range.0 + range.1);
                                if let (Ok(m), Ok(d)) = (pc.curve.value(mid), pc.curve.d1(mid)) {
                                    let shift_u = period_u > 0.0
                                        && (period_v <= 0.0 || d.x.abs() <= d.y.abs());
                                    let (period, value, bounds) = if shift_u {
                                        let (u0, u1, _, _) = geo.surface.uv_bounds();
                                        (period_u, m.x, (u0, u1))
                                    } else {
                                        let (_, _, v0, v1) = geo.surface.uv_bounds();
                                        (period_v, m.y, (v0, v1))
                                    };
                                    if period > 0.0 {
                                        let delta = if bounds.0.is_finite() && bounds.1.is_finite()
                                        {
                                            let center = 0.5 * (bounds.0 + bounds.1);
                                            if value <= center { period } else { -period }
                                        } else if value < 0.0 {
                                            period
                                        } else {
                                            -period
                                        };
                                        let (du, dv) =
                                            if shift_u { (delta, 0.0) } else { (0.0, delta) };
                                        if let Some(twin) =
                                            ocad_topoalgo::projection::translate_curve2(
                                                &pc.curve, du, dv,
                                            )
                                        {
                                            pc.twin = Some(twin);
                                        }
                                    }
                                }
                            }
                            split.pcurves.insert((idx, side, face_id), pc);
                        }
                    }
                }
                let _ = frow;
            }
        }
        Ok(split)
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod fuse_disjoint_tests {
    use super::*;
    use ocad_build::prim::{box_solid, cylinder_solid};
    use ocad_build::transformed_body;
    use ocad_math::Rigid3;

    fn volume(body: &Body, t: &Tolerances) -> f64 {
        ocad_topoalgo::solid_volume(body, SolidId(0), t).unwrap()
    }

    /// A rod of radius 2 through a plate 5 thick, standing at `(x, y)`.
    fn rod(x: f64, y: f64) -> Body {
        let rod = cylinder_solid(2.0, 7.0).unwrap();
        transformed_body(
            &rod,
            &Rigid3::new(nalgebra::Matrix3::identity(), Vector3::new(x, y, -1.0)),
        )
    }

    #[test]
    fn apart_bodies_fuse_by_copying_and_touching_ones_do_not() {
        let t = Tolerances::spike();
        let boxes: Vec<Body> = (0..3)
            .map(|i| box_solid([3.0 * i as f64, 0.0, 0.0], 2.0, 2.0, 2.0).unwrap())
            .collect();
        let refs: Vec<&Body> = boxes.iter().collect();
        let fused = fuse_disjoint(&refs, &t)
            .unwrap()
            .expect("three boxes apart");
        assert_eq!(fused.topo().len_solids(), 1);
        assert!((volume(&fused, &t) - 24.0).abs() < 1e-9);
        // Boxes that meet face to face are not proved apart.
        let touching = [
            box_solid([0.0; 3], 2.0, 2.0, 2.0).unwrap(),
            box_solid([2.0, 0.0, 0.0], 2.0, 2.0, 2.0).unwrap(),
        ];
        let refs: Vec<&Body> = touching.iter().collect();
        assert!(fuse_disjoint(&refs, &t).unwrap().is_none());
        assert!(fuse_disjoint(&refs[..1], &t).unwrap().is_none(), "one body");
    }

    /// The suite's `booleans/sequences/separate-islands`: a box hollowed by
    /// a ball, united with a smaller ball inside the hollow, is two solids,
    /// the box keeping its cavity and the small ball apart within it.
    #[test]
    fn a_ball_united_inside_a_hollow_box_leaves_the_cavity_a_void() {
        use ocad_build::prim::sphere_solid;
        let t = Tolerances::spike();
        let side = 10.436472246484787;
        let at = |body: Body, p: [f64; 3]| {
            transformed_body(
                &body,
                &Rigid3::new(nalgebra::Matrix3::identity(), Vector3::from(p)),
            )
        };
        let half = 0.5 * side;
        let hollow = crate::builder::boolean_with_builder(
            BoolOp::Cut,
            &box_solid([0.0; 3], side, side, side).unwrap(),
            &at(sphere_solid(4.07805566793262).unwrap(), [half, half, half]),
            &t,
        )
        .unwrap();
        let ball = at(
            sphere_solid(2.8327081804556293).unwrap(),
            [5.577788463353158, 6.038462847555064, half],
        );
        let united =
            crate::builder::boolean_with_builder(BoolOp::Fuse, &hollow, &ball, &t).unwrap();
        assert_eq!(united.topo().len_solids(), 2);
        let mut total = 0.0;
        let mut cavities = 0;
        for index in 0..2 {
            let solid = SolidId(index);
            let v = ocad_topoalgo::solid_volume(&united, solid, &t).unwrap();
            assert!(v > 0.0, "solid {index} has volume {v}");
            total += v;
            cavities += united.solid(solid).unwrap().voids.len();
        }
        assert_eq!(cavities, 1);
        let want = side.powi(3) - 4.0 / 3.0 * std::f64::consts::PI * 4.07805566793262f64.powi(3)
            + 4.0 / 3.0 * std::f64::consts::PI * 2.8327081804556293f64.powi(3);
        assert!((total - want).abs() < 1e-6 * want, "{total} against {want}");
    }

    /// The suite's `booleans/patterns/holes-in-one-operation` in small: a
    /// plate cut by a grid of rods at once, through their fusion, is the
    /// plate cut by each in turn.
    #[test]
    fn a_plate_cut_by_fused_rods_is_the_plate_cut_by_each() {
        let t = Tolerances::spike();
        let plate = box_solid([0.0; 3], 40.0, 40.0, 5.0).unwrap();
        let rods: Vec<Body> = (0..9)
            .map(|k| rod(6.0 + 12.0 * (k / 3) as f64, 6.0 + 12.0 * (k % 3) as f64))
            .collect();
        let refs: Vec<&Body> = rods.iter().collect();
        let tool = fuse_disjoint(&refs, &t).unwrap().expect("rods apart");
        let at_once = crate::builder::boolean_with_builder(BoolOp::Cut, &plate, &tool, &t).unwrap();
        let mut in_turn = plate.clone();
        for rod in &rods {
            in_turn = crate::builder::boolean_with_builder(BoolOp::Cut, &in_turn, rod, &t).unwrap();
        }
        let want = 40.0 * 40.0 * 5.0 - 9.0 * std::f64::consts::PI * 4.0 * 5.0;
        assert!(
            (volume(&at_once, &t) - want).abs() < 1e-7,
            "{}",
            volume(&at_once, &t)
        );
        assert!(
            (volume(&in_turn, &t) - want).abs() < 1e-7,
            "{}",
            volume(&in_turn, &t)
        );
        assert_eq!(
            at_once.topo().len_faces(),
            in_turn.topo().len_faces(),
            "the same faces either way"
        );
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod torus_seam_tests {
    use super::*;
    use ocad_build::prim::{box_solid, torus_solid};
    use ocad_build::transformed_body;
    use ocad_math::Rigid3;

    /// The suite's `constructions/revolve` torus against a tilted cube: the
    /// cube's faces cut the tube in closed curves that cross the torus's
    /// seam. The common, cut and fuse agree with each other and with the
    /// torus (the common was empty while those sections met their seam
    /// vertex on the far copy of the seam).
    #[test]
    fn images_of_a_vertex_apart_by_their_error_are_one_node() {
        let tau = std::f64::consts::TAU;
        let piece = |ends, uv| UvPiece {
            piece: 0,
            ends,
            uv,
            dir: (1.0, 0.0),
            dir_to: (1.0, 0.0),
            curve: Curve3::Line(ocad_geom::Line3::try_new(Point3::origin(), Vector3::x()).unwrap()),
            range: (0.0, 1.0),
            face_forward: true,
            pcurve_backed: true,
            curvature: 0.0,
        };
        // Half a cell of a grid of a millionth of a turn.
        let edge = 1.5e-6 * tau;
        let pieces = [
            piece((3, 4), ((0.0, edge - 1.0e-9), (1.0, 2.0))),
            piece((4, 3), ((1.0, 2.0), (0.0, edge + 1.0e-9))),
            piece((3, 3), ((tau, edge), (0.0, edge + tau))),
        ];
        let nodes = image_nodes(&pieces, (tau, tau));
        assert_eq!(nodes[0].0, nodes[1].1);
        assert_eq!(nodes[0].1, nodes[1].0);
        assert_ne!(nodes[2].0, nodes[0].0);
        assert_ne!(nodes[2].1, nodes[0].0);
        assert_ne!(nodes[2].0, nodes[2].1);
        let nodes = image_nodes(&pieces, (0.0, 0.0));
        assert_eq!(nodes[2].0, nodes[0].0);
    }

    #[test]
    fn sections_across_a_torus_seam_split_the_torus() {
        let t = Tolerances::spike();
        let torus = transformed_body(
            &torus_solid(5.493746163317891, 1.568872122642143).unwrap(),
            &Rigid3::new(
                nalgebra::Matrix3::identity(),
                Vector3::new(0.0, 0.0, 1.9687037021686375),
            ),
        );
        let x = Vector3::new(0.6515690154686249, 0.744233499422302, -0.1468819812600624);
        let y = Vector3::new(
            1.3877787807814457e-17,
            -0.19362515331812552,
            -0.981075583226151,
        );
        let z = Vector3::new(
            -0.7585893606433239,
            0.6392384518629699,
            -0.12616015051745255,
        );
        let cube = transformed_body(
            &box_solid([0.0; 3], 12.0, 12.0, 12.0).unwrap(),
            &Rigid3::new(
                nalgebra::Matrix3::from_columns(&[x, y, z]),
                Vector3::new(-4.209440382795163, -3.050827731523169, 8.686552051416683),
            ),
        );
        let volume = |op: BoolOp| -> f64 {
            let body = crate::builder::boolean_with_builder(op, &torus, &cube, &t).unwrap();
            (0..body.topo().len_solids())
                .map(|i| ocad_topoalgo::solid_volume(&body, SolidId(i as u32), &t).unwrap())
                .sum()
        };
        let ring =
            2.0 * std::f64::consts::PI.powi(2) * 5.493746163317891 * 1.568872122642143f64.powi(2);
        let (common, cut, fuse) = (
            volume(BoolOp::Common),
            volume(BoolOp::Cut),
            volume(BoolOp::Fuse),
        );
        // The suite samples the common at 118.66 ± 14.9.
        assert!((common - 118.66).abs() < 14.9, "common {common}");
        assert!(
            (common + cut - ring).abs() < 1e-6 * ring,
            "{common} + {cut} against {ring}"
        );
        assert!(
            (fuse - (ring + 1728.0 - common)).abs() < 1e-6 * fuse,
            "fuse {fuse}"
        );
    }
}
