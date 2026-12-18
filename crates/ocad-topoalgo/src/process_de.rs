//! The degenerate-edge phase (tech-selection §27.3, §27.22): a pole
//! edge collapses its whole boundary onto one vertex, so its side is a
//! single 2D curve in face parameters. When another boundary block of
//! the edge's face passes through that vertex, the degenerate edge is
//! split where the two 2D images meet, and the resulting pieces become
//! their own degenerate edge rows carrying the trimmed image.
//!
//! Kernel crate: pure computation (chapter 6, rule 4).

use std::f64::consts::TAU;

use nalgebra::{Point2, Point3, Vector2};
use ocad_brep::Surface;
use ocad_geom::{Circle2, Curve2, Ellipse2, Line2, ParamCurve2};
use ocad_geomalgo::gcc_ana::int_ana2d::{AnaIntersection, Conic};

use crate::engine::SplitEngine;
use crate::ledger::{EdgeCut, EdgeSegment, RowId, RowKind, SegmentId, SplitTable};
use crate::shrink::{CONFUSION, P_CONFUSION};

/// The tolerance of a split degenerate edge row (the reference's
/// fixed split-edge tolerance).
const SPLIT_EDGE_TOL: f64 = CONFUSION;
/// The sample count of the generic 2D solver and the trim checks.
const SAMPLES: usize = 64;

/// The phase body: every source edge carrying the degenerate marker is
/// visited once; its marker names the face the edge collapses on, or
/// the edge itself when it belongs to no face.
pub(crate) fn run_process_de(engine: &mut SplitEngine) {
    let nb_source = engine.table.nb_source();
    let mut edges: Vec<RowId> = Vec::new();
    for i in 0..nb_source {
        let row = RowId(i as u32);
        if engine.table.row(row).kind == RowKind::Edge && engine.table.row(row).flag.is_some() {
            edges.push(row);
        }
    }
    for edge in edges {
        let Some(marker) = engine.table.row(edge).flag else {
            continue;
        };
        let Some(first) = engine.table.row(edge).sub_rows.first().copied() else {
            continue;
        };
        let vertex = engine.table.resolve_same_surface(first);
        match engine.table.row(marker).kind {
            RowKind::Face => process_face_pole(engine, edge, marker, vertex),
            RowKind::Edge => process_loose_pole(engine, edge, marker, vertex),
            _ => {}
        }
    }
}

/// A pole edge collapsing on a face: collect the face's blocks through
/// the pole vertex, add the 2D intersection parameters as split points
/// of the pole's block, resplit the pool, and rewrite the block edges.
fn process_face_pole(engine: &mut SplitEngine, edge: RowId, face: RowId, vertex: RowId) {
    let found = find_blocks_through(&engine.table, face, vertex);
    if !found.is_empty() {
        let _ = ensure_pole_pcurve(engine, edge, face, vertex);
        let Some(pool_seg) = ensure_pole_segment(engine, edge, face, vertex) else {
            return;
        };
        let Some(pcurve) = engine.table.pcurve_of(edge, face).cloned() else {
            return;
        };
        fill_pole_splits(
            engine,
            face,
            vertex,
            pool_seg,
            &pcurve.curve,
            &pcurve.range,
            &found,
        );
        resplit_pole_pool(&mut engine.table, edge, pool_seg);
    }
    rewrite_pole_edges(&mut engine.table, edge, face);
}

/// A pole edge belonging to no face: its block edge is rewritten to a
/// fresh degenerate edge row carrying the same single vertex.
fn process_loose_pole(engine: &mut SplitEngine, edge: RowId, marker: RowId, vertex: RowId) {
    let range = engine
        .table
        .pcurve_of(edge, marker)
        .map(|p| p.range)
        .or(engine.table.row(edge).edge_range)
        .unwrap_or((0.0, 0.0));
    let _ = ensure_pole_segment_with_range(&mut engine.table, edge, vertex, range);
    let pool = engine.table.segments_of(edge).to_vec();
    let Some(&first) = pool.first() else {
        return;
    };
    let new_edge =
        engine
            .table
            .push_degenerate_split_edge(marker, vertex, vertex, range, SPLIT_EDGE_TOL);
    engine.table.segment_mut(first).edge = Some(new_edge);
}

/// The blocks of the face's three books with an endpoint at `vertex`
/// (the books in interior, boundary, section order).
fn find_blocks_through(table: &SplitTable, face: RowId, vertex: RowId) -> Vec<SegmentId> {
    let Some(sides) = table.sides_of(face) else {
        return Vec::new();
    };
    let mut found: Vec<SegmentId> = Vec::new();
    for &sid in sides
        .blocks_in
        .iter()
        .chain(sides.blocks_on.iter())
        .chain(sides.blocks_sc.iter())
    {
        if found.contains(&sid) {
            continue;
        }
        let (v1, v2) = table.segment(sid).indices();
        if table.resolve_same_surface(v1) == vertex || table.resolve_same_surface(v2) == vertex {
            found.push(sid);
        }
    }
    found
}

/// The 2D image of a pole edge on its face: a latitude line in the
/// face's angular parameter, spanning one full turn. A sphere pole sits
/// at `v = ±π/2`; a cone apex sits at `v = 0`. Carriers without a pole
/// parametrization answer `None`.
fn pole_image(surface: &Surface, point: Point3<f64>) -> Option<(Curve2, (f64, f64))> {
    let v = match surface {
        Surface::Sphere(s) => {
            let d = point - s.center();
            let radial = d - d.dot(&s.z_dir()) * s.z_dir();
            ocad_math::deterministic::atan2(d.dot(&s.z_dir()), radial.norm())
        }
        Surface::Cone(c) => {
            let d = point - c.apex();
            d.dot(&c.axis())
        }
        Surface::Revolution(s) => {
            let v_domain = s.v_domain();
            // At an axis point the (radius, height) residual is minimized
            // at the basis parameter whose own point collapses there.
            let d = point - s.origin;
            let axial = d.dot(&s.dir);
            let residual = |v: f64| -> f64 {
                let Ok(b) = s.basis.point(v) else {
                    return f64::INFINITY;
                };
                let rel = b - s.origin;
                let bz = rel.dot(&s.dir);
                let br = (rel - bz * s.dir).norm();
                br * br + (bz - axial) * (bz - axial)
            };
            let mut lo = v_domain.0;
            let mut hi = v_domain.1;
            if !(lo.is_finite() && hi.is_finite() && hi > lo) {
                return None;
            }
            for _ in 0..80 {
                let m1 = lo + (hi - lo) / 3.0;
                let m2 = hi - (hi - lo) / 3.0;
                if residual(m1) < residual(m2) {
                    hi = m2;
                } else {
                    lo = m1;
                }
            }
            0.5 * (lo + hi)
        }
        _ => return None,
    };
    let line = Line2::try_new(Point2::new(0.0, v), Vector2::new(1.0, 0.0)).ok()?;
    Some((Curve2::Line(line), (0.0, TAU)))
}

/// Ensures the pole edge carries its 2D image on the face, deriving and
/// attaching it when absent. Answers the image.
fn ensure_pole_pcurve(
    engine: &mut SplitEngine,
    edge: RowId,
    face: RowId,
    vertex: RowId,
) -> Option<(Curve2, (f64, f64))> {
    if let Some(p) = engine.table.pcurve_of(edge, face) {
        return Some((p.curve.clone(), p.range));
    }
    let surface = face_carrier(engine, face)?;
    let point = engine.table.vertex_point(vertex);
    let (curve, range) = pole_image(&surface, point)?;
    engine
        .table
        .attach_pcurve(edge, face, curve.clone(), 0.0, range);
    Some((curve, range))
}

/// Lazily creates the pole edge's single block spanning `range` when the
/// pool is empty; answers the first pooled segment.
fn ensure_pole_segment(
    engine: &mut SplitEngine,
    edge: RowId,
    face: RowId,
    vertex: RowId,
) -> Option<SegmentId> {
    let range = engine
        .table
        .pcurve_of(edge, face)
        .map(|p| p.range)
        .unwrap_or((0.0, 0.0));
    ensure_pole_segment_with_range(&mut engine.table, edge, vertex, range)
}

/// The same lazy block creation with an explicit parameter range.
fn ensure_pole_segment_with_range(
    table: &mut SplitTable,
    edge: RowId,
    vertex: RowId,
    range: (f64, f64),
) -> Option<SegmentId> {
    if let Some(&sid) = table.segments_of(edge).first() {
        return Some(sid);
    }
    let seg = EdgeSegment::new(
        Some(edge),
        edge,
        EdgeCut {
            vertex,
            parameter: range.0,
        },
        EdgeCut {
            vertex,
            parameter: range.1,
        },
    );
    let sid = table.extend_segments(vec![seg])[0];
    table.pool_append(edge, sid);
    Some(sid)
}

/// The carrier of a face row.
fn face_carrier(engine: &SplitEngine, face: RowId) -> Option<Surface> {
    let row = engine.table.row(face);
    let body = engine.bodies.get(row.operand as usize)?;
    body.face(ocad_topo::FaceId(row.source))
        .ok()
        .map(|g| g.surface.clone())
}

/// The parametric resolutions of the carrier for a real tolerance
/// `tol`: the parameter step matching `tol` along each axis.
fn surface_resolutions(surface: &Surface, tol: f64) -> (f64, f64) {
    let arc_res = |radius: f64| {
        if radius > CONFUSION {
            let ratio = tol / (2.0 * radius);
            if ratio <= 1.0 {
                2.0 * ratio.asin()
            } else {
                TAU
            }
        } else {
            0.0
        }
    };
    match surface {
        Surface::Plane(_) => (tol, tol),
        Surface::Cylinder(c) => (arc_res(c.radius()), tol),
        Surface::Sphere(s) => {
            let r = arc_res(s.radius());
            (r, r)
        }
        Surface::Torus(t) => (
            arc_res(t.major_radius() + t.minor_radius()),
            arc_res(t.minor_radius()),
        ),
        Surface::Cone(_) => (tol * 0.01, tol),
        Surface::Extrusion(s) => {
            let u = match &s.basis {
                ocad_brep::Curve3::Circle(c) => {
                    let ratio = tol / (2.0 * c.radius());
                    if ratio <= 1.0 {
                        2.0 * ratio.asin()
                    } else {
                        TAU
                    }
                }
                _ => tol * 0.01,
            };
            (u, tol)
        }
        _ => (tol * 0.01, tol * 0.01),
    }
}

/// Adds the split points of every block through the pole vertex onto the
/// pole's block: the 2D intersections of the pole image with the block's
/// image, or the projection of the block's endpoint at the pole vertex
/// when the images do not meet.
fn fill_pole_splits(
    engine: &mut SplitEngine,
    face: RowId,
    vertex: RowId,
    pool_seg: SegmentId,
    pole_curve: &Curve2,
    pole_range: &(f64, f64),
    found: &[SegmentId],
) {
    let Some(surface) = face_carrier(engine, face) else {
        return;
    };
    let tol_v = engine.table.tolerance_of(vertex);
    let (u_res, v_res) = surface_resolutions(&surface, tol_v);
    let tol_int = P_CONFUSION.max(u_res).max(v_res);
    let ends = (
        curve_point(pole_curve, pole_range.0),
        curve_point(pole_curve, pole_range.1),
    );
    let u_axis = match ends {
        (Some(a), Some(b)) => (a.y - b.y).abs() < P_CONFUSION,
        _ => true,
    };
    let tol_cmp = P_CONFUSION.max(if u_axis { u_res } else { v_res });
    let Some(line) = pole_line(pole_curve) else {
        return;
    };
    let line_range = (
        pole_range.0.min(pole_range.1),
        pole_range.0.max(pole_range.1),
    );
    for &sid in found {
        let pseg = engine.table.segment(sid).clone();
        let Some(pedge) = pseg.edge else {
            continue;
        };
        let Some(ppc) = engine.table.pcurve_of(pedge, face).cloned() else {
            continue;
        };
        let trim = match &ppc.curve {
            Curve2::Line(_) => None,
            _ => Some(ppc.range),
        };
        let params = intersect_line_curve(&line, line_range, &ppc.curve, trim, tol_int);
        if !params.is_empty() {
            for t in params {
                add_split_point(&mut engine.table, pool_seg, vertex, t, tol_cmp);
            }
        } else {
            let at_vertex = if engine.table.resolve_same_surface(pseg.first.vertex) == vertex
                && engine.table.resolve_same_surface(pseg.last.vertex) != vertex
            {
                Some(pseg.first.parameter)
            } else if engine.table.resolve_same_surface(pseg.last.vertex) == vertex {
                Some(pseg.last.parameter)
            } else {
                None
            };
            let Some(t_pb) = at_vertex else {
                continue;
            };
            let Some(p2d) = curve_point(&ppc.curve, t_pb) else {
                continue;
            };
            if let Some(t) = project_point_on_line(&line, line_range, p2d) {
                add_split_point(&mut engine.table, pool_seg, vertex, t, tol_cmp);
            }
        }
    }
}

/// Records one split point on the pole's block when it sits strictly
/// inside the block range and is not already present within `tol`.
fn add_split_point(
    table: &mut SplitTable,
    sid: SegmentId,
    vertex: RowId,
    parameter: f64,
    tol: f64,
) -> bool {
    let seg = table.segment(sid);
    let (t1, t2) = seg.range();
    if parameter - t1 < tol || t2 - parameter < tol {
        return false;
    }
    if seg.contains_parameter(vertex, parameter, tol) {
        return false;
    }
    table
        .segment_mut(sid)
        .append_bypass_cut(EdgeCut { vertex, parameter });
    true
}

/// The pole image as a 2D line, when it is one.
fn pole_line(curve: &Curve2) -> Option<Line2> {
    match curve {
        Curve2::Line(line) => Some(line.clone()),
        _ => None,
    }
}

/// The point of a 2D curve at `t`, evaluated fallibly.
fn curve_point(curve: &Curve2, t: f64) -> Option<Point2<f64>> {
    curve.value(t).ok()
}

/// Splits the pole block at its collected cuts and replaces the pool.
fn resplit_pole_pool(table: &mut SplitTable, edge: RowId, sid: SegmentId) {
    if !table.segment(sid).is_to_update() {
        return;
    }
    let mut scratch: Vec<EdgeSegment> = Vec::new();
    let _ = table.segment_mut(sid).update(&mut scratch, true);
    let ids = table.extend_segments(scratch);
    table.pool_replace(edge, ids);
}

/// Rewrites every sub-block of the pole edge: a block with a new
/// endpoint or a split pool becomes its own degenerate edge row carrying
/// the trimmed face image; a lone block with both endpoints original is
/// released.
fn rewrite_pole_edges(table: &mut SplitTable, edge: RowId, face: RowId) {
    let range = table
        .pcurve_of(edge, face)
        .map(|p| p.range)
        .or(table.row(edge).edge_range)
        .unwrap_or((0.0, 0.0));
    let vertex = match table.row(edge).sub_rows.first().copied() {
        Some(v) => table.resolve_same_surface(v),
        None => return,
    };
    if table.segments_of(edge).is_empty() {
        let _ = ensure_pole_segment_with_range(table, edge, vertex, range);
    }
    let pool = table.segments_of(edge).to_vec();
    let nb_pb = pool.len();
    let pole_pc = table.pcurve_of(edge, face).cloned();
    for sid in pool {
        let seg = table.segment(sid).clone();
        let (v1, v2) = seg.indices();
        let n_v1 = table.resolve_same_surface(v1);
        let n_v2 = table.resolve_same_surface(v2);
        if table.is_new_row(n_v1) || nb_pb > 1 {
            let seg_range = seg.range();
            let trimmed = (seg_range.0.min(seg_range.1), seg_range.0.max(seg_range.1));
            let new_edge =
                table.push_degenerate_split_edge(face, n_v1, n_v2, trimmed, SPLIT_EDGE_TOL);
            if let Some(pc) = &pole_pc {
                table.attach_pcurve(new_edge, face, pc.curve.clone(), pc.tolerance, trimmed);
            }
            table.segment_mut(sid).edge = Some(new_edge);
        } else {
            table.clear_edge_pool(edge);
            break;
        }
    }
}

// ---------------------------------------------------------------------------
// 2D intersection between the pole line and another image
// ---------------------------------------------------------------------------

/// The parameters on the pole line where the other image meets it
/// (within `tol`). A 2D line image is taken untrimmed, like the
/// reference's direct line adaptor; every other image is trimmed to its
/// own range.
fn intersect_line_curve(
    line: &Line2,
    line_range: (f64, f64),
    curve: &Curve2,
    trim: Option<(f64, f64)>,
    tol: f64,
) -> Vec<f64> {
    match curve {
        Curve2::Line(other) => {
            let mut solver = AnaIntersection::new();
            solver.perform_lin_lin(line, other);
            collect_params(&solver, line_range, tol)
        }
        Curve2::Circle(circle) => {
            let mut solver = AnaIntersection::new();
            solver.perform_lin_circ(line, circle);
            let pts: Vec<(f64, Point2<f64>)> = solver_points(&solver)
                .into_iter()
                .filter(|p| {
                    trim.is_none_or(|range| {
                        let angle = inverse_circle(circle, p.1);
                        periodic_in_range(angle, range, tol)
                    })
                })
                .collect();
            filter_line_params(line, line_range, &pts, tol)
        }
        Curve2::Ellipse(ellipse) => {
            let mut solver = AnaIntersection::new();
            solver.perform_lin_conic(line, &Conic::from_ellipse(ellipse));
            let pts: Vec<(f64, Point2<f64>)> = solver_points(&solver)
                .into_iter()
                .filter(|p| {
                    trim.is_none_or(|range| {
                        let angle = inverse_ellipse(ellipse, p.1);
                        periodic_in_range(angle, range, tol)
                    })
                })
                .collect();
            filter_line_params(line, line_range, &pts, tol)
        }
        Curve2::Parabola(parabola) => {
            let mut solver = AnaIntersection::new();
            solver.perform_lin_conic(line, &Conic::from_parabola(parabola));
            collect_params(&solver, line_range, tol)
        }
        Curve2::Hyperbola(hyperbola) => {
            let mut solver = AnaIntersection::new();
            solver.perform_lin_conic(line, &Conic::from_hyperbola(hyperbola));
            collect_params(&solver, line_range, tol)
        }
        Curve2::Spline(_) | Curve2::Trimmed(_) | Curve2::Offset(_) => {
            let range = trim.unwrap_or_else(|| curve.domain());
            solve_line_curve_generic(line, line_range, curve, range, tol)
        }
    }
}

/// The solver's solved points as `(parameter on the pole line, point)`.
fn solver_points(solver: &AnaIntersection) -> Vec<(f64, Point2<f64>)> {
    (0..solver.nb_points())
        .map(|i| {
            let p = solver.point(i);
            (p.param, p.point)
        })
        .collect()
}

/// The raw solver parameters, filtered to the pole line window.
fn collect_params(solver: &AnaIntersection, line_range: (f64, f64), tol: f64) -> Vec<f64> {
    let pts = solver_points(solver);
    filter_line_params_raw(line_range, &pts, tol)
}

fn filter_line_params(
    line: &Line2,
    line_range: (f64, f64),
    pts: &[(f64, Point2<f64>)],
    tol: f64,
) -> Vec<f64> {
    let kept: Vec<(f64, Point2<f64>)> = pts
        .iter()
        .filter(|(_, p)| {
            let along = (p - line.origin()).dot(&line.derivative());
            let foot = line.point(along);
            (foot - p).norm() <= tol
        })
        .copied()
        .collect();
    filter_line_params_raw(line_range, &kept, tol)
}

fn filter_line_params_raw(
    line_range: (f64, f64),
    pts: &[(f64, Point2<f64>)],
    tol: f64,
) -> Vec<f64> {
    let lo = line_range.0 - tol;
    let hi = line_range.1 + tol;
    let mut out: Vec<f64> = Vec::new();
    for &(param, _) in pts {
        if param < lo || param > hi {
            continue;
        }
        if out.iter().any(|&t| (t - param).abs() <= tol) {
            continue;
        }
        out.push(param);
    }
    out
}

/// The inverse parameter of a 2D point on a circle (angle in `[0, 2π)`).
fn inverse_circle(circle: &Circle2, p: Point2<f64>) -> f64 {
    let d = p - circle.center();
    ocad_math::deterministic::atan2(d.dot(&circle.y_dir()), d.dot(&circle.x_dir())).rem_euclid(TAU)
}

/// The inverse parameter of a 2D point on an ellipse.
fn inverse_ellipse(ellipse: &Ellipse2, p: Point2<f64>) -> f64 {
    let d = p - ellipse.center();
    ocad_math::deterministic::atan2(
        d.dot(&ellipse.y_dir()) / ellipse.minor_radius(),
        d.dot(&ellipse.x_dir()) / ellipse.major_radius(),
    )
    .rem_euclid(TAU)
}

/// Whether an angle modulo one turn lies in `range` (expanded by `tol`).
fn periodic_in_range(angle: f64, range: (f64, f64), tol: f64) -> bool {
    let lo = range.0.min(range.1);
    let hi = range.0.max(range.1);
    let k0 = ((lo - angle) / TAU).floor();
    for k in [k0 - 1.0, k0, k0 + 1.0, k0 + 2.0] {
        let a = angle + k * TAU;
        if a >= lo - tol && a <= hi + tol {
            return true;
        }
    }
    false
}

/// Closest point parameter of `p` on the line segment `[range]`.
fn project_point_on_line(line: &Line2, range: (f64, f64), p: Point2<f64>) -> Option<f64> {
    let along = (p - line.origin()).dot(&line.derivative());
    Some(along.clamp(range.0, range.1))
}

/// Generic line/image intersection for fitted images: roots of the
/// signed distance to the line and tangent minima within `tol`, over the
/// image range.
fn solve_line_curve_generic(
    line: &Line2,
    line_range: (f64, f64),
    curve: &Curve2,
    range: (f64, f64),
    tol: f64,
) -> Vec<f64> {
    let lo = range.0.min(range.1);
    let hi = range.0.max(range.1);
    if !(lo.is_finite() && hi.is_finite()) || hi <= lo {
        return Vec::new();
    }
    let dir = line.derivative();
    let normal = Vector2::new(-dir.y, dir.x);
    let origin = line.origin();
    let signed = |t: f64| -> Option<(f64, Point2<f64>)> {
        let p = curve.value(t).ok()?;
        Some(((p - origin).dot(&normal), p))
    };
    let mut out: Vec<f64> = Vec::new();
    let mut push = |p: Point2<f64>| {
        let along = (p - origin).dot(&dir);
        if along < line_range.0 - tol || along > line_range.1 + tol {
            return;
        }
        if out.iter().any(|&u| (u - along).abs() <= tol) {
            return;
        }
        out.push(along);
    };
    let mut prev: Option<(f64, f64, Point2<f64>)> = None;
    for step in 0..=SAMPLES {
        let t = lo + (hi - lo) * step as f64 / SAMPLES as f64;
        let Some((s, p)) = signed(t) else {
            return Vec::new();
        };
        if let Some((t0, s0, _)) = prev {
            if s0 == 0.0 {
                push(prev.map(|x| x.2).unwrap_or(p));
            } else if (s0 < 0.0) != (s < 0.0) {
                let root = refine_sign_change(&signed, t0, t);
                if let Some((_rt, rp)) = root {
                    push(rp);
                }
            } else if s0.abs() <= tol && s.abs() <= tol {
                // A tangency bracket: refine the local minimum of |s|.
                if let Some((_rt, rp)) = refine_minimum(&signed, t0, t) {
                    if (rp - origin).dot(&normal).abs() <= tol {
                        push(rp);
                    }
                }
            }
        }
        prev = Some((t, s, p));
    }
    out
}

/// Bisection/Newton root of the signed distance inside a sign-change
/// bracket.
fn refine_sign_change(
    signed: &dyn Fn(f64) -> Option<(f64, Point2<f64>)>,
    mut a: f64,
    mut b: f64,
) -> Option<(f64, Point2<f64>)> {
    let (mut sa, _) = signed(a)?;
    for _ in 0..80 {
        let m = 0.5 * (a + b);
        let (sm, pm) = signed(m)?;
        if sm.abs() <= 1.0e-15 || (b - a).abs() <= 1.0e-15 {
            return Some((m, pm));
        }
        if (sa < 0.0) != (sm < 0.0) {
            b = m;
        } else {
            a = m;
            sa = sm;
        }
    }
    let m = 0.5 * (a + b);
    Some((m, signed(m)?.1))
}

/// Golden-section minimum of the squared signed distance on a bracket.
fn refine_minimum(
    signed: &dyn Fn(f64) -> Option<(f64, Point2<f64>)>,
    mut a: f64,
    mut b: f64,
) -> Option<(f64, Point2<f64>)> {
    let ratio = 0.618_033_988_749_894_9;
    let f = |t: f64| -> Option<f64> { Some(signed(t)?.0.abs()) };
    let mut c = b - ratio * (b - a);
    let mut d = a + ratio * (b - a);
    let mut fc = f(c)?;
    let mut fd = f(d)?;
    for _ in 0..80 {
        if fc < fd {
            b = d;
            d = c;
            fd = fc;
            c = b - ratio * (b - a);
            fc = f(c)?;
        } else {
            a = c;
            c = d;
            fc = fd;
            d = a + ratio * (b - a);
            fd = f(d)?;
        }
    }
    let t = 0.5 * (a + b);
    Some((t, signed(t)?.1))
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use nalgebra::{Point3, Vector3};
    use ocad_brep::Curve3;
    use ocad_build::prim;
    use ocad_geom::{Line3, Sphere};
    use ocad_topo::{EdgeId, FaceId, VertexId};

    use crate::engine::{Phase, SplitEngine};
    use crate::ledger::{EdgeCut, EdgeSegment, SplitTolerance};

    const VERTEX_TOL: f64 = 1.0e-7;

    fn sphere_surface() -> Surface {
        Surface::Sphere(
            Sphere::try_new(
                Point3::origin(),
                Vector3::new(1.0, 0.0, 0.0),
                Vector3::new(0.0, 1.0, 0.0),
                Vector3::new(0.0, 0.0, 1.0),
                1.0,
            )
            .unwrap(),
        )
    }

    #[test]
    fn sphere_pole_image_is_the_latitude_line() {
        let surface = sphere_surface();
        let north = Point3::new(0.0, 0.0, 1.0);
        let (curve, range) = pole_image(&surface, north).unwrap();
        let Curve2::Line(line) = &curve else {
            panic!("expected a line image");
        };
        assert!((line.origin().x).abs() < 1.0e-12);
        assert!((line.origin().y - std::f64::consts::FRAC_PI_2).abs() < 1.0e-12);
        assert!((line.derivative().x - 1.0).abs() < 1.0e-12);
        assert_eq!(range, (0.0, TAU));
        for t in [0.0, 1.0, 2.5, 5.0] {
            let uv = curve.value(t).unwrap();
            let p = surface.point(uv.x, uv.y).unwrap();
            assert!((p - north).norm() < 1.0e-12, "t={t}: {p:?}");
        }
        let south = Point3::new(0.0, 0.0, -1.0);
        let (curve, _) = pole_image(&surface, south).unwrap();
        let uv = curve.value(1.0).unwrap();
        let p = surface.point(uv.x, uv.y).unwrap();
        assert!((p - south).norm() < 1.0e-12);
    }

    #[test]
    fn cone_apex_image_is_the_apex_line() {
        let cone = Surface::Cone(
            ocad_geom::Cone::try_new(
                Point3::origin(),
                Vector3::new(0.0, 0.0, 1.0),
                Vector3::new(1.0, 0.0, 0.0),
                Vector3::new(0.0, 1.0, 0.0),
                std::f64::consts::FRAC_PI_4,
            )
            .unwrap(),
        );
        let apex = Point3::origin();
        let (curve, range) = pole_image(&cone, apex).unwrap();
        let Curve2::Line(line) = &curve else {
            panic!("expected a line image");
        };
        assert!(line.origin().y.abs() < 1.0e-12);
        assert_eq!(range, (0.0, TAU));
        for t in [0.0, 2.0, 4.0] {
            let uv = curve.value(t).unwrap();
            let p = cone.point(uv.x, uv.y).unwrap();
            assert!((p - apex).norm() < 1.0e-12, "t={t}: {p:?}");
        }
    }

    /// A sphere beside a distant box, with a synthetic passing block on
    /// the sphere face whose 2D image crosses the north pole line at the
    /// interior parameter π/2.
    fn crossing_scenario(
        passing_curve: Curve2,
        passing_range: (f64, f64),
    ) -> (SplitEngine, RowId, RowId, RowId, SegmentId) {
        let sphere = prim::sphere_solid(1.0).unwrap();
        let far_box = prim::box_solid([5.0, 0.0, 0.0], 0.2, 0.2, 0.2).unwrap();
        let mut engine = SplitEngine::load(
            &sphere,
            &far_box,
            SplitTolerance {
                vertex: VERTEX_TOL,
                fuzzy: 0.0,
            },
        )
        .unwrap();
        let face = engine.table.face_row(0, FaceId(0));
        let north = engine.table.vertex_row(0, VertexId(0));
        let pole = engine.table.edge_row(0, EdgeId(0));
        let other = engine
            .table
            .push_vertex(Point3::new(5.0, 0.0, 1.0), VERTEX_TOL);
        let passing_edge = engine
            .table
            .push_split_edge(
                Curve3::Line(
                    Line3::try_new(Point3::origin(), Vector3::new(1.0, 0.0, 0.0)).unwrap(),
                ),
                passing_range,
                north,
                other,
                VERTEX_TOL,
            )
            .unwrap();
        engine
            .table
            .attach_pcurve(passing_edge, face, passing_curve, 0.0, passing_range);
        let sid = engine.table.extend_segments(vec![EdgeSegment::new(
            Some(passing_edge),
            passing_edge,
            EdgeCut {
                vertex: north,
                parameter: passing_range.0,
            },
            EdgeCut {
                vertex: other,
                parameter: passing_range.1,
            },
        )])[0];
        engine.table.sides_mut(face).blocks_on.insert(sid);
        (engine, face, north, pole, sid)
    }

    #[test]
    fn crossing_image_splits_the_pole_edge_into_trimmed_rows() {
        let passing_curve = Curve2::Line(
            Line2::try_new(
                Point2::new(std::f64::consts::FRAC_PI_2, 0.0),
                Vector2::new(0.0, 1.0),
            )
            .unwrap(),
        );
        let (mut engine, face, north, pole, _sid) = crossing_scenario(passing_curve, (0.0, 2.0));
        let before_rows = engine.table.nb_rows();
        let south_pole = engine.table.edge_row(0, EdgeId(2));
        run_process_de(&mut engine);
        let table = &engine.table;
        let pool = table.segments_of(pole);
        assert_eq!(pool.len(), 2, "the pole block splits in two");
        let mut ranges: Vec<(f64, f64)> = Vec::new();
        for &sid in pool {
            let seg = table.segment(sid);
            let edge = seg.edge.unwrap();
            assert!(table.is_new_row(edge));
            assert!(table.row(edge).flag == Some(face));
            assert!(table.edge_curve(edge).is_none());
            let range = table.row(edge).edge_range.unwrap();
            ranges.push(range);
            let pc = table.pcurve_of(edge, face).unwrap();
            assert_eq!(pc.range, range, "the piece image is trimmed to its block");
            for t in [range.0, range.1] {
                let uv = pc.curve.value(t).unwrap();
                let p = sphere_surface().point(uv.x, uv.y).unwrap();
                assert!((p - Point3::new(0.0, 0.0, 1.0)).norm() < 1.0e-12);
            }
        }
        ranges.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
        assert!(
            (ranges[0].0).abs() < 1.0e-12
                && (ranges[0].1 - std::f64::consts::FRAC_PI_2).abs() < 1.0e-12
                && (ranges[1].0 - std::f64::consts::FRAC_PI_2).abs() < 1.0e-12
                && (ranges[1].1 - TAU).abs() < 1.0e-12,
            "{ranges:?}"
        );
        assert!(table.row(north).kind == RowKind::Vertex);
        assert_eq!(table.nb_rows(), before_rows + 2, "one row per piece");
        assert!(
            table.segments_of(south_pole).is_empty(),
            "the untouched south pole releases its block"
        );
    }

    #[test]
    fn non_crossing_image_projects_the_pole_vertex_endpoint() {
        // A horizontal passing image at v=0 ends at the pole vertex with
        // (u, v) = (2.0, 0.0): the projection onto the north pole line
        // v=π/2 lands at u=2.0.
        let passing_curve =
            Curve2::Line(Line2::try_new(Point2::new(2.0, 0.0), Vector2::new(1.0, 0.0)).unwrap());
        let (mut engine, face, _north, pole, _sid) = crossing_scenario(passing_curve, (0.0, 1.0));
        run_process_de(&mut engine);
        let table = &engine.table;
        assert_eq!(table.segments_of(pole).len(), 2);
        let mut ranges: Vec<(f64, f64)> = table
            .segments_of(pole)
            .iter()
            .map(|&sid| {
                let edge = table.segment(sid).edge.unwrap();
                assert!(table.pcurve_of(edge, face).is_some());
                table.row(edge).edge_range.unwrap()
            })
            .collect();
        ranges.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
        assert!((ranges[0].1 - 2.0).abs() < 1.0e-9, "{ranges:?}");
        assert!((ranges[1].0 - 2.0).abs() < 1.0e-9, "{ranges:?}");
    }

    /// A fitted spline image crossing the north pole line at u = π/2.
    #[test]
    fn fitted_spline_image_splits_the_pole_edge() {
        let curve = Curve2::Spline(
            ocad_geom::interpolate::interpolate_curve(
                &[
                    nalgebra::Vector4::new(std::f64::consts::FRAC_PI_2, 0.0, 0.0, 1.0),
                    nalgebra::Vector4::new(std::f64::consts::FRAC_PI_2, 2.0, 0.0, 1.0),
                ],
                (0.0, 2.0),
            )
            .unwrap(),
        );
        let (mut engine, _face, _north, pole, _sid) = crossing_scenario(curve, (0.0, 2.0));
        run_process_de(&mut engine);
        assert_eq!(engine.table.segments_of(pole).len(), 2);
    }

    /// Sphere against an offset cylinder: the pole edges are found
    /// through their vertices by the seam blocks, yet no image crosses
    /// the pole line, so the phase leaves the shape untouched and
    /// releases the pole pools.
    #[test]
    fn offset_cylinder_leaves_the_pole_edges_without_pieces() {
        let sphere = prim::sphere_solid(1.0).unwrap();
        let cyl0 = prim::cylinder_solid(1.0, 2.0).unwrap();
        let cyl = ocad_build::transformed_body(
            &cyl0,
            &ocad_math::Rigid3::new(nalgebra::Matrix3::identity(), Vector3::new(0.3, 0.3, 0.0)),
        );
        let mut engine = SplitEngine::load(
            &sphere,
            &cyl,
            SplitTolerance {
                vertex: VERTEX_TOL,
                fuzzy: 0.0,
            },
        )
        .unwrap();
        engine.stop_after = Some(Phase::MakePcurves);
        let _ = engine.run().unwrap();
        let face = engine.table.face_row(0, FaceId(0));
        let north = engine.table.vertex_row(0, VertexId(0));
        let south = engine.table.vertex_row(0, VertexId(1));
        let north_pole = engine.table.edge_row(0, EdgeId(0));
        let south_pole = engine.table.edge_row(0, EdgeId(2));
        // The seam blocks touch the pole vertices: the pole edges are
        // reached by the phase.
        let found_north = find_blocks_through(&engine.table, face, north);
        let found_south = find_blocks_through(&engine.table, face, south);
        assert!(!found_north.is_empty() && !found_south.is_empty());
        let rows_before = engine.table.nb_rows();
        run_process_de(&mut engine);
        let table = &engine.table;
        assert_eq!(table.nb_rows(), rows_before, "no pieces emitted");
        assert!(table.segments_of(north_pole).is_empty());
        assert!(table.segments_of(south_pole).is_empty());
        assert!(table.pcurve_of(north_pole, face).is_some());
        assert!(table.pcurve_of(south_pole, face).is_some());
    }
}
