//! STEP topology records to B-rep bodies (the WP1.6 bridge): [`solid_body`]
//! builds an oriented [`Body`] from a `MANIFOLD_SOLID_BREP` or
//! `BREP_WITH_VOIDS` record (outer shell plus void shells), while
//! [`shell_body`] and [`shell_model_body`] build sheet bodies from a single
//! shell or a `SHELL_BASED_SURFACE_MODEL` without a solid wrapper. The
//! builder binds the mapped surfaces and curves, orienting each face's
//! loops by its bounds' roles (outer counter-clockwise around the outward
//! normal, holes clockwise) so downstream measurement and classification
//! can sum signed areas directly; oriented-shell wrappers flip the face-use
//! sense of every face in the shell.
//!
//! Edge parameter ranges are projections of the end vertices onto the
//! carried curve (not the curve's natural domain), and `EDGE_CURVE`
//! orientation is resolved into the stored edge direction plus the loop
//! use sense. A vertex off its curve lands its distance on the edge's
//! tolerance (raising the tolerances as needed), and a straight edge
//! displaced off its true position — equal vertex
//! distances, correct direction — is shifted onto its vertices instead.
//!
//! The caller applies placement transforms with
//! [`ocad_build::transformed_body`]; this module reads file coordinates
//! only.

use std::collections::{BTreeMap, BTreeSet};

use nalgebra::{Matrix3, Point2, Point3, Rotation3, Vector2, Vector3, Vector4};
use ocad_brep::{
    Body, Curve3, ExtrusionSurface, OffsetCurve3, OffsetSurface, Pcurve, RevolutionSurface,
    Surface, TrimmedCurve3,
};
use ocad_build::{BodyBuilder, transformed_body};
use ocad_geom::{
    BSplineCurve, Circle2, Circle3, Cone, Curve2, Cylinder, Ellipse2, Hyperbola2, Line3,
    OffsetCurve2, Parabola2, Plane, TrimmedCurve2,
};
use ocad_math::{Rigid3, Tolerances};
use ocad_topo::{EdgeId, EdgeUse, FaceId, FaceUse, Loop, Sense, VertexId};

use crate::geom::{
    BooleanOperator, BoundRecord, CsgPrimitivePlacement, CsgPrimitiveRecord, CsgPrimitiveShape,
    EdgeCurveRecord, FaceRecord, LoopRecord, MappedCurve, MappedFile, MappedPoint, MappedSurface,
    OrientedEdgeRecord, ShellRecord, VertexLoopRecord, VertexPointRecord,
};
use crate::mapping::{MappedItemRecord, MappingTransform};
use crate::source::{BodySource, MappedBody};

/// Loader failures, all typed.
#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum BrepError {
    /// A referenced record is missing.
    #[error("record {0} is missing")]
    Missing(&'static str),
    /// A referenced record exists but its geometry did not map.
    #[error("geometry for {0} did not map")]
    Unmapped(&'static str),
    /// The low-level builder rejected the assembled piece.
    #[error("builder rejected {entity}: {reason}")]
    Rejected {
        /// The entity kind.
        entity: &'static str,
        /// The builder's reason.
        reason: String,
    },
}

/// The world position of one STEP vertex (through its `VERTEX_POINT`).
fn vertex_position(file: &MappedFile, vertex: u64) -> Result<Point3<f64>, BrepError> {
    let vp = vertex_point_record(file, vertex).ok_or(BrepError::Missing("vertex"))?;
    match file.model.point(vp.point) {
        Some(MappedPoint::P3(p)) => Ok(*p),
        _ => Err(BrepError::Unmapped("vertex point")),
    }
}

/// Parameter of the closest point of a B-spline curve to `p`: a coarse
/// deterministic sample bracket followed by golden-section refinement. The
/// projection is what ties an edge's endpoint vertices to its parameter
/// range (the range is not the spline's full knot domain in general).
fn project_onto_spline(curve: &BSplineCurve, p: Point3<f64>) -> f64 {
    let (t0, t1) = curve.domain();
    let span = t1 - t0;
    if !span.is_finite() || span <= 0.0 {
        return t0;
    }
    let distance = |t: f64| {
        curve
            .point(t)
            .map(|q| (q - p).norm_squared())
            .unwrap_or(f64::INFINITY)
    };
    // Sample every knot span: a high-span closed curve can pass close to a
    // vertex inside a narrow span that a uniform global scan misses.
    let mut knots: Vec<f64> = curve
        .knots()
        .iter()
        .copied()
        .filter(|&k| k >= t0 && k <= t1)
        .collect();
    knots.sort_by(f64::total_cmp);
    knots.dedup();
    if knots.first().copied() != Some(t0) {
        knots.insert(0, t0);
    }
    if knots.last().copied() != Some(t1) {
        knots.push(t1);
    }
    const SAMPLES_PER_SPAN: usize = 8;
    let mut samples: Vec<(f64, f64)> = Vec::new();
    for pair in knots.windows(2) {
        let (a, b) = (pair[0], pair[1]);
        if b <= a {
            continue;
        }
        for step in 0..SAMPLES_PER_SPAN {
            let t = a + (b - a) * (step as f64 / SAMPLES_PER_SPAN as f64);
            samples.push((t, distance(t)));
        }
    }
    samples.push((t1, distance(t1)));
    let mut best_index = 0usize;
    let mut best_distance = f64::INFINITY;
    for (index, &(_, d)) in samples.iter().enumerate() {
        if d < best_distance {
            best_distance = d;
            best_index = index;
        }
    }
    let last = samples.len() - 1;
    let near = |index: usize| {
        let (mut lo, mut hi) = (
            samples[index.max(1) - 1].0,
            samples[(index + 1).min(last)].0,
        );
        let phi = (5.0_f64.sqrt() - 1.0) / 2.0;
        let mut c = hi - phi * (hi - lo);
        let mut d = lo + phi * (hi - lo);
        let mut fc = distance(c);
        let mut fd = distance(d);
        for _ in 0..80 {
            if hi - lo <= 1e-15 * span.abs().max(1.0) {
                break;
            }
            if fc < fd {
                hi = d;
                d = c;
                fd = fc;
                c = hi - phi * (hi - lo);
                fc = distance(c);
            } else {
                lo = c;
                c = d;
                fc = fd;
                d = lo + phi * (hi - lo);
                fd = distance(d);
            }
        }
        let middle = (lo + hi) / 2.0;
        let mut best = (middle, distance(middle));
        for t in [t0, t1, lo, hi, samples[index].0] {
            let d = distance(t);
            if d < best.1 {
                best = (t, d);
            }
        }
        best
    };
    let (mut best_t, best) = near(best_index);
    // A closed curve may pass the point on either side of its seam.
    if best_index == 0 || best_index == last {
        let (other, d) = near(last - best_index);
        if d < best {
            best_t = other;
        }
    }
    best_t = best_t.clamp(t0, t1);
    // Polish the stationary point with Newton steps on distance squared:
    // golden-section alone loses digits when the target sits slightly off
    // the curve, and the trim parameter must stay stable across rewrites.
    for _ in 0..12 {
        let (Ok(q), Ok(d1), Ok(d2)) = (
            curve.point(best_t),
            curve.derivative(best_t),
            curve.second_derivative(best_t),
        ) else {
            break;
        };
        let diff = q - p;
        let gradient = diff.dot(&d1);
        let hessian = d1.dot(&d1) + diff.dot(&d2);
        if !(hessian.is_finite() && hessian > 0.0) {
            break;
        }
        let step = (gradient / hessian).clamp(-span.abs(), span.abs());
        let next = (best_t - step).clamp(t0, t1);
        let settled = (next - best_t).abs() <= 1e-15 * span.abs().max(1.0);
        best_t = next;
        if settled {
            break;
        }
    }
    best_t
}

/// One assembled edge: the curve with its vertex-projected range, the two
/// stored edge endpoints (curve-forward order), and the largest endpoint
/// gap left after projection.
struct EdgeAssembly {
    curve: Curve3,
    range: (f64, f64),
    start_vertex: u64,
    end_vertex: u64,
    gap: f64,
}

/// Computes an edge's curve, ascending parameter range, and stored endpoint
/// vertices. `same_sense` says whether the curve's own direction agrees with
/// the edge's topological start-to-end direction, so the curve-forward
/// endpoints swap when it is false.
fn assemble_edge(
    file: &MappedFile,
    ec: &EdgeCurveRecord,
    t: &Tolerances,
) -> Result<EdgeAssembly, BrepError> {
    let (forward_start, forward_end) = if ec.same_sense {
        (ec.start, ec.end)
    } else {
        (ec.end, ec.start)
    };
    let p0 = vertex_position(file, forward_start)?;
    let p1 = vertex_position(file, forward_end)?;
    let (curve, range, start_vertex, end_vertex) = match file.model.curve(ec.curve) {
        Some(MappedCurve::Line(line, magnitude)) => {
            let d = line.derivative();
            let mut t0 = (p0 - line.origin()).dot(&d);
            let mut t1 = (p1 - line.origin()).dot(&d);
            let mut sv = forward_start;
            let mut ev = forward_end;
            if t0 > t1 {
                std::mem::swap(&mut t0, &mut t1);
                std::mem::swap(&mut sv, &mut ev);
            }
            let range = if (t1 - t0).abs() > 1e-12 {
                (t0, t1)
            } else if (p1 - p0).norm() <= t.linear.max(1e-12) {
                (t0, t0)
            } else {
                (t0, t0 + *magnitude)
            };
            (Curve3::Line(line.clone()), range, sv, ev)
        }
        Some(MappedCurve::Circle(circle)) => {
            let angle = |p: &Point3<f64>| {
                let v = p - circle.center();
                ocad_math::deterministic::atan2(v.dot(&circle.y_dir()), v.dot(&circle.x_dir()))
                    .rem_euclid(std::f64::consts::TAU)
            };
            let a0 = angle(&p0);
            let a1 = angle(&p1);
            let same_point = (p1 - p0).norm() <= t.linear.max(1e-12);
            let mut delta = (a1 - a0).rem_euclid(std::f64::consts::TAU);
            if same_point || delta <= 1e-12 {
                delta = std::f64::consts::TAU;
            }
            (
                Curve3::Circle(circle.clone()),
                (a0, a0 + delta),
                forward_start,
                forward_end,
            )
        }
        Some(MappedCurve::Ellipse(ellipse)) => {
            let angle = |p: &Point3<f64>| {
                let v = p - ellipse.center();
                let cos_component = v.dot(&ellipse.x_dir()) / ellipse.major_radius();
                let sin_component = v.dot(&ellipse.y_dir()) / ellipse.minor_radius();
                ocad_math::deterministic::atan2(sin_component, cos_component)
                    .rem_euclid(std::f64::consts::TAU)
            };
            let a0 = angle(&p0);
            let a1 = angle(&p1);
            let same_point = (p1 - p0).norm() <= t.linear.max(1e-12);
            let mut delta = (a1 - a0).rem_euclid(std::f64::consts::TAU);
            if same_point || delta <= 1e-12 {
                delta = std::f64::consts::TAU;
            }
            (
                Curve3::Ellipse(ellipse.clone()),
                (a0, a0 + delta),
                forward_start,
                forward_end,
            )
        }
        Some(MappedCurve::Spline(s)) => {
            let (d0, d1) = s.domain();
            let closed = match (s.point(d0), s.point(d1)) {
                (Ok(a), Ok(b)) => (a - b).norm() <= t.linear.max(1e-9),
                _ => false,
            };
            let same_point = (p1 - p0).norm() <= t.linear.max(1e-9);
            if (ec.start == ec.end || same_point) && closed {
                (
                    Curve3::Spline(s.clone()),
                    (d0, d1),
                    forward_start,
                    forward_end,
                )
            } else {
                let mut t0 = project_onto_spline(s, p0).clamp(d0, d1);
                let mut t1 = project_onto_spline(s, p1).clamp(d0, d1);
                // A closed curve's seam is both its ends: an edge leaves it
                // from the first and reaches it at the last.
                let seam = |p: Point3<f64>| {
                    closed
                        && s.point(d0)
                            .is_ok_and(|q| (q - p).norm() <= t.linear.max(1e-9))
                };
                if seam(p0) {
                    t0 = d0;
                }
                if seam(p1) {
                    t1 = d1;
                }
                let mut sv = forward_start;
                let mut ev = forward_end;
                if t0 > t1 {
                    std::mem::swap(&mut t0, &mut t1);
                    std::mem::swap(&mut sv, &mut ev);
                }
                if (t1 - t0).abs() <= 1e-12 {
                    t0 = d0;
                    t1 = d1;
                }
                (Curve3::Spline(s.clone()), (t0, t1), sv, ev)
            }
        }
        // Unbounded conics: the Y component inverts the parametrization in
        // closed form (a parabola's parameter is its Y offset; sinh is the
        // invertible hyperbola component), so the vertex parameters are
        // exact like the circle/ellipse angles.
        Some(MappedCurve::Parabola(parabola)) => {
            let at = |p: &Point3<f64>| (p - parabola.vertex()).dot(&parabola.y_dir());
            let (t0, t1) = (at(&p0), at(&p1));
            let (t0, t1, sv, ev) = if t0 <= t1 {
                (t0, t1, forward_start, forward_end)
            } else {
                (t1, t0, forward_end, forward_start)
            };
            (Curve3::Parabola(parabola.clone()), (t0, t1), sv, ev)
        }
        Some(MappedCurve::Hyperbola(hyperbola)) => {
            let at = |p: &Point3<f64>| {
                ((p - hyperbola.center()).dot(&hyperbola.y_dir()) / hyperbola.minor_radius())
                    .asinh()
            };
            let (t0, t1) = (at(&p0), at(&p1));
            let (t0, t1, sv, ev) = if t0 <= t1 {
                (t0, t1, forward_start, forward_end)
            } else {
                (t1, t0, forward_end, forward_start)
            };
            (Curve3::Hyperbola(hyperbola.clone()), (t0, t1), sv, ev)
        }
        Some(MappedCurve::Trimmed {
            basis,
            u1,
            u2,
            sense,
        }) => {
            let mut projection = basis.as_ref();
            while let MappedCurve::Trimmed { basis, .. } = projection {
                projection = basis;
            }
            let projection_curve =
                mapped_curve_to_curve3(projection).ok_or(BrepError::Unmapped("edge curve"))?;
            let lo = u1.min(*u2);
            let hi = u1.max(*u2);
            let mut t0 = crate::geom::project_curve3_in_range(&projection_curve, p0, lo, hi)
                .ok_or(BrepError::Unmapped("edge curve"))?;
            let mut t1 = crate::geom::project_curve3_in_range(&projection_curve, p1, lo, hi)
                .ok_or(BrepError::Unmapped("edge curve"))?;
            let mut sv = forward_start;
            let mut ev = forward_end;
            if t0 > t1 {
                std::mem::swap(&mut t0, &mut t1);
                std::mem::swap(&mut sv, &mut ev);
            }
            let basis_curve =
                mapped_curve_to_curve3(basis).ok_or(BrepError::Unmapped("edge curve"))?;
            let curve = Curve3::Trimmed(Box::new(TrimmedCurve3 {
                basis: basis_curve,
                u1: *u1,
                u2: *u2,
                sense: *sense,
            }));
            (curve, (t0, t1), sv, ev)
        }
        Some(mapped @ MappedCurve::Offset { basis, .. }) => {
            let (mut t0, mut t1) = match (
                project_mapped_curve(mapped, p0),
                project_mapped_curve(mapped, p1),
            ) {
                (Some(a), Some(b)) => (a, b),
                _ => return Err(BrepError::Unmapped("edge curve")),
            };
            let mut sv = forward_start;
            let mut ev = forward_end;
            if t0 > t1 {
                std::mem::swap(&mut t0, &mut t1);
                std::mem::swap(&mut sv, &mut ev);
            }
            let same_point = (p1 - p0).norm() <= t.linear.max(1e-12);
            if same_point
                && matches!(
                    basis.as_ref(),
                    MappedCurve::Circle(_) | MappedCurve::Ellipse(_)
                )
            {
                t1 = t0 + std::f64::consts::TAU;
            }
            let curve = mapped_curve_to_curve3(mapped).ok_or(BrepError::Unmapped("edge curve"))?;
            (curve, (t0, t1), sv, ev)
        }
        None => return Err(BrepError::Unmapped("edge curve")),
    };
    let start_point = vertex_position(file, start_vertex)?;
    let end_point = vertex_position(file, end_vertex)?;
    let q0 = curve
        .point(range.0)
        .map_err(|_| BrepError::Unmapped("edge curve"))?;
    let q1 = curve
        .point(range.1)
        .map_err(|_| BrepError::Unmapped("edge curve"))?;
    let start_gap = (q0 - start_point).norm();
    let end_gap = (q1 - end_point).norm();
    let gap = start_gap.max(end_gap);
    // A displaced straight edge: the line sits off its true position but
    // keeps the correct direction (both vertex distances equal, and the
    // parameter span still matches the vertex-to-vertex distance). The
    // reference shifts such a line onto its vertices instead of raising
    // tolerances, so the geometry stays honest.
    let precision = t.linear.max(file.uncertainty_mm.unwrap_or(0.0));
    if let Curve3::Line(line) = &curve {
        let vertex_span = (end_point - start_point).norm();
        let same_displacement = (start_gap - end_gap).abs() <= precision;
        let span_matches = ((range.1 - range.0) - vertex_span).abs() <= precision;
        if gap > precision && same_displacement && span_matches && vertex_span > precision {
            let direction = line.derivative();
            let shifted = Line3::try_new(start_point - direction * range.0, direction)
                .map_err(|_| BrepError::Unmapped("edge curve"))?;
            // The start lands exactly on its vertex; the end only if the
            // vertices really run along the written direction — whatever
            // remains is the gap the tolerance has to cover.
            let residual_gap = (shifted.point(range.1) - end_point).norm();
            return Ok(EdgeAssembly {
                curve: Curve3::Line(shifted),
                range,
                start_vertex,
                end_vertex,
                gap: residual_gap,
            });
        }
    }
    Ok(EdgeAssembly {
        curve,
        range,
        start_vertex,
        end_vertex,
        gap,
    })
}

/// Puts an apex of a torus, written as a loop of one vertex, into the loop
/// that passes through the vertex already. The turn there is the short way
/// from the meridian the loop comes in on to the one it leaves on.
fn join_passed_apices(
    body: &Body,
    surface: &Surface,
    loops: &mut Vec<Loop>,
    outer: &mut Vec<bool>,
) {
    let Surface::Torus(torus) = surface else {
        return;
    };
    let ends = |use_: &EdgeUse| {
        let (a, b) = (
            body.topo().edge_start(use_.edge)?,
            body.topo().edge_end(use_.edge)?,
        );
        Some(if use_.sense.is_forward() {
            (a, b)
        } else {
            (b, a)
        })
    };
    // The angle about the axis at the middle of an edge.
    let turn_of = |use_: &EdgeUse| {
        let geometry = body.edge(use_.edge).ok()?;
        let middle = 0.5 * (geometry.range.0 + geometry.range.1);
        let rel = geometry.curve.point(middle).ok()? - torus.center();
        let (x, y) = (rel.dot(&torus.x_dir()), rel.dot(&torus.y_dir()));
        Some(ocad_math::deterministic::atan2(y, x))
    };
    let mut index = 0;
    while index < loops.len() {
        let apex = match loops[index].uses[..] {
            [use_] if body.edge(use_.edge).is_ok_and(|g| g.degenerated) => {
                body.topo().edge_start(use_.edge).map(|v| (v, use_.edge))
            }
            _ => None,
        };
        let place = apex.and_then(|(vertex, edge)| {
            loops.iter().enumerate().find_map(|(l, loop_)| {
                let n = loop_.uses.len();
                let k = (0..n).find(|&k| {
                    n > 2
                        && ends(&loop_.uses[k]).is_some_and(|(_, end)| end == vertex)
                        && ends(&loop_.uses[(k + 1) % n]).is_some_and(|(start, _)| start == vertex)
                })?;
                let turn = turn_of(&loop_.uses[(k + 1) % n])? - turn_of(&loop_.uses[k])?;
                let short = turn - (turn / std::f64::consts::TAU).round() * std::f64::consts::TAU;
                let sense = Sense::from_bool(short > 0.0);
                (short.abs() > 1.0e-6).then_some((l, k, EdgeUse { edge, sense }))
            })
        });
        let Some((l, k, use_)) = place else {
            index += 1;
            continue;
        };
        loops[l].uses.insert(k + 1, use_);
        loops.remove(index);
        if index < outer.len() {
            outer.remove(index);
        }
    }
}

/// Joins the two apices of a whole spindle-torus sheet, written as loops of
/// one vertex each, into the seam loop that passes them. A lone apex loop does
/// not say which way round its turn runs; beside the seam there is one way
/// that keeps the face on the loop's side. Anything else is left as it is.
fn join_spindle_poles(
    body: &Body,
    surface: &Surface,
    sense: bool,
    loops: &mut Vec<Loop>,
    outer: &mut Vec<bool>,
) {
    let Surface::Torus(torus) = surface else {
        return;
    };
    let apex_of = |loop_: &Loop| match loop_.uses[..] {
        [use_] if body.edge(use_.edge).is_ok_and(|g| g.degenerated) => {
            body.topo().edge_start(use_.edge).map(|v| (v, use_.edge))
        }
        _ => None,
    };
    let apices: Vec<_> = loops.iter().filter_map(apex_of).collect();
    let mut rest = loops.iter().filter(|l| apex_of(l).is_none());
    let (Some(seam), None) = (rest.next(), rest.next()) else {
        return;
    };
    if torus.major_radius() >= torus.minor_radius() || apices.len() != 2 || seam.uses.len() != 2 {
        return;
    }
    let mut uses = Vec::with_capacity(4);
    for use_ in &seam.uses {
        uses.push(*use_);
        let forward = use_.sense.is_forward();
        let end = if forward {
            body.topo().edge_end(use_.edge)
        } else {
            body.topo().edge_start(use_.edge)
        };
        let Some(&(_, pole)) = apices.iter().find(|(v, _)| Some(*v) == end) else {
            return;
        };
        let Ok(geometry) = body.edge(use_.edge) else {
            return;
        };
        let (from, to) = if forward {
            geometry.range
        } else {
            (geometry.range.1, geometry.range.0)
        };
        let v = |t: f64| {
            let point = geometry.curve.point(t).ok()?;
            Some(ocad_topoalgo::surface_to_uv(surface, point).ok()?.1)
        };
        let (Some(a), Some(b)) = (v(to - 0.02 * (to - from)), v(to - 0.01 * (to - from))) else {
            return;
        };
        let turn = std::f64::consts::TAU;
        let rising = (b - a) - ((b - a) / turn).round() * turn > 0.0;
        uses.push(EdgeUse {
            edge: pole,
            sense: Sense::from_bool(rising != sense),
        });
    }
    *loops = vec![Loop { uses }];
    *outer = vec![true];
}

/// Joins the poles of a turned face or a cone, written as loops of one vertex
/// each, into the loops that pass them. The face lies on its loop's left, so
/// the way round a pole follows from the side its edges come to it from.
fn join_passed_poles(
    body: &Body,
    surface: &Surface,
    sense: bool,
    loops: &mut Vec<Loop>,
    outer: &mut Vec<bool>,
) {
    if !matches!(surface, Surface::Revolution(_) | Surface::Cone(_)) {
        return;
    }
    let ends = |use_: &EdgeUse| {
        let topo = body.topo();
        let (start, end) = (topo.edge_start(use_.edge)?, topo.edge_end(use_.edge)?);
        Some(if use_.sense.is_forward() {
            (start, end)
        } else {
            (end, start)
        })
    };
    let rises_to_its_end = |use_: &EdgeUse| {
        let geometry = body.edge(use_.edge).ok()?;
        let (from, to) = if use_.sense.is_forward() {
            geometry.range
        } else {
            (geometry.range.1, geometry.range.0)
        };
        let height = |back: f64| {
            let point = geometry.curve.point(to - back * (to - from)).ok()?;
            Some(ocad_topoalgo::surface_to_uv(surface, point).ok()?.1)
        };
        Some(height(0.01)? > height(0.02)?)
    };
    let is_pole = |use_: &EdgeUse| body.edge(use_.edge).is_ok_and(|g| g.degenerated);
    let mut index = 0;
    while index < loops.len() {
        let pole = match loops[index].uses[..] {
            [use_] if is_pole(&use_) => ends(&use_).map(|(vertex, _)| (vertex, use_.edge)),
            _ => None,
        };
        let place = pole.and_then(|(vertex, edge)| {
            loops.iter().enumerate().find_map(|(l, loop_)| {
                let n = loop_.uses.len();
                let k = (0..n).find(|&k| {
                    let (before, after) = (&loop_.uses[k], &loop_.uses[(k + 1) % n]);
                    n > 1
                        && !is_pole(before)
                        && !is_pole(after)
                        && ends(before).is_some_and(|(_, end)| end == vertex)
                        && ends(after).is_some_and(|(start, _)| start == vertex)
                })?;
                let sense = Sense::from_bool(rises_to_its_end(&loop_.uses[k])? != sense);
                Some((l, k, EdgeUse { edge, sense }))
            })
        });
        let Some((l, k, use_)) = place else {
            index += 1;
            continue;
        };
        loops[l].uses.insert(k + 1, use_);
        loops.remove(index);
        if index < outer.len() {
            outer.remove(index);
        }
    }
}

/// Adds a non-degenerate edge, using strict validation for exact endpoints
/// and the unchecked append (with the measured tolerance) for an endpoint
/// gap: the tolerance carries the gap. `precision` is the tolerance floor
/// derived from the caller's strict tolerance and the file's stated
/// uncertainty.
fn add_edge_with_gap(
    builder: &mut BodyBuilder,
    edge: EdgeAssembly,
    start: VertexId,
    end: VertexId,
    t: &Tolerances,
    precision: f64,
) -> Result<EdgeId, BrepError> {
    let result = if edge.gap <= t.linear && precision <= t.linear {
        builder.add_edge(edge.curve, edge.range, start, end, t)
    } else if edge.gap <= precision && precision > t.linear {
        builder.add_edge_unchecked(edge.curve, edge.range, start, end, precision)
    } else if edge.gap.is_finite() {
        let tolerance = (edge.gap * 1.000001).max(precision);
        builder.add_edge_unchecked(edge.curve, edge.range, start, end, tolerance)
    } else {
        return Err(BrepError::Rejected {
            entity: "edge",
            reason: format!("endpoint gap {:.6e} is not finite", edge.gap),
        });
    };
    result.map_err(|e| BrepError::Rejected {
        entity: "edge",
        reason: e.to_string(),
    })
}

pub(crate) fn mapped_curve_to_curve3(curve: &MappedCurve) -> Option<Curve3> {
    match curve {
        MappedCurve::Line(line, _) => Some(Curve3::Line(line.clone())),
        MappedCurve::Circle(circle) => Some(Curve3::Circle(circle.clone())),
        MappedCurve::Ellipse(ellipse) => Some(Curve3::Ellipse(ellipse.clone())),
        MappedCurve::Parabola(parabola) => Some(Curve3::Parabola(parabola.clone())),
        MappedCurve::Hyperbola(hyperbola) => Some(Curve3::Hyperbola(hyperbola.clone())),
        MappedCurve::Spline(spline) => Some(Curve3::Spline(spline.clone())),
        MappedCurve::Trimmed {
            basis,
            u1,
            u2,
            sense,
        } => Some(Curve3::Trimmed(Box::new(TrimmedCurve3 {
            basis: mapped_curve_to_curve3(basis)?,
            u1: *u1,
            u2: *u2,
            sense: *sense,
        }))),
        MappedCurve::Offset {
            basis,
            distance,
            ref_dir,
            ..
        } => Some(Curve3::Offset(Box::new(OffsetCurve3 {
            basis: mapped_curve_to_curve3(basis)?,
            distance: *distance,
            ref_dir: *ref_dir,
        }))),
    }
}

/// Internal parameter of the closest point of `p` on a mapped curve.
fn project_mapped_curve(curve: &MappedCurve, p: Point3<f64>) -> Option<f64> {
    match curve {
        MappedCurve::Line(line, _) => Some((p - line.origin()).dot(&line.derivative())),
        MappedCurve::Circle(circle) => {
            let v = p - circle.center();
            Some(
                ocad_math::deterministic::atan2(v.dot(&circle.y_dir()), v.dot(&circle.x_dir()))
                    .rem_euclid(std::f64::consts::TAU),
            )
        }
        MappedCurve::Ellipse(ellipse) => {
            ocad_geom::project::curve_closest_point(ellipse, (0.0, std::f64::consts::TAU), p)
                .ok()
                .map(|(t, _)| t)
        }
        // Unbounded conics: closest parameter over a practical window (the
        // parabola parameter is a length, the hyperbolic angle dimensionless
        // with cosh(8) ~ 1.5e3 radii out).
        MappedCurve::Parabola(parabola) => {
            ocad_geom::project::curve_closest_point(parabola, (-1.0e3, 1.0e3), p)
                .ok()
                .map(|(t, _)| t)
        }
        MappedCurve::Hyperbola(hyperbola) => {
            ocad_geom::project::curve_closest_point(hyperbola, (-8.0, 8.0), p)
                .ok()
                .map(|(t, _)| t)
        }
        MappedCurve::Spline(spline) => {
            ocad_geom::project::curve_closest_point(spline, spline.domain(), p)
                .ok()
                .map(|(t, _)| t)
        }
        MappedCurve::Trimmed { basis, u1, u2, .. } => {
            let lo = u1.min(*u2);
            let hi = u1.max(*u2);
            project_mapped_curve(basis, p).map(|t| t.clamp(lo, hi))
        }
        MappedCurve::Offset { basis, .. } => {
            let hint = project_mapped_curve(basis, p);
            let curve = mapped_curve_to_curve3(curve)?;
            crate::geom::project_curve3(&curve, p, hint)
        }
    }
}

/// Parameter-space curves of one STEP edge on `face_surface`, following the
/// edge curve's surface-curve association chain. Multiple pcurves on the same
/// surface (seams) are returned in file order.
fn pcurve_curve(file: &MappedFile, id: u64) -> Option<Curve2> {
    let record = pcurve_record(file, id)?;
    let rep = definitional_representation_record(file, record.representation)?;
    let item = rep.items.first()?;
    file.model.curve2d(*item).cloned()
}

fn pcurves_for_edge(file: &MappedFile, face_surface: u64, edge_curve_id: u64) -> Vec<Curve2> {
    let Some(edge_curve) = edge_curve_record(file, edge_curve_id) else {
        return Vec::new();
    };
    let curve_entity = edge_curve.curve;
    let matches =
        |id: u64| pcurve_record(file, id).is_some_and(|p| p.basis_surface == face_surface);
    let mut out = Vec::new();
    if let Some(surface_curve) = surface_curve_record(file, curve_entity) {
        for &associated in &surface_curve.associated {
            if matches(associated) {
                if let Some(curve) = pcurve_curve(file, associated) {
                    out.push(curve);
                }
            }
        }
    }
    if matches(curve_entity) {
        if let Some(curve) = pcurve_curve(file, curve_entity) {
            out.push(curve);
        }
    }
    out
}

/// Converts one mapped surface into its kernel value, recursing through
/// offset carriers (an offset over any supported basis keeps the offset
/// record; `visited` cuts malformed cycles).
pub(crate) fn kernel_surface(
    file: &MappedFile,
    surface_id: u64,
    visited: &mut Vec<u64>,
) -> Result<Surface, BrepError> {
    let surface = file
        .model
        .surface(surface_id)
        .ok_or(BrepError::Unmapped("face surface"))?;
    match surface {
        MappedSurface::Plane(p) => Ok(Surface::Plane(p.clone())),
        MappedSurface::Cylinder(c) => Ok(Surface::Cylinder(c.clone())),
        MappedSurface::Cone(c) => Ok(Surface::Cone(c.clone())),
        MappedSurface::Sphere(s) => Ok(Surface::Sphere(s.clone())),
        MappedSurface::Torus(s) => Ok(Surface::Torus(s.clone())),
        MappedSurface::Spline(s) => Ok(Surface::Spline(s.clone())),
        MappedSurface::Revolution { basis, axis } => {
            let basis_curve = file
                .model
                .curve(*basis)
                .and_then(mapped_curve_to_curve3)
                .ok_or(BrepError::Unmapped("surface basis curve"))?;
            let surface =
                RevolutionSurface::try_new(basis_curve, axis.origin, axis.dir).map_err(|_| {
                    BrepError::Rejected {
                        entity: "surface",
                        reason: "revolution surface did not validate".into(),
                    }
                })?;
            Ok(Surface::Revolution(surface))
        }
        MappedSurface::Extrusion {
            basis, direction, ..
        } => {
            let basis_curve = file
                .model
                .curve(*basis)
                .and_then(mapped_curve_to_curve3)
                .ok_or(BrepError::Unmapped("surface basis curve"))?;
            let surface = ExtrusionSurface::try_new(basis_curve, *direction).map_err(|_| {
                BrepError::Rejected {
                    entity: "surface",
                    reason: "extrusion surface did not validate".into(),
                }
            })?;
            Ok(Surface::Extrusion(surface))
        }
        MappedSurface::Offset { basis, distance } => {
            if visited.contains(&surface_id) {
                return Err(BrepError::Rejected {
                    entity: "surface",
                    reason: "offset basis cycle".into(),
                });
            }
            visited.push(surface_id);
            let basis_surface = kernel_surface(file, *basis, visited)?;
            visited.pop();
            Ok(Surface::Offset(Box::new(OffsetSurface {
                basis: basis_surface,
                distance: *distance,
            })))
        }
    }
}

fn pcurve_parameter_transform(file: &MappedFile, surface_id: u64) -> (f64, f64, f64, f64) {
    crate::geom::surface_entity_parameter_transform(&file.model, surface_id, &file.units, 8)
}

fn transform_point2(p: Point2<f64>, uf: f64, us: f64, vf: f64, vs: f64) -> Point2<f64> {
    Point2::new(p.x * uf + us, p.y * vf + vs)
}

fn scale_vector2(v: Vector2<f64>, uf: f64, vf: f64) -> Vector2<f64> {
    Vector2::new(v.x * uf, v.y * vf)
}

#[allow(clippy::too_many_arguments)]
fn transform_conic2(
    center: Point2<f64>,
    x_dir: Vector2<f64>,
    y_dir: Vector2<f64>,
    rx: f64,
    ry: f64,
    uf: f64,
    us: f64,
    vf: f64,
    vs: f64,
) -> Option<Curve2> {
    let center = transform_point2(center, uf, us, vf, vs);
    let vx = scale_vector2(x_dir * rx, uf, vf);
    let vy = scale_vector2(y_dir * ry, uf, vf);
    let nx = vx.norm();
    let ny = vy.norm();
    if !nx.is_finite() || !ny.is_finite() || nx <= 1e-14 || ny <= 1e-14 {
        return None;
    }
    let ortho = vx.dot(&vy);
    if ortho.abs() > 1e-9 * nx * ny {
        return None;
    }
    Ellipse2::try_new(center, vx / nx, Some(vy / ny), nx, ny)
        .ok()
        .map(Curve2::Ellipse)
}

/// The poles of a degree-1 span over `(a, b)` walking a linear carrier's
/// window endpoints, mapped by the affine parameter transform.
#[allow(clippy::too_many_arguments)]
fn linear_span_transform(
    p0: Point2<f64>,
    p1: Point2<f64>,
    uf: f64,
    us: f64,
    vf: f64,
    vs: f64,
    a: f64,
    b: f64,
) -> Option<Curve2> {
    let q0 = transform_point2(p0, uf, us, vf, vs);
    let q1 = transform_point2(p1, uf, us, vf, vs);
    let poles = vec![
        Vector4::new(q0.x, q0.y, 0.0, 1.0),
        Vector4::new(q1.x, q1.y, 0.0, 1.0),
    ];
    BSplineCurve::try_new(1, vec![a, a, b, b], poles)
        .ok()
        .map(Curve2::Spline)
}

/// Whether `curve` is a linear carrier: an arc-length line, or the degree-1
/// two-pole segment that stands in for a line whose vector magnitude the
/// carrier could not hold.
fn is_linear_carrier(curve: &Curve2) -> bool {
    match curve {
        Curve2::Line(_) => true,
        Curve2::Spline(spline) => spline.degree() == 1 && spline.controls().len() == 2,
        _ => false,
    }
}

#[cfg(test)]
fn scale_pcurve(curve: &Curve2, uf: f64, vf: f64, range: (f64, f64)) -> Option<Curve2> {
    transform_pcurve(curve, uf, 0.0, vf, 0.0, range)
}

/// The common magnitude of an axis-aligned scaling or reflection. Conic
/// pcurves stay exact under such a map (their frames may mirror, and the
/// parabola's natural parameter scales with the magnitude); an anisotropic
/// map can turn a conic into a different conic parameterization.
fn conic_scale(uf: f64, vf: f64) -> Option<f64> {
    let scale = uf.abs().max(vf.abs());
    if scale <= 1e-12
        || (uf.abs() - vf.abs()).abs() > 1e-12 * scale
        || !uf.is_finite()
        || !vf.is_finite()
    {
        return None;
    }
    Some(uf.abs())
}

/// The parameter scale of a 2D carrier under the axis-aligned map. Only
/// parabolas have a length parameter; a trimmed or offset wrapper inherits
/// its basis's scale.
fn pcurve_parameter_scale(curve: &Curve2, uf: f64, vf: f64) -> Option<f64> {
    match curve {
        Curve2::Parabola(_) => conic_scale(uf, vf),
        Curve2::Trimmed(trimmed) => pcurve_parameter_scale(&trimmed.basis, uf, vf),
        Curve2::Offset(offset) => pcurve_parameter_scale(&offset.basis, uf, vf),
        _ => Some(1.0),
    }
}

pub(crate) fn transform_pcurve(
    curve: &Curve2,
    uf: f64,
    us: f64,
    vf: f64,
    vs: f64,
    range: (f64, f64),
) -> Option<Curve2> {
    let (a, b) = (range.0.min(range.1), range.0.max(range.1));
    if let Some(line) = match curve {
        Curve2::Line(line) => Some(line),
        _ => None,
    } {
        if a.is_finite() && b.is_finite() && b > a {
            let o = line.origin();
            let d = line.derivative();
            let per_param = (Vector2::new(d.x * uf, d.y * vf)).norm();
            if per_param > 1e-14 {
                let p0 = o + d * (a / per_param);
                let p1 = o + d * (b / per_param);
                return linear_span_transform(p0, p1, uf, us, vf, vs, a, b);
            }
            return None;
        }
    }
    if let Curve2::Spline(spline) = curve {
        if spline.degree() == 1
            && spline.controls().len() == 2
            && a.is_finite()
            && b.is_finite()
            && b > a
        {
            let c = spline.controls();
            let p0 = Point2::new(c[0].x, c[0].y);
            let p1 = Point2::new(c[1].x, c[1].y);
            return linear_span_transform(p0, p1, uf, us, vf, vs, a, b);
        }
    }
    if let Curve2::Trimmed(trimmed) = curve {
        let (lo, hi) = (trimmed.u1.min(trimmed.u2), trimmed.u1.max(trimmed.u2));
        if a.is_finite() && b.is_finite() && b > a && hi > lo && is_linear_carrier(&trimmed.basis) {
            let at = |s: f64| -> Option<Point2<f64>> {
                match &trimmed.basis {
                    Curve2::Line(line) => Some(line.point(s)),
                    Curve2::Spline(spline) => {
                        let p = spline.point(s).ok()?;
                        Some(Point2::new(p.x, p.y))
                    }
                    _ => None,
                }
            };
            if let (Some(p0), Some(p1)) = (at(lo), at(hi)) {
                let basis = linear_span_transform(p0, p1, uf, us, vf, vs, a, b)?;
                let map = |s: f64| a + (s - lo) / (hi - lo) * (b - a);
                return Some(Curve2::Trimmed(Box::new(TrimmedCurve2 {
                    basis,
                    u1: map(trimmed.u1),
                    u2: map(trimmed.u2),
                    sense: trimmed.sense,
                })));
            }
            return None;
        }
    }
    if (uf - 1.0).abs() <= 1e-12
        && (vf - 1.0).abs() <= 1e-12
        && us.abs() <= 1e-12
        && vs.abs() <= 1e-12
    {
        return Some(curve.clone());
    }
    match curve {
        Curve2::Line(_) => None,
        Curve2::Circle(circle) => {
            if (uf - vf).abs() <= 1e-12 * uf.abs().max(vf.abs()).max(1.0) {
                let center = transform_point2(circle.center(), uf, us, vf, vs);
                let sign = if uf >= 0.0 { 1.0 } else { -1.0 };
                Circle2::try_new(
                    center,
                    circle.x_dir() * sign,
                    Some(circle.y_dir() * sign),
                    circle.radius() * uf.abs(),
                )
                .ok()
                .map(Curve2::Circle)
            } else {
                transform_conic2(
                    circle.center(),
                    circle.x_dir(),
                    circle.y_dir(),
                    circle.radius(),
                    circle.radius(),
                    uf,
                    us,
                    vf,
                    vs,
                )
            }
        }
        Curve2::Ellipse(ellipse) => {
            if (uf - vf).abs() <= 1e-12 * uf.abs().max(vf.abs()).max(1.0) {
                let center = transform_point2(ellipse.center(), uf, us, vf, vs);
                let sign = if uf >= 0.0 { 1.0 } else { -1.0 };
                Ellipse2::try_new(
                    center,
                    ellipse.x_dir() * sign,
                    Some(ellipse.y_dir() * sign),
                    ellipse.major_radius() * uf.abs(),
                    ellipse.minor_radius() * uf.abs(),
                )
                .ok()
                .map(Curve2::Ellipse)
            } else {
                transform_conic2(
                    ellipse.center(),
                    ellipse.x_dir(),
                    ellipse.y_dir(),
                    ellipse.major_radius(),
                    ellipse.minor_radius(),
                    uf,
                    us,
                    vf,
                    vs,
                )
            }
        }
        Curve2::Spline(spline) => {
            let controls: Vec<Vector4<f64>> = spline
                .controls()
                .iter()
                .map(|c| Vector4::new(c.x * uf + us, c.y * vf + vs, c.z, c.w))
                .collect();
            BSplineCurve::try_new(spline.degree(), spline.knots().to_vec(), controls)
                .ok()
                .map(Curve2::Spline)
        }
        Curve2::Trimmed(trimmed) => {
            let lo = trimmed.u1.min(trimmed.u2);
            let hi = trimmed.u1.max(trimmed.u2);
            let parameter_scale = pcurve_parameter_scale(&trimmed.basis, uf, vf)?;
            let basis = transform_pcurve(&trimmed.basis, uf, us, vf, vs, (lo, hi))?;
            Some(Curve2::Trimmed(Box::new(TrimmedCurve2 {
                basis,
                u1: trimmed.u1 * parameter_scale,
                u2: trimmed.u2 * parameter_scale,
                sense: trimmed.sense,
            })))
        }
        Curve2::Parabola(parabola) if conic_scale(uf, vf).is_some() => {
            let scale = conic_scale(uf, vf)?;
            let direction = |v: Vector2<f64>| Vector2::new(v.x * uf, v.y * vf) / scale;
            Parabola2::try_new_with_y(
                transform_point2(parabola.vertex(), uf, us, vf, vs),
                direction(parabola.x_dir()),
                direction(parabola.y_dir()),
                parabola.focal() * scale,
            )
            .ok()
            .map(Curve2::Parabola)
        }
        Curve2::Hyperbola(hyperbola) if conic_scale(uf, vf).is_some() => {
            let scale = conic_scale(uf, vf)?;
            let direction = |v: Vector2<f64>| Vector2::new(v.x * uf, v.y * vf) / scale;
            Hyperbola2::try_new(
                transform_point2(hyperbola.center(), uf, us, vf, vs),
                direction(hyperbola.x_dir()),
                Some(direction(hyperbola.y_dir())),
                hyperbola.major_radius() * scale,
                hyperbola.minor_radius() * scale,
            )
            .ok()
            .map(Curve2::Hyperbola)
        }
        Curve2::Parabola(_) | Curve2::Hyperbola(_) => None,
        Curve2::Offset(offset) if conic_scale(uf, vf).is_some() => {
            let scale = conic_scale(uf, vf)?;
            let basis = transform_pcurve(&offset.basis, uf, us, vf, vs, range)?;
            let orientation = if uf * vf < 0.0 { -1.0 } else { 1.0 };
            Some(Curve2::Offset(Box::new(OffsetCurve2 {
                basis,
                distance: offset.distance * scale * orientation,
            })))
        }
        Curve2::Offset(_) => None,
    }
}

fn attach_pcurve(
    oriented: &mut BodyBuilder,
    final_face: FaceId,
    edge: EdgeId,
    curve: Curve2,
    range: (f64, f64),
    sense: Option<Sense>,
) -> Result<(), BrepError> {
    oriented
        .add_face_pcurve_with_sense(final_face, edge, curve, range, sense)
        .map_err(|e| BrepError::Rejected {
            entity: "pcurve",
            reason: e.to_string(),
        })
}

#[allow(clippy::too_many_arguments)]
fn attach_face_pcurves(
    file: &MappedFile,
    face_surface: u64,
    built: &Body,
    oriented: &mut BodyBuilder,
    final_face: FaceId,
    final_loops: &[Loop],
    edge_element_of: &BTreeMap<EdgeId, u64>,
) -> Result<(), BrepError> {
    let transform = pcurve_parameter_transform(file, face_surface);
    let mut seen = BTreeSet::new();
    let mut ambiguous = BTreeSet::new();
    for lp in final_loops {
        for use_ in &lp.uses {
            let Some(&element) = edge_element_of.get(&use_.edge) else {
                continue;
            };
            if !seen.insert((element, use_.sense.is_forward())) || ambiguous.contains(&element) {
                continue;
            }
            let Ok(edge_geometry) = built.edge(use_.edge) else {
                continue;
            };
            let range = edge_geometry.range;
            let Some(curves) = pcurves_for_edge(file, face_surface, element)
                .into_iter()
                .map(|curve| {
                    transform_pcurve(
                        &curve,
                        transform.0,
                        transform.1,
                        transform.2,
                        transform.3,
                        range,
                    )
                })
                .collect::<Option<Vec<_>>>()
            else {
                continue;
            };
            match curves.len() {
                0 => {}
                1 => {
                    let Some(curve) = curves.into_iter().next() else {
                        continue;
                    };
                    attach_pcurve(oriented, final_face, use_.edge, curve, range, None)?;
                }
                2 => {
                    if let Some(forward) = select_forward_seam(&curves[0], &curves[1], range) {
                        let pick = if use_.sense.is_forward() {
                            forward - 1
                        } else {
                            2 - forward
                        };
                        let Some(curve) = curves.into_iter().nth(pick) else {
                            continue;
                        };
                        attach_pcurve(
                            oriented,
                            final_face,
                            use_.edge,
                            curve,
                            range,
                            Some(use_.sense),
                        )?;
                    } else {
                        ambiguous.insert(element);
                        for curve in curves {
                            attach_pcurve(oriented, final_face, use_.edge, curve, range, None)?;
                        }
                    }
                }
                _ => {
                    ambiguous.insert(element);
                    for curve in curves {
                        attach_pcurve(oriented, final_face, use_.edge, curve, range, None)?;
                    }
                }
            }
        }
    }
    Ok(())
}

fn seam_line(curve: &Curve2, range: (f64, f64)) -> Option<(Point2<f64>, Vector2<f64>)> {
    match curve {
        Curve2::Line(line) => Some((line.origin(), line.derivative())),
        Curve2::Spline(spline) => {
            let (u0, u1) = spline.domain();
            let a = spline.point(u0).ok()?;
            let b = spline.point(u1).ok()?;
            chord_line(Point2::new(a.x, a.y), Point2::new(b.x, b.y))
        }
        Curve2::Trimmed(trimmed) => {
            let lo = trimmed.u1.min(trimmed.u2);
            let hi = trimmed.u1.max(trimmed.u2);
            chord_line(curve.point(lo), curve.point(hi))
        }
        Curve2::Offset(_) => {
            let lo = range.0.min(range.1);
            let hi = range.0.max(range.1);
            if !lo.is_finite() || !hi.is_finite() {
                return None;
            }
            chord_line(curve.point(lo), curve.point(hi))
        }
        Curve2::Circle(_) | Curve2::Ellipse(_) | Curve2::Parabola(_) | Curve2::Hyperbola(_) => None,
    }
}

fn chord_line(start: Point2<f64>, end: Point2<f64>) -> Option<(Point2<f64>, Vector2<f64>)> {
    let delta = end - start;
    let norm = delta.norm();
    if !norm.is_finite() || norm <= 1e-14 {
        return None;
    }
    Some((start, delta / norm))
}

/// Picks which of two seam pcurves runs on the forward edge side by their
/// direction and location.
fn select_forward_seam(c1: &Curve2, c2: &Curve2, range: (f64, f64)) -> Option<usize> {
    let (p1, dir) = seam_line(c1, range)?;
    let (p2, _) = seam_line(c2, range)?;
    let u_pos = dir.x > 0.0;
    let u_neg = dir.x < 0.0;
    let v_pos = !u_pos && !u_neg && dir.y > 0.0;
    let v_neg = !u_pos && !u_neg && dir.y < 0.0;
    if v_pos {
        Some(if p1.x > p2.x { 1 } else { 2 })
    } else if v_neg {
        Some(if p1.x > p2.x { 2 } else { 1 })
    } else if u_pos {
        Some(if p1.y < p2.y { 1 } else { 2 })
    } else if u_neg {
        Some(if p1.y < p2.y { 2 } else { 1 })
    } else {
        None
    }
}

/// A shell reference resolved through any oriented-shell wrappers.
#[derive(Debug, Clone, Copy)]
struct ResolvedShell {
    id: u64,
    reversed: bool,
}

fn resolve_shell(file: &MappedFile, id: u64) -> Result<ResolvedShell, BrepError> {
    let mut current = id;
    let mut reversed = false;
    let mut seen: Vec<u64> = Vec::new();
    loop {
        if seen.contains(&current) {
            return Err(BrepError::Missing("shell"));
        }
        seen.push(current);
        if shell_record(file, current).is_some() {
            return Ok(ResolvedShell {
                id: current,
                reversed,
            });
        }
        let Some(oriented) = oriented_shell_record(file, current) else {
            return Err(BrepError::Missing("shell"));
        };
        if !oriented.orientation {
            reversed = !reversed;
        }
        current = oriented.element;
    }
}

/// Whether every topology record a shell body needs resolves. Body
/// construction drops a solid or shell model whose records reference missing
/// entities; record-level bounds must skip the same items so they agree with
/// the built bodies.
pub(crate) fn shell_records_resolve(file: &MappedFile, boundary: u64) -> bool {
    let Ok(shell) = resolve_shell(file, boundary) else {
        return false;
    };
    let records = RecordIndex::new(file);
    let Some(shell) = records.shell(shell.id) else {
        return false;
    };
    shell
        .faces
        .iter()
        .all(|face_id| face_records_resolve(file, &records, *face_id))
}

/// Whether every topology record a connected face set needs resolves.
/// Record-level bounds skip face models that body construction drops.
pub(crate) fn face_set_records_resolve(file: &MappedFile, set_id: u64) -> bool {
    let records = RecordIndex::new(file);
    let Some(set) = records.connected_face_set(set_id) else {
        return false;
    };
    set.faces
        .iter()
        .all(|face_id| face_records_resolve(file, &records, *face_id))
}

/// Resolves an `ORIENTED_EDGE` chain (nested oriented edges are legal) to
/// its underlying `EDGE_CURVE` and the combined traversal parity.
fn resolve_oriented_edge<'a>(
    records: &RecordIndex<'a>,
    id: u64,
) -> Option<(&'a EdgeCurveRecord, bool)> {
    let mut current = id;
    let mut forward = true;
    let mut seen = BTreeSet::new();
    loop {
        if !seen.insert(current) {
            return None;
        }
        if let Some(oriented) = records.oriented_edge(current) {
            if !oriented.orientation {
                forward = !forward;
            }
            current = oriented.element;
            continue;
        }
        return records.edge_curve(current).map(|edge| (edge, forward));
    }
}

/// Resolves an `ORIENTED_EDGE` chain against the flat file lists to its
/// underlying `EDGE_CURVE` id.
fn resolve_oriented_edge_id(file: &MappedFile, id: u64) -> Option<u64> {
    let mut current = id;
    let mut seen = BTreeSet::new();
    loop {
        if !seen.insert(current) {
            return None;
        }
        if let Some(oriented) = oriented_edge_record(file, current) {
            current = oriented.element;
            continue;
        }
        return edge_curve_record(file, current)
            .is_some()
            .then_some(current);
    }
}

fn face_records_resolve(file: &MappedFile, records: &RecordIndex<'_>, face_id: u64) -> bool {
    let Some((face, _)) = resolve_face_use(records, face_id) else {
        return false;
    };
    if face.surface == 0 {
        let Some(points) = &face.polygon else {
            return false;
        };
        if points.len() < 3
            || points
                .iter()
                .any(|point| !matches!(file.model.point(*point), Some(MappedPoint::P3(_))))
        {
            return false;
        }
    }
    for bound_id in &face.bounds {
        let Some(bound) = records.bound(*bound_id) else {
            continue;
        };
        if let Some(loop_record) = records.edge_loop(bound.bound) {
            for oe in &loop_record.edges {
                let Some((edge, _)) = resolve_oriented_edge(records, *oe) else {
                    return false;
                };
                for vertex in [edge.start, edge.end] {
                    if !records.vertex_point(vertex).is_some() {
                        return false;
                    }
                }
            }
        } else if let Some(poly_loop) = records.poly_loop(bound.bound) {
            if poly_loop.points.len() < 3
                || poly_loop
                    .points
                    .iter()
                    .any(|point| !matches!(file.model.point(*point), Some(MappedPoint::P3(_))))
            {
                return false;
            }
        } else if let Some(vertex_loop) = records.vertex_loop(bound.bound) {
            if !records.vertex_point(vertex_loop.vertex).is_some() {
                return false;
            }
        } else {
            return false;
        }
    }
    true
}

fn resolve_face_use<'a>(records: &RecordIndex<'a>, id: u64) -> Option<(&'a FaceRecord, bool)> {
    let mut current = id;
    let mut flip = false;
    let mut seen = BTreeSet::new();
    loop {
        if !seen.insert(current) {
            return None;
        }
        if let Some(oriented) = records.oriented_face(current) {
            if !oriented.orientation {
                flip = !flip;
            }
            current = oriented.element;
            continue;
        }
        let face = records.face(current)?;
        return Some((face, flip));
    }
}

/// Id lookup over one flat record list. Parsed records are normally in
/// ascending id order, so binary search over the list suffices; out-of-order
/// lists keep a sorted id-to-position map instead.
#[derive(Debug, Default)]
struct IdLookup {
    sorted: bool,
    positions: BTreeMap<u64, u32>,
}

impl IdLookup {
    fn new<T>(records: &[T], key: impl Fn(&T) -> u64) -> Self {
        if records.windows(2).all(|pair| key(&pair[0]) < key(&pair[1])) {
            return Self {
                sorted: true,
                positions: BTreeMap::new(),
            };
        }
        let mut positions = BTreeMap::new();
        for (index, record) in records.iter().enumerate() {
            positions.insert(key(record), index as u32);
        }
        Self {
            sorted: false,
            positions,
        }
    }
}

fn lookup_record<'a, T>(
    records: &'a [T],
    lookup: &IdLookup,
    id: u64,
    key: impl Fn(&T) -> u64,
) -> Option<&'a T> {
    let index = if lookup.sorted {
        records.binary_search_by_key(&id, key).ok()?
    } else {
        *lookup.positions.get(&id)? as usize
    };
    records.get(index)
}

macro_rules! brep_record_kinds {
    ($(($lookup_fn:ident, $field:ident, $ty:ty)),* $(,)?) => {
        /// Cached record-id lookups shared by all body construction over the
        /// same [`MappedFile`].
        #[derive(Debug, Default)]
        pub(crate) struct BrepIndex {
            $( $field: IdLookup, )*
        }

        impl BrepIndex {
            fn new(file: &MappedFile) -> Self {
                Self {
                    $( $field: IdLookup::new(&file.$field, |record: &$ty| record.id), )*
                }
            }
        }

        $( fn $lookup_fn(file: &MappedFile, id: u64) -> Option<&$ty> {
            lookup_record(&file.$field, &file.brep_index().$field, id, |record: &$ty| record.id)
        } )*
    };
}

brep_record_kinds!(
    (shell_record, shells, crate::geom::ShellRecord),
    (
        oriented_shell_record,
        oriented_shells,
        crate::geom::OrientedShellRecord
    ),
    (solid_record, solids, crate::geom::SolidRecord),
    (
        solid_replica_record,
        solid_replicas,
        crate::geom::SolidReplicaRecord
    ),
    (face_record, faces, crate::geom::FaceRecord),
    (
        oriented_face_record,
        oriented_faces,
        crate::geom::OrientedFaceRecord
    ),
    (bound_record, bounds, crate::geom::BoundRecord),
    (loop_record, loops, crate::geom::LoopRecord),
    (poly_loop_record, poly_loops, crate::geom::PolyLoopRecord),
    (
        vertex_loop_record,
        vertex_loops,
        crate::geom::VertexLoopRecord
    ),
    (
        oriented_edge_record,
        oriented_edges,
        crate::geom::OrientedEdgeRecord
    ),
    (
        vertex_point_record,
        vertex_points,
        crate::geom::VertexPointRecord
    ),
    (edge_curve_record, edge_curves, crate::geom::EdgeCurveRecord),
    (
        connected_face_set_record,
        connected_face_sets,
        crate::geom::ConnectedFaceSetRecord
    ),
    (pcurve_record, pcurves, crate::geom::PcurveRecord),
    (
        definitional_representation_record,
        definitional_representations,
        crate::geom::DefinitionalRepresentationRecord
    ),
    (
        surface_curve_record,
        surface_curves,
        crate::geom::SurfaceCurveRecord
    ),
    (
        composite_curve_record,
        composite_curves,
        crate::geom::CompositeCurveRecord
    ),
    (
        composite_segment_record,
        composite_segments,
        crate::geom::CompositeSegmentRecord
    ),
    (polyline_record, polylines, crate::geom::PolylineRecord),
    (wire_shell_record, wire_shells, crate::geom::WireShellRecord),
    (
        vertex_shell_record,
        vertex_shells,
        crate::geom::VertexShellRecord
    ),
    (
        connected_edge_set_record,
        connected_edge_sets,
        crate::geom::ConnectedEdgeSetRecord
    ),
    (
        curve_bounded_surface_record,
        curve_bounded_surfaces,
        crate::geom::CurveBoundedSurfaceRecord
    ),
    (
        extruded_area_solid_record,
        extruded_area_solids,
        crate::geom::ExtrudedAreaSolidRecord
    ),
    (
        extruded_face_solid_record,
        extruded_face_solids,
        crate::geom::ExtrudedFaceSolidRecord
    ),
    (
        revolved_area_solid_record,
        revolved_area_solids,
        crate::geom::RevolvedAreaSolidRecord
    ),
    (
        revolved_face_solid_record,
        revolved_face_solids,
        crate::geom::RevolvedFaceSolidRecord
    ),
    (
        surface_curve_swept_area_solid_record,
        surface_curve_swept_area_solids,
        crate::geom::SurfaceCurveSweptAreaSolidRecord
    ),
    (
        surface_curve_swept_face_solid_record,
        surface_curve_swept_face_solids,
        crate::geom::SurfaceCurveSweptFaceSolidRecord
    ),
    (
        swept_disk_solid_record,
        swept_disk_solids,
        crate::geom::SweptDiskSolidRecord
    ),
    (
        shell_model_record,
        shell_models,
        crate::geom::ShellModelRecord
    ),
    (
        face_based_surface_model_record,
        face_based_surface_models,
        crate::geom::FaceBasedSurfaceModelRecord
    ),
    (
        geometric_set_record,
        geometric_sets,
        crate::geom::GeometricSetRecord
    ),
    (
        geometric_set_replica_record,
        geometric_set_replicas,
        crate::geom::GeometricSetReplicaRecord
    ),
    (
        tessellated_shape_record,
        tessellated_shapes,
        crate::geom::TessellatedShapeRecord
    ),
    (
        tessellated_face_record,
        tessellated_faces,
        crate::geom::TessellatedFaceRecord
    ),
    (
        edge_based_wireframe_model_record,
        edge_based_wireframe_models,
        crate::geom::EdgeBasedWireframeModelRecord
    ),
    (
        shell_based_wireframe_model_record,
        shell_based_wireframe_models,
        crate::geom::ShellBasedWireframeModelRecord
    ),
    (
        csg_primitive_record,
        csg_primitives,
        crate::geom::CsgPrimitiveRecord
    ),
    (
        boolean_result_record,
        boolean_results,
        crate::geom::BooleanResultRecord
    ),
    (
        surface_patch_record,
        surface_patches,
        crate::geom::SurfacePatchRecord
    ),
    (
        rectangular_composite_surface_record,
        rectangular_composite_surfaces,
        crate::geom::RectangularCompositeSurfaceRecord
    ),
    (
        coordinates_list_record,
        coordinates_lists,
        crate::geom::CoordinatesListRecord
    ),
);

/// Id-keyed views over the flat record lists, so shell assembly and body
/// building stop rescanning them linearly per lookup.
struct RecordIndex<'a> {
    file: &'a MappedFile,
}

impl<'a> RecordIndex<'a> {
    fn new(file: &'a MappedFile) -> Self {
        Self { file }
    }

    fn shell(&self, id: u64) -> Option<&'a ShellRecord> {
        shell_record(self.file, id)
    }

    fn face(&self, id: u64) -> Option<&'a FaceRecord> {
        face_record(self.file, id)
    }

    fn oriented_face(&self, id: u64) -> Option<&'a crate::geom::OrientedFaceRecord> {
        oriented_face_record(self.file, id)
    }

    fn bound(&self, id: u64) -> Option<&'a BoundRecord> {
        bound_record(self.file, id)
    }

    fn edge_loop(&self, id: u64) -> Option<&'a LoopRecord> {
        loop_record(self.file, id)
    }

    fn poly_loop(&self, id: u64) -> Option<&'a crate::geom::PolyLoopRecord> {
        poly_loop_record(self.file, id)
    }

    fn vertex_loop(&self, id: u64) -> Option<&'a VertexLoopRecord> {
        vertex_loop_record(self.file, id)
    }

    fn oriented_edge(&self, id: u64) -> Option<&'a OrientedEdgeRecord> {
        oriented_edge_record(self.file, id)
    }

    fn vertex_point(&self, id: u64) -> Option<&'a VertexPointRecord> {
        vertex_point_record(self.file, id)
    }

    fn edge_curve(&self, id: u64) -> Option<&'a EdgeCurveRecord> {
        edge_curve_record(self.file, id)
    }

    fn connected_face_set(&self, id: u64) -> Option<&'a crate::geom::ConnectedFaceSetRecord> {
        connected_face_set_record(self.file, id)
    }
}

/// Adds a face, falling back to the unchecked append when the loop's edges
/// do not chain: a STEP wire may list disconnected edges, and each edge is
/// added to the wire without a connectivity check.
fn add_face_best_effort(
    builder: &mut BodyBuilder,
    surface: Surface,
    sense: bool,
    loops: Vec<Loop>,
    t: &Tolerances,
) -> Result<FaceId, BrepError> {
    match builder.add_face(surface.clone(), sense, loops.clone(), t) {
        Ok(face) => Ok(face),
        Err(ocad_build::BuildError::LoopNotConnected { .. }) => {
            Ok(builder.add_face_unchecked(surface, sense, loops, t))
        }
        Err(e) => Err(BrepError::Rejected {
            entity: "face",
            reason: e.to_string(),
        }),
    }
}

/// Fills in the outer-bound flag when a STEP face marks every bound as a
/// plain `FACE_BOUND`: a single loop is the outer wire; with several loops
/// the largest projected loop is the outer wire and the rest are holes.
fn infer_outer_flags(body: &Body, face: FaceId, mut outer: Vec<bool>) -> Vec<bool> {
    if outer.iter().any(|&flag| flag) || outer.is_empty() {
        return outer;
    }
    if outer.len() == 1 {
        outer[0] = true;
        return outer;
    }
    let Ok(geometry) = body.face(face) else {
        outer[0] = true;
        return outer;
    };
    let mut best_index = 0usize;
    let mut best_area = -1.0f64;
    for loop_index in 0..outer.len() {
        let area = match &geometry.surface {
            Surface::Plane(plane) => {
                let n_out = body.face_outward_normal(face, plane.normal());
                ocad_topoalgo::domain::planar_loop_area_along(body, face, loop_index, n_out)
                    .map(f64::abs)
                    .unwrap_or(0.0)
            }
            Surface::Cylinder(_) | Surface::Cone(_) => {
                ocad_topoalgo::domain::loop_uv_signed_area(body, face, loop_index)
                    .map(f64::abs)
                    .unwrap_or(0.0)
            }
            _ => 0.0,
        };
        if area > best_area {
            best_area = area;
            best_index = loop_index;
        }
    }
    outer[best_index] = true;
    outer
}

/// Copies the vertices and edges of `built` into an assembling builder.
fn copy_topology(
    built: &Body,
    oriented: &mut BodyBuilder,
    t: &Tolerances,
) -> Result<(), BrepError> {
    let topo = built.topo();
    for i in 0..topo.len_vertices() {
        let p = built
            .point(VertexId(i as u32))
            .map_err(|_| BrepError::Missing("vertex"))?;
        oriented.add_vertex(p);
    }
    for i in 0..topo.len_edges() {
        let edge = EdgeId(i as u32);
        let geometry = built
            .edge(edge)
            .map_err(|_| BrepError::Missing("edge"))?
            .clone();
        let (s, e) = (
            topo.edge_start(edge)
                .ok_or(BrepError::Missing("edge start"))?,
            topo.edge_end(edge).ok_or(BrepError::Missing("edge end"))?,
        );
        if geometry.degenerated {
            let edge_tolerance = Tolerances {
                linear: geometry.tolerance,
                angular: t.angular,
            };
            oriented
                .add_degenerated_edge(s, &edge_tolerance)
                .map_err(|e| BrepError::Rejected {
                    entity: "degenerated edge",
                    reason: e.to_string(),
                })?;
        } else {
            oriented
                .add_edge_unchecked(geometry.curve, geometry.range, s, e, geometry.tolerance)
                .map_err(|e| BrepError::Rejected {
                    entity: "edge",
                    reason: e.to_string(),
                })?;
        }
    }
    Ok(())
}

#[derive(Clone, Copy)]
struct FaceUseRef<'a> {
    face: &'a FaceRecord,
    flip: bool,
    surface_flipped: bool,
}

impl FaceUseRef<'_> {
    fn same_sense(self) -> bool {
        self.face.same_sense ^ self.flip ^ self.surface_flipped
    }
}

/// Plane inferred from a plain `FACE`'s first polygon loop: origin at the
/// first point, normal from the Newell sum of the polygon cycle.
fn polygon_plane_surface(file: &MappedFile, points: Option<&[u64]>) -> Result<Surface, BrepError> {
    let points = points.ok_or(BrepError::Unmapped("polygon face"))?;
    if points.len() < 3 {
        return Err(BrepError::Unmapped("polygon face"));
    }
    let mut vertices = Vec::with_capacity(points.len());
    for point_id in points {
        let Some(MappedPoint::P3(point)) = file.model.point(*point_id) else {
            return Err(BrepError::Unmapped("polygon point"));
        };
        vertices.push(*point);
    }
    let center = vertices
        .iter()
        .fold(Vector3::zeros(), |sum, point| sum + point.coords)
        / vertices.len() as f64;
    let mut normal = Vector3::zeros();
    for index in 0..vertices.len() {
        let a = vertices[index].coords - center;
        let b = vertices[(index + 1) % vertices.len()].coords - center;
        normal += a.cross(&b);
    }
    let norm = normal.norm();
    if !norm.is_finite() || norm <= 1e-12 {
        return Err(BrepError::Unmapped("degenerate polygon"));
    }
    let normal = normal / norm;
    let origin = vertices[0];
    let mut x_dir = Vector3::zeros();
    for vertex in vertices.iter().skip(1) {
        let candidate = *vertex - origin;
        let projected = candidate - normal * candidate.dot(&normal);
        if projected.norm() > 1e-12 {
            x_dir = projected / projected.norm();
            break;
        }
    }
    if x_dir.norm() <= 1e-12 {
        return Err(BrepError::Unmapped("degenerate polygon"));
    }
    let y_dir = normal.cross(&x_dir);
    let plane =
        Plane::try_new(origin, x_dir, y_dir).map_err(|_| BrepError::Unmapped("polygon plane"))?;
    Ok(Surface::Plane(plane))
}

/// Builds one body from a set of resolved shells. When `solid_voids` is
/// One face group in a sheet body: a shell's faces or a connected face
/// set's faces, with the group's orientation.
struct FaceGroup {
    faces: Vec<u64>,
    reversed: bool,
    /// STEP entity id of the shell or face set this group came from.
    source_id: Option<u64>,
}

/// given, shells[0] is the outer shell, the listed shell indices are its
/// void shells, and a solid wraps them; otherwise the result is a sheet
/// body with only shells.
fn build_shells_body_with_source(
    file: &MappedFile,
    shells: &[ResolvedShell],
    solid_voids: Option<Vec<usize>>,
    item: u64,
    solid_id: Option<u64>,
    t: &Tolerances,
) -> Result<(Body, BodySource), BrepError> {
    let records = RecordIndex::new(file);
    let mut groups = Vec::with_capacity(shells.len());
    for spec in shells {
        let shell = records.shell(spec.id).ok_or(BrepError::Missing("shell"))?;
        groups.push(FaceGroup {
            faces: shell.faces.clone(),
            reversed: spec.reversed,
            source_id: Some(spec.id),
        });
    }
    build_face_groups_body_with_source(file, &groups, solid_voids, item, solid_id, t)
}

/// Builds a sheet or solid body from ordered face groups (shells or
/// connected face sets). With `solid_voids` the groups form a solid.
fn build_face_groups_body(
    file: &MappedFile,
    groups: &[FaceGroup],
    solid_voids: Option<Vec<usize>>,
    t: &Tolerances,
) -> Result<Body, BrepError> {
    build_face_groups_body_with_source(file, groups, solid_voids, 0, None, t).map(|(body, _)| body)
}

fn build_face_groups_body_with_source(
    file: &MappedFile,
    groups: &[FaceGroup],
    solid_voids: Option<Vec<usize>>,
    item: u64,
    solid_id: Option<u64>,
    t: &Tolerances,
) -> Result<(Body, BodySource), BrepError> {
    if groups.is_empty() {
        return Err(BrepError::Missing("shell"));
    }
    let records = RecordIndex::new(file);
    let mut faces: Vec<FaceUseRef> = Vec::new();
    let mut face_index: BTreeMap<(u64, bool), usize> = BTreeMap::new();
    let mut shell_face_ids: Vec<Vec<(u64, bool)>> = Vec::with_capacity(groups.len());
    for group in groups {
        let mut resolved_faces = Vec::with_capacity(group.faces.len());
        for face_id in &group.faces {
            let (face, flip) =
                resolve_face_use(&records, *face_id).ok_or(BrepError::Missing("face"))?;
            let key = (face.id, flip);
            if let std::collections::btree_map::Entry::Vacant(entry) = face_index.entry(key) {
                entry.insert(faces.len());
                let surface_flipped = face.surface != 0 && file.model.surface_flipped(face.surface);
                faces.push(FaceUseRef {
                    face,
                    flip,
                    surface_flipped,
                });
            }
            resolved_faces.push(key);
        }
        shell_face_ids.push(resolved_faces);
    }
    let mut edge_ids: Vec<u64> = Vec::new();
    let mut edge_id_set: BTreeSet<u64> = BTreeSet::new();
    let mut vertex_ids: Vec<u64> = Vec::new();
    let mut vertex_id_set: BTreeSet<u64> = BTreeSet::new();
    let mut vertex_loop_ids: Vec<u64> = Vec::new();
    let mut vertex_loop_id_set: BTreeSet<u64> = BTreeSet::new();
    let mut poly_loop_ids: Vec<u64> = Vec::new();
    let mut poly_loop_id_set: BTreeSet<u64> = BTreeSet::new();
    for entry in &faces {
        for bound_id in &entry.face.bounds {
            // A bound record missing from the file drops just that wire while
            // the face is kept and built from its remaining bounds.
            let Some(bound) = records.bound(*bound_id) else {
                continue;
            };
            if let Some(loop_record) = records.edge_loop(bound.bound) {
                for oe in &loop_record.edges {
                    let Some((edge, _)) = resolve_oriented_edge(&records, *oe) else {
                        return Err(BrepError::Missing("oriented edge"));
                    };
                    if edge_id_set.insert(edge.id) {
                        edge_ids.push(edge.id);
                    }
                }
            } else if let Some(poly_loop) = records.poly_loop(bound.bound) {
                if poly_loop_id_set.insert(poly_loop.id) {
                    poly_loop_ids.push(poly_loop.id);
                }
            } else if let Some(vertex_loop) = records.vertex_loop(bound.bound) {
                if vertex_loop_id_set.insert(vertex_loop.id) {
                    vertex_loop_ids.push(vertex_loop.id);
                }
                if vertex_id_set.insert(vertex_loop.vertex) {
                    vertex_ids.push(vertex_loop.vertex);
                }
            } else {
                return Err(BrepError::Missing("loop"));
            }
        }
    }
    for &edge_id in &edge_ids {
        if let Some(ec) = records.edge_curve(edge_id) {
            for v in [ec.start, ec.end] {
                if vertex_id_set.insert(v) {
                    vertex_ids.push(v);
                }
            }
        }
    }
    let mut builder = BodyBuilder::new();
    let mut vertex_sources: Vec<Option<u64>> = Vec::with_capacity(vertex_ids.len());
    let mut point_sources: Vec<Option<u64>> = Vec::with_capacity(vertex_ids.len());
    // Vertices.
    let mut vertex_map: BTreeMap<u64, VertexId> = BTreeMap::new();
    for vid in &vertex_ids {
        let vp = records
            .vertex_point(*vid)
            .ok_or(BrepError::Missing("vertex"))?;
        let Some(MappedPoint::P3(p)) = file.model.point(vp.point) else {
            return Err(BrepError::Unmapped("vertex point"));
        };
        let vertex = builder.add_vertex(*p);
        vertex_sources.push(Some(vp.id));
        point_sources.push(Some(vp.point));
        vertex_map.insert(vp.id, vertex);
    }
    // Polygon-loop vertices and line edges (shared by point id and unordered
    // point pair).
    let mut poly_vertex_map: BTreeMap<u64, VertexId> = BTreeMap::new();
    for loop_id in &poly_loop_ids {
        let poly_loop = records
            .poly_loop(*loop_id)
            .ok_or(BrepError::Missing("poly loop"))?;
        if poly_loop.points.len() < 3 {
            return Err(BrepError::Rejected {
                entity: "poly loop",
                reason: "polygon loop needs at least 3 points".into(),
            });
        }
        for &point_id in &poly_loop.points {
            if poly_vertex_map.contains_key(&point_id) {
                continue;
            }
            let Some(MappedPoint::P3(point)) = file.model.point(point_id) else {
                return Err(BrepError::Unmapped("polygon point"));
            };
            let vertex = builder.add_vertex(*point);
            vertex_sources.push(None);
            point_sources.push(Some(point_id));
            poly_vertex_map.insert(point_id, vertex);
        }
    }
    let precision = t.linear.max(file.uncertainty_mm.unwrap_or(0.0));
    let mut edge_sources: Vec<Option<u64>> = Vec::new();
    let mut edge_curve_sources: Vec<Option<u64>> = Vec::new();
    let mut poly_edges: BTreeMap<(u64, u64), EdgeId> = BTreeMap::new();
    for loop_id in &poly_loop_ids {
        let poly_loop = records
            .poly_loop(*loop_id)
            .ok_or(BrepError::Missing("poly loop"))?;
        for index in 0..poly_loop.points.len() {
            let a = poly_loop.points[index];
            let b = poly_loop.points[(index + 1) % poly_loop.points.len()];
            if a == b {
                continue;
            }
            let key = (a.min(b), a.max(b));
            if poly_edges.contains_key(&key) {
                continue;
            }
            let Some(MappedPoint::P3(pa)) = file.model.point(a) else {
                return Err(BrepError::Unmapped("polygon point"));
            };
            let Some(MappedPoint::P3(pb)) = file.model.point(b) else {
                return Err(BrepError::Unmapped("polygon point"));
            };
            let (low_id, high_id, p_low, p_high) = if a < b {
                (a, b, *pa, *pb)
            } else {
                (b, a, *pb, *pa)
            };
            let difference = p_high - p_low;
            let length = difference.norm();
            if !length.is_finite() || length <= 1e-12 {
                return Err(BrepError::Rejected {
                    entity: "poly loop",
                    reason: "zero-length polygon edge".into(),
                });
            }
            let line = Line3::try_new(p_low, difference / length)
                .map_err(|_| BrepError::Unmapped("polygon edge line"))?;
            let start = poly_vertex_map
                .get(&low_id)
                .copied()
                .ok_or(BrepError::Missing("polygon vertex"))?;
            let end = poly_vertex_map
                .get(&high_id)
                .copied()
                .ok_or(BrepError::Missing("polygon vertex"))?;
            let edge = builder
                .add_edge_unchecked(Curve3::Line(line), (0.0, length), start, end, precision)
                .map_err(|error| BrepError::Rejected {
                    entity: "poly loop",
                    reason: error.to_string(),
                })?;
            edge_sources.push(None);
            edge_curve_sources.push(None);
            poly_edges.insert(key, edge);
        }
    }
    // Edges: parameter ranges come from the projected end vertices.
    let mut edge_map: BTreeMap<u64, EdgeId> = BTreeMap::new();
    let mut edge_element_of: BTreeMap<EdgeId, u64> = BTreeMap::new();
    let mut edge_topo_agrees: BTreeMap<u64, bool> = BTreeMap::new();
    let edge_curves: Vec<&EdgeCurveRecord> = edge_ids
        .iter()
        .filter_map(|id| records.edge_curve(*id))
        .collect();
    for ec in &edge_curves {
        let assembled = assemble_edge(file, ec, t)?;
        let start = vertex_map
            .get(&assembled.start_vertex)
            .copied()
            .ok_or(BrepError::Missing("vertex"))?;
        let end = vertex_map
            .get(&assembled.end_vertex)
            .copied()
            .ok_or(BrepError::Missing("vertex"))?;
        let topo_agrees = if ec.start == ec.end {
            ec.same_sense
        } else {
            assembled.start_vertex == ec.start
        };
        let id = add_edge_with_gap(&mut builder, assembled, start, end, t, precision)?;
        edge_sources.push(Some(ec.id));
        edge_curve_sources.push(Some(ec.curve));
        edge_map.insert(ec.id, id);
        edge_element_of.insert(id, ec.id);
        edge_topo_agrees.insert(ec.id, topo_agrees);
    }
    // Vertex loops become a single degenerated edge at the loop vertex.
    let mut degenerate_edges: BTreeMap<u64, EdgeId> = BTreeMap::new();
    for loop_id in &vertex_loop_ids {
        let vertex_loop: &VertexLoopRecord = records
            .vertex_loop(*loop_id)
            .ok_or(BrepError::Missing("vertex loop"))?;
        let vertex = vertex_map
            .get(&vertex_loop.vertex)
            .copied()
            .ok_or(BrepError::Missing("vertex"))?;
        let edge = builder
            .add_degenerated_edge(vertex, t)
            .map_err(|e| BrepError::Rejected {
                entity: "degenerated edge",
                reason: e.to_string(),
            })?;
        edge_sources.push(Some(*loop_id));
        edge_curve_sources.push(None);
        degenerate_edges.insert(*loop_id, edge);
    }
    // Faces: bounds (with role and orientation) over oriented edge loops.
    // A globally reversed shell needs bound/sense parity on revolved carriers
    // whose latitude loops carry no planar area to renormalize.
    let all_faces_inverted = faces.iter().all(|entry| !entry.same_sense());
    for entry in &faces {
        let face = entry.face;
        let same_sense = entry.same_sense();
        let surface = if face.surface == 0 {
            polygon_plane_surface(file, face.polygon.as_deref())?
        } else {
            kernel_surface(file, face.surface, &mut Vec::new())?
        };
        let mut loops = Vec::new();
        for bound_id in &face.bounds {
            let Some(bound) = records.bound(*bound_id) else {
                continue;
            };
            let mut uses = Vec::new();
            if let Some(&edge) = degenerate_edges.get(&bound.bound) {
                uses.push(EdgeUse {
                    edge,
                    sense: Sense::Forward,
                });
            } else if let Some(poly_loop) = records.poly_loop(bound.bound) {
                for (index, &a) in poly_loop.points.iter().enumerate() {
                    let b = poly_loop.points[(index + 1) % poly_loop.points.len()];
                    if a == b {
                        continue;
                    }
                    let key = (a.min(b), a.max(b));
                    let edge = poly_edges
                        .get(&key)
                        .copied()
                        .ok_or(BrepError::Missing("polygon edge"))?;
                    uses.push(EdgeUse {
                        edge,
                        sense: Sense::from_bool(a < b),
                    });
                }
            } else {
                let loop_record = records
                    .edge_loop(bound.bound)
                    .ok_or(BrepError::Missing("loop"))?;
                for oe in &loop_record.edges {
                    let (edge_record, chain_forward) = resolve_oriented_edge(&records, *oe)
                        .ok_or(BrepError::Missing("oriented edge"))?;
                    let edge = edge_map
                        .get(&edge_record.id)
                        .copied()
                        .ok_or(BrepError::Missing("edge"))?;
                    let topo_agrees = *edge_topo_agrees
                        .get(&edge_record.id)
                        .ok_or(BrepError::Missing("edge"))?;
                    let forward = if topo_agrees {
                        chain_forward
                    } else {
                        !chain_forward
                    };
                    uses.push(EdgeUse {
                        edge,
                        sense: Sense::from_bool(forward),
                    });
                }
            }
            let bound_orientation = bound.orientation ^ entry.flip;
            let sense_parity =
                all_faces_inverted && matches!(surface, Surface::Cylinder(_) | Surface::Cone(_));
            if (!bound_orientation) ^ (sense_parity && !same_sense) {
                uses = uses
                    .into_iter()
                    .rev()
                    .map(|u| EdgeUse {
                        edge: u.edge,
                        sense: u.sense.flipped(),
                    })
                    .collect();
            }
            loops.push(Loop { uses });
        }
        add_face_best_effort(&mut builder, surface, same_sense, loops, t)?;
    }
    // Rebuild with the role-oriented loops (outer CCW, holes CW).
    let mut oriented = BodyBuilder::new();
    let built = builder.build();
    copy_topology(&built, &mut oriented, t)?;
    // The built body's faces sit in `faces` order.
    for (face_slot, entry) in faces.iter().enumerate() {
        let face = entry.face;
        let built_face = FaceId(face_slot as u32);
        let Some(built_geometry) = built.face(built_face).ok().cloned() else {
            continue;
        };
        let mut outer_flags = Vec::new();
        for bound_id in &face.bounds {
            if let Some(bound) = records.bound(*bound_id) {
                outer_flags.push(bound.outer);
            }
        }
        let mut outer_flags = infer_outer_flags(&built, built_face, outer_flags);
        let mut loops = ocad_topoalgo::orient_face_loops(&built, built_face, &outer_flags)
            .map_err(|e| BrepError::Rejected {
                entity: "face orientation",
                reason: format!("face {}: {e}", face.id),
            })?;
        join_spindle_poles(
            &built,
            &built_geometry.surface,
            built_geometry.sense,
            &mut loops,
            &mut outer_flags,
        );
        join_passed_poles(
            &built,
            &built_geometry.surface,
            built_geometry.sense,
            &mut loops,
            &mut outer_flags,
        );
        join_passed_apices(
            &built,
            &built_geometry.surface,
            &mut loops,
            &mut outer_flags,
        );
        let final_loops = loops.clone();
        let final_face = add_face_best_effort(
            &mut oriented,
            built_geometry.surface,
            built_geometry.sense,
            loops,
            t,
        )?;
        if face.surface != 0 {
            if let Some(window) = file.surface_window(face.surface) {
                oriented
                    .set_face_window(final_face, Some(window))
                    .map_err(|_| BrepError::Rejected {
                        entity: "face window",
                        reason: "could not attach the trimmed-surface window".to_string(),
                    })?;
            }
        }
        oriented
            .set_face_outer(final_face, outer_flags.clone())
            .map_err(|_| BrepError::Rejected {
                entity: "face bounds",
                reason: "outer bound flags do not match the face loops".to_string(),
            })?;
        if face.surface != 0 {
            attach_face_pcurves(
                file,
                face.surface,
                &built,
                &mut oriented,
                final_face,
                &final_loops,
                &edge_element_of,
            )?;
        }
    }
    let mut shell_ids = Vec::with_capacity(groups.len());
    for (group, face_ids_in_shell) in groups.iter().zip(&shell_face_ids) {
        let mut face_uses = Vec::with_capacity(face_ids_in_shell.len());
        for face_id in face_ids_in_shell {
            let index = *face_index.get(face_id).ok_or(BrepError::Missing("face"))?;
            face_uses.push(FaceUse {
                face: FaceId(index as u32),
                sense: if group.reversed {
                    Sense::Reversed
                } else {
                    Sense::Forward
                },
            });
        }
        let id = oriented
            .add_shell(face_uses, t)
            .map_err(|e| BrepError::Rejected {
                entity: "shell",
                reason: e.to_string(),
            })?;
        shell_ids.push(id);
    }
    if let Some(void_indices) = solid_voids {
        let outer = shell_ids
            .first()
            .copied()
            .ok_or(BrepError::Missing("shell"))?;
        let mut voids = Vec::with_capacity(void_indices.len());
        for index in void_indices {
            let void = shell_ids
                .get(index)
                .copied()
                .ok_or(BrepError::Missing("shell"))?;
            voids.push(void);
        }
        oriented
            .add_solid_with_voids(outer, voids)
            .map_err(|e| BrepError::Rejected {
                entity: "solid",
                reason: e.to_string(),
            })?;
    }
    let source = BodySource {
        item,
        vertices: vertex_sources,
        points: point_sources,
        edges: edge_sources,
        edge_curves: edge_curve_sources,
        faces: faces.iter().map(|entry| Some(entry.face.id)).collect(),
        face_surfaces: faces
            .iter()
            .map(|entry| (entry.face.surface != 0).then_some(entry.face.surface))
            .collect(),
        shells: groups.iter().map(|group| group.source_id).collect(),
        solids: solid_id.map(|id| vec![Some(id)]).unwrap_or_default(),
    };
    Ok((oriented.build(), source))
}

/// One face assembled while building a loose geometric-set body, kept so
/// the face can be orientation-normalized and its pcurves reattached after
/// the body is rebuilt.
struct LooseFaceInfo {
    face_id: FaceId,
    outer: Vec<bool>,
    pcurves: Vec<PendingLoosePcurve>,
}

/// A parameter-space curve waiting to be attached to a loose face.
struct PendingLoosePcurve {
    edge: EdgeId,
    curve: Curve2,
    range: (f64, f64),
    sense: Option<Sense>,
}

/// Vertices of one loose geometric set, welded by position within the
/// tolerance: curve ends and point items that coincide share one vertex.
struct LooseVertices {
    points: Vec<Point3<f64>>,
    tolerance: f64,
}

impl LooseVertices {
    fn new(tolerance: f64) -> Self {
        Self {
            points: Vec::new(),
            tolerance,
        }
    }

    fn vertex(&mut self, builder: &mut BodyBuilder, point: Point3<f64>) -> VertexId {
        if let Some(index) = self
            .points
            .iter()
            .position(|q| (*q - point).norm() <= self.tolerance)
        {
            return VertexId(index as u32);
        }
        let id = builder.add_vertex(point);
        self.points.push(point);
        id
    }
}

/// The curve, ascending parameter range and traversal-sense fact of one
/// geometric-set curve item. Unbounded carriers (raw lines, parabolas and
/// hyperbolas) have no edge and are skipped.
pub(crate) fn loose_curve_geometry(mapped: &MappedCurve) -> Option<(Curve3, (f64, f64), bool)> {
    match mapped {
        MappedCurve::Line(_, _) | MappedCurve::Parabola(_) | MappedCurve::Hyperbola(_) => None,
        MappedCurve::Circle(_) | MappedCurve::Ellipse(_) => {
            let curve = mapped_curve_to_curve3(mapped)?;
            Some((curve, (0.0, std::f64::consts::TAU), true))
        }
        MappedCurve::Spline(spline) => {
            let (t0, t1) = spline.domain();
            if !t1.is_finite() || !t0.is_finite() || t1 <= t0 {
                return None;
            }
            let curve = mapped_curve_to_curve3(mapped)?;
            Some((curve, (t0, t1), true))
        }
        MappedCurve::Trimmed {
            basis,
            u1,
            u2,
            sense,
        } => {
            let (mut lo, mut hi, forward) = if u1 <= u2 {
                (*u1, *u2, *sense)
            } else {
                (*u2, *u1, !*sense)
            };
            // A trim value may sit a rounding step outside a clamped basis
            // domain; non-periodic trims clamp to the basis domain rather
            // than rejecting the curve.
            if let MappedCurve::Spline(spline) = basis.as_ref() {
                let (d0, d1) = spline.domain();
                lo = lo.max(d0);
                hi = hi.min(d1);
            }
            if !lo.is_finite() || !hi.is_finite() || hi <= lo {
                return None;
            }
            let curve = mapped_curve_to_curve3(mapped)?;
            Some((curve, (lo, hi), forward))
        }
        MappedCurve::Offset { basis, .. } => {
            let (_, range, forward) = loose_curve_geometry(basis)?;
            let curve = mapped_curve_to_curve3(mapped)?;
            Some((curve, range, forward))
        }
    }
}

/// Adds one loose edge over `curve` between its range endpoints, welding
/// the endpoints into the set's vertex table.
fn add_loose_edge(
    builder: &mut BodyBuilder,
    vertices: &mut LooseVertices,
    curve: Curve3,
    range: (f64, f64),
    precision: f64,
) -> Result<EdgeId, BrepError> {
    let p0 = curve
        .point(range.0)
        .map_err(|_| BrepError::Unmapped("edge curve"))?;
    let p1 = curve
        .point(range.1)
        .map_err(|_| BrepError::Unmapped("edge curve"))?;
    let start = vertices.vertex(builder, p0);
    let end = if (p1 - p0).norm() <= vertices.tolerance {
        start
    } else {
        vertices.vertex(builder, p1)
    };
    let start_point = builder
        .peek()
        .point(start)
        .map_err(|_| BrepError::Missing("vertex"))?;
    let end_point = builder
        .peek()
        .point(end)
        .map_err(|_| BrepError::Missing("vertex"))?;
    let gap = (p0 - start_point).norm().max((p1 - end_point).norm());
    let tolerance = (gap * 1.000001).max(precision);
    builder
        .add_edge_unchecked(curve, range, start, end, tolerance)
        .map_err(|e| BrepError::Rejected {
            entity: "edge",
            reason: e.to_string(),
        })
}

/// Builds one loose wire body from an `EDGE_BASED_WIREFRAME_MODEL`: every
/// edge in its connected-edge sets becomes an edge in one welded body with
/// no shell or solid. Missing edge records are skipped like other loose
/// geometry; an empty model yields `None`.
fn edge_based_wireframe_body(
    file: &MappedFile,
    model_id: u64,
    t: &Tolerances,
) -> Result<Option<Body>, BrepError> {
    let model = edge_based_wireframe_model_record(file, model_id)
        .ok_or(BrepError::Missing("edge based wireframe model"))?;
    let precision = t.linear.max(file.uncertainty_mm.unwrap_or(0.0));
    let weld = t.linear.max(1e-6);
    let mut builder = BodyBuilder::new();
    let mut vertices = LooseVertices::new(weld);
    let mut seen = BTreeSet::new();
    for &set_id in &model.boundaries {
        let Some(set) = connected_edge_set_record(file, set_id) else {
            continue;
        };
        for &edge_id in &set.edges {
            let Some(record_id) = resolve_oriented_edge_id(file, edge_id) else {
                continue;
            };
            if !seen.insert(record_id) {
                continue;
            }
            let Some(edge) = edge_curve_record(file, record_id) else {
                continue;
            };
            let assembly = match assemble_edge(file, edge, t) {
                Ok(assembly) => assembly,
                Err(BrepError::Missing(_)) => continue,
                Err(error) => return Err(error),
            };
            add_loose_edge(
                &mut builder,
                &mut vertices,
                assembly.curve,
                assembly.range,
                precision,
            )?;
        }
    }
    let body = builder.build();
    if body.topo().len_vertices() == 0 && body.topo().len_edges() == 0 {
        return Ok(None);
    }
    Ok(Some(body))
}

/// Adds the welded vertex of one `VERTEX_POINT`, skipping a missing record
/// like the loose edge path skips missing edges.
fn add_loose_vertex(
    file: &MappedFile,
    vertex: u64,
    builder: &mut BodyBuilder,
    vertices: &mut LooseVertices,
) -> Result<(), BrepError> {
    match vertex_position(file, vertex) {
        Ok(point) => {
            let _ = vertices.vertex(builder, point);
            Ok(())
        }
        Err(BrepError::Missing(_)) => Ok(()),
        Err(error) => Err(error),
    }
}

/// Adds one `POLYLINE` as a chain of loose line edges, skipping degenerate
/// zero-length steps and non-3D points.
fn add_loose_polyline(
    file: &MappedFile,
    polyline_id: u64,
    builder: &mut BodyBuilder,
    vertices: &mut LooseVertices,
    precision: f64,
) -> Result<(), BrepError> {
    let Some(polyline) = polyline_record(file, polyline_id) else {
        return Ok(());
    };
    for pair in polyline.points.windows(2) {
        let (Some(MappedPoint::P3(a)), Some(MappedPoint::P3(b))) =
            (file.model.point(pair[0]), file.model.point(pair[1]))
        else {
            continue;
        };
        let delta = b - a;
        let length = delta.norm();
        if !length.is_finite() || length <= vertices.tolerance {
            continue;
        }
        let Ok(line) = Line3::try_new(*a, delta / length) else {
            continue;
        };
        add_loose_edge(
            builder,
            vertices,
            Curve3::Line(line),
            (0.0, length),
            precision,
        )?;
    }
    Ok(())
}

/// Builds one loose body from a `SHELL_BASED_WIREFRAME_MODEL`: edge loops
/// become loose edges, vertex loops and vertex shells become standalone
/// vertices, all welded into one body with no faces, shells or solids.
/// Missing records are skipped; an empty model yields `None`.
pub fn shell_based_wireframe_model_body(
    file: &MappedFile,
    model_id: u64,
    t: &Tolerances,
) -> Result<Option<Body>, BrepError> {
    let model = shell_based_wireframe_model_record(file, model_id)
        .ok_or(BrepError::Missing("shell based wireframe model"))?;
    let precision = t.linear.max(file.uncertainty_mm.unwrap_or(0.0));
    let weld = t.linear.max(1e-6);
    let mut builder = BodyBuilder::new();
    let mut vertices = LooseVertices::new(weld);
    let mut seen = BTreeSet::new();
    for &boundary in &model.boundaries {
        if let Some(shell) = wire_shell_record(file, boundary) {
            for &loop_id in &shell.loops {
                if let Some(loop_record) = loop_record(file, loop_id) {
                    for &edge_id in &loop_record.edges {
                        let Some(record_id) = resolve_oriented_edge_id(file, edge_id) else {
                            continue;
                        };
                        if !seen.insert(record_id) {
                            continue;
                        }
                        let Some(edge) = edge_curve_record(file, record_id) else {
                            continue;
                        };
                        if polyline_record(file, edge.curve).is_some() {
                            add_loose_polyline(
                                file,
                                edge.curve,
                                &mut builder,
                                &mut vertices,
                                precision,
                            )?;
                            continue;
                        }
                        let assembly = match assemble_edge(file, edge, t) {
                            Ok(assembly) => assembly,
                            Err(BrepError::Missing(_)) => continue,
                            Err(error) => return Err(error),
                        };
                        add_loose_edge(
                            &mut builder,
                            &mut vertices,
                            assembly.curve,
                            assembly.range,
                            precision,
                        )?;
                    }
                } else if let Some(vertex_loop) = vertex_loop_record(file, loop_id) {
                    add_loose_vertex(file, vertex_loop.vertex, &mut builder, &mut vertices)?;
                }
            }
        } else if let Some(shell) = vertex_shell_record(file, boundary)
            && let Some(vertex_loop) = vertex_loop_record(file, shell.vertex_loop)
        {
            add_loose_vertex(file, vertex_loop.vertex, &mut builder, &mut vertices)?;
        }
    }
    let body = builder.build();
    if body.topo().len_vertices() == 0 && body.topo().len_edges() == 0 {
        return Ok(None);
    }
    Ok(Some(body))
}

/// Flattens one composite-boundary curve (or plain composite curve) into
/// its leaf `(parent curve, same_sense)` pairs.
pub(crate) fn collect_loose_boundary_segments(
    file: &MappedFile,
    boundary_id: u64,
    out: &mut Vec<(u64, bool)>,
) {
    if let Some(composite) = composite_curve_record(file, boundary_id) {
        for &segment_id in &composite.segments {
            let Some(segment) = composite_segment_record(file, segment_id) else {
                continue;
            };
            collect_loose_curve_segments(file, segment.parent_curve, segment.same_sense, 1, out);
        }
    }
}

fn collect_loose_curve_segments(
    file: &MappedFile,
    curve_id: u64,
    same_sense: bool,
    depth: usize,
    out: &mut Vec<(u64, bool)>,
) {
    if depth > 8 {
        return;
    }
    if let Some(composite) = composite_curve_record(file, curve_id) {
        for &segment_id in &composite.segments {
            let Some(segment) = composite_segment_record(file, segment_id) else {
                continue;
            };
            let sense = if same_sense {
                segment.same_sense
            } else {
                !segment.same_sense
            };
            collect_loose_curve_segments(file, segment.parent_curve, sense, depth + 1, out);
        }
    } else {
        out.push((curve_id, same_sense));
    }
}

/// Pcurve 2D curves associated with one composite segment's parent curve on
/// `surface_id`.
fn loose_segment_pcurves(file: &MappedFile, parent: u64, surface_id: u64) -> Vec<(u64, Curve2)> {
    let mut ids = Vec::new();
    if let Some(surface_curve) = surface_curve_record(file, parent) {
        for &associated in &surface_curve.associated {
            if pcurve_record(file, associated).is_some_and(|p| p.basis_surface == surface_id)
                && !ids.contains(&associated)
            {
                ids.push(associated);
            }
        }
    }
    if pcurve_record(file, parent).is_some_and(|p| p.basis_surface == surface_id)
        && !ids.contains(&parent)
    {
        ids.push(parent);
    }
    ids.into_iter()
        .filter_map(|id| pcurve_curve(file, id).map(|curve| (id, curve)))
        .collect()
}

/// Rough magnitude of a loop's enclosed area, used only to pick the outer
/// boundary when the file's boundary-curve subtype carries no outer mark.
fn loose_loop_area(body: &Body, lp: &Loop) -> f64 {
    let mut points: Vec<Point3<f64>> = Vec::new();
    for use_ in &lp.uses {
        let Ok(geometry) = body.edge(use_.edge) else {
            continue;
        };
        let (t0, t1) = geometry.range;
        if !t0.is_finite() || !t1.is_finite() || (t1 - t0).abs() <= 0.0 {
            continue;
        }
        const SAMPLES: usize = 8;
        for step in 0..=SAMPLES {
            let frac = step as f64 / SAMPLES as f64;
            let t = if use_.sense.is_forward() {
                t0 + (t1 - t0) * frac
            } else {
                t1 - (t1 - t0) * frac
            };
            if let Ok(point) = geometry.curve.point(t) {
                points.push(point);
            }
        }
    }
    if points.len() < 3 {
        return 0.0;
    }
    let count = points.len() as f64;
    let center = points
        .iter()
        .fold(Vector3::zeros(), |acc, p| acc + p.coords)
        / count;
    let mut twice = Vector3::zeros();
    for index in 0..points.len() {
        let a = points[index].coords - center;
        let b = points[(index + 1) % points.len()].coords - center;
        twice += a.cross(&b);
    }
    twice.norm() * 0.5
}

/// Builds a face over a surface's full natural patch (or the rectangular
/// window of a trimmed surface carrier) as a four-edge boundary loop.
#[allow(clippy::too_many_arguments)]
fn add_natural_spline_face(
    spline: &ocad_geom::BSplineSurface,
    window: Option<(f64, f64, f64, f64)>,
    flipped: bool,
    t: &Tolerances,
    precision: f64,
    builder: &mut BodyBuilder,
    vertices: &mut LooseVertices,
    face_infos: &mut Vec<LooseFaceInfo>,
) -> Result<(), BrepError> {
    let ((u0, u1), (v0, v1)) = spline.domain();
    let (u_lo, u_hi, v_lo, v_hi) = match window {
        Some((a, b, c, d)) => (
            a.min(b).max(u0),
            a.max(b).min(u1),
            c.min(d).max(v0),
            c.max(d).min(v1),
        ),
        None => (u0, u1, v0, v1),
    };
    if u_hi <= u_lo || v_hi <= v_lo {
        return Ok(());
    }
    let bottom = spline
        .iso_curve_v(v_lo)
        .map_err(|_| BrepError::Unmapped("surface"))?;
    let right = spline
        .iso_curve_u(u_hi)
        .map_err(|_| BrepError::Unmapped("surface"))?;
    let top = spline
        .iso_curve_v(v_hi)
        .map_err(|_| BrepError::Unmapped("surface"))?;
    let left = spline
        .iso_curve_u(u_lo)
        .map_err(|_| BrepError::Unmapped("surface"))?;
    let wrap = |iso: BSplineCurve, lo: f64, hi: f64| -> (Curve3, (f64, f64)) {
        let (d0, d1) = iso.domain();
        let tolerance = 1e-9 * (1.0 + d0.abs().max(d1.abs()));
        if (lo - d0).abs() <= tolerance && (hi - d1).abs() <= tolerance {
            (Curve3::Spline(iso), (d0, d1))
        } else {
            (
                Curve3::Trimmed(Box::new(TrimmedCurve3 {
                    basis: Curve3::Spline(iso),
                    u1: lo,
                    u2: hi,
                    sense: true,
                })),
                (lo, hi),
            )
        }
    };
    let (bottom_curve, bottom_range) = wrap(bottom, u_lo, u_hi);
    let (right_curve, right_range) = wrap(right, v_lo, v_hi);
    let (top_curve, top_range) = wrap(top, u_lo, u_hi);
    let (left_curve, left_range) = wrap(left, v_lo, v_hi);
    add_natural_face_from_sides(
        Surface::Spline(spline.clone()),
        window,
        [
            (bottom_curve, bottom_range),
            (right_curve, right_range),
            (top_curve, top_range),
            (left_curve, left_range),
        ],
        flipped,
        t,
        precision,
        builder,
        vertices,
        face_infos,
    )
}

/// Builds one loose face from four ascending boundary curves ordered
/// bottom, right, top, left; the top and left edges are traversed reversed.
#[allow(clippy::too_many_arguments)]
fn add_natural_face_from_sides(
    surface: Surface,
    window: Option<(f64, f64, f64, f64)>,
    sides: [(Curve3, (f64, f64)); 4],
    flipped: bool,
    t: &Tolerances,
    precision: f64,
    builder: &mut BodyBuilder,
    vertices: &mut LooseVertices,
    face_infos: &mut Vec<LooseFaceInfo>,
) -> Result<(), BrepError> {
    let mut edges = Vec::with_capacity(4);
    for (curve, range) in sides {
        edges.push(add_loose_edge(builder, vertices, curve, range, precision)?);
    }
    let mut uses = vec![
        EdgeUse {
            edge: edges[0],
            sense: Sense::Forward,
        },
        EdgeUse {
            edge: edges[1],
            sense: Sense::Forward,
        },
        EdgeUse {
            edge: edges[2],
            sense: Sense::Reversed,
        },
        EdgeUse {
            edge: edges[3],
            sense: Sense::Reversed,
        },
    ];
    if flipped {
        uses = uses
            .into_iter()
            .rev()
            .map(|use_| EdgeUse {
                edge: use_.edge,
                sense: use_.sense.flipped(),
            })
            .collect();
    }
    let face_id = add_face_best_effort(builder, surface, !flipped, vec![Loop { uses }], t)?;
    if let Some(w) = window {
        builder
            .set_face_window(face_id, Some(w))
            .map_err(|e| BrepError::Rejected {
                entity: "face window",
                reason: e.to_string(),
            })?;
    }
    face_infos.push(LooseFaceInfo {
        face_id,
        outer: vec![true],
        pcurves: Vec::new(),
    });
    Ok(())
}

/// One straight natural boundary side from `p0` to `p1`.
fn loose_line_side(p0: Point3<f64>, p1: Point3<f64>) -> Option<(Curve3, (f64, f64))> {
    let delta = p1 - p0;
    let length = delta.norm();
    if !length.is_finite() || length <= 1e-12 {
        return None;
    }
    let line = Line3::try_new(p0, delta / length).ok()?;
    Some((Curve3::Line(line), (0.0, length)))
}

/// One circular natural boundary arc over `lo..hi`.
fn loose_arc_side(
    center: Point3<f64>,
    x_dir: Vector3<f64>,
    y_dir: Vector3<f64>,
    radius: f64,
    lo: f64,
    hi: f64,
) -> Option<(Curve3, (f64, f64))> {
    if !radius.is_finite() || radius <= 1e-12 || hi <= lo {
        return None;
    }
    let circle = Circle3::try_new(center, x_dir, y_dir, radius).ok()?;
    Some((Curve3::Circle(circle), (lo, hi)))
}

/// Builds one loose face for a bounded parent surface of a composite surface
/// patch. B-spline carriers keep their exact iso curves; rectangular trimmed
/// analytic carriers get exact line/arc boundaries over the stored window.
fn add_bounded_surface_face(
    file: &MappedFile,
    surface_id: u64,
    t: &Tolerances,
    precision: f64,
    builder: &mut BodyBuilder,
    vertices: &mut LooseVertices,
    face_infos: &mut Vec<LooseFaceInfo>,
) -> Result<(), BrepError> {
    let Some(mapped) = file.model.surface(surface_id) else {
        return Ok(());
    };
    let flipped = file.model.surface_flipped(surface_id);
    if let MappedSurface::Spline(spline) = mapped {
        let window = file.surface_window(surface_id);
        return add_natural_spline_face(
            spline, window, flipped, t, precision, builder, vertices, face_infos,
        );
    }
    let Some(window @ (a, b, c, d)) = file.surface_window(surface_id) else {
        return Ok(());
    };
    if ![a, b, c, d].iter().all(|value| value.is_finite()) {
        return Ok(());
    }
    let (u_lo, u_hi) = if a <= b { (a, b) } else { (b, a) };
    let (v_lo, v_hi) = if c <= d { (c, d) } else { (d, c) };
    if u_hi <= u_lo || v_hi <= v_lo {
        return Ok(());
    }
    let surface = kernel_surface(file, surface_id, &mut Vec::new())?;
    let radial = |u: f64, x: &Vector3<f64>, y: &Vector3<f64>| -> Vector3<f64> {
        ocad_math::deterministic::cos(u) * x + ocad_math::deterministic::sin(u) * y
    };
    let sides: Option<[(Curve3, (f64, f64)); 4]> = match &surface {
        Surface::Plane(plane) => (|| -> Option<[(Curve3, (f64, f64)); 4]> {
            Some([
                loose_line_side(plane.point(u_lo, v_lo), plane.point(u_hi, v_lo))?,
                loose_line_side(plane.point(u_hi, v_lo), plane.point(u_hi, v_hi))?,
                loose_line_side(plane.point(u_lo, v_hi), plane.point(u_hi, v_hi))?,
                loose_line_side(plane.point(u_lo, v_lo), plane.point(u_lo, v_hi))?,
            ])
        })(),
        Surface::Cylinder(cylinder) => (|| -> Option<[(Curve3, (f64, f64)); 4]> {
            let radius = cylinder.radius();
            let bottom = loose_arc_side(
                cylinder.origin() + cylinder.axis() * v_lo,
                cylinder.x_dir(),
                cylinder.y_dir(),
                radius,
                u_lo,
                u_hi,
            )?;
            let top = loose_arc_side(
                cylinder.origin() + cylinder.axis() * v_hi,
                cylinder.x_dir(),
                cylinder.y_dir(),
                radius,
                u_lo,
                u_hi,
            )?;
            let right = loose_line_side(cylinder.point(u_hi, v_lo), cylinder.point(u_hi, v_hi))?;
            let left = loose_line_side(cylinder.point(u_lo, v_lo), cylinder.point(u_lo, v_hi))?;
            Some([bottom, right, top, left])
        })(),
        Surface::Cone(cone) => (|| -> Option<[(Curve3, (f64, f64)); 4]> {
            let tan = cone.semi_angle().tan();
            let bottom = loose_arc_side(
                cone.apex() + cone.axis() * v_lo,
                cone.x_dir(),
                cone.y_dir(),
                v_lo * tan,
                u_lo,
                u_hi,
            )?;
            let top = loose_arc_side(
                cone.apex() + cone.axis() * v_hi,
                cone.x_dir(),
                cone.y_dir(),
                v_hi * tan,
                u_lo,
                u_hi,
            )?;
            let right = loose_line_side(cone.point(u_hi, v_lo), cone.point(u_hi, v_hi))?;
            let left = loose_line_side(cone.point(u_lo, v_lo), cone.point(u_lo, v_hi))?;
            Some([bottom, right, top, left])
        })(),
        Surface::Sphere(sphere) => (|| -> Option<[(Curve3, (f64, f64)); 4]> {
            let radius = sphere.radius();
            let bottom = loose_arc_side(
                sphere.center() + sphere.z_dir() * (radius * ocad_math::deterministic::sin(v_lo)),
                sphere.x_dir(),
                sphere.y_dir(),
                radius * ocad_math::deterministic::cos(v_lo),
                u_lo,
                u_hi,
            )?;
            let top = loose_arc_side(
                sphere.center() + sphere.z_dir() * (radius * ocad_math::deterministic::sin(v_hi)),
                sphere.x_dir(),
                sphere.y_dir(),
                radius * ocad_math::deterministic::cos(v_hi),
                u_lo,
                u_hi,
            )?;
            let right = loose_arc_side(
                sphere.center(),
                radial(u_hi, &sphere.x_dir(), &sphere.y_dir()),
                sphere.z_dir(),
                radius,
                v_lo,
                v_hi,
            )?;
            let left = loose_arc_side(
                sphere.center(),
                radial(u_lo, &sphere.x_dir(), &sphere.y_dir()),
                sphere.z_dir(),
                radius,
                v_lo,
                v_hi,
            )?;
            Some([bottom, right, top, left])
        })(),
        Surface::Torus(torus) => (|| -> Option<[(Curve3, (f64, f64)); 4]> {
            let major = torus.major_radius();
            let minor = torus.minor_radius();
            let bottom = loose_arc_side(
                torus.center() + torus.z_dir() * (minor * ocad_math::deterministic::sin(v_lo)),
                torus.x_dir(),
                torus.y_dir(),
                major + minor * ocad_math::deterministic::cos(v_lo),
                u_lo,
                u_hi,
            )?;
            let top = loose_arc_side(
                torus.center() + torus.z_dir() * (minor * ocad_math::deterministic::sin(v_hi)),
                torus.x_dir(),
                torus.y_dir(),
                major + minor * ocad_math::deterministic::cos(v_hi),
                u_lo,
                u_hi,
            )?;
            let radial_hi = radial(u_hi, &torus.x_dir(), &torus.y_dir());
            let right = loose_arc_side(
                torus.center() + major * radial_hi,
                radial_hi,
                torus.z_dir(),
                minor,
                v_lo,
                v_hi,
            )?;
            let radial_lo = radial(u_lo, &torus.x_dir(), &torus.y_dir());
            let left = loose_arc_side(
                torus.center() + major * radial_lo,
                radial_lo,
                torus.z_dir(),
                minor,
                v_lo,
                v_hi,
            )?;
            Some([bottom, right, top, left])
        })(),
        Surface::Revolution(revolution) => (|| -> Option<[(Curve3, (f64, f64)); 4]> {
            let latitude = |v: f64| -> Option<(Curve3, (f64, f64))> {
                let point = revolution.basis.point(v).ok()?;
                let offset = point - revolution.origin;
                let axial = offset.dot(&revolution.dir);
                let center = revolution.origin + revolution.dir * axial;
                let radial = offset - revolution.dir * axial;
                let radius = radial.norm();
                let xdir = (radial / radius).try_normalize(1e-12)?;
                let ydir = revolution.dir.cross(&xdir).try_normalize(1e-12)?;
                loose_arc_side(center, xdir, ydir, radius, u_lo, u_hi)
            };
            let bottom = latitude(v_lo)?;
            let top = latitude(v_hi)?;
            let right = (
                revolution.basis.transformed(&revolution_rigid(
                    revolution.origin,
                    revolution.dir,
                    u_hi,
                )),
                (v_lo, v_hi),
            );
            let left = (
                revolution.basis.transformed(&revolution_rigid(
                    revolution.origin,
                    revolution.dir,
                    u_lo,
                )),
                (v_lo, v_hi),
            );
            Some([bottom, right, top, left])
        })(),
        Surface::Extrusion(extrusion) => (|| -> Option<[(Curve3, (f64, f64)); 4]> {
            let translate = |amount: f64| -> Curve3 {
                let t = Rigid3::new(Matrix3::identity(), extrusion.dir * amount);
                extrusion.basis.transformed(&t)
            };
            let bottom = (translate(v_lo), (u_lo, u_hi));
            let top = (translate(v_hi), (u_lo, u_hi));
            let right = loose_line_side(
                extrusion.point(u_hi, v_lo).ok()?,
                extrusion.point(u_hi, v_hi).ok()?,
            )?;
            let left = loose_line_side(
                extrusion.point(u_lo, v_lo).ok()?,
                extrusion.point(u_lo, v_hi).ok()?,
            )?;
            Some([bottom, right, top, left])
        })(),
        Surface::Offset(offset) => offset_surface_sides(offset, u_lo, u_hi, v_lo, v_hi),
        _ => None,
    };
    let Some(sides) = sides else {
        return Ok(());
    };
    add_natural_face_from_sides(
        surface,
        Some(window),
        sides,
        flipped,
        t,
        precision,
        builder,
        vertices,
        face_infos,
    )
}

type OffsetArc = (Point3<f64>, Vector3<f64>, Vector3<f64>, f64);

/// Natural boundary sides of a bounded offset surface. Analytic bases use
/// their exact offset parameterization; an extrusion offsets its profile
/// curve along the same reference direction. Other bases stay unsupported.
fn offset_surface_sides(
    offset: &OffsetSurface,
    u_lo: f64,
    u_hi: f64,
    v_lo: f64,
    v_hi: f64,
) -> Option<[(Curve3, (f64, f64)); 4]> {
    let point = |u: f64, v: f64| offset.point(u, v).ok();
    let mut total_distance = offset.distance;
    let mut basis = &offset.basis;
    while let Surface::Offset(inner) = basis {
        total_distance += inner.distance;
        basis = &inner.basis;
    }
    let radial = |u: f64, x: &Vector3<f64>, y: &Vector3<f64>| -> Vector3<f64> {
        ocad_math::deterministic::cos(u) * x + ocad_math::deterministic::sin(u) * y
    };
    match basis {
        Surface::Plane(_) => {
            let a = point(u_lo, v_lo)?;
            let b = point(u_hi, v_lo)?;
            let c = point(u_hi, v_hi)?;
            let d = point(u_lo, v_hi)?;
            Some([
                loose_line_side(a, b)?,
                loose_line_side(b, c)?,
                loose_line_side(d, c)?,
                loose_line_side(a, d)?,
            ])
        }
        Surface::Cylinder(cylinder) => {
            let circle = |v: f64| -> Option<OffsetArc> {
                let center = cylinder.origin() + cylinder.axis() * v;
                let signed_radius = (point(0.0, v)? - center).dot(&cylinder.x_dir());
                if !signed_radius.is_finite() || signed_radius.abs() <= 1e-12 {
                    return None;
                }
                let flip = if signed_radius < 0.0 { -1.0 } else { 1.0 };
                Some((
                    center,
                    cylinder.x_dir() * flip,
                    cylinder.y_dir() * flip,
                    signed_radius.abs(),
                ))
            };
            let (bottom_center, bx, by, br) = circle(v_lo)?;
            let (top_center, tx, ty, tr) = circle(v_hi)?;
            let bottom = loose_arc_side(bottom_center, bx, by, br, u_lo, u_hi)?;
            let top = loose_arc_side(top_center, tx, ty, tr, u_lo, u_hi)?;
            let right = loose_line_side(point(u_hi, v_lo)?, point(u_hi, v_hi)?)?;
            let left = loose_line_side(point(u_lo, v_lo)?, point(u_lo, v_hi)?)?;
            Some([bottom, right, top, left])
        }
        Surface::Cone(cone) => {
            let circle = |v: f64| -> Option<OffsetArc> {
                let p = point(0.0, v)?;
                let axial = (p - cone.apex()).dot(&cone.axis());
                let center = cone.apex() + cone.axis() * axial;
                let signed_radius = (p - center).dot(&cone.x_dir());
                if !signed_radius.is_finite() || signed_radius.abs() <= 1e-12 {
                    return None;
                }
                let flip = if signed_radius < 0.0 { -1.0 } else { 1.0 };
                Some((
                    center,
                    cone.x_dir() * flip,
                    cone.y_dir() * flip,
                    signed_radius.abs(),
                ))
            };
            let (bottom_center, bx, by, br) = circle(v_lo)?;
            let (top_center, tx, ty, tr) = circle(v_hi)?;
            let bottom = loose_arc_side(bottom_center, bx, by, br, u_lo, u_hi)?;
            let top = loose_arc_side(top_center, tx, ty, tr, u_lo, u_hi)?;
            let right = loose_line_side(point(u_hi, v_lo)?, point(u_hi, v_hi)?)?;
            let left = loose_line_side(point(u_lo, v_lo)?, point(u_lo, v_hi)?)?;
            Some([bottom, right, top, left])
        }
        Surface::Sphere(sphere) => {
            let center = sphere.center();
            let radius = (point(0.0, 0.0)? - center).dot(&sphere.normal(0.0, 0.0));
            if !radius.is_finite() || radius <= 1e-12 {
                return None;
            }
            let bottom = loose_arc_side(
                center + sphere.z_dir() * (radius * ocad_math::deterministic::sin(v_lo)),
                sphere.x_dir(),
                sphere.y_dir(),
                radius * ocad_math::deterministic::cos(v_lo),
                u_lo,
                u_hi,
            )?;
            let top = loose_arc_side(
                center + sphere.z_dir() * (radius * ocad_math::deterministic::sin(v_hi)),
                sphere.x_dir(),
                sphere.y_dir(),
                radius * ocad_math::deterministic::cos(v_hi),
                u_lo,
                u_hi,
            )?;
            let right = loose_arc_side(
                center,
                radial(u_hi, &sphere.x_dir(), &sphere.y_dir()),
                sphere.z_dir(),
                radius,
                v_lo,
                v_hi,
            )?;
            let left = loose_arc_side(
                center,
                radial(u_lo, &sphere.x_dir(), &sphere.y_dir()),
                sphere.z_dir(),
                radius,
                v_lo,
                v_hi,
            )?;
            Some([bottom, right, top, left])
        }
        Surface::Torus(torus) => {
            let center = torus.center();
            let delta = (point(0.0, 0.0)? - torus.point(0.0, 0.0)).dot(&torus.normal(0.0, 0.0));
            let minor = torus.minor_radius() + delta;
            if !minor.is_finite() || minor <= 1e-12 {
                return None;
            }
            let major = torus.major_radius();
            let bottom = loose_arc_side(
                center + torus.z_dir() * (minor * ocad_math::deterministic::sin(v_lo)),
                torus.x_dir(),
                torus.y_dir(),
                major + minor * ocad_math::deterministic::cos(v_lo),
                u_lo,
                u_hi,
            )?;
            let top = loose_arc_side(
                center + torus.z_dir() * (minor * ocad_math::deterministic::sin(v_hi)),
                torus.x_dir(),
                torus.y_dir(),
                major + minor * ocad_math::deterministic::cos(v_hi),
                u_lo,
                u_hi,
            )?;
            let radial_hi = radial(u_hi, &torus.x_dir(), &torus.y_dir());
            let right = loose_arc_side(
                center + major * radial_hi,
                radial_hi,
                torus.z_dir(),
                minor,
                v_lo,
                v_hi,
            )?;
            let radial_lo = radial(u_lo, &torus.x_dir(), &torus.y_dir());
            let left = loose_arc_side(
                center + major * radial_lo,
                radial_lo,
                torus.z_dir(),
                minor,
                v_lo,
                v_hi,
            )?;
            Some([bottom, right, top, left])
        }
        Surface::Extrusion(extrusion) => {
            let profile = Curve3::Offset(Box::new(OffsetCurve3 {
                basis: extrusion.basis.clone(),
                distance: total_distance,
                ref_dir: extrusion.dir,
            }));
            let translate = |amount: f64| -> Curve3 {
                let t = Rigid3::new(Matrix3::identity(), extrusion.dir * amount);
                profile.transformed(&t)
            };
            let bottom = (translate(v_lo), (u_lo, u_hi));
            let top = (translate(v_hi), (u_lo, u_hi));
            let right = loose_line_side(point(u_hi, v_lo)?, point(u_hi, v_hi)?)?;
            let left = loose_line_side(point(u_lo, v_lo)?, point(u_lo, v_hi)?)?;
            Some([bottom, right, top, left])
        }
        Surface::Revolution(revolution) => {
            let surface_normal = |v: f64| -> Option<Vector3<f64>> {
                let du = revolution.u_derivative(0.0, v).ok()?;
                let dv = revolution.v_derivative(0.0, v).ok()?;
                let normal = du.cross(&dv);
                let unit = normal.try_normalize(1e-12)?;
                Some(unit)
            };
            let mid = 0.5 * (v_lo + v_hi);
            let tangent = revolution.basis.derivative(mid).ok()?;
            let ref_dir = surface_normal(mid)?.cross(&tangent).try_normalize(1e-12)?;
            for v in [v_lo, mid, v_hi] {
                let expected = surface_normal(v)?;
                let actual = revolution
                    .basis
                    .derivative(v)
                    .ok()?
                    .cross(&ref_dir)
                    .try_normalize(1e-12)?;
                if expected.dot(&actual) < 0.999 {
                    return None;
                }
            }
            let profile = Curve3::Offset(Box::new(OffsetCurve3 {
                basis: revolution.basis.clone(),
                distance: total_distance,
                ref_dir,
            }));
            let latitude = |v: f64| -> Option<(Curve3, (f64, f64))> {
                let p = point(0.0, v)?;
                let axial = (p - revolution.origin).dot(&revolution.dir);
                let center = revolution.origin + revolution.dir * axial;
                let radial = p - center;
                let radius = radial.norm();
                let xdir = radial.try_normalize(1e-12)?;
                let ydir = revolution.dir.cross(&xdir).try_normalize(1e-12)?;
                loose_arc_side(center, xdir, ydir, radius, u_lo, u_hi)
            };
            let bottom = latitude(v_lo)?;
            let top = latitude(v_hi)?;
            let right = (
                profile.transformed(&revolution_rigid(revolution.origin, revolution.dir, u_hi)),
                (v_lo, v_hi),
            );
            let left = (
                profile.transformed(&revolution_rigid(revolution.origin, revolution.dir, u_lo)),
                (v_lo, v_hi),
            );
            Some([bottom, right, top, left])
        }
        _ => None,
    }
}

/// Builds one loose face per patch of a `RECTANGULAR_COMPOSITE_SURFACE`.
fn add_composite_surface_faces(
    file: &MappedFile,
    record: &crate::geom::RectangularCompositeSurfaceRecord,
    t: &Tolerances,
    precision: f64,
    builder: &mut BodyBuilder,
    vertices: &mut LooseVertices,
    face_infos: &mut Vec<LooseFaceInfo>,
) -> Result<(), BrepError> {
    for row in &record.segments {
        for &patch_id in row {
            let Some(patch) = surface_patch_record(file, patch_id) else {
                continue;
            };
            add_bounded_surface_face(
                file,
                patch.parent_surface,
                t,
                precision,
                builder,
                vertices,
                face_infos,
            )?;
        }
    }
    Ok(())
}

/// Builds one loose face from a `CURVE_BOUNDED_SURFACE` record: the basis
/// surface, its composite boundary loops and the segment pcurves.
fn add_curve_bounded_face(
    file: &MappedFile,
    record: &crate::geom::CurveBoundedSurfaceRecord,
    t: &Tolerances,
    precision: f64,
    builder: &mut BodyBuilder,
    vertices: &mut LooseVertices,
    face_infos: &mut Vec<LooseFaceInfo>,
) -> Result<(), BrepError> {
    let surface = kernel_surface(file, record.basis_surface, &mut Vec::new())?;
    let window = file.surface_window(record.basis_surface);
    let flipped = file.model.surface_flipped(record.basis_surface);
    let transform = pcurve_parameter_transform(file, record.basis_surface);
    let mut loops = Vec::new();
    let mut outer_marks = Vec::new();
    let mut pcurves = Vec::new();
    for &boundary_id in &record.boundaries {
        let Some(composite) = composite_curve_record(file, boundary_id) else {
            continue;
        };
        let mut segments = Vec::new();
        collect_loose_boundary_segments(file, boundary_id, &mut segments);
        let mut uses = Vec::new();
        for (parent, same_sense) in segments {
            let Some(mapped) = file.model.curve(parent) else {
                continue;
            };
            let Some((curve, range, curve_forward)) = loose_curve_geometry(mapped) else {
                continue;
            };
            let edge = add_loose_edge(builder, vertices, curve, range, precision)?;
            let forward = if same_sense {
                curve_forward
            } else {
                !curve_forward
            };
            uses.push(EdgeUse {
                edge,
                sense: Sense::from_bool(forward),
            });
            for (_, pcurve) in loose_segment_pcurves(file, parent, record.basis_surface) {
                if let Some(scaled) = transform_pcurve(
                    &pcurve,
                    transform.0,
                    transform.1,
                    transform.2,
                    transform.3,
                    range,
                ) {
                    pcurves.push(PendingLoosePcurve {
                        edge,
                        curve: scaled,
                        range,
                        sense: None,
                    });
                }
            }
        }
        if uses.is_empty() {
            continue;
        }
        loops.push(Loop { uses });
        outer_marks.push(composite.outer);
    }
    if loops.is_empty() {
        if record.implicit_outer {
            if let Surface::Spline(spline) = &surface {
                add_natural_spline_face(
                    spline, window, flipped, t, precision, builder, vertices, face_infos,
                )?;
            }
        }
        return Ok(());
    }
    let mut outer = outer_marks;
    if !outer.iter().any(|&is_outer| is_outer) {
        if outer.len() == 1 {
            outer[0] = true;
        } else {
            let body = builder.peek();
            let mut best = 0;
            let mut best_area = -1.0;
            for (index, lp) in loops.iter().enumerate() {
                let area = loose_loop_area(body, lp);
                if area > best_area {
                    best_area = area;
                    best = index;
                }
            }
            outer[best] = true;
        }
    }
    let face_id = add_face_best_effort(builder, surface, !flipped, loops, t)?;
    if let Some(w) = window {
        builder
            .set_face_window(face_id, Some(w))
            .map_err(|e| BrepError::Rejected {
                entity: "face window",
                reason: e.to_string(),
            })?;
    }
    face_infos.push(LooseFaceInfo {
        face_id,
        outer,
        pcurves,
    });
    Ok(())
}

/// Adds one geometric-set element (recursively for nested sets): points,
/// curves (direct, trimmed, spline, polyline, composite), bounded surfaces
/// and curve-bounded surfaces.
#[allow(clippy::too_many_arguments)]
fn add_loose_element(
    file: &MappedFile,
    element: u64,
    t: &Tolerances,
    precision: f64,
    builder: &mut BodyBuilder,
    vertices: &mut LooseVertices,
    face_infos: &mut Vec<LooseFaceInfo>,
    depth: usize,
) -> Result<(), BrepError> {
    if depth > 8 {
        return Ok(());
    }
    if let Some(set) = geometric_set_record(file, element) {
        for &item in &set.elements {
            add_loose_element(
                file,
                item,
                t,
                precision,
                builder,
                vertices,
                face_infos,
                depth + 1,
            )?;
        }
        return Ok(());
    }
    if polyline_record(file, element).is_some() {
        add_loose_polyline(file, element, builder, vertices, precision)?;
        return Ok(());
    }
    if let Some(record) = curve_bounded_surface_record(file, element) {
        add_curve_bounded_face(file, record, t, precision, builder, vertices, face_infos)?;
        return Ok(());
    }
    if let Some(record) = rectangular_composite_surface_record(file, element) {
        add_composite_surface_faces(file, record, t, precision, builder, vertices, face_infos)?;
        return Ok(());
    }
    if composite_curve_record(file, element).is_some() {
        let mut segments = Vec::new();
        collect_loose_boundary_segments(file, element, &mut segments);
        for (parent, _) in segments {
            let Some(mapped) = file.model.curve(parent) else {
                continue;
            };
            let Some((curve, range, _)) = loose_curve_geometry(mapped) else {
                continue;
            };
            add_loose_edge(builder, vertices, curve, range, precision)?;
        }
        return Ok(());
    }
    if let Some(curve) = file.model.curve(element) {
        if let Some((curve3, range, _)) = loose_curve_geometry(curve) {
            add_loose_edge(builder, vertices, curve3, range, precision)?;
        }
        return Ok(());
    }
    if let Some(surface) = file.model.surface(element) {
        if file.surface_window(element).is_some() {
            add_bounded_surface_face(file, element, t, precision, builder, vertices, face_infos)?;
        } else if let MappedSurface::Spline(spline) = surface.clone() {
            add_natural_spline_face(
                &spline,
                None,
                file.model.surface_flipped(element),
                t,
                precision,
                builder,
                vertices,
                face_infos,
            )?;
        }
        return Ok(());
    }
    if let Some(MappedPoint::P3(point)) = file.model.point(element) {
        let _ = vertices.vertex(builder, *point);
    }
    Ok(())
}

/// Builds one loose body from a `GEOMETRIC_CURVE_SET` / `GEOMETRIC_SET`:
/// curves become edges, points vertices and bounded/curve-bounded surfaces
/// faces, all welded in one body without shells or solids. A set with no
/// convertible element yields `None`.
fn geometric_set_body(
    file: &MappedFile,
    set_id: u64,
    t: &Tolerances,
) -> Result<Option<Body>, BrepError> {
    geometric_set_model_body(file, set_id, t, 0)
}

fn geometric_set_model_body(
    file: &MappedFile,
    set_id: u64,
    t: &Tolerances,
    depth: usize,
) -> Result<Option<Body>, BrepError> {
    if depth > 8 {
        return Ok(None);
    }
    if let Some(replica) = geometric_set_replica_record(file, set_id) {
        let Some(parent) = geometric_set_model_body(file, replica.parent_set, t, depth + 1)? else {
            return Ok(None);
        };
        return Ok(Some(replica_body(
            &parent,
            &replica.transform,
            replica.scale,
        )?));
    }
    let set = geometric_set_record(file, set_id).ok_or(BrepError::Missing("geometric set"))?;
    let precision = t.linear.max(file.uncertainty_mm.unwrap_or(0.0));
    let weld = t.linear.max(1e-6);
    let mut builder = BodyBuilder::new();
    let mut vertices = LooseVertices::new(weld);
    let mut face_infos: Vec<LooseFaceInfo> = Vec::new();
    for &element in &set.elements {
        add_loose_element(
            file,
            element,
            t,
            precision,
            &mut builder,
            &mut vertices,
            &mut face_infos,
            0,
        )?;
    }
    if face_infos.is_empty() {
        let body = builder.build();
        if body.topo().len_vertices() == 0
            && body.topo().len_edges() == 0
            && body.topo().len_faces() == 0
        {
            return Ok(None);
        }
        return Ok(Some(body));
    }
    Ok(Some(finalize_loose_face_body(builder, &face_infos, t)?))
}

fn finalize_loose_face_body(
    builder: BodyBuilder,
    face_infos: &[LooseFaceInfo],
    t: &Tolerances,
) -> Result<Body, BrepError> {
    let mut built = builder.build();
    for info in face_infos {
        for pending in &info.pcurves {
            built
                .add_face_pcurve(
                    info.face_id,
                    Pcurve {
                        edge: pending.edge,
                        curve: pending.curve.clone(),
                        range: pending.range,
                        sense: pending.sense,
                    },
                )
                .map_err(|_| BrepError::Rejected {
                    entity: "pcurve",
                    reason: "loose face pcurve edge is missing".to_string(),
                })?;
        }
    }
    let mut oriented = BodyBuilder::new();
    let topo = built.topo();
    for index in 0..topo.len_vertices() {
        let point = built
            .point(VertexId(index as u32))
            .map_err(|_| BrepError::Missing("vertex"))?;
        oriented.add_vertex(point);
    }
    for index in 0..topo.len_edges() {
        let edge = EdgeId(index as u32);
        let geometry = built
            .edge(edge)
            .map_err(|_| BrepError::Missing("edge"))?
            .clone();
        let (start, end) = (
            topo.edge_start(edge)
                .ok_or(BrepError::Missing("edge start"))?,
            topo.edge_end(edge).ok_or(BrepError::Missing("edge end"))?,
        );
        if geometry.degenerated {
            let edge_tolerance = Tolerances {
                linear: geometry.tolerance,
                angular: t.angular,
            };
            oriented
                .add_degenerated_edge(start, &edge_tolerance)
                .map_err(|e| BrepError::Rejected {
                    entity: "degenerated edge",
                    reason: e.to_string(),
                })?;
        } else {
            oriented
                .add_edge_unchecked(
                    geometry.curve,
                    geometry.range,
                    start,
                    end,
                    geometry.tolerance,
                )
                .map_err(|e| BrepError::Rejected {
                    entity: "edge",
                    reason: e.to_string(),
                })?;
        }
    }
    for (slot, info) in face_infos.iter().enumerate() {
        let face_id = FaceId(slot as u32);
        let geometry = built
            .face(face_id)
            .map_err(|_| BrepError::Missing("face"))?
            .clone();
        let loops = match ocad_topoalgo::orient_face_loops(&built, face_id, &info.outer) {
            Ok(loops) => loops,
            Err(_) => built
                .topo()
                .face_loops(face_id)
                .map(|loops| loops.to_vec())
                .unwrap_or_default(),
        };
        let final_face =
            add_face_best_effort(&mut oriented, geometry.surface, geometry.sense, loops, t)?;
        if let Some(window) = geometry.window {
            oriented
                .set_face_window(final_face, Some(window))
                .map_err(|_| BrepError::Rejected {
                    entity: "face window",
                    reason: "could not attach the trimmed-surface window".to_string(),
                })?;
        }
        oriented
            .set_face_outer(final_face, info.outer.clone())
            .map_err(|_| BrepError::Rejected {
                entity: "face bounds",
                reason: "outer bound flags do not match the face loops".to_string(),
            })?;
        for pending in &info.pcurves {
            oriented
                .add_face_pcurve_with_sense(
                    final_face,
                    pending.edge,
                    pending.curve.clone(),
                    pending.range,
                    pending.sense,
                )
                .map_err(|e| BrepError::Rejected {
                    entity: "pcurve",
                    reason: e.to_string(),
                })?;
        }
    }
    Ok(oriented.build())
}

/// Appends the triangles of one tessellated face record to `out`, resolving
/// each corner through its coordinates list. Missing references or
/// out-of-range corners drop the triangle rather than the whole shape.
/// Cubic Bezier triangles are sampled on a fixed barycentric lattice.
fn collect_tessellated_face(file: &MappedFile, face_id: u64, out: &mut Vec<[Point3<f64>; 3]>) {
    let Some(face) = tessellated_face_record(file, face_id) else {
        return;
    };
    let Some(coords) = coordinates_list_record(file, face.coordinates) else {
        return;
    };
    for triangle in &face.triangles {
        let [a, b, c] = triangle.map(|index| index as usize);
        if a >= coords.points.len() || b >= coords.points.len() || c >= coords.points.len() {
            continue;
        }
        out.push([coords.points[a], coords.points[b], coords.points[c]]);
    }
    for controls in &face.cubic_triangles {
        let mut points = [Point3::origin(); 10];
        let mut valid = true;
        for (slot, &index) in controls.iter().enumerate() {
            let Some(&point) = coords.points.get(index as usize) else {
                valid = false;
                break;
            };
            points[slot] = point;
        }
        if valid {
            sample_cubic_bezier_triangle(points, out);
        }
    }
}

/// Splits one cubic Bezier triangle into linear triangles by evaluating the
/// cubic patch at a fixed triangular lattice of parameter values.
fn sample_cubic_bezier_triangle(control: [Point3<f64>; 10], out: &mut Vec<[Point3<f64>; 3]>) {
    const DIVISIONS: usize = 4;
    let eval = |u: f64, v: f64| -> Point3<f64> {
        let w = 1.0 - u - v;
        let weights = [
            w * w * w,
            u * u * u,
            v * v * v,
            3.0 * w * w * u,
            3.0 * w * u * u,
            3.0 * u * u * v,
            3.0 * u * v * v,
            3.0 * w * v * v,
            3.0 * w * w * v,
            6.0 * u * v * w,
        ];
        let mut point = Point3::origin();
        for (weight, p) in weights.iter().zip(control.iter()) {
            point += p.coords * *weight;
        }
        point
    };
    let n = DIVISIONS;
    let mut grid = [[Point3::origin(); DIVISIONS + 1]; DIVISIONS + 1];
    for (i, row) in grid.iter_mut().enumerate() {
        for (j, cell) in row.iter_mut().enumerate().take(n - i + 1) {
            *cell = eval(i as f64 / n as f64, j as f64 / n as f64);
        }
    }
    for (i, row) in grid.iter().enumerate().take(n) {
        for (j, &p00) in row.iter().enumerate().take(n - i) {
            let p10 = grid[i + 1][j];
            let p01 = grid[i][j + 1];
            out.push([p00, p10, p01]);
            if i + j + 2 <= n {
                out.push([p10, grid[i + 1][j + 1], p01]);
            }
        }
    }
}

/// Welds one tessellated point to an existing vertex within `tolerance`, or
/// appends a new one and returns its index.
fn welded_tessellated_vertex(
    points: &mut Vec<Point3<f64>>,
    point: Point3<f64>,
    tolerance: f64,
) -> u32 {
    if let Some(index) = points
        .iter()
        .position(|existing| (*existing - point).norm() <= tolerance)
    {
        return index as u32;
    }
    points.push(point);
    (points.len() - 1) as u32
}

/// Builds a faceted body from one tessellated shape item
/// (`TESSELLATED_SOLID` / `TESSELLATED_SHELL`) or directly from one
/// `TRIANGULATED_FACE` / `COMPLEX_TRIANGULATED_FACE`: every triangle becomes
/// a planar face sharing welded vertices and edges with its neighbours, and
/// a solid wraps the shell when the item is a tessellated solid. The
/// references convert tessellated solids into faceted B-rep solids the same
/// way; native tessellated write-back lives in the writer.
fn tessellated_body(
    file: &MappedFile,
    item_id: u64,
    t: &Tolerances,
) -> Result<Option<Body>, BrepError> {
    let mut raw_triangles: Vec<[Point3<f64>; 3]> = Vec::new();
    let solid = if let Some(shape) = tessellated_shape_record(file, item_id) {
        for &item in &shape.items {
            collect_tessellated_face(file, item, &mut raw_triangles);
        }
        shape.solid
    } else if tessellated_face_record(file, item_id).is_some() {
        collect_tessellated_face(file, item_id, &mut raw_triangles);
        false
    } else {
        return Ok(None);
    };
    if raw_triangles.is_empty() {
        return Ok(None);
    }
    let precision = t.linear.max(file.uncertainty_mm.unwrap_or(0.0));
    let weld = t.linear.max(1e-6);
    let mut points: Vec<Point3<f64>> = Vec::new();
    let mut triangles: Vec<[u32; 3]> = Vec::new();
    let mut seen: BTreeSet<[u32; 3]> = BTreeSet::new();
    for triangle in raw_triangles {
        let welded = [
            welded_tessellated_vertex(&mut points, triangle[0], weld),
            welded_tessellated_vertex(&mut points, triangle[1], weld),
            welded_tessellated_vertex(&mut points, triangle[2], weld),
        ];
        if welded[0] == welded[1] || welded[1] == welded[2] || welded[0] == welded[2] {
            continue;
        }
        let [a, b, c] = welded.map(|index| points[index as usize]);
        let area = (b - a).cross(&(c - a)).norm();
        if !area.is_finite() || area <= 1e-14 {
            continue;
        }
        let mut key = welded;
        key.sort_unstable();
        if !seen.insert(key) {
            continue;
        }
        triangles.push(welded);
    }
    if triangles.is_empty() {
        return Ok(None);
    }
    if solid {
        // A closed mesh wound inside out is turned outward as a whole.
        let volume: f64 = triangles
            .iter()
            .map(|triangle| {
                let a = points[triangle[0] as usize].coords;
                let b = points[triangle[1] as usize].coords;
                let c = points[triangle[2] as usize].coords;
                a.dot(&b.cross(&c))
            })
            .sum::<f64>()
            / 6.0;
        if volume < 0.0 {
            for triangle in &mut triangles {
                triangle.swap(1, 2);
            }
        }
    }
    let mut builder = BodyBuilder::new();
    for &point in &points {
        let _ = builder.add_vertex(point);
    }
    let mut edge_map: BTreeMap<(u32, u32), EdgeId> = BTreeMap::new();
    let mut faces: Vec<FaceId> = Vec::new();
    for triangle in &triangles {
        let p0 = points[triangle[0] as usize];
        let p1 = points[triangle[1] as usize];
        let p2 = points[triangle[2] as usize];
        let cross = (p1 - p0).cross(&(p2 - p0));
        let length = cross.norm();
        if !length.is_finite() || length <= 1e-14 {
            continue;
        }
        let normal = cross / length;
        let along = p1 - p0;
        let along_norm = along.norm();
        if !along_norm.is_finite() || along_norm <= 1e-14 {
            continue;
        }
        let u_dir = along / along_norm;
        let v_dir = normal.cross(&u_dir);
        let Ok(plane) = ocad_geom::Plane::try_new(p0, u_dir, v_dir) else {
            continue;
        };
        let cycle = [triangle[0], triangle[1], triangle[2], triangle[0]];
        let mut uses = Vec::with_capacity(3);
        let mut failed = false;
        for k in 0..3 {
            let (from, to) = (cycle[k], cycle[k + 1]);
            let key = (from.min(to), from.max(to));
            let edge = if let Some(&edge) = edge_map.get(&key) {
                edge
            } else {
                let pa = points[key.0 as usize];
                let pb = points[key.1 as usize];
                let delta = pb - pa;
                let span = delta.norm();
                if !span.is_finite() || span <= 1e-14 {
                    failed = true;
                    break;
                }
                let Ok(line) = Line3::try_new(pa, delta / span) else {
                    failed = true;
                    break;
                };
                let edge = builder
                    .add_edge_unchecked(
                        Curve3::Line(line),
                        (0.0, span),
                        VertexId(key.0),
                        VertexId(key.1),
                        precision,
                    )
                    .map_err(|e| BrepError::Rejected {
                        entity: "tessellated edge",
                        reason: e.to_string(),
                    })?;
                edge_map.insert(key, edge);
                edge
            };
            uses.push(EdgeUse {
                edge,
                sense: Sense::from_bool(from == key.0 && to == key.1),
            });
        }
        if failed || uses.len() != 3 {
            continue;
        }
        let face = builder.add_face_unchecked(Surface::Plane(plane), true, vec![Loop { uses }], t);
        faces.push(face);
    }
    if faces.is_empty() {
        return Ok(None);
    }
    let face_uses: Vec<FaceUse> = faces
        .into_iter()
        .map(|face| FaceUse {
            face,
            sense: Sense::Forward,
        })
        .collect();
    let shell = builder
        .add_shell(face_uses, t)
        .map_err(|e| BrepError::Rejected {
            entity: "tessellated shell",
            reason: e.to_string(),
        })?;
    if solid {
        builder.add_solid(shell).map_err(|e| BrepError::Rejected {
            entity: "tessellated solid",
            reason: e.to_string(),
        })?;
    }
    Ok(Some(builder.build()))
}

enum CsgValue {
    Solid(Body),
    PlaneHalfSpace { plane: Plane, keep_positive: bool },
}

/// Evaluates one CSG primitive or boolean result into a solid body.
/// References to primitives or boolean results outside the CSG records
/// resolve through the same recursion; missing or unsupported operands and
/// unbounded half-spaces yield `None` rather than a partial body. A bounded
/// operand intersected or differenced with a planar half-space is clipped
/// by a plane-aligned box on the requested side.
pub fn csg_body(
    file: &MappedFile,
    item_id: u64,
    t: &Tolerances,
) -> Result<Option<Body>, BrepError> {
    Ok(
        match csg_item_value(file, item_id, t, &mut Vec::new(), 0)? {
            Some(CsgValue::Solid(body)) => Some(body),
            _ => None,
        },
    )
}

const CSG_MAX_DEPTH: usize = 64;

fn csg_item_value(
    file: &MappedFile,
    item_id: u64,
    t: &Tolerances,
    stack: &mut Vec<u64>,
    depth: usize,
) -> Result<Option<CsgValue>, BrepError> {
    if depth > CSG_MAX_DEPTH {
        return Err(BrepError::Rejected {
            entity: "csg",
            reason: "CSG tree depth limit reached".into(),
        });
    }
    if let Some(primitive) = csg_primitive_record(file, item_id) {
        if let CsgPrimitiveShape::HalfSpace {
            agreement_flag,
            enclosure: None,
        } = &primitive.shape
        {
            let CsgPrimitivePlacement::Surface(surface) = primitive.placement else {
                return Ok(None);
            };
            let Some(MappedSurface::Plane(plane)) = file.model.surface(surface) else {
                return Ok(None);
            };
            return Ok(Some(CsgValue::PlaneHalfSpace {
                plane: plane.clone(),
                keep_positive: !agreement_flag,
            }));
        }
        return Ok(csg_primitive_body(file, primitive, t)?.map(CsgValue::Solid));
    }
    let Some(result) = boolean_result_record(file, item_id) else {
        return Ok(None);
    };
    if stack.contains(&item_id) {
        return Err(BrepError::Rejected {
            entity: "csg boolean result",
            reason: "cyclic CSG operand chain".into(),
        });
    }
    stack.push(item_id);
    let first = csg_item_value(file, result.first_operand, t, stack, depth + 1)?;
    let second = csg_item_value(file, result.second_operand, t, stack, depth + 1)?;
    stack.pop();
    let (Some(first), Some(second)) = (first, second) else {
        return Ok(None);
    };
    csg_boolean_value(result.operator, first, second, t)
}

fn csg_boolean_value(
    operator: BooleanOperator,
    first: CsgValue,
    second: CsgValue,
    t: &Tolerances,
) -> Result<Option<CsgValue>, BrepError> {
    match (first, second) {
        (CsgValue::Solid(a), CsgValue::Solid(b)) => {
            let op = match operator {
                BooleanOperator::Union => ocad_modeling::BoolOp::Fuse,
                BooleanOperator::Intersection => ocad_modeling::BoolOp::Common,
                BooleanOperator::Difference => ocad_modeling::BoolOp::Cut,
            };
            let body =
                ocad_modeling::boolean(op, &a, &b, t).map_err(|error| BrepError::Rejected {
                    entity: "csg boolean result",
                    reason: error.to_string(),
                })?;
            Ok(Some(CsgValue::Solid(body)))
        }
        (
            CsgValue::Solid(body),
            CsgValue::PlaneHalfSpace {
                plane,
                keep_positive,
            },
        ) => match operator {
            BooleanOperator::Union => Ok(None),
            BooleanOperator::Intersection => {
                Ok(clip_body_to_half_space(&body, &plane, keep_positive, t)?.map(CsgValue::Solid))
            }
            BooleanOperator::Difference => {
                Ok(clip_body_to_half_space(&body, &plane, !keep_positive, t)?.map(CsgValue::Solid))
            }
        },
        (
            CsgValue::PlaneHalfSpace {
                plane,
                keep_positive,
            },
            CsgValue::Solid(body),
        ) => match operator {
            BooleanOperator::Intersection => {
                Ok(clip_body_to_half_space(&body, &plane, keep_positive, t)?.map(CsgValue::Solid))
            }
            BooleanOperator::Union | BooleanOperator::Difference => Ok(None),
        },
        (CsgValue::PlaneHalfSpace { .. }, CsgValue::PlaneHalfSpace { .. }) => Ok(None),
    }
}

fn csg_primitive_body(
    file: &MappedFile,
    primitive: &CsgPrimitiveRecord,
    t: &Tolerances,
) -> Result<Option<Body>, BrepError> {
    match (&primitive.placement, &primitive.shape) {
        (
            CsgPrimitivePlacement::Axis1(position),
            CsgPrimitiveShape::RightCircularCylinder {
                height_mm,
                radius_mm,
            },
        ) => {
            let frame = csg_axis1_frame(file, *position)?;
            if !(*radius_mm > 0.0 && *height_mm > 0.0) {
                return Err(BrepError::Rejected {
                    entity: "csg cylinder",
                    reason: "cylinder needs positive radius and height".into(),
                });
            }
            let base =
                ocad_build::prim::cylinder_solid(*radius_mm, *height_mm).map_err(|error| {
                    BrepError::Rejected {
                        entity: "csg cylinder",
                        reason: error.to_string(),
                    }
                })?;
            let transform = Rigid3::new(frame.rotation, frame.origin.coords);
            Ok(Some(transformed_body(&base, &transform)))
        }
        (
            CsgPrimitivePlacement::Axis1(position),
            CsgPrimitiveShape::RightCircularCone {
                height_mm,
                radius_mm,
                semi_angle_rad,
            },
        ) => {
            let frame = csg_axis1_frame(file, *position)?;
            if !semi_angle_rad.is_finite()
                || *semi_angle_rad <= 0.0
                || *semi_angle_rad >= std::f64::consts::FRAC_PI_2
                || *radius_mm < 0.0
                || *height_mm <= 0.0
            {
                return Err(BrepError::Rejected {
                    entity: "csg cone",
                    reason: "cone parameters are out of range".into(),
                });
            }
            let base_radius = radius_mm + height_mm * semi_angle_rad.tan();
            if !base_radius.is_finite() || base_radius <= *radius_mm {
                return Err(BrepError::Rejected {
                    entity: "csg cone",
                    reason: "cone base radius is degenerate".into(),
                });
            }
            let base = ocad_build::prim::cone_solid(base_radius, *radius_mm, *height_mm).map_err(
                |error| BrepError::Rejected {
                    entity: "csg cone",
                    reason: error.to_string(),
                },
            )?;
            // The schema places the axis origin at the truncated top face
            // (or apex); the local cone builder puts its top face at
            // z = height.
            let translation = frame.origin.coords - frame.direction * *height_mm;
            let transform = Rigid3::new(frame.rotation, translation);
            Ok(Some(transformed_body(&base, &transform)))
        }
        (
            CsgPrimitivePlacement::Axis1(position),
            CsgPrimitiveShape::Torus {
                major_radius_mm,
                minor_radius_mm,
            },
        ) => {
            let frame = csg_axis1_frame(file, *position)?;
            let base = ocad_build::prim::torus_solid(*major_radius_mm, *minor_radius_mm).map_err(
                |error| BrepError::Rejected {
                    entity: "csg torus",
                    reason: error.to_string(),
                },
            )?;
            let transform = Rigid3::new(frame.rotation, frame.origin.coords);
            Ok(Some(transformed_body(&base, &transform)))
        }
        (CsgPrimitivePlacement::Point(center_id), CsgPrimitiveShape::Sphere { radius_mm }) => {
            let Some(MappedPoint::P3(center)) = file.model.point(*center_id) else {
                return Err(BrepError::Missing("csg sphere centre"));
            };
            let base = ocad_build::prim::sphere_solid(*radius_mm).map_err(|error| {
                BrepError::Rejected {
                    entity: "csg sphere",
                    reason: error.to_string(),
                }
            })?;
            let transform = Rigid3::new(Matrix3::identity(), center.coords);
            Ok(Some(transformed_body(&base, &transform)))
        }
        (CsgPrimitivePlacement::Axis2(position), CsgPrimitiveShape::Block { x_mm, y_mm, z_mm }) => {
            let frame = file
                .model
                .frame(*position)
                .ok_or(BrepError::Missing("csg primitive frame"))?;
            let base = ocad_build::prim::box_solid([0.0, 0.0, 0.0], *x_mm, *y_mm, *z_mm).map_err(
                |error| BrepError::Rejected {
                    entity: "csg block",
                    reason: error.to_string(),
                },
            )?;
            let transform = crate::assembly::Rigid3::from_frame(frame).to_math();
            Ok(Some(transformed_body(&base, &transform)))
        }
        (
            CsgPrimitivePlacement::Axis2(position),
            CsgPrimitiveShape::RightAngularWedge {
                x_mm,
                y_mm,
                z_mm,
                ltx_mm,
            },
        ) => {
            let frame = file
                .model
                .frame(*position)
                .ok_or(BrepError::Missing("csg primitive frame"))?;
            let base =
                ocad_build::prim::wedge_solid(*x_mm, *y_mm, *z_mm, *ltx_mm).map_err(|error| {
                    BrepError::Rejected {
                        entity: "csg wedge",
                        reason: error.to_string(),
                    }
                })?;
            let transform = crate::assembly::Rigid3::from_frame(frame).to_math();
            Ok(Some(transformed_body(&base, &transform)))
        }
        (
            CsgPrimitivePlacement::Axis2(position),
            CsgPrimitiveShape::RectangularPyramid {
                x_mm,
                y_mm,
                height_mm,
            },
        ) => {
            let frame = file
                .model
                .frame(*position)
                .ok_or(BrepError::Missing("csg primitive frame"))?;
            if !(x_mm.is_finite()
                && y_mm.is_finite()
                && height_mm.is_finite()
                && *x_mm > 0.0
                && *y_mm > 0.0
                && *height_mm > 0.0)
            {
                return Err(BrepError::Rejected {
                    entity: "csg rectangular pyramid",
                    reason: "pyramid needs positive extents".into(),
                });
            }
            let local = [
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(*x_mm, 0.0, 0.0),
                Point3::new(*x_mm, *y_mm, 0.0),
                Point3::new(0.0, *y_mm, 0.0),
                Point3::new(0.5 * *x_mm, 0.5 * *y_mm, *height_mm),
            ];
            let faces = [
                vec![0, 1, 2, 3],
                vec![0, 1, 4],
                vec![1, 2, 4],
                vec![2, 3, 4],
                vec![3, 0, 4],
            ];
            let base = polyhedral_solid(&local, &faces, t, "csg rectangular pyramid")?;
            let transform = crate::assembly::Rigid3::from_frame(frame).to_math();
            Ok(Some(transformed_body(&base, &transform)))
        }
        (CsgPrimitivePlacement::World, CsgPrimitiveShape::Tetrahedron { points_mm }) => {
            if points_mm.len() != 4 {
                return Err(BrepError::Rejected {
                    entity: "csg tetrahedron",
                    reason: "tetrahedron needs four points".into(),
                });
            }
            let faces = [vec![0, 1, 2], vec![0, 1, 3], vec![0, 2, 3], vec![1, 2, 3]];
            Ok(Some(polyhedral_solid(
                points_mm,
                &faces,
                t,
                "csg tetrahedron",
            )?))
        }
        (CsgPrimitivePlacement::World, CsgPrimitiveShape::ConvexHexahedron { points_mm }) => {
            if points_mm.len() != 8 {
                return Err(BrepError::Rejected {
                    entity: "csg convex hexahedron",
                    reason: "convex hexahedron needs eight points".into(),
                });
            }
            let faces = [
                vec![0, 1, 2, 3],
                vec![4, 5, 6, 7],
                vec![0, 3, 7, 4],
                vec![3, 2, 6, 7],
                vec![2, 1, 5, 6],
                vec![0, 4, 5, 1],
            ];
            Ok(Some(polyhedral_solid(
                points_mm,
                &faces,
                t,
                "csg convex hexahedron",
            )?))
        }
        (
            CsgPrimitivePlacement::Axis2(position),
            CsgPrimitiveShape::Ellipsoid {
                semi_axis_1_mm,
                semi_axis_2_mm,
                semi_axis_3_mm,
            },
        ) => {
            let frame = file
                .model
                .frame(*position)
                .ok_or(BrepError::Missing("csg primitive frame"))?;
            let base = ocad_build::prim::ellipsoid_solid(
                *semi_axis_1_mm,
                *semi_axis_2_mm,
                *semi_axis_3_mm,
            )
            .map_err(|error| BrepError::Rejected {
                entity: "csg ellipsoid",
                reason: error.to_string(),
            })?;
            let transform = crate::assembly::Rigid3::from_frame(frame).to_math();
            Ok(Some(transformed_body(&base, &transform)))
        }
        (
            CsgPrimitivePlacement::Axis2(position),
            CsgPrimitiveShape::EccentricCone {
                semi_axis_1_mm,
                semi_axis_2_mm,
                height_mm,
                x_offset_mm,
                y_offset_mm,
                ratio,
            },
        ) => {
            let frame = file
                .model
                .frame(*position)
                .ok_or(BrepError::Missing("csg primitive frame"))?;
            let base = ocad_build::prim::eccentric_cone_solid(
                *semi_axis_1_mm,
                *semi_axis_2_mm,
                *height_mm,
                *x_offset_mm,
                *y_offset_mm,
                *ratio,
            )
            .map_err(|error| BrepError::Rejected {
                entity: "csg eccentric cone",
                reason: error.to_string(),
            })?;
            let transform = crate::assembly::Rigid3::from_frame(frame).to_math();
            Ok(Some(transformed_body(&base, &transform)))
        }
        (
            CsgPrimitivePlacement::Surface(surface),
            CsgPrimitiveShape::HalfSpace {
                agreement_flag,
                enclosure: Some(enclosure),
            },
        ) => {
            let Some(MappedSurface::Plane(plane)) = file.model.surface(*surface) else {
                return Ok(None);
            };
            let Some(MappedPoint::P3(corner)) = file.model.point(enclosure.corner) else {
                return Err(BrepError::Missing("half-space enclosure corner"));
            };
            if !(enclosure.x_mm > 0.0
                && enclosure.y_mm > 0.0
                && enclosure.z_mm > 0.0
                && enclosure.x_mm.is_finite()
                && enclosure.y_mm.is_finite()
                && enclosure.z_mm.is_finite())
            {
                return Err(BrepError::Rejected {
                    entity: "csg half-space",
                    reason: "half-space enclosure is degenerate".into(),
                });
            }
            let base = ocad_build::prim::box_solid(
                [0.0, 0.0, 0.0],
                enclosure.x_mm,
                enclosure.y_mm,
                enclosure.z_mm,
            )
            .map_err(|error| BrepError::Rejected {
                entity: "csg half-space",
                reason: error.to_string(),
            })?;
            let transform = Rigid3::new(Matrix3::identity(), corner.coords);
            let boxed = transformed_body(&base, &transform);
            clip_body_to_half_space(&boxed, plane, !agreement_flag, t)
        }
        (
            _,
            CsgPrimitiveShape::HalfSpace {
                enclosure: None, ..
            },
        ) => Ok(None),
        _ => Err(BrepError::Rejected {
            entity: "csg primitive",
            reason: "placement does not match primitive kind".into(),
        }),
    }
}

/// Builds one closed planar-faced convex polyhedron from world points and
/// face cycles. Each face is oriented outward relative to the point centroid;
/// shared edges keep one canonical lower-index-to-higher-index direction.
fn polyhedral_solid(
    points: &[Point3<f64>],
    faces: &[Vec<usize>],
    t: &Tolerances,
    entity: &'static str,
) -> Result<Body, BrepError> {
    if points.len() < 4 || faces.len() < 4 {
        return Err(BrepError::Rejected {
            entity,
            reason: "polyhedron needs at least four points and faces".into(),
        });
    }
    if points
        .iter()
        .any(|point| !point.iter().all(|value| value.is_finite()))
    {
        return Err(BrepError::Rejected {
            entity,
            reason: "polyhedron point is not finite".into(),
        });
    }
    let centroid = points
        .iter()
        .fold(Vector3::zeros(), |sum, point| sum + point.coords)
        / points.len() as f64;
    let mut builder = BodyBuilder::new();
    for point in points {
        let _ = builder.add_vertex(*point);
    }
    let precision = t.linear.max(1e-9);
    let mut edge_map: BTreeMap<(usize, usize), EdgeId> = BTreeMap::new();
    let mut face_ids = Vec::with_capacity(faces.len());
    for face in faces {
        if face.len() < 3 {
            return Err(BrepError::Rejected {
                entity,
                reason: "polyhedron face has fewer than three corners".into(),
            });
        }
        let mut loop_points = Vec::with_capacity(face.len());
        for &index in face {
            let Some(point) = points.get(index) else {
                return Err(BrepError::Rejected {
                    entity,
                    reason: "polyhedron face index out of range".into(),
                });
            };
            loop_points.push((index, *point));
        }
        let origin = loop_points[0].1;
        let mut normal = Vector3::zeros();
        for index in 0..loop_points.len() {
            let a = loop_points[index].1 - origin;
            let b = loop_points[(index + 1) % loop_points.len()].1 - origin;
            normal += a.cross(&b);
        }
        let norm = normal.norm();
        if !norm.is_finite() || norm <= 1e-14 {
            return Err(BrepError::Rejected {
                entity,
                reason: "polyhedron face is degenerate".into(),
            });
        }
        let mut normal = normal / norm;
        let face_center = loop_points
            .iter()
            .fold(Vector3::zeros(), |sum, (_, point)| sum + point.coords)
            / loop_points.len() as f64;
        if normal.dot(&(face_center - centroid)) < 0.0 {
            loop_points.reverse();
            normal = -normal;
        }
        let origin = loop_points[0].1;
        let along = loop_points[1].1 - origin;
        let along_norm = along.norm();
        if !along_norm.is_finite() || along_norm <= 1e-14 {
            return Err(BrepError::Rejected {
                entity,
                reason: "polyhedron face edge is degenerate".into(),
            });
        }
        let u_dir = along / along_norm;
        let v_dir = normal.cross(&u_dir);
        let v_norm = v_dir.norm();
        if !v_norm.is_finite() || v_norm <= 1e-14 {
            return Err(BrepError::Rejected {
                entity,
                reason: "polyhedron face frame is degenerate".into(),
            });
        }
        let plane =
            Plane::try_new(origin, u_dir, v_dir / v_norm).map_err(|_| BrepError::Rejected {
                entity,
                reason: "polyhedron face plane did not validate".into(),
            })?;
        let mut uses = Vec::with_capacity(loop_points.len());
        for index in 0..loop_points.len() {
            let from = loop_points[index].0;
            let to = loop_points[(index + 1) % loop_points.len()].0;
            if from == to {
                return Err(BrepError::Rejected {
                    entity,
                    reason: "polyhedron face repeats a corner".into(),
                });
            }
            let key = (from.min(to), from.max(to));
            let edge = if let Some(&edge) = edge_map.get(&key) {
                edge
            } else {
                let pa = points[key.0];
                let pb = points[key.1];
                let delta = pb - pa;
                let span = delta.norm();
                if !span.is_finite() || span <= 1e-14 {
                    return Err(BrepError::Rejected {
                        entity,
                        reason: "polyhedron edge is degenerate".into(),
                    });
                }
                let line = Line3::try_new(pa, delta / span).map_err(|_| BrepError::Rejected {
                    entity,
                    reason: "polyhedron edge line did not validate".into(),
                })?;
                let edge = builder
                    .add_edge_unchecked(
                        Curve3::Line(line),
                        (0.0, span),
                        VertexId(key.0 as u32),
                        VertexId(key.1 as u32),
                        precision,
                    )
                    .map_err(|error| BrepError::Rejected {
                        entity,
                        reason: error.to_string(),
                    })?;
                edge_map.insert(key, edge);
                edge
            };
            uses.push(EdgeUse {
                edge,
                sense: Sense::from_bool(from < to),
            });
        }
        let face = builder.add_face_unchecked(Surface::Plane(plane), true, vec![Loop { uses }], t);
        face_ids.push(face);
    }
    let face_uses: Vec<FaceUse> = face_ids
        .into_iter()
        .map(|face| FaceUse {
            face,
            sense: Sense::Forward,
        })
        .collect();
    let shell = builder
        .add_shell(face_uses, t)
        .map_err(|error| BrepError::Rejected {
            entity,
            reason: error.to_string(),
        })?;
    builder
        .add_solid(shell)
        .map_err(|error| BrepError::Rejected {
            entity,
            reason: error.to_string(),
        })?;
    Ok(builder.build())
}

struct CsgAxis1Frame {
    origin: Point3<f64>,
    direction: Vector3<f64>,
    rotation: Matrix3<f64>,
}

fn csg_axis1_frame(file: &MappedFile, position: u64) -> Result<CsgAxis1Frame, BrepError> {
    let frame = file
        .model
        .axis1(position)
        .ok_or(BrepError::Missing("csg primitive axis"))?;
    let direction = frame.dir;
    if !direction.iter().all(|value| value.is_finite()) || direction.norm() < 0.5 {
        return Err(BrepError::Rejected {
            entity: "csg primitive",
            reason: "degenerate axis direction".into(),
        });
    }
    let direction = direction.normalize();
    Ok(CsgAxis1Frame {
        origin: frame.origin,
        direction,
        rotation: csg_axis_rotation(&direction),
    })
}

/// Clips `body` to one side of `plane` through a plane-aligned box
/// covering the body's conservative bounds and a boolean intersection.
/// `keep_positive` keeps the side the plane normal points into.
fn clip_body_to_half_space(
    body: &Body,
    plane: &Plane,
    keep_positive: bool,
    t: &Tolerances,
) -> Result<Option<Body>, BrepError> {
    let Some((min, max)) = csg_clip_bounds(body, t) else {
        return Ok(None);
    };
    let u = plane.u_dir();
    let v = plane.v_dir();
    let n = plane.normal();
    let mut u0 = f64::INFINITY;
    let mut u1 = f64::NEG_INFINITY;
    let mut v0 = f64::INFINITY;
    let mut v1 = f64::NEG_INFINITY;
    let mut n0 = f64::INFINITY;
    let mut n1 = f64::NEG_INFINITY;
    for x in [min.x, max.x] {
        for y in [min.y, max.y] {
            for z in [min.z, max.z] {
                let rel = Point3::new(x, y, z) - plane.origin();
                let du = rel.dot(&u);
                let dv = rel.dot(&v);
                let dn = rel.dot(&n);
                u0 = u0.min(du);
                u1 = u1.max(du);
                v0 = v0.min(dv);
                v1 = v1.max(dv);
                n0 = n0.min(dn);
                n1 = n1.max(dn);
            }
        }
    }
    if keep_positive {
        if n0 >= 0.0 {
            return Ok(Some(body.clone()));
        }
        if n1 <= 0.0 {
            return Ok(None);
        }
    } else {
        if n1 <= 0.0 {
            return Ok(Some(body.clone()));
        }
        if n0 >= 0.0 {
            return Ok(None);
        }
    }
    let size = (max - min).norm().max(1.0);
    let pad = (t.linear.max(1e-7) * 10.0).max(size * 1e-6).max(1e-4);
    let (u0, u1, v0, v1, n0, n1) = (
        u0 - pad,
        u1 + pad,
        v0 - pad,
        v1 + pad,
        if keep_positive { 0.0 } else { n0 - pad },
        if keep_positive { n1 + pad } else { 0.0 },
    );
    if u1 <= u0 || v1 <= v0 || n1 <= n0 {
        return Ok(None);
    }
    let origin = plane.origin() + u * u0 + v * v0 + n * n0;
    let base = ocad_build::prim::box_solid([0.0, 0.0, 0.0], u1 - u0, v1 - v0, n1 - n0).map_err(
        |error| BrepError::Rejected {
            entity: "csg half-space clip box",
            reason: error.to_string(),
        },
    )?;
    let rotation = Matrix3::from_columns(&[u, v, n]);
    let transform = Rigid3::new(rotation, origin.coords);
    let clip_box = transformed_body(&base, &transform);
    let body = ocad_modeling::boolean(ocad_modeling::BoolOp::Common, body, &clip_box, t).map_err(
        |error| BrepError::Rejected {
            entity: "csg half-space clip",
            reason: error.to_string(),
        },
    )?;
    Ok(Some(body))
}

/// Conservative world bounds of a body for half-space clipping: tessellate
/// the body and expand the mesh bounds by the linear deflection and a
/// numeric pad.
fn csg_clip_bounds(body: &Body, t: &Tolerances) -> Option<(Point3<f64>, Point3<f64>)> {
    let topo = body.topo();
    if topo.len_vertices() == 0 {
        return None;
    }
    let mut min = Point3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
    let mut max = Point3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
    for index in 0..topo.len_vertices() {
        let point = body.point(VertexId(index as u32)).ok()?;
        min = min.inf(&point);
        max = max.sup(&point);
    }
    let diagonal = (max - min).norm().max(1.0);
    let linear = (diagonal * 1e-3).max(t.linear.max(1e-7) * 10.0);
    let params = ocad_tess::TessellationParams::new(linear, 0.3);
    let mesh = ocad_tess::tessellate_body(body, &params).ok()?;
    if !mesh.errors.is_empty() || mesh.vertices.is_empty() {
        return None;
    }
    let mut bmin = Point3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
    let mut bmax = Point3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
    for vertex in &mesh.vertices {
        let point = Point3::new(vertex[0], vertex[1], vertex[2]);
        bmin = bmin.inf(&point);
        bmax = bmax.sup(&point);
    }
    let margin = linear + t.linear.max(1e-7) * 10.0 + diagonal * 1e-6;
    Some((
        Point3::new(bmin.x - margin, bmin.y - margin, bmin.z - margin),
        Point3::new(bmax.x + margin, bmax.y + margin, bmax.z + margin),
    ))
}

fn csg_axis_rotation(direction: &Vector3<f64>) -> Matrix3<f64> {
    let z = Vector3::new(0.0, 0.0, 1.0);
    if let Some(rotation) = Rotation3::rotation_between(&z, direction) {
        return rotation.into_inner();
    }
    if direction.z < 0.0 {
        Matrix3::new(1.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, -1.0)
    } else {
        Matrix3::identity()
    }
}

/// Builds one oriented solid body from a `MANIFOLD_SOLID_BREP` or
/// `BREP_WITH_VOIDS` record (outer shell plus any void shells).
pub fn solid_body(file: &MappedFile, solid_id: u64, t: &Tolerances) -> Result<Body, BrepError> {
    solid_body_with_source(file, solid_id, t).map(|(body, _)| body)
}

/// Builds one oriented solid body and returns its STEP entity provenance.
pub fn solid_body_with_source(
    file: &MappedFile,
    solid_id: u64,
    t: &Tolerances,
) -> Result<(Body, BodySource), BrepError> {
    let solid = solid_record(file, solid_id).ok_or(BrepError::Missing("solid"))?;
    let mut shells = vec![resolve_shell(file, solid.shell)?];
    for void_ref in &solid.voids {
        shells.push(resolve_shell(file, *void_ref)?);
    }
    let void_indices = (1..shells.len()).collect();
    build_shells_body_with_source(
        file,
        &shells,
        Some(void_indices),
        solid_id,
        Some(solid_id),
        t,
    )
}

/// Builds one body from a `SOLID_REPLICA`: its parent solid model built
/// recursively and mapped through the replica transform.
pub fn solid_replica_body(
    file: &MappedFile,
    replica_id: u64,
    t: &Tolerances,
) -> Result<Body, BrepError> {
    let mut stack = Vec::new();
    solid_model_body(file, replica_id, t, &mut stack)
}

fn solid_model_body(
    file: &MappedFile,
    id: u64,
    t: &Tolerances,
    stack: &mut Vec<u64>,
) -> Result<Body, BrepError> {
    if stack.contains(&id) || stack.len() > 32 {
        return Err(BrepError::Rejected {
            entity: "solid replica",
            reason: "cyclic solid replica chain".into(),
        });
    }
    stack.push(id);
    let result = if solid_record(file, id).is_some() {
        solid_body(file, id, t)
    } else if let Some(replica) = solid_replica_record(file, id) {
        let parent = solid_model_body(file, replica.parent_solid, t, stack)?;
        replica_body(&parent, &replica.transform, replica.scale)
    } else {
        Err(BrepError::Missing("solid model"))
    };
    stack.pop();
    result
}

/// Maps a parent replica body by its positive uniform scale about the origin
/// and then its rigid transform, matching the similarity
/// `p' = translation + scale * rotation * p`.
fn replica_body(
    body: &Body,
    transform: &crate::assembly::Rigid3,
    scale: f64,
) -> Result<Body, BrepError> {
    if (scale - 1.0).abs() <= 1e-12 {
        return Ok(transformed_body(body, &transform.to_math()));
    }
    let scaled = ocad_build::scaled_body(body, Point3::origin(), scale).map_err(|error| {
        BrepError::Rejected {
            entity: "replica",
            reason: error.to_string(),
        }
    })?;
    Ok(transformed_body(&scaled, &transform.to_math()))
}

/// One vertical extrusion edge over `old_vertex`, cached per profile vertex.
#[allow(clippy::too_many_arguments)]
fn vertical_extrusion_edge(
    profile: &Body,
    old_vertex: VertexId,
    bottom_vertices: &BTreeMap<u32, VertexId>,
    top_vertices: &BTreeMap<u32, VertexId>,
    cache: &mut BTreeMap<u32, EdgeId>,
    dir: Vector3<f64>,
    length: f64,
    builder: &mut BodyBuilder,
    t: &Tolerances,
) -> Result<EdgeId, BrepError> {
    if let Some(&edge) = cache.get(&old_vertex.0) {
        return Ok(edge);
    }
    let point = profile
        .point(old_vertex)
        .map_err(|_| BrepError::Missing("profile vertex"))?;
    let line = Line3::try_new(point, dir).map_err(|_| BrepError::Rejected {
        entity: "extrusion edge",
        reason: "degenerate extrusion direction".into(),
    })?;
    let start = *bottom_vertices
        .get(&old_vertex.0)
        .ok_or(BrepError::Missing("profile vertex"))?;
    let end = *top_vertices
        .get(&old_vertex.0)
        .ok_or(BrepError::Missing("profile vertex"))?;
    let edge = builder
        .add_edge_unchecked(
            Curve3::Line(line),
            (0.0, length),
            start,
            end,
            t.linear.max(1e-9),
        )
        .map_err(|error| BrepError::Rejected {
            entity: "extrusion edge",
            reason: error.to_string(),
        })?;
    cache.insert(old_vertex.0, edge);
    Ok(edge)
}

/// Builds a linear-extruded solid from a planar profile sheet body: the
/// profile face becomes the base and top caps with opposite orientations,
/// and every profile edge gets a planar extrusion wall capped by shared
/// vertical edges. The extrusion direction must not lie in the profile plane.
fn extruded_solid_from_profile(
    profile: &Body,
    extrusion: Vector3<f64>,
    t: &Tolerances,
) -> Result<Body, BrepError> {
    let length = extrusion.norm();
    if !length.is_finite() || length <= 1e-12 {
        return Err(BrepError::Rejected {
            entity: "extrusion",
            reason: "extrusion direction has zero length".into(),
        });
    }
    let topo = profile.topo();
    if topo.len_faces() == 0 {
        return Err(BrepError::Missing("extrusion profile face"));
    }
    let face_id = FaceId(0);
    let geometry = profile
        .face(face_id)
        .map_err(|_| BrepError::Missing("extrusion profile face"))?
        .clone();
    let loops = topo
        .face_loops(face_id)
        .ok_or(BrepError::Missing("extrusion profile loops"))?
        .to_vec();
    let outer = if geometry.outer.len() == loops.len() {
        geometry.outer.clone()
    } else {
        (0..loops.len()).map(|index| index == 0).collect()
    };
    let Surface::Plane(plane) = &geometry.surface else {
        return Err(BrepError::Unmapped("extrusion profile surface"));
    };
    let n_surface = plane.normal();
    let h = extrusion.dot(&n_surface);
    if h.abs() <= 1e-12 {
        return Err(BrepError::Rejected {
            entity: "extrusion",
            reason: "extrusion direction is parallel to the profile plane".into(),
        });
    }
    let n_prof_out = if geometry.sense {
        n_surface
    } else {
        -n_surface
    };
    let n_base = if h > 0.0 { -n_surface } else { n_surface };
    let reverse_loops = n_prof_out.dot(&n_base) < 0.0;
    let dir = extrusion / length;
    let translation = Rigid3::new(Matrix3::identity(), extrusion);
    let mut builder = BodyBuilder::new();
    let mut bottom_vertices: BTreeMap<u32, VertexId> = BTreeMap::new();
    let mut top_vertices: BTreeMap<u32, VertexId> = BTreeMap::new();
    for index in 0..topo.len_vertices() {
        let old = VertexId(index as u32);
        let point = profile
            .point(old)
            .map_err(|_| BrepError::Missing("profile vertex"))?;
        bottom_vertices.insert(index as u32, builder.add_vertex(point));
        top_vertices.insert(index as u32, builder.add_vertex(point + extrusion));
    }
    let mut used_edges: BTreeSet<u32> = BTreeSet::new();
    for lp in &loops {
        for use_ in &lp.uses {
            used_edges.insert(use_.edge.0);
        }
    }
    let mut bottom_edges: BTreeMap<u32, EdgeId> = BTreeMap::new();
    let mut top_edges: BTreeMap<u32, EdgeId> = BTreeMap::new();
    for &edge_index in &used_edges {
        let old_edge = EdgeId(edge_index);
        let edge_geometry = profile
            .edge(old_edge)
            .map_err(|_| BrepError::Missing("profile edge"))?
            .clone();
        let start = topo
            .edge_start(old_edge)
            .ok_or(BrepError::Missing("profile edge start"))?;
        let end = topo
            .edge_end(old_edge)
            .ok_or(BrepError::Missing("profile edge end"))?;
        let b_start = *bottom_vertices
            .get(&start.0)
            .ok_or(BrepError::Missing("profile vertex"))?;
        let b_end = *bottom_vertices
            .get(&end.0)
            .ok_or(BrepError::Missing("profile vertex"))?;
        let t_start = *top_vertices
            .get(&start.0)
            .ok_or(BrepError::Missing("profile vertex"))?;
        let t_end = *top_vertices
            .get(&end.0)
            .ok_or(BrepError::Missing("profile vertex"))?;
        let edge_tolerances = Tolerances {
            linear: edge_geometry.tolerance,
            angular: t.angular,
        };
        let bottom_edge = if edge_geometry.degenerated {
            builder
                .add_degenerated_edge(b_start, &edge_tolerances)
                .map_err(|error| BrepError::Rejected {
                    entity: "extrusion edge",
                    reason: error.to_string(),
                })?
        } else {
            builder
                .add_edge_unchecked(
                    edge_geometry.curve.clone(),
                    edge_geometry.range,
                    b_start,
                    b_end,
                    edge_geometry.tolerance,
                )
                .map_err(|error| BrepError::Rejected {
                    entity: "extrusion edge",
                    reason: error.to_string(),
                })?
        };
        let top_edge = if edge_geometry.degenerated {
            builder
                .add_degenerated_edge(t_start, &edge_tolerances)
                .map_err(|error| BrepError::Rejected {
                    entity: "extrusion edge",
                    reason: error.to_string(),
                })?
        } else {
            builder
                .add_edge_unchecked(
                    edge_geometry.curve.transformed(&translation),
                    edge_geometry.range,
                    t_start,
                    t_end,
                    edge_geometry.tolerance,
                )
                .map_err(|error| BrepError::Rejected {
                    entity: "extrusion edge",
                    reason: error.to_string(),
                })?
        };
        bottom_edges.insert(edge_index, bottom_edge);
        top_edges.insert(edge_index, top_edge);
    }
    let mut oriented_loops: Vec<Vec<(u32, Sense)>> = Vec::with_capacity(loops.len());
    for lp in &loops {
        let mut uses: Vec<(u32, Sense)> = lp
            .uses
            .iter()
            .map(|use_| (use_.edge.0, use_.sense))
            .collect();
        if reverse_loops {
            uses.reverse();
            for (_, sense) in &mut uses {
                *sense = sense.flipped();
            }
        }
        oriented_loops.push(uses);
    }
    let base_plane = if n_base.dot(&n_surface) >= 0.0 {
        plane.clone()
    } else {
        Plane::try_new(plane.origin(), plane.u_dir(), -plane.v_dir()).map_err(|_| {
            BrepError::Rejected {
                entity: "extrusion base",
                reason: "profile plane did not flip".into(),
            }
        })?
    };
    let base_loops = oriented_loops
        .iter()
        .map(|uses| {
            let uses = uses
                .iter()
                .map(|&(old_edge, sense)| EdgeUse {
                    edge: *bottom_edges.get(&old_edge).unwrap_or(&EdgeId(u32::MAX)),
                    sense,
                })
                .collect::<Vec<_>>();
            Loop { uses }
        })
        .collect::<Vec<_>>();
    if base_loops
        .iter()
        .any(|lp| lp.uses.iter().any(|u| u.edge == EdgeId(u32::MAX)))
    {
        return Err(BrepError::Missing("profile edge"));
    }
    let base_face =
        builder.add_face_unchecked(Surface::Plane(base_plane.clone()), true, base_loops, t);
    builder
        .set_face_outer(base_face, outer.clone())
        .map_err(|error| BrepError::Rejected {
            entity: "extrusion base",
            reason: error.to_string(),
        })?;
    let top_plane = Plane::try_new(
        base_plane.origin() + extrusion,
        base_plane.u_dir(),
        -base_plane.v_dir(),
    )
    .map_err(|_| BrepError::Rejected {
        entity: "extrusion top",
        reason: "profile top plane did not validate".into(),
    })?;
    let top_loops = oriented_loops
        .iter()
        .map(|uses| {
            let uses = uses
                .iter()
                .rev()
                .map(|&(old_edge, sense)| EdgeUse {
                    edge: *top_edges.get(&old_edge).unwrap_or(&EdgeId(u32::MAX)),
                    sense: sense.flipped(),
                })
                .collect::<Vec<_>>();
            Loop { uses }
        })
        .collect::<Vec<_>>();
    if top_loops
        .iter()
        .any(|lp| lp.uses.iter().any(|u| u.edge == EdgeId(u32::MAX)))
    {
        return Err(BrepError::Missing("profile edge"));
    }
    let top_face = builder.add_face_unchecked(Surface::Plane(top_plane), true, top_loops, t);
    builder
        .set_face_outer(top_face, outer)
        .map_err(|error| BrepError::Rejected {
            entity: "extrusion top",
            reason: error.to_string(),
        })?;
    let mut side_faces = Vec::new();
    let mut vertical_edges: BTreeMap<u32, EdgeId> = BTreeMap::new();
    for uses in &oriented_loops {
        for &(old_edge_index, use_sense) in uses {
            let old_edge = EdgeId(old_edge_index);
            let edge_geometry = profile
                .edge(old_edge)
                .map_err(|_| BrepError::Missing("profile edge"))?
                .clone();
            if edge_geometry.degenerated {
                continue;
            }
            let fwd = use_sense.is_forward();
            let sample_t = 0.5 * (edge_geometry.range.0 + edge_geometry.range.1);
            let t_curve = edge_geometry
                .curve
                .derivative(sample_t)
                .map_err(|_| BrepError::Unmapped("profile edge tangent"))?;
            let t_loop = if fwd { t_curve } else { -t_curve };
            let outward = t_loop.cross(&n_base);
            let s_n = t_curve.cross(&dir);
            if s_n.norm_squared() <= 1e-20 || outward.norm_squared() <= 1e-20 {
                return Err(BrepError::Rejected {
                    entity: "extrusion wall",
                    reason: "degenerate profile edge frame".into(),
                });
            }
            let normal_out = s_n.dot(&outward) > 0.0;
            let old_start = topo
                .edge_start(old_edge)
                .ok_or(BrepError::Missing("profile edge start"))?;
            let old_end = topo
                .edge_end(old_edge)
                .ok_or(BrepError::Missing("profile edge end"))?;
            let (v_start, v_end) = if fwd {
                (old_start, old_end)
            } else {
                (old_end, old_start)
            };
            let vert_start = vertical_extrusion_edge(
                profile,
                v_start,
                &bottom_vertices,
                &top_vertices,
                &mut vertical_edges,
                dir,
                length,
                &mut builder,
                t,
            )?;
            let vert_end = vertical_extrusion_edge(
                profile,
                v_end,
                &bottom_vertices,
                &top_vertices,
                &mut vertical_edges,
                dir,
                length,
                &mut builder,
                t,
            )?;
            let bottom_edge = *bottom_edges
                .get(&old_edge_index)
                .ok_or(BrepError::Missing("profile edge"))?;
            let top_edge = *top_edges
                .get(&old_edge_index)
                .ok_or(BrepError::Missing("profile edge"))?;
            let basic = vec![
                EdgeUse {
                    edge: bottom_edge,
                    sense: use_sense,
                },
                EdgeUse {
                    edge: vert_end,
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: top_edge,
                    sense: use_sense.flipped(),
                },
                EdgeUse {
                    edge: vert_start,
                    sense: Sense::Reversed,
                },
            ];
            let reversed = || {
                basic
                    .iter()
                    .rev()
                    .map(|use_| EdgeUse {
                        edge: use_.edge,
                        sense: use_.sense.flipped(),
                    })
                    .collect::<Vec<_>>()
            };
            let (mut side_uses, face_sense) = if normal_out {
                (reversed(), true)
            } else {
                (basic, false)
            };
            let surface =
                ExtrusionSurface::try_new(edge_geometry.curve.clone(), dir).map_err(|_| {
                    BrepError::Rejected {
                        entity: "extrusion wall",
                        reason: "extrusion surface did not validate".into(),
                    }
                })?;
            let surface = Surface::Extrusion(surface);
            if let Some(area) = loop_uv_orientation(builder.peek(), &surface, &side_uses)
                && area.abs() > 1.0e-14
                && ((area > 0.0) != face_sense)
            {
                side_uses.reverse();
                for use_ in &mut side_uses {
                    use_.sense = use_.sense.flipped();
                }
            }
            let face =
                builder.add_face_unchecked(surface, face_sense, vec![Loop { uses: side_uses }], t);
            side_faces.push(face);
        }
    }
    let mut all_faces = vec![base_face, top_face];
    all_faces.extend(side_faces);
    let shell = builder
        .add_shell(
            all_faces
                .into_iter()
                .map(|face| FaceUse {
                    face,
                    sense: Sense::Forward,
                })
                .collect(),
            t,
        )
        .map_err(|error| BrepError::Rejected {
            entity: "extrusion shell",
            reason: error.to_string(),
        })?;
    builder
        .add_solid(shell)
        .map_err(|error| BrepError::Rejected {
            entity: "extrusion solid",
            reason: error.to_string(),
        })?;
    Ok(builder.build())
}

fn curve_bounded_profile_body(
    file: &MappedFile,
    record: &crate::geom::CurveBoundedSurfaceRecord,
    t: &Tolerances,
) -> Result<Body, BrepError> {
    let precision = t.linear.max(file.uncertainty_mm.unwrap_or(0.0));
    let mut builder = BodyBuilder::new();
    let mut vertices = LooseVertices::new(t.linear.max(1e-6));
    let mut face_infos = Vec::new();
    add_curve_bounded_face(
        file,
        record,
        t,
        precision,
        &mut builder,
        &mut vertices,
        &mut face_infos,
    )?;
    if face_infos.is_empty() {
        return Err(BrepError::Missing("extrusion profile"));
    }
    finalize_loose_face_body(builder, &face_infos, t)
}

/// Builds one oriented solid from an `EXTRUDED_AREA_SOLID`: its planar
/// curve-bounded profile swept by `direction * depth`.
pub fn extruded_area_solid_body(
    file: &MappedFile,
    solid_id: u64,
    t: &Tolerances,
) -> Result<Body, BrepError> {
    let record = extruded_area_solid_record(file, solid_id)
        .ok_or(BrepError::Missing("extruded area solid"))?;
    let profile = curve_bounded_surface_record(file, record.swept_area)
        .ok_or(BrepError::Missing("extrusion profile"))?;
    let body = curve_bounded_profile_body(file, profile, t)?;
    extruded_solid_from_profile(&body, record.direction * record.depth_mm, t)
}

/// Builds one oriented solid from an `EXTRUDED_FACE_SOLID`: its planar face
/// profile swept by `direction * depth`.
pub fn extruded_face_solid_body(
    file: &MappedFile,
    solid_id: u64,
    t: &Tolerances,
) -> Result<Body, BrepError> {
    let record = extruded_face_solid_record(file, solid_id)
        .ok_or(BrepError::Missing("extruded face solid"))?;
    if face_record(file, record.swept_face).is_none()
        && !oriented_face_record(file, record.swept_face).is_some()
    {
        return Err(BrepError::Missing("extrusion profile"));
    }
    let body = build_face_groups_body(
        file,
        &[FaceGroup {
            faces: vec![record.swept_face],
            reversed: false,
            source_id: None,
        }],
        None,
        t,
    )?;
    extruded_solid_from_profile(&body, record.direction * record.depth_mm, t)
}

/// Straight carrier of a basis curve, unwrapping trimmed and line-view spline
/// wrappers so a trimmed profile edge still canonicalizes to a quadric.
fn straight_revolution_line(curve: &Curve3) -> Option<Line3> {
    use ocad_kernel::fast_path::{self, PathId};
    match curve {
        Curve3::Line(line) => Some(line.clone()),
        Curve3::Spline(spline) => {
            fast_path::attempt(PathId::StraightRevolutionProfile, || spline.line_view())
        }
        Curve3::Trimmed(trimmed) => straight_revolution_line(&trimmed.basis),
        _ => None,
    }
}

fn revolution_on_axis(
    point: Point3<f64>,
    origin: Point3<f64>,
    axis: Vector3<f64>,
    tol: f64,
) -> bool {
    let d = point - origin;
    (d - axis * d.dot(&axis)).norm() <= tol
}

fn revolution_rotation(axis: Vector3<f64>, angle: f64) -> Matrix3<f64> {
    let c = ocad_math::deterministic::cos(angle);
    let s = ocad_math::deterministic::sin(angle);
    let v = 1.0 - c;
    let (x, y, z) = (axis.x, axis.y, axis.z);
    Matrix3::new(
        c + v * x * x,
        v * x * y - s * z,
        v * x * z + s * y,
        v * x * y + s * z,
        c + v * y * y,
        v * y * z - s * x,
        v * x * z - s * y,
        v * y * z + s * x,
        c + v * z * z,
    )
}

fn revolution_rigid(origin: Point3<f64>, axis: Vector3<f64>, angle: f64) -> Rigid3 {
    let r = revolution_rotation(axis, angle);
    let o = origin.coords;
    Rigid3::new(r, o - r * o)
}

fn revolution_vertex_at(
    builder: &mut BodyBuilder,
    pool: &mut Vec<(Point3<f64>, VertexId)>,
    point: Point3<f64>,
    tol: f64,
) -> VertexId {
    if let Some(&(_, id)) = pool.iter().find(|(q, _)| (*q - point).norm() <= tol) {
        return id;
    }
    let id = builder.add_vertex(point);
    pool.push((point, id));
    id
}

fn reverse_loop_uses(uses: &mut [EdgeUse]) {
    uses.reverse();
    for use_ in uses.iter_mut() {
        use_.sense = use_.sense.flipped();
    }
}

/// The analytic carrier of the revolution of a straight profile edge:
/// parallel lines sweep cylinders (or degenerate on the axis), perpendicular
/// lines sweep planes, and meridional oblique lines sweep cones. Skew lines
/// keep the generic revolution carrier.
fn analytic_revolution_surface(
    curve: &Curve3,
    origin: Point3<f64>,
    axis: Vector3<f64>,
    tol: f64,
) -> Option<Surface> {
    let line = straight_revolution_line(curve)?;
    let p0 = line.point(0.0);
    let t = line.derivative();
    let rel = p0 - origin;
    let axial0 = rel.dot(&axis);
    let w0 = rel - axis * axial0;
    let r0 = w0.norm();
    let radial_t = t - axis * t.dot(&axis);
    let scale = t.norm().max(1.0e-12);
    if radial_t.norm() <= 1.0e-9 * scale {
        if r0 <= tol {
            return None;
        }
        let xdir = w0 / r0;
        let ydir = axis.cross(&xdir).normalize();
        let base = Point3::from(origin.coords + axis * axial0);
        return Cylinder::try_new(base, axis, xdir, ydir, r0)
            .ok()
            .map(Surface::Cylinder);
    }
    if t.dot(&axis).abs() <= 1.0e-9 * scale {
        let center = Point3::from(origin.coords + axis * axial0);
        let mut xdir = if r0 > tol {
            w0 / r0
        } else {
            let seed = if axis.x.abs() < 0.9 {
                Vector3::new(1.0, 0.0, 0.0)
            } else {
                Vector3::new(0.0, 1.0, 0.0)
            };
            (seed - axis * seed.dot(&axis)).normalize()
        };
        if xdir.norm() <= tol {
            xdir = Vector3::new(1.0, 0.0, 0.0);
        }
        let ydir = axis.cross(&xdir).normalize();
        return Plane::try_new(center, xdir, ydir).ok().map(Surface::Plane);
    }
    let meridional = if r0 > tol {
        w0.cross(&radial_t).norm() <= 1.0e-7 * (r0 * radial_t.norm()).max(1.0)
    } else {
        true
    };
    if !meridional {
        return None;
    }
    let s = -w0.dot(&radial_t) / radial_t.norm_squared();
    let apex = p0 + t * s;
    let test = if r0 > tol { p0 } else { p0 + t };
    let rel_t = test - apex;
    let axial_t = rel_t.dot(&axis);
    let w_t = rel_t - axis * axial_t;
    let r_t = w_t.norm();
    if r_t <= tol || axial_t.abs() <= tol {
        return None;
    }
    let cone_axis = if axial_t < 0.0 { -axis } else { axis };
    let z = axial_t.abs();
    let semi = (r_t / z).atan();
    let xdir = w_t / r_t;
    let ydir = cone_axis.cross(&xdir).normalize();
    Cone::try_new(apex, cone_axis, xdir, ydir, semi)
        .ok()
        .map(Surface::Cone)
}

/// If the straight edge sweeps a planar radial disk/annulus on a full turn,
/// returns the endpoint radii.
fn radial_revolution_geometry(
    origin: Point3<f64>,
    axis: Vector3<f64>,
    p0: Point3<f64>,
    p1: Point3<f64>,
    line: &Line3,
    tol: f64,
) -> Option<(f64, f64)> {
    let ax0 = (p0 - origin).dot(&axis);
    let ax1 = (p1 - origin).dot(&axis);
    if (ax0 - ax1).abs() > tol {
        return None;
    }
    let mid = Point3::from((p0.coords + p1.coords) * 0.5);
    let d = mid - origin;
    let center = Point3::from(origin.coords + axis * d.dot(&axis));
    let rmid = mid - center;
    let tangent = line.derivative();
    if rmid.cross(&tangent).norm() > tol * tangent.norm().max(1.0) {
        return None;
    }
    let r0 = (p0 - center).norm();
    let r1 = (p1 - center).norm();
    Some((r0, r1))
}

#[allow(clippy::too_many_arguments)]
fn add_radial_revolution_cap(
    builder: &mut BodyBuilder,
    origin: Point3<f64>,
    axis: Vector3<f64>,
    outward_normal: Vector3<f64>,
    inner_edge: Option<EdgeId>,
    outer_edge: EdgeId,
    outer_point: Point3<f64>,
    t: &Tolerances,
) -> Result<FaceId, BrepError> {
    let d = outer_point - origin;
    let center = Point3::from(origin.coords + axis * d.dot(&axis));
    let u = (outer_point - center).normalize();
    let n = outward_normal.normalize();
    let v = n.cross(&u).normalize();
    let plane = Plane::try_new(center, u, v).map_err(|_| BrepError::Rejected {
        entity: "revolution radial cap",
        reason: "degenerate cap plane".into(),
    })?;
    let outer_forward = axis.dot(&n) >= 0.0;
    let mut loops = vec![Loop {
        uses: vec![EdgeUse {
            edge: outer_edge,
            sense: if outer_forward {
                Sense::Forward
            } else {
                Sense::Reversed
            },
        }],
    }];
    if let Some(inner_edge) = inner_edge {
        loops.push(Loop {
            uses: vec![EdgeUse {
                edge: inner_edge,
                sense: if outer_forward {
                    Sense::Reversed
                } else {
                    Sense::Forward
                },
            }],
        });
    }
    let outer = if inner_edge.is_some() {
        vec![true, false]
    } else {
        vec![true]
    };
    let face = builder
        .add_face(Surface::Plane(plane), true, loops, t)
        .map_err(|error| BrepError::Rejected {
            entity: "revolution radial cap",
            reason: error.to_string(),
        })?;
    builder
        .set_face_outer(face, outer)
        .map_err(|error| BrepError::Rejected {
            entity: "revolution radial cap",
            reason: error.to_string(),
        })?;
    Ok(face)
}

/// Signed uv area of a face loop on a parametric surface, sampled at a few
/// points per edge with periodic coordinates unwrapped nearest to the
/// previous sample. Used to orient generated revolve walls so their loops
/// wind around the face's outward normal regardless of the profile edge's
/// own direction.
fn loop_uv_orientation(body: &Body, surface: &Surface, uses: &[EdgeUse]) -> Option<f64> {
    let tau = std::f64::consts::TAU;
    let (u_period, v_period) = match surface {
        Surface::Cylinder(_) | Surface::Cone(_) => (Some(tau), None),
        Surface::Revolution(revolution) => (
            Some(tau),
            match &revolution.basis {
                Curve3::Circle(_) | Curve3::Ellipse(_) => Some(tau),
                _ => None,
            },
        ),
        Surface::Extrusion(extrusion) => (
            match &extrusion.basis {
                Curve3::Circle(_) | Curve3::Ellipse(_) => Some(tau),
                _ => None,
            },
            None,
        ),
        Surface::Torus(_) => (Some(tau), Some(tau)),
        _ => (None, None),
    };
    let unwrap = |raw: f64, previous: f64, period: Option<f64>| match period {
        Some(p) => raw + ((previous - raw) / p).round() * p,
        None => raw,
    };
    let mut previous: Option<(f64, f64)> = None;
    let mut twice_area = 0.0;
    for use_ in uses {
        let edge = body.edge(use_.edge).ok()?;
        if edge.degenerated {
            continue;
        }
        let samples = match &edge.curve {
            Curve3::Line(_) => 1usize,
            Curve3::Circle(_) => 16usize,
            _ => 8usize,
        };
        let (start, end) = if use_.sense.is_forward() {
            edge.range
        } else {
            (edge.range.1, edge.range.0)
        };
        for k in 0..=samples {
            let t = start + (end - start) * k as f64 / samples as f64;
            let point = edge.curve.point(t).ok()?;
            let (raw_u, raw_v) = ocad_topoalgo::surface_to_uv(surface, point).ok()?;
            let (u, v) = match previous {
                Some((pu, pv)) => (unwrap(raw_u, pu, u_period), unwrap(raw_v, pv, v_period)),
                None => (raw_u, raw_v),
            };
            if let Some((pu, pv)) = previous {
                twice_area += pu * v - u * pv;
            }
            previous = Some((u, v));
        }
    }
    Some(twice_area / 2.0)
}

/// Builds a solid by revolving a planar profile face around an axis by a
/// signed angle. The profile face becomes the start and end caps for a
/// partial turn, while every non-degenerate boundary edge sweeps a side face;
/// a full turn closes the shell from the swept faces alone. Boundary edges
/// lying on the axis sweep no face, vertices on the axis carry degenerate
/// orbit edges, and straight edges canonicalize to cylinder, plane, or cone
/// carriers.
fn revolved_solid_from_profile(
    profile: &Body,
    origin: Point3<f64>,
    mut axis: Vector3<f64>,
    angle_rad: f64,
    t: &Tolerances,
) -> Result<Body, BrepError> {
    let norm = axis.norm();
    if !norm.is_finite() || norm <= 1e-12 {
        return Err(BrepError::Rejected {
            entity: "revolution",
            reason: "revolution axis has zero length".into(),
        });
    }
    axis /= norm;
    if !angle_rad.is_finite() {
        return Err(BrepError::Rejected {
            entity: "revolution",
            reason: "revolution angle is not finite".into(),
        });
    }
    let mut angle = angle_rad;
    if angle < 0.0 {
        angle = -angle;
        axis = -axis;
    }
    while angle > std::f64::consts::TAU + 1e-9 {
        angle -= std::f64::consts::TAU;
    }
    if angle <= 1e-12 {
        return Err(BrepError::Rejected {
            entity: "revolution",
            reason: "revolution angle is zero".into(),
        });
    }
    let full = angle >= std::f64::consts::TAU - 1e-9;
    if full {
        angle = std::f64::consts::TAU;
    }
    let tol = t.linear.max(1e-7);
    let topo = profile.topo();
    if topo.len_faces() == 0 {
        return Err(BrepError::Missing("revolution profile face"));
    }
    let face_id = FaceId(0);
    let face_geometry = profile
        .face(face_id)
        .map_err(|_| BrepError::Missing("revolution profile face"))?
        .clone();
    let loops = topo
        .face_loops(face_id)
        .ok_or(BrepError::Missing("revolution profile loops"))?
        .to_vec();
    let outer = if face_geometry.outer.len() == loops.len() {
        face_geometry.outer.clone()
    } else {
        (0..loops.len()).map(|index| index == 0).collect()
    };
    let Surface::Plane(plane) = &face_geometry.surface else {
        return Err(BrepError::Unmapped("revolution profile surface"));
    };
    let plane_normal = plane.normal();
    let orig_outward = if face_geometry.sense {
        plane_normal
    } else {
        -plane_normal
    };
    let shift = revolution_rigid(origin, axis, angle);
    let edge_tolerance = Tolerances {
        linear: t.linear,
        angular: t.angular,
    };
    let mut builder = BodyBuilder::new();
    let mut vpool: Vec<(Point3<f64>, VertexId)> = Vec::new();
    let mut base_v: BTreeMap<u32, VertexId> = BTreeMap::new();
    let mut rot_v: BTreeMap<u32, VertexId> = BTreeMap::new();
    let mut base_edges: BTreeMap<u32, EdgeId> = BTreeMap::new();
    let mut top_edges: BTreeMap<u32, EdgeId> = BTreeMap::new();
    let mut arc_edges: BTreeMap<u32, EdgeId> = BTreeMap::new();

    let base_vertex = |profile: &Body,
                       builder: &mut BodyBuilder,
                       vpool: &mut Vec<(Point3<f64>, VertexId)>,
                       map: &mut BTreeMap<u32, VertexId>,
                       v: VertexId|
     -> Result<VertexId, BrepError> {
        if let Some(&id) = map.get(&v.0) {
            return Ok(id);
        }
        let point = profile
            .point(v)
            .map_err(|_| BrepError::Missing("revolution vertex"))?;
        let id = revolution_vertex_at(builder, vpool, point, tol);
        map.insert(v.0, id);
        Ok(id)
    };
    let ensure_base_edge = |profile: &Body,
                            builder: &mut BodyBuilder,
                            vpool: &mut Vec<(Point3<f64>, VertexId)>,
                            base_v: &mut BTreeMap<u32, VertexId>,
                            base_edges: &mut BTreeMap<u32, EdgeId>,
                            edge: EdgeId|
     -> Result<EdgeId, BrepError> {
        if let Some(&id) = base_edges.get(&edge.0) {
            return Ok(id);
        }
        let geometry = profile
            .edge(edge)
            .map_err(|_| BrepError::Missing("revolution edge"))?
            .clone();
        let start = topo
            .edge_start(edge)
            .ok_or(BrepError::Missing("revolution edge start"))?;
        let end = topo
            .edge_end(edge)
            .ok_or(BrepError::Missing("revolution edge end"))?;
        let v0 = base_vertex(profile, builder, vpool, base_v, start)?;
        let v1 = base_vertex(profile, builder, vpool, base_v, end)?;
        let id = if geometry.degenerated {
            builder
                .add_degenerated_edge(v0, &edge_tolerance)
                .map_err(|error| BrepError::Rejected {
                    entity: "revolution edge",
                    reason: error.to_string(),
                })?
        } else {
            builder
                .add_edge_unchecked(
                    geometry.curve,
                    geometry.range,
                    v0,
                    v1,
                    geometry.tolerance.max(t.linear),
                )
                .map_err(|error| BrepError::Rejected {
                    entity: "revolution edge",
                    reason: error.to_string(),
                })?
        };
        base_edges.insert(edge.0, id);
        Ok(id)
    };
    let edge_on_axis = |profile: &Body, edge: EdgeId| -> Result<bool, BrepError> {
        let geometry = profile
            .edge(edge)
            .map_err(|_| BrepError::Missing("revolution edge"))?;
        let start = topo
            .edge_start(edge)
            .ok_or(BrepError::Missing("revolution edge start"))?;
        let end = topo
            .edge_end(edge)
            .ok_or(BrepError::Missing("revolution edge end"))?;
        let p0 = profile
            .point(start)
            .map_err(|_| BrepError::Missing("revolution vertex"))?;
        let p1 = profile
            .point(end)
            .map_err(|_| BrepError::Missing("revolution vertex"))?;
        if revolution_on_axis(p0, origin, axis, tol) && revolution_on_axis(p1, origin, axis, tol) {
            let mid = 0.5 * (geometry.range.0 + geometry.range.1);
            let pm = geometry
                .curve
                .point(mid)
                .map_err(|_| BrepError::Missing("revolution edge"))?;
            if revolution_on_axis(pm, origin, axis, tol) {
                return Ok(true);
            }
        }
        Ok(false)
    };
    let top_edge_for = |profile: &Body,
                        builder: &mut BodyBuilder,
                        vpool: &mut Vec<(Point3<f64>, VertexId)>,
                        base_v: &mut BTreeMap<u32, VertexId>,
                        rot_v: &mut BTreeMap<u32, VertexId>,
                        base_edges: &mut BTreeMap<u32, EdgeId>,
                        top_edges: &mut BTreeMap<u32, EdgeId>,
                        edge: EdgeId|
     -> Result<EdgeId, BrepError> {
        if full {
            return base_edges
                .get(&edge.0)
                .copied()
                .ok_or(BrepError::Missing("revolution edge"));
        }
        if let Some(&id) = top_edges.get(&edge.0) {
            return Ok(id);
        }
        if edge_on_axis(profile, edge)? {
            let id = ensure_base_edge(profile, builder, vpool, base_v, base_edges, edge)?;
            top_edges.insert(edge.0, id);
            return Ok(id);
        }
        let geometry = profile
            .edge(edge)
            .map_err(|_| BrepError::Missing("revolution edge"))?
            .clone();
        let start = topo
            .edge_start(edge)
            .ok_or(BrepError::Missing("revolution edge start"))?;
        let end = topo
            .edge_end(edge)
            .ok_or(BrepError::Missing("revolution edge end"))?;
        for v in [start, end] {
            if let std::collections::btree_map::Entry::Vacant(entry) = rot_v.entry(v.0) {
                let point = profile
                    .point(v)
                    .map_err(|_| BrepError::Missing("revolution vertex"))?;
                let rotated = shift.apply_point(point);
                let id = revolution_vertex_at(builder, vpool, rotated, tol);
                entry.insert(id);
            }
        }
        let v0 = *rot_v
            .get(&start.0)
            .ok_or(BrepError::Missing("revolution vertex"))?;
        let v1 = *rot_v
            .get(&end.0)
            .ok_or(BrepError::Missing("revolution vertex"))?;
        let id = if geometry.degenerated {
            builder
                .add_degenerated_edge(v0, &edge_tolerance)
                .map_err(|error| BrepError::Rejected {
                    entity: "revolution top edge",
                    reason: error.to_string(),
                })?
        } else {
            builder
                .add_edge_unchecked(
                    geometry.curve.transformed(&shift),
                    geometry.range,
                    v0,
                    v1,
                    geometry.tolerance.max(t.linear),
                )
                .map_err(|error| BrepError::Rejected {
                    entity: "revolution top edge",
                    reason: error.to_string(),
                })?
        };
        top_edges.insert(edge.0, id);
        Ok(id)
    };
    let make_arc = |point: Point3<f64>,
                    start_vertex: VertexId,
                    builder: &mut BodyBuilder,
                    vpool: &mut Vec<(Point3<f64>, VertexId)>,
                    arc_edges: &mut BTreeMap<u32, EdgeId>|
     -> Result<EdgeId, BrepError> {
        if let Some(&id) = arc_edges.get(&start_vertex.0) {
            return Ok(id);
        }
        let id = if revolution_on_axis(point, origin, axis, tol) {
            builder
                .add_degenerated_edge(start_vertex, &edge_tolerance)
                .map_err(|error| BrepError::Rejected {
                    entity: "revolution arc",
                    reason: error.to_string(),
                })?
        } else {
            let d = point - origin;
            let axial = d.dot(&axis);
            let center = Point3::from(origin.coords + axis * axial);
            let radial = point - center;
            let radius = radial.norm();
            let xdir = radial / radius;
            let ydir = axis.cross(&xdir).normalize();
            let circle =
                Circle3::try_new(center, xdir, ydir, radius).map_err(|_| BrepError::Rejected {
                    entity: "revolution arc",
                    reason: "degenerate orbit circle".into(),
                })?;
            let end = if full {
                start_vertex
            } else {
                revolution_vertex_at(builder, vpool, shift.apply_point(point), tol)
            };
            let range = if full {
                (0.0, std::f64::consts::TAU)
            } else {
                (0.0, angle)
            };
            builder
                .add_edge(
                    Curve3::Circle(circle),
                    range,
                    start_vertex,
                    end,
                    &edge_tolerance,
                )
                .map_err(|error| BrepError::Rejected {
                    entity: "revolution arc",
                    reason: error.to_string(),
                })?
        };
        arc_edges.insert(start_vertex.0, id);
        Ok(id)
    };

    if !full {
        for lp in &loops {
            for use_ in &lp.uses {
                ensure_base_edge(
                    profile,
                    &mut builder,
                    &mut vpool,
                    &mut base_v,
                    &mut base_edges,
                    use_.edge,
                )?;
            }
        }
    }

    let mut out_faces: Vec<FaceId> = Vec::new();
    for lp in &loops {
        for use_ in &lp.uses {
            let edge = use_.edge;
            let geometry = profile
                .edge(edge)
                .map_err(|_| BrepError::Missing("revolution edge"))?
                .clone();
            let start = topo
                .edge_start(edge)
                .ok_or(BrepError::Missing("revolution edge start"))?;
            let end = topo
                .edge_end(edge)
                .ok_or(BrepError::Missing("revolution edge end"))?;
            let p0 = profile
                .point(start)
                .map_err(|_| BrepError::Missing("revolution vertex"))?;
            let p1 = profile
                .point(end)
                .map_err(|_| BrepError::Missing("revolution vertex"))?;
            if edge_on_axis(profile, edge)? {
                continue;
            }
            let mid_param = 0.5 * (geometry.range.0 + geometry.range.1);
            let edge_tangent = geometry
                .curve
                .derivative(mid_param)
                .map_err(|_| BrepError::Unmapped("revolution edge tangent"))?;
            let loop_tangent = if use_.sense.is_forward() {
                edge_tangent
            } else {
                -edge_tangent
            };
            let outward_normal = loop_tangent.cross(&orig_outward);
            if full
                && let Some(line) = straight_revolution_line(&geometry.curve)
                && let Some((r0, r1)) = radial_revolution_geometry(origin, axis, p0, p1, &line, tol)
            {
                let (inner_point, inner_base_v, rmin, outer_point, outer_base_v) = if r0 <= r1 {
                    (p0, start, r0, p1, end)
                } else {
                    (p1, end, r1, p0, start)
                };
                let outer_v =
                    base_vertex(profile, &mut builder, &mut vpool, &mut base_v, outer_base_v)?;
                let outer_edge = make_arc(
                    outer_point,
                    outer_v,
                    &mut builder,
                    &mut vpool,
                    &mut arc_edges,
                )?;
                let inner_edge = if rmin > tol {
                    let inner_v =
                        base_vertex(profile, &mut builder, &mut vpool, &mut base_v, inner_base_v)?;
                    Some(make_arc(
                        inner_point,
                        inner_v,
                        &mut builder,
                        &mut vpool,
                        &mut arc_edges,
                    )?)
                } else {
                    None
                };
                let face_id = add_radial_revolution_cap(
                    &mut builder,
                    origin,
                    axis,
                    outward_normal,
                    inner_edge,
                    outer_edge,
                    outer_point,
                    t,
                )?;
                out_faces.push(face_id);
                continue;
            }
            let v0 = base_vertex(profile, &mut builder, &mut vpool, &mut base_v, start)?;
            let v1 = base_vertex(profile, &mut builder, &mut vpool, &mut base_v, end)?;
            let base_edge = ensure_base_edge(
                profile,
                &mut builder,
                &mut vpool,
                &mut base_v,
                &mut base_edges,
                edge,
            )?;
            let side_start = make_arc(p0, v0, &mut builder, &mut vpool, &mut arc_edges)?;
            let side_end = make_arc(p1, v1, &mut builder, &mut vpool, &mut arc_edges)?;
            let top_edge = top_edge_for(
                profile,
                &mut builder,
                &mut vpool,
                &mut base_v,
                &mut rot_v,
                &mut base_edges,
                &mut top_edges,
                edge,
            )?;
            let surface = match analytic_revolution_surface(&geometry.curve, origin, axis, tol) {
                Some(surface) => surface,
                None => Surface::Revolution(
                    RevolutionSurface::try_new(geometry.curve.clone(), origin, axis).map_err(
                        |_| BrepError::Rejected {
                            entity: "revolution surface",
                            reason: "revolution surface did not validate".into(),
                        },
                    )?,
                ),
            };
            let sample = geometry
                .curve
                .point(mid_param)
                .map_err(|_| BrepError::Unmapped("revolution edge sample"))?;
            let uv = ocad_topoalgo::surface_to_uv(&surface, sample)
                .map_err(|_| BrepError::Unmapped("revolution surface frame"))?;
            let (du, dv) = surface
                .derivatives(uv.0, uv.1)
                .map_err(|_| BrepError::Unmapped("revolution surface derivative"))?;
            let sense = du.cross(&dv).dot(&outward_normal) >= 0.0;
            let uses = if full {
                vec![
                    EdgeUse {
                        edge: side_start,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: base_edge,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: side_end,
                        sense: Sense::Reversed,
                    },
                    EdgeUse {
                        edge: base_edge,
                        sense: Sense::Reversed,
                    },
                ]
            } else {
                vec![
                    EdgeUse {
                        edge: side_start,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: top_edge,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: side_end,
                        sense: Sense::Reversed,
                    },
                    EdgeUse {
                        edge: base_edge,
                        sense: Sense::Reversed,
                    },
                ]
            };
            let mut uses = uses;
            if let Some(area) = loop_uv_orientation(builder.peek(), &surface, &uses)
                && area.abs() > 1.0e-14
                && ((area > 0.0) != sense)
            {
                reverse_loop_uses(&mut uses);
            }
            let face_id = builder
                .add_face(surface, sense, vec![Loop { uses }], t)
                .map_err(|error| BrepError::Rejected {
                    entity: "revolution wall",
                    reason: error.to_string(),
                })?;
            out_faces.push(face_id);
        }
    }

    if !full {
        let mut sample_sum = Vector3::zeros();
        let mut sample_n = 0usize;
        for lp in &loops {
            for use_ in &lp.uses {
                if let Some(v) = topo.edge_start(use_.edge)
                    && let Ok(p) = profile.point(v)
                {
                    sample_sum += p.coords;
                    sample_n += 1;
                }
            }
        }
        let sample = if sample_n > 0 {
            Point3::from(sample_sum / sample_n as f64)
        } else {
            origin
        };
        let sweep_base = axis.cross(&(sample - origin));
        let sweep_dot = sweep_base.dot(&orig_outward);
        if sweep_dot.abs() <= 1e-12 {
            return Err(BrepError::Rejected {
                entity: "revolution caps",
                reason: "profile plane does not bound the revolution".into(),
            });
        }
        let sign = if sweep_dot >= 0.0 { 1.0 } else { -1.0 };
        let start_normal = -sign * orig_outward;
        let rotated_outward = shift.apply_vector(orig_outward);
        let end_normal = sign * rotated_outward;
        let mut start_loops = Vec::new();
        for lp in &loops {
            let mut uses = Vec::with_capacity(lp.uses.len());
            for use_ in &lp.uses {
                let edge = base_edges
                    .get(&use_.edge.0)
                    .copied()
                    .ok_or(BrepError::Missing("revolution edge"))?;
                uses.push(EdgeUse {
                    edge,
                    sense: use_.sense,
                });
            }
            if orig_outward.dot(&start_normal) < 0.0 {
                reverse_loop_uses(&mut uses);
            }
            start_loops.push(Loop { uses });
        }
        let start_sense = plane_normal.dot(&start_normal) >= 0.0;
        let start_face = builder
            .add_face(face_geometry.surface.clone(), start_sense, start_loops, t)
            .map_err(|error| BrepError::Rejected {
                entity: "revolution start cap",
                reason: error.to_string(),
            })?;
        builder
            .set_face_outer(start_face, outer.clone())
            .map_err(|error| BrepError::Rejected {
                entity: "revolution start cap",
                reason: error.to_string(),
            })?;
        out_faces.push(start_face);

        let end_surface = face_geometry.surface.transformed(&shift);
        let end_plane_normal = match &end_surface {
            Surface::Plane(pl) => pl.normal(),
            _ => plane_normal,
        };
        let mut end_loops = Vec::new();
        for lp in &loops {
            let mut uses = Vec::new();
            for use_ in &lp.uses {
                let mapped = top_edge_for(
                    profile,
                    &mut builder,
                    &mut vpool,
                    &mut base_v,
                    &mut rot_v,
                    &mut base_edges,
                    &mut top_edges,
                    use_.edge,
                )?;
                uses.push(EdgeUse {
                    edge: mapped,
                    sense: use_.sense,
                });
            }
            if rotated_outward.dot(&end_normal) < 0.0 {
                reverse_loop_uses(&mut uses);
            }
            end_loops.push(Loop { uses });
        }
        let end_sense = end_plane_normal.dot(&end_normal) >= 0.0;
        let end_face = builder
            .add_face(end_surface, end_sense, end_loops, t)
            .map_err(|error| BrepError::Rejected {
                entity: "revolution end cap",
                reason: error.to_string(),
            })?;
        builder
            .set_face_outer(end_face, outer)
            .map_err(|error| BrepError::Rejected {
                entity: "revolution end cap",
                reason: error.to_string(),
            })?;
        out_faces.push(end_face);
    }

    if out_faces.is_empty() {
        return Err(BrepError::Missing("revolution faces"));
    }
    let shell = builder
        .add_shell(
            out_faces
                .iter()
                .map(|face| FaceUse {
                    face: *face,
                    sense: Sense::Forward,
                })
                .collect(),
            t,
        )
        .map_err(|error| BrepError::Rejected {
            entity: "revolution shell",
            reason: error.to_string(),
        })?;
    builder
        .add_solid(shell)
        .map_err(|error| BrepError::Rejected {
            entity: "revolution solid",
            reason: error.to_string(),
        })?;
    Ok(builder.build())
}

fn curve_bounded_revolve_profile_body(
    file: &MappedFile,
    record: &crate::geom::CurveBoundedSurfaceRecord,
    t: &Tolerances,
) -> Result<Body, BrepError> {
    let precision = t.linear.max(file.uncertainty_mm.unwrap_or(0.0));
    let mut builder = BodyBuilder::new();
    let mut vertices = LooseVertices::new(t.linear.max(1e-6));
    let mut face_infos = Vec::new();
    add_curve_bounded_face(
        file,
        record,
        t,
        precision,
        &mut builder,
        &mut vertices,
        &mut face_infos,
    )?;
    if face_infos.is_empty() {
        return Err(BrepError::Missing("revolution profile"));
    }
    finalize_loose_face_body(builder, &face_infos, t)
}

/// Builds one solid from a `REVOLVED_AREA_SOLID`: its planar
/// curve-bounded profile swept around the axis by the signed angle.
pub fn revolved_area_solid_body(
    file: &MappedFile,
    solid_id: u64,
    t: &Tolerances,
) -> Result<Body, BrepError> {
    let record = revolved_area_solid_record(file, solid_id)
        .ok_or(BrepError::Missing("revolved area solid"))?;
    let profile = curve_bounded_surface_record(file, record.swept_area)
        .ok_or(BrepError::Missing("revolution profile"))?;
    let body = curve_bounded_revolve_profile_body(file, profile, t)?;
    revolved_solid_from_profile(
        &body,
        record.axis.origin,
        record.axis.dir,
        record.angle_rad,
        t,
    )
}

/// Builds one solid from a `REVOLVED_FACE_SOLID`: its planar face profile
/// swept around the axis by the signed angle.
pub fn revolved_face_solid_body(
    file: &MappedFile,
    solid_id: u64,
    t: &Tolerances,
) -> Result<Body, BrepError> {
    let record = revolved_face_solid_record(file, solid_id)
        .ok_or(BrepError::Missing("revolved face solid"))?;
    if face_record(file, record.swept_face).is_none()
        && !oriented_face_record(file, record.swept_face).is_some()
    {
        return Err(BrepError::Missing("revolution profile"));
    }
    let body = build_face_groups_body(
        file,
        &[FaceGroup {
            faces: vec![record.swept_face],
            reversed: false,
            source_id: None,
        }],
        None,
        t,
    )?;
    revolved_solid_from_profile(
        &body,
        record.axis.origin,
        record.axis.dir,
        record.angle_rad,
        t,
    )
}

fn swept_reference_plane(file: &MappedFile, surface_id: u64) -> Result<Plane, BrepError> {
    match kernel_surface(file, surface_id, &mut Vec::new())? {
        Surface::Plane(plane) => Ok(plane),
        _ => Err(BrepError::Unmapped("swept reference surface")),
    }
}

fn swept_directrix_curve(file: &MappedFile, directrix: u64) -> Result<Curve3, BrepError> {
    let mapped = file
        .model
        .curve(directrix)
        .ok_or(BrepError::Unmapped("swept directrix"))?;
    mapped_curve_to_curve3(mapped).ok_or(BrepError::Unmapped("swept directrix"))
}

fn profile_plane(profile: &Body) -> Result<Plane, BrepError> {
    let geometry = profile
        .face(FaceId(0))
        .map_err(|_| BrepError::Missing("swept profile face"))?;
    match &geometry.surface {
        Surface::Plane(plane) => Ok(plane.clone()),
        _ => Err(BrepError::Unmapped("swept profile surface")),
    }
}

/// Places a planar profile at `origin` with its plane axes mapped to the
/// local sweep frame `(x_axis, z_axis)`: the profile u axis follows
/// `x_axis`, v follows `z_axis x x_axis`, and the normal follows `z_axis`.
fn placed_swept_profile(
    profile: &Body,
    source: &Plane,
    origin: Point3<f64>,
    reference_normal: Vector3<f64>,
    tangent: Vector3<f64>,
) -> Result<Body, BrepError> {
    let x = reference_normal
        .try_normalize(1e-12)
        .ok_or(BrepError::Rejected {
            entity: "swept profile frame",
            reason: "reference surface normal is degenerate".into(),
        })?;
    let z = tangent.try_normalize(1e-12).ok_or(BrepError::Rejected {
        entity: "swept profile frame",
        reason: "directrix tangent is degenerate".into(),
    })?;
    if x.dot(&z).abs() > 1e-7 {
        return Err(BrepError::Rejected {
            entity: "swept profile frame",
            reason: "reference normal is not perpendicular to the directrix tangent".into(),
        });
    }
    let y = z
        .cross(&x)
        .try_normalize(1e-12)
        .ok_or(BrepError::Rejected {
            entity: "swept profile frame",
            reason: "swept profile frame is degenerate".into(),
        })?;
    let source_normal = source.normal();
    let source_frame = Matrix3::from_columns(&[source.u_dir(), source.v_dir(), source_normal]);
    let target_frame = Matrix3::from_columns(&[x, y, z]);
    let rotation = target_frame * source_frame.transpose();
    let translation = origin.coords - rotation * source.origin().coords;
    let rigid = Rigid3::new(rotation, translation);
    Ok(transformed_body(profile, &rigid))
}

fn surface_curve_swept_solid_from_profile(
    file: &MappedFile,
    profile: &Body,
    directrix: u64,
    start_param: f64,
    end_param: f64,
    reference_surface: u64,
    t: &Tolerances,
) -> Result<Body, BrepError> {
    let source = profile_plane(profile)?;
    let reference = swept_reference_plane(file, reference_surface)?;
    let normal = reference.normal();
    let tol = t.linear.max(1e-7);
    let curve = swept_directrix_curve(file, directrix)?;
    match &curve {
        Curve3::Line(line) => {
            let direction = line.derivative();
            let dir_len = direction.norm();
            if !dir_len.is_finite() || dir_len <= 1e-12 {
                return Err(BrepError::Unmapped("swept directrix tangent"));
            }
            let tangent = direction / dir_len;
            if tangent.dot(&normal).abs() > 1e-7 {
                return Err(BrepError::Rejected {
                    entity: "swept line directrix",
                    reason: "line directrix is not parallel to the reference plane".into(),
                });
            }
            let start = curve
                .point(start_param)
                .map_err(|_| BrepError::Unmapped("swept directrix start"))?;
            let end = curve
                .point(end_param)
                .map_err(|_| BrepError::Unmapped("swept directrix end"))?;
            if (start - reference.origin()).dot(&normal).abs() > tol
                || (end - reference.origin()).dot(&normal).abs() > tol
            {
                return Err(BrepError::Rejected {
                    entity: "swept line directrix",
                    reason: "line directrix does not lie on the reference plane".into(),
                });
            }
            let sweep = end - start;
            if sweep.norm() <= 1e-12 {
                return Err(BrepError::Missing("swept line extent"));
            }
            let placed = placed_swept_profile(profile, &source, start, normal, tangent)?;
            extruded_solid_from_profile(&placed, sweep, t)
        }
        Curve3::Circle(circle) => {
            let tangent = curve
                .derivative(start_param)
                .map_err(|_| BrepError::Unmapped("swept directrix tangent"))?;
            let circle_normal = circle.normal();
            if circle_normal.cross(&normal).norm() > 1e-7 {
                return Err(BrepError::Rejected {
                    entity: "swept circle directrix",
                    reason: "circle directrix is not parallel to the reference plane".into(),
                });
            }
            if (circle.center() - reference.origin()).dot(&normal).abs() > tol {
                return Err(BrepError::Rejected {
                    entity: "swept circle directrix",
                    reason: "circle directrix does not lie on the reference plane".into(),
                });
            }
            let delta = end_param - start_param;
            if delta.abs() > std::f64::consts::TAU + 1e-7 {
                return Err(BrepError::Rejected {
                    entity: "swept circle directrix",
                    reason: "circle directrix span exceeds one turn".into(),
                });
            }
            let start = curve
                .point(start_param)
                .map_err(|_| BrepError::Unmapped("swept directrix start"))?;
            let placed = placed_swept_profile(profile, &source, start, normal, tangent)?;
            let orientation = if circle_normal.dot(&normal) >= 0.0 {
                1.0
            } else {
                -1.0
            };
            let angle = delta * orientation;
            revolved_solid_from_profile(&placed, circle.center(), normal, angle, t)
        }
        _ => Err(BrepError::Unmapped("swept directrix")),
    }
}

/// Builds one solid from a `SURFACE_CURVE_SWEPT_AREA_SOLID`: its planar
/// curve-bounded profile transported along the line or circular directrix.
pub fn surface_curve_swept_area_solid_body(
    file: &MappedFile,
    solid_id: u64,
    t: &Tolerances,
) -> Result<Body, BrepError> {
    let record = surface_curve_swept_area_solid_record(file, solid_id)
        .ok_or(BrepError::Missing("surface curve swept area solid"))?;
    let profile = curve_bounded_surface_record(file, record.swept_area)
        .ok_or(BrepError::Missing("swept profile"))?;
    let body = curve_bounded_profile_body(file, profile, t)?;
    surface_curve_swept_solid_from_profile(
        file,
        &body,
        record.directrix,
        record.start_param,
        record.end_param,
        record.reference_surface,
        t,
    )
}

/// Builds one solid from a `SURFACE_CURVE_SWEPT_FACE_SOLID`: its planar
/// face-surface profile transported along the line or circular directrix.
pub fn surface_curve_swept_face_solid_body(
    file: &MappedFile,
    solid_id: u64,
    t: &Tolerances,
) -> Result<Body, BrepError> {
    let record = surface_curve_swept_face_solid_record(file, solid_id)
        .ok_or(BrepError::Missing("surface curve swept face solid"))?;
    if face_record(file, record.swept_face).is_none()
        && !oriented_face_record(file, record.swept_face).is_some()
    {
        return Err(BrepError::Missing("swept profile"));
    }
    let body = build_face_groups_body(
        file,
        &[FaceGroup {
            faces: vec![record.swept_face],
            reversed: false,
            source_id: None,
        }],
        None,
        t,
    )?;
    surface_curve_swept_solid_from_profile(
        file,
        &body,
        record.directrix,
        record.start_param,
        record.end_param,
        record.reference_surface,
        t,
    )
}

fn swept_disk_profile(
    radius: f64,
    inner: Option<f64>,
    t: &Tolerances,
) -> Result<(Body, Plane), BrepError> {
    let source = Plane::try_new(Point3::origin(), Vector3::x(), Vector3::y()).map_err(|_| {
        BrepError::Rejected {
            entity: "swept disk profile",
            reason: "degenerate profile plane".into(),
        }
    })?;
    let mut builder = BodyBuilder::new();
    let circle_edge =
        |builder: &mut BodyBuilder, r: f64| -> Result<EdgeId, BrepError> {
            let circle = Circle3::try_new(Point3::origin(), Vector3::x(), Vector3::y(), r)
                .map_err(|_| BrepError::Rejected {
                    entity: "swept disk profile",
                    reason: "degenerate disk circle".into(),
                })?;
            let vertex = builder.add_vertex(Point3::new(r, 0.0, 0.0));
            builder
                .add_edge(
                    Curve3::Circle(circle),
                    (0.0, std::f64::consts::TAU),
                    vertex,
                    vertex,
                    t,
                )
                .map_err(|error| BrepError::Rejected {
                    entity: "swept disk profile",
                    reason: error.to_string(),
                })
        };
    let outer_edge = circle_edge(&mut builder, radius)?;
    let mut loops = vec![Loop {
        uses: vec![EdgeUse {
            edge: outer_edge,
            sense: Sense::Forward,
        }],
    }];
    let mut outer = vec![true];
    if let Some(inner) = inner {
        let inner_edge = circle_edge(&mut builder, inner)?;
        loops.push(Loop {
            uses: vec![EdgeUse {
                edge: inner_edge,
                sense: Sense::Reversed,
            }],
        });
        outer.push(false);
    }
    let face = builder
        .add_face(Surface::Plane(source.clone()), true, loops, t)
        .map_err(|error| BrepError::Rejected {
            entity: "swept disk profile",
            reason: error.to_string(),
        })?;
    builder
        .set_face_outer(face, outer)
        .map_err(|error| BrepError::Rejected {
            entity: "swept disk profile",
            reason: error.to_string(),
        })?;
    Ok((builder.build(), source))
}

fn swept_disk_from_curve(
    profile: &Body,
    source: &Plane,
    curve: &Curve3,
    start_param: f64,
    end_param: f64,
    t: &Tolerances,
) -> Result<Body, BrepError> {
    match curve {
        Curve3::Line(line) => {
            let tangent = line
                .derivative()
                .try_normalize(1e-12)
                .ok_or(BrepError::Unmapped("swept disk directrix tangent"))?;
            let start = curve
                .point(start_param)
                .map_err(|_| BrepError::Unmapped("swept disk directrix start"))?;
            let end = curve
                .point(end_param)
                .map_err(|_| BrepError::Unmapped("swept disk directrix end"))?;
            if (end - start).norm() <= 1e-12 {
                return Err(BrepError::Missing("swept disk extent"));
            }
            let seed = if tangent.x.abs() <= tangent.y.abs() && tangent.x.abs() <= tangent.z.abs() {
                Vector3::x()
            } else if tangent.y.abs() <= tangent.z.abs() {
                Vector3::y()
            } else {
                Vector3::z()
            };
            let normal = (seed - tangent * seed.dot(&tangent))
                .try_normalize(1e-12)
                .ok_or(BrepError::Rejected {
                    entity: "swept disk frame",
                    reason: "disk frame is degenerate".into(),
                })?;
            let placed = placed_swept_profile(profile, source, start, normal, tangent)?;
            extruded_solid_from_profile(&placed, end - start, t)
        }
        Curve3::Circle(circle) => {
            let normal = circle.normal();
            let tangent = curve
                .derivative(start_param)
                .map_err(|_| BrepError::Unmapped("swept disk directrix tangent"))?
                .try_normalize(1e-12)
                .ok_or(BrepError::Unmapped("swept disk directrix tangent"))?;
            let start = curve
                .point(start_param)
                .map_err(|_| BrepError::Unmapped("swept disk directrix start"))?;
            let delta = end_param - start_param;
            if delta.abs() > std::f64::consts::TAU + 1e-7 {
                return Err(BrepError::Rejected {
                    entity: "swept disk circle directrix",
                    reason: "directrix span exceeds one turn".into(),
                });
            }
            let placed = placed_swept_profile(profile, source, start, normal, tangent)?;
            revolved_solid_from_profile(&placed, circle.center(), normal, delta, t)
        }
        _ => Err(BrepError::Unmapped("swept disk directrix")),
    }
}

/// Builds one solid from a `SWEPT_DISK_SOLID`: a circular or annular disk
/// swept normally along a linear or circular directrix.
pub fn swept_disk_solid_body(
    file: &MappedFile,
    solid_id: u64,
    t: &Tolerances,
) -> Result<Body, BrepError> {
    let record =
        swept_disk_solid_record(file, solid_id).ok_or(BrepError::Missing("swept disk solid"))?;
    let mapped = file
        .model
        .curve(record.directrix)
        .ok_or(BrepError::Unmapped("swept disk directrix"))?;
    let curve =
        mapped_curve_to_curve3(mapped).ok_or(BrepError::Unmapped("swept disk directrix"))?;
    let (profile, source) = swept_disk_profile(record.radius_mm, record.inner_radius_mm, t)?;
    swept_disk_from_curve(
        &profile,
        &source,
        &curve,
        record.start_param,
        record.end_param,
        t,
    )
}

/// Builds one oriented sheet body from a closed or open shell (or an
/// oriented shell wrapper) without wrapping it in a solid.
pub fn shell_body(file: &MappedFile, shell_id: u64, t: &Tolerances) -> Result<Body, BrepError> {
    shell_body_with_source(file, shell_id, t).map(|(body, _)| body)
}

/// Builds one oriented shell body and returns its STEP entity provenance.
pub fn shell_body_with_source(
    file: &MappedFile,
    shell_id: u64,
    t: &Tolerances,
) -> Result<(Body, BodySource), BrepError> {
    let shell = resolve_shell(file, shell_id)?;
    build_shells_body_with_source(file, &[shell], None, shell_id, None, t)
}

/// Builds one oriented sheet body from a `SHELL_BASED_SURFACE_MODEL`:
/// every boundary shell becomes a body shell and no solid is created.
pub fn shell_model_body(
    file: &MappedFile,
    model_id: u64,
    t: &Tolerances,
) -> Result<Body, BrepError> {
    shell_model_body_with_source(file, model_id, t).map(|(body, _)| body)
}

/// Builds one shell-model sheet body and returns its STEP entity provenance.
pub fn shell_model_body_with_source(
    file: &MappedFile,
    model_id: u64,
    t: &Tolerances,
) -> Result<(Body, BodySource), BrepError> {
    let model = shell_model_record(file, model_id).ok_or(BrepError::Missing("shell model"))?;
    let mut shells = Vec::with_capacity(model.boundaries.len());
    for boundary in &model.boundaries {
        shells.push(resolve_shell(file, *boundary)?);
    }
    build_shells_body_with_source(file, &shells, None, model_id, None, t)
}

/// Builds one oriented sheet body from a `FACE_BASED_SURFACE_MODEL`: every
/// non-empty `CONNECTED_FACE_SET` becomes one body shell and no solid is
/// created.
pub fn face_based_surface_model_body(
    file: &MappedFile,
    model_id: u64,
    t: &Tolerances,
) -> Result<Body, BrepError> {
    face_based_surface_model_body_with_source(file, model_id, t).map(|(body, _)| body)
}

/// Builds one face-based surface-model sheet body and returns its STEP
/// entity provenance.
pub fn face_based_surface_model_body_with_source(
    file: &MappedFile,
    model_id: u64,
    t: &Tolerances,
) -> Result<(Body, BodySource), BrepError> {
    let model =
        face_based_surface_model_record(file, model_id).ok_or(BrepError::Missing("face model"))?;
    let records = RecordIndex::new(file);
    let mut groups = Vec::with_capacity(model.face_sets.len());
    for &set_id in &model.face_sets {
        let set = records
            .connected_face_set(set_id)
            .ok_or(BrepError::Missing("face set"))?;
        if set.faces.is_empty() {
            continue;
        }
        groups.push(FaceGroup {
            faces: set.faces.clone(),
            reversed: false,
            source_id: Some(set_id),
        });
    }
    if groups.is_empty() {
        return Err(BrepError::Missing("face set"));
    }
    build_face_groups_body_with_source(file, &groups, None, model_id, None, t)
}

impl MappedFile {
    pub(crate) fn brep_index(&self) -> &BrepIndex {
        self.brep_cache.get_or_init(|| BrepIndex::new(self))
    }

    /// Builds the local-coordinate bodies carried by one product
    /// definition's shape representation: every solid, shell-model,
    /// geometric-set, tessellated, CSG, edge-based-wireframe or mapped item in
    /// item order. Wireframe bodies are appended after the other items so
    /// existing body indices stay stable. Mapped items recursively
    /// instantiate the bodies of their mapped representation and place them
    /// with the resolved mapping transform; unresolved transforms and cyclic
    /// mapping chains are rejected when they carry bodies. Occurrence
    /// placements are applied with [`crate::assembly::Rigid3::to_math`] and
    /// [`ocad_build::transformed_body`].
    pub fn definition_bodies(
        &self,
        definition: u64,
        t: &Tolerances,
    ) -> Result<Vec<Body>, BrepError> {
        Ok(self
            .definition_bodies_with_sources(definition, t)?
            .into_iter()
            .map(|mapped| mapped.body)
            .collect())
    }

    /// Builds the local-coordinate bodies carried by one representation's
    /// items, following representation relationships and mapped items. The
    /// item kinds and body ordering match [`Self::definition_bodies`].
    pub fn representation_bodies(
        &self,
        representation: u64,
        t: &Tolerances,
    ) -> Result<Vec<Body>, BrepError> {
        Ok(self
            .representation_bodies_with_sources(representation, t)?
            .into_iter()
            .map(|mapped| mapped.body)
            .collect())
    }

    /// Same as [`Self::definition_bodies`] while also returning the STEP
    /// entity ids each body topology entity was built from.
    pub fn definition_bodies_with_sources(
        &self,
        definition: u64,
        t: &Tolerances,
    ) -> Result<Vec<MappedBody>, BrepError> {
        self.connected_bodies_with_sources(self.connected_definition_items(definition), t)
    }

    /// Same as [`Self::representation_bodies`] while also returning the STEP
    /// entity ids each body topology entity was built from.
    pub fn representation_bodies_with_sources(
        &self,
        representation: u64,
        t: &Tolerances,
    ) -> Result<Vec<MappedBody>, BrepError> {
        self.connected_bodies_with_sources(self.connected_representation_items(representation), t)
    }

    fn connected_bodies_with_sources(
        &self,
        items: Vec<u64>,
        t: &Tolerances,
    ) -> Result<Vec<MappedBody>, BrepError> {
        let mut bodies = Vec::new();
        let mut stack = Vec::new();
        let mut wireframe = Vec::new();
        for item in items {
            if self.is_wireframe_model(item) {
                wireframe.push(item);
            } else {
                self.append_item_bodies_with_sources(item, t, &mut stack, &mut bodies)?;
            }
        }
        for item in wireframe {
            self.append_item_bodies_with_sources(item, t, &mut stack, &mut bodies)?;
        }
        Ok(bodies)
    }

    fn is_wireframe_model(&self, item: u64) -> bool {
        edge_based_wireframe_model_record(self, item).is_some()
            || shell_based_wireframe_model_record(self, item).is_some()
    }

    fn append_item_bodies_with_sources(
        &self,
        item: u64,
        t: &Tolerances,
        stack: &mut Vec<u64>,
        bodies: &mut Vec<MappedBody>,
    ) -> Result<(), BrepError> {
        if let Some(mapped) = self
            .mappings
            .mapped_items
            .iter()
            .find(|mapped| mapped.entity_id == item)
        {
            return self.append_mapped_bodies_with_sources(mapped, t, stack, bodies);
        }
        if solid_record(self, item).is_some() {
            return push_sourced_body(solid_body_with_source(self, item, t), bodies);
        }
        if shell_model_record(self, item).is_some() {
            return push_sourced_body(shell_model_body_with_source(self, item, t), bodies);
        }
        if face_based_surface_model_record(self, item).is_some() {
            return push_sourced_body(
                face_based_surface_model_body_with_source(self, item, t),
                bodies,
            );
        }
        let mut plain = Vec::new();
        self.append_item_bodies(item, t, stack, &mut plain)?;
        for body in plain {
            bodies.push(MappedBody {
                body,
                source: BodySource::item_only(item),
            });
        }
        Ok(())
    }

    fn append_mapped_bodies_with_sources(
        &self,
        mapped: &MappedItemRecord,
        t: &Tolerances,
        stack: &mut Vec<u64>,
        bodies: &mut Vec<MappedBody>,
    ) -> Result<(), BrepError> {
        let Some(rep) = mapped.mapped_representation else {
            return Ok(());
        };
        if stack.contains(&rep) {
            return Err(BrepError::Rejected {
                entity: "mapped representation",
                reason: "cyclic mapping chain".into(),
            });
        }
        stack.push(rep);
        let mut inner = Vec::new();
        let mut failed = None;
        for item in self.connected_representation_items(rep) {
            if let Err(error) = self.append_item_bodies_with_sources(item, t, stack, &mut inner) {
                failed = Some(error);
                break;
            }
        }
        stack.pop();
        if let Some(error) = failed {
            return Err(error);
        }
        if inner.is_empty() {
            return Ok(());
        }
        let transform = match &mapped.transform {
            Some(MappingTransform::ThreeD(transform)) => transform,
            Some(MappingTransform::TwoD(_)) => {
                return Err(BrepError::Rejected {
                    entity: "mapped item",
                    reason: "2D mapping cannot place 3D bodies".into(),
                });
            }
            None => {
                return Err(BrepError::Rejected {
                    entity: "mapped item",
                    reason: "mapping transform is unresolved".into(),
                });
            }
        };
        let rigid = crate::assembly::Rigid3 {
            rotation: transform.rotation,
            translation: transform.translation,
        };
        for mapped_body in inner {
            let body = replica_body(&mapped_body.body, &rigid, transform.scale)?;
            bodies.push(MappedBody {
                body,
                source: mapped_body.source,
            });
        }
        Ok(())
    }

    fn append_item_bodies(
        &self,
        item: u64,
        t: &Tolerances,
        stack: &mut Vec<u64>,
        bodies: &mut Vec<Body>,
    ) -> Result<(), BrepError> {
        if let Some(mapped) = self
            .mappings
            .mapped_items
            .iter()
            .find(|mapped| mapped.entity_id == item)
        {
            return self.append_mapped_bodies(mapped, t, stack, bodies);
        }
        let built: Result<Option<Body>, BrepError> = if solid_record(self, item).is_some() {
            solid_body(self, item, t).map(Some)
        } else if solid_replica_record(self, item).is_some() {
            solid_replica_body(self, item, t).map(Some)
        } else if extruded_area_solid_record(self, item).is_some() {
            extruded_area_solid_body(self, item, t).map(Some)
        } else if extruded_face_solid_record(self, item).is_some() {
            extruded_face_solid_body(self, item, t).map(Some)
        } else if revolved_area_solid_record(self, item).is_some() {
            revolved_area_solid_body(self, item, t).map(Some)
        } else if revolved_face_solid_record(self, item).is_some() {
            revolved_face_solid_body(self, item, t).map(Some)
        } else if surface_curve_swept_area_solid_record(self, item).is_some() {
            surface_curve_swept_area_solid_body(self, item, t).map(Some)
        } else if surface_curve_swept_face_solid_record(self, item).is_some() {
            surface_curve_swept_face_solid_body(self, item, t).map(Some)
        } else if swept_disk_solid_record(self, item).is_some() {
            swept_disk_solid_body(self, item, t).map(Some)
        } else if shell_model_record(self, item).is_some() {
            shell_model_body(self, item, t).map(Some)
        } else if face_based_surface_model_record(self, item).is_some() {
            face_based_surface_model_body(self, item, t).map(Some)
        } else if geometric_set_record(self, item).is_some() {
            geometric_set_body(self, item, t)
        } else if geometric_set_replica_record(self, item).is_some() {
            geometric_set_model_body(self, item, t, 0)
        } else if tessellated_shape_record(self, item).is_some()
            || tessellated_face_record(self, item).is_some()
        {
            tessellated_body(self, item, t)
        } else if edge_based_wireframe_model_record(self, item).is_some() {
            edge_based_wireframe_body(self, item, t)
        } else if shell_based_wireframe_model_record(self, item).is_some() {
            shell_based_wireframe_model_body(self, item, t)
        } else if csg_primitive_record(self, item).is_some()
            || boolean_result_record(self, item).is_some()
        {
            csg_body(self, item, t)
        } else {
            return Ok(());
        };
        // A shape whose records reference missing entities is dropped while
        // the remaining shapes still build.
        match built {
            Ok(Some(body)) => bodies.push(body),
            Ok(None) | Err(BrepError::Missing(_)) => {}
            Err(error) => return Err(error),
        }
        Ok(())
    }

    fn append_mapped_bodies(
        &self,
        mapped: &MappedItemRecord,
        t: &Tolerances,
        stack: &mut Vec<u64>,
        bodies: &mut Vec<Body>,
    ) -> Result<(), BrepError> {
        let mut placed = Vec::new();
        self.append_mapped_bodies_with_sources(mapped, t, stack, &mut placed)?;
        bodies.extend(placed.into_iter().map(|mapped| mapped.body));
        Ok(())
    }

    fn append_uncovered_items(
        &self,
        items: impl IntoIterator<Item = u64>,
        covered: &[u64],
        t: &Tolerances,
        out: &mut Vec<Body>,
    ) -> Result<(), BrepError> {
        let mut stack = Vec::new();
        for id in items {
            if covered.contains(&id) {
                continue;
            }
            self.append_item_bodies(id, t, &mut stack, out)?;
        }
        Ok(())
    }

    fn cover_items_with_mappings(
        &self,
        items: &[u64],
        covered: &mut Vec<u64>,
        stack: &mut Vec<u64>,
    ) {
        for &item in items {
            if let Some(mapped) = self
                .mappings
                .mapped_items
                .iter()
                .find(|mapped| mapped.entity_id == item)
                && let Some(rep) = mapped.mapped_representation
                && !stack.contains(&rep)
            {
                stack.push(rep);
                let mapped_items = self.connected_representation_items(rep);
                self.cover_items_with_mappings(&mapped_items, covered, stack);
                stack.pop();
            }
            if !covered.contains(&item) {
                covered.push(item);
            }
        }
    }

    /// Builds every body of the file in world coordinates, walking the
    /// assembly occurrence tree from its root definitions and applying each
    /// occurrence placement on the way down. Files without assembly
    /// products fall back to every solid and shell model in record order.
    pub fn instantiated_bodies(&self, t: &Tolerances) -> Result<Vec<Body>, BrepError> {
        let mut out = Vec::new();
        if self.assembly.occurrences.is_empty() {
            let mut covered = Vec::new();
            if !self.assembly.products.is_empty() {
                let mut seen = Vec::new();
                for product in &self.assembly.products {
                    if seen.contains(&product.definition) {
                        continue;
                    }
                    seen.push(product.definition);
                    let items = self.connected_definition_items(product.definition);
                    self.cover_items_with_mappings(&items, &mut covered, &mut Vec::new());
                    let local = self.definition_bodies(product.definition, t)?;
                    out.extend(local);
                }
            }
            // Mapped items outside the product chain still place their
            // source geometry: instantiate each once and cover its mapped
            // representation so the fallback below does not emit the
            // source items untransformed as well.
            for mapped in &self.mappings.mapped_items {
                if covered.contains(&mapped.entity_id) {
                    continue;
                }
                let mut placed = Vec::new();
                self.append_mapped_bodies(mapped, t, &mut Vec::new(), &mut placed)?;
                out.extend(placed);
                let mut ids = Vec::new();
                self.cover_items_with_mappings(&[mapped.entity_id], &mut ids, &mut Vec::new());
                for id in ids {
                    if !covered.contains(&id) {
                        covered.push(id);
                    }
                }
            }
            // The product chain can miss the geometry on files whose product
            // structure is incomplete: shape representations only carry a
            // subset of the records, leaving solids and shell models that no
            // representation references at all. The B-rep records are still
            // the truth, so append whatever the chain did not cover, in
            // record order (a fully covered or product-less file therefore
            // keeps its previous output).
            self.append_uncovered_items(
                self.solids.iter().map(|solid| solid.id),
                &covered,
                t,
                &mut out,
            )?;
            self.append_uncovered_items(
                self.solid_replicas.iter().map(|replica| replica.id),
                &covered,
                t,
                &mut out,
            )?;
            self.append_uncovered_items(
                self.extruded_area_solids.iter().map(|record| record.id),
                &covered,
                t,
                &mut out,
            )?;
            self.append_uncovered_items(
                self.extruded_face_solids.iter().map(|record| record.id),
                &covered,
                t,
                &mut out,
            )?;
            self.append_uncovered_items(
                self.revolved_area_solids.iter().map(|record| record.id),
                &covered,
                t,
                &mut out,
            )?;
            self.append_uncovered_items(
                self.revolved_face_solids.iter().map(|record| record.id),
                &covered,
                t,
                &mut out,
            )?;
            self.append_uncovered_items(
                self.surface_curve_swept_area_solids
                    .iter()
                    .map(|record| record.id),
                &covered,
                t,
                &mut out,
            )?;
            self.append_uncovered_items(
                self.surface_curve_swept_face_solids
                    .iter()
                    .map(|record| record.id),
                &covered,
                t,
                &mut out,
            )?;
            self.append_uncovered_items(
                self.swept_disk_solids.iter().map(|record| record.id),
                &covered,
                t,
                &mut out,
            )?;
            self.append_uncovered_items(
                self.shell_models.iter().map(|model| model.id),
                &covered,
                t,
                &mut out,
            )?;
            self.append_uncovered_items(
                self.face_based_surface_models.iter().map(|model| model.id),
                &covered,
                t,
                &mut out,
            )?;
            self.append_uncovered_items(
                self.geometric_sets.iter().map(|set| set.id),
                &covered,
                t,
                &mut out,
            )?;
            self.append_uncovered_items(
                self.geometric_set_replicas.iter().map(|replica| replica.id),
                &covered,
                t,
                &mut out,
            )?;
            let rep_owned: BTreeSet<u64> = self
                .assembly
                .rep_items
                .values()
                .flatten()
                .copied()
                .collect();
            let include_rep_owned = self.assembly.products.is_empty();
            let shapes = self
                .tessellated_shapes
                .iter()
                .map(|shape| shape.id)
                .filter(|id| include_rep_owned || !rep_owned.contains(id));
            self.append_uncovered_items(shapes, &covered, t, &mut out)?;
            let owned_faces: BTreeSet<u64> = self
                .tessellated_shapes
                .iter()
                .flat_map(|shape| shape.items.iter().copied())
                .collect();
            let faces = self
                .tessellated_faces
                .iter()
                .map(|face| face.id)
                .filter(|id| !owned_faces.contains(id))
                .filter(|id| include_rep_owned || !rep_owned.contains(id));
            self.append_uncovered_items(faces, &covered, t, &mut out)?;
            self.append_uncovered_items(
                self.edge_based_wireframe_models
                    .iter()
                    .map(|model| model.id),
                &covered,
                t,
                &mut out,
            )?;
            self.append_uncovered_items(
                self.shell_based_wireframe_models
                    .iter()
                    .map(|model| model.id),
                &covered,
                t,
                &mut out,
            )?;
            return Ok(out);
        }
        let mut roots = Vec::new();
        if let Some(root) = self.assembly_root() {
            roots.push(root);
        } else {
            let children: Vec<u64> = self
                .assembly
                .occurrences
                .iter()
                .map(|o| o.child_definition)
                .collect();
            for occ in &self.assembly.occurrences {
                if !children.contains(&occ.parent_definition)
                    && !roots.contains(&occ.parent_definition)
                {
                    roots.push(occ.parent_definition);
                }
            }
            roots.sort_unstable();
        }
        let mut stack = Vec::new();
        for root in roots {
            self.walk_definition(root, None, t, &mut out, &mut stack)?;
        }
        Ok(out)
    }

    fn walk_definition(
        &self,
        definition: u64,
        transform: Option<crate::assembly::Similarity3>,
        t: &Tolerances,
        out: &mut Vec<Body>,
        stack: &mut Vec<u64>,
    ) -> Result<(), BrepError> {
        if stack.contains(&definition) {
            return Err(BrepError::Rejected {
                entity: "assembly",
                reason: "cyclic occurrence hierarchy".into(),
            });
        }
        stack.push(definition);
        // A placement that exists in the file but cannot be a proper
        // similarity (non-positive scale, non-orthonormal, or left-handed
        // cartesian operator) is refused here rather than placed at a
        // silently wrong identity.
        for occurrence in self.occurrences_of(definition) {
            if let Some(&reason) = self.assembly.rejected_occurrences.get(&occurrence.id) {
                return Err(BrepError::Rejected {
                    entity: "assembly placement",
                    reason: reason.to_string(),
                });
            }
        }
        for body in self.definition_bodies(definition, t)? {
            match transform {
                Some(similarity) => {
                    let rigid = similarity.rigid_part();
                    let rigid = crate::assembly::Rigid3 {
                        rotation: rigid.rotation,
                        translation: rigid.translation,
                    };
                    out.push(replica_body(&body, &rigid, similarity.scale)?);
                }
                None => out.push(body),
            }
        }
        for occurrence in self.occurrences_of(definition) {
            let child = self.occurrence_transform(occurrence);
            let combined = compose_similarity(transform, child);
            self.walk_definition(occurrence.child_definition, combined, t, out, stack)?;
        }
        stack.pop();
        Ok(())
    }
}

/// Appends a built body with its source, dropping bodies whose records are
/// missing while keeping the remaining shapes building.
fn push_sourced_body(
    result: Result<(Body, BodySource), BrepError>,
    bodies: &mut Vec<MappedBody>,
) -> Result<(), BrepError> {
    match result {
        Ok((body, source)) => bodies.push(MappedBody { body, source }),
        Err(BrepError::Missing(_)) => {}
        Err(error) => return Err(error),
    }
    Ok(())
}

fn compose_similarity(
    outer: Option<crate::assembly::Similarity3>,
    inner: Option<crate::assembly::Similarity3>,
) -> Option<crate::assembly::Similarity3> {
    match (outer, inner) {
        (None, None) => None,
        (Some(o), None) => Some(o),
        (None, Some(i)) => Some(i),
        (Some(o), Some(i)) => Some(o.compose(&i)),
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
pub(crate) mod tests {
    use super::*;
    use crate::source::SourceTopology;
    use crate::test_support::parse_text;

    fn loose_body_from_text(text: &str, set_id: u64) -> Body {
        let file = parse_text(text);
        geometric_set_body(&file, set_id, &Tolerances::spike())
            .unwrap()
            .expect("loose body")
    }

    fn roundtrip_loose(body: &Body) -> Body {
        let text = crate::write::write_step(&[body], &crate::write::StepWriteOptions::default())
            .expect("write loose body");
        let file = parse_text(&text);
        let bodies = file
            .instantiated_bodies(&Tolerances::spike())
            .expect("instantiate loose body");
        assert_eq!(bodies.len(), 1, "one loose body after re-read");
        bodies.into_iter().next().unwrap()
    }

    #[test]
    fn cached_record_lookups_handle_unsorted_topology_lists() {
        let body = ocad_build::prim::box_solid([0.0, 0.0, 0.0], 10.0, 20.0, 30.0).unwrap();
        let text = crate::write::write_step(&[&body], &crate::write::StepWriteOptions::default())
            .expect("write box");
        let t = Tolerances::spike();
        let ordered = parse_text(&text);
        let solid_id = ordered.solids[0].id;
        let reference = solid_body(&ordered, solid_id, &t).unwrap();
        let reference_volume =
            ocad_topoalgo::solid_volume(&reference, ocad_topo::SolidId(0), &t).unwrap();

        let mut reversed = parse_text(&text);
        reversed.faces.reverse();
        reversed.oriented_faces.reverse();
        reversed.bounds.reverse();
        reversed.loops.reverse();
        reversed.poly_loops.reverse();
        reversed.vertex_loops.reverse();
        reversed.edge_curves.reverse();
        reversed.oriented_edges.reverse();
        reversed.vertex_points.reverse();
        reversed.shells.reverse();
        reversed.oriented_shells.reverse();
        reversed.solids.reverse();
        reversed.connected_face_sets.reverse();
        let body = solid_body(&reversed, solid_id, &t).unwrap();
        let volume = ocad_topoalgo::solid_volume(&body, ocad_topo::SolidId(0), &t).unwrap();
        assert!(
            (volume - reference_volume).abs() <= 1e-9,
            "volume {volume} vs {reference_volume}"
        );
        assert_eq!(body.topo().len_faces(), reference.topo().len_faces());
    }

    #[test]
    fn unbounded_surface_in_geometric_set_does_not_inflate_bounds() {
        let text = QUAD_SHELLS.replace(
            "#45=SHAPE_REPRESENTATION('SR',(#38),$);\n",
            "#45=SHAPE_REPRESENTATION('SR',(#38,#55),$);\n\
#50=CARTESIAN_POINT('',(0.,100.,0.));\n\
#51=DIRECTION('',(0.,0.,1.));\n\
#52=DIRECTION('',(1.,0.,0.));\n\
#53=AXIS2_PLACEMENT_3D('',#50,#51,#52);\n\
#54=PLANE('',#53);\n\
#55=GEOMETRIC_CURVE_SET('',(#54));\n",
        );
        let file = parse_text(&text);
        let bodies = file.definition_bodies(43, &Tolerances::spike()).unwrap();
        assert_eq!(bodies.len(), 1);
        let (min, max) = file.definition_bounds(43).unwrap();
        assert!((min - Point3::new(0.0, 0.0, 0.0)).norm() < 1e-9, "{min:?}");
        assert!((max - Point3::new(1.0, 1.0, 0.0)).norm() < 1e-9, "{max:?}");
    }

    #[test]
    fn windowed_surface_in_geometric_set_uses_its_window_bounds() {
        let text = QUAD_SHELLS.replace(
            "#45=SHAPE_REPRESENTATION('SR',(#38),$);\n",
            "#45=SHAPE_REPRESENTATION('SR',(#38,#56),$);\n\
#50=CARTESIAN_POINT('',(0.,0.,0.));\n\
#51=DIRECTION('',(0.,0.,1.));\n\
#52=DIRECTION('',(1.,0.,0.));\n\
#53=AXIS2_PLACEMENT_3D('',#50,#51,#52);\n\
#54=CYLINDRICAL_SURFACE('',#53,1.);\n\
#55=RECTANGULAR_TRIMMED_SURFACE('',#54,0.,1.5707963267948966,100.,102.,.T.,.T.);\n\
#56=GEOMETRIC_SET('',(#55));\n",
        );
        let file = parse_text(&text);
        let bodies = file.definition_bodies(43, &Tolerances::spike()).unwrap();
        assert_eq!(bodies.len(), 2);
        let (min, max) = file.definition_bounds(43).unwrap();
        assert!((min - Point3::new(0.0, 0.0, 0.0)).norm() < 1e-9, "{min:?}");
        assert!(
            (max - Point3::new(1.0, 1.0, 102.0)).norm() < 1e-9,
            "{max:?}"
        );
    }

    #[test]
    fn geometric_set_contributes_definition_bounds() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(1.,0.,0.));\n\
#3=VECTOR('',#2,1.);\n\
#4=LINE('',#1,#3);\n\
#5=TRIMMED_CURVE('',#4,(0.),(2.),.T.,.PARAMETER.);\n\
#6=CARTESIAN_POINT('',(10.,5.,0.));\n\
#7=DIRECTION('',(0.,0.,1.));\n\
#8=AXIS2_PLACEMENT_3D('',#1,#7,#2);\n\
#9=CIRCLE('',#8,2.);\n\
#10=GEOMETRIC_SET('',(#5,#6,#9));\n\
#20=PRODUCT('p','P','',());\n\
#21=PRODUCT_DEFINITION_FORMATION('','',#20);\n\
#22=PRODUCT_DEFINITION('','',#21,$);\n\
#23=PRODUCT_DEFINITION_SHAPE('','',#22);\n\
#24=SHAPE_REPRESENTATION('SR',(#10),$);\n\
#25=SHAPE_DEFINITION_REPRESENTATION(#23,#24);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
        let bodies = file.definition_bodies(22, &Tolerances::spike()).unwrap();
        assert_eq!(bodies.len(), 1);
        let (min, max) = file.definition_bounds(22).unwrap();
        assert!(
            (min - Point3::new(-2.0, -2.0, 0.0)).norm() < 1e-9,
            "{min:?}"
        );
        assert!((max - Point3::new(10.0, 5.0, 0.0)).norm() < 1e-9, "{max:?}");
    }

    #[test]
    fn geometric_set_replica_scales_definition_bounds() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(1.,2.,3.));\n\
#2=GEOMETRIC_SET('',(#1));\n\
#3=CARTESIAN_POINT('',(10.,0.,0.));\n\
#4=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',*,*,#3,2.,*);\n\
#5=GEOMETRIC_SET_REPLICA('',*,#2,#4);\n\
#20=PRODUCT('p','P','',());\n\
#21=PRODUCT_DEFINITION_FORMATION('','',#20);\n\
#22=PRODUCT_DEFINITION('','',#21,$);\n\
#23=PRODUCT_DEFINITION_SHAPE('','',#22);\n\
#24=SHAPE_REPRESENTATION('SR',(#5),$);\n\
#25=SHAPE_DEFINITION_REPRESENTATION(#23,#24);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
        let (min, max) = file.definition_bounds(22).unwrap();
        assert!((min - Point3::new(12.0, 4.0, 6.0)).norm() < 1e-9, "{min:?}");
        assert!((max - Point3::new(12.0, 4.0, 6.0)).norm() < 1e-9, "{max:?}");
    }

    #[test]
    fn polyline_edge_geometry_assembles_as_spline() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=CARTESIAN_POINT('',(2.,0.,0.));\n\
#3=CARTESIAN_POINT('',(2.,3.,0.));\n\
#4=POLYLINE('',(#1,#2,#3));\n\
#5=VERTEX_POINT('',#1);\n\
#6=VERTEX_POINT('',#3);\n\
#7=EDGE_CURVE('',#5,#6,#4,.T.);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
        let edge = file.edge_curves.iter().find(|edge| edge.id == 7).unwrap();
        let assembled = assemble_edge(&file, edge, &Tolerances::spike()).unwrap();
        let Curve3::Spline(spline) = &assembled.curve else {
            panic!("expected polyline spline, got {:?}", assembled.curve);
        };
        assert_eq!(spline.degree(), 1);
        assert!((assembled.range.0 - 0.0).abs() < 1e-12);
        assert!((assembled.range.1 - 2.0).abs() < 1e-12);
        assert!(assembled.gap < 1e-12);
        let mid = assembled
            .curve
            .point(0.5 * (assembled.range.0 + assembled.range.1))
            .unwrap();
        assert!((mid - Point3::new(2.0, 0.0, 0.0)).norm() < 1e-12, "{mid:?}");
    }

    #[test]
    fn geometric_curve_set_builds_welded_edges_and_points() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(1.,0.,0.));\n\
#3=VECTOR('',#2,1.);\n\
#4=LINE('',#1,#3);\n\
#5=TRIMMED_CURVE('',#4,(0.),(2.),.T.,.PARAMETER.);\n\
#6=CARTESIAN_POINT('',(2.,0.,0.));\n\
#7=CARTESIAN_POINT('',(2.,3.,0.));\n\
#8=CARTESIAN_POINT('',(4.,3.,0.));\n\
#9=POLYLINE('',(#6,#7,#8));\n\
#10=CARTESIAN_POINT('',(10.,0.,0.));\n\
#11=GEOMETRIC_CURVE_SET('',(#5,#9,#10));\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let body = loose_body_from_text(text, 11);
        let topo = body.topo();
        assert_eq!(topo.len_vertices(), 5);
        assert_eq!(topo.len_edges(), 3);
        assert_eq!(topo.len_faces(), 0);
        let points: Vec<Point3<f64>> = (0..topo.len_vertices())
            .map(|i| body.point(VertexId(i as u32)).unwrap())
            .collect();
        assert!(
            points
                .iter()
                .any(|p| (p - Point3::new(10.0, 0.0, 0.0)).norm() <= 1e-9)
        );
        let back = roundtrip_loose(&body);
        assert_eq!(back.topo().len_vertices(), 5);
        assert_eq!(back.topo().len_edges(), 3);
        assert_eq!(back.topo().len_faces(), 0);
    }

    #[test]
    fn loose_body_item_name_round_trips_through_labels() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=CARTESIAN_POINT('',(2.,0.,0.));\n\
#3=POLYLINE('',(#1,#2));\n\
#11=GEOMETRIC_CURVE_SET('wire_edges',(#3));\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        let body = loose_body_from_text(text, 11);
        let source = crate::source::BodySource::item_only(11);
        let labels = file.body_labels(&source);
        assert_eq!(labels.body(), Some("wire_edges"));
        let part = crate::write::StepPart::from(&body).with_labels(labels.clone());
        let written =
            crate::write::write_parts(&[part], &crate::write::StepWriteOptions::default()).unwrap();
        assert!(
            written.contains("GEOMETRIC_CURVE_SET('wire_edges',"),
            "{written}"
        );
        let back = parse_text(&written);
        let set_id = back
            .entities
            .values()
            .find(|entity| entity.keyword == "geometric_curve_set")
            .map(|entity| entity.id)
            .expect("geometric curve set");
        let back_labels = back.body_labels(&crate::source::BodySource::item_only(set_id));
        assert_eq!(back_labels.body(), Some("wire_edges"));
        assert_eq!(back_labels, labels);
    }

    #[test]
    fn offset_curve_loose_body_round_trips() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=CIRCLE('',#4,1.);\n\
#6=DIRECTION('',(0.,0.,1.));\n\
#7=OFFSET_CURVE_3D('',#5,2.,.F.,#6);\n\
#8=GEOMETRIC_CURVE_SET('',(#7));\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let body = loose_body_from_text(text, 8);
        assert_eq!(body.topo().len_vertices(), 1);
        assert_eq!(body.topo().len_edges(), 1);
        assert_eq!(body.topo().len_faces(), 0);
        // ISO ref_direction x tangent: +Z x (+Y) = -X, so a +2 distance
        // lands at (-1, 0, 0) on the unit circle.
        let point = body.point(VertexId(0)).unwrap();
        assert!(
            (point - Point3::new(-1.0, 0.0, 0.0)).norm() < 1e-9,
            "{point:?}"
        );
        let back = roundtrip_loose(&body);
        assert_eq!(back.topo().len_vertices(), 1);
        assert_eq!(back.topo().len_edges(), 1);
        let point = back.point(VertexId(0)).unwrap();
        assert!(
            (point - Point3::new(-1.0, 0.0, 0.0)).norm() < 1e-9,
            "{point:?}"
        );
        let written =
            crate::write::write_step(&[&body], &crate::write::StepWriteOptions::default()).unwrap();
        assert!(written.contains("OFFSET_CURVE_3D('',#"));
    }

    #[test]
    fn faceted_brep_with_poly_loops_and_oriented_face_builds_solid() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=CARTESIAN_POINT('',(1.,0.,0.));\n\
#3=CARTESIAN_POINT('',(0.,1.,0.));\n\
#4=CARTESIAN_POINT('',(0.,0.,1.));\n\
#11=FACE_OUTER_BOUND('',#21,.T.);\n\
#12=FACE_OUTER_BOUND('',#22,.T.);\n\
#13=FACE_OUTER_BOUND('',#23,.T.);\n\
#14=FACE_OUTER_BOUND('',#24,.T.);\n\
#21=POLY_LOOP('',(#1,#3,#2));\n\
#22=POLY_LOOP('',(#1,#2,#4));\n\
#23=POLY_LOOP('',(#1,#4,#3));\n\
#24=POLY_LOOP('',(#2,#3,#4));\n\
#31=FACE('',(#11));\n\
#32=FACE('',(#12));\n\
#33=FACE('',(#13));\n\
#34=FACE('',(#14));\n\
#35=ORIENTED_FACE('',*,#34,.T.);\n\
#40=CLOSED_SHELL('',(#31,#32,#33,#35));\n\
#41=FACETED_BREP('tet',#40);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        assert_eq!(file.poly_loops.len(), 4);
        assert_eq!(file.oriented_faces.len(), 1);
        assert_eq!(file.solids.len(), 1);
        assert_eq!(file.solids[0].id, 41);
        let body = crate::brep::solid_body(&file, 41, &Tolerances::spike()).unwrap();
        assert_eq!(body.topo().len_vertices(), 4);
        assert_eq!(body.topo().len_edges(), 6);
        assert_eq!(body.topo().len_faces(), 4);
        assert_eq!(body.topo().len_solids(), 1);
        let volume = ocad_topoalgo::measure::solid_volume(
            &body,
            ocad_topo::SolidId(0),
            &Tolerances::spike(),
        )
        .unwrap();
        assert!((volume.abs() - 1.0 / 6.0).abs() < 1e-9, "{volume}");
        let written =
            crate::write::write_step(&[&body], &crate::write::StepWriteOptions::default()).unwrap();
        let back = parse_text(&written);
        let solid_id = back.solids[0].id;
        let rebuilt = crate::brep::solid_body(&back, solid_id, &Tolerances::spike()).unwrap();
        assert_eq!(rebuilt.topo().len_vertices(), 4);
        assert_eq!(rebuilt.topo().len_edges(), 6);
        assert_eq!(rebuilt.topo().len_faces(), 4);
        let volume = ocad_topoalgo::measure::solid_volume(
            &rebuilt,
            ocad_topo::SolidId(0),
            &Tolerances::spike(),
        )
        .unwrap();
        assert!((volume.abs() - 1.0 / 6.0).abs() < 1e-9, "{volume}");
        let flipped_text = text.replace(
            "#35=ORIENTED_FACE('',*,#34,.T.);",
            "#35=ORIENTED_FACE('',*,#34,.F.);",
        );
        let flipped_file = parse_text(&flipped_text);
        let flipped = crate::brep::solid_body(&flipped_file, 41, &Tolerances::spike()).unwrap();
        assert_eq!(flipped.topo().len_faces(), 4);
        assert!(!flipped.face(FaceId(3)).unwrap().sense);
    }

    #[test]
    fn edge_based_wireframe_model_builds_and_round_trips_loose_edges() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=CARTESIAN_POINT('',(2.,0.,0.));\n\
#3=CARTESIAN_POINT('',(2.,3.,0.));\n\
#4=DIRECTION('',(1.,0.,0.));\n\
#5=VECTOR('',#4,1.);\n\
#6=LINE('',#1,#5);\n\
#7=VERTEX_POINT('',#1);\n\
#8=VERTEX_POINT('',#2);\n\
#9=EDGE_CURVE('',#7,#8,#6,.T.);\n\
#10=DIRECTION('',(0.,1.,0.));\n\
#11=VECTOR('',#10,1.);\n\
#12=LINE('',#2,#11);\n\
#13=VERTEX_POINT('',#3);\n\
#14=EDGE_CURVE('',#8,#13,#12,.T.);\n\
#15=ORIENTED_EDGE('',*,*,#9,.F.);\n\
#16=CONNECTED_EDGE_SET('edges',(#15,#14));\n\
#17=EDGE_BASED_WIREFRAME_MODEL('wire',(#16));\n\
#18=EDGE_BASED_WIREFRAME_SHAPE_REPRESENTATION('rep',(#17),$);\n\
#19=PRODUCT('p','part','',());\n\
#20=PRODUCT_DEFINITION_FORMATION('','',#19);\n\
#21=PRODUCT_DEFINITION('','',#20,$);\n\
#22=PRODUCT_DEFINITION_SHAPE('','',#21);\n\
#23=SHAPE_DEFINITION_REPRESENTATION(#22,#18);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        let bodies = file.definition_bodies(21, &Tolerances::spike()).unwrap();
        assert_eq!(bodies.len(), 1);
        let body = &bodies[0];
        assert_eq!(body.topo().len_vertices(), 3);
        assert_eq!(body.topo().len_edges(), 2);
        assert_eq!(body.topo().len_faces(), 0);
        assert_eq!(body.topo().len_solids(), 0);
        let (min, max) = file.definition_bounds(21).unwrap();
        assert!((min - Point3::new(0.0, 0.0, 0.0)).norm() < 1e-9, "{min:?}");
        assert!((max - Point3::new(2.0, 3.0, 0.0)).norm() < 1e-9, "{max:?}");
        let written =
            crate::write::write_step(&[body], &crate::write::StepWriteOptions::default()).unwrap();
        let back = parse_text(&written);
        let back_bodies = back.instantiated_bodies(&Tolerances::spike()).unwrap();
        assert_eq!(back_bodies.len(), 1);
        assert_eq!(back_bodies[0].topo().len_vertices(), 3);
        assert_eq!(back_bodies[0].topo().len_edges(), 2);
        assert_eq!(back_bodies[0].topo().len_faces(), 0);
    }

    #[test]
    fn shell_based_wireframe_model_builds_and_round_trips_loose_geometry() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=CARTESIAN_POINT('',(2.,0.,0.));\n\
#3=CARTESIAN_POINT('',(2.,3.,0.));\n\
#4=CARTESIAN_POINT('',(5.,5.,5.));\n\
#5=CARTESIAN_POINT('',(7.,0.,0.));\n\
#6=DIRECTION('',(1.,0.,0.));\n\
#7=VECTOR('',#6,1.);\n\
#8=LINE('',#1,#7);\n\
#9=VERTEX_POINT('',#1);\n\
#10=VERTEX_POINT('',#2);\n\
#11=EDGE_CURVE('',#9,#10,#8,.T.);\n\
#12=DIRECTION('',(0.,1.,0.));\n\
#13=VECTOR('',#12,1.);\n\
#14=LINE('',#2,#13);\n\
#15=VERTEX_POINT('',#3);\n\
#16=EDGE_CURVE('',#10,#15,#14,.T.);\n\
#17=ORIENTED_EDGE('',*,*,#11,.F.);\n\
#18=EDGE_LOOP('',(#17,#16));\n\
#19=VERTEX_POINT('',#4);\n\
#20=VERTEX_LOOP('',#19);\n\
#21=VERTEX_POINT('',#5);\n\
#22=VERTEX_LOOP('',#21);\n\
#23=WIRE_SHELL('wires',(#18,#20));\n\
#24=VERTEX_SHELL('point',#22);\n\
#25=POLYLINE('',(#1,#26,#27));\n\
#26=CARTESIAN_POINT('',(0.,1.,0.));\n\
#27=CARTESIAN_POINT('',(0.,1.,2.));\n\
#28=VERTEX_POINT('',#27);\n\
#29=EDGE_CURVE('',#9,#28,#25,.T.);\n\
#30=EDGE_LOOP('',(#29));\n\
#31=WIRE_SHELL('poly',(#30));\n\
#32=SHELL_BASED_WIREFRAME_MODEL('shell wire',(#23,#24,#31));\n\
#33=SHELL_BASED_WIREFRAME_SHAPE_REPRESENTATION('rep',(#32),$);\n\
#34=PRODUCT('p','part','',());\n\
#35=PRODUCT_DEFINITION_FORMATION('','',#34);\n\
#36=PRODUCT_DEFINITION('','',#35,$);\n\
#37=PRODUCT_DEFINITION_SHAPE('','',#36);\n\
#38=SHAPE_DEFINITION_REPRESENTATION(#37,#33);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        let bodies = file.definition_bodies(36, &Tolerances::spike()).unwrap();
        assert_eq!(bodies.len(), 1);
        let body = &bodies[0];
        assert_eq!(body.topo().len_vertices(), 7);
        assert_eq!(body.topo().len_edges(), 4);
        assert_eq!(body.topo().len_faces(), 0);
        assert_eq!(body.topo().len_solids(), 0);
        let (min, max) = file.definition_bounds(36).unwrap();
        assert!((min - Point3::new(0.0, 0.0, 0.0)).norm() < 1e-9, "{min:?}");
        assert!((max - Point3::new(7.0, 5.0, 5.0)).norm() < 1e-9, "{max:?}");
        let written =
            crate::write::write_step(&[body], &crate::write::StepWriteOptions::default()).unwrap();
        let back = parse_text(&written);
        let back_bodies = back.instantiated_bodies(&Tolerances::spike()).unwrap();
        assert_eq!(back_bodies.len(), 1);
        assert_eq!(back_bodies[0].topo().len_vertices(), 7);
        assert_eq!(back_bodies[0].topo().len_edges(), 4);
        assert_eq!(back_bodies[0].topo().len_faces(), 0);
        let built = crate::brep::shell_based_wireframe_model_body(&file, 32, &Tolerances::spike())
            .unwrap()
            .unwrap();
        assert_eq!(built.topo().len_vertices(), 7);
        assert_eq!(built.topo().len_edges(), 4);
    }

    #[test]
    fn curve_bounded_surface_builds_a_four_edge_face() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=PLANE('',#4);\n\
#6=CARTESIAN_POINT('',(0.,0.,0.));\n\
#7=CARTESIAN_POINT('',(1.,0.,0.));\n\
#8=DIRECTION('',(1.,0.,0.));\n\
#9=VECTOR('',#8,1.);\n\
#10=LINE('',#6,#9);\n\
#11=TRIMMED_CURVE('',#10,(0.),(1.),.T.,.PARAMETER.);\n\
#12=CARTESIAN_POINT('',(1.,0.,0.));\n\
#13=CARTESIAN_POINT('',(1.,1.,0.));\n\
#14=DIRECTION('',(0.,1.,0.));\n\
#15=VECTOR('',#14,1.);\n\
#16=LINE('',#12,#15);\n\
#17=TRIMMED_CURVE('',#16,(0.),(1.),.T.,.PARAMETER.);\n\
#18=CARTESIAN_POINT('',(1.,1.,0.));\n\
#19=CARTESIAN_POINT('',(0.,1.,0.));\n\
#20=DIRECTION('',(-1.,0.,0.));\n\
#21=VECTOR('',#20,1.);\n\
#22=LINE('',#18,#21);\n\
#23=TRIMMED_CURVE('',#22,(0.),(1.),.T.,.PARAMETER.);\n\
#24=CARTESIAN_POINT('',(0.,1.,0.));\n\
#25=DIRECTION('',(0.,-1.,0.));\n\
#26=VECTOR('',#25,1.);\n\
#27=LINE('',#24,#26);\n\
#28=TRIMMED_CURVE('',#27,(0.),(1.),.T.,.PARAMETER.);\n\
#29=COMPOSITE_CURVE_SEGMENT(.CONTINUOUS.,.T.,#11);\n\
#30=COMPOSITE_CURVE_SEGMENT(.CONTINUOUS.,.T.,#17);\n\
#31=COMPOSITE_CURVE_SEGMENT(.CONTINUOUS.,.T.,#23);\n\
#32=COMPOSITE_CURVE_SEGMENT(.CONTINUOUS.,.T.,#28);\n\
#33=OUTER_BOUNDARY_CURVE('',(#29,#30,#31,#32),.F.);\n\
#34=CURVE_BOUNDED_SURFACE('',#5,(#33),.F.);\n\
#35=GEOMETRIC_SET('',(#34));\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let body = loose_body_from_text(text, 35);
        let topo = body.topo();
        assert_eq!(topo.len_vertices(), 4);
        assert_eq!(topo.len_edges(), 4);
        assert_eq!(topo.len_faces(), 1);
        let face = body.face(FaceId(0)).unwrap();
        assert!(matches!(face.surface, Surface::Plane(_)));
        let loops = topo.face_loops(FaceId(0)).unwrap();
        assert_eq!(loops.len(), 1);
        assert_eq!(loops[0].uses.len(), 4);
        assert_eq!(face.outer, vec![true]);
        let back = roundtrip_loose(&body);
        assert_eq!(back.topo().len_vertices(), 4);
        assert_eq!(back.topo().len_edges(), 4);
        assert_eq!(back.topo().len_faces(), 1);
    }

    #[test]
    fn extruded_area_solid_sweeps_curve_bounded_profile() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=PLANE('',#4);\n\
#6=CARTESIAN_POINT('',(0.,0.,0.));\n\
#7=DIRECTION('',(1.,0.,0.));\n\
#8=VECTOR('',#7,1.);\n\
#9=LINE('',#6,#8);\n\
#10=TRIMMED_CURVE('',#9,(0.),(2.),.T.,.PARAMETER.);\n\
#11=CARTESIAN_POINT('',(2.,0.,0.));\n\
#12=DIRECTION('',(0.,1.,0.));\n\
#13=VECTOR('',#12,1.);\n\
#14=LINE('',#11,#13);\n\
#15=TRIMMED_CURVE('',#14,(0.),(3.),.T.,.PARAMETER.);\n\
#16=CARTESIAN_POINT('',(2.,3.,0.));\n\
#17=DIRECTION('',(-1.,0.,0.));\n\
#18=VECTOR('',#17,1.);\n\
#19=LINE('',#16,#18);\n\
#20=TRIMMED_CURVE('',#19,(0.),(2.),.T.,.PARAMETER.);\n\
#21=CARTESIAN_POINT('',(0.,3.,0.));\n\
#22=DIRECTION('',(0.,-1.,0.));\n\
#23=VECTOR('',#22,1.);\n\
#24=LINE('',#21,#23);\n\
#25=TRIMMED_CURVE('',#24,(0.),(3.),.T.,.PARAMETER.);\n\
#26=COMPOSITE_CURVE_SEGMENT(.CONTINUOUS.,.T.,#10);\n\
#27=COMPOSITE_CURVE_SEGMENT(.CONTINUOUS.,.T.,#15);\n\
#28=COMPOSITE_CURVE_SEGMENT(.CONTINUOUS.,.T.,#20);\n\
#29=COMPOSITE_CURVE_SEGMENT(.CONTINUOUS.,.T.,#25);\n\
#30=OUTER_BOUNDARY_CURVE('',(#26,#27,#28,#29),.F.);\n\
#31=CURVE_BOUNDED_SURFACE('',#5,(#30),.F.);\n\
#32=DIRECTION('',(0.,0.,1.));\n\
#33=EXTRUDED_AREA_SOLID('ext',#31,#32,4.);\n\
#50=PRODUCT('p','P','',());\n\
#51=PRODUCT_DEFINITION_FORMATION('','',#50);\n\
#52=PRODUCT_DEFINITION('','',#51,$);\n\
#53=PRODUCT_DEFINITION_SHAPE('','',#52);\n\
#54=SHAPE_REPRESENTATION('SR',(#33),$);\n\
#55=SHAPE_DEFINITION_REPRESENTATION(#53,#54);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        let t = Tolerances::spike();
        let body = extruded_area_solid_body(&file, 33, &t).unwrap();
        assert_eq!(body.topo().len_vertices(), 8);
        assert_eq!(body.topo().len_edges(), 12);
        assert_eq!(body.topo().len_faces(), 6);
        assert_eq!(body.topo().len_solids(), 1);
        let volume = ocad_topoalgo::solid_volume(&body, ocad_topo::SolidId(0), &t).unwrap();
        assert!((volume - 24.0).abs() < 1e-9, "{volume}");
        let (min, max) = body_bounds(&body);
        assert!((min - Point3::new(0.0, 0.0, 0.0)).norm() < 1e-9, "{min:?}");
        assert!((max - Point3::new(2.0, 3.0, 4.0)).norm() < 1e-9, "{max:?}");

        let bodies = file.definition_bodies(52, &t).unwrap();
        assert_eq!(bodies.len(), 1);
        let (min, max) = file.definition_bounds(52).unwrap();
        assert!((min - Point3::new(0.0, 0.0, 0.0)).norm() < 1e-9, "{min:?}");
        assert!((max - Point3::new(2.0, 3.0, 4.0)).norm() < 1e-9, "{max:?}");

        let written =
            crate::write::write_step(&[&body], &crate::write::StepWriteOptions::default())
                .expect("write extruded solid");
        let back = parse_text(&written);
        let bodies = back.instantiated_bodies(&t).unwrap();
        assert_eq!(bodies.len(), 1);
        let back_volume =
            ocad_topoalgo::solid_volume(&bodies[0], ocad_topo::SolidId(0), &t).unwrap();
        assert!((back_volume - 24.0).abs() < 1e-8, "{back_volume}");
    }

    #[test]
    fn extruded_face_solid_sweeps_face_profile() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=PLANE('',#4);\n\
#6=CARTESIAN_POINT('',(0.,0.,0.));\n\
#7=CARTESIAN_POINT('',(2.,0.,0.));\n\
#8=CARTESIAN_POINT('',(2.,3.,0.));\n\
#9=CARTESIAN_POINT('',(0.,3.,0.));\n\
#10=VERTEX_POINT('',#6);\n\
#11=VERTEX_POINT('',#7);\n\
#12=VERTEX_POINT('',#8);\n\
#13=VERTEX_POINT('',#9);\n\
#14=DIRECTION('',(1.,0.,0.));\n\
#15=VECTOR('',#14,1.);\n\
#16=LINE('',#6,#15);\n\
#17=EDGE_CURVE('',#10,#11,#16,.T.);\n\
#18=DIRECTION('',(0.,1.,0.));\n\
#19=VECTOR('',#18,1.);\n\
#20=LINE('',#7,#19);\n\
#21=EDGE_CURVE('',#11,#12,#20,.T.);\n\
#22=DIRECTION('',(-1.,0.,0.));\n\
#23=VECTOR('',#22,1.);\n\
#24=LINE('',#8,#23);\n\
#25=EDGE_CURVE('',#12,#13,#24,.T.);\n\
#26=DIRECTION('',(0.,-1.,0.));\n\
#27=VECTOR('',#26,1.);\n\
#28=LINE('',#9,#27);\n\
#29=EDGE_CURVE('',#13,#10,#28,.T.);\n\
#30=ORIENTED_EDGE('',*,*,#17,.T.);\n\
#31=ORIENTED_EDGE('',*,*,#21,.T.);\n\
#32=ORIENTED_EDGE('',*,*,#25,.T.);\n\
#33=ORIENTED_EDGE('',*,*,#29,.T.);\n\
#34=EDGE_LOOP('',(#30,#31,#32,#33));\n\
#35=FACE_OUTER_BOUND('',#34,.T.);\n\
#36=FACE_SURFACE('',(#35),#5,.T.);\n\
#37=DIRECTION('',(0.,0.,1.));\n\
#38=EXTRUDED_FACE_SOLID('extface',#36,#37,4.);\n\
#50=PRODUCT('p','P','',());\n\
#51=PRODUCT_DEFINITION_FORMATION('','',#50);\n\
#52=PRODUCT_DEFINITION('','',#51,$);\n\
#53=PRODUCT_DEFINITION_SHAPE('','',#52);\n\
#54=SHAPE_REPRESENTATION('SR',(#38),$);\n\
#55=SHAPE_DEFINITION_REPRESENTATION(#53,#54);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        let t = Tolerances::spike();
        let body = extruded_face_solid_body(&file, 38, &t).unwrap();
        assert_eq!(body.topo().len_vertices(), 8);
        assert_eq!(body.topo().len_edges(), 12);
        assert_eq!(body.topo().len_faces(), 6);
        assert_eq!(body.topo().len_solids(), 1);
        let volume = ocad_topoalgo::solid_volume(&body, ocad_topo::SolidId(0), &t).unwrap();
        assert!((volume - 24.0).abs() < 1e-9, "{volume}");
        let (min, max) = body_bounds(&body);
        assert!((min - Point3::new(0.0, 0.0, 0.0)).norm() < 1e-9, "{min:?}");
        assert!((max - Point3::new(2.0, 3.0, 4.0)).norm() < 1e-9, "{max:?}");

        let bodies = file.definition_bodies(52, &t).unwrap();
        assert_eq!(bodies.len(), 1);
        let (min, max) = file.definition_bounds(52).unwrap();
        assert!((min - Point3::new(0.0, 0.0, 0.0)).norm() < 1e-9, "{min:?}");
        assert!((max - Point3::new(2.0, 3.0, 4.0)).norm() < 1e-9, "{max:?}");
    }

    #[test]
    fn revolved_area_solid_sweeps_profile_full_and_quarter_turns() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,-1.,0.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=PLANE('',#4);\n\
#6=CARTESIAN_POINT('',(1.,0.,0.));\n\
#7=DIRECTION('',(1.,0.,0.));\n\
#8=VECTOR('',#7,1.);\n\
#9=LINE('',#6,#8);\n\
#10=TRIMMED_CURVE('',#9,(0.),(1.),.T.,.PARAMETER.);\n\
#11=CARTESIAN_POINT('',(2.,0.,0.));\n\
#12=DIRECTION('',(0.,0.,1.));\n\
#13=VECTOR('',#12,1.);\n\
#14=LINE('',#11,#13);\n\
#15=TRIMMED_CURVE('',#14,(0.),(3.),.T.,.PARAMETER.);\n\
#16=CARTESIAN_POINT('',(2.,0.,3.));\n\
#17=DIRECTION('',(-1.,0.,0.));\n\
#18=VECTOR('',#17,1.);\n\
#19=LINE('',#16,#18);\n\
#20=TRIMMED_CURVE('',#19,(0.),(1.),.T.,.PARAMETER.);\n\
#21=CARTESIAN_POINT('',(1.,0.,3.));\n\
#22=DIRECTION('',(0.,0.,-1.));\n\
#23=VECTOR('',#22,1.);\n\
#24=LINE('',#21,#23);\n\
#25=TRIMMED_CURVE('',#24,(0.),(3.),.T.,.PARAMETER.);\n\
#26=COMPOSITE_CURVE_SEGMENT(.CONTINUOUS.,.T.,#10);\n\
#27=COMPOSITE_CURVE_SEGMENT(.CONTINUOUS.,.T.,#15);\n\
#28=COMPOSITE_CURVE_SEGMENT(.CONTINUOUS.,.T.,#20);\n\
#29=COMPOSITE_CURVE_SEGMENT(.CONTINUOUS.,.T.,#25);\n\
#30=OUTER_BOUNDARY_CURVE('',(#26,#27,#28,#29),.F.);\n\
#31=CURVE_BOUNDED_SURFACE('',#5,(#30),.F.);\n\
#32=CARTESIAN_POINT('',(0.,0.,0.));\n\
#33=DIRECTION('',(0.,0.,1.));\n\
#34=AXIS1_PLACEMENT('',#32,#33);\n\
#40=REVOLVED_AREA_SOLID('full',#31,#34,6.283185307179586);\n\
#41=REVOLVED_AREA_SOLID('quarter',#31,#34,1.5707963267948966);\n\
#50=PRODUCT('p','P','',());\n\
#51=PRODUCT_DEFINITION_FORMATION('','',#50);\n\
#52=PRODUCT_DEFINITION('','',#51,$);\n\
#53=PRODUCT_DEFINITION_SHAPE('','',#52);\n\
#54=SHAPE_REPRESENTATION('SR',(#40,#41),$);\n\
#55=SHAPE_DEFINITION_REPRESENTATION(#53,#54);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        let t = Tolerances::spike();
        let full = revolved_area_solid_body(&file, 40, &t).unwrap();
        assert_eq!(full.topo().len_vertices(), 4);
        assert_eq!(full.topo().len_edges(), 6);
        assert_eq!(full.topo().len_faces(), 4);
        assert_eq!(full.topo().len_solids(), 1);
        let volume = ocad_topoalgo::solid_volume(&full, ocad_topo::SolidId(0), &t).unwrap();
        let expected = 9.0 * std::f64::consts::PI;
        assert!((volume - expected).abs() < 1e-8, "{volume}");

        let quarter = revolved_area_solid_body(&file, 41, &t).unwrap();
        assert_eq!(quarter.topo().len_vertices(), 8);
        assert_eq!(quarter.topo().len_edges(), 12);
        assert_eq!(quarter.topo().len_faces(), 6);
        assert_eq!(quarter.topo().len_solids(), 1);
        let volume = ocad_topoalgo::solid_volume(&quarter, ocad_topo::SolidId(0), &t).unwrap();
        let expected = 9.0 * std::f64::consts::PI / 4.0;
        assert!((volume - expected).abs() < 1e-8, "{volume}");

        let bodies = file.definition_bodies(52, &t).unwrap();
        assert_eq!(bodies.len(), 2);
        let (min, max) = file.definition_bounds(52).unwrap();
        assert!(
            (min - Point3::new(-2.0, -2.0, 0.0)).norm() < 1e-9,
            "{min:?}"
        );
        assert!((max - Point3::new(2.0, 2.0, 3.0)).norm() < 1e-9, "{max:?}");

        let written =
            crate::write::write_step(&[&full], &crate::write::StepWriteOptions::default())
                .expect("write revolved solid");
        let back = parse_text(&written);
        let bodies = back.instantiated_bodies(&t).unwrap();
        assert_eq!(bodies.len(), 1);
        let back_volume =
            ocad_topoalgo::solid_volume(&bodies[0], ocad_topo::SolidId(0), &t).unwrap();
        assert!((back_volume - expected * 4.0).abs() < 1e-7, "{back_volume}");
    }

    #[test]
    fn revolved_face_solid_sweeps_face_profile_and_axis_touching_cone() {
        let rectangle = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,-1.,0.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=PLANE('',#4);\n\
#6=CARTESIAN_POINT('',(1.,0.,0.));\n\
#7=CARTESIAN_POINT('',(2.,0.,0.));\n\
#8=CARTESIAN_POINT('',(2.,0.,3.));\n\
#9=CARTESIAN_POINT('',(1.,0.,3.));\n\
#10=VERTEX_POINT('',#6);\n\
#11=VERTEX_POINT('',#7);\n\
#12=VERTEX_POINT('',#8);\n\
#13=VERTEX_POINT('',#9);\n\
#14=DIRECTION('',(1.,0.,0.));\n\
#15=VECTOR('',#14,1.);\n\
#16=LINE('',#6,#15);\n\
#17=EDGE_CURVE('',#10,#11,#16,.T.);\n\
#18=DIRECTION('',(0.,0.,1.));\n\
#19=VECTOR('',#18,1.);\n\
#20=LINE('',#7,#19);\n\
#21=EDGE_CURVE('',#11,#12,#20,.T.);\n\
#22=DIRECTION('',(-1.,0.,0.));\n\
#23=VECTOR('',#22,1.);\n\
#24=LINE('',#8,#23);\n\
#25=EDGE_CURVE('',#12,#13,#24,.T.);\n\
#26=DIRECTION('',(0.,0.,-1.));\n\
#27=VECTOR('',#26,1.);\n\
#28=LINE('',#9,#27);\n\
#29=EDGE_CURVE('',#13,#10,#28,.T.);\n\
#30=ORIENTED_EDGE('',*,*,#17,.T.);\n\
#31=ORIENTED_EDGE('',*,*,#21,.T.);\n\
#32=ORIENTED_EDGE('',*,*,#25,.T.);\n\
#33=ORIENTED_EDGE('',*,*,#29,.T.);\n\
#34=EDGE_LOOP('',(#30,#31,#32,#33));\n\
#35=FACE_OUTER_BOUND('',#34,.T.);\n\
#36=FACE_SURFACE('',(#35),#5,.T.);\n\
#37=AXIS1_PLACEMENT('',#1,#18);\n\
#40=REVOLVED_FACE_SOLID('fullface',#36,#37,6.283185307179586);\n\
#41=REVOLVED_FACE_SOLID('quarterface',#36,#37,1.5707963267948966);\n\
#50=PRODUCT('p','P','',());\n\
#51=PRODUCT_DEFINITION_FORMATION('','',#50);\n\
#52=PRODUCT_DEFINITION('','',#51,$);\n\
#53=PRODUCT_DEFINITION_SHAPE('','',#52);\n\
#54=SHAPE_REPRESENTATION('SR',(#40,#41),$);\n\
#55=SHAPE_DEFINITION_REPRESENTATION(#53,#54);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(rectangle);
        let t = Tolerances::spike();
        let full = revolved_face_solid_body(&file, 40, &t).unwrap();
        assert_eq!(full.topo().len_vertices(), 4);
        assert_eq!(full.topo().len_edges(), 6);
        assert_eq!(full.topo().len_faces(), 4);
        let volume = ocad_topoalgo::solid_volume(&full, ocad_topo::SolidId(0), &t).unwrap();
        assert!(
            (volume - 9.0 * std::f64::consts::PI).abs() < 1e-8,
            "{volume}"
        );
        let quarter = revolved_face_solid_body(&file, 41, &t).unwrap();
        assert_eq!(quarter.topo().len_vertices(), 8);
        assert_eq!(quarter.topo().len_edges(), 12);
        assert_eq!(quarter.topo().len_faces(), 6);
        let volume = ocad_topoalgo::solid_volume(&quarter, ocad_topo::SolidId(0), &t).unwrap();
        assert!(
            (volume - 9.0 * std::f64::consts::PI / 4.0).abs() < 1e-8,
            "{volume}"
        );
        let (min, max) = file.definition_bounds(52).unwrap();
        assert!(
            (min - Point3::new(-2.0, -2.0, 0.0)).norm() < 1e-9,
            "{min:?}"
        );
        assert!((max - Point3::new(2.0, 2.0, 3.0)).norm() < 1e-9, "{max:?}");

        let cone = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,-1.,0.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=PLANE('',#4);\n\
#6=CARTESIAN_POINT('',(0.,0.,0.));\n\
#7=CARTESIAN_POINT('',(2.,0.,0.));\n\
#8=CARTESIAN_POINT('',(0.,0.,3.));\n\
#10=VERTEX_POINT('',#6);\n\
#11=VERTEX_POINT('',#7);\n\
#12=VERTEX_POINT('',#8);\n\
#14=DIRECTION('',(1.,0.,0.));\n\
#15=VECTOR('',#14,1.);\n\
#16=LINE('',#6,#15);\n\
#17=EDGE_CURVE('',#10,#11,#16,.T.);\n\
#18=DIRECTION('',(-0.5547001962252291,0.,0.8320502943378437));\n\
#19=VECTOR('',#18,1.);\n\
#20=LINE('',#7,#19);\n\
#21=EDGE_CURVE('',#11,#12,#20,.T.);\n\
#22=DIRECTION('',(0.,0.,-1.));\n\
#23=VECTOR('',#22,1.);\n\
#24=LINE('',#8,#23);\n\
#25=EDGE_CURVE('',#12,#10,#24,.T.);\n\
#30=ORIENTED_EDGE('',*,*,#17,.T.);\n\
#31=ORIENTED_EDGE('',*,*,#21,.T.);\n\
#32=ORIENTED_EDGE('',*,*,#25,.T.);\n\
#33=EDGE_LOOP('',(#30,#31,#32));\n\
#34=FACE_OUTER_BOUND('',#33,.T.);\n\
#35=FACE_SURFACE('',(#34),#5,.T.);\n\
#36=DIRECTION('',(0.,0.,1.));\n\
#37=AXIS1_PLACEMENT('',#1,#36);\n\
#38=REVOLVED_FACE_SOLID('cone',#35,#37,6.283185307179586);\n\
#39=REVOLVED_FACE_SOLID('quartercone',#35,#37,1.5707963267948966);\n\
#50=PRODUCT('p','P','',());\n\
#51=PRODUCT_DEFINITION_FORMATION('','',#50);\n\
#52=PRODUCT_DEFINITION('','',#51,$);\n\
#53=PRODUCT_DEFINITION_SHAPE('','',#52);\n\
#54=SHAPE_REPRESENTATION('SR',(#38,#39),$);\n\
#55=SHAPE_DEFINITION_REPRESENTATION(#53,#54);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(cone);
        let body = revolved_face_solid_body(&file, 38, &t).unwrap();
        assert_eq!(body.topo().len_vertices(), 2);
        assert_eq!(body.topo().len_edges(), 3);
        assert_eq!(body.topo().len_faces(), 2);
        assert_eq!(body.topo().len_solids(), 1);
        let volume = ocad_topoalgo::solid_volume(&body, ocad_topo::SolidId(0), &t).unwrap();
        let expected = 4.0 * std::f64::consts::PI;
        assert!((volume - expected).abs() < 1e-8, "{volume}");
        let quarter = revolved_face_solid_body(&file, 39, &t).unwrap();
        assert_eq!(quarter.topo().len_solids(), 1);
        let quarter_volume =
            ocad_topoalgo::solid_volume(&quarter, ocad_topo::SolidId(0), &t).unwrap();
        assert!(
            (quarter_volume - expected / 4.0).abs() < 1e-8,
            "{quarter_volume}"
        );
        let (min, max) = file.definition_bounds(52).unwrap();
        assert!(
            (min - Point3::new(-2.0, -2.0, 0.0)).norm() < 1e-9,
            "{min:?}"
        );
        assert!((max - Point3::new(2.0, 2.0, 3.0)).norm() < 1e-9, "{max:?}");
    }

    #[test]
    fn revolved_face_solid_measures_curved_profile() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,-1.,0.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=PLANE('',#4);\n\
#6=CARTESIAN_POINT('',(2.,0.,0.));\n\
#7=DIRECTION('',(0.,-1.,0.));\n\
#8=DIRECTION('',(1.,0.,0.));\n\
#9=AXIS2_PLACEMENT_3D('',#6,#7,#8);\n\
#10=CIRCLE('',#9,1.);\n\
#11=CARTESIAN_POINT('',(3.,0.,0.));\n\
#12=VERTEX_POINT('',#11);\n\
#13=EDGE_CURVE('',#12,#12,#10,.T.);\n\
#14=ORIENTED_EDGE('',*,*,#13,.T.);\n\
#15=EDGE_LOOP('',(#14));\n\
#16=FACE_OUTER_BOUND('',#15,.T.);\n\
#17=FACE_SURFACE('',(#16),#5,.T.);\n\
#18=DIRECTION('',(0.,0.,1.));\n\
#19=AXIS1_PLACEMENT('',#1,#18);\n\
#20=REVOLVED_FACE_SOLID('torus',#17,#19,6.283185307179586);\n\
#21=REVOLVED_FACE_SOLID('quarter_torus',#17,#19,1.5707963267948966);\n\
#50=PRODUCT('p','P','',());\n\
#51=PRODUCT_DEFINITION_FORMATION('','',#50);\n\
#52=PRODUCT_DEFINITION('','',#51,$);\n\
#53=PRODUCT_DEFINITION_SHAPE('','',#52);\n\
#54=SHAPE_REPRESENTATION('SR',(#20,#21),$);\n\
#55=SHAPE_DEFINITION_REPRESENTATION(#53,#54);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        let t = Tolerances::spike();
        let body = revolved_face_solid_body(&file, 20, &t).unwrap();
        assert_eq!(body.topo().len_vertices(), 1);
        assert_eq!(body.topo().len_edges(), 2);
        assert_eq!(body.topo().len_faces(), 1);
        let volume = ocad_topoalgo::solid_volume(&body, ocad_topo::SolidId(0), &t).unwrap();
        let expected = 4.0 * std::f64::consts::PI * std::f64::consts::PI;
        assert!(
            (volume - expected).abs() < 1e-8,
            "torus volume {volume}, expected {expected}"
        );
        let quarter = revolved_face_solid_body(&file, 21, &t).unwrap();
        assert_eq!(quarter.topo().len_faces(), 3);
        assert_eq!(quarter.topo().len_solids(), 1);
        let quarter_volume =
            ocad_topoalgo::solid_volume(&quarter, ocad_topo::SolidId(0), &t).unwrap();
        assert!(
            (quarter_volume - expected / 4.0).abs() < 1e-8,
            "quarter torus volume {quarter_volume}, expected {}",
            expected / 4.0
        );
        let (min, max) = file.definition_bounds(52).unwrap();
        assert!(
            (min - Point3::new(-3.0, -3.0, -1.0)).norm() < 1e-9,
            "{min:?}"
        );
        assert!((max - Point3::new(3.0, 3.0, 1.0)).norm() < 1e-9, "{max:?}");

        let written =
            crate::write::write_step(&[&body], &crate::write::StepWriteOptions::default())
                .expect("write torus solid");
        let back = parse_text(&written);
        let bodies = back.instantiated_bodies(&t).unwrap();
        assert_eq!(bodies.len(), 1);
        let back_volume =
            ocad_topoalgo::solid_volume(&bodies[0], ocad_topo::SolidId(0), &t).unwrap();
        assert!(
            (back_volume - expected).abs() < 1e-6,
            "roundtrip torus volume {back_volume}"
        );

        let offset = text
            .replace(
                "#6=CARTESIAN_POINT('',(2.,0.,0.));",
                "#6=CARTESIAN_POINT('',(3.,0.,0.));",
            )
            .replace(
                "#11=CARTESIAN_POINT('',(3.,0.,0.));",
                "#11=CARTESIAN_POINT('',(4.,0.,0.));",
            )
            .replace(
                "#19=AXIS1_PLACEMENT('',#1,#18);",
                "#22=CARTESIAN_POINT('',(1.,0.,0.));\n#19=AXIS1_PLACEMENT('',#22,#18);",
            );
        let file = parse_text(&offset);
        let body = revolved_face_solid_body(&file, 20, &t).unwrap();
        let volume = ocad_topoalgo::solid_volume(&body, ocad_topo::SolidId(0), &t).unwrap();
        assert!(
            (volume - expected).abs() < 1e-8,
            "offset torus volume {volume}, expected {expected}"
        );
        let (min, max) = file.definition_bounds(52).unwrap();
        assert!(
            (min - Point3::new(-2.0, -3.0, -1.0)).norm() < 1e-9,
            "{min:?}"
        );
        assert!((max - Point3::new(4.0, 3.0, 1.0)).norm() < 1e-9, "{max:?}");
    }

    #[test]
    fn extruded_face_solid_measures_elliptic_profile() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=PLANE('',#4);\n\
#6=ELLIPSE('',#4,2.,1.);\n\
#7=CARTESIAN_POINT('',(2.,0.,0.));\n\
#8=VERTEX_POINT('',#7);\n\
#9=EDGE_CURVE('',#8,#8,#6,.T.);\n\
#10=ORIENTED_EDGE('',*,*,#9,.T.);\n\
#11=EDGE_LOOP('',(#10));\n\
#12=FACE_OUTER_BOUND('',#11,.T.);\n\
#13=FACE_SURFACE('',(#12),#5,.T.);\n\
#14=DIRECTION('',(0.,0.,1.));\n\
#15=EXTRUDED_FACE_SOLID('elliptic',#13,#14,3.);\n\
#16=CARTESIAN_POINT('',(-2.,0.,0.));\n\
#17=VERTEX_POINT('',#16);\n\
#18=DIRECTION('',(1.,0.,0.));\n\
#19=VECTOR('',#18,1.);\n\
#20=LINE('',#16,#19);\n\
#21=EDGE_CURVE('',#8,#17,#6,.T.);\n\
#22=EDGE_CURVE('',#17,#8,#20,.T.);\n\
#23=ORIENTED_EDGE('',*,*,#21,.T.);\n\
#24=ORIENTED_EDGE('',*,*,#22,.T.);\n\
#25=EDGE_LOOP('',(#23,#24));\n\
#26=FACE_OUTER_BOUND('',#25,.T.);\n\
#27=FACE_SURFACE('',(#26),#5,.T.);\n\
#28=EXTRUDED_FACE_SOLID('half_elliptic',#27,#14,3.);\n\
#50=PRODUCT('p','P','',());\n\
#51=PRODUCT_DEFINITION_FORMATION('','',#50);\n\
#52=PRODUCT_DEFINITION('','',#51,$);\n\
#53=PRODUCT_DEFINITION_SHAPE('','',#52);\n\
#54=SHAPE_REPRESENTATION('SR',(#15,#28),$);\n\
#55=SHAPE_DEFINITION_REPRESENTATION(#53,#54);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        let t = Tolerances::spike();
        let body = extruded_face_solid_body(&file, 15, &t).unwrap();
        assert_eq!(body.topo().len_vertices(), 2);
        assert_eq!(body.topo().len_edges(), 3);
        assert_eq!(body.topo().len_faces(), 3);
        assert_eq!(body.topo().len_solids(), 1);
        let volume = ocad_topoalgo::solid_volume(&body, ocad_topo::SolidId(0), &t).unwrap();
        let expected = 6.0 * std::f64::consts::PI;
        assert!(
            (volume - expected).abs() < 1e-8,
            "elliptic prism volume {volume}, expected {expected}"
        );
        let (min, max) = file.definition_bounds(52).unwrap();
        assert!(
            (min - Point3::new(-2.0, -1.0, 0.0)).norm() < 1e-9,
            "{min:?}"
        );
        assert!((max - Point3::new(2.0, 1.0, 3.0)).norm() < 1e-9, "{max:?}");

        let written =
            crate::write::write_step(&[&body], &crate::write::StepWriteOptions::default())
                .expect("write elliptic prism");
        let back = parse_text(&written);
        let bodies = back.instantiated_bodies(&t).unwrap();
        assert_eq!(bodies.len(), 1);
        let back_volume =
            ocad_topoalgo::solid_volume(&bodies[0], ocad_topo::SolidId(0), &t).unwrap();
        assert!(
            (back_volume - expected).abs() < 1e-6,
            "roundtrip elliptic prism volume {back_volume}"
        );

        let half = extruded_face_solid_body(&file, 28, &t).unwrap();
        assert_eq!(half.topo().len_vertices(), 4);
        assert_eq!(half.topo().len_edges(), 6);
        assert_eq!(half.topo().len_faces(), 4);
        assert_eq!(half.topo().len_solids(), 1);
        let half_volume = ocad_topoalgo::solid_volume(&half, ocad_topo::SolidId(0), &t).unwrap();
        let half_expected = 3.0 * std::f64::consts::PI;
        assert!(
            (half_volume - half_expected).abs() < 1e-8,
            "half elliptic prism volume {half_volume}, expected {half_expected}"
        );
        let (min, max) = file.definition_bounds(52).unwrap();
        assert!(
            (min - Point3::new(-2.0, -1.0, 0.0)).norm() < 1e-9,
            "{min:?}"
        );
        assert!((max - Point3::new(2.0, 1.0, 3.0)).norm() < 1e-9, "{max:?}");
    }

    #[test]
    fn offset_surfaces_measure_after_step_round_trip() {
        let mut body = ocad_build::prim::box_solid([0.0, 0.0, 0.0], 2.0, 3.0, 4.0).unwrap();
        let mut replaced = false;
        for index in 0..body.topo().len_faces() {
            let face = FaceId(index as u32);
            let geometry = body.face(face).unwrap().clone();
            if let Surface::Plane(plane) = &geometry.surface
                && (plane.origin().z - 4.0).abs() < 1e-9
            {
                let normal = plane.normal();
                let base =
                    Plane::try_new(plane.origin() - normal * 4.0, plane.u_dir(), plane.v_dir())
                        .unwrap();
                body.set_face_surface(
                    face,
                    Surface::Offset(Box::new(ocad_brep::OffsetSurface {
                        basis: Surface::Offset(Box::new(ocad_brep::OffsetSurface {
                            basis: Surface::Plane(base),
                            distance: 0.5,
                        })),
                        distance: 3.5,
                    })),
                )
                .unwrap();
                replaced = true;
                break;
            }
        }
        assert!(replaced, "box top face not found");
        let t = Tolerances::spike();
        let text = crate::write::write_step(&[&body], &crate::write::StepWriteOptions::default())
            .expect("write offset box");
        assert!(text.contains("OFFSET_SURFACE"));
        let file = parse_text(&text);
        let bodies = file.instantiated_bodies(&t).unwrap();
        assert_eq!(bodies.len(), 1);
        let volume = ocad_topoalgo::solid_volume(&bodies[0], ocad_topo::SolidId(0), &t).unwrap();
        assert!((volume - 24.0).abs() < 1e-8, "offset box volume {volume}");
        let area = ocad_topoalgo::solid_area(&bodies[0], ocad_topo::SolidId(0), &t).unwrap();
        assert!((area - 52.0).abs() < 1e-8, "offset box area {area}");
    }

    #[test]
    fn trimmed_spline_face_volume_survives_step_round_trip() {
        let mut controls = Vec::new();
        for j in 0..3 {
            for i in 0..3 {
                let x = [0.0, 0.5, 1.0][i];
                let y = [0.0, 0.5, 1.0][j];
                let z = if i == 1 && j == 1 { 9.0 } else { 0.0 };
                controls.push(Vector4::new(x, y, z, 1.0));
            }
        }
        let knots = vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0];
        let spline =
            ocad_geom::BSplineSurface::try_new(2, 2, knots.clone(), knots, controls).unwrap();
        let t = Tolerances::spike();
        let mut b = BodyBuilder::new();
        let corners = [
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(1.0, 1.0, 0.0),
            Point3::new(0.0, 1.0, 0.0),
        ];
        let verts: Vec<VertexId> = corners.iter().map(|&p| b.add_vertex(p)).collect();
        let dirs = [
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            Vector3::new(-1.0, 0.0, 0.0),
            Vector3::new(0.0, -1.0, 0.0),
        ];
        let mut edges = Vec::new();
        for k in 0..4 {
            let start = corners[k];
            let end = corners[(k + 1) % 4];
            let edge = b
                .add_edge(
                    Curve3::Line(Line3::try_new(start, dirs[k]).unwrap()),
                    (0.0, (end - start).norm()),
                    verts[k],
                    verts[(k + 1) % 4],
                    &t,
                )
                .unwrap();
            edges.push(edge);
        }
        let top = b
            .add_face(
                Surface::Spline(spline),
                true,
                vec![Loop {
                    uses: edges
                        .iter()
                        .map(|&edge| EdgeUse {
                            edge,
                            sense: Sense::Forward,
                        })
                        .collect(),
                }],
                &t,
            )
            .unwrap();
        let bottom = b
            .add_face(
                Surface::Plane(
                    Plane::try_new(Point3::origin(), Vector3::x(), Vector3::y()).unwrap(),
                ),
                false,
                vec![Loop {
                    uses: edges
                        .iter()
                        .rev()
                        .map(|&edge| EdgeUse {
                            edge,
                            sense: Sense::Reversed,
                        })
                        .collect(),
                }],
                &t,
            )
            .unwrap();
        let shell = b
            .add_shell(
                vec![
                    FaceUse {
                        face: top,
                        sense: Sense::Forward,
                    },
                    FaceUse {
                        face: bottom,
                        sense: Sense::Forward,
                    },
                ],
                &t,
            )
            .unwrap();
        b.add_solid(shell).unwrap();
        let body = b.build();
        let written =
            crate::write::write_step(&[&body], &crate::write::StepWriteOptions::default())
                .expect("write dome solid");
        assert!(written.contains("B_SPLINE_SURFACE_WITH_KNOTS"));
        let file = parse_text(&written);
        let bodies = file.instantiated_bodies(&t).unwrap();
        assert_eq!(bodies.len(), 1);
        let volume = ocad_topoalgo::solid_volume(&bodies[0], ocad_topo::SolidId(0), &t).unwrap();
        assert!(
            (volume - 1.0).abs() < 1e-8,
            "roundtrip dome volume {volume}"
        );
    }

    #[test]
    fn surface_curve_swept_solids_follow_line_and_circle_directrices() {
        let line_solid = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=PLANE('',#4);\n\
#6=CARTESIAN_POINT('',(0.,0.,0.));\n\
#7=DIRECTION('',(1.,0.,0.));\n\
#8=VECTOR('',#7,1.);\n\
#9=LINE('',#6,#8);\n\
#10=CARTESIAN_POINT('',(0.,0.,0.));\n\
#11=VERTEX_POINT('',#10);\n\
#12=CARTESIAN_POINT('',(2.,0.,0.));\n\
#13=VERTEX_POINT('',#12);\n\
#14=CARTESIAN_POINT('',(2.,3.,0.));\n\
#15=VERTEX_POINT('',#14);\n\
#16=CARTESIAN_POINT('',(0.,3.,0.));\n\
#17=VERTEX_POINT('',#16);\n\
#18=DIRECTION('',(1.,0.,0.));\n\
#19=VECTOR('',#18,1.);\n\
#20=LINE('',#10,#19);\n\
#21=EDGE_CURVE('',#11,#13,#20,.T.);\n\
#22=DIRECTION('',(0.,1.,0.));\n\
#23=VECTOR('',#22,1.);\n\
#24=LINE('',#12,#23);\n\
#25=EDGE_CURVE('',#13,#15,#24,.T.);\n\
#26=DIRECTION('',(-1.,0.,0.));\n\
#27=VECTOR('',#26,1.);\n\
#28=LINE('',#14,#27);\n\
#29=EDGE_CURVE('',#15,#17,#28,.T.);\n\
#30=DIRECTION('',(0.,-1.,0.));\n\
#31=VECTOR('',#30,1.);\n\
#32=LINE('',#16,#31);\n\
#33=EDGE_CURVE('',#17,#11,#32,.T.);\n\
#34=ORIENTED_EDGE('',*,*,#21,.T.);\n\
#35=ORIENTED_EDGE('',*,*,#25,.T.);\n\
#36=ORIENTED_EDGE('',*,*,#29,.T.);\n\
#37=ORIENTED_EDGE('',*,*,#33,.T.);\n\
#38=EDGE_LOOP('',(#34,#35,#36,#37));\n\
#39=FACE_OUTER_BOUND('',#38,.T.);\n\
#40=FACE_SURFACE('',(#39),#5,.T.);\n\
#41=DIRECTION('',(1.,0.,0.));\n\
#42=VECTOR('',#41,1.);\n\
#43=LINE('',#1,#42);\n\
#44=SURFACE_CURVE_SWEPT_FACE_SOLID('lineface',#40,#43,0.,4.,#5);\n\
#50=PRODUCT('p','P','',());\n\
#51=PRODUCT_DEFINITION_FORMATION('','',#50);\n\
#52=PRODUCT_DEFINITION('','',#51,$);\n\
#53=PRODUCT_DEFINITION_SHAPE('','',#52);\n\
#54=SHAPE_REPRESENTATION('SR',(#44),$);\n\
#55=SHAPE_DEFINITION_REPRESENTATION(#53,#54);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(line_solid);
        let t = Tolerances::spike();
        let body = surface_curve_swept_face_solid_body(&file, 44, &t).unwrap();
        assert_eq!(body.topo().len_vertices(), 8);
        assert_eq!(body.topo().len_edges(), 12);
        assert_eq!(body.topo().len_faces(), 6);
        assert_eq!(body.topo().len_solids(), 1);
        let volume = ocad_topoalgo::solid_volume(&body, ocad_topo::SolidId(0), &t).unwrap();
        assert!((volume - 24.0).abs() < 1e-9, "line swept volume {volume}");
        let (min, max) = body_bounds(&body);
        assert!((min - Point3::new(0.0, -3.0, 0.0)).norm() < 1e-9, "{min:?}");
        assert!((max - Point3::new(4.0, 0.0, 2.0)).norm() < 1e-9, "{max:?}");
        let (min, max) = file.definition_bounds(52).unwrap();
        assert!((min - Point3::new(0.0, -3.0, 0.0)).norm() < 1e-9, "{min:?}");
        assert!((max - Point3::new(4.0, 0.0, 2.0)).norm() < 1e-9, "{max:?}");

        let ring_solid = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=PLANE('',#4);\n\
#6=CARTESIAN_POINT('',(0.,0.,0.));\n\
#7=DIRECTION('',(1.,0.,0.));\n\
#8=VECTOR('',#7,1.);\n\
#9=LINE('',#6,#8);\n\
#10=TRIMMED_CURVE('',#9,(0.),(2.),.T.,.PARAMETER.);\n\
#11=CARTESIAN_POINT('',(2.,0.,0.));\n\
#12=DIRECTION('',(0.,1.,0.));\n\
#13=VECTOR('',#12,1.);\n\
#14=LINE('',#11,#13);\n\
#15=TRIMMED_CURVE('',#14,(0.),(1.),.T.,.PARAMETER.);\n\
#16=CARTESIAN_POINT('',(2.,1.,0.));\n\
#17=DIRECTION('',(-1.,0.,0.));\n\
#18=VECTOR('',#17,1.);\n\
#19=LINE('',#16,#18);\n\
#20=TRIMMED_CURVE('',#19,(0.),(2.),.T.,.PARAMETER.);\n\
#21=CARTESIAN_POINT('',(0.,1.,0.));\n\
#22=DIRECTION('',(0.,-1.,0.));\n\
#23=VECTOR('',#22,1.);\n\
#24=LINE('',#21,#23);\n\
#25=TRIMMED_CURVE('',#24,(0.),(1.),.T.,.PARAMETER.);\n\
#26=COMPOSITE_CURVE_SEGMENT(.CONTINUOUS.,.T.,#10);\n\
#27=COMPOSITE_CURVE_SEGMENT(.CONTINUOUS.,.T.,#15);\n\
#28=COMPOSITE_CURVE_SEGMENT(.CONTINUOUS.,.T.,#20);\n\
#29=COMPOSITE_CURVE_SEGMENT(.CONTINUOUS.,.T.,#25);\n\
#30=OUTER_BOUNDARY_CURVE('',(#26,#27,#28,#29),.F.);\n\
#31=CURVE_BOUNDED_SURFACE('',#5,(#30),.F.);\n\
#32=CIRCLE('',#4,5.);\n\
#33=SURFACE_CURVE_SWEPT_AREA_SOLID('ring',#31,#32,0.,6.283185307179586,#5);\n\
#50=PRODUCT('p','P','',());\n\
#51=PRODUCT_DEFINITION_FORMATION('','',#50);\n\
#52=PRODUCT_DEFINITION('','',#51,$);\n\
#53=PRODUCT_DEFINITION_SHAPE('','',#52);\n\
#54=SHAPE_REPRESENTATION('SR',(#33),$);\n\
#55=SHAPE_DEFINITION_REPRESENTATION(#53,#54);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(ring_solid);
        let t = Tolerances::spike();
        let body = surface_curve_swept_area_solid_body(&file, 33, &t).unwrap();
        assert_eq!(body.topo().len_vertices(), 4);
        assert_eq!(body.topo().len_edges(), 6);
        assert_eq!(body.topo().len_faces(), 4);
        assert_eq!(body.topo().len_solids(), 1);
        let volume = ocad_topoalgo::solid_volume(&body, ocad_topo::SolidId(0), &t).unwrap();
        let expected = 22.0 * std::f64::consts::PI;
        assert!(
            (volume - expected).abs() < 1e-8,
            "ring swept volume {volume}, expected {expected}"
        );
        let bodies = file.definition_bodies(52, &t).unwrap();
        assert_eq!(bodies.len(), 1);
        let (min, max) = file.definition_bounds(52).unwrap();
        assert!(
            (min - Point3::new(-6.0, -6.0, 0.0)).norm() < 1e-9,
            "{min:?}"
        );
        assert!((max - Point3::new(6.0, 6.0, 2.0)).norm() < 1e-9, "{max:?}");
    }

    #[test]
    fn swept_disk_solids_follow_line_and_circle_directrices() {
        let line_solid = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(1.,0.,0.));\n\
#3=VECTOR('',#2,1.);\n\
#4=LINE('',#1,#3);\n\
#20=SWEPT_DISK_SOLID('cyl',#4,2.,$,0.,4.);\n\
#21=SWEPT_DISK_SOLID('tube',#4,2.,1.,0.,4.);\n\
#50=PRODUCT('p','P','',());\n\
#51=PRODUCT_DEFINITION_FORMATION('','',#50);\n\
#52=PRODUCT_DEFINITION('','',#51,$);\n\
#53=PRODUCT_DEFINITION_SHAPE('','',#52);\n\
#54=SHAPE_REPRESENTATION('SR',(#20,#21),$);\n\
#55=SHAPE_DEFINITION_REPRESENTATION(#53,#54);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(line_solid);
        let t = Tolerances::spike();
        let cylinder = swept_disk_solid_body(&file, 20, &t).unwrap();
        assert_eq!(cylinder.topo().len_vertices(), 2);
        assert_eq!(cylinder.topo().len_edges(), 3);
        assert_eq!(cylinder.topo().len_faces(), 3);
        let volume = ocad_topoalgo::solid_volume(&cylinder, ocad_topo::SolidId(0), &t).unwrap();
        assert!(
            (volume - 16.0 * std::f64::consts::PI).abs() < 1e-8,
            "{volume}"
        );
        let tube = swept_disk_solid_body(&file, 21, &t).unwrap();
        assert_eq!(tube.topo().len_vertices(), 4);
        assert_eq!(tube.topo().len_edges(), 6);
        assert_eq!(tube.topo().len_faces(), 4);
        let volume = ocad_topoalgo::solid_volume(&tube, ocad_topo::SolidId(0), &t).unwrap();
        assert!(
            (volume - 12.0 * std::f64::consts::PI).abs() < 1e-8,
            "{volume}"
        );
        let bodies = file.definition_bodies(52, &t).unwrap();
        assert_eq!(bodies.len(), 2);
        let (min, max) = file.definition_bounds(52).unwrap();
        assert!(
            (min - Point3::new(0.0, -2.0, -2.0)).norm() < 1e-9,
            "{min:?}"
        );
        assert!((max - Point3::new(4.0, 2.0, 2.0)).norm() < 1e-9, "{max:?}");

        let circle_solid = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=CIRCLE('',#4,5.);\n\
#20=SWEPT_DISK_SOLID('torus',#5,1.,$,0.,6.283185307179586);\n\
#21=SWEPT_DISK_SOLID('shell',#5,1.,0.5,0.,6.283185307179586);\n\
#50=PRODUCT('p','P','',());\n\
#51=PRODUCT_DEFINITION_FORMATION('','',#50);\n\
#52=PRODUCT_DEFINITION('','',#51,$);\n\
#53=PRODUCT_DEFINITION_SHAPE('','',#52);\n\
#54=SHAPE_REPRESENTATION('SR',(#20,#21),$);\n\
#55=SHAPE_DEFINITION_REPRESENTATION(#53,#54);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(circle_solid);
        let t = Tolerances::spike();
        let torus = swept_disk_solid_body(&file, 20, &t).unwrap();
        assert_eq!(torus.topo().len_vertices(), 1);
        assert_eq!(torus.topo().len_edges(), 2);
        assert_eq!(torus.topo().len_faces(), 1);
        let volume = ocad_topoalgo::solid_volume(&torus, ocad_topo::SolidId(0), &t).unwrap();
        let expected = 10.0 * std::f64::consts::PI * std::f64::consts::PI;
        assert!((volume - expected).abs() < 1e-7, "torus volume {volume}");
        let shell = swept_disk_solid_body(&file, 21, &t).unwrap();
        assert_eq!(shell.topo().len_faces(), 2);
        let volume = ocad_topoalgo::solid_volume(&shell, ocad_topo::SolidId(0), &t).unwrap();
        let shell_expected = 7.5 * std::f64::consts::PI * std::f64::consts::PI;
        assert!(
            (volume - shell_expected).abs() < 1e-7,
            "shell volume {volume}"
        );
        let bodies = file.definition_bodies(52, &t).unwrap();
        assert_eq!(bodies.len(), 2);
        let (min, max) = file.definition_bounds(52).unwrap();
        assert!(
            (min - Point3::new(-6.0, -6.0, -1.0)).norm() < 1e-9,
            "{min:?}"
        );
        assert!((max - Point3::new(6.0, 6.0, 1.0)).norm() < 1e-9, "{max:?}");
    }

    #[test]
    fn natural_bounded_spline_surface_builds_a_face() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=CARTESIAN_POINT('',(0.,1.,0.));\n\
#3=CARTESIAN_POINT('',(1.,0.,0.));\n\
#4=CARTESIAN_POINT('',(1.,1.,0.));\n\
#5=B_SPLINE_SURFACE_WITH_KNOTS('',1,1,((#1,#2),(#3,#4)),.UNSPECIFIED.,.F.,.F.,.F.,(2,2),(2,2),(0.,1.),(0.,1.),.UNSPECIFIED.);\n\
#6=GEOMETRIC_SET('',(#5));\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let body = loose_body_from_text(text, 6);
        let topo = body.topo();
        assert_eq!(topo.len_vertices(), 4);
        assert_eq!(topo.len_edges(), 4);
        assert_eq!(topo.len_faces(), 1);
        assert!(matches!(
            body.face(FaceId(0)).unwrap().surface,
            Surface::Spline(_)
        ));
        let back = roundtrip_loose(&body);
        assert_eq!(back.topo().len_vertices(), 4);
        assert_eq!(back.topo().len_edges(), 4);
        assert_eq!(back.topo().len_faces(), 1);
    }

    #[test]
    fn rectangular_composite_surface_builds_one_face_per_patch() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=CARTESIAN_POINT('',(0.,1.,0.));\n\
#3=CARTESIAN_POINT('',(1.,0.,0.));\n\
#4=CARTESIAN_POINT('',(1.,1.,0.));\n\
#5=B_SPLINE_SURFACE_WITH_KNOTS('',1,1,((#1,#2),(#3,#4)),.UNSPECIFIED.,.F.,.F.,.F.,(2,2),(2,2),(0.,1.),(0.,1.),.UNSPECIFIED.);\n\
#6=SURFACE_PATCH(#5,.CONTINUOUS.,.CONTINUOUS.,.T.,.T.);\n\
#7=RECTANGULAR_TRIMMED_SURFACE('',#5,0.25,0.75,0.,1.,.T.,.T.);\n\
#8=SURFACE_PATCH(#7,.CONT_SAME_GRADIENT.,.CONTINUOUS.,.T.,.T.);\n\
#9=CARTESIAN_POINT('',(0.,0.,5.));\n\
#10=DIRECTION('',(0.,0.,1.));\n\
#11=DIRECTION('',(1.,0.,0.));\n\
#12=AXIS2_PLACEMENT_3D('',#9,#10,#11);\n\
#13=PLANE('',#12);\n\
#14=RECTANGULAR_TRIMMED_SURFACE('',#13,0.,2.,0.,1.,.T.,.T.);\n\
#15=SURFACE_PATCH(#14,.CONTINUOUS.,.CONTINUOUS.,.T.,.T.);\n\
#16=RECTANGULAR_COMPOSITE_SURFACE('grid',((#6,#8,#15)));\n\
#17=GEOMETRIC_SET('',(#16));\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let body = loose_body_from_text(text, 17);
        let topo = body.topo();
        assert_eq!(topo.len_vertices(), 12);
        assert_eq!(topo.len_edges(), 12);
        assert_eq!(topo.len_faces(), 3);
        let first = body.face(FaceId(0)).unwrap();
        assert!(matches!(first.surface, Surface::Spline(_)));
        assert_eq!(first.window, None);
        let second = body.face(FaceId(1)).unwrap();
        assert!(matches!(second.surface, Surface::Spline(_)));
        assert_eq!(second.window, Some((0.25, 0.75, 0.0, 1.0)));
        let third = body.face(FaceId(2)).unwrap();
        assert!(matches!(third.surface, Surface::Plane(_)));
        assert_eq!(third.window, Some((0.0, 2.0, 0.0, 1.0)));
        let (min, max) = body_bounds(&body);
        assert!((min - Point3::new(0.0, 0.0, 0.0)).norm() < 1e-9, "{min:?}");
        assert!((max - Point3::new(2.0, 1.0, 5.0)).norm() < 1e-9, "{max:?}");
        let back = roundtrip_loose(&body);
        assert_eq!(back.topo().len_vertices(), 12);
        assert_eq!(back.topo().len_edges(), 12);
        assert_eq!(back.topo().len_faces(), 3);
    }

    #[test]
    fn standalone_rectangular_trimmed_surfaces_build_loose_faces() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=PLANE('',#4);\n\
#6=RECTANGULAR_TRIMMED_SURFACE('',#5,0.,2.,0.,1.,.T.,.T.);\n\
#7=CYLINDRICAL_SURFACE('',#4,1.);\n\
#8=RECTANGULAR_TRIMMED_SURFACE('',#7,0.,1.5707963267948966,0.,2.,.T.,.T.);\n\
#9=CARTESIAN_POINT('',(2.,0.,0.));\n\
#10=DIRECTION('',(0.,0.,1.));\n\
#11=VECTOR('',#10,1.);\n\
#12=LINE('',#9,#11);\n\
#13=AXIS1_PLACEMENT('',#1,#2);\n\
#14=SURFACE_OF_REVOLUTION('',#12,#13);\n\
#15=RECTANGULAR_TRIMMED_SURFACE('',#14,0.,1.5707963267948966,0.,3.,.T.,.T.);\n\
#16=DIRECTION('',(1.,0.,0.));\n\
#17=VECTOR('',#16,1.);\n\
#18=LINE('',#1,#17);\n\
#19=DIRECTION('',(0.,0.,1.));\n\
#20=VECTOR('',#19,1.);\n\
#21=SURFACE_OF_LINEAR_EXTRUSION('',#18,#20);\n\
#22=RECTANGULAR_TRIMMED_SURFACE('',#21,0.,4.,0.,2.,.T.,.T.);\n\
#23=GEOMETRIC_SET('',(#6,#8,#15,#22));\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let body = loose_body_from_text(text, 23);
        assert_eq!(body.topo().len_faces(), 4);
        assert_eq!(body.topo().len_edges(), 16);
        let t = Tolerances::spike();
        assert!(matches!(
            body.face(FaceId(0)).unwrap().surface,
            Surface::Plane(_)
        ));
        assert!(matches!(
            body.face(FaceId(1)).unwrap().surface,
            Surface::Cylinder(_)
        ));
        assert!(matches!(
            body.face(FaceId(2)).unwrap().surface,
            Surface::Revolution(_)
        ));
        assert!(matches!(
            body.face(FaceId(3)).unwrap().surface,
            Surface::Extrusion(_)
        ));
        let area = |index: u32| {
            ocad_topoalgo::measure::face_area(
                &body,
                &FaceUse {
                    face: FaceId(index),
                    sense: Sense::Forward,
                },
                &t,
            )
            .unwrap()
        };
        assert!((area(0) - 2.0).abs() < 1e-9, "{}", area(0));
        assert!((area(1) - std::f64::consts::PI).abs() < 1e-8, "{}", area(1));
        assert!(
            (area(2) - 3.0 * std::f64::consts::PI).abs() < 1e-8,
            "{}",
            area(2)
        );
        assert!((area(3) - 8.0).abs() < 1e-9, "{}", area(3));
        let back = roundtrip_loose(&body);
        assert_eq!(back.topo().len_faces(), 4);
        assert_eq!(back.topo().len_edges(), 16);
    }

    #[test]
    fn offset_surfaces_with_windows_build_loose_faces() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=PLANE('',#4);\n\
#6=RECTANGULAR_TRIMMED_SURFACE('',#5,0.,2.,0.,1.,.T.,.T.);\n\
#7=OFFSET_SURFACE('',#6,0.5,.F.);\n\
#8=CYLINDRICAL_SURFACE('',#4,1.);\n\
#9=RECTANGULAR_TRIMMED_SURFACE('',#8,0.,1.5707963267948966,0.,2.,.T.,.T.);\n\
#10=OFFSET_SURFACE('',#9,0.25,.F.);\n\
#11=SPHERICAL_SURFACE('',#4,1.);\n\
#12=RECTANGULAR_TRIMMED_SURFACE('',#11,0.,1.5707963267948966,0.2,0.8,.T.,.T.);\n\
#13=OFFSET_SURFACE('',#12,0.5,.F.);\n\
#14=TOROIDAL_SURFACE('',#4,1.,0.25);\n\
#15=RECTANGULAR_TRIMMED_SURFACE('',#14,0.,1.5707963267948966,0.,1.5707963267948966,.T.,.T.);\n\
#16=OFFSET_SURFACE('',#15,0.25,.F.);\n\
#17=VECTOR('',#3,1.);\n\
#18=LINE('',#1,#17);\n\
#19=VECTOR('',#2,1.);\n\
#20=SURFACE_OF_LINEAR_EXTRUSION('',#18,#19);\n\
#21=RECTANGULAR_TRIMMED_SURFACE('',#20,0.,2.,0.,1.,.T.,.T.);\n\
#22=OFFSET_SURFACE('',#21,0.5,.F.);\n\
#23=CONICAL_SURFACE('',#4,1.,0.7853981633974483);\n\
#24=RECTANGULAR_TRIMMED_SURFACE('',#23,0.,1.5707963267948966,0.,1.,.T.,.T.);\n\
#25=OFFSET_SURFACE('',#24,0.25,.F.);\n\
#26=CARTESIAN_POINT('',(2.,0.,0.));\n\
#27=VECTOR('',#2,1.);\n\
#28=LINE('',#26,#27);\n\
#29=AXIS1_PLACEMENT('',#1,#2);\n\
#31=SURFACE_OF_REVOLUTION('',#28,#29);\n\
#32=RECTANGULAR_TRIMMED_SURFACE('',#31,0.,1.5707963267948966,0.,3.,.T.,.T.);\n\
#33=OFFSET_SURFACE('',#32,0.5,.F.);\n\
#30=GEOMETRIC_SET('',(#7,#10,#13,#16,#22,#25,#33));\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let body = loose_body_from_text(text, 30);
        assert_eq!(body.topo().len_faces(), 7);
        assert_eq!(body.topo().len_edges(), 28);
        let t = Tolerances::spike();
        let area = |index: u32| {
            ocad_topoalgo::measure::face_area(
                &body,
                &FaceUse {
                    face: FaceId(index),
                    sense: Sense::Forward,
                },
                &t,
            )
            .unwrap()
        };
        assert!((area(0) - 2.0).abs() < 1e-9, "{}", area(0));
        assert!(
            (area(1) - 1.25 * std::f64::consts::PI).abs() < 1e-8,
            "{}",
            area(1)
        );
        let sphere_area = 0.5 * std::f64::consts::PI * 2.25 * ((0.8f64).sin() - (0.2f64).sin());
        assert!((area(2) - sphere_area).abs() < 1e-8, "{}", area(2));
        assert!(area(3) > 0.0, "{}", area(3));
        assert!((area(4) - 2.0).abs() < 1e-9, "{}", area(4));
        assert!(area(5) > 0.0, "{}", area(5));
        let revolution_area = 2.5 * std::f64::consts::FRAC_PI_2 * 3.0;
        assert!((area(6) - revolution_area).abs() < 1e-7, "{}", area(6));
        let revolution_volume = ocad_topoalgo::measure::face_volume(
            &body,
            &FaceUse {
                face: FaceId(6),
                sense: Sense::Forward,
            },
            &t,
        )
        .unwrap();
        let expected_volume = 2.5 * 2.5 * std::f64::consts::FRAC_PI_2;
        assert!(
            (revolution_volume - expected_volume).abs() < 1e-7,
            "{}",
            revolution_volume
        );
        let back = roundtrip_loose(&body);
        assert_eq!(back.topo().len_faces(), 7);
        assert_eq!(back.topo().len_edges(), 28);
    }

    #[test]
    fn rectangular_trimmed_surface_senses_flip_face_normals() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=PLANE('',#4);\n\
#6=RECTANGULAR_TRIMMED_SURFACE('',#5,0.,2.,0.,1.,.F.,.T.);\n\
#7=CARTESIAN_POINT('',(10.,0.,0.));\n\
#8=AXIS2_PLACEMENT_3D('',#7,#2,#3);\n\
#9=PLANE('',#8);\n\
#10=RECTANGULAR_TRIMMED_SURFACE('',#9,0.,2.,0.,1.,.F.,.F.);\n\
#11=CARTESIAN_POINT('',(20.,0.,0.));\n\
#12=AXIS2_PLACEMENT_3D('',#11,#2,#3);\n\
#13=CYLINDRICAL_SURFACE('',#12,1.);\n\
#14=RECTANGULAR_TRIMMED_SURFACE('',#13,0.,1.5707963267948966,0.,2.,.F.,.T.);\n\
#15=CARTESIAN_POINT('',(30.,0.,0.));\n\
#16=AXIS2_PLACEMENT_3D('',#15,#2,#3);\n\
#17=TOROIDAL_SURFACE('',#16,2.,0.5);\n\
#18=RECTANGULAR_TRIMMED_SURFACE('',#17,0.,1.5707963267948966,0.,1.5707963267948966,.F.,.F.);\n\
#19=GEOMETRIC_SET('',(#6,#10,#14,#18));\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let body = loose_body_from_text(text, 19);
        assert_eq!(body.topo().len_faces(), 4);
        // Plane: usense false on the open u axis flips once; both false flip
        // twice and keep the basis normal.
        assert!(!body.face(FaceId(0)).unwrap().sense);
        assert!(body.face(FaceId(1)).unwrap().sense);
        // Cylinder: u is periodic, so usense false flips the normal.
        assert!(!body.face(FaceId(2)).unwrap().sense);
        // Torus: both axes are periodic, so two false senses cancel.
        assert!(body.face(FaceId(3)).unwrap().sense);
        let back = roundtrip_loose(&body);
        assert!(!back.face(FaceId(0)).unwrap().sense);
        assert!(back.face(FaceId(1)).unwrap().sense);
        assert!(!back.face(FaceId(2)).unwrap().sense);
        assert!(back.face(FaceId(3)).unwrap().sense);

        let face_text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=PLANE('',#4);\n\
#6=RECTANGULAR_TRIMMED_SURFACE('',#5,0.,2.,0.,1.,.F.,.T.);\n\
#7=CARTESIAN_POINT('',(0.,0.,0.));\n\
#8=CARTESIAN_POINT('',(2.,0.,0.));\n\
#9=CARTESIAN_POINT('',(2.,1.,0.));\n\
#10=CARTESIAN_POINT('',(0.,1.,0.));\n\
#11=POLY_LOOP('',(#7,#8,#9,#10));\n\
#12=FACE_OUTER_BOUND('',#11,.T.);\n\
#13=FACE_SURFACE('',(#12),#6,.T.);\n\
#14=OPEN_SHELL('',(#13));\n\
#15=SHELL_BASED_SURFACE_MODEL('',(#14));\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(face_text);
        let sheet = shell_model_body(&file, 15, &Tolerances::spike()).unwrap();
        assert_eq!(sheet.topo().len_faces(), 1);
        assert!(!sheet.face(FaceId(0)).unwrap().sense);
        let face = sheet.face(FaceId(0)).unwrap();
        let normal = face.surface.parametrization_normal().unwrap();
        assert!((normal - Vector3::new(0.0, 0.0, 1.0)).norm() < 1e-9);
        assert!(
            (sheet.face_outward_normal(FaceId(0), normal) - Vector3::new(0.0, 0.0, -1.0)).norm()
                < 1e-9
        );
    }

    #[test]
    fn oriented_surface_complex_flips_face_normal() {
        let make_text = |orientation: &str| {
            format!(
                "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=(ORIENTED_SURFACE({orientation}) PLANE(#4) SURFACE() GEOMETRIC_REPRESENTATION_ITEM() REPRESENTATION_ITEM(''));\n\
#7=CARTESIAN_POINT('',(0.,0.,0.));\n\
#8=CARTESIAN_POINT('',(2.,0.,0.));\n\
#9=CARTESIAN_POINT('',(2.,1.,0.));\n\
#10=CARTESIAN_POINT('',(0.,1.,0.));\n\
#11=POLY_LOOP('',(#7,#8,#9,#10));\n\
#12=FACE_OUTER_BOUND('',#11,.T.);\n\
#13=FACE_SURFACE('',(#12),#5,.T.);\n\
#14=OPEN_SHELL('',(#13));\n\
#15=SHELL_BASED_SURFACE_MODEL('',(#14));\n\
ENDSEC;\nEND-ISO-10303-21;\n"
            )
        };
        for (flag, sense, outward_z) in [(".F.", false, -1.0), (".T.", true, 1.0)] {
            let file = parse_text(&make_text(flag));
            assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
            let sheet = shell_model_body(&file, 15, &Tolerances::spike()).unwrap();
            assert_eq!(sheet.topo().len_faces(), 1);
            let face = sheet.face(FaceId(0)).unwrap();
            assert_eq!(face.sense, sense);
            let normal = face.surface.parametrization_normal().unwrap();
            let outward = sheet.face_outward_normal(FaceId(0), normal);
            assert!(
                (outward - Vector3::new(0.0, 0.0, outward_z)).norm() < 1e-9,
                "outward {outward:?}"
            );
        }
    }

    #[test]
    fn negative_major_torus_reverses_trimmed_face_sense() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=TOROIDAL_SURFACE('',#4,2.,0.5);\n\
#6=RECTANGULAR_TRIMMED_SURFACE('',#5,0.,1.5707963267948966,0.,1.5707963267948966,.T.,.T.);\n\
#7=CARTESIAN_POINT('',(10.,0.,0.));\n\
#8=AXIS2_PLACEMENT_3D('',#7,#2,#3);\n\
#9=TOROIDAL_SURFACE('',#8,-2.,0.5);\n\
#10=RECTANGULAR_TRIMMED_SURFACE('',#9,0.,1.5707963267948966,0.,1.5707963267948966,.T.,.T.);\n\
#11=CARTESIAN_POINT('',(20.,0.,0.));\n\
#12=AXIS2_PLACEMENT_3D('',#11,#2,#3);\n\
#13=TOROIDAL_SURFACE('',#12,-2.,0.5);\n\
#14=RECTANGULAR_TRIMMED_SURFACE('',#13,0.,1.5707963267948966,0.,1.5707963267948966,.F.,.T.);\n\
#15=GEOMETRIC_SET('',(#6,#10,#14));\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let body = loose_body_from_text(text, 15);
        assert_eq!(body.topo().len_faces(), 3);
        assert!(body.face(FaceId(0)).unwrap().sense);
        assert!(!body.face(FaceId(1)).unwrap().sense);
        // RTS usense false flips once more on top of the negative radius.
        assert!(body.face(FaceId(2)).unwrap().sense);
        let back = roundtrip_loose(&body);
        assert!(back.face(FaceId(0)).unwrap().sense);
        assert!(!back.face(FaceId(1)).unwrap().sense);
        assert!(back.face(FaceId(2)).unwrap().sense);
    }

    #[test]
    fn nested_oriented_edges_preserve_loop_traversal() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=CARTESIAN_POINT('',(2.,0.,0.));\n\
#3=CARTESIAN_POINT('',(2.,1.,0.));\n\
#4=CARTESIAN_POINT('',(0.,1.,0.));\n\
#5=VERTEX_POINT('',#1);\n\
#6=VERTEX_POINT('',#2);\n\
#7=VERTEX_POINT('',#3);\n\
#8=VERTEX_POINT('',#4);\n\
#9=DIRECTION('',(1.,0.,0.));\n\
#10=VECTOR('',#9,1.);\n\
#11=LINE('',#1,#10);\n\
#12=EDGE_CURVE('',#5,#6,#11,.T.);\n\
#13=DIRECTION('',(0.,1.,0.));\n\
#14=VECTOR('',#13,1.);\n\
#15=LINE('',#2,#14);\n\
#16=EDGE_CURVE('',#6,#7,#15,.T.);\n\
#17=DIRECTION('',(-1.,0.,0.));\n\
#18=VECTOR('',#17,1.);\n\
#19=LINE('',#3,#18);\n\
#20=EDGE_CURVE('',#7,#8,#19,.T.);\n\
#21=DIRECTION('',(0.,-1.,0.));\n\
#22=VECTOR('',#21,1.);\n\
#23=LINE('',#4,#22);\n\
#24=EDGE_CURVE('',#8,#5,#23,.T.);\n\
#25=ORIENTED_EDGE('',*,*,#12,.T.);\n\
#26=ORIENTED_EDGE('',*,*,#16,.F.);\n\
#27=ORIENTED_EDGE('',*,*,#26,.F.);\n\
#28=ORIENTED_EDGE('',*,*,#20,.T.);\n\
#29=ORIENTED_EDGE('',*,*,#24,.T.);\n\
#30=EDGE_LOOP('',(#25,#27,#28,#29));\n\
#31=FACE_OUTER_BOUND('',#30,.T.);\n\
#32=DIRECTION('',(0.,0.,1.));\n\
#33=AXIS2_PLACEMENT_3D('',#1,#32,#9);\n\
#34=PLANE('',#33);\n\
#35=FACE_SURFACE('',(#31),#34,.T.);\n\
#36=OPEN_SHELL('',(#35));\n\
#37=SHELL_BASED_SURFACE_MODEL('',(#36));\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
        assert!(shell_records_resolve(&file, 36));
        let sheet = shell_model_body(&file, 37, &Tolerances::spike()).unwrap();
        assert_eq!(sheet.topo().len_faces(), 1);
        assert_eq!(sheet.topo().len_edges(), 4);
        let loops = sheet.topo().face_loops(FaceId(0)).unwrap();
        assert_eq!(loops.len(), 1);
        assert_eq!(loops[0].uses.len(), 4);
        assert!(loops[0].uses.iter().all(|u| u.sense.is_forward()));
        let area = ocad_topoalgo::measure::face_area(
            &sheet,
            &FaceUse {
                face: FaceId(0),
                sense: Sense::Forward,
            },
            &Tolerances::spike(),
        )
        .unwrap();
        assert!((area - 2.0).abs() < 1e-9, "area {area}");
    }

    fn oriented_chain_prefix(depth: usize) -> String {
        let mut text = String::from(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=CARTESIAN_POINT('',(2.,0.,0.));\n\
#3=CARTESIAN_POINT('',(2.,1.,0.));\n\
#4=CARTESIAN_POINT('',(0.,1.,0.));\n\
#5=VERTEX_POINT('',#1);\n\
#6=VERTEX_POINT('',#2);\n\
#7=VERTEX_POINT('',#3);\n\
#8=VERTEX_POINT('',#4);\n\
#9=DIRECTION('',(1.,0.,0.));\n\
#10=VECTOR('',#9,1.);\n\
#11=LINE('',#1,#10);\n\
#12=EDGE_CURVE('',#5,#6,#11,.T.);\n",
        );
        let mut previous = 12u64;
        for index in 0..depth {
            let id = 100 + index as u64;
            let flag = if index % 3 != 0 { ".T." } else { ".F." };
            text.push_str(&format!(
                "#{id}=ORIENTED_EDGE('',*,*,#{previous},{flag});\n"
            ));
            previous = id;
        }
        text
    }

    #[test]
    fn deeply_nested_oriented_edges_resolve_with_parity() {
        let file = parse_text(&(oriented_chain_prefix(256) + "ENDSEC;\nEND-ISO-10303-21;\n"));
        let records = RecordIndex::new(&file);
        let (edge, forward) = resolve_oriented_edge(&records, 355).unwrap();
        assert_eq!(edge.id, 12);
        assert!(forward);
        assert_eq!(resolve_oriented_edge_id(&file, 355), Some(12));

        // 255 layers have an odd number of reversals (indices 0, 3, ..., 252).
        let file = parse_text(&(oriented_chain_prefix(255) + "ENDSEC;\nEND-ISO-10303-21;\n"));
        let records = RecordIndex::new(&file);
        let (edge, forward) = resolve_oriented_edge(&records, 354).unwrap();
        assert_eq!(edge.id, 12);
        assert!(!forward);
        assert_eq!(resolve_oriented_edge_id(&file, 354), Some(12));
    }

    #[test]
    fn deep_oriented_edge_chain_builds_a_shell_face() {
        let mut text = oriented_chain_prefix(256);
        text.push_str(
            "#13=DIRECTION('',(0.,1.,0.));\n\
#14=VECTOR('',#13,1.);\n\
#15=LINE('',#2,#14);\n\
#16=EDGE_CURVE('',#6,#7,#15,.T.);\n\
#17=DIRECTION('',(-1.,0.,0.));\n\
#18=VECTOR('',#17,1.);\n\
#19=LINE('',#3,#18);\n\
#20=EDGE_CURVE('',#7,#8,#19,.T.);\n\
#21=DIRECTION('',(0.,-1.,0.));\n\
#22=VECTOR('',#21,1.);\n\
#23=LINE('',#4,#22);\n\
#24=EDGE_CURVE('',#8,#5,#23,.T.);\n\
#360=ORIENTED_EDGE('',*,*,#16,.F.);\n\
#361=ORIENTED_EDGE('',*,*,#360,.F.);\n\
#362=ORIENTED_EDGE('',*,*,#20,.T.);\n\
#363=ORIENTED_EDGE('',*,*,#24,.T.);\n\
#364=EDGE_LOOP('',(#355,#361,#362,#363));\n\
#365=FACE_OUTER_BOUND('',#364,.T.);\n\
#366=DIRECTION('',(0.,0.,1.));\n\
#367=AXIS2_PLACEMENT_3D('',#1,#366,#9);\n\
#368=PLANE('',#367);\n\
#369=FACE_SURFACE('',(#365),#368,.T.);\n\
#370=OPEN_SHELL('',(#369));\n\
#371=SHELL_BASED_SURFACE_MODEL('',(#370));\n\
ENDSEC;\nEND-ISO-10303-21;\n",
        );
        let file = parse_text(&text);
        assert!(shell_records_resolve(&file, 370));
        let sheet = shell_model_body(&file, 371, &Tolerances::spike()).unwrap();
        assert_eq!(sheet.topo().len_faces(), 1);
        assert_eq!(sheet.topo().len_edges(), 4);
        let area = ocad_topoalgo::measure::face_area(
            &sheet,
            &FaceUse {
                face: FaceId(0),
                sense: Sense::Forward,
            },
            &Tolerances::spike(),
        )
        .unwrap();
        assert!((area - 2.0).abs() < 1e-9, "area {area}");
    }

    #[test]
    fn oriented_edge_cycles_are_rejected() {
        let mut text = oriented_chain_prefix(0);
        text.push_str(
            "#100=ORIENTED_EDGE('',*,*,#100,.T.);\n\
#101=ORIENTED_EDGE('',*,*,#102,.T.);\n\
#102=ORIENTED_EDGE('',*,*,#101,.T.);\n\
ENDSEC;\nEND-ISO-10303-21;\n",
        );
        let file = parse_text(&text);
        let records = RecordIndex::new(&file);
        for id in [100, 101, 102] {
            assert!(resolve_oriented_edge(&records, id).is_none());
            assert_eq!(resolve_oriented_edge_id(&file, id), None);
        }
    }

    #[test]
    fn pcurve_parameter_transform_matches_surface_parameterization() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=CONICAL_SURFACE('',#4,1.,0.7853981633974483);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        let (uf, us, vf, vs) = pcurve_parameter_transform(&file, 5);
        assert!((uf - 1.0).abs() < 1e-12 && us == 0.0);
        assert!((vf - 1.0).abs() < 1e-12 && (vs - 1.0).abs() < 1e-12, "{vs}");
        let circle = Curve2::Circle(
            Circle2::try_new(
                nalgebra::Point2::new(1.0, 2.0),
                nalgebra::Vector2::new(1.0, 0.0),
                Some(nalgebra::Vector2::new(0.0, 1.0)),
                1.0,
            )
            .unwrap(),
        );
        let moved =
            transform_pcurve(&circle, 2.0, 10.0, 2.0, 20.0, (0.0, std::f64::consts::TAU)).unwrap();
        let Curve2::Circle(moved) = moved else {
            panic!("expected circle");
        };
        let center = moved.center();
        assert!((center.x - 12.0).abs() < 1e-12, "{center:?}");
        assert!((center.y - 24.0).abs() < 1e-12, "{center:?}");
        assert!((moved.radius() - 2.0).abs() < 1e-12);
    }

    #[test]
    fn scaled_surface_replica_pcurves_follow_the_scaled_parameters() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=PLANE('',#4);\n\
#6=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',*,*,#1,2.,*);\n\
#7=SURFACE_REPLICA('',#5,#6);\n\
#8=CARTESIAN_POINT('',(2.,0.,0.));\n\
#9=VERTEX_POINT('',#8);\n\
#10=CIRCLE('',#4,2.);\n\
#11=CARTESIAN_POINT('',(0.,0.));\n\
#12=DIRECTION('',(1.,0.));\n\
#13=AXIS2_PLACEMENT_2D('',#11,#12);\n\
#14=CIRCLE('',#13,1.);\n\
#15=DEFINITIONAL_REPRESENTATION('',(#14),$);\n\
#16=PCURVE('',#7,#15);\n\
#17=SURFACE_CURVE('',#10,(#16),.PCURVE_S1.);\n\
#18=EDGE_CURVE('',#9,#9,#17,.T.);\n\
#19=ORIENTED_EDGE('',*,*,#18,.T.);\n\
#20=EDGE_LOOP('',(#19));\n\
#21=FACE_OUTER_BOUND('',#20,.T.);\n\
#22=ADVANCED_FACE('',(#21),#7,.T.);\n\
#23=CLOSED_SHELL('',(#22));\n\
#24=MANIFOLD_SOLID_BREP('',#23);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
        let body = solid_body(&file, 24, &Tolerances::spike()).unwrap();
        assert_eq!(body.topo().len_faces(), 1);
        assert_eq!(body.topo().len_edges(), 1);
        let face = FaceId(0);
        let edge = EdgeId(0);
        let pcurve = body.face_pcurve(face, edge).expect("attached pcurve");
        let Curve2::Circle(circle) = &pcurve.curve else {
            panic!("expected circle pcurve, got {:?}", pcurve.curve);
        };
        assert!(
            (circle.radius() - 2.0).abs() < 1e-12,
            "pcurve radius {}",
            circle.radius()
        );
        for t in [0.0, 0.4, 1.7] {
            let uv = body.edge_parameter_to_uv(face, edge, t).unwrap();
            let expected = nalgebra::Point2::new(2.0 * t.cos(), 2.0 * t.sin());
            assert!(
                (uv - expected).norm() < 1e-9,
                "t={t}: uv {uv:?} vs {expected:?}"
            );
        }
        let written =
            crate::write::write_step(&[&body], &crate::write::StepWriteOptions::default()).unwrap();
        let back = parse_text(&written);
        let bodies = back.instantiated_bodies(&Tolerances::spike()).unwrap();
        assert_eq!(bodies.len(), 1);
        let back_face = FaceId(0);
        let back_edge = EdgeId(0);
        let back_uv = bodies[0]
            .edge_parameter_to_uv(back_face, back_edge, 0.4)
            .unwrap();
        let expected = nalgebra::Point2::new(2.0 * 0.4f64.cos(), 2.0 * 0.4f64.sin());
        assert!(
            (back_uv - expected).norm() < 1e-8,
            "{back_uv:?} vs {expected:?}"
        );
    }

    #[test]
    fn pcurve_parameter_transform_reflects_reversed_trimmed_axes() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=CYLINDRICAL_SURFACE('',#4,1.);\n\
#6=RECTANGULAR_TRIMMED_SURFACE('',#5,0.,1.5707963267948966,0.,2.,.F.,.T.);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
        let (uf, us, vf, vs) = pcurve_parameter_transform(&file, 6);
        assert!((uf + 1.0).abs() < 1e-12 && (us - std::f64::consts::TAU).abs() < 1e-12);
        assert!((vf - 1.0).abs() < 1e-12 && vs.abs() < 1e-12);
        let circle = Curve2::Circle(
            Circle2::try_new(
                nalgebra::Point2::new(0.25, 0.5),
                nalgebra::Vector2::new(1.0, 0.0),
                Some(nalgebra::Vector2::new(0.0, 1.0)),
                0.2,
            )
            .unwrap(),
        );
        let moved =
            transform_pcurve(&circle, uf, us, vf, vs, (0.0, std::f64::consts::TAU)).unwrap();
        for t in [0.0, 0.7, 2.1] {
            let old = circle.point(t);
            let got = moved.point(t);
            assert!(
                (got.x - (us + uf * old.x)).abs() < 1e-12
                    && (got.y - (vs + vf * old.y)).abs() < 1e-12,
                "t={t}: {got:?} vs {old:?}"
            );
        }
    }

    #[test]
    fn signed_uniform_pcurve_scaling_keeps_the_frame_parameterization() {
        let circle = Curve2::Circle(
            Circle2::try_new(
                nalgebra::Point2::new(1.0, 1.0),
                nalgebra::Vector2::new(1.0, 0.0),
                Some(nalgebra::Vector2::new(0.0, 1.0)),
                2.0,
            )
            .unwrap(),
        );
        let moved = scale_pcurve(&circle, -3.0, -3.0, (0.0, 1.0)).unwrap();
        for t in [0.0, 1.0, 4.0] {
            let old = circle.point(t);
            let got = moved.point(t);
            assert!(
                (got.x + 3.0 * old.x).abs() < 1e-12 && (got.y + 3.0 * old.y).abs() < 1e-12,
                "t={t}: {got:?} vs {old:?}"
            );
        }
    }

    #[test]
    fn reflected_and_negated_conic_pcurves_keep_parameterization() {
        let parabola = Parabola2::try_new_with_y(
            nalgebra::Point2::new(1.0, 2.0),
            nalgebra::Vector2::new(3.0, 4.0),
            nalgebra::Vector2::new(-4.0, 3.0),
            1.5,
        )
        .unwrap();
        let hyperbola = Hyperbola2::try_new(
            nalgebra::Point2::new(-1.0, 0.5),
            nalgebra::Vector2::new(3.0, 4.0),
            Some(nalgebra::Vector2::new(-4.0, 3.0)),
            2.0,
            0.7,
        )
        .unwrap();
        let circle = Circle2::try_new(
            nalgebra::Point2::new(1.0, -2.0),
            nalgebra::Vector2::new(1.0, 0.0),
            Some(nalgebra::Vector2::new(0.0, 1.0)),
            2.0,
        )
        .unwrap();
        let offset = Curve2::Offset(Box::new(OffsetCurve2 {
            basis: Curve2::Circle(circle.clone()),
            distance: 1.25,
        }));
        let trimmed_parabola = Curve2::Trimmed(Box::new(TrimmedCurve2 {
            basis: Curve2::Parabola(parabola.clone()),
            u1: -0.5,
            u2: 0.8,
            sense: true,
        }));
        let parabola_offset = Curve2::Offset(Box::new(OffsetCurve2 {
            basis: Curve2::Parabola(parabola.clone()),
            distance: 0.75,
        }));
        let trimmed_offset = Curve2::Trimmed(Box::new(TrimmedCurve2 {
            basis: parabola_offset.clone(),
            u1: -0.4,
            u2: 0.6,
            sense: false,
        }));
        let transforms: [(f64, f64); 5] = [
            (-1.0, 1.0),
            (1.0, -1.0),
            (-1.0, -1.0),
            (-3.0, -3.0),
            (2.5, 2.5),
        ];
        let (us, vs) = (5.0, -2.0);
        let map = |p: Point2<f64>, uf: f64, vf: f64| Point2::new(us + uf * p.x, vs + vf * p.y);
        for (uf, vf) in transforms {
            let scale = uf.abs();
            let moved = transform_pcurve(
                &Curve2::Parabola(parabola.clone()),
                uf,
                us,
                vf,
                vs,
                (0.0, 1.0),
            )
            .expect("reflected parabola pcurve");
            for tau in [0.2, 0.6, 1.1] {
                let expected = map(parabola.point(tau), uf, vf);
                let got = moved.point(scale * tau);
                assert!(
                    (got - expected).norm() < 1e-9,
                    "parabola ({uf},{vf}) t={tau}: {got:?} vs {expected:?}"
                );
            }
            let moved = transform_pcurve(
                &Curve2::Hyperbola(hyperbola.clone()),
                uf,
                us,
                vf,
                vs,
                (0.0, 1.0),
            )
            .expect("reflected hyperbola pcurve");
            for u in [-0.8, 0.0, 0.9] {
                let expected = map(hyperbola.point(u), uf, vf);
                let got = moved.point(u);
                assert!(
                    (got - expected).norm() < 1e-9,
                    "hyperbola ({uf},{vf}) u={u}: {got:?} vs {expected:?}"
                );
            }
            let moved = transform_pcurve(&offset, uf, us, vf, vs, (0.0, 1.0))
                .expect("reflected offset pcurve");
            for t in [0.0, 0.7, 2.1] {
                let expected = map(offset.point(t), uf, vf);
                let got = moved.point(t);
                assert!(
                    (got - expected).norm() < 1e-9,
                    "offset ({uf},{vf}) t={t}: {got:?} vs {expected:?}"
                );
            }
            let moved = transform_pcurve(&trimmed_parabola, uf, us, vf, vs, (0.0, 1.0))
                .expect("reflected trimmed parabola pcurve");
            let Curve2::Trimmed(trimmed) = &moved else {
                panic!("expected trimmed parabola, got {moved:?}");
            };
            assert!(
                (trimmed.u1 + 0.5 * scale).abs() < 1e-12
                    && (trimmed.u2 - 0.8 * scale).abs() < 1e-12
                    && trimmed.sense,
                "trimmed parabola window {}..{}",
                trimmed.u1,
                trimmed.u2
            );
            for tau in [-0.3, 0.2, 0.7] {
                let expected = map(parabola.point(tau), uf, vf);
                let got = moved.point(scale * tau);
                assert!(
                    (got - expected).norm() < 1e-9,
                    "trimmed parabola ({uf},{vf}) t={tau}: {got:?} vs {expected:?}"
                );
            }
            let moved = transform_pcurve(&trimmed_offset, uf, us, vf, vs, (0.0, 1.0))
                .expect("reflected trimmed offset parabola pcurve");
            let Curve2::Trimmed(trimmed) = &moved else {
                panic!("expected trimmed offset parabola, got {moved:?}");
            };
            assert!(
                (trimmed.u1 + 0.4 * scale).abs() < 1e-12
                    && (trimmed.u2 - 0.6 * scale).abs() < 1e-12
                    && !trimmed.sense,
                "trimmed offset window {}..{}",
                trimmed.u1,
                trimmed.u2
            );
            for tau in [-0.2, 0.3] {
                let expected = map(parabola_offset.point(tau), uf, vf);
                let got = moved.point(scale * tau);
                assert!(
                    (got - expected).norm() < 1e-9,
                    "trimmed offset parabola ({uf},{vf}) t={tau}: {got:?} vs {expected:?}"
                );
            }
        }
    }

    #[test]
    fn degenerate_torus_inner_sheet_evaluates_and_projects() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=DEGENERATE_TOROIDAL_SURFACE('',#4,2.,5.,.F.);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        assert!(file.surface_flipped(5));
        let surface = kernel_surface(&file, 5, &mut Vec::new()).unwrap();
        assert!(matches!(surface, Surface::Revolution(_)));
        let tau = std::f64::consts::TAU;
        let u = 0.7;
        let v = 3.0;
        let point = surface.point(u, v).unwrap();
        let expected = Point3::new(
            (2.0 + 5.0 * v.cos()) * u.cos(),
            (2.0 + 5.0 * v.cos()) * u.sin(),
            5.0 * v.sin(),
        );
        assert!(
            (point - expected).norm() < 1e-12,
            "{point:?} vs {expected:?}"
        );
        let (got_u, got_v) = ocad_topoalgo::surface_to_uv(&surface, point).unwrap();
        assert!((got_u - u.rem_euclid(tau)).abs() < 1e-9, "{got_u}");
        assert!((got_v - v).abs() < 1e-9, "{got_v}");
    }

    #[test]
    fn rectangular_composite_analytic_patches_build_faces() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=CYLINDRICAL_SURFACE('',#4,1.);\n\
#6=RECTANGULAR_TRIMMED_SURFACE('',#5,0.,1.5707963267948966,0.,2.,.T.,.T.);\n\
#7=SURFACE_PATCH(#6,.CONTINUOUS.,.CONTINUOUS.,.T.,.T.);\n\
#8=CARTESIAN_POINT('',(10.,0.,0.));\n\
#9=AXIS2_PLACEMENT_3D('',#8,#2,#3);\n\
#10=SPHERICAL_SURFACE('',#9,1.);\n\
#11=RECTANGULAR_TRIMMED_SURFACE('',#10,0.,1.5707963267948966,0.,0.7853981633974483,.T.,.T.);\n\
#12=SURFACE_PATCH(#11,.CONTINUOUS.,.CONTINUOUS.,.T.,.T.);\n\
#13=CARTESIAN_POINT('',(20.,0.,0.));\n\
#14=AXIS2_PLACEMENT_3D('',#13,#2,#3);\n\
#15=TOROIDAL_SURFACE('',#14,2.,0.5);\n\
#16=RECTANGULAR_TRIMMED_SURFACE('',#15,0.,1.5707963267948966,0.,1.5707963267948966,.T.,.T.);\n\
#17=SURFACE_PATCH(#16,.CONTINUOUS.,.CONTINUOUS.,.T.,.T.);\n\
#18=CARTESIAN_POINT('',(30.,0.,0.));\n\
#19=AXIS2_PLACEMENT_3D('',#18,#2,#3);\n\
#20=CONICAL_SURFACE('',#19,1.,0.5);\n\
#21=RECTANGULAR_TRIMMED_SURFACE('',#20,0.,1.5707963267948966,2.,4.,.T.,.T.);\n\
#22=SURFACE_PATCH(#21,.CONTINUOUS.,.CONTINUOUS.,.T.,.T.);\n\
#23=RECTANGULAR_COMPOSITE_SURFACE('analytic',((#7,#12,#17,#22)));\n\
#24=GEOMETRIC_SET('',(#23));\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let body = loose_body_from_text(text, 24);
        let topo = body.topo();
        assert_eq!(topo.len_vertices(), 16);
        assert_eq!(topo.len_edges(), 16);
        assert_eq!(topo.len_faces(), 4);
        assert!(matches!(
            body.face(FaceId(0)).unwrap().surface,
            Surface::Cylinder(_)
        ));
        assert!(matches!(
            body.face(FaceId(1)).unwrap().surface,
            Surface::Sphere(_)
        ));
        assert!(matches!(
            body.face(FaceId(2)).unwrap().surface,
            Surface::Torus(_)
        ));
        assert!(matches!(
            body.face(FaceId(3)).unwrap().surface,
            Surface::Cone(_)
        ));
        let back = roundtrip_loose(&body);
        assert_eq!(back.topo().len_vertices(), 16);
        assert_eq!(back.topo().len_edges(), 16);
        assert_eq!(back.topo().len_faces(), 4);
    }

    #[test]
    fn tessellated_solid_builds_a_closed_faceted_body_and_round_trips() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=COORDINATES_LIST('',4,((0.,0.,0.),(1.,0.,0.),(0.,1.,0.),(0.,0.,1.)));\n\
#2=TRIANGULATED_FACE('',#1,4,(),$,(),((1,3,2),(1,2,4)));\n\
#3=COMPLEX_TRIANGULATED_FACE('',#1,4,(),$,(4,3,2,1),((4,1,2,3)),());\n\
#4=TESSELLATED_SOLID('',(#2,#3),$);\n\
#5=TESSELLATED_SHAPE_REPRESENTATION('',(#4),#6);\n\
#6=(GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#7)) REPRESENTATION_CONTEXT('',''));\n\
#7=(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.));\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        let body = tessellated_body(&file, 4, &Tolerances::spike())
            .unwrap()
            .expect("tessellated body");
        assert_eq!(body.topo().len_vertices(), 4);
        assert_eq!(body.topo().len_edges(), 6);
        assert_eq!(body.topo().len_faces(), 4);
        assert_eq!(body.topo().len_solids(), 1);
        let volume =
            ocad_topoalgo::solid_volume(&body, ocad_topo::SolidId(0), &Tolerances::spike())
                .unwrap();
        assert!((volume - 1.0 / 6.0).abs() <= 1e-9, "volume {volume}");
        let back = roundtrip_loose(&body);
        assert_eq!(back.topo().len_vertices(), 4);
        assert_eq!(back.topo().len_edges(), 6);
        assert_eq!(back.topo().len_faces(), 4);
        assert_eq!(back.topo().len_solids(), 1);
        let back_volume =
            ocad_topoalgo::solid_volume(&back, ocad_topo::SolidId(0), &Tolerances::spike())
                .unwrap();
        assert!(
            (back_volume - 1.0 / 6.0).abs() <= 1e-9,
            "volume {back_volume}"
        );
    }

    #[test]
    fn tessellated_shell_and_direct_faces_build_sheet_bodies() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=COORDINATES_LIST('',4,((0.,0.,0.),(1.,0.,0.),(1.,1.,0.),(0.,1.,0.)));\n\
#2=TRIANGULATED_FACE('',#1,4,(),$,(),((1,2,3),(1,3,4)));\n\
#3=TESSELLATED_SHELL('',(#2),$);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        let shell_body = tessellated_body(&file, 3, &Tolerances::spike())
            .unwrap()
            .expect("shell body");
        assert_eq!(shell_body.topo().len_vertices(), 4);
        assert_eq!(shell_body.topo().len_edges(), 5);
        assert_eq!(shell_body.topo().len_faces(), 2);
        assert_eq!(shell_body.topo().len_shells(), 1);
        assert_eq!(shell_body.topo().len_solids(), 0);
        let direct = tessellated_body(&file, 2, &Tolerances::spike())
            .unwrap()
            .expect("direct face body");
        assert_eq!(direct.topo().len_vertices(), 4);
        assert_eq!(direct.topo().len_edges(), 5);
        assert_eq!(direct.topo().len_faces(), 2);
        assert_eq!(direct.topo().len_solids(), 0);
        let back = roundtrip_loose(&shell_body);
        assert_eq!(back.topo().len_vertices(), 4);
        assert_eq!(back.topo().len_edges(), 5);
        assert_eq!(back.topo().len_faces(), 2);
        assert_eq!(back.topo().len_solids(), 0);
    }

    #[test]
    fn cubic_bezier_faces_sample_into_faceted_bodies() {
        let flat = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=COORDINATES_LIST('',10,((0.,0.,0.),(1.,0.,0.),(0.,1.,0.),(0.6666666666666666,0.,0.),(0.3333333333333333,0.,0.),(0.6666666666666666,0.3333333333333333,0.),(0.3333333333333333,0.6666666666666666,0.),(0.,0.6666666666666666,0.),(0.,0.3333333333333333,0.),(0.3333333333333333,0.3333333333333333,0.)));\n\
#2=CUBIC_BEZIER_TRIANGULATED_FACE('',#1,10,(),$,((1,2,3,4,5,6,7,8,9,10)));\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(flat);
        let body = tessellated_body(&file, 2, &Tolerances::spike())
            .unwrap()
            .expect("cubic face body");
        assert_eq!(body.topo().len_vertices(), 15);
        assert_eq!(body.topo().len_edges(), 30);
        assert_eq!(body.topo().len_faces(), 16);
        assert_eq!(body.topo().len_solids(), 0);
        let (min, max) = body_bounds(&body);
        assert!((min - Point3::origin()).norm() < 1e-9, "{min:?}");
        assert!((max - Point3::new(1.0, 1.0, 0.0)).norm() < 1e-9, "{max:?}");

        let curved = flat.replace(
            "(0.3333333333333333,0.3333333333333333,0.)",
            "(0.3333333333333333,0.3333333333333333,1.)",
        );
        let file = parse_text(&curved);
        let body = tessellated_body(&file, 2, &Tolerances::spike())
            .unwrap()
            .expect("curved face body");
        assert_eq!(body.topo().len_vertices(), 15);
        assert_eq!(body.topo().len_faces(), 16);
        let (min, max) = body_bounds(&body);
        assert!(min.z.abs() < 1e-12, "{min:?}");
        assert!((max.z - 0.1875).abs() < 1e-12, "{max:?}");
    }

    #[test]
    fn vertex_loop_builds_a_degenerated_edge() {
        let file = parse_text(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=CIRCLE('',#4,10.);\n\
#6=CARTESIAN_POINT('',(10.,0.,0.));\n\
#7=VERTEX_POINT('',#6);\n\
#8=EDGE_CURVE('',#7,#7,#5,.T.);\n\
#9=ORIENTED_EDGE('',*,*,#8,.T.);\n\
#10=EDGE_LOOP('',(#9));\n\
#11=FACE_OUTER_BOUND('',#10,.T.);\n\
#12=CARTESIAN_POINT('',(0.,0.,0.));\n\
#13=DIRECTION('',(0.,0.,-1.));\n\
#14=DIRECTION('',(1.,0.,0.));\n\
#15=AXIS2_PLACEMENT_3D('',#12,#13,#14);\n\
#16=CONICAL_SURFACE('',#15,10.,0.3217505543966422);\n\
#17=CARTESIAN_POINT('',(0.,0.,30.));\n\
#18=VERTEX_POINT('',#17);\n\
#19=VERTEX_LOOP('',#18);\n\
#20=FACE_BOUND('',#19,.T.);\n\
#21=ADVANCED_FACE('',(#11,#20),#16,.T.);\n\
#22=CLOSED_SHELL('',(#21));\n\
#23=MANIFOLD_SOLID_BREP('',#22);\n\
ENDSEC;\nEND-ISO-10303-21;\n",
        );
        assert_eq!(file.vertex_loops.len(), 1);
        let body = solid_body(&file, 23, &Tolerances::spike()).unwrap();
        assert_eq!(body.topo().len_vertices(), 2);
        assert_eq!(body.topo().len_edges(), 2);
        let face = FaceId(0);
        let loops = body.topo().face_loops(face).unwrap();
        assert_eq!(loops.len(), 2);
        let degenerate = (0..2u32)
            .map(EdgeId)
            .filter(|e| body.edge(*e).unwrap().degenerated)
            .count();
        assert_eq!(degenerate, 1);
    }

    #[test]
    fn evaluated_degenerate_pcurve_supplies_vertex_loop_geometry() {
        let file = parse_text(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=CIRCLE('',#4,10.);\n\
#6=CARTESIAN_POINT('',(10.,0.,0.));\n\
#7=VERTEX_POINT('',#6);\n\
#8=EDGE_CURVE('',#7,#7,#5,.T.);\n\
#9=ORIENTED_EDGE('',*,*,#8,.T.);\n\
#10=EDGE_LOOP('',(#9));\n\
#11=FACE_OUTER_BOUND('',#10,.T.);\n\
#12=CARTESIAN_POINT('',(0.,0.,0.));\n\
#13=DIRECTION('',(0.,0.,-1.));\n\
#14=DIRECTION('',(1.,0.,0.));\n\
#15=AXIS2_PLACEMENT_3D('',#12,#13,#14);\n\
#16=CONICAL_SURFACE('',#15,10.,0.3217505543966422);\n\
#17=CARTESIAN_POINT('',(0.,0.,30.));\n\
#18=VERTEX_POINT('',#30);\n\
#19=VERTEX_LOOP('',#18);\n\
#20=FACE_BOUND('',#19,.T.);\n\
#21=ADVANCED_FACE('',(#11,#20),#16,.T.);\n\
#22=CLOSED_SHELL('',(#21));\n\
#23=MANIFOLD_SOLID_BREP('',#22);\n\
#24=CARTESIAN_POINT('',(0.,0.));\n\
#25=DIRECTION('',(1.,0.));\n\
#26=AXIS2_PLACEMENT_2D('',#24,#25);\n\
#27=CIRCLE('',#26,0.5);\n\
#28=DEFINITIONAL_REPRESENTATION('',(#27),#29);\n\
#29=( GEOMETRIC_REPRESENTATION_CONTEXT(2) REPRESENTATION_CONTEXT('2D SPACE','') );\n\
#30=EVALUATED_DEGENERATE_PCURVE('',#16,#28,#17);\n\
ENDSEC;\nEND-ISO-10303-21;\n",
        );
        assert_eq!(file.degenerate_pcurves.len(), 1);
        let body = solid_body(&file, 23, &Tolerances::spike()).unwrap();
        assert_eq!(body.topo().len_vertices(), 2);
        let positions: Vec<_> = (0..body.topo().len_vertices() as u32)
            .map(|i| body.point(VertexId(i)).unwrap())
            .collect();
        assert!(
            positions
                .iter()
                .any(|p| (*p - Point3::new(0.0, 0.0, 30.0)).norm() < 1e-9),
            "{positions:?}"
        );
    }

    #[test]
    fn false_same_sense_line_edge_uses_curve_forward_range() {
        let file = parse_text(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(1.,0.,0.));\n\
#3=VECTOR('',#2,1.);\n\
#4=LINE('',#1,#3);\n\
#5=CARTESIAN_POINT('',(1.,0.,0.));\n\
#6=VERTEX_POINT('',#5);\n\
#7=CARTESIAN_POINT('',(0.,0.,0.));\n\
#8=VERTEX_POINT('',#7);\n\
#9=EDGE_CURVE('',#6,#8,#4,.F.);\n\
ENDSEC;\nEND-ISO-10303-21;\n",
        );
        let ec = file.edge_curves.iter().find(|e| e.id == 9).unwrap();
        let assembled = assemble_edge(&file, ec, &Tolerances::spike()).unwrap();
        assert_eq!(assembled.start_vertex, 8);
        assert_eq!(assembled.end_vertex, 6);
        assert!((assembled.range.0 - 0.0).abs() < 1e-12);
        assert!((assembled.range.1 - 1.0).abs() < 1e-12);
        assert!(assembled.gap < 1e-12);
    }

    /// A straight edge displaced off its true position (equal vertex
    /// distances, parameter span still matching the vertex distance) is
    /// shifted onto its vertices, so the edge geometry passes through
    /// them exactly instead of hiding behind a giant tolerance.
    #[test]
    fn displaced_line_edge_is_shifted_onto_its_vertices() {
        // The written line runs along x at y = 0.5; both vertices sit on
        // the true path y = 0.
        let file = parse_text(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.5,0.));\n\
#2=DIRECTION('',(1.,0.,0.));\n\
#3=VECTOR('',#2,1.);\n\
#4=LINE('',#1,#3);\n\
#5=CARTESIAN_POINT('',(0.25,0.,0.));\n\
#6=VERTEX_POINT('',#5);\n\
#7=CARTESIAN_POINT('',(1.25,0.,0.));\n\
#8=VERTEX_POINT('',#7);\n\
#9=EDGE_CURVE('',#6,#8,#4,.T.);\n\
ENDSEC;\nEND-ISO-10303-21;\n",
        );
        let ec = file.edge_curves.iter().find(|e| e.id == 9).unwrap();
        let assembled = assemble_edge(&file, ec, &Tolerances::spike()).unwrap();
        let Curve3::Line(line) = &assembled.curve else {
            panic!("expected a line edge");
        };
        assert!((assembled.gap) < 1e-9, "gap {}", assembled.gap);
        assert!(
            (line.point(assembled.range.0) - Point3::new(0.25, 0.0, 0.0)).norm() < 1e-9,
            "start {:?}",
            line.point(assembled.range.0)
        );
        assert!(
            (line.point(assembled.range.1) - Point3::new(1.25, 0.0, 0.0)).norm() < 1e-9,
            "end {:?}",
            line.point(assembled.range.1)
        );
    }

    /// An endpoint gap beyond the old import cap is accepted, with the
    /// edge's tolerance carrying the gap.
    #[test]
    fn an_endpoint_gap_lands_on_the_edge_tolerance() {
        use nalgebra::Vector3;
        let mut builder = BodyBuilder::new();
        let v0 = builder.add_vertex(Point3::new(1.0, 0.0, 0.0));
        let v1 = builder.add_vertex(Point3::new(3.0, 0.5, 0.0));
        let line = Line3::try_new(Point3::new(0.0, 0.0, 0.0), Vector3::new(1.0, 0.0, 0.0)).unwrap();
        let assembled = EdgeAssembly {
            curve: Curve3::Line(line),
            range: (1.0, 3.0),
            start_vertex: 0,
            end_vertex: 1,
            gap: 0.5,
        };
        let t = Tolerances::spike();
        let id = add_edge_with_gap(&mut builder, assembled, v0, v1, &t, 1.0e-9).unwrap();
        let body = builder.build();
        let geometry = body.edge(id).unwrap();
        assert!(
            (geometry.tolerance - 0.5 * 1.000001).abs() < 1e-12,
            "tolerance {}",
            geometry.tolerance
        );
    }

    const QUAD_SHELLS: &str = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=CARTESIAN_POINT('',(1.,0.,0.));\n\
#3=CARTESIAN_POINT('',(1.,1.,0.));\n\
#4=CARTESIAN_POINT('',(0.,1.,0.));\n\
#5=VERTEX_POINT('',#1);\n\
#6=VERTEX_POINT('',#2);\n\
#7=VERTEX_POINT('',#3);\n\
#8=VERTEX_POINT('',#4);\n\
#9=DIRECTION('',(0.,0.,1.));\n\
#10=DIRECTION('',(1.,0.,0.));\n\
#11=DIRECTION('',(0.,1.,0.));\n\
#12=DIRECTION('',(-1.,0.,0.));\n\
#13=DIRECTION('',(0.,-1.,0.));\n\
#14=VECTOR('',#10,1.);\n\
#15=VECTOR('',#11,1.);\n\
#16=VECTOR('',#12,1.);\n\
#17=VECTOR('',#13,1.);\n\
#18=LINE('',#1,#14);\n\
#19=LINE('',#2,#15);\n\
#20=LINE('',#3,#16);\n\
#21=LINE('',#4,#17);\n\
#22=EDGE_CURVE('',#5,#6,#18,.T.);\n\
#23=EDGE_CURVE('',#6,#7,#19,.T.);\n\
#24=EDGE_CURVE('',#7,#8,#20,.T.);\n\
#25=EDGE_CURVE('',#8,#5,#21,.T.);\n\
#26=ORIENTED_EDGE('',*,*,#22,.T.);\n\
#27=ORIENTED_EDGE('',*,*,#23,.T.);\n\
#28=ORIENTED_EDGE('',*,*,#24,.T.);\n\
#29=ORIENTED_EDGE('',*,*,#25,.T.);\n\
#30=EDGE_LOOP('',(#26,#27,#28,#29));\n\
#31=FACE_OUTER_BOUND('',#30,.T.);\n\
#32=AXIS2_PLACEMENT_3D('',#1,#9,#10);\n\
#33=PLANE('',#32);\n\
#34=ADVANCED_FACE('',(#31),#33,.T.);\n\
#35=OPEN_SHELL('',(#34));\n\
#36=CLOSED_SHELL('',(#34));\n\
#37=ORIENTED_CLOSED_SHELL('',*,#36,.F.);\n\
#38=SHELL_BASED_SURFACE_MODEL('',(#35));\n\
#39=SHELL_BASED_SURFACE_MODEL('',(#37));\n\
#40=BREP_WITH_VOIDS('',#36,(#37));\n\
#41=PRODUCT('p1','Part One','desc',());\n\
#42=PRODUCT_DEFINITION_FORMATION('','',#41);\n\
#43=PRODUCT_DEFINITION('','',#42,$);\n\
#44=PRODUCT_DEFINITION_SHAPE('','',#43);\n\
#45=SHAPE_REPRESENTATION('SR',(#38),$);\n\
#46=SHAPE_DEFINITION_REPRESENTATION(#44,#45);\n\
ENDSEC;\nEND-ISO-10303-21;\n";

    #[test]
    fn revolution_and_extrusion_surfaces_bind_to_bodies() {
        let file = parse_text(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=VECTOR('',#3,1.);\n\
#5=LINE('',#1,#4);\n\
#6=AXIS1_PLACEMENT('',#1,#2);\n\
#7=SURFACE_OF_REVOLUTION('',#5,#6);\n\
#8=ADVANCED_FACE('',(),#7,.T.);\n\
#9=CLOSED_SHELL('',(#8));\n\
#10=MANIFOLD_SOLID_BREP('',#9);\n\
#11=VECTOR('',#2,1.);\n\
#12=SURFACE_OF_LINEAR_EXTRUSION('',#5,#11);\n\
#13=ADVANCED_FACE('',(),#12,.T.);\n\
#14=CLOSED_SHELL('',(#13));\n\
#15=MANIFOLD_SOLID_BREP('',#14);\n\
ENDSEC;\nEND-ISO-10303-21;\n",
        );
        let revolved = solid_body(&file, 10, &Tolerances::spike()).unwrap();
        let geometry = revolved.face(FaceId(0)).unwrap();
        let Surface::Revolution(surface) = &geometry.surface else {
            panic!("expected revolution surface");
        };
        assert!((surface.point(0.0, 1.0).unwrap() - Point3::new(1.0, 0.0, 0.0)).norm() < 1e-12);
        assert!(
            (surface.point(std::f64::consts::FRAC_PI_2, 1.0).unwrap() - Point3::new(0.0, 1.0, 0.0))
                .norm()
                < 1e-12
        );
        let extruded = solid_body(&file, 15, &Tolerances::spike()).unwrap();
        let geometry = extruded.face(FaceId(0)).unwrap();
        let Surface::Extrusion(surface) = &geometry.surface else {
            panic!("expected extrusion surface");
        };
        assert!((surface.point(1.0, 2.0).unwrap() - Point3::new(1.0, 0.0, 2.0)).norm() < 1e-12);
    }

    #[test]
    fn shell_model_builds_sheet_bodies_and_applies_orientation() {
        let file = parse_text(QUAD_SHELLS);
        let sheet = shell_model_body(&file, 38, &Tolerances::spike()).unwrap();
        assert_eq!(sheet.topo().len_faces(), 1);
        assert_eq!(sheet.topo().len_shells(), 1);
        assert_eq!(sheet.topo().len_solids(), 0);
        assert_eq!(
            sheet.topo().shell_faces(ocad_topo::ShellId(0)).unwrap()[0].sense,
            Sense::Forward
        );
        let direct = shell_body(&file, 35, &Tolerances::spike()).unwrap();
        assert_eq!(direct.topo().len_faces(), 1);
        assert_eq!(direct.topo().len_solids(), 0);
        let oriented = shell_model_body(&file, 39, &Tolerances::spike()).unwrap();
        assert_eq!(
            oriented.topo().shell_faces(ocad_topo::ShellId(0)).unwrap()[0].sense,
            Sense::Reversed
        );
    }

    #[test]
    fn face_based_surface_model_builds_sheet_bodies() {
        let text = QUAD_SHELLS.replace(
            "#38=SHELL_BASED_SURFACE_MODEL('',(#35));\n",
            "#47=CONNECTED_FACE_SET('',(#34));\n\
#48=CONNECTED_FACE_SUB_SET('',(#34),#47);\n\
#38=FACE_BASED_SURFACE_MODEL('',(#48));\n",
        );
        let file = parse_text(&text);
        assert_eq!(file.connected_face_sets.len(), 2);
        assert_eq!(file.face_based_surface_models.len(), 1);
        let sheet = face_based_surface_model_body(&file, 38, &Tolerances::spike()).unwrap();
        assert_eq!(sheet.topo().len_faces(), 1);
        assert_eq!(sheet.topo().len_shells(), 1);
        assert_eq!(sheet.topo().len_solids(), 0);
        assert_eq!(
            sheet.topo().shell_faces(ocad_topo::ShellId(0)).unwrap()[0].sense,
            Sense::Forward
        );
        let bodies = file.definition_bodies(43, &Tolerances::spike()).unwrap();
        assert_eq!(bodies.len(), 1);
        assert_eq!(bodies[0].topo().len_faces(), 1);
        let (min, max) = file.definition_bounds(43).unwrap();
        assert!((min - Point3::origin()).norm() < 1e-12, "{min:?}");
        assert!((max - Point3::new(1.0, 1.0, 0.0)).norm() < 1e-12, "{max:?}");
    }

    #[test]
    fn solid_replica_applies_rigid_transform_to_parent_body() {
        let text = QUAD_SHELLS.replace(
            "#45=SHAPE_REPRESENTATION('SR',(#38),$);\n",
            "#45=SHAPE_REPRESENTATION('SR',(#38),$);\n\
#50=CARTESIAN_POINT('',(10.,2.,0.));\n\
#51=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',*,*,#50,*,*);\n\
#52=MANIFOLD_SOLID_BREP('',#36);\n\
#53=SOLID_REPLICA('',#52,#51);\n",
        );
        let file = parse_text(&text);
        let base = solid_body(&file, 52, &Tolerances::spike()).unwrap();
        let replica = solid_replica_body(&file, 53, &Tolerances::spike()).unwrap();
        assert_eq!(base.topo().len_faces(), 1);
        assert_eq!(replica.topo().len_faces(), 1);
        let (bmin, bmax) = body_bounds(&base);
        let (rmin, rmax) = body_bounds(&replica);
        assert!(
            (rmin - (bmin + Vector3::new(10.0, 2.0, 0.0))).norm() < 1e-9,
            "{rmin:?} vs {bmin:?}"
        );
        assert!(
            (rmax - (bmax + Vector3::new(10.0, 2.0, 0.0))).norm() < 1e-9,
            "{rmax:?} vs {bmax:?}"
        );
        assert_eq!(file.definition_solid_replicas(43), Vec::<u64>::new());
    }

    #[test]
    fn scaled_solid_replica_scales_parent_body_and_bounds() {
        let text = QUAD_SHELLS.replace(
            "#45=SHAPE_REPRESENTATION('SR',(#38),$);\n",
            "#45=SHAPE_REPRESENTATION('SR',(#53),$);\n\
#50=CARTESIAN_POINT('',(10.,2.,0.));\n\
#51=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',*,*,#50,2.,*);\n\
#52=MANIFOLD_SOLID_BREP('',#36);\n\
#53=SOLID_REPLICA('',#52,#51);\n",
        );
        let file = parse_text(&text);
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
        let bodies = file.definition_bodies(43, &Tolerances::spike()).unwrap();
        assert_eq!(bodies.len(), 1);
        let replica = solid_replica_body(&file, 53, &Tolerances::spike()).unwrap();
        for body in [&bodies[0], &replica] {
            let (min, max) = body_bounds(body);
            assert!((min - Point3::new(10.0, 2.0, 0.0)).norm() < 1e-9, "{min:?}");
            assert!((max - Point3::new(12.0, 4.0, 0.0)).norm() < 1e-9, "{max:?}");
        }
        let (min, max) = file.definition_bounds(43).unwrap();
        assert!((min - Point3::new(10.0, 2.0, 0.0)).norm() < 1e-9, "{min:?}");
        assert!((max - Point3::new(12.0, 4.0, 0.0)).norm() < 1e-9, "{max:?}");
        assert_eq!(file.definition_solid_replicas(43), vec![53]);
    }

    #[test]
    fn scaled_geometric_set_replica_scales_loose_geometry() {
        let file = parse_text(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(1.,2.,3.));\n\
#2=GEOMETRIC_SET('',(#1));\n\
#3=CARTESIAN_POINT('',(10.,0.,0.));\n\
#4=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',*,*,#3,2.,*);\n\
#5=GEOMETRIC_SET_REPLICA('',*,#2,#4);\n\
ENDSEC;\nEND-ISO-10303-21;\n",
        );
        let body = geometric_set_body(&file, 5, &Tolerances::spike())
            .unwrap()
            .expect("replicated loose set");
        assert_eq!(body.topo().len_vertices(), 1);
        let point = body.point(VertexId(0)).unwrap();
        assert!(
            (point - Point3::new(12.0, 4.0, 6.0)).norm() < 1e-9,
            "{point:?}"
        );
    }

    #[test]
    fn scaled_solid_replica_rebuilds_curved_faces_and_pcurves() {
        let text = CYLINDER_INCH_DEGREE_SEAM
            .replace(
                "#36=EDGE_CURVE('',#29,#31,#34,.T.);\n",
                "#36=EDGE_CURVE('',#29,#31,#71,.T.);\n",
            )
            .replace(
                "#37=EDGE_CURVE('',#29,#29,#26,.T.);\n",
                "#37=EDGE_CURVE('',#29,#29,#86,.T.);\n",
            )
            .replace(
                "ENDSEC;\nEND-ISO-10303-21;\n",
                "#100=CARTESIAN_POINT('',(10.,0.,0.));\n\
#101=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',*,*,#100,2.,*);\n\
#102=SOLID_REPLICA('',#58,#101);\n\
ENDSEC;\nEND-ISO-10303-21;\n",
            );
        let file = parse_text(&text);
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
        let body = solid_replica_body(&file, 102, &Tolerances::spike()).unwrap();
        assert_eq!(body.topo().len_faces(), 3);
        let side = (0..body.topo().len_faces())
            .map(|fi| FaceId(fi as u32))
            .find(|id| matches!(body.face(*id).unwrap().surface, Surface::Cylinder(_)))
            .expect("cylinder side face");
        let geometry = body.face(side).unwrap();
        let Surface::Cylinder(cylinder) = &geometry.surface else {
            unreachable!()
        };
        assert!((cylinder.radius() - 50.8).abs() < 1e-9);
        assert!(
            (cylinder.origin() - Point3::new(254.0, 0.0, 0.0)).norm() < 1e-9,
            "{:?}",
            cylinder.origin()
        );
        let bottom = (0..body.topo().len_faces())
            .map(|fi| FaceId(fi as u32))
            .find(|id| {
                let geometry = body.face(*id).unwrap();
                matches!(geometry.surface, Surface::Plane(_))
                    && geometry
                        .surface
                        .point(0.0, 0.0)
                        .is_ok_and(|p| (p.z).abs() < 1e-9)
            })
            .expect("bottom cap face");
        let rim = body.topo().face_loops(bottom).unwrap()[0].uses[0].edge;
        let uv = body
            .edge_parameter_to_uv_for_use(bottom, rim, Sense::Forward, std::f64::consts::FRAC_PI_2)
            .unwrap();
        assert!(
            uv.x.abs() < 1e-9 && (uv.y - 50.8).abs() < 1e-9,
            "scaled rim uv {uv:?}"
        );
    }

    #[test]
    fn geometric_set_replica_transforms_parent_loose_geometry() {
        let file = parse_text(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(1.,2.,3.));\n\
#2=GEOMETRIC_SET('',(#1));\n\
#3=CARTESIAN_POINT('',(10.,0.,0.));\n\
#4=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',*,*,#3,*,*);\n\
#5=GEOMETRIC_SET_REPLICA('',*,#2,#4);\n\
ENDSEC;\nEND-ISO-10303-21;\n",
        );
        let body = geometric_set_body(&file, 5, &Tolerances::spike())
            .unwrap()
            .expect("replicated loose set");
        assert_eq!(body.topo().len_vertices(), 1);
        let point = body.point(VertexId(0)).unwrap();
        assert!(
            (point - Point3::new(11.0, 2.0, 3.0)).norm() < 1e-9,
            "{point:?}"
        );
    }

    #[test]
    fn named_topology_round_trips_through_source_labels() {
        let text = QUAD_SHELLS
            .replace("#5=VERTEX_POINT('',#1);", "#5=VERTEX_POINT('v0',#1);")
            .replace(
                "#22=EDGE_CURVE('',#5,#6,#18,.T.);",
                "#22=EDGE_CURVE('e22',#5,#6,#18,.T.);",
            )
            .replace(
                "#34=ADVANCED_FACE('',(#31),#33,.T.);",
                "#34=ADVANCED_FACE('face34',(#31),#33,.T.);",
            )
            .replace(
                "#35=OPEN_SHELL('',(#34));",
                "#35=OPEN_SHELL('shell35',(#34));",
            )
            .replace(
                "ENDSEC;\nEND-ISO-10303-21;\n",
                "#60=GROUP('loadcase','material=steel,bc=fixed');\n\
#61=APPLIED_GROUP_ASSIGNMENT(#60,(#34,#22,#5));\n\
ENDSEC;\nEND-ISO-10303-21;\n",
            );
        let file = parse_text(&text);
        let mapped = file
            .definition_bodies_with_sources(43, &Tolerances::spike())
            .unwrap();
        let labels = file.body_labels(&mapped[0].source);
        assert_eq!(labels.vertex(VertexId(0)), Some("v0"));
        assert_eq!(labels.edge(EdgeId(0)), Some("e22"));
        assert_eq!(labels.face(FaceId(0)), Some("face34"));
        assert_eq!(labels.shell(ocad_topo::ShellId(0)), Some("shell35"));
        let groups = file.body_groups(&mapped[0].source);
        assert_eq!(groups.len(), 1);
        assert_eq!(groups[0].name, "loadcase");
        assert_eq!(
            groups[0].description.as_deref(),
            Some("material=steel,bc=fixed")
        );
        assert_eq!(
            groups[0].members,
            vec![
                SourceTopology::Face(FaceId(0)),
                SourceTopology::Edge(EdgeId(0)),
                SourceTopology::Vertex(VertexId(0)),
            ]
        );
        let part = crate::write::StepPart::from(&mapped[0].body)
            .with_labels(labels.clone())
            .with_groups(groups.clone());
        let written =
            crate::write::write_parts(&[part], &crate::write::StepWriteOptions::default()).unwrap();
        assert!(written.contains("VERTEX_POINT('v0',#"));
        assert!(written.contains("EDGE_CURVE('e22',#"));
        assert!(written.contains("ADVANCED_FACE('face34',"));
        assert!(written.contains("OPEN_SHELL('shell35',"));
        assert!(written.contains("GROUP('loadcase','material=steel,bc=fixed')"));
        assert!(written.contains("APPLIED_GROUP_ASSIGNMENT("));
        let back = parse_text(&written);
        let product = &back.assembly().products[0];
        let mapped_back = back
            .definition_bodies_with_sources(product.definition, &Tolerances::spike())
            .unwrap();
        let labels_back = back.body_labels(&mapped_back[0].source);
        assert_eq!(labels, labels_back);
        let groups_back = back.body_groups(&mapped_back[0].source);
        assert_eq!(groups, groups_back);
    }

    #[test]
    fn combined_geometry_and_pmi_writer_keeps_real_topology_attachments() {
        let text = QUAD_SHELLS
            .replace(
                "#34=ADVANCED_FACE('',(#31),#33,.T.);",
                "#34=ADVANCED_FACE('face34',(#31),#33,.T.);",
            )
            .replace(
                "ENDSEC;\nEND-ISO-10303-21;\n",
                "#47=CARTESIAN_POINT('',(0.,0.,0.));\n\
#48=SHAPE_ASPECT('','',#47,.T.);\n\
#49=GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#48,#47,#34);\n\
#50=( LENGTH_MEASURE_WITH_UNIT() MEASURE_REPRESENTATION_ITEM() MEASURE_WITH_UNIT(POSITIVE_LENGTH_MEASURE(50.),#51) REPRESENTATION_ITEM('nominal value') );\n\
#51=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#52=( PLANE_ANGLE_UNIT() NAMED_UNIT(*) SI_UNIT($,.RADIAN.) );\n\
#53=( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#51,#52)) REPRESENTATION_CONTEXT('C','3D') );\n\
#54=SHAPE_DIMENSION_REPRESENTATION('',(#50),#53);\n\
#55=DIMENSIONAL_SIZE(#48,'face size');\n\
#56=DIMENSIONAL_CHARACTERISTIC_REPRESENTATION(#55,#54);\n\
ENDSEC;\nEND-ISO-10303-21;\n",
            );
        let file = parse_text(&text);
        let mapped = file
            .definition_bodies_with_sources(43, &Tolerances::spike())
            .unwrap();
        let labels = file.body_labels(&mapped[0].source);
        let part = crate::write::StepPart::from(&mapped[0].body).with_labels(labels);
        let written = crate::write::write_parts_with_pmi(
            &[part],
            std::slice::from_ref(&mapped[0].source),
            &file.pmi,
            &crate::write::StepWriteOptions::default(),
        )
        .unwrap();
        assert!(written.contains("ADVANCED_FACE('face34',"));
        assert!(written.contains("DIMENSIONAL_SIZE("));
        let back = parse_text(&written);
        assert!(back.unsupported.is_empty(), "{:?}", back.unsupported);
        let product = &back.assembly().products[0];
        let bodies = back
            .definition_bodies_with_sources(product.definition, &Tolerances::spike())
            .unwrap();
        assert_eq!(bodies.len(), 1);
        let labels_back = back.body_labels(&bodies[0].source);
        assert_eq!(labels_back.face(FaceId(0)), Some("face34"));
        let targets = back.pmi.attachment_targets(&bodies);
        assert_eq!(targets.len(), 1);
        assert_eq!(targets[0].topology, SourceTopology::Face(FaceId(0)));
        let of_shape = back.pmi.shape_aspects[0]
            .of_shape
            .expect("shape aspect keeps a product definition shape");
        assert_eq!(
            back.entities.get(&of_shape).map(|entity| entity.keyword),
            Some("product_definition_shape")
        );
    }

    #[test]
    fn mapped_pmi_writer_round_trips_labels_and_pmi_without_source_arguments() {
        let text = QUAD_SHELLS
            .replace(
                "#34=ADVANCED_FACE('',(#31),#33,.T.);",
                "#34=ADVANCED_FACE('face34',(#31),#33,.T.);",
            )
            .replace(
                "ENDSEC;\nEND-ISO-10303-21;\n",
                "#60=GROUP('shellgroup','members');\n\
#61=APPLIED_GROUP_ASSIGNMENT(#60,(#34));\n\
#47=CARTESIAN_POINT('',(0.,0.,0.));\n\
#48=SHAPE_ASPECT('','',#47,.T.);\n\
#49=GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#48,#47,#34);\n\
#50=( LENGTH_MEASURE_WITH_UNIT() MEASURE_REPRESENTATION_ITEM() MEASURE_WITH_UNIT(POSITIVE_LENGTH_MEASURE(50.),#51) REPRESENTATION_ITEM('nominal value') );\n\
#51=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#52=( PLANE_ANGLE_UNIT() NAMED_UNIT(*) SI_UNIT($,.RADIAN.) );\n\
#53=( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#51,#52)) REPRESENTATION_CONTEXT('C','3D') );\n\
#54=SHAPE_DIMENSION_REPRESENTATION('',(#50),#53);\n\
#55=DIMENSIONAL_SIZE(#48,'face size');\n\
#56=DIMENSIONAL_CHARACTERISTIC_REPRESENTATION(#55,#54);\n\
ENDSEC;\nEND-ISO-10303-21;\n",
            );
        let file = parse_text(&text);
        let written = crate::write::write_mapped_pmi_step(
            &file,
            &Tolerances::spike(),
            &crate::write::StepWriteOptions::default(),
        )
        .unwrap();
        let back = parse_text(&written);
        assert!(back.unsupported.is_empty(), "{:?}", back.unsupported);
        let product = &back.assembly().products[0];
        let bodies = back
            .definition_bodies_with_sources(product.definition, &Tolerances::spike())
            .unwrap();
        assert_eq!(bodies.len(), 1);
        assert_eq!(
            back.body_labels(&bodies[0].source).face(FaceId(0)),
            Some("face34")
        );
        let groups = back.body_groups(&bodies[0].source);
        assert_eq!(groups.len(), 1);
        assert_eq!(groups[0].name, "shellgroup");
        let targets = back.pmi.attachment_targets(&bodies);
        assert_eq!(targets.len(), 1);
        assert_eq!(targets[0].topology, SourceTopology::Face(FaceId(0)));
        let of_shape = back.pmi.shape_aspects[0]
            .of_shape
            .expect("shape aspect keeps a product definition shape");
        let entity = back
            .entities
            .get(&of_shape)
            .expect("emitted product definition shape");
        assert_eq!(entity.keyword, "product_definition_shape");
        let definition = entity
            .params
            .iter()
            .filter_map(|param| match param {
                crate::parser::Param::Reference(id) => Some(*id),
                _ => None,
            })
            .next_back()
            .expect("definition reference");
        assert_eq!(
            back.entities.get(&definition).map(|entity| entity.keyword),
            Some("product_definition")
        );
    }

    fn mapped_pmi_anchor_fixture(identified: u64, extra: &str) -> String {
        let usage = format!("#49=GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#48,#47,#{identified});");
        let tail = format!("{extra}ENDSEC;\nEND-ISO-10303-21;\n");
        QUAD_SHELLS
            .replace(
                "#34=ADVANCED_FACE('',(#31),#33,.T.);",
                "#34=ADVANCED_FACE('face34',(#31),#33,.T.);",
            )
            .replace(
                "ENDSEC;\nEND-ISO-10303-21;\n",
                &format!(
                    "#47=CARTESIAN_POINT('',(0.,0.,0.));\n\
#48=SHAPE_ASPECT('','',#47,.T.);\n\
{usage}\n\
#50=( LENGTH_MEASURE_WITH_UNIT() MEASURE_REPRESENTATION_ITEM() MEASURE_WITH_UNIT(POSITIVE_LENGTH_MEASURE(50.),#51) REPRESENTATION_ITEM('nominal value') );\n\
#51=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#52=( PLANE_ANGLE_UNIT() NAMED_UNIT(*) SI_UNIT($,.RADIAN.) );\n\
#53=( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#51,#52)) REPRESENTATION_CONTEXT('C','3D') );\n\
#54=SHAPE_DIMENSION_REPRESENTATION('',(#50),#53);\n\
#55=DIMENSIONAL_SIZE(#48,'anchor size');\n\
#56=DIMENSIONAL_CHARACTERISTIC_REPRESENTATION(#55,#54);\n\
{tail}",
                ),
            )
    }

    #[test]
    fn mapped_pmi_writer_preserves_isolated_point_anchor() {
        let text = mapped_pmi_anchor_fixture(
            61,
            "#61=CARTESIAN_POINT('Isolated Point 1',(12.5,-3.25,7.0));\n\
",
        );
        let file = parse_text(&text);
        let product = &file.assembly().products[0];
        let bodies = file
            .definition_bodies_with_sources(product.definition, &Tolerances::spike())
            .unwrap();
        assert!(file.pmi.attachment_targets(&bodies).is_empty());
        let anchors = file.pmi.isolated_attachment_anchors(&file, &bodies);
        assert_eq!(anchors.len(), 1);
        let crate::pmi::PmiGeometryAnchor::Point(point) = anchors[0].anchor else {
            panic!("expected isolated point anchor");
        };
        assert!((point - Point3::new(12.5, -3.25, 7.0)).norm() < 1e-12);
        let written = crate::write::write_mapped_pmi_step(
            &file,
            &Tolerances::spike(),
            &crate::write::StepWriteOptions::default(),
        )
        .unwrap();
        let back = parse_text(&written);
        assert!(back.unsupported.is_empty(), "{:?}", back.unsupported);
        let entity = back.entities.get(&61).expect("isolated point preserved");
        assert_eq!(entity.keyword, "cartesian_point");
        assert!(written.contains("CARTESIAN_POINT('Isolated Point 1',(12.5,-3.25,7.0))"));
        let back_product = &back.assembly().products[0];
        let back_bodies = back
            .definition_bodies_with_sources(back_product.definition, &Tolerances::spike())
            .unwrap();
        assert_eq!(
            back.pmi.isolated_attachment_anchors(&back, &back_bodies),
            anchors
        );
    }

    #[test]
    fn standalone_pmi_writer_preserves_isolated_point_anchor() {
        let text = mapped_pmi_anchor_fixture(
            61,
            "#61=CARTESIAN_POINT('Isolated Point 1',(12.5,-3.25,7.0));\n\
",
        );
        let file = parse_text(&text);
        let product = &file.assembly().products[0];
        let bodies = file
            .definition_bodies_with_sources(product.definition, &Tolerances::spike())
            .unwrap();
        let anchors = file.pmi.isolated_attachment_anchors(&file, &bodies);
        assert_eq!(anchors.len(), 1);
        let written = crate::pmi_write::write_pmi_step_with_file(
            &file.pmi,
            &file,
            &bodies,
            &crate::write::StepWriteOptions::default(),
        )
        .unwrap();
        let back = parse_text(&written);
        assert!(back.unsupported.is_empty(), "{:?}", back.unsupported);
        assert!(back.entities.contains_key(&61));
        assert_eq!(back.pmi.isolated_attachment_anchors(&back, &[]), anchors);
    }

    #[test]
    fn standalone_pmi_writer_preserves_isolated_trimmed_curve_anchor() {
        let text = mapped_pmi_anchor_fixture(
            74,
            "#70=CARTESIAN_POINT('',(0.,0.,0.));\n\
#71=DIRECTION('',(1.,0.,0.));\n\
#72=VECTOR('',#71,1.);\n\
#73=LINE('',#70,#72);\n\
#74=TRIMMED_CURVE('Isolated Curve',#73,(PARAMETER_VALUE(0.)),(PARAMETER_VALUE(10.)),.T.,.PARAMETER.);\n\
",
        );
        let file = parse_text(&text);
        let product = &file.assembly().products[0];
        let bodies = file
            .definition_bodies_with_sources(product.definition, &Tolerances::spike())
            .unwrap();
        let anchors = file.pmi.isolated_attachment_anchors(&file, &bodies);
        assert_eq!(anchors.len(), 1);
        let written = crate::pmi_write::write_pmi_step_with_file(
            &file.pmi,
            &file,
            &bodies,
            &crate::write::StepWriteOptions::default(),
        )
        .unwrap();
        let back = parse_text(&written);
        assert!(back.unsupported.is_empty(), "{:?}", back.unsupported);
        for id in [70, 71, 72, 73, 74] {
            assert!(back.entities.contains_key(&id), "anchor dependency {id}");
        }
        assert_eq!(back.pmi.isolated_attachment_anchors(&back, &[]), anchors);
    }

    #[test]
    fn mapped_pmi_writer_preserves_isolated_trimmed_curve_anchor() {
        let text = mapped_pmi_anchor_fixture(
            74,
            "#70=CARTESIAN_POINT('',(0.,0.,0.));\n\
#71=DIRECTION('',(1.,0.,0.));\n\
#72=VECTOR('',#71,1.);\n\
#73=LINE('',#70,#72);\n\
#74=TRIMMED_CURVE('Isolated Curve',#73,(PARAMETER_VALUE(0.)),(PARAMETER_VALUE(10.)),.T.,.PARAMETER.);\n\
",
        );
        let file = parse_text(&text);
        let product = &file.assembly().products[0];
        let bodies = file
            .definition_bodies_with_sources(product.definition, &Tolerances::spike())
            .unwrap();
        let anchors = file.pmi.isolated_attachment_anchors(&file, &bodies);
        assert_eq!(anchors.len(), 1);
        assert!(matches!(
            anchors[0].anchor,
            crate::pmi::PmiGeometryAnchor::Curve {
                start: Some(_),
                end: Some(_)
            }
        ));
        let written = crate::write::write_mapped_pmi_step(
            &file,
            &Tolerances::spike(),
            &crate::write::StepWriteOptions::default(),
        )
        .unwrap();
        let back = parse_text(&written);
        assert!(back.unsupported.is_empty(), "{:?}", back.unsupported);
        for id in [70, 71, 72, 73, 74] {
            assert!(back.entities.contains_key(&id), "anchor dependency {id}");
        }
        let back_product = &back.assembly().products[0];
        let back_bodies = back
            .definition_bodies_with_sources(back_product.definition, &Tolerances::spike())
            .unwrap();
        assert_eq!(
            back.pmi.isolated_attachment_anchors(&back, &back_bodies),
            anchors
        );
    }

    #[test]
    fn mapped_document_writer_keeps_validation_and_semantic_records() {
        let text = mapped_pmi_anchor_fixture(
            34,
            "#80=PROPERTY_DEFINITION('geometric validation property','part figures',#44);\n\
#81=MEASURE_REPRESENTATION_ITEM('volume measure',VOLUME_MEASURE(1.0),#85);\n\
#82=CARTESIAN_POINT('centre point',(0.,0.,0.));\n\
#83=REPRESENTATION('figures',(#81,#82),#53);\n\
#84=DERIVED_UNIT_ELEMENT(#51,3.);\n\
#85=DERIVED_UNIT((#84));\n\
#86=PROPERTY_DEFINITION_REPRESENTATION(#80,#83);\n\
#70=COLOUR_RGB('red',1.,0.,0.);\n\
#71=FILL_AREA_STYLE_COLOUR('',#70);\n\
#72=FILL_AREA_STYLE('',(#71));\n\
#73=SURFACE_STYLE_FILL_AREA(#72);\n\
#74=SURFACE_SIDE_STYLE('',(#73));\n\
#75=SURFACE_STYLE_USAGE(.POSITION.,#74);\n\
#76=PRESENTATION_STYLE_ASSIGNMENT((#75));\n\
#77=STYLED_ITEM('paint',(#76),#34);\n\
#99=FUTURE_RECORD('kept',#34);\n\
#78=STYLED_ITEM('line',(#76),#18);\n\
#79=STYLED_ITEM('point',(#76),#1);\n\
#90=GROUP('rootg','tag-root');\n\
#91=APPLIED_GROUP_ASSIGNMENT(#90,(#34,#18,#99));\n\
#92=GROUP('subg','tag-sub');\n\
#93=APPLIED_GROUP_ASSIGNMENT(#92,(#1));\n\
#94=GROUP_RELATIONSHIP('contains','desc',#90,#92);\n\
",
        );
        let file = parse_text(&text);
        assert_eq!(file.validation.properties.len(), 1);
        assert_eq!(file.metadata.surface_styles.len(), 1);
        let written = crate::write::write_mapped_document_step(
            &file,
            &Tolerances::spike(),
            &crate::write::StepWriteOptions::default(),
        )
        .unwrap();
        let back = parse_text(&written);
        assert!(back.unsupported.is_empty(), "{:?}", back.unsupported);
        assert_eq!(back.faces.len(), file.faces.len());
        assert_eq!(back.validation.properties.len(), 1);
        let property = &back.validation.properties[0];
        assert_eq!(property.items.len(), 2);
        assert_eq!(
            property.items[0].quantity,
            crate::validation::ValidationQuantity::VolumeMm3(1.0)
        );
        let definition = back.assembly().products[0].definition;
        assert_eq!(property.product_definition, Some(definition));
        let bodies = back
            .definition_bodies_with_sources(definition, &Tolerances::spike())
            .unwrap();
        assert_eq!(bodies.len(), 1);
        assert_eq!(
            back.body_labels(&bodies[0].source).face(FaceId(0)),
            Some("face34")
        );
        let body_groups = back.body_groups(&bodies[0].source);
        assert_eq!(body_groups.len(), 2);
        assert!(body_groups.iter().any(|group| group.name == "rootg"));
        assert!(body_groups.iter().any(|group| group.name == "subg"));
        let targets = back.pmi.attachment_targets(&bodies);
        assert_eq!(targets.len(), 1);
        assert_eq!(targets[0].topology, SourceTopology::Face(FaceId(0)));
        assert_eq!(back.metadata.surface_styles.len(), 1);
        assert_eq!(back.metadata.styled_items.len(), 3);
        let styled_targets: std::collections::BTreeSet<&str> = back
            .metadata
            .styled_items
            .iter()
            .filter_map(|record| back.entities.get(&record.item).map(|entity| entity.keyword))
            .collect();
        assert!(
            styled_targets.contains("advanced_face"),
            "{styled_targets:?}"
        );
        assert!(styled_targets.contains("line"), "{styled_targets:?}");
        assert!(
            styled_targets.contains("cartesian_point"),
            "{styled_targets:?}"
        );
        let styled_target = back.metadata.styled_items[0].item;
        assert_ne!(styled_target, 34);
        assert_eq!(
            back.entities
                .get(&styled_target)
                .map(|entity| entity.keyword),
            Some("advanced_face")
        );
        let unknown = back.entities.get(&99).expect("unknown raw record kept");
        assert_eq!(unknown.keyword, "future_record");
        assert_eq!(
            unknown.params.get(1),
            Some(&crate::parser::Param::Reference(styled_target))
        );
        let groups = back.document_groups();
        assert_eq!(groups.len(), 2);
        let root = groups
            .iter()
            .find(|group| group.id == 90)
            .expect("root group");
        assert_eq!(root.members.len(), 3);
        assert!(root.members.contains(&99));
        assert!(root.members.iter().any(|member| {
            back.entities
                .get(member)
                .is_some_and(|entity| entity.keyword == "advanced_face")
        }));
        assert!(root.members.iter().any(|member| {
            back.entities
                .get(member)
                .is_some_and(|entity| entity.keyword == "line")
        }));
        assert_eq!(root.children, vec![92]);
        let child = groups
            .iter()
            .find(|group| group.id == 92)
            .expect("child group");
        assert_eq!(child.parents, vec![90]);
        assert_eq!(back.group_descendants(90), vec![92]);
    }

    #[test]
    fn mapped_pmi_writer_maps_assembly_shape_aspects_to_child_definition() {
        let text = QUAD_SHELLS
            .replace(
                "#45=SHAPE_REPRESENTATION('SR',(#38),$);",
                "#45=SHAPE_REPRESENTATION('SR',(#38,#63),$);",
            )
            .replace(
                "ENDSEC;\nEND-ISO-10303-21;\n",
                "#60=CARTESIAN_POINT('',(0.,0.,0.));\n\
#61=DIRECTION('',(0.,0.,1.));\n\
#62=DIRECTION('',(1.,0.,0.));\n\
#63=AXIS2_PLACEMENT_3D('',#60,#61,#62);\n\
#64=PRODUCT('asm','Assembly','',());\n\
#65=PRODUCT_DEFINITION_FORMATION('','',#64);\n\
#66=PRODUCT_DEFINITION('design','',#65,$);\n\
#67=PRODUCT_DEFINITION_SHAPE('','',#66);\n\
#68=SHAPE_REPRESENTATION('',(#72),$);\n\
#69=SHAPE_DEFINITION_REPRESENTATION(#67,#68);\n\
#70=CARTESIAN_POINT('',(5.,0.,0.));\n\
#71=PRODUCT_DEFINITION_SHAPE('Placement','',#76);\n\
#72=AXIS2_PLACEMENT_3D('',#70,#61,#62);\n\
#73=ITEM_DEFINED_TRANSFORMATION('','',#63,#72);\n\
#74=( REPRESENTATION_RELATIONSHIP('','',#45,#68) REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#73) SHAPE_REPRESENTATION_RELATIONSHIP() );\n\
#75=CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#74,#71);\n\
#76=NEXT_ASSEMBLY_USAGE_OCCURRENCE('1','p1','',#66,#43,$);\n\
#47=CARTESIAN_POINT('',(0.,0.,0.));\n\
#48=SHAPE_ASPECT('','',#44,.T.);\n\
#49=GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#48,#47,#34);\n\
#50=( LENGTH_MEASURE_WITH_UNIT() MEASURE_REPRESENTATION_ITEM() MEASURE_WITH_UNIT(POSITIVE_LENGTH_MEASURE(50.),#51) REPRESENTATION_ITEM('nominal value') );\n\
#51=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#52=( PLANE_ANGLE_UNIT() NAMED_UNIT(*) SI_UNIT($,.RADIAN.) );\n\
#53=( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#51,#52)) REPRESENTATION_CONTEXT('C','3D') );\n\
#54=SHAPE_DIMENSION_REPRESENTATION('',(#50),#53);\n\
#55=DIMENSIONAL_SIZE(#48,'face size');\n\
#56=DIMENSIONAL_CHARACTERISTIC_REPRESENTATION(#55,#54);\n\
ENDSEC;\nEND-ISO-10303-21;\n",
            );
        let file = parse_text(&text);
        assert_eq!(file.assembly_root(), Some(66));
        let written = crate::write::write_mapped_pmi_step(
            &file,
            &Tolerances::spike(),
            &crate::write::StepWriteOptions::default(),
        )
        .unwrap();
        let back = parse_text(&written);
        assert!(back.unsupported.is_empty(), "{:?}", back.unsupported);
        let of_shape = back.pmi.shape_aspects[0]
            .of_shape
            .expect("shape aspect keeps a product definition shape");
        let definition = back
            .assembly()
            .product_definition_shapes
            .get(&of_shape)
            .copied()
            .expect("shape aspect points at a product definition shape");
        assert_eq!(
            back.product_of_definition(definition)
                .map(|product| product.name.as_str()),
            Some("Part One")
        );
        assert_ne!(Some(definition), back.assembly_root());
        let bodies = back
            .definition_bodies_with_sources(definition, &Tolerances::spike())
            .unwrap();
        let targets = back.pmi.attachment_targets(&bodies);
        assert_eq!(targets.len(), 1);
        assert_eq!(targets[0].topology, SourceTopology::Face(FaceId(0)));
    }

    #[test]
    fn definition_bodies_with_sources_map_step_topology_and_pmi_attachments() {
        let text = QUAD_SHELLS.replace(
            "ENDSEC;\nEND-ISO-10303-21;\n",
            "#47=CARTESIAN_POINT('',(0.,0.,0.));\n\
#48=SHAPE_ASPECT('','',#47,.T.);\n\
#49=GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#48,#47,#34);\n\
#50=( LENGTH_MEASURE_WITH_UNIT() MEASURE_REPRESENTATION_ITEM() MEASURE_WITH_UNIT(POSITIVE_LENGTH_MEASURE(50.),#51) REPRESENTATION_ITEM('nominal value') );\n\
#51=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#52=( PLANE_ANGLE_UNIT() NAMED_UNIT(*) SI_UNIT($,.RADIAN.) );\n\
#53=( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#51,#52)) REPRESENTATION_CONTEXT('C','3D') );\n\
#54=SHAPE_DIMENSION_REPRESENTATION('',(#50),#53);\n\
#55=DIMENSIONAL_SIZE(#48,'face size');\n\
#56=DIMENSIONAL_CHARACTERISTIC_REPRESENTATION(#55,#54);\n\
ENDSEC;\nEND-ISO-10303-21;\n",
        );
        let file = parse_text(&text);
        let bodies = file
            .definition_bodies_with_sources(43, &Tolerances::spike())
            .unwrap();
        assert_eq!(bodies.len(), 1);
        let mapped = &bodies[0];
        assert_eq!(mapped.source.item, 38);
        assert_eq!(
            mapped.source.find(34),
            Some(SourceTopology::Face(FaceId(0)))
        );
        assert_eq!(
            mapped.source.find(22),
            Some(SourceTopology::Edge(EdgeId(0)))
        );
        assert_eq!(
            mapped.source.find(5),
            Some(SourceTopology::Vertex(VertexId(0)))
        );
        assert_eq!(
            mapped.source.find(1),
            Some(SourceTopology::Vertex(VertexId(0)))
        );
        assert_eq!(mapped.source.point_id(VertexId(0)), Some(1));
        assert_eq!(
            mapped.source.find(35),
            Some(SourceTopology::Shell(ocad_topo::ShellId(0)))
        );
        assert_eq!(
            mapped.source.step_id(SourceTopology::Face(FaceId(0))),
            Some(34)
        );
        assert_eq!(mapped.source.find(999), None);
        let targets = file.pmi.attachment_targets(&bodies);
        assert_eq!(targets.len(), 1);
        assert_eq!(targets[0].shape_aspect, 48);
        assert_eq!(targets[0].identified_item, 34);
        assert_eq!(targets[0].body, 0);
        assert_eq!(targets[0].topology, SourceTopology::Face(FaceId(0)));

        let solid_text = QUAD_SHELLS.replace(
            "#38=SHELL_BASED_SURFACE_MODEL('',(#35));",
            "#38=MANIFOLD_SOLID_BREP('',#36);",
        );
        let solid_file = parse_text(&solid_text);
        let solid_bodies = solid_file
            .definition_bodies_with_sources(43, &Tolerances::spike())
            .unwrap();
        assert_eq!(solid_bodies.len(), 1);
        let source = &solid_bodies[0].source;
        assert_eq!(source.item, 38);
        assert_eq!(
            source.find(38),
            Some(SourceTopology::Solid(ocad_topo::SolidId(0)))
        );
        assert_eq!(
            source.find(36),
            Some(SourceTopology::Shell(ocad_topo::ShellId(0)))
        );
        assert_eq!(source.find(34), Some(SourceTopology::Face(FaceId(0))));
        assert_eq!(source.find(22), Some(SourceTopology::Edge(EdgeId(0))));
        assert_eq!(source.find(5), Some(SourceTopology::Vertex(VertexId(0))));
    }

    #[test]
    fn definition_and_representation_bodies_match_sourced_variants() {
        let file = parse_text(QUAD_SHELLS);
        let bodies = file.definition_bodies(43, &Tolerances::spike()).unwrap();
        let sourced = file
            .definition_bodies_with_sources(43, &Tolerances::spike())
            .unwrap();
        assert_eq!(bodies.len(), sourced.len());
        for (body, mapped) in bodies.iter().zip(&sourced) {
            assert_eq!(body.topo().len_faces(), mapped.body.topo().len_faces());
            assert_eq!(body.topo().len_solids(), mapped.body.topo().len_solids());
        }
        let bodies = file
            .representation_bodies(45, &Tolerances::spike())
            .unwrap();
        let sourced = file
            .representation_bodies_with_sources(45, &Tolerances::spike())
            .unwrap();
        assert_eq!(bodies.len(), sourced.len());
    }

    #[test]
    fn definition_bodies_builds_shape_representation_items() {
        let file = parse_text(QUAD_SHELLS);
        let bodies = file.definition_bodies(43, &Tolerances::spike()).unwrap();
        assert_eq!(bodies.len(), 1);
        assert_eq!(bodies[0].topo().len_faces(), 1);
        assert_eq!(bodies[0].topo().len_solids(), 0);
        let product = file.product_of_definition(43).unwrap();
        assert_eq!(product.identifier, "p1");
        assert_eq!(product.name, "Part One");
        assert_eq!(product.description, "desc");
    }

    fn body_bounds(body: &Body) -> (Point3<f64>, Point3<f64>) {
        let topo = body.topo();
        let mut min = Point3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
        let mut max = Point3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
        for i in 0..topo.len_vertices() {
            let p = body.point(VertexId(i as u32)).unwrap();
            min = min.inf(&p);
            max = max.sup(&p);
        }
        (min, max)
    }

    #[test]
    fn definition_bodies_instantiates_mapped_representation_bodies() {
        let text = QUAD_SHELLS
            .replace(
                "#45=SHAPE_REPRESENTATION('SR',(#38),$);\n",
                "#45=SHAPE_REPRESENTATION('SR',(#38),$);\n\
#50=AXIS2_PLACEMENT_3D('',#1,#9,#10);\n\
#51=REPRESENTATION_MAP(#50,#45);\n\
#52=CARTESIAN_POINT('',(10.,0.,0.));\n\
#53=AXIS2_PLACEMENT_3D('',#52,#9,#10);\n\
#54=MAPPED_ITEM('inst',#51,#53);\n\
#55=SHAPE_REPRESENTATION('ASM',(#54),$);\n",
            )
            .replace(
                "SHAPE_DEFINITION_REPRESENTATION(#44,#45)",
                "SHAPE_DEFINITION_REPRESENTATION(#44,#55)",
            );
        let file = parse_text(&text);
        let bodies = file.definition_bodies(43, &Tolerances::spike()).unwrap();
        assert_eq!(bodies.len(), 1);
        let sourced = file
            .definition_bodies_with_sources(43, &Tolerances::spike())
            .unwrap();
        assert_eq!(sourced.len(), 1);
        assert_eq!(
            sourced[0].source.find(34),
            Some(SourceTopology::Face(FaceId(0)))
        );
        let (min, max) = body_bounds(&bodies[0]);
        assert!((min - Point3::new(10.0, 0.0, 0.0)).norm() < 1e-9, "{min:?}");
        assert!((max - Point3::new(11.0, 1.0, 0.0)).norm() < 1e-9, "{max:?}");
        let (bound_min, bound_max) = file.definition_bounds(43).unwrap();
        assert!((bound_min - min).norm() < 1e-9, "{bound_min:?}");
        assert!((bound_max - max).norm() < 1e-9, "{bound_max:?}");
        let instantiated = file.instantiated_bodies(&Tolerances::spike()).unwrap();
        assert_eq!(instantiated.len(), 3);
        assert_eq!(
            instantiated
                .iter()
                .filter(|body| {
                    let (min, max) = body_bounds(body);
                    (min - Point3::new(10.0, 0.0, 0.0)).norm() < 1e-9
                        && (max - Point3::new(11.0, 1.0, 0.0)).norm() < 1e-9
                })
                .count(),
            1
        );
    }

    #[test]
    fn fallback_instantiation_applies_mapped_item_transforms() {
        let text = QUAD_SHELLS
            .replace("#39=SHELL_BASED_SURFACE_MODEL('',(#37));\n", "")
            .replace("#40=BREP_WITH_VOIDS('',#36,(#37));\n", "")
            .replace("#41=PRODUCT('p1','Part One','desc',());\n", "")
            .replace("#42=PRODUCT_DEFINITION_FORMATION('','',#41);\n", "")
            .replace("#43=PRODUCT_DEFINITION('','',#42,$);\n", "")
            .replace("#44=PRODUCT_DEFINITION_SHAPE('','',#43);\n", "")
            .replace("#46=SHAPE_DEFINITION_REPRESENTATION(#44,#45);\n", "")
            .replace(
                "#45=SHAPE_REPRESENTATION('SR',(#38),$);\n",
                "#45=SHAPE_REPRESENTATION('SR',(#38),$);\n\
#50=AXIS2_PLACEMENT_3D('',#1,#9,#10);\n\
#51=REPRESENTATION_MAP(#50,#45);\n\
#52=CARTESIAN_POINT('',(10.,0.,0.));\n\
#53=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',*,*,#52,2.,*);\n\
#54=MAPPED_ITEM('inst',#51,#53);\n\
#55=SHAPE_REPRESENTATION('ASM',(#54),$);\n",
            );
        let file = parse_text(&text);
        assert!(file.assembly.products.is_empty());
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
        let bodies = file.instantiated_bodies(&Tolerances::spike()).unwrap();
        assert_eq!(bodies.len(), 1);
        let (min, max) = body_bounds(&bodies[0]);
        assert!((min - Point3::new(10.0, 0.0, 0.0)).norm() < 1e-9, "{min:?}");
        assert!((max - Point3::new(12.0, 2.0, 0.0)).norm() < 1e-9, "{max:?}");
    }

    #[test]
    fn fallback_instantiation_maps_loose_geometric_sets() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=CARTESIAN_POINT('',(2.,0.,0.));\n\
#3=POLYLINE('',(#1,#2));\n\
#4=GEOMETRIC_CURVE_SET('',(#3));\n\
#5=SHAPE_REPRESENTATION('src',(#4),$);\n\
#6=DIRECTION('',(0.,0.,1.));\n\
#7=DIRECTION('',(1.,0.,0.));\n\
#8=AXIS2_PLACEMENT_3D('',#1,#6,#7);\n\
#9=REPRESENTATION_MAP(#8,#5);\n\
#10=CARTESIAN_POINT('',(5.,0.,0.));\n\
#11=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',*,*,#10,2.,*);\n\
#12=MAPPED_ITEM('inst',#9,#11);\n\
#13=SHAPE_REPRESENTATION('out',(#12),$);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        assert!(file.assembly.products.is_empty());
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
        let bodies = file.instantiated_bodies(&Tolerances::spike()).unwrap();
        assert_eq!(bodies.len(), 1);
        assert_eq!(bodies[0].topo().len_edges(), 1);
        let (min, max) = body_bounds(&bodies[0]);
        assert!((min - Point3::new(5.0, 0.0, 0.0)).norm() < 1e-9, "{min:?}");
        assert!((max - Point3::new(9.0, 0.0, 0.0)).norm() < 1e-9, "{max:?}");
    }

    #[test]
    fn scaled_mapped_item_scales_bodies_and_bounds() {
        let text = QUAD_SHELLS
            .replace(
                "#45=SHAPE_REPRESENTATION('SR',(#38),$);\n",
                "#45=SHAPE_REPRESENTATION('SR',(#38),$);\n\
#50=AXIS2_PLACEMENT_3D('',#1,#9,#10);\n\
#51=REPRESENTATION_MAP(#50,#45);\n\
#52=CARTESIAN_POINT('',(10.,0.,0.));\n\
#53=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',*,*,#52,2.,*);\n\
#54=MAPPED_ITEM('inst',#51,#53);\n\
#55=SHAPE_REPRESENTATION('ASM',(#54),$);\n",
            )
            .replace(
                "SHAPE_DEFINITION_REPRESENTATION(#44,#45)",
                "SHAPE_DEFINITION_REPRESENTATION(#44,#55)",
            );
        let file = parse_text(&text);
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
        let bodies = file.definition_bodies(43, &Tolerances::spike()).unwrap();
        assert_eq!(bodies.len(), 1);
        let (min, max) = body_bounds(&bodies[0]);
        assert!((min - Point3::new(10.0, 0.0, 0.0)).norm() < 1e-9, "{min:?}");
        assert!((max - Point3::new(12.0, 2.0, 0.0)).norm() < 1e-9, "{max:?}");
        let (bound_min, bound_max) = file.definition_bounds(43).unwrap();
        assert!(
            (bound_min - Point3::new(10.0, 0.0, 0.0)).norm() < 1e-9,
            "{bound_min:?}"
        );
        assert!(
            (bound_max - Point3::new(12.0, 2.0, 0.0)).norm() < 1e-9,
            "{bound_max:?}"
        );
    }

    #[test]
    fn nested_mapped_items_compose_placements() {
        let text = QUAD_SHELLS
            .replace(
                "#45=SHAPE_REPRESENTATION('SR',(#38),$);\n",
                "#45=SHAPE_REPRESENTATION('SR',(#38),$);\n\
#50=AXIS2_PLACEMENT_3D('',#1,#9,#10);\n\
#51=REPRESENTATION_MAP(#50,#45);\n\
#52=CARTESIAN_POINT('',(10.,0.,0.));\n\
#53=AXIS2_PLACEMENT_3D('',#52,#9,#10);\n\
#54=MAPPED_ITEM('inner',#51,#53);\n\
#55=SHAPE_REPRESENTATION('INNER',(#54),$);\n\
#56=REPRESENTATION_MAP(#50,#55);\n\
#57=CARTESIAN_POINT('',(0.,20.,0.));\n\
#58=DIRECTION('',(0.,1.,0.));\n\
#59=DIRECTION('',(0.,0.,1.));\n\
#60=AXIS2_PLACEMENT_3D('',#57,#59,#58);\n\
#61=MAPPED_ITEM('outer',#56,#60);\n\
#62=SHAPE_REPRESENTATION('ASM',(#61),$);\n",
            )
            .replace(
                "SHAPE_DEFINITION_REPRESENTATION(#44,#45)",
                "SHAPE_DEFINITION_REPRESENTATION(#44,#62)",
            );
        let file = parse_text(&text);
        let bodies = file.definition_bodies(43, &Tolerances::spike()).unwrap();
        assert_eq!(bodies.len(), 1);
        let (min, max) = body_bounds(&bodies[0]);
        assert!(
            (min - Point3::new(-1.0, 30.0, 0.0)).norm() < 1e-9,
            "{min:?}"
        );
        assert!((max - Point3::new(0.0, 31.0, 0.0)).norm() < 1e-9, "{max:?}");
        let (bound_min, bound_max) = file.definition_bounds(43).unwrap();
        assert!((bound_min - min).norm() < 1e-9, "{bound_min:?}");
        assert!((bound_max - max).norm() < 1e-9, "{bound_max:?}");
    }

    #[test]
    fn cyclic_mapped_representation_is_rejected() {
        let text = QUAD_SHELLS
            .replace(
                "#45=SHAPE_REPRESENTATION('SR',(#38),$);\n",
                "#45=SHAPE_REPRESENTATION('SR',(#38),$);\n\
#50=AXIS2_PLACEMENT_3D('',#1,#9,#10);\n\
#51=REPRESENTATION_MAP(#50,#55);\n\
#52=MAPPED_ITEM('cycle',#51,#50);\n\
#55=SHAPE_REPRESENTATION('CYCLE',(#52),$);\n",
            )
            .replace(
                "SHAPE_DEFINITION_REPRESENTATION(#44,#45)",
                "SHAPE_DEFINITION_REPRESENTATION(#44,#55)",
            );
        let file = parse_text(&text);
        let error = file
            .definition_bodies(43, &Tolerances::spike())
            .unwrap_err();
        assert!(matches!(
            error,
            BrepError::Rejected {
                entity: "mapped representation",
                ..
            }
        ));
        assert!(file.definition_bounds(43).is_none());
    }

    #[test]
    fn unresolved_mapping_transform_is_rejected_for_bodies() {
        let text = QUAD_SHELLS
            .replace(
                "#45=SHAPE_REPRESENTATION('SR',(#38),$);\n",
                "#45=SHAPE_REPRESENTATION('SR',(#38),$);\n\
#50=AXIS2_PLACEMENT_3D('',#1,#9,#10);\n\
#51=REPRESENTATION_MAP(#50,#45);\n\
#52=CARTESIAN_POINT('',(10.,0.,0.));\n\
#53=AXIS2_PLACEMENT_3D('',#52,#9,#10);\n\
#54=MAPPED_ITEM('inst',#51,#53);\n\
#55=SHAPE_REPRESENTATION('ASM',(#54),$);\n",
            )
            .replace(
                "SHAPE_DEFINITION_REPRESENTATION(#44,#45)",
                "SHAPE_DEFINITION_REPRESENTATION(#44,#55)",
            );
        let mut file = parse_text(&text);
        file.mappings.mapped_items[0].transform = None;
        let error = file
            .definition_bodies(43, &Tolerances::spike())
            .unwrap_err();
        assert!(matches!(
            error,
            BrepError::Rejected {
                entity: "mapped item",
                ..
            }
        ));
    }

    #[test]
    fn instantiated_bodies_supplements_unreferenced_records() {
        // The product chain only reaches the shell model in the shape
        // representation; the void solid and the oriented shell model stand
        // free, so they are appended in record order.
        let file = parse_text(QUAD_SHELLS);
        let bodies = file.instantiated_bodies(&Tolerances::spike()).unwrap();
        assert_eq!(bodies.len(), 3);
        let sheets = bodies
            .iter()
            .filter(|b| b.topo().len_solids() == 0 && b.topo().len_shells() == 1)
            .count();
        let voids = bodies
            .iter()
            .filter(|b| b.topo().len_solids() == 1 && b.topo().len_shells() == 2)
            .count();
        assert_eq!(sheets, 2);
        assert_eq!(voids, 1);
    }

    #[test]
    fn instantiated_bodies_does_not_duplicate_covered_records() {
        let text = QUAD_SHELLS.replace(
            "#45=SHAPE_REPRESENTATION('SR',(#38),$);\n",
            "#45=SHAPE_REPRESENTATION('SR',(#38,#39,#40),$);\n",
        );
        let file = parse_text(&text);
        let bodies = file.instantiated_bodies(&Tolerances::spike()).unwrap();
        assert_eq!(bodies.len(), 3);
        assert_eq!(
            bodies.iter().map(|b| b.topo().len_faces()).sum::<usize>(),
            3
        );
    }

    /// A face whose loop edges do not chain is kept: each translated edge is
    /// added to the wire without a connectivity check.
    #[test]
    fn disconnected_face_loop_is_accepted() {
        let text = QUAD_SHELLS.replace(
            "#30=EDGE_LOOP('',(#26,#27,#28,#29));\n",
            "#30=EDGE_LOOP('',(#26,#28));\n",
        );
        let file = parse_text(&text);
        let body = shell_model_body(&file, 38, &Tolerances::spike()).unwrap();
        assert_eq!(body.topo().len_faces(), 1);
        let loops = body.topo().face_loops(FaceId(0)).unwrap();
        assert_eq!(loops.len(), 1);
        assert_eq!(loops[0].uses.len(), 2);
    }

    /// A face bound missing from the file drops just that wire: the face is
    /// still built from its remaining bounds (an empty bound list leaves a
    /// loop-less face).
    #[test]
    fn missing_face_bound_is_skipped() {
        let text = QUAD_SHELLS.replace(
            "#34=ADVANCED_FACE('',(#31),#33,.T.);\n",
            "#34=ADVANCED_FACE('',(#31,#999),#33,.T.);\n",
        );
        let file = parse_text(&text);
        let body = shell_model_body(&file, 38, &Tolerances::spike()).unwrap();
        assert_eq!(body.topo().len_faces(), 1);
        assert_eq!(body.topo().face_loops(FaceId(0)).unwrap().len(), 1);

        let text = QUAD_SHELLS.replace(
            "#34=ADVANCED_FACE('',(#31),#33,.T.);\n",
            "#34=ADVANCED_FACE('',(#999),#33,.T.);\n",
        );
        let file = parse_text(&text);
        let body = shell_model_body(&file, 38, &Tolerances::spike()).unwrap();
        assert_eq!(body.topo().len_faces(), 1);
        assert!(body.topo().face_loops(FaceId(0)).unwrap().is_empty());
    }

    /// A solid whose records reference a missing vertex is dropped while
    /// the remaining bodies still build.
    #[test]
    fn solid_referencing_a_missing_vertex_is_skipped() {
        let text = QUAD_SHELLS
            .replace(
                "#45=SHAPE_REPRESENTATION('SR',(#38),$);\n",
                "#45=SHAPE_REPRESENTATION('SR',(#38,#76),$);\n",
            )
            .replace(
                "ENDSEC;\nEND-ISO-10303-21;\n",
                "#70=EDGE_CURVE('',#5,#888,#18,.T.);\n\
#71=ORIENTED_EDGE('',*,*,#70,.T.);\n\
#72=EDGE_LOOP('',(#71));\n\
#73=FACE_BOUND('',#72,.T.);\n\
#74=ADVANCED_FACE('',(#73),#33,.T.);\n\
#75=CLOSED_SHELL('',(#74));\n\
#76=MANIFOLD_SOLID_BREP('',#75);\n\
ENDSEC;\nEND-ISO-10303-21;\n",
            );
        let file = parse_text(&text);
        assert!(matches!(
            solid_body(&file, 76, &Tolerances::spike()),
            Err(BrepError::Missing(_))
        ));
        let bodies = file.instantiated_bodies(&Tolerances::spike()).unwrap();
        assert_eq!(bodies.len(), 3, "good bodies survive, bad solid skipped");
    }

    #[test]
    fn unbuildable_solid_does_not_contribute_definition_bounds() {
        let text = QUAD_SHELLS
            .replace(
                "#45=SHAPE_REPRESENTATION('SR',(#38),$);\n",
                "#45=SHAPE_REPRESENTATION('SR',(#76),$);\n",
            )
            .replace(
                "ENDSEC;\nEND-ISO-10303-21;\n",
                "#70=EDGE_CURVE('',#5,#888,#18,.T.);\n\
#71=ORIENTED_EDGE('',*,*,#70,.T.);\n\
#72=EDGE_LOOP('',(#71));\n\
#73=FACE_BOUND('',#72,.T.);\n\
#74=ADVANCED_FACE('',(#73),#33,.T.);\n\
#75=CLOSED_SHELL('',(#74));\n\
#76=MANIFOLD_SOLID_BREP('',#75);\n\
ENDSEC;\nEND-ISO-10303-21;\n",
            );
        let file = parse_text(&text);
        assert!(file.definition_bounds(43).is_none());
        assert!(
            file.definition_bodies(43, &Tolerances::spike())
                .unwrap()
                .is_empty()
        );
    }

    #[test]
    fn brep_with_voids_links_void_shells_to_the_solid() {
        let file = parse_text(QUAD_SHELLS);
        let body = solid_body(&file, 40, &Tolerances::spike()).unwrap();
        assert_eq!(body.topo().len_faces(), 1);
        assert_eq!(body.topo().len_shells(), 2);
        assert_eq!(body.topo().len_solids(), 1);
        let solid = body.solid(ocad_topo::SolidId(0)).unwrap();
        assert_eq!(solid.voids.len(), 1);
        assert_eq!(
            body.topo().shell_faces(solid.shell).unwrap()[0].sense,
            Sense::Forward
        );
        assert_eq!(
            body.topo().shell_faces(solid.voids[0]).unwrap()[0].sense,
            Sense::Reversed
        );
    }

    #[test]
    fn edge_geometry_dereferences_surface_curve_to_its_basis_curve() {
        let file = parse_text(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=CIRCLE('',#4,10.);\n\
#6=CARTESIAN_POINT('',(10.,0.,0.));\n\
#7=VERTEX_POINT('',#6);\n\
#8=CARTESIAN_POINT('',(0.,10.,0.));\n\
#9=VERTEX_POINT('',#8);\n\
#10=SURFACE_CURVE('',#5,(),.CURVE_3D.);\n\
#11=EDGE_CURVE('',#7,#9,#10,.T.);\n\
#12=BOUNDED_SURFACE_CURVE('',#5,(),.CURVE_3D.);\n\
#13=EDGE_CURVE('',#7,#9,#12,.T.);\n\
ENDSEC;\nEND-ISO-10303-21;\n",
        );
        for id in [11u64, 13] {
            let ec = file.edge_curves.iter().find(|e| e.id == id).unwrap();
            let assembled = assemble_edge(&file, ec, &Tolerances::spike()).unwrap();
            assert!(matches!(assembled.curve, Curve3::Circle(_)));
            assert!((assembled.range.0 - 0.0).abs() < 1e-12);
            assert!((assembled.range.1 - std::f64::consts::FRAC_PI_2).abs() < 1e-12);
            assert!(assembled.gap < 1e-12);
        }
    }

    #[test]
    fn trimmed_circle_edge_range_stays_inside_the_trim_window() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=CIRCLE('',#4,1.);\n\
#6=CARTESIAN_POINT('',(0.,-1.,0.));\n\
#7=VERTEX_POINT('',#6);\n\
#8=CARTESIAN_POINT('',(0.,1.,0.));\n\
#9=VERTEX_POINT('',#8);\n\
#10=TRIMMED_CURVE('',#5,(PARAMETER_VALUE(-1.5707963267948966)),(PARAMETER_VALUE(1.5707963267948966)),.T.,.PARAMETER.);\n\
#11=EDGE_CURVE('',#7,#9,#10,.T.);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        let ec = file.edge_curves.iter().find(|edge| edge.id == 11).unwrap();
        let assembled = assemble_edge(&file, ec, &Tolerances::spike()).unwrap();
        let start = 3.0 * std::f64::consts::FRAC_PI_2;
        let end = 5.0 * std::f64::consts::FRAC_PI_2;
        assert!(
            (assembled.range.0 - start).abs() < 1e-9 && (assembled.range.1 - end).abs() < 1e-9,
            "range {:?}",
            assembled.range
        );
        let middle = assembled
            .curve
            .point(0.5 * (assembled.range.0 + assembled.range.1))
            .unwrap();
        assert!(
            (middle - Point3::new(1.0, 0.0, 0.0)).norm() < 1e-9,
            "midpoint {middle:?}"
        );
        assert_eq!(assembled.start_vertex, 7);
        assert_eq!(assembled.end_vertex, 9);
        assert!(assembled.gap < 1e-9, "gap {}", assembled.gap);
    }

    #[test]
    fn an_edge_to_the_seam_of_a_closed_spline_keeps_its_own_arc() {
        let file = parse_text(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=CARTESIAN_POINT('',(4.,0.,0.));\n\
#3=CARTESIAN_POINT('',(0.,4.,0.));\n\
#4=VERTEX_POINT('',#1);\n\
#5=CARTESIAN_POINT('',(1.5,1.5,0.));\n\
#6=VERTEX_POINT('',#5);\n\
#7=B_SPLINE_CURVE_WITH_KNOTS('',3,(#1,#2,#3,#1),.UNSPECIFIED.,.F.,.F.,(4,4),(0.,1.),.UNSPECIFIED.);\n\
#8=EDGE_CURVE('',#6,#4,#7,.T.);\n\
#9=EDGE_CURVE('',#4,#6,#7,.T.);\n\
#10=CARTESIAN_POINT('',(0.001188,0.117612,0.));\n\
#11=VERTEX_POINT('',#10);\n\
#12=EDGE_CURVE('',#11,#4,#7,.T.);\n\
#13=EDGE_CURVE('',#4,#11,#7,.T.);\n\
ENDSEC;\nEND-ISO-10303-21;\n",
        );
        let range = |id: u64| {
            let ec = file.edge_curves.iter().find(|e| e.id == id).unwrap();
            assemble_edge(&file, ec, &Tolerances::spike())
                .unwrap()
                .range
        };
        let close = |a: (f64, f64), b: (f64, f64)| (a.0 - b.0).hypot(a.1 - b.1) < 1.0e-5;
        assert!(close(range(8), (0.5, 1.0)), "{:?}", range(8));
        assert!(close(range(9), (0.0, 0.5)), "{:?}", range(9));
        // Its other end may lie right by the seam, on the far side of it.
        assert!(close(range(12), (0.99, 1.0)), "{:?}", range(12));
        assert!(close(range(13), (0.0, 0.99)), "{:?}", range(13));
    }

    #[test]
    fn spline_edge_range_is_projected_from_its_vertices() {
        let file = parse_text(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=CARTESIAN_POINT('',(1.,0.,0.));\n\
#3=CARTESIAN_POINT('',(2.,0.,0.));\n\
#4=CARTESIAN_POINT('',(3.,0.,0.));\n\
#5=CARTESIAN_POINT('',(0.5,0.,0.));\n\
#6=VERTEX_POINT('',#5);\n\
#7=CARTESIAN_POINT('',(2.5,0.,0.));\n\
#8=VERTEX_POINT('',#7);\n\
#9=B_SPLINE_CURVE_WITH_KNOTS('',3,(#1,#2,#3,#4),.UNSPECIFIED.,.F.,.F.,(4,4),(0.,1.),.UNSPECIFIED.);\n\
#10=EDGE_CURVE('',#6,#8,#9,.T.);\n\
ENDSEC;\nEND-ISO-10303-21;\n",
        );
        let ec = file.edge_curves.iter().find(|e| e.id == 10).unwrap();
        let assembled = assemble_edge(&file, ec, &Tolerances::spike()).unwrap();
        assert!((assembled.range.0 - 1.0 / 6.0).abs() < 1e-5);
        assert!((assembled.range.1 - 5.0 / 6.0).abs() < 1e-5);
        assert!(assembled.gap < 1e-9);
    }
    #[test]
    fn pcurve_attaches_to_its_face_edge_and_maps_parameters() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=CARTESIAN_POINT('',(1.,0.,0.));\n\
#3=CARTESIAN_POINT('',(1.,1.,0.));\n\
#4=CARTESIAN_POINT('',(0.,1.,0.));\n\
#5=VERTEX_POINT('',#1);\n\
#6=VERTEX_POINT('',#2);\n\
#7=VERTEX_POINT('',#3);\n\
#8=VERTEX_POINT('',#4);\n\
#9=DIRECTION('',(0.,0.,1.));\n\
#10=DIRECTION('',(1.,0.,0.));\n\
#11=DIRECTION('',(0.,1.,0.));\n\
#12=DIRECTION('',(-1.,0.,0.));\n\
#13=DIRECTION('',(0.,-1.,0.));\n\
#14=VECTOR('',#10,1.);\n\
#15=VECTOR('',#11,1.);\n\
#16=VECTOR('',#12,1.);\n\
#17=VECTOR('',#13,1.);\n\
#18=LINE('',#1,#14);\n\
#19=LINE('',#2,#15);\n\
#20=LINE('',#3,#16);\n\
#21=LINE('',#4,#17);\n\
#22=EDGE_CURVE('',#5,#6,#18,.T.);\n\
#23=EDGE_CURVE('',#6,#7,#19,.T.);\n\
#24=EDGE_CURVE('',#7,#8,#20,.T.);\n\
#25=EDGE_CURVE('',#8,#5,#21,.T.);\n\
#26=ORIENTED_EDGE('',*,*,#22,.T.);\n\
#27=ORIENTED_EDGE('',*,*,#23,.T.);\n\
#28=ORIENTED_EDGE('',*,*,#24,.T.);\n\
#29=ORIENTED_EDGE('',*,*,#25,.T.);\n\
#30=EDGE_LOOP('',(#26,#27,#28,#29));\n\
#31=FACE_OUTER_BOUND('',#30,.T.);\n\
#32=AXIS2_PLACEMENT_3D('',#1,#9,#10);\n\
#33=PLANE('',#32);\n\
#34=ADVANCED_FACE('',(#31),#33,.T.);\n\
#35=CLOSED_SHELL('',(#34));\n\
#36=MANIFOLD_SOLID_BREP('',#35);\n\
#40=CARTESIAN_POINT('',(0.,0.));\n\
#41=DIRECTION('',(1.,0.));\n\
#42=VECTOR('',#41,1.);\n\
#43=LINE('',#40,#42);\n\
#44=DEFINITIONAL_REPRESENTATION('',(#43),$);\n\
#45=PCURVE('',#33,#44);\n\
#60=CARTESIAN_POINT('',(0.,1.));\n\
#61=DIRECTION('',(1.,0.));\n\
#62=VECTOR('',#61,1.);\n\
#63=LINE('',#60,#62);\n\
#64=DEFINITIONAL_REPRESENTATION('',(#63),$);\n\
#65=PCURVE('',#33,#64);\n\
#46=SURFACE_CURVE('',#18,(#45,#65),.PCURVE_S1.);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        // Rebuild the edge 22 geometry as a SURFACE_CURVE alias by adding a
        // duplicate edge entity that references #46.
        let mut amended = text.replace(
            "#22=EDGE_CURVE('',#5,#6,#18,.T.);",
            "#47=SURFACE_CURVE('',#18,(#45,#65),.PCURVE_S1.);\n#22=EDGE_CURVE('',#5,#6,#47,.T.);",
        );
        amended = amended.replace("#46=SURFACE_CURVE('',#18,(#45,#65),.PCURVE_S1.);\n", "");
        let file = parse_text(&amended);
        let body = solid_body(&file, 36, &Tolerances::spike()).unwrap();
        let face = FaceId(0);
        let edge = ocad_topo::EdgeId(0);
        assert_eq!(body.face_pcurves(face, edge).count(), 1);
        let pcurve = body.face_pcurve(face, edge).unwrap();
        assert_eq!(pcurve.sense, Some(Sense::Forward));
        let uv = body.edge_parameter_to_uv(face, edge, 0.25).unwrap();
        assert!((uv.x - 0.25).abs() < 1e-12 && uv.y.abs() < 1e-12);
        let uv_use = body
            .edge_parameter_to_uv_for_use(face, edge, Sense::Forward, 0.25)
            .unwrap();
        assert!((uv_use.x - 0.25).abs() < 1e-12 && uv_use.y.abs() < 1e-12);
        let mesh =
            ocad_tess::tessellate_body(&body, &ocad_tess::TessellationParams::new(0.05, 0.5))
                .unwrap();
        assert!(mesh.errors.is_empty(), "{:?}", mesh.errors);
        assert_eq!(mesh.faces[0].count, 2);
    }

    #[test]
    fn seam_pcurve_branch_selection_follows_direction_and_location() {
        use ocad_geom::{Curve2, Line2};
        let vertical = |x: f64, dy: f64| {
            Curve2::Line(Line2::try_new(Point2::new(x, 0.0), Vector2::new(0.0, dy)).unwrap())
        };
        let a = vertical(0.0, 1.0);
        let b = vertical(6.0, 1.0);
        assert_eq!(select_forward_seam(&a, &b, (0.0, 1.0)), Some(2));
        let down_a = vertical(0.0, -1.0);
        let down_b = vertical(6.0, -1.0);
        assert_eq!(select_forward_seam(&down_a, &down_b, (0.0, 1.0)), Some(1));
        let horizontal = |y: f64| {
            Curve2::Line(Line2::try_new(Point2::new(0.0, y), Vector2::new(1.0, 0.0)).unwrap())
        };
        let h_a = horizontal(0.0);
        let h_b = horizontal(6.0);
        assert_eq!(select_forward_seam(&h_a, &h_b, (0.0, 1.0)), Some(1));
    }

    #[test]
    fn offset_pcurve_scales_uniformly_and_rejects_anisotropic_axes() {
        let basis = Curve2::Circle(
            Circle2::try_new(Point2::origin(), Vector2::new(1.0, 0.0), None, 5.0).unwrap(),
        );
        let offset = Curve2::Offset(Box::new(OffsetCurve2 {
            basis,
            distance: 10.0,
        }));
        let scaled = scale_pcurve(&offset, 2.0, 2.0, (0.0, std::f64::consts::TAU)).unwrap();
        let Curve2::Offset(out) = &scaled else {
            panic!("expected offset pcurve");
        };
        assert!((out.distance - 20.0).abs() < 1e-12);
        let p = scaled.point(0.0);
        assert!((p.x - 30.0).abs() < 1e-9 && p.y.abs() < 1e-9, "{p:?}");
        assert!(scale_pcurve(&offset, 2.0, 3.0, (0.0, std::f64::consts::TAU)).is_none());
    }

    #[test]
    fn pcurve_unit_scaling_follows_the_surface_parameterization() {
        use ocad_geom::Line2;
        let line =
            Curve2::Line(Line2::try_new(Point2::new(1.0, 2.0), Vector2::new(1.0, 0.0)).unwrap());
        let scaled = scale_pcurve(&line, 2.0, 3.0, (0.0, 2.0)).unwrap();
        // A line re-bases onto the edge range: one unit of its own
        // parameter covers `per_param` = |(uf*dx, vf*dy)| = 2 range units,
        // so the range end sits at parameter 1 of the carrier.
        let q0 = scaled.point(0.0);
        let q2 = scaled.point(2.0);
        assert!((q0.x - 2.0).abs() < 1e-12 && (q0.y - 6.0).abs() < 1e-12);
        assert!((q2.x - 4.0).abs() < 1e-12 && (q2.y - 6.0).abs() < 1e-12);
        // The re-based span walks linearly in between.
        let q1 = scaled.point(1.0);
        assert!((q1.x - 3.0).abs() < 1e-12 && (q1.y - 6.0).abs() < 1e-12);

        let circle = Curve2::Circle(
            Circle2::try_new(Point2::new(1.0, 1.0), Vector2::new(1.0, 0.0), None, 2.0).unwrap(),
        );
        let scaled = scale_pcurve(&circle, 3.0, 3.0, (0.0, 1.0)).unwrap();
        let Curve2::Circle(c) = scaled else {
            panic!("uniform plane scaling keeps a circle");
        };
        assert!((c.center().x - 3.0).abs() < 1e-12 && (c.radius() - 6.0).abs() < 1e-12);

        // Anisotropic scaling of an axis-aligned circle becomes an ellipse.
        let scaled = scale_pcurve(&circle, 2.0, 4.0, (0.0, 1.0)).unwrap();
        match scaled {
            Curve2::Ellipse(e) => {
                assert!((e.center().x - 2.0).abs() < 1e-12);
                assert!((e.major_radius() - 4.0).abs() < 1e-12);
                assert!((e.minor_radius() - 8.0).abs() < 1e-12);
            }
            other => panic!("expected ellipse, got {other:?}"),
        }
    }

    #[test]
    fn a_bare_line_pcurve_rebases_onto_the_edge_range() {
        use ocad_geom::Line2;
        // An arc-length line keeps its file-unit parameter, so attaching it
        // to a millimetre edge divides the range by the scaled direction's
        // millimetres-per-parameter; evaluating the file parameterization at
        // millimetre values and scaling again would 25.4x overshoot.
        let line =
            Curve2::Line(Line2::try_new(Point2::new(0.0, 0.0), Vector2::new(0.0, 1.0)).unwrap());
        let scaled = scale_pcurve(&line, 25.4, 25.4, (0.0, 50.8)).unwrap();
        let mid = scaled.point(25.4);
        assert!(
            mid.x.abs() < 1e-9 && (mid.y - 25.4).abs() < 1e-9,
            "mid {mid:?}"
        );
        let end = scaled.point(50.8);
        assert!(
            end.x.abs() < 1e-9 && (end.y - 50.8).abs() < 1e-9,
            "end {end:?}"
        );
    }

    #[test]
    fn a_segment_pcurve_rebases_onto_the_edge_range() {
        // The degree-1 segment standing in for a magnitude-two line walks
        // its extent over the unit knots; attaching moves its own poles onto
        // the edge range with the axis scale.
        let controls = vec![
            Vector4::new(0.0, 0.0, 0.0, 1.0),
            Vector4::new(0.0, 2.0, 0.0, 1.0),
        ];
        let segment = BSplineCurve::try_new(1, vec![0.0, 0.0, 1.0, 1.0], controls).unwrap();
        let scaled = scale_pcurve(&Curve2::Spline(segment), 25.4, 25.4, (0.0, 50.8)).unwrap();
        let end = scaled.point(50.8);
        assert!(
            end.x.abs() < 1e-9 && (end.y - 50.8).abs() < 1e-9,
            "end {end:?}"
        );
    }

    #[test]
    fn a_trimmed_segment_pcurve_rebases_its_window_onto_the_edge_range() {
        // TRIMMED of a magnitude-two line, window 0.25..0.75 of the extent:
        // the attached span walks the scaled window endpoints (not the full
        // extent re-knotted onto the window) and the trim values land on the
        // range ends.
        let controls = vec![
            Vector4::new(0.0, 0.0, 0.0, 1.0),
            Vector4::new(2.0, 0.0, 0.0, 1.0),
        ];
        let segment = BSplineCurve::try_new(1, vec![0.0, 0.0, 1.0, 1.0], controls).unwrap();
        let trimmed = Curve2::Trimmed(Box::new(TrimmedCurve2 {
            basis: Curve2::Spline(segment),
            u1: 0.25,
            u2: 0.75,
            sense: true,
        }));
        let scaled = scale_pcurve(&trimmed, 2.0, 2.0, (4.0, 8.0)).unwrap();
        let Curve2::Trimmed(out) = &scaled else {
            panic!("expected a trimmed wrapper, got {scaled:?}");
        };
        assert!((out.u1 - 4.0).abs() < 1e-9 && (out.u2 - 8.0).abs() < 1e-9);
        let start = scaled.point(4.0);
        assert!(
            (start.x - 1.0).abs() < 1e-9 && start.y.abs() < 1e-9,
            "start {start:?}"
        );
        let end = scaled.point(8.0);
        assert!(
            (end.x - 3.0).abs() < 1e-9 && end.y.abs() < 1e-9,
            "end {end:?}"
        );
        // A reversed window keeps the mapped order.
        let reversed = Curve2::Trimmed(Box::new(TrimmedCurve2 {
            basis: {
                let controls = vec![
                    Vector4::new(0.0, 0.0, 0.0, 1.0),
                    Vector4::new(2.0, 0.0, 0.0, 1.0),
                ];
                Curve2::Spline(
                    BSplineCurve::try_new(1, vec![0.0, 0.0, 1.0, 1.0], controls).unwrap(),
                )
            },
            u1: 0.75,
            u2: 0.25,
            sense: false,
        }));
        let scaled = scale_pcurve(&reversed, 2.0, 2.0, (4.0, 8.0)).unwrap();
        let Curve2::Trimmed(out) = &scaled else {
            panic!("expected a trimmed wrapper, got {scaled:?}");
        };
        assert!((out.u1 - 8.0).abs() < 1e-9 && (out.u2 - 4.0).abs() < 1e-9);
    }

    #[test]
    fn a_trimmed_line_pcurve_rebases_its_window_onto_the_edge_range() {
        use ocad_geom::Line2;
        // TRIMMED of an arc-length line: the window parameters are file
        // lengths, so the span evaluates the line at the window ends.
        let line =
            Curve2::Line(Line2::try_new(Point2::new(0.0, 0.0), Vector2::new(0.0, 1.0)).unwrap());
        let trimmed = Curve2::Trimmed(Box::new(TrimmedCurve2 {
            basis: line,
            u1: 0.25,
            u2: 0.75,
            sense: true,
        }));
        let scaled = scale_pcurve(&trimmed, 2.0, 2.0, (4.0, 8.0)).unwrap();
        let start = scaled.point(4.0);
        assert!(
            (start.y - 0.5).abs() < 1e-9 && start.x.abs() < 1e-9,
            "start {start:?}"
        );
        let end = scaled.point(8.0);
        assert!(
            (end.y - 1.5).abs() < 1e-9 && end.x.abs() < 1e-9,
            "end {end:?}"
        );
    }

    /// Same-parameter cross-check: every attached pcurve evaluated at edge
    /// parameters must land on the 3D edge through the face surface. Returns
    /// how many pcurve uses were checked.
    fn assert_pcurves_follow_their_edges(body: &Body) -> usize {
        let mut checked = 0usize;
        for fi in 0..body.topo().len_faces() {
            let face = FaceId(fi as u32);
            let geometry = body.face(face).unwrap();
            for lp in body.topo().face_loops(face).unwrap() {
                for use_ in &lp.uses {
                    let Some(_) = body.face_pcurve_for_use(face, use_.edge, use_.sense) else {
                        continue;
                    };
                    let edge = body.edge(use_.edge).unwrap();
                    if edge.degenerated {
                        continue;
                    }
                    checked += 1;
                    const STEPS: usize = 8;
                    for k in 0..=STEPS {
                        let t =
                            edge.range.0 + (edge.range.1 - edge.range.0) * k as f64 / STEPS as f64;
                        let p3 = edge.curve.point(t).unwrap();
                        let uv = body
                            .edge_parameter_to_uv_for_use(face, use_.edge, use_.sense, t)
                            .unwrap();
                        let q3 = geometry.surface.point(uv.x, uv.y).unwrap();
                        let d = (q3 - p3).norm();
                        assert!(
                            d <= 1e-6,
                            "face {fi} edge {} t {t}: uv {uv:?} -> {q3}, 3d {p3}",
                            use_.edge.0
                        );
                    }
                }
            }
        }
        checked
    }

    #[test]
    fn pcurves_follow_their_edges_across_faces() {
        // The seam fixture with its pcurves reachable: the seam branches
        // (magnitude-two lines), a unit-magnitude seam line, and a
        // trimmed-circle cap all have to land on their 3D edges.
        let rewired = CYLINDER_INCH_DEGREE_SEAM
            .replace(
                "#36=EDGE_CURVE('',#29,#31,#34,.T.);\n",
                "#36=EDGE_CURVE('',#29,#31,#71,.T.);\n",
            )
            .replace(
                "#37=EDGE_CURVE('',#29,#29,#26,.T.);\n",
                "#37=EDGE_CURVE('',#29,#29,#86,.T.);\n",
            );
        let body = solid_body(&parse_text(&rewired), 58, &Tolerances::spike()).unwrap();
        assert!(assert_pcurves_follow_their_edges(&body) >= 3);

        let unit_line = rewired.replace("#62=VECTOR('',#61,2.);", "#62=VECTOR('',#61,1.);");
        let body = solid_body(&parse_text(&unit_line), 58, &Tolerances::spike()).unwrap();
        assert!(assert_pcurves_follow_their_edges(&body) >= 3);

        let trimmed = rewired.replace(
            "#84=DEFINITIONAL_REPRESENTATION('',(#83),#68);\n",
            "#87=TRIMMED_CURVE('',#83,(PARAMETER_VALUE(0.)),(PARAMETER_VALUE(360.)),.T.,.PARAMETER.);\n#84=DEFINITIONAL_REPRESENTATION('',(#87),#68);\n",
        );
        let body = solid_body(&parse_text(&trimmed), 58, &Tolerances::spike()).unwrap();
        assert!(assert_pcurves_follow_their_edges(&body) >= 3);
    }

    // A one-inch-radius, two-inch-tall cylinder whose plane angle unit is
    // DEGREE: the seam edge carries two seam pcurves (u = 0 and u = 360
    // degrees), the rims and caps carry circle pcurves, every length is
    // authored in inches. The whole chain runs on file text only: parse,
    // build, then consume the pcurves in tessellation.
    pub(crate) const CYLINDER_INCH_DEGREE_SEAM: &str = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#2=DIMENSIONAL_EXPONENTS(1.,0.,0.,0.,0.,0.,0.);\n\
#3=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(25.4),#1);\n\
#4=( CONVERSION_BASED_UNIT('INCH',#3) LENGTH_UNIT() NAMED_UNIT(#2) );\n\
#5=( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) );\n\
#6=( NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT() );\n\
#7=DIMENSIONAL_EXPONENTS(0.,0.,0.,0.,0.,0.,0.);\n\
#8=PLANE_ANGLE_MEASURE_WITH_UNIT(PLANE_ANGLE_MEASURE(0.017453292519943295),#5);\n\
#9=( CONVERSION_BASED_UNIT('DEGREE',#8) NAMED_UNIT(#7) PLANE_ANGLE_UNIT() );\n\
#10=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(3.937007874015748E-9),#4,'distance_accuracy_value','confusion accuracy');\n\
#11=( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#10)) GLOBAL_UNIT_ASSIGNED_CONTEXT((#4,#9,#6)) REPRESENTATION_CONTEXT('','3D') );\n\
#20=CARTESIAN_POINT('',(0.,0.,0.));\n\
#21=DIRECTION('',(0.,0.,1.));\n\
#22=DIRECTION('',(1.,0.,0.));\n\
#23=AXIS2_PLACEMENT_3D('',#20,#21,#22);\n\
#24=CARTESIAN_POINT('',(0.,0.,2.));\n\
#25=AXIS2_PLACEMENT_3D('',#24,#21,#22);\n\
#26=CIRCLE('',#23,1.);\n\
#27=CIRCLE('',#25,1.);\n\
#28=CARTESIAN_POINT('',(1.,0.,0.));\n\
#29=VERTEX_POINT('',#28);\n\
#30=CARTESIAN_POINT('',(1.,0.,2.));\n\
#31=VERTEX_POINT('',#30);\n\
#32=CARTESIAN_POINT('',(1.,0.,0.));\n\
#33=VECTOR('',#21,2.);\n\
#34=LINE('',#32,#33);\n\
#36=EDGE_CURVE('',#29,#31,#34,.T.);\n\
#37=EDGE_CURVE('',#29,#29,#26,.T.);\n\
#38=EDGE_CURVE('',#31,#31,#27,.T.);\n\
#39=ORIENTED_EDGE('',*,*,#37,.T.);\n\
#40=ORIENTED_EDGE('',*,*,#36,.T.);\n\
#41=ORIENTED_EDGE('',*,*,#38,.F.);\n\
#42=ORIENTED_EDGE('',*,*,#36,.F.);\n\
#43=EDGE_LOOP('',(#39,#40,#41,#42));\n\
#44=FACE_OUTER_BOUND('',#43,.T.);\n\
#45=CYLINDRICAL_SURFACE('',#23,1.);\n\
#46=ADVANCED_FACE('',(#44),#45,.T.);\n\
#47=ORIENTED_EDGE('',*,*,#37,.F.);\n\
#48=EDGE_LOOP('',(#47));\n\
#49=FACE_OUTER_BOUND('',#48,.T.);\n\
#50=PLANE('',#23);\n\
#51=ADVANCED_FACE('',(#49),#50,.T.);\n\
#52=ORIENTED_EDGE('',*,*,#38,.T.);\n\
#53=EDGE_LOOP('',(#52));\n\
#54=FACE_OUTER_BOUND('',#53,.T.);\n\
#55=PLANE('',#25);\n\
#56=ADVANCED_FACE('',(#54),#55,.T.);\n\
#57=CLOSED_SHELL('',(#46,#51,#56));\n\
#58=MANIFOLD_SOLID_BREP('',#57);\n\
#60=CARTESIAN_POINT('',(0.,0.));\n\
#61=DIRECTION('',(0.,1.));\n\
#62=VECTOR('',#61,2.);\n\
#63=LINE('',#60,#62);\n\
#64=DEFINITIONAL_REPRESENTATION('',(#63),#68);\n\
#65=CARTESIAN_POINT('',(360.,0.));\n\
#66=LINE('',#65,#62);\n\
#67=DEFINITIONAL_REPRESENTATION('',(#66),#68);\n\
#68=( GEOMETRIC_REPRESENTATION_CONTEXT(2) GLOBAL_UNIT_ASSIGNED_CONTEXT((#4,#9)) REPRESENTATION_CONTEXT('','2D SPACE') );\n\
#69=PCURVE('',#45,#64);\n\
#70=PCURVE('',#45,#67);\n\
#71=SURFACE_CURVE('',#34,(#69,#70),.PCURVE_S1.);\n\
#80=CARTESIAN_POINT('',(0.,0.));\n\
#81=DIRECTION('',(1.,0.));\n\
#82=AXIS2_PLACEMENT_2D('',#80,#81);\n\
#83=CIRCLE('',#82,1.);\n\
#84=DEFINITIONAL_REPRESENTATION('',(#83),#68);\n\
#85=PCURVE('',#50,#84);\n\
#86=SURFACE_CURVE('',#26,(#85),.PCURVE_S1.);\n\
ENDSEC;\nEND-ISO-10303-21;\n";

    #[test]
    fn an_inch_degree_cylinder_consumes_seam_pcurves_end_to_end() {
        // The seam edge rides its surface curve, so the two seam pcurves are
        // reachable from the file text alone.
        let text = CYLINDER_INCH_DEGREE_SEAM
            .replace(
                "#36=EDGE_CURVE('',#29,#31,#34,.T.);\n",
                "#36=EDGE_CURVE('',#29,#31,#71,.T.);\n",
            )
            .replace(
                "#37=EDGE_CURVE('',#29,#29,#26,.T.);\n",
                "#37=EDGE_CURVE('',#29,#29,#86,.T.);\n",
            );
        let file = parse_text(&text);
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
        assert!((file.units.length_to_mm - 25.4).abs() < 1e-9);
        let angle = file.units.angle_to_rad;
        assert!((angle - std::f64::consts::PI / 180.0).abs() < 1e-12);

        let body = solid_body(&file, 58, &Tolerances::spike()).unwrap();
        assert_eq!(body.topo().len_faces(), 3);
        let (bottom, side) = {
            let mut bottom = None;
            let mut side = None;
            for fi in 0..body.topo().len_faces() {
                let id = FaceId(fi as u32);
                let geometry = body.face(id).unwrap();
                match geometry.surface {
                    Surface::Cylinder(_) => side = Some(id),
                    Surface::Plane(_)
                        if geometry.surface.point(0.0, 0.0).unwrap().z.abs() < 1e-9 =>
                    {
                        bottom = Some(id);
                    }
                    _ => {}
                }
            }
            (bottom.unwrap(), side.unwrap())
        };
        // The seam edge is the side face's only use with distinct ends.
        let seam = body
            .topo()
            .face_loops(side)
            .unwrap()
            .iter()
            .flat_map(|lp| &lp.uses)
            .map(|u| u.edge)
            .find(|&e| {
                let geometry = body.edge(e).unwrap();
                !geometry.degenerated && body.topo().edge_start(e) != body.topo().edge_end(e)
            })
            .unwrap();

        // Both seam branches attached: the Forward use rides u = 0, the
        // Reversed use rides u = 2 pi (360 degrees scaled), v in millimetres.
        let geometry = body.edge(seam).unwrap();
        let mid = 0.5 * (geometry.range.0 + geometry.range.1);
        let forward = body
            .edge_parameter_to_uv_for_use(side, seam, Sense::Forward, mid)
            .unwrap();
        let reversed = body
            .edge_parameter_to_uv_for_use(side, seam, Sense::Reversed, mid)
            .unwrap();
        let tau = std::f64::consts::TAU;
        assert!(
            ((reversed.x - forward.x).abs() - tau).abs() < 1e-9,
            "reversed seam uv {reversed:?} vs forward {forward:?}"
        );
        assert!(
            (forward.y - 25.4).abs() < 1e-9,
            "forward seam v {forward:?}"
        );
        assert!(
            (reversed.y - 25.4).abs() < 1e-9,
            "reversed seam v {reversed:?}"
        );

        // The cap's circle pcurve is present and scaled to millimetres.
        let bottom_rim = {
            let loops = body.topo().face_loops(bottom).unwrap();
            loops[0].uses[0].edge
        };
        let uv = body
            .edge_parameter_to_uv_for_use(
                bottom,
                bottom_rim,
                Sense::Forward,
                std::f64::consts::FRAC_PI_2,
            )
            .unwrap();
        assert!(
            (uv.x - 0.0).abs() < 1e-9 && (uv.y - 25.4).abs() < 1e-9,
            "bottom rim uv {uv:?}"
        );

        // The full chain: tessellation consumes the pcurve UVs, stays on the
        // cylinder, and the solid area matches the closed form.
        let mesh = ocad_tess::tessellate_body(&body, &ocad_tess::TessellationParams::new(0.1, 0.5))
            .unwrap();
        assert!(mesh.errors.is_empty(), "{:?}", mesh.errors);
        for v in &mesh.vertices {
            let r = (v[0] * v[0] + v[1] * v[1]).sqrt();
            assert!((r - 25.4).abs() < 0.2, "vertex radius {r} at {v:?}");
            assert!((-1e-9..=50.8 + 1e-9).contains(&v[2]), "vertex z {v:?}");
        }
        let mut area = 0.0;
        for tri in &mesh.triangles {
            let p: Vec<nalgebra::Point3<f64>> = tri
                .iter()
                .map(|&i| nalgebra::Point3::from(mesh.vertices[i as usize]))
                .collect();
            area += 0.5 * (p[1] - p[0]).cross(&(p[2] - p[0])).norm();
        }
        let exact = tau * 25.4 * 50.8 + 2.0 * std::f64::consts::PI * 25.4 * 25.4;
        assert!(
            (area - exact).abs() / exact < 0.02,
            "area {area} vs exact {exact}"
        );
    }

    /// An `OFFSET_SURFACE` maps with its distance in millimetres and its
    /// basis resolved (nested offsets recurse), the face carries the offset
    /// into the kernel, and the `self_intersect` flag stays unread.
    #[test]
    fn offset_surfaces_map_with_unit_distances_and_nested_bases() {
        let text = CYLINDER_INCH_DEGREE_SEAM
            .replace(
                "#46=ADVANCED_FACE('',(#44),#45,.T.);\n",
                "#90=OFFSET_SURFACE('',#45,0.5,.F.);\n\
#91=OFFSET_SURFACE('',#90,1.,.T.);\n\
#46=ADVANCED_FACE('',(#44),#91,.T.);\n",
            )
            .replace("#69=PCURVE('',#45,#64);\n", "#69=PCURVE('',#91,#64);\n")
            .replace("#70=PCURVE('',#45,#67);\n", "#70=PCURVE('',#91,#67);\n");
        let file = parse_text(&text);
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
        // Both offsets mapped, distances converted from inches, flags dropped.
        match file.model.surface(90) {
            Some(MappedSurface::Offset { basis, distance }) => {
                assert_eq!(*basis, 45);
                assert!((distance - 12.7).abs() < 1e-9, "distance {distance}");
            }
            other => panic!("expected mapped offset, got {other:?}"),
        }
        match file.model.surface(91) {
            Some(MappedSurface::Offset { basis, distance }) => {
                assert_eq!(*basis, 90);
                assert!((distance - 25.4).abs() < 1e-9, "distance {distance}");
            }
            other => panic!("expected mapped nested offset, got {other:?}"),
        }

        let body = solid_body(&file, 58, &Tolerances::spike()).unwrap();
        assert_eq!(body.topo().len_faces(), 3);
        let side = (0..body.topo().len_faces())
            .map(|fi| FaceId(fi as u32))
            .find(|id| matches!(body.face(*id).unwrap().surface, Surface::Offset(_)))
            .expect("offset side face");
        let surface = body.face(side).unwrap().surface.clone();
        let Surface::Offset(offset) = &surface else {
            unreachable!("checked above")
        };
        // Nested: cylinder 25.4 + 12.7 + 25.4 along the outward normal.
        let p = surface.point(0.0, 0.0).unwrap();
        assert!((p.x - 63.5).abs() < 1e-9, "offset sample {p}");
        assert!((offset.distance - 25.4).abs() < 1e-9);
        // The outer offset's basis is the inner offset over the cylinder.
        let Surface::Offset(inner) = &offset.basis else {
            panic!("nested basis should resolve to the inner offset");
        };
        assert!((inner.distance - 12.7).abs() < 1e-9);
        let Surface::Cylinder(basis) = &inner.basis else {
            panic!("inner basis should resolve to the cylinder");
        };
        assert!((basis.radius() - 25.4).abs() < 1e-9);
    }

    #[test]
    fn offset_surface_replica_builds_and_round_trips() {
        let text = CYLINDER_INCH_DEGREE_SEAM
            .replace(
                "#46=ADVANCED_FACE('',(#44),#45,.T.);\n",
                "#90=OFFSET_SURFACE('',#45,0.5,.F.);\n\
#91=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',*,*,#20,*,*);\n\
#92=SURFACE_REPLICA('',#90,#91);\n\
#46=ADVANCED_FACE('',(#44),#92,.T.);\n",
            )
            .replace("#69=PCURVE('',#45,#64);\n", "#69=PCURVE('',#92,#64);\n")
            .replace("#70=PCURVE('',#45,#67);\n", "#70=PCURVE('',#92,#67);\n");
        let file = parse_text(&text);
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
        let body = solid_body(&file, 58, &Tolerances::spike()).unwrap();
        assert_eq!(body.topo().len_faces(), 3);
        let side = (0..body.topo().len_faces())
            .map(|fi| FaceId(fi as u32))
            .find(|id| matches!(body.face(*id).unwrap().surface, Surface::Offset(_)))
            .expect("offset replica side face");
        let surface = body.face(side).unwrap().surface.clone();
        let Surface::Offset(offset) = &surface else {
            unreachable!("checked above")
        };
        assert!((offset.distance - 12.7).abs() < 1e-9, "{}", offset.distance);
        let Surface::Cylinder(basis) = &offset.basis else {
            panic!("offset basis should be a cylinder");
        };
        assert!((basis.radius() - 25.4).abs() < 1e-9);
        let written =
            crate::write::write_step(&[&body], &crate::write::StepWriteOptions::default()).unwrap();
        assert!(written.contains("OFFSET_SURFACE('"), "{written}");
        let back = parse_text(&written);
        assert!(back.unsupported.is_empty(), "{:?}", back.unsupported);
        let bodies = back.instantiated_bodies(&Tolerances::spike()).unwrap();
        assert_eq!(bodies.len(), 1);
        let back_surface = (0..bodies[0].topo().len_faces())
            .map(|fi| FaceId(fi as u32))
            .find_map(|face| match &bodies[0].face(face).unwrap().surface {
                surface @ Surface::Offset(_) => Some(surface.clone()),
                _ => None,
            })
            .expect("roundtrip offset surface");
        for (u, v) in [(0.0, 0.0), (1.3, 12.7), (std::f64::consts::PI, 25.4)] {
            let pa = surface.point(u, v).unwrap();
            let pb = back_surface.point(u, v).unwrap();
            assert!(
                (pa - pb).norm() < 1e-9,
                "offset sample ({u},{v}): {pa} vs {pb}"
            );
        }
    }

    /// A body whose face rides an offset surface writes the
    /// `OFFSET_SURFACE` record over its basis and reads back to the same
    /// geometry: distance, basis, pcurve carriers and samples agree.
    #[test]
    fn an_offset_surface_face_writes_and_round_trips() {
        let text = CYLINDER_INCH_DEGREE_SEAM
            .replace(
                "#46=ADVANCED_FACE('',(#44),#45,.T.);\n",
                "#90=OFFSET_SURFACE('',#45,0.5,.F.);\n#46=ADVANCED_FACE('',(#44),#90,.T.);\n",
            )
            .replace("#69=PCURVE('',#45,#64);\n", "#69=PCURVE('',#90,#64);\n")
            .replace("#70=PCURVE('',#45,#67);\n", "#70=PCURVE('',#90,#67);\n");
        let file = parse_text(&text);
        let body = solid_body(&file, 58, &Tolerances::spike()).unwrap();
        let original_side = (0..body.topo().len_faces())
            .map(|fi| FaceId(fi as u32))
            .find(|id| matches!(body.face(*id).unwrap().surface, Surface::Offset(_)))
            .expect("offset side face");
        // Facts captured before the body moves into the writer.
        let original = body.face(original_side).unwrap().surface.clone();
        let Surface::Offset(expected) = &original else {
            panic!("original side must be an offset");
        };
        let expected_distance = expected.distance;
        let Surface::Cylinder(expected_basis) = &expected.basis else {
            panic!("original basis must be a cylinder");
        };

        let part = crate::write::StepPart {
            body,
            name: String::new(),
            colour: None,
            transparency: None,
            labels: Default::default(),
            groups: Default::default(),
            source: None,
            face_colours: BTreeMap::new(),
            hidden_faces: BTreeSet::new(),
            edge_colours: BTreeMap::new(),
            hidden_edges: BTreeSet::new(),
            hidden: false,
        };
        let out =
            crate::write::write_parts(&[part], &crate::write::StepWriteOptions::default()).unwrap();
        assert!(
            out.contains("OFFSET_SURFACE('"),
            "writer dropped the offset:\n{out}"
        );

        let back = parse_text(&out);
        assert!(
            back.unsupported.is_empty(),
            "own output must re-read cleanly: {:?}",
            back.unsupported
        );
        let solid = back.solids[0].id;
        let body_back = solid_body(&back, solid, &Tolerances::spike()).unwrap();
        assert_eq!(body_back.topo().len_faces(), 3);
        let side_back = (0..body_back.topo().len_faces())
            .map(|fi| FaceId(fi as u32))
            .find(|id| matches!(body_back.face(*id).unwrap().surface, Surface::Offset(_)))
            .expect("offset side face after roundtrip");
        let back_surface = body_back.face(side_back).unwrap().surface.clone();
        let Surface::Offset(actual) = &back_surface else {
            panic!("roundtrip side must stay an offset");
        };
        assert!((expected_distance - actual.distance).abs() < 1e-9);
        let Surface::Cylinder(actual_basis) = &actual.basis else {
            panic!("roundtrip basis must stay a cylinder");
        };
        assert!((expected_basis.radius() - actual_basis.radius()).abs() < 1e-9);
        assert!((expected_basis.origin() - actual_basis.origin()).norm() < 1e-9);
        for (u, v) in [(0.0, 0.0), (1.3, 12.7), (std::f64::consts::PI, 25.4)] {
            let pa = original.point(u, v).unwrap();
            let pb = back_surface.point(u, v).unwrap();
            assert!(
                (pa - pb).norm() < 1e-9,
                "offset sample ({u},{v}): {pa} vs {pb}"
            );
        }
    }

    #[test]
    fn a_trimmed_two_d_pcurve_scales_its_trim_values() {
        // The bottom cap's pcurve is a TRIMMED_CURVE of the cap circle with
        // parameter trims 0 and 360 degrees; the trim values must land in
        // radians (0..tau) after the file's plane-angle scaling.
        let text = CYLINDER_INCH_DEGREE_SEAM
            .replace(
                "#36=EDGE_CURVE('',#29,#31,#34,.T.);\n",
                "#36=EDGE_CURVE('',#29,#31,#71,.T.);\n",
            )
            .replace(
                "#37=EDGE_CURVE('',#29,#29,#26,.T.);\n",
                "#37=EDGE_CURVE('',#29,#29,#86,.T.);\n",
            )
            .replace(
                "#84=DEFINITIONAL_REPRESENTATION('',(#83),#68);\n",
                "#87=TRIMMED_CURVE('',#83,(PARAMETER_VALUE(0.)),(PARAMETER_VALUE(360.)),.T.,.PARAMETER.);\n#84=DEFINITIONAL_REPRESENTATION('',(#87),#68);\n",
            );
        let file = parse_text(&text);
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
        let body = solid_body(&file, 58, &Tolerances::spike()).unwrap();
        let bottom = (0..body.topo().len_faces())
            .map(|fi| FaceId(fi as u32))
            .find(|&id| {
                matches!(body.face(id).unwrap().surface, Surface::Plane(_))
                    && body
                        .face(id)
                        .unwrap()
                        .surface
                        .point(0.0, 0.0)
                        .unwrap()
                        .z
                        .abs()
                        < 1e-9
            })
            .unwrap();
        let rim = body.topo().face_loops(bottom).unwrap()[0].uses[0].edge;
        let pcurve = body.face_pcurve(bottom, rim).unwrap();
        let Curve2::Trimmed(trimmed) = &pcurve.curve else {
            panic!("expected a trimmed pcurve, got {:?}", pcurve.curve);
        };
        assert!((trimmed.u1 - 0.0).abs() < 1e-9);
        assert!(
            (trimmed.u2 - std::f64::consts::TAU).abs() < 1e-6,
            "u2 {}",
            trimmed.u2
        );
        // Half the rim sits at (-R, 0) in the cap's parameter plane.
        let uv = body
            .edge_parameter_to_uv_for_use(bottom, rim, Sense::Forward, std::f64::consts::PI)
            .unwrap();
        assert!(
            (uv.x + 25.4).abs() < 1e-9 && uv.y.abs() < 1e-9,
            "rim uv at pi {uv:?}"
        );
        let mesh = ocad_tess::tessellate_body(&body, &ocad_tess::TessellationParams::new(0.1, 0.5))
            .unwrap();
        assert!(mesh.errors.is_empty(), "{:?}", mesh.errors);
    }

    #[test]
    fn a_same_sense_false_seam_stays_aligned_with_its_pcurves() {
        // EDGE_CURVE same_sense = .F. on the seam: the topology keeps its
        // vertices and the pcurve UVs must keep v = 0 at the bottom vertex.
        let text = CYLINDER_INCH_DEGREE_SEAM.replace(
            "#36=EDGE_CURVE('',#29,#31,#34,.T.);\n",
            "#36=EDGE_CURVE('',#29,#31,#71,.F.);\n",
        );
        let file = parse_text(&text);
        assert!(file.unsupported.is_empty(), "{:?}", file.unsupported);
        let body = solid_body(&file, 58, &Tolerances::spike()).unwrap();
        let side = (0..body.topo().len_faces())
            .map(|fi| FaceId(fi as u32))
            .find(|&id| matches!(body.face(id).unwrap().surface, Surface::Cylinder(_)))
            .unwrap();
        let seam = body
            .topo()
            .face_loops(side)
            .unwrap()
            .iter()
            .flat_map(|lp| &lp.uses)
            .map(|u| u.edge)
            .find(|&e| body.topo().edge_start(e) != body.topo().edge_end(e))
            .unwrap();
        let geometry = body.edge(seam).unwrap();
        eprintln!(
            "DBG range {:?} p0 {:?} p1 {:?}",
            geometry.range,
            geometry.curve.point(geometry.range.0),
            geometry.curve.point(geometry.range.1)
        );
        let pc = body.face_pcurve(side, seam).unwrap();
        eprintln!(
            "DBG pcurve range {:?} c0 {:?} c1 {:?}",
            pc.range,
            pc.curve.point(pc.range.0),
            pc.curve.point(pc.range.1)
        );
        // Parameter 0 still sits at the bottom vertex.
        let p0 = geometry.curve.point(geometry.range.0).unwrap();
        assert!((p0.x - 25.4).abs() < 1e-9 && p0.y.abs() < 1e-9 && p0.z.abs() < 1e-9);
        let uv0 = body
            .edge_parameter_to_uv_for_use(side, seam, Sense::Forward, geometry.range.0)
            .unwrap();
        assert!(uv0.y.abs() < 1e-9, "uv at the bottom vertex {uv0:?}");
        let uv1 = body
            .edge_parameter_to_uv_for_use(side, seam, Sense::Forward, geometry.range.1)
            .unwrap();
        assert!((uv1.y - 50.8).abs() < 1e-9, "uv at the top vertex {uv1:?}");
        let mesh = ocad_tess::tessellate_body(&body, &ocad_tess::TessellationParams::new(0.1, 0.5))
            .unwrap();
        assert!(mesh.errors.is_empty(), "{:?}", mesh.errors);
    }

    /// A sheet face bounded by a conic edge (parabola, and the hyperbola
    /// twin) reads with the closed-form edge range, writes its conic
    /// record back, and the round trip reproduces the edge geometry and
    /// the attached pcurve samples.
    #[test]
    fn conic_edges_read_write_and_round_trip() {
        let cases: Vec<(&str, String, ocad_geom::Curve2)> = vec![
            {
                let conic3 = ocad_geom::Parabola3::try_new(
                    nalgebra::Point3::origin(),
                    nalgebra::Vector3::new(0.0, 0.0, 1.0),
                    1.0,
                )
                .unwrap();
                // Trims -2..2 (the parameter is the Y offset).
                let a = conic3.point(-2.0);
                let b = conic3.point(2.0);
                let text = format!(
                    "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=PLANE('',#4);\n\
#6=PARABOLA('',#4,1.);\n\
#7=CARTESIAN_POINT('',({:?},{:?},0.));\n\
#8=VERTEX_POINT('',#7);\n\
#9=CARTESIAN_POINT('',({:?},{:?},0.));\n\
#10=VERTEX_POINT('',#9);\n\
#11=CARTESIAN_POINT('',({:?},{:?},0.));\n\
#12=DIRECTION('',(0.,1.,0.));\n\
#13=VECTOR('',#12,4.);\n\
#14=LINE('',#11,#13);\n\
#15=EDGE_CURVE('',#8,#10,#31,.T.);\n\
#16=EDGE_CURVE('',#10,#8,#14,.T.);\n\
#17=ORIENTED_EDGE('',*,*,#15,.T.);\n\
#18=ORIENTED_EDGE('',*,*,#16,.T.);\n\
#19=EDGE_LOOP('',(#17,#18));\n\
#20=FACE_OUTER_BOUND('',#19,.T.);\n\
#21=ADVANCED_FACE('',(#20),#5,.T.);\n\
#22=OPEN_SHELL('',(#21));\n\
#23=SHELL_BASED_SURFACE_MODEL('',(#22));\n\
#24=AXIS2_PLACEMENT_2D('',#25,#26);\n\
#25=CARTESIAN_POINT('',(0.,0.));\n\
#26=DIRECTION('',(1.,0.));\n\
#27=PARABOLA('',#24,1.);\n\
#28=DEFINITIONAL_REPRESENTATION('',(#27),#29);\n\
#30=PCURVE('',#5,#28);\n\
#31=SURFACE_CURVE('',#6,(#30),.PCURVE_S1.);\n\
ENDSEC;\nEND-ISO-10303-21;\n",
                    a.x, a.y, b.x, b.y, a.x, a.y
                );
                (
                    "parabola",
                    text,
                    ocad_geom::Curve2::Parabola(
                        ocad_geom::Parabola2::try_new(
                            nalgebra::Point2::origin(),
                            nalgebra::Vector2::new(1.0, 0.0),
                            1.0,
                        )
                        .unwrap(),
                    ),
                )
            },
            {
                let conic3 = ocad_geom::Hyperbola3::try_new(
                    nalgebra::Point3::origin(),
                    nalgebra::Vector3::new(1.0, 0.0, 0.0),
                    nalgebra::Vector3::new(0.0, 1.0, 0.0),
                    1.0,
                    1.0,
                )
                .unwrap();
                // Trims -1..1 in hyperbolic angle.
                let a = conic3.point(-1.0);
                let b = conic3.point(1.0);
                let text = format!(
                    "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=PLANE('',#4);\n\
#6=HYPERBOLA('',#4,1.,1.);\n\
#7=CARTESIAN_POINT('',({:?},{:?},0.));\n\
#8=VERTEX_POINT('',#7);\n\
#9=CARTESIAN_POINT('',({:?},{:?},0.));\n\
#10=VERTEX_POINT('',#9);\n\
#11=CARTESIAN_POINT('',({:?},{:?},0.));\n\
#12=DIRECTION('',(0.,1.,0.));\n\
#13=VECTOR('',#12,{:?});\n\
#14=LINE('',#11,#13);\n\
#15=EDGE_CURVE('',#8,#10,#31,.T.);\n\
#16=EDGE_CURVE('',#10,#8,#14,.T.);\n\
#17=ORIENTED_EDGE('',*,*,#15,.T.);\n\
#18=ORIENTED_EDGE('',*,*,#16,.T.);\n\
#19=EDGE_LOOP('',(#17,#18));\n\
#20=FACE_OUTER_BOUND('',#19,.T.);\n\
#21=ADVANCED_FACE('',(#20),#5,.T.);\n\
#22=OPEN_SHELL('',(#21));\n\
#23=SHELL_BASED_SURFACE_MODEL('',(#22));\n\
#24=AXIS2_PLACEMENT_2D('',#25,#26);\n\
#25=CARTESIAN_POINT('',(0.,0.));\n\
#26=DIRECTION('',(1.,0.));\n\
#27=HYPERBOLA('',#24,1.,1.);\n\
#28=DEFINITIONAL_REPRESENTATION('',(#27),#29);\n\
#30=PCURVE('',#5,#28);\n\
#31=SURFACE_CURVE('',#6,(#30),.PCURVE_S1.);\n\
ENDSEC;\nEND-ISO-10303-21;\n",
                    a.x,
                    a.y,
                    b.x,
                    b.y,
                    a.x,
                    a.y,
                    b.y - a.y
                );
                (
                    "hyperbola",
                    text,
                    ocad_geom::Curve2::Hyperbola(
                        ocad_geom::Hyperbola2::try_new(
                            nalgebra::Point2::origin(),
                            nalgebra::Vector2::new(1.0, 0.0),
                            Some(nalgebra::Vector2::new(0.0, 1.0)),
                            1.0,
                            1.0,
                        )
                        .unwrap(),
                    ),
                )
            },
        ];
        for (name, text, expected_pcurve) in cases {
            let file = parse_text(&text);
            assert!(
                file.unsupported.is_empty(),
                "{name}: unsupported {:?}",
                file.unsupported
            );
            let body = shell_body(&file, 22, &Tolerances::spike()).unwrap();
            assert_eq!(body.topo().len_faces(), 1, "{name}");
            let face = FaceId(0);
            let conic_edge = body
                .topo()
                .face_loops(face)
                .unwrap()
                .iter()
                .flat_map(|lp| &lp.uses)
                .map(|u| u.edge)
                .find(|&e| {
                    matches!(
                        body.edge(e).unwrap().curve,
                        Curve3::Parabola(_) | Curve3::Hyperbola(_)
                    )
                })
                .unwrap_or_else(|| panic!("{name}: conic edge missing"));
            let geometry = body.edge(conic_edge).unwrap();
            // The closed-form inverse lands the range ends on the vertices.
            for t in [geometry.range.0, geometry.range.1] {
                let p = geometry.curve.point(t).unwrap();
                let distance = (0..body.topo().len_vertices())
                    .filter_map(|vi| body.point(ocad_topo::VertexId(vi as u32)).ok())
                    .map(|v| (v - p).norm())
                    .fold(f64::INFINITY, f64::min);
                assert!(
                    distance < 1e-9,
                    "{name}: range end {t} at {p} misses a vertex by {distance}"
                );
            }
            // Facts captured before the body moves into the writer.
            let edge_range = geometry.range;
            let edge_samples: Vec<nalgebra::Point3<f64>> = (0..=8)
                .map(|s| {
                    let t = edge_range.0 + (edge_range.1 - edge_range.0) * s as f64 / 8.0;
                    nalgebra::Point3::from(geometry.curve.point(t).unwrap())
                })
                .collect();
            // The pcurve attached through the SURFACE_CURVE keeps the same
            // conic carrier over the same parameters.
            let pcurve = body.face_pcurve(face, conic_edge).unwrap();
            let matches_carrier = match (&pcurve.curve, &expected_pcurve) {
                (Curve2::Parabola(a), ocad_geom::Curve2::Parabola(b)) => {
                    (a.focal() - b.focal()).abs() < 1e-12
                        && (a.vertex() - b.vertex()).norm() < 1e-12
                }
                (Curve2::Hyperbola(a), ocad_geom::Curve2::Hyperbola(b)) => {
                    (a.major_radius() - b.major_radius()).abs() < 1e-12
                        && (a.minor_radius() - b.minor_radius()).abs() < 1e-12
                        && (a.center() - b.center()).norm() < 1e-12
                }
                _ => false,
            };
            assert!(matches_carrier, "{name}: pcurve carrier mismatch");
            assert!(
                (pcurve.range.0 - edge_range.0).abs() < 1e-9
                    && (pcurve.range.1 - edge_range.1).abs() < 1e-9,
                "{name}: pcurve range {:?} vs edge {:?}",
                pcurve.range,
                edge_range
            );

            // Write and read back: the conic record survives.
            let out = crate::write::write_parts(
                &[crate::write::StepPart {
                    body,
                    name: String::new(),
                    colour: None,
                    transparency: None,
                    labels: Default::default(),
                    groups: Default::default(),
                    source: None,
                    face_colours: BTreeMap::new(),
                    hidden_faces: BTreeSet::new(),
                    edge_colours: BTreeMap::new(),
                    hidden_edges: BTreeSet::new(),
                    hidden: false,
                }],
                &crate::write::StepWriteOptions::default(),
            )
            .unwrap();
            let wanted = match expected_pcurve {
                ocad_geom::Curve2::Parabola(_) => "PARABOLA('',#",
                _ => "HYPERBOLA('',#",
            };
            assert!(
                out.contains(wanted),
                "{name}: writer dropped the conic:\n{out}"
            );
            let back = parse_text(&out);
            assert!(
                back.unsupported.is_empty(),
                "{name}: own output re-read with {:?}",
                back.unsupported
            );
            let model = back.shell_models[0].id;
            let body_back = shell_model_body(&back, model, &Tolerances::spike()).unwrap();
            let conic_back = body_back
                .topo()
                .face_loops(FaceId(0))
                .unwrap()
                .iter()
                .flat_map(|lp| &lp.uses)
                .map(|u| u.edge)
                .find(|&e| {
                    matches!(
                        body_back.edge(e).unwrap().curve,
                        Curve3::Parabola(_) | Curve3::Hyperbola(_)
                    )
                })
                .unwrap_or_else(|| panic!("{name}: conic edge lost in roundtrip"));
            let geometry_back = body_back.edge(conic_back).unwrap();
            assert!(
                (geometry_back.range.0 - edge_range.0).abs() < 1e-9
                    && (geometry_back.range.1 - edge_range.1).abs() < 1e-9,
                "{name}: range {:?} vs {:?}",
                geometry_back.range,
                edge_range
            );
            for (s, pa) in edge_samples.iter().enumerate() {
                let t = edge_range.0 + (edge_range.1 - edge_range.0) * s as f64 / 8.0;
                let pb = geometry_back.curve.point(t).unwrap();
                assert!((pa - pb).norm() < 1e-9, "{name}: sample {t}: {pa} vs {pb}");
            }
        }
    }

    #[test]
    fn csg_primitives_and_boolean_results_evaluate_into_bodies() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#2=( PLANE_ANGLE_UNIT() NAMED_UNIT(*) SI_UNIT($,.RADIAN.) );\n\
#3=( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2)) REPRESENTATION_CONTEXT('C','3D') );\n\
#10=CARTESIAN_POINT('',(0.,0.,0.));\n\
#11=DIRECTION('',(0.,0.,1.));\n\
#12=AXIS1_PLACEMENT('',#10,#11);\n\
#13=RIGHT_CIRCULAR_CYLINDER('a',#12,2.,1.);\n\
#14=CARTESIAN_POINT('',(0.,0.,-1.));\n\
#15=AXIS1_PLACEMENT('',#14,#11);\n\
#16=RIGHT_CIRCULAR_CYLINDER('b',#15,4.,0.5);\n\
#17=BOOLEAN_RESULT('cut',.DIFFERENCE.,#13,#16);\n\
#18=CARTESIAN_POINT('',(0.,0.,5.));\n\
#19=AXIS1_PLACEMENT('',#18,#11);\n\
#20=RIGHT_CIRCULAR_CONE('frustum',#19,4.,1.,0.4636476090008061);\n\
#21=CARTESIAN_POINT('',(0.,0.,0.));\n\
#22=AXIS1_PLACEMENT('',#21,#11);\n\
#23=RIGHT_CIRCULAR_CONE('apex',#22,1.,0.,0.7853981633974483);\n\
#24=CARTESIAN_POINT('',(0.,0.,0.));\n\
#25=DIRECTION('',(1.,0.,0.));\n\
#26=AXIS1_PLACEMENT('',#24,#25);\n\
#27=RIGHT_CIRCULAR_CYLINDER('x',#26,2.,1.);\n\
#30=PRODUCT('p','P','',());\n\
#31=PRODUCT_DEFINITION_FORMATION('','',#30);\n\
#32=PRODUCT_DEFINITION('','',#31,$);\n\
#33=PRODUCT_DEFINITION_SHAPE('','',#32);\n\
#34=SHAPE_REPRESENTATION('SR',(#17),$);\n\
#35=SHAPE_DEFINITION_REPRESENTATION(#33,#34);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        let t = Tolerances::spike();
        let volume =
            |body: &Body| ocad_topoalgo::solid_volume(body, ocad_topo::SolidId(0), &t).unwrap();

        let cylinder = csg_body(&file, 13, &t).unwrap().expect("cylinder body");
        assert!((volume(&cylinder) - 2.0 * std::f64::consts::PI).abs() < 1e-6);

        let cone = csg_body(&file, 20, &t).unwrap().expect("cone body");
        let expected_cone = std::f64::consts::PI * 4.0 / 3.0 * (9.0 + 3.0 + 1.0);
        assert!((volume(&cone) - expected_cone).abs() < 1e-6);

        let rotated = csg_body(&file, 27, &t).unwrap().expect("rotated cylinder");
        assert!((volume(&rotated) - 2.0 * std::f64::consts::PI).abs() < 1e-6);
        let (min, max) = body_bounds(&rotated);
        assert!((min - Point3::new(0.0, 0.0, -1.0)).norm() < 1e-9, "{min:?}");
        assert!((max - Point3::new(2.0, 0.0, -1.0)).norm() < 1e-9, "{max:?}");

        let apex = csg_body(&file, 23, &t).unwrap().expect("apex cone body");
        let expected_apex = std::f64::consts::PI / 3.0;
        assert!((volume(&apex) - expected_apex).abs() < 1e-6);
        let (min, max) = body_bounds(&apex);
        assert!((min - Point3::new(0.0, 0.0, -1.0)).norm() < 1e-9, "{min:?}");
        assert!((max - Point3::new(1.0, 0.0, 0.0)).norm() < 1e-9, "{max:?}");

        let cut = csg_body(&file, 17, &t).unwrap().expect("cut body");
        let expected_cut = 1.5 * std::f64::consts::PI;
        assert!((volume(&cut) - expected_cut).abs() < 1e-6);

        let bodies = file.definition_bodies(32, &t).unwrap();
        assert_eq!(bodies.len(), 1);
        assert!((volume(&bodies[0]) - expected_cut).abs() < 1e-6);
        let (min, max) = file.definition_bounds(32).unwrap();
        assert!(
            (min - Point3::new(-1.0, -1.0, 0.0)).norm() < 1e-9,
            "{min:?}"
        );
        assert!((max - Point3::new(1.0, 1.0, 2.0)).norm() < 1e-9, "{max:?}");
    }

    #[test]
    fn csg_remaining_primitives_and_half_space_clipping_evaluate() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#2=( PLANE_ANGLE_UNIT() NAMED_UNIT(*) SI_UNIT($,.RADIAN.) );\n\
#3=( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2)) REPRESENTATION_CONTEXT('C','3D') );\n\
#10=CARTESIAN_POINT('',(1.,2.,3.));\n\
#11=SPHERE('ball',2.,#10);\n\
#12=CARTESIAN_POINT('',(10.,0.,0.));\n\
#13=DIRECTION('',(0.,0.,1.));\n\
#14=DIRECTION('',(1.,0.,0.));\n\
#15=AXIS2_PLACEMENT_3D('',#12,#13,#14);\n\
#16=BLOCK('block',#15,2.,3.,4.);\n\
#17=CARTESIAN_POINT('',(0.,0.,0.));\n\
#18=AXIS2_PLACEMENT_3D('',#17,#13,#14);\n\
#19=RIGHT_ANGULAR_WEDGE('wedge',#18,4.,3.,2.,1.);\n\
#20=AXIS1_PLACEMENT('',#17,#13);\n\
#21=TORUS('ring',#20,3.,1.);\n\
#22=CARTESIAN_POINT('',(0.,0.,2.));\n\
#23=AXIS2_PLACEMENT_3D('',#22,#13,#14);\n\
#24=PLANE('',#23);\n\
#25=HALF_SPACE_SOLID('top',#24,.F.);\n\
#26=BOOLEAN_RESULT('clip',.INTERSECTION.,#16,#25);\n\
#27=BOX_DOMAIN(#17,2.,2.,4.);\n\
#28=BOXED_HALF_SPACE('boxed',#24,.F.,#27);\n\
#29=CARTESIAN_POINT('',(0.,0.,0.));\n\
#30=AXIS2_PLACEMENT_3D('',#29,#13,#14);\n\
#31=PLANE('',#30);\n\
#32=HALF_SPACE_SOLID('plane',#31,.F.);\n\
#33=CARTESIAN_POINT('',(20.,0.,-2.));\n\
#34=AXIS2_PLACEMENT_3D('',#33,#13,#14);\n\
#35=BLOCK('cube',#34,2.,2.,5.);\n\
#36=BOOLEAN_RESULT('half',.INTERSECTION.,#35,#32);\n\
#37=BOOLEAN_RESULT('other_half',.DIFFERENCE.,#35,#32);\n\
#38=BOOLEAN_RESULT('union_half',.UNION.,#35,#32);\n\
#39=HALF_SPACE_SOLID('neg',#31,.T.);\n\
#40=BOOLEAN_RESULT('neg_half',.INTERSECTION.,#35,#39);\n\
#50=PRODUCT('p','P','',());\n\
#51=PRODUCT_DEFINITION_FORMATION('','',#50);\n\
#52=PRODUCT_DEFINITION('','',#51,$);\n\
#53=PRODUCT_DEFINITION_SHAPE('','',#52);\n\
#54=SHAPE_REPRESENTATION('SR',(#11,#16,#19,#21),$);\n\
#55=SHAPE_DEFINITION_REPRESENTATION(#53,#54);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        let t = Tolerances::spike();
        let volume =
            |body: &Body| ocad_topoalgo::solid_volume(body, ocad_topo::SolidId(0), &t).unwrap();

        let sphere = csg_body(&file, 11, &t).unwrap().expect("sphere body");
        let expected_sphere = 4.0 / 3.0 * std::f64::consts::PI * 8.0;
        assert!((volume(&sphere) - expected_sphere).abs() < 1e-5);

        let block = csg_body(&file, 16, &t).unwrap().expect("block body");
        assert!((volume(&block) - 24.0).abs() < 1e-6);
        let (min, max) = body_bounds(&block);
        assert!((min - Point3::new(10.0, 0.0, 0.0)).norm() < 1e-9, "{min:?}");
        assert!((max - Point3::new(12.0, 3.0, 4.0)).norm() < 1e-9, "{max:?}");

        let wedge = csg_body(&file, 19, &t).unwrap().expect("wedge body");
        assert!((volume(&wedge) - 12.0).abs() < 1e-6);

        let torus = csg_body(&file, 21, &t).unwrap().expect("torus body");
        let expected_torus = 2.0 * std::f64::consts::PI * std::f64::consts::PI * 3.0;
        assert!((volume(&torus) - expected_torus).abs() < 1e-5);

        let boxed = csg_body(&file, 28, &t).unwrap().expect("boxed half-space");
        assert!((volume(&boxed) - 8.0).abs() < 1e-6);

        let clip = csg_body(&file, 26, &t).unwrap().expect("clipped block");
        assert!((volume(&clip) - 12.0).abs() < 1e-5);

        let half = csg_body(&file, 36, &t).unwrap().expect("half cube");
        assert!((volume(&half) - 12.0).abs() < 1e-5);
        let other = csg_body(&file, 37, &t).unwrap().expect("other half cube");
        assert!((volume(&other) - 8.0).abs() < 1e-5);
        let negative = csg_body(&file, 40, &t)
            .unwrap()
            .expect("negative half cube");
        assert!((volume(&negative) - 8.0).abs() < 1e-5);

        assert!(csg_body(&file, 25, &t).unwrap().is_none());
        assert!(csg_body(&file, 38, &t).unwrap().is_none());

        let bodies = file.definition_bodies(52, &t).unwrap();
        assert_eq!(bodies.len(), 4);
        let (min, max) = file.definition_bounds(52).unwrap();
        assert!(
            (min - Point3::new(-4.0, -4.0, -1.0)).norm() < 1e-9,
            "{min:?}"
        );
        assert!((max - Point3::new(12.0, 4.0, 5.0)).norm() < 1e-9, "{max:?}");
    }

    #[test]
    fn polyhedral_csg_primitives_evaluate_with_expected_volumes() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#2=( PLANE_ANGLE_UNIT() NAMED_UNIT(*) SI_UNIT($,.RADIAN.) );\n\
#3=( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2)) REPRESENTATION_CONTEXT('C','3D') );\n\
#10=CARTESIAN_POINT('',(0.,0.,0.));\n\
#11=DIRECTION('',(0.,0.,1.));\n\
#12=DIRECTION('',(1.,0.,0.));\n\
#13=AXIS2_PLACEMENT_3D('',#10,#11,#12);\n\
#14=RECTANGULAR_PYRAMID('pyr',#13,2.,3.,6.);\n\
#20=CARTESIAN_POINT('',(0.,0.,0.));\n\
#21=CARTESIAN_POINT('',(1.,0.,0.));\n\
#22=CARTESIAN_POINT('',(0.,1.,0.));\n\
#23=CARTESIAN_POINT('',(0.,0.,1.));\n\
#24=TETRAHEDRON('tet',(#20,#21,#22,#23));\n\
#30=CARTESIAN_POINT('',(0.,0.,0.));\n\
#31=CARTESIAN_POINT('',(2.,0.,0.));\n\
#32=CARTESIAN_POINT('',(2.,3.,0.));\n\
#33=CARTESIAN_POINT('',(0.,3.,0.));\n\
#34=CARTESIAN_POINT('',(0.,0.,4.));\n\
#35=CARTESIAN_POINT('',(2.,0.,4.));\n\
#36=CARTESIAN_POINT('',(2.,3.,4.));\n\
#37=CARTESIAN_POINT('',(0.,3.,4.));\n\
#38=CONVEX_HEXAHEDRON('hex',(#30,#31,#32,#33,#34,#35,#36,#37));\n\
#50=PRODUCT('p','P','',());\n\
#51=PRODUCT_DEFINITION_FORMATION('','',#50);\n\
#52=PRODUCT_DEFINITION('','',#51,$);\n\
#53=PRODUCT_DEFINITION_SHAPE('','',#52);\n\
#54=SHAPE_REPRESENTATION('SR',(#14,#24,#38),$);\n\
#55=SHAPE_DEFINITION_REPRESENTATION(#53,#54);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        let t = Tolerances::spike();
        let volume =
            |body: &Body| ocad_topoalgo::solid_volume(body, ocad_topo::SolidId(0), &t).unwrap();

        let pyramid = csg_body(&file, 14, &t).unwrap().expect("pyramid body");
        assert_eq!(pyramid.topo().len_vertices(), 5);
        assert_eq!(pyramid.topo().len_edges(), 8);
        assert_eq!(pyramid.topo().len_faces(), 5);
        assert_eq!(pyramid.topo().len_solids(), 1);
        assert!(
            (volume(&pyramid) - 12.0).abs() < 1e-9,
            "{}",
            volume(&pyramid)
        );
        let (min, max) = body_bounds(&pyramid);
        assert!((min - Point3::new(0.0, 0.0, 0.0)).norm() < 1e-9, "{min:?}");
        assert!((max - Point3::new(2.0, 3.0, 6.0)).norm() < 1e-9, "{max:?}");

        let tetra = csg_body(&file, 24, &t).unwrap().expect("tetrahedron body");
        assert_eq!(tetra.topo().len_vertices(), 4);
        assert_eq!(tetra.topo().len_edges(), 6);
        assert_eq!(tetra.topo().len_faces(), 4);
        assert!(
            (volume(&tetra) - 1.0 / 6.0).abs() < 1e-9,
            "{}",
            volume(&tetra)
        );

        let hexa = csg_body(&file, 38, &t).unwrap().expect("hexahedron body");
        assert_eq!(hexa.topo().len_vertices(), 8);
        assert_eq!(hexa.topo().len_edges(), 12);
        assert_eq!(hexa.topo().len_faces(), 6);
        assert!((volume(&hexa) - 24.0).abs() < 1e-9, "{}", volume(&hexa));

        let bodies = file.definition_bodies(52, &t).unwrap();
        assert_eq!(bodies.len(), 3);
        let (min, max) = file.definition_bounds(52).unwrap();
        assert!((min - Point3::new(0.0, 0.0, 0.0)).norm() < 1e-9, "{min:?}");
        assert!((max - Point3::new(2.0, 3.0, 6.0)).norm() < 1e-9, "{max:?}");
    }

    #[test]
    fn ellipsoid_csg_primitive_evaluates_with_expected_volume_and_bounds() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#2=( PLANE_ANGLE_UNIT() NAMED_UNIT(*) SI_UNIT($,.RADIAN.) );\n\
#3=( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2)) REPRESENTATION_CONTEXT('C','3D') );\n\
#10=CARTESIAN_POINT('',(10.,20.,30.));\n\
#11=DIRECTION('',(0.,0.,1.));\n\
#12=DIRECTION('',(1.,0.,0.));\n\
#13=AXIS2_PLACEMENT_3D('',#10,#11,#12);\n\
#14=ELLIPSOID('ell',#13,3.,4.,5.);\n\
#50=PRODUCT('p','P','',());\n\
#51=PRODUCT_DEFINITION_FORMATION('','',#50);\n\
#52=PRODUCT_DEFINITION('','',#51,$);\n\
#53=PRODUCT_DEFINITION_SHAPE('','',#52);\n\
#54=SHAPE_REPRESENTATION('SR',(#14),$);\n\
#55=SHAPE_DEFINITION_REPRESENTATION(#53,#54);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        let t = Tolerances::spike();
        let ellipsoid = csg_body(&file, 14, &t).unwrap().expect("ellipsoid body");
        assert_eq!(ellipsoid.topo().len_vertices(), 2);
        assert_eq!(ellipsoid.topo().len_edges(), 3);
        assert_eq!(ellipsoid.topo().len_faces(), 1);
        assert_eq!(ellipsoid.topo().len_solids(), 1);
        let volume = ocad_topoalgo::solid_volume(&ellipsoid, ocad_topo::SolidId(0), &t).unwrap();
        let expected = 4.0 / 3.0 * std::f64::consts::PI * 3.0 * 4.0 * 5.0;
        assert!(
            (volume - expected).abs() < expected * 1e-4,
            "ellipsoid volume {volume}, expected {expected}"
        );
        let bodies = file.definition_bodies(52, &t).unwrap();
        assert_eq!(bodies.len(), 1);
        let (min, max) = file.definition_bounds(52).unwrap();
        assert!(
            (min - Point3::new(7.0, 16.0, 25.0)).norm() < 1e-9,
            "{min:?}"
        );
        assert!(
            (max - Point3::new(13.0, 24.0, 35.0)).norm() < 1e-9,
            "{max:?}"
        );
    }

    #[test]
    fn eccentric_cone_csg_primitive_evaluates_frustum_and_apex() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#2=( PLANE_ANGLE_UNIT() NAMED_UNIT(*) SI_UNIT($,.RADIAN.) );\n\
#3=( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2)) REPRESENTATION_CONTEXT('C','3D') );\n\
#10=CARTESIAN_POINT('',(5.,6.,7.));\n\
#11=DIRECTION('',(0.,0.,1.));\n\
#12=DIRECTION('',(1.,0.,0.));\n\
#13=AXIS2_PLACEMENT_3D('',#10,#11,#12);\n\
#14=ECCENTRIC_CONE('frustum',#13,3.,4.,5.,1.,2.,0.5);\n\
#15=ECCENTRIC_CONE('apex',#13,3.,4.,5.,1.,2.,0.);\n\
#50=PRODUCT('p','P','',());\n\
#51=PRODUCT_DEFINITION_FORMATION('','',#50);\n\
#52=PRODUCT_DEFINITION('','',#51,$);\n\
#53=PRODUCT_DEFINITION_SHAPE('','',#52);\n\
#54=SHAPE_REPRESENTATION('SR',(#14,#15),$);\n\
#55=SHAPE_DEFINITION_REPRESENTATION(#53,#54);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        let t = Tolerances::spike();
        let mesh_volume = |body: &Body| -> f64 {
            let mesh =
                ocad_tess::tessellate_body(body, &ocad_tess::TessellationParams::new(0.005, 0.2))
                    .unwrap();
            assert!(mesh.errors.is_empty(), "{:?}", mesh.errors);
            mesh.triangles
                .iter()
                .map(|[a, b, c]| {
                    let pa = Point3::from(mesh.vertices[*a as usize]);
                    let pb = Point3::from(mesh.vertices[*b as usize]);
                    let pc = Point3::from(mesh.vertices[*c as usize]);
                    pa.coords.dot(&pb.coords.cross(&pc.coords)) / 6.0
                })
                .sum()
        };
        let frustum = csg_body(&file, 14, &t).unwrap().expect("frustum body");
        assert_eq!(frustum.topo().len_vertices(), 2);
        assert_eq!(frustum.topo().len_edges(), 3);
        assert_eq!(frustum.topo().len_faces(), 3);
        assert_eq!(frustum.topo().len_solids(), 1);
        let expected_frustum = 35.0 * std::f64::consts::PI;
        let got_frustum = mesh_volume(&frustum);
        assert!(
            (got_frustum - expected_frustum).abs() < expected_frustum * 2e-3,
            "frustum volume {got_frustum}, expected {expected_frustum}"
        );
        let apex = csg_body(&file, 15, &t).unwrap().expect("apex body");
        assert_eq!(apex.topo().len_vertices(), 2);
        assert_eq!(apex.topo().len_edges(), 3);
        assert_eq!(apex.topo().len_faces(), 2);
        assert_eq!(apex.topo().len_solids(), 1);
        let expected_apex = 20.0 * std::f64::consts::PI;
        let got_apex = mesh_volume(&apex);
        assert!(
            (got_apex - expected_apex).abs() < expected_apex * 2e-3,
            "apex volume {got_apex}, expected {expected_apex}"
        );
        let bodies = file.definition_bodies(52, &t).unwrap();
        assert_eq!(bodies.len(), 2);
        let (min, max) = file.definition_bounds(52).unwrap();
        assert!((min - Point3::new(2.0, 2.0, 7.0)).norm() < 1e-9, "{min:?}");
        assert!(
            (max - Point3::new(8.0, 10.0, 12.0)).norm() < 1e-9,
            "{max:?}"
        );
    }
}
