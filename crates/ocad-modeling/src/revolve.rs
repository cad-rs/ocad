//! Revolution of a planar profile about an axis in its plane (O-202, first
//! slice: profiles of straight segments, circle arcs and splines).
//!
//! The profile's `u` is the distance out from the axis and its `v` runs
//! along the axis. Each segment sweeps one face with an exact carrier:
//!
//! - a segment on the axis sweeps nothing;
//! - a segment square to the axis sweeps a planar disc or annulus, bounded
//!   by the circles its ends turn;
//! - any other line sweeps a cylinder (parallel to the axis) or a cone;
//! - an arc sweeps a sphere (centred on the axis) or a torus;
//! - a spline sweeps a surface of revolution over itself.
//!
//! On a whole turn a curved face's seam is the segment itself, used twice,
//! and its rims are the circles its ends turn, or a degenerate edge where an
//! end lies on the axis (the pole of a sphere, the apex of a cone), as
//! `ocad_build::prim` builds its spheres and cones. A part turn keeps the
//! segment at each end of the turn as its own edge, turns arcs for rims, and
//! closes the solid with the profile at both ends; a segment on the axis is
//! then the one edge both end faces share. Every carrier sits on the right-handed
//! frame `(e, a × e, a)`, `e` the profile's outward direction and `a` the
//! axis, so its `u` turns with the rim circles. A face's sense and loop
//! order are read off the carrier at the segment's middle: the solid's
//! outward normal there is the profile's (the material lies left of the
//! oriented loops' travel), and the loop runs counter-clockwise in the
//! carrier's `(u, v)`, the rim at the segment's lower `v` first.
//!
//! The structure follows the repository's DRAW `revol` command
//! (`ocad-draw/src/revol.rs`: radial segments as planar caps, pole
//! vertices as degenerate edges, the face sense from `Du × Dv` against the
//! outward normal), which builds arcs as general surfaces of revolution;
//! here every carrier is analytic.

use std::collections::BTreeMap;

use nalgebra::{Point2, Point3, Vector3};
use ocad_brep::{Body, Curve3, RevolutionSurface, Surface};
use ocad_build::BodyBuilder;
use ocad_geom::{Circle3, Cone, Cylinder, Plane, Sphere, Torus};
use ocad_math::Tolerances;
use ocad_math::deterministic::atan;
use ocad_topo::{EdgeId, EdgeUse, FaceId, FaceUse, Loop, Sense, VertexId};

use crate::extrude::{
    Frame, Piece, cap_edge, extent, invalid, oriented_loops, region, unsupported, used,
};
use crate::operations::{OperationError, Profile};

const TAU: f64 = std::f64::consts::TAU;

fn built(error: ocad_build::BuildError) -> OperationError {
    OperationError::UnsupportedGeometry {
        reason: format!("revolve: {error}"),
    }
}

/// The least distance from the axis a piece reaches (negative across it).
pub(crate) fn least_radius(piece: &Piece) -> f64 {
    match *piece {
        Piece::Line { a, b } => a.x.min(b.x),
        Piece::Arc {
            center,
            radius,
            start,
            sweep,
        } => {
            let ends = piece.start().x.min(piece.end().x);
            // The arc reaches its leftmost point, at angle π, when π lies in
            // its sweep.
            let turn = ((std::f64::consts::PI - start) * sweep.signum()).rem_euclid(TAU);
            if turn <= sweep.abs() {
                ends.min(center.x - radius)
            } else {
                ends
            }
        }
        // Its controls bound it; where they do not settle it, its points do.
        Piece::Spline(ref curve) => {
            let bound = curve
                .controls()
                .iter()
                .map(|c| c.x)
                .fold(f64::INFINITY, f64::min);
            if bound >= 0.0 { bound } else { piece.least_x() }
        }
    }
}

/// The piece, or its two parts where an arc or a spline touches the axis on
/// its way: the solid is pinched to a point there.
fn parted_at_axis(piece: Piece, tol: f64) -> Vec<Piece> {
    if let Piece::Spline(curve) = &piece {
        let (s, x) = piece.leftmost();
        let (lo, hi) = curve.domain();
        let ends = 1.0e-6 * (hi - lo);
        let mut at = lo + (hi - lo) * s;
        let within = |at: f64| at - lo > ends && hi - at > ends;
        // A closed curve that starts on the axis comes back to it: no one
        // face can have its pole at both ends.
        if !within(at) && (piece.end() - piece.start()).norm() <= tol {
            at = 0.5 * (lo + hi);
        }
        if x <= tol
            && within(at)
            && let (Ok(first), Ok(last)) = (curve.segment(lo, at), curve.segment(at, hi))
        {
            return vec![Piece::Spline(first), Piece::Spline(last)];
        }
        return vec![piece];
    }
    let Piece::Arc {
        center,
        radius,
        start,
        sweep,
    } = piece
    else {
        return vec![piece];
    };
    let turn = ((std::f64::consts::PI - start) * sweep.signum()).rem_euclid(TAU);
    let ends = tol / radius;
    if (center.x - radius).abs() > tol || turn <= ends || turn >= sweep.abs() - ends {
        return vec![piece];
    }
    let first = turn * sweep.signum();
    let half = |start: f64, sweep: f64| Piece::Arc {
        center,
        radius,
        start,
        sweep,
    };
    vec![half(start, first), half(start + first, sweep - first)]
}

/// An arc whose circle crosses the axis turns into part of a spindle torus,
/// which the measures and the Booleans do not take: such an arc is turned as
/// the spline it is exactly.
fn off_spindle(piece: Piece, tol: f64) -> Result<Piece, OperationError> {
    let Piece::Arc {
        center,
        radius,
        start,
        sweep,
    } = piece
    else {
        return Ok(piece);
    };
    if center.x.abs() <= tol || center.x >= radius * (1.0 - 1.0e-9) {
        return Ok(piece);
    }
    let failed = |_| invalid("a profile arc makes no spline");
    let hub = Point3::new(center.x, center.y, 0.0);
    let y = Vector3::y() * sweep.signum();
    let circle = Circle3::try_new(hub, Vector3::x(), y, radius).map_err(failed)?;
    let from = start * sweep.signum();
    let arc = ocad_geom::convert_curve::circle_arc_to_bspline(&circle, from, from + sweep.abs());
    Ok(Piece::Spline(arc.map_err(failed)?))
}

/// Revolves `profile` by `angle` about the axis through `axis_origin`
/// along `axis_dir`, right-handed (see the module documentation). `angle`
/// must lie in `(0, 2π]`.
pub(crate) fn revolve_profile(
    profile: &Profile,
    axis_origin: Point3<f64>,
    axis_dir: Vector3<f64>,
    angle: f64,
    tolerances: &Tolerances,
) -> Result<Body, OperationError> {
    revolve_profile_with(profile, axis_origin, axis_dir, angle, false, tolerances)
}

/// [`revolve_profile`], and where `spindle_bands` is set, an arc whose
/// circle crosses the axis while the arc keeps to one side turns into a
/// band on the spindle torus's outer sheet, up to its apices: the grown
/// section of a solid of revolution has these where a corner near the axis
/// is rounded by more than its distance from it, or a torus fills its hole.
pub(crate) fn revolve_profile_with(
    profile: &Profile,
    axis_origin: Point3<f64>,
    axis_dir: Vector3<f64>,
    angle: f64,
    spindle_bands: bool,
    tolerances: &Tolerances,
) -> Result<Body, OperationError> {
    if !(angle.is_finite() && angle > 0.0 && angle <= TAU * (1.0 + 1.0e-12)) {
        return Err(invalid("the revolution angle must lie in (0, 2π]"));
    }
    let full = angle >= TAU * (1.0 - 1.0e-12);
    let turn = if full { TAU } else { angle };
    let length = axis_dir.norm();
    if !(length.is_finite() && length > 0.0) {
        return Err(invalid("the revolution axis has no length"));
    }
    if profile.loops.is_empty() {
        return Err(invalid("the profile has no loops"));
    }
    let a = axis_dir / length;
    let plane = &profile.plane;
    let e = plane.u_dir().normalize();
    let up = plane.v_dir().normalize();
    // The profile's u must run out from the axis and its v along it, from
    // an origin on the axis.
    let offset = plane.origin() - axis_origin;
    if e.dot(&a).abs() > 1.0e-9
        || up.cross(&a).norm() > 1.0e-9
        || (offset - a * offset.dot(&a)).norm() > tolerances.linear
    {
        return Err(unsupported(
            "revolve takes a profile drawn out from the axis (u) and along it (v)",
        ));
    }
    let loops = oriented_loops(profile, false)?;
    let tol = (1.0e-9 * extent(&loops).max(1.0)).max(tolerances.linear);
    for pieces in &loops {
        for (i, p) in pieces.iter().enumerate() {
            let next = &pieces[(i + 1) % pieces.len()];
            if (p.end() - next.start()).norm() > tol {
                return Err(invalid("a profile loop is not closed"));
            }
        }
    }
    region::check_region(&loops, tol)?;
    if loops.iter().flatten().any(|p| least_radius(p) < -tol) {
        return Err(invalid("the profile crosses the axis"));
    }
    let mut parted = Vec::with_capacity(loops.len());
    for pieces in loops {
        let mut run = Vec::with_capacity(pieces.len());
        for piece in pieces {
            // A closed spline that starts on the axis has a pole at both ends.
            let poles = matches!(piece, Piece::Spline(_))
                && [piece.start(), piece.end()]
                    .iter()
                    .all(|p| p.x.abs() <= tol);
            let whole = (full && !poles).then(|| piece.clone());
            for piece in whole.map_or_else(|| parted_at_axis(piece, tol), |p| vec![p]) {
                run.push(if spindle_bands {
                    piece
                } else {
                    off_spindle(piece, tol)?
                });
            }
        }
        parted.push(run);
    }
    let loops = parted;

    let origin = plane.origin();
    let side = a.cross(&e);
    // The profile plane at the start of the turn and at its end.
    let e_end =
        ocad_math::deterministic::cos(turn) * e + ocad_math::deterministic::sin(turn) * side;
    let meridians = [
        Frame {
            origin,
            x: e,
            y: up,
            z: e.cross(&up),
        },
        Frame {
            origin,
            x: e_end,
            y: up,
            z: e_end.cross(&up),
        },
    ];
    let on_axis = |p: Point2<f64>| p.x.abs() <= tol;
    let t = *tolerances;
    let mut b = BodyBuilder::new();
    // A corner's vertex at each end of the turn: one on the axis or on a
    // whole turn.
    let mut corners: Vec<(Point2<f64>, [VertexId; 2])> = Vec::new();
    let mut corner = |b: &mut BodyBuilder, p: Point2<f64>| -> [VertexId; 2] {
        if let Some(&(_, v)) = corners.iter().find(|(q, _)| (q - p).norm() <= tol) {
            return v;
        }
        let first = b.add_vertex(meridians[0].at(p, Vector3::zeros()));
        let last = if full || on_axis(p) {
            first
        } else {
            b.add_vertex(meridians[1].at(p, Vector3::zeros()))
        };
        corners.push((p, [first, last]));
        [first, last]
    };
    // The arc each corner turns, or the degenerate edge of a pole.
    let mut rims: BTreeMap<VertexId, EdgeId> = BTreeMap::new();
    let mut rim =
        |b: &mut BodyBuilder, p: Point2<f64>, v: [VertexId; 2]| -> Result<EdgeId, OperationError> {
            if let Some(&edge) = rims.get(&v[0]) {
                return Ok(edge);
            }
            let edge = if on_axis(p) {
                b.add_degenerated_edge(v[0], &t).map_err(built)?
            } else {
                let circle = Circle3::try_new(origin + up * p.y, e, side, p.x)
                    .map_err(|_| invalid("a profile corner has no radius"))?;
                b.add_edge(Curve3::Circle(circle), (0.0, turn), v[0], v[1], &t)
                    .map_err(built)?
            };
            rims.insert(v[0], edge);
            Ok(edge)
        };
    // Each piece's edge in the profile plane at each end of the turn (one
    // edge on a whole turn, and for a piece on the axis), with whether it
    // runs along the piece's travel.
    let pieces: Vec<Piece> = loops.iter().flatten().cloned().collect();
    let mut seams: Vec<[(EdgeId, bool); 2]> = Vec::with_capacity(pieces.len());
    let straight = |p: &Piece| matches!(p, Piece::Line { .. });
    for piece in &pieces {
        let (p0, p1) = (piece.start(), piece.end());
        let c0 = corner(&mut b, p0);
        let c1 = corner(&mut b, p1);
        let radial = straight(piece) && (p0.y - p1.y).abs() <= tol;
        let axial = straight(piece) && on_axis(p0) && on_axis(p1);
        if full && (radial || axial) {
            // A whole turn has no edge along a disc or the axis.
            seams.push([(EdgeId(u32::MAX), true); 2]);
            continue;
        }
        let first = cap_edge(
            &mut b,
            &meridians[0],
            piece,
            Vector3::zeros(),
            c0[0],
            c1[0],
            &t,
        )?;
        let last = if full || axial {
            first
        } else {
            cap_edge(
                &mut b,
                &meridians[1],
                piece,
                Vector3::zeros(),
                c0[1],
                c1[1],
                &t,
            )?
        };
        seams.push([first, last]);
    }

    let mut faces: Vec<FaceId> = Vec::new();
    for (index, piece) in pieces.iter().enumerate() {
        let (p0, p1) = (piece.start(), piece.end());
        if straight(piece) && on_axis(p0) && on_axis(p1) {
            continue;
        }
        let [first, last] = seams[index];
        // The material lies left of the travel; outward is the travel
        // turned clockwise in the profile plane.
        if straight(piece) && (p0.y - p1.y).abs() <= tol {
            // A disc, annulus or their sector, square to the axis.
            let outward = -a * (p1.x - p0.x).signum() * up.dot(&a).signum();
            let carrier = Plane::try_new(origin + up * p0.y, e, side)
                .map_err(|_| invalid("a radial profile segment has no carrier"))?;
            let sense = outward.dot(&a) > 0.0;
            let outer_first = p0.x > p1.x;
            let (inner, outer) = if outer_first { (p1, p0) } else { (p0, p1) };
            let outer_corner = corner(&mut b, outer);
            let outer_rim = rim(&mut b, outer, outer_corner)?;
            let inner_rim = if on_axis(inner) {
                None
            } else {
                let inner_corner = corner(&mut b, inner);
                Some(rim(&mut b, inner, inner_corner)?)
            };
            // Counter-clockwise about a: the outer rim forward, in along the
            // end of the turn, the inner rim back, out along its start.
            let mut face_loops = if full {
                let mut face_loops = vec![vec![used(outer_rim, true)]];
                if let Some(inner_rim) = inner_rim {
                    face_loops.push(vec![used(inner_rim, false)]);
                }
                face_loops
            } else {
                let mut uses = vec![used(outer_rim, true), used(last.0, last.1 == outer_first)];
                if let Some(inner_rim) = inner_rim {
                    uses.push(used(inner_rim, false));
                }
                uses.push(used(first.0, first.1 != outer_first));
                vec![uses]
            };
            if !sense {
                for uses in &mut face_loops {
                    reverse(uses);
                }
            }
            let holes = face_loops.len() - 1;
            let face = b
                .add_face(
                    Surface::Plane(carrier),
                    sense,
                    face_loops.into_iter().map(|uses| Loop { uses }).collect(),
                    &t,
                )
                .map_err(built)?;
            let mut outer_flags = vec![true];
            outer_flags.extend(std::iter::repeat_n(false, holes));
            b.set_face_outer(face, outer_flags).map_err(built)?;
            faces.push(face);
            continue;
        }
        let surface = match *piece {
            Piece::Line { a: q0, b: q1 } => {
                if (q0.x - q1.x).abs() <= tol {
                    Surface::Cylinder(
                        Cylinder::try_new(origin, a, e, side, q0.x)
                            .map_err(|_| invalid("a profile segment on the axis has no radius"))?,
                    )
                } else {
                    // The apex where the segment's line meets the axis, and
                    // the opening measured from it along `a` (negative
                    // where the segment lies below the apex).
                    let apex_v = q0.y - q0.x * (q1.y - q0.y) / (q1.x - q0.x);
                    let far = if q0.x >= q1.x { q0 } else { q1 };
                    let height = (far.y - apex_v) * up.dot(&a);
                    let semi = atan(far.x / height);
                    Surface::Cone(
                        Cone::try_new(origin + up * apex_v, a, e, side, semi)
                            .map_err(|_| invalid("a profile segment makes no cone"))?,
                    )
                }
            }
            Piece::Arc { center, radius, .. } => {
                let hub = origin + up * center.y;
                if on_axis(center) {
                    Surface::Sphere(
                        Sphere::try_new(hub, e, side, a, radius)
                            .map_err(|_| invalid("a profile arc makes no sphere"))?,
                    )
                } else {
                    Surface::Torus(
                        Torus::try_new(hub, e, side, a, center.x, radius)
                            .map_err(|_| invalid("a profile arc makes no torus"))?,
                    )
                }
            }
            Piece::Spline(ref curve) => {
                let basis = Curve3::Spline(meridians[0].lifted(curve, Vector3::zeros()));
                Surface::Revolution(
                    RevolutionSurface::try_new(basis, origin, a)
                        .map_err(|_| invalid("the revolution axis has no length"))?,
                )
            }
        };
        let c0 = corner(&mut b, p0);
        let c1 = corner(&mut b, p1);
        let rim0 = rim(&mut b, p0, c0)?;
        let rim1 = rim(&mut b, p1, c1)?;
        // The carrier along the segment: its sense against the outward
        // normal, and which end lies lower in its `v`. On the axis, where a
        // circle's middle may touch it, the carrier has no normal.
        let geometry = b
            .peek()
            .edge(first.0)
            .map_err(|_| invalid("a seam has no geometry"))?;
        let (lo, hi) = geometry.range;
        let at = |part: f64| {
            let t = lo + (hi - lo) * part;
            let point = geometry.curve.point(t);
            let point = point.map_err(|_| invalid("a seam cannot be evaluated"))?;
            Ok::<_, OperationError>((t, point))
        };
        let (mut mid, mut point) = at(0.5)?;
        if (point - axis_origin).cross(&a).norm() <= tol {
            (mid, point) = at(0.25)?;
        }
        let mut travel = geometry
            .curve
            .derivative(mid)
            .map_err(|_| invalid("a seam cannot be evaluated"))?;
        if !first.1 {
            travel = -travel;
        }
        let outward = travel.cross(&meridians[0].z);
        let (u, v) = ocad_topoalgo::surface_to_uv(&surface, point)
            .map_err(|_| unsupported("revolve: a carrier cannot place its seam"))?;
        let (du, dv) = surface
            .derivatives(u, v)
            .map_err(|_| unsupported("revolve: a carrier has no derivatives at its seam"))?;
        let sense = du.cross(&dv).dot(&outward) > 0.0;
        let rising = travel.dot(&dv) > 0.0;
        // Counter-clockwise in (u, v): the lower rim forward, up along the
        // end of the turn, the upper rim back, down along its start.
        let mut uses: Vec<EdgeUse> = if rising {
            vec![
                used(rim0, true),
                used(last.0, last.1),
                used(rim1, false),
                used(first.0, !first.1),
            ]
        } else {
            vec![
                used(rim1, true),
                used(last.0, !last.1),
                used(rim0, false),
                used(first.0, first.1),
            ]
        };
        if !sense {
            reverse(&mut uses);
        }
        let face = b
            .add_face(surface, sense, vec![Loop { uses }], &t)
            .map_err(built)?;
        faces.push(face);
    }
    if !full {
        // The two end faces: the profile at each end of the turn, facing
        // back along it at the start and on along it at the end.
        for (end, outward) in [(0usize, -side), (1usize, a.cross(&e_end))] {
            let frame = &meridians[end];
            let carrier = Plane::try_new(origin, frame.x, frame.y)
                .map_err(|_| invalid("the profile plane has no carrier"))?;
            let sense = frame.z.dot(&outward) > 0.0;
            let mut index = 0;
            let mut face_loops = Vec::with_capacity(loops.len());
            for pieces in &loops {
                let mut uses: Vec<EdgeUse> = pieces
                    .iter()
                    .map(|_| {
                        let (edge, along) = seams[index][end];
                        index += 1;
                        used(edge, along)
                    })
                    .collect();
                if !sense {
                    reverse(&mut uses);
                }
                face_loops.push(Loop { uses });
            }
            let holes = face_loops.len() - 1;
            let face = b
                .add_face(Surface::Plane(carrier), sense, face_loops, &t)
                .map_err(built)?;
            let mut outer_flags = vec![true];
            outer_flags.extend(std::iter::repeat_n(false, holes));
            b.set_face_outer(face, outer_flags).map_err(built)?;
            faces.push(face);
        }
    }
    if faces.is_empty() {
        return Err(invalid("the profile sweeps no face"));
    }
    let shell = b
        .add_shell(
            faces
                .iter()
                .map(|&face| FaceUse {
                    face,
                    sense: Sense::Forward,
                })
                .collect(),
            &t,
        )
        .map_err(built)?;
    b.add_solid(shell).map_err(built)?;
    Ok(b.build())
}

/// A loop's uses walked the other way.
fn reverse(uses: &mut [EdgeUse]) {
    uses.reverse();
    for u in uses {
        u.sense = match u.sense {
            Sense::Forward => Sense::Reversed,
            Sense::Reversed => Sense::Forward,
        };
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::operations::revolve;
    use ocad_geom::{Circle2, Curve2, Line2, TrimmedCurve2};
    use ocad_topo::SolidId;
    use std::f64::consts::PI;

    fn line(a: [f64; 2], b: [f64; 2]) -> Curve2 {
        let (a, b) = (Point2::from(a), Point2::from(b));
        Curve2::Trimmed(Box::new(TrimmedCurve2 {
            basis: Curve2::Line(Line2::try_new(a, b - a).unwrap()),
            u1: 0.0,
            u2: (b - a).norm(),
            sense: true,
        }))
    }

    /// The arc about `center` from angle `start`, turning `sweep`.
    fn arc(center: [f64; 2], radius: f64, start: f64, sweep: f64) -> Curve2 {
        let circle = Circle2::try_new(
            Point2::from(center),
            nalgebra::Vector2::new(1.0, 0.0),
            None,
            radius,
        )
        .unwrap();
        let (u1, u2, sense) = if sweep > 0.0 {
            (start, start + sweep, true)
        } else {
            (start + sweep, start, false)
        };
        Curve2::Trimmed(Box::new(TrimmedCurve2 {
            basis: Curve2::Circle(circle),
            u1,
            u2,
            sense,
        }))
    }

    fn polygon(points: &[[f64; 2]]) -> Vec<Curve2> {
        (0..points.len())
            .map(|i| line(points[i], points[(i + 1) % points.len()]))
            .collect()
    }

    /// The profile plane: `u` out along x, `v` up along z.
    fn xz(loops: Vec<Vec<Curve2>>) -> Profile {
        let plane = Plane::try_new(Point3::origin(), Vector3::x(), Vector3::z()).unwrap();
        Profile::new(plane, loops)
    }

    fn turned(loops: Vec<Vec<Curve2>>) -> Body {
        revolve(
            &xz(loops),
            Point3::origin(),
            Vector3::z(),
            TAU,
            &Tolerances::spike(),
        )
        .unwrap()
    }

    fn measures(body: &Body) -> (f64, f64) {
        let t = Tolerances::spike();
        (
            ocad_topoalgo::solid_volume(body, SolidId(0), &t).unwrap(),
            ocad_topoalgo::solid_area(body, SolidId(0), &t).unwrap(),
        )
    }

    fn close(got: f64, want: f64) {
        assert!(
            (got - want).abs() <= 1.0e-9 * want.abs().max(1.0),
            "got {got}, want {want}"
        );
    }

    /// The protocol's example: a ring 5 to 8 out, 4 high.
    #[test]
    fn a_rectangle_turns_into_a_tube() {
        let body = turned(vec![polygon(&[
            [5.0, 0.0],
            [8.0, 0.0],
            [8.0, 4.0],
            [5.0, 4.0],
        ])]);
        let (volume, area) = measures(&body);
        close(volume, PI * (64.0 - 25.0) * 4.0);
        close(
            area,
            2.0 * PI * (8.0 + 5.0) * 4.0 + 2.0 * PI * (64.0 - 25.0),
        );
        // Two walls, two annuli; the walls' seams and the four rim circles.
        assert_eq!(body.topo().len_faces(), 4);
        assert_eq!(body.topo().len_edges(), 6);
    }

    #[test]
    fn a_triangle_on_the_axis_turns_into_a_cone() {
        // Drawn clockwise: the loops are turned before building.
        let body = turned(vec![polygon(&[[0.0, 0.0], [0.0, 4.0], [3.0, 0.0]])]);
        let (volume, area) = measures(&body);
        close(volume, PI * 9.0 * 4.0 / 3.0);
        close(area, PI * 9.0 + PI * 3.0 * 5.0);
    }

    #[test]
    fn a_half_disc_turns_into_a_ball_and_an_offset_disc_into_a_ring() {
        let ball = turned(vec![vec![
            arc([0.0, 0.0], 2.0, -PI / 2.0, PI),
            line([0.0, 2.0], [0.0, -2.0]),
        ]]);
        let (volume, area) = measures(&ball);
        close(volume, 4.0 / 3.0 * PI * 8.0);
        close(area, 4.0 * PI * 4.0);
        let ring = turned(vec![vec![arc([5.0, 0.0], 1.0, 0.0, 2.0 * PI)]]);
        let (volume, area) = measures(&ring);
        close(volume, 2.0 * PI * PI * 5.0);
        close(area, 4.0 * PI * PI * 5.0);
    }

    /// A cylinder 4 wide and 4 high with a groove of radius 1 turned into
    /// its wall: the groove's arc turns clockwise, its torus faces inward.
    #[test]
    fn a_groove_turns_into_an_inward_torus() {
        let body = turned(vec![vec![
            line([0.0, 0.0], [4.0, 0.0]),
            line([4.0, 0.0], [4.0, 1.0]),
            arc([4.0, 2.0], 1.0, -PI / 2.0, -PI),
            line([4.0, 3.0], [4.0, 4.0]),
            line([4.0, 4.0], [0.0, 4.0]),
            line([0.0, 4.0], [0.0, 0.0]),
        ]]);
        let (volume, area) = measures(&body);
        // Pappus: the half disc of area π/2 with its centroid 4/(3π) in.
        let groove = 2.0 * PI * (PI / 2.0) * (4.0 - 4.0 / (3.0 * PI));
        close(volume, PI * 16.0 * 4.0 - groove);
        close(
            area,
            2.0 * PI * 16.0 + 2.0 * PI * 4.0 * 2.0 + 2.0 * PI * PI * (4.0 - 2.0 / PI),
        );
    }

    fn turned_by(loops: Vec<Vec<Curve2>>, angle: f64) -> Body {
        revolve(
            &xz(loops),
            Point3::origin(),
            Vector3::z(),
            angle,
            &Tolerances::spike(),
        )
        .unwrap()
    }

    /// Part turns close with the profile at both ends: volume `M·angle`,
    /// area `angle·∮u ds + 2A` (the protocol's Pappus forms).
    #[test]
    fn part_turns_close_with_the_profile_at_both_ends() {
        let ring = turned_by(
            vec![polygon(&[[5.0, 0.0], [8.0, 0.0], [8.0, 4.0], [5.0, 4.0]])],
            PI / 2.0,
        );
        let (volume, area) = measures(&ring);
        close(volume, 78.0 * PI / 2.0);
        close(area, PI / 2.0 * (32.0 + 20.0 + 39.0) + 2.0 * 12.0);
        // Four walls, two end faces.
        assert_eq!(ring.topo().len_faces(), 6);
        let wedge = turned_by(
            vec![vec![
                arc([0.0, 0.0], 2.0, -PI / 2.0, PI),
                line([0.0, 2.0], [0.0, -2.0]),
            ]],
            PI,
        );
        let (volume, area) = measures(&wedge);
        close(volume, 16.0 * PI / 3.0);
        close(area, 8.0 * PI + 2.0 * 2.0 * PI);
        // The segment on the axis is one edge of both end faces.
        let cone = turned_by(
            vec![polygon(&[[0.0, 0.0], [3.0, 0.0], [0.0, 4.0]])],
            PI / 2.0,
        );
        let (volume, area) = measures(&cone);
        close(volume, 3.0 * PI);
        close(area, PI / 2.0 * (4.5 + 7.5) + 2.0 * 6.0);
    }

    /// Arcs of circles that cross the axis, themselves on one side of it:
    /// `V = 2π∫x dA` of the smaller piece (a lemon) and the larger (an apple).
    #[test]
    fn arcs_whose_circles_cross_the_axis_turn_into_lemons_and_apples() {
        let (r, a, h) = (5.0_f64, 3.0_f64, 4.0_f64);
        let half = (a / r).acos();
        let round = 2.0 * PI * (r * r * h - h.powi(3) / 3.0);
        for (centre, half, volume) in [
            (-a, half, round - 2.0 * PI * a * r * r * half),
            (a, PI - half, round + 2.0 * PI * a * r * r * (PI - half)),
        ] {
            let profile = vec![vec![
                arc([centre, 0.0], r, -half, 2.0 * half),
                line([0.0, h], [0.0, -h]),
            ]];
            close(measures(&turned_by(profile, TAU)).0, volume);
        }
    }

    /// Part of a turn of a circle that touches the axis, its two ends meeting
    /// at the point of touch.
    #[test]
    fn part_of_a_turn_of_a_circle_tangent_to_the_axis_has_its_volume() {
        let part = turned_by(vec![vec![arc([1.5, 0.0], 1.5, 0.0, TAU)]], 1.5);
        let (volume, area) = measures(&part);
        close(volume, 1.5 * 1.5 * PI * 2.25);
        close(area, 1.5 * 1.5 * TAU * 1.5 + 2.0 * PI * 2.25);
    }

    #[test]
    fn bad_angles_and_profiles_across_the_axis_are_invalid() {
        let t = Tolerances::spike();
        let square = xz(vec![polygon(&[
            [1.0, 0.0],
            [2.0, 0.0],
            [2.0, 1.0],
            [1.0, 1.0],
        ])]);
        for bad in [0.0, -1.0, 7.0] {
            assert!(matches!(
                revolve(&square, Point3::origin(), Vector3::z(), bad, &t),
                Err(OperationError::InvalidInput { .. })
            ));
        }
        let across = xz(vec![polygon(&[
            [-1.0, 0.0],
            [2.0, 0.0],
            [2.0, 1.0],
            [-1.0, 1.0],
        ])]);
        assert!(matches!(
            revolve(&across, Point3::origin(), Vector3::z(), TAU, &t),
            Err(OperationError::InvalidInput { .. })
        ));
    }

    /// Half an ellipse about the axis: a spheroid, its poles on the axis.
    #[test]
    fn half_an_ellipse_turns_into_a_spheroid() {
        let w = 0.5_f64.sqrt();
        let conic = |a: [f64; 2], apex: [f64; 2], b: [f64; 2]| {
            let at = |p: [f64; 2], w: f64| nalgebra::Vector4::new(p[0], p[1], 0.0, w);
            let knots = vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0];
            let controls = vec![at(a, 1.0), at(apex, w), at(b, 1.0)];
            Curve2::Spline(ocad_geom::BSplineCurve::try_new(2, knots, controls).unwrap())
        };
        let half = vec![
            conic([0.0, -2.0], [3.0, -2.0], [3.0, 0.0]),
            conic([3.0, 0.0], [3.0, 2.0], [0.0, 2.0]),
            line([0.0, 2.0], [0.0, -2.0]),
        ];
        let t = Tolerances::spike();
        for angle in [2.0 * PI, 1.5] {
            let profile = xz(vec![half.clone()]);
            let body = revolve(&profile, Point3::origin(), Vector3::z(), angle, &t).unwrap();
            let volume = ocad_topoalgo::solid_volume(&body, SolidId(0), &t).unwrap();
            let want = angle * 9.0 * 2.0 * 2.0 / 3.0;
            assert!((volume - want).abs() < 1.0e-8, "{volume} {want}");
        }
    }

    /// A ring with a hyperbola for its inner wall, halved through its axis:
    /// the wall's seam lies in one half and both cuts run along meridians.
    #[test]
    fn a_ring_with_a_curved_wall_is_halved_through_its_axis() {
        let t = Tolerances::spike();
        let (x, y) = ((8.0_f64 / 3.0).sqrt(), (1.0_f64 / 3.0).sqrt());
        let w = (4.0_f64 / 3.0).sqrt();
        let at = |x: f64, y: f64, w: f64| nalgebra::Vector4::new(x * w, y * w, 0.0, w);
        let knots = vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0];
        let controls = vec![at(x, y, 1.0), at(2.0 / x, 0.0, w), at(x, -y, 1.0)];
        let wall = ocad_geom::BSplineCurve::try_new(2, knots, controls).unwrap();
        let ring = xz(vec![vec![Curve2::Spline(wall), line([x, -y], [x, y])]]);
        let ring = revolve(&ring, Point3::origin(), Vector3::z(), TAU, &t).unwrap();
        let whole = ocad_topoalgo::solid_volume(&ring, SolidId(0), &t).unwrap();
        for turn in [0.0, 0.7, 2.0, 3.5, 5.0] {
            let (sin, cos) = f64::sin_cos(turn);
            let (out, side) = (Vector3::new(cos, sin, 0.0), Vector3::new(-sin, cos, 0.0));
            let corner = Point3::from(side * -4.0 - Vector3::z() * 4.0);
            let square = vec![
                line([0.0, 0.0], [8.0, 0.0]),
                line([8.0, 0.0], [8.0, 8.0]),
                line([8.0, 8.0], [0.0, 8.0]),
                line([0.0, 8.0], [0.0, 0.0]),
            ];
            let base = Plane::try_new(corner, side, Vector3::z()).unwrap();
            let options = crate::operations::ExtrudeOptions::default();
            let square = Profile::new(base, vec![square]);
            let half = crate::operations::extrude(&square, out, 8.0, &options, &t).unwrap();
            for op in [crate::BoolOp::Common, crate::BoolOp::Cut] {
                let body = crate::boolean_with_builder(op, &ring, &half, &t).unwrap();
                let volume: f64 = (0..body.topo().len_solids())
                    .map(|k| ocad_topoalgo::solid_volume(&body, SolidId(k as u32), &t).unwrap())
                    .sum();
                assert!(
                    (volume - 0.5 * whole).abs() < 1.0e-7,
                    "{op:?} {turn}: {volume}"
                );
            }
        }
    }

    /// A whole circle that touches the axis halfway round.
    #[test]
    fn a_horn_torus_has_its_material_inside() {
        let t = Tolerances::spike();
        let profile = xz(vec![vec![arc([2.0, 0.0], 2.0, 0.0, TAU)]]);
        let horn = revolve(&profile, Point3::origin(), Vector3::z(), TAU, &t).unwrap();
        let (volume, area) = measures(&horn);
        close(volume, 2.0 * PI * PI * 8.0);
        close(area, 4.0 * PI * PI * 4.0);
    }

    /// A quarter turn of a closed spline: the wall meets itself along the
    /// circle its profile starts on. It has its own area, and a block round
    /// all of it cuts out all of it.
    #[test]
    fn part_of_a_turn_of_a_closed_spline_keeps_its_wall() {
        let t = Tolerances::spike();
        let half = [(5.0, 0.0), (5.0, 1.2), (4.0, 2.2), (2.0, 2.2), (1.0, 1.0)];
        let mirrored = half.iter().rev().map(|&(x, y)| (x, -y));
        let controls: Vec<_> = half
            .iter()
            .copied()
            .chain(mirrored)
            .map(|(x, y): (f64, f64)| nalgebra::Vector4::new(x, y, 0.0, 1.0))
            .collect();
        let knots = (0..14).map(|k| f64::from((k - 3).clamp(0, 7))).collect();
        let wall = ocad_geom::BSplineCurve::try_new(3, knots, controls).unwrap();
        let steps = 6000;
        let at = |k: usize| wall.point(7.0 * k as f64 / f64::from(steps)).unwrap();
        let round: f64 = (0..steps as usize)
            .map(|k| (at(k), at(k + 1)))
            .map(|(a, b)| 0.5 * (a.x + b.x) * (b - a).norm())
            .sum();
        let profile = xz(vec![vec![Curve2::Spline(wall.clone())]]);
        let quarter = revolve(&profile, Point3::origin(), Vector3::z(), PI / 2.0, &t).unwrap();
        let caps: f64 = (0..steps as usize)
            .map(|k| (at(k), at(k + 1)))
            .map(|(a, b)| 0.5 * (a.x * b.y - a.y * b.x))
            .sum();
        let area = ocad_topoalgo::solid_area(&quarter, SolidId(0), &t).unwrap();
        let want = 2.0 * caps.abs() + PI / 2.0 * round;
        assert!((area - want).abs() < 1.0e-4, "{area} against {want}");

        let square = |a: f64, b: f64| {
            vec![
                line([a, a], [b, a]),
                line([b, a], [b, b]),
                line([b, b], [a, b]),
                line([a, b], [a, a]),
            ]
        };
        let options = crate::operations::ExtrudeOptions::default();
        let volume = |body: &ocad_brep::Body| -> f64 {
            (0..body.topo().len_solids())
                .map(|k| ocad_topoalgo::solid_volume(body, SolidId(k as u32), &t).unwrap())
                .sum()
        };
        let whole = volume(&quarter);
        let base =
            |z: f64| Plane::try_new(Point3::new(0.0, 0.0, z), Vector3::x(), Vector3::y()).unwrap();
        let block = Profile::new(base(-8.0), vec![square(-8.0, 8.0)]);
        let block = crate::operations::extrude(&block, Vector3::z(), 16.0, &options, &t).unwrap();
        let common =
            crate::boolean_with_builder(crate::BoolOp::Common, &quarter, &block, &t).unwrap();
        assert!((volume(&common) - whole).abs() < 1.0e-7);
        // The upper and the lower half of it.
        let upper = Profile::new(base(0.0), vec![square(-8.0, 8.0)]);
        let upper = crate::operations::extrude(&upper, Vector3::z(), 8.0, &options, &t).unwrap();
        for op in [crate::BoolOp::Common, crate::BoolOp::Cut] {
            let half = crate::boolean_with_builder(op, &quarter, &upper, &t).unwrap();
            assert!((volume(&half) - 0.5 * whole).abs() < 1.0e-6, "{op:?}");
        }
    }

    /// Caps of an ellipsoid about a leaning axis, cut by planes every way: a
    /// linear map takes them to caps of a ball.
    #[test]
    fn a_plane_cuts_its_cap_off_an_ellipsoid() {
        let t = Tolerances::spike();
        let (wide, tall) = (6.0, 3.0);
        let frame = nalgebra::Rotation3::from_euler_angles(0.4, 1.1, -0.7);
        let [x, y, z] = [Vector3::x(), Vector3::y(), Vector3::z()].map(|v| frame * v);
        let centre = Point3::new(-4.5, -0.3, 1.0);
        let at = |x: f64, y: f64, w: f64| nalgebra::Vector4::new(x, y, 0.0, w);
        let arc = |from: [f64; 2], over: [f64; 2], to: [f64; 2]| {
            let controls = vec![
                at(from[0], from[1], 1.0),
                at(over[0], over[1], 0.5_f64.sqrt()),
                at(to[0], to[1], 1.0),
            ];
            let knots = vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0];
            Curve2::Spline(ocad_geom::BSplineCurve::try_new(2, knots, controls).unwrap())
        };
        let outline = vec![
            arc([0.0, -tall], [wide, -tall], [wide, 0.0]),
            arc([wide, 0.0], [wide, tall], [0.0, tall]),
            line([0.0, tall], [0.0, -tall]),
        ];
        let profile = Profile::new(Plane::try_new(centre, x, y).unwrap(), vec![outline]);
        let ball = revolve(&profile, centre, y, TAU, &t).unwrap();
        let volume = |body: &ocad_brep::Body| -> f64 {
            (0..body.topo().len_solids())
                .map(|k| ocad_topoalgo::solid_volume(body, SolidId(k as u32), &t).unwrap())
                .sum()
        };
        let whole = 4.0 / 3.0 * PI * wide * wide * tall;
        assert!((volume(&ball) - whole).abs() < 1.0e-7);
        let mut bad = Vec::new();
        for k in [0, 3, 5, 7, 9] {
            let turn = 2.4 * f64::from(k);
            let up: f64 = -0.9 + 0.16 * f64::from(k);
            let flat = (1.0 - up * up).sqrt();
            let normal = x * (flat * turn.cos()) + z * (flat * turn.sin()) + y * up;
            let reach = (wide * wide * flat * flat + tall * tall * up * up).sqrt();
            let off = 0.25 * (1.7 * f64::from(k)).sin();
            let side = normal.cross(&Vector3::new(0.3, -0.2, 0.9)).normalize();
            let ahead = normal.cross(&side);
            let from = centre + normal * (off * reach) - (side + ahead) * 9.0;
            let base = Plane::try_new(from, side, ahead).unwrap();
            let square = vec![
                line([0.0, 0.0], [18.0, 0.0]),
                line([18.0, 0.0], [18.0, 18.0]),
                line([18.0, 18.0], [0.0, 18.0]),
                line([0.0, 18.0], [0.0, 0.0]),
            ];
            let options = crate::operations::ExtrudeOptions::default();
            let square = Profile::new(base, vec![square]);
            let block = crate::operations::extrude(&square, normal, 9.0, &options, &t).unwrap();
            let cap = crate::boolean_with_builder(crate::BoolOp::Common, &ball, &block, &t)
                .map_or(f64::NAN, |cap| volume(&cap));
            let expected = whole * 0.25 * (1.0 - off).powi(2) * (2.0 + off);
            if (cap - expected).abs() < 1.0e-7 {
                continue;
            }
            bad.push((k, up, cap, expected));
        }
        assert!(bad.is_empty(), "{bad:?}");
    }
}
