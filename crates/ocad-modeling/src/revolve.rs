//! Revolution of a planar profile about an axis in its plane (O-202, first
//! slice: profiles of straight segments and circle arcs).
//!
//! The profile's `u` is the distance out from the axis and its `v` runs
//! along the axis. Each segment sweeps one face with an exact carrier:
//!
//! - a segment on the axis sweeps nothing;
//! - a segment square to the axis sweeps a planar disc or annulus, bounded
//!   by the circles its ends turn;
//! - any other line sweeps a cylinder (parallel to the axis) or a cone;
//! - an arc sweeps a sphere (centred on the axis) or a torus.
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
use ocad_brep::{Body, Curve3, Surface};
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
fn least_radius(piece: &Piece) -> f64 {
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
    }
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
/// circle crosses the axis while the arc keeps clear of it turns into a
/// band on the spindle torus's outer sheet, away from its apices: the
/// grown section of a solid of revolution has these where a corner near
/// the axis is rounded by more than its distance from it.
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
    let pieces: Vec<Piece> = loops.iter().flatten().copied().collect();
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
                } else if center.x < radius * (1.0 - 1.0e-9)
                    && !(spindle_bands && least_radius(piece) > 1.0e3 * tol)
                {
                    // The arc's circle crosses the axis: its turn is a
                    // spindle torus, which the kernel's measures and
                    // booleans do not take yet.
                    return Err(unsupported(
                        "an arc whose circle crosses the axis turns into a spindle torus",
                    ));
                } else {
                    Surface::Torus(
                        Torus::try_new(hub, e, side, a, center.x, radius)
                            .map_err(|_| invalid("a profile arc makes no torus"))?,
                    )
                }
            }
        };
        let c0 = corner(&mut b, p0);
        let c1 = corner(&mut b, p1);
        let rim0 = rim(&mut b, p0, c0)?;
        let rim1 = rim(&mut b, p1, c1)?;
        // The carrier at the segment's middle: its sense against the
        // outward normal, and which end lies lower in its `v`.
        let geometry = b
            .peek()
            .edge(first.0)
            .map_err(|_| invalid("a seam has no geometry"))?;
        let (lo, hi) = geometry.range;
        let mid = 0.5 * (lo + hi);
        let point = geometry
            .curve
            .point(mid)
            .map_err(|_| invalid("a seam cannot be evaluated"))?;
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

    /// An arc whose circle crosses the axis, though the arc stays on this
    /// side of it, would turn into a spindle torus: unsupported, not
    /// invalid.
    #[test]
    fn arcs_whose_circles_cross_the_axis_are_unsupported() {
        let c = 3.0f64.sqrt();
        let half = PI / 6.0;
        let lens = xz(vec![vec![
            arc([-c, 0.0], 2.0, -half, 2.0 * half),
            line([0.0, 1.0], [0.0, -1.0]),
        ]]);
        assert!(matches!(
            revolve(
                &lens,
                Point3::origin(),
                Vector3::z(),
                TAU,
                &Tolerances::spike()
            ),
            Err(OperationError::UnsupportedGeometry { .. })
        ));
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
}
