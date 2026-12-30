//! Linear extrusion of a planar profile (O-201, first slice): loops of
//! straight segments, circular arcs and splines swept along a direction into
//! a prism solid with exact walls.
//!
//! Each straight segment sweeps a planar wall, each arc a cylindrical one
//! and each spline an extruded one; a spline is cut where it turns a corner,
//! so every wall is smooth. The profile and its translate close the solid as planar caps. The
//! walls share the lateral edges at the segment ends; a loop of one whole
//! circle has one lateral seam edge, used twice by its cylinder wall.
//!
//! Orientation: the profile is read in a right-handed frame whose normal
//! leans along the extrusion, the profile plane's own axes when the
//! direction is on its normal's side and `(u, -v)` otherwise. In that
//! frame the outer loop (the first) is turned counter-clockwise and every
//! hole clockwise, whatever way they were drawn, so the material lies left
//! of each segment's travel. A wall's carrier frame is right-handed with
//! its natural normal `Du x Dv` pointing out of the material for a straight
//! wall and for an arc turning counter-clockwise (the material inside its
//! circle); an arc turning clockwise has the material outside its circle
//! and its wall face carries `sense = false`.
//!
//! An arc's wall is a right cylinder, so an extrusion not along the
//! profile normal is refused when the profile has an arc (its wall would
//! be an elliptic cylinder); straight walls take any direction off the
//! profile plane.

use nalgebra::{Point2, Point3, Vector2, Vector3, Vector4};
use ocad_brep::{Body, Curve3, ExtrusionSurface, Surface};
use ocad_build::BodyBuilder;
use ocad_geom::{BSplineCurve, Circle3, Curve2, Cylinder, Line3, Plane};
use ocad_math::Tolerances;
use ocad_math::deterministic::{atan2, cos, sin};
use ocad_topo::{EdgeId, EdgeUse, FaceUse, Loop, Sense, VertexId};

use crate::operations::{ExtrudeOptions, OperationError, Profile};

pub(crate) mod region;
pub(crate) mod spline;

const TAU: f64 = std::f64::consts::TAU;

/// One profile segment in the extrusion frame's `(x, y)` coordinates.
#[derive(Debug, Clone, PartialEq)]
pub(crate) enum Piece {
    /// From `a` to `b`.
    Line { a: Point2<f64>, b: Point2<f64> },
    /// From the angle `start` about `center`, turning `sweep` radians,
    /// counter-clockwise when positive.
    Arc {
        center: Point2<f64>,
        radius: f64,
        start: f64,
        sweep: f64,
    },
    /// Over the whole domain, along the parameter.
    Spline(BSplineCurve),
}

impl Piece {
    pub(crate) fn start(&self) -> Point2<f64> {
        match *self {
            Piece::Line { a, .. } => a,
            Piece::Arc {
                center,
                radius,
                start,
                ..
            } => center + radius * Vector2::new(cos(start), sin(start)),
            Piece::Spline(ref curve) => spline::at(curve, 0.0).0,
        }
    }

    pub(crate) fn end(&self) -> Point2<f64> {
        match *self {
            Piece::Line { b, .. } => b,
            Piece::Arc {
                center,
                radius,
                start,
                sweep,
            } => center + radius * Vector2::new(cos(start + sweep), sin(start + sweep)),
            Piece::Spline(ref curve) => spline::at(curve, 1.0).0,
        }
    }

    fn reversed(&self) -> Piece {
        match *self {
            Piece::Line { a, b } => Piece::Line { a: b, b: a },
            Piece::Arc {
                center,
                radius,
                start,
                sweep,
            } => Piece::Arc {
                center,
                radius,
                start: start + sweep,
                sweep: -sweep,
            },
            Piece::Spline(ref curve) => Piece::Spline(spline::reversed(curve)),
        }
    }

    /// The piece's share of the loop's signed area, `∫ x dy − y dx / 2`.
    pub(crate) fn area(&self) -> f64 {
        match *self {
            Piece::Line { a, b } => 0.5 * (a.x * b.y - b.x * a.y),
            Piece::Arc {
                center,
                radius,
                start,
                sweep,
            } => {
                let end = start + sweep;
                0.5 * (radius * radius * sweep + radius * center.x * (sin(end) - sin(start))
                    - radius * center.y * (cos(end) - cos(start)))
            }
            Piece::Spline(ref curve) => spline::area(curve),
        }
    }

    /// The piece seen with `y` negated (the mirror the extrusion frame
    /// applies when the direction is on the profile normal's far side).
    fn flipped(&self) -> Piece {
        let f = |p: Point2<f64>| Point2::new(p.x, -p.y);
        match *self {
            Piece::Line { a, b } => Piece::Line { a: f(a), b: f(b) },
            Piece::Arc {
                center,
                radius,
                start,
                sweep,
            } => Piece::Arc {
                center: f(center),
                radius,
                start: -start,
                sweep: -sweep,
            },
            Piece::Spline(ref curve) => {
                Piece::Spline(spline::mapped(curve, |c| Vector4::new(c.x, -c.y, c.z, c.w)))
            }
        }
    }
}

pub(crate) fn invalid(reason: impl Into<String>) -> OperationError {
    OperationError::InvalidInput {
        reason: reason.into(),
    }
}

pub(crate) fn unsupported(reason: impl Into<String>) -> OperationError {
    OperationError::UnsupportedGeometry {
        reason: reason.into(),
    }
}

/// The pieces a profile segment draws, in the profile plane's own
/// coordinates.
fn drawn(segment: &Curve2) -> Result<Vec<Piece>, OperationError> {
    match segment {
        Curve2::Spline(curve) => spline::pieces(curve),
        _ => piece(segment).map(|piece| vec![piece]),
    }
}

/// The piece a trimmed segment or a whole circle draws.
fn piece(segment: &Curve2) -> Result<Piece, OperationError> {
    let (basis, from, to) = match segment {
        Curve2::Trimmed(trimmed) => {
            let (from, to) = if trimmed.sense {
                (trimmed.u1, trimmed.u2)
            } else {
                (trimmed.u2, trimmed.u1)
            };
            (&trimmed.basis, from, to)
        }
        Curve2::Circle(_) => (segment, 0.0, TAU),
        _ => {
            return Err(unsupported(
                "extrude takes trimmed lines and circle arcs, whole circles and splines",
            ));
        }
    };
    if !(from.is_finite() && to.is_finite()) || from == to {
        return Err(invalid("a profile segment has an empty parameter window"));
    }
    match basis {
        Curve2::Line(line) => Ok(Piece::Line {
            a: line.point(from),
            b: line.point(to),
        }),
        Curve2::Circle(circle) => {
            if (to - from).abs() > TAU * (1.0 + 1.0e-12) {
                return Err(invalid("a profile arc turns more than once"));
            }
            let x = circle.x_dir();
            let y = circle.y_dir();
            let turn = if x.x * y.y - x.y * y.x >= 0.0 {
                1.0
            } else {
                -1.0
            };
            let at = circle.point(from) - circle.center();
            Ok(Piece::Arc {
                center: circle.center(),
                radius: circle.radius(),
                start: atan2(at.y, at.x),
                sweep: turn * (to - from),
            })
        }
        _ => Err(unsupported(
            "extrude takes straight segments and circle arcs",
        )),
    }
}

/// The loops as pieces in the extrusion frame, the outer turned
/// counter-clockwise and the holes clockwise.
pub(crate) fn oriented_loops(
    profile: &Profile,
    flip: bool,
) -> Result<Vec<Vec<Piece>>, OperationError> {
    let mut loops = Vec::with_capacity(profile.loops.len());
    for (index, segments) in profile.loops.iter().enumerate() {
        if segments.is_empty() {
            return Err(invalid("a profile loop has no segments"));
        }
        let mut pieces = Vec::with_capacity(segments.len());
        for segment in segments {
            let run = drawn(segment)?.into_iter();
            pieces.extend(run.map(|p| if flip { p.flipped() } else { p }));
        }
        let mut pieces = spline::joined(pieces);
        let area: f64 = pieces.iter().map(Piece::area).sum();
        if !area.is_finite() || area == 0.0 {
            return Err(invalid("a profile loop encloses no area"));
        }
        let counter_clockwise = index == 0;
        if (area > 0.0) != counter_clockwise {
            pieces.reverse();
            for p in &mut pieces {
                *p = p.reversed();
            }
        }
        loops.push(pieces);
    }
    Ok(loops)
}

/// The size of the profile, for its closure tolerance.
pub(crate) fn extent(loops: &[Vec<Piece>]) -> f64 {
    let mut size: f64 = 0.0;
    for p in loops.iter().flatten() {
        let a = p.start();
        size = size.max(a.x.abs()).max(a.y.abs());
        match p {
            Piece::Line { .. } => {}
            Piece::Arc { center, radius, .. } => {
                size = size
                    .max(center.x.abs() + radius)
                    .max(center.y.abs() + radius);
            }
            Piece::Spline(curve) => {
                for c in curve.controls() {
                    size = size.max(c.x.abs()).max(c.y.abs());
                }
            }
        }
    }
    size
}

/// The extrusion frame: profile origin, in-plane axes, and normal.
#[derive(Clone, Copy)]
pub(crate) struct Frame {
    pub(crate) origin: Point3<f64>,
    pub(crate) x: Vector3<f64>,
    pub(crate) y: Vector3<f64>,
    pub(crate) z: Vector3<f64>,
}

impl Frame {
    pub(crate) fn at(&self, p: Point2<f64>, lift: Vector3<f64>) -> Point3<f64> {
        self.origin + p.x * self.x + p.y * self.y + lift
    }

    /// A piece's spline on the cap at `lift`.
    pub(crate) fn lifted(&self, curve: &BSplineCurve, lift: Vector3<f64>) -> BSplineCurve {
        spline::mapped(curve, |c| {
            self.at(Point2::new(c.x, c.y), lift).coords.push(c.w)
        })
    }

    fn dir(&self, angle: f64) -> Vector3<f64> {
        cos(angle) * self.x + sin(angle) * self.y
    }
}

/// One segment's bottom and top edges and whether the segment's travel
/// runs along them.
struct Swept {
    bottom: EdgeId,
    top: EdgeId,
    along: bool,
}

fn built(error: ocad_build::BuildError) -> OperationError {
    OperationError::UnsupportedGeometry {
        reason: format!("extrude: {error}"),
    }
}

/// One segment's edge on the cap at `lift`.
pub(crate) fn cap_edge(
    b: &mut BodyBuilder,
    frame: &Frame,
    piece: &Piece,
    lift: Vector3<f64>,
    start: VertexId,
    end: VertexId,
    t: &Tolerances,
) -> Result<(EdgeId, bool), OperationError> {
    match *piece {
        Piece::Line { a, b: to } => {
            let p = frame.at(a, lift);
            let q = frame.at(to, lift);
            let length = (q - p).norm();
            let line = Line3::try_new(p, (q - p) / length)
                .map_err(|_| invalid("a profile segment has no length"))?;
            let edge = b
                .add_edge(Curve3::Line(line), (0.0, length), start, end, t)
                .map_err(built)?;
            Ok((edge, true))
        }
        Piece::Arc {
            center,
            radius,
            start: from,
            sweep,
        } => {
            // The circle always turns counter-clockwise about the frame
            // normal from the arc's clockwise-most end.
            let low = if sweep > 0.0 { from } else { from + sweep };
            let x = frame.dir(low);
            let y = frame.z.cross(&x);
            let circle = Circle3::try_new(frame.at(center, lift), x, y, radius)
                .map_err(|_| invalid("a profile arc has no radius"))?;
            let along = sweep > 0.0;
            let (first, last) = if along { (start, end) } else { (end, start) };
            let edge = b
                .add_edge(Curve3::Circle(circle), (0.0, sweep.abs()), first, last, t)
                .map_err(built)?;
            Ok((edge, along))
        }
        Piece::Spline(ref curve) => {
            let range = curve.domain();
            let edge = b
                .add_edge(
                    Curve3::Spline(frame.lifted(curve, lift)),
                    range,
                    start,
                    end,
                    t,
                )
                .map_err(built)?;
            Ok((edge, true))
        }
    }
}

pub(crate) fn used(edge: EdgeId, forward: bool) -> EdgeUse {
    EdgeUse {
        edge,
        sense: if forward {
            Sense::Forward
        } else {
            Sense::Reversed
        },
    }
}

/// Extrudes a planar profile of straight segments and circle arcs by
/// `direction * distance` (see the module documentation).
pub(crate) fn extrude_profile(
    profile: &Profile,
    direction: Vector3<f64>,
    distance: f64,
    options: &ExtrudeOptions,
    tolerances: &Tolerances,
) -> Result<Body, OperationError> {
    if !(distance.is_finite() && distance > 0.0) {
        return Err(invalid(
            "the extrusion distance must be finite and positive",
        ));
    }
    if options.draft_angle != 0.0 {
        return Err(unsupported("drafted extrusions are not implemented"));
    }
    let length = direction.norm();
    if !(length.is_finite() && length > 0.0) {
        return Err(invalid("the extrusion direction has no length"));
    }
    if profile.loops.is_empty() {
        return Err(invalid("the profile has no loops"));
    }
    let plane = &profile.plane;
    let normal = plane.normal();
    let unit = direction / length;
    let lean = unit.dot(&normal);
    if lean.abs() <= 1.0e-9 {
        return Err(invalid("the extrusion direction lies in the profile plane"));
    }
    let flip = lean < 0.0;
    let loops = oriented_loops(profile, flip)?;
    let frame = Frame {
        origin: plane.origin(),
        x: plane.u_dir().normalize(),
        y: if flip {
            -plane.v_dir().normalize()
        } else {
            plane.v_dir().normalize()
        },
        z: if flip { -normal } else { normal },
    };
    let has_arc = loops
        .iter()
        .flatten()
        .any(|p| matches!(p, Piece::Arc { .. }));
    if has_arc && lean.abs() < 1.0 - 1.0e-12 {
        return Err(unsupported(
            "an arc extruded off the profile normal sweeps an elliptic cylinder",
        ));
    }
    let close = 1.0e-9 * extent(&loops).max(1.0);
    for pieces in &loops {
        for (i, p) in pieces.iter().enumerate() {
            let next = &pieces[(i + 1) % pieces.len()];
            if (p.end() - next.start()).norm() > close.max(tolerances.linear) {
                return Err(invalid("a profile loop is not closed"));
            }
        }
    }
    region::check_region(&loops, close.max(tolerances.linear))?;
    let sweep = unit * distance * if options.symmetric { 2.0 } else { 1.0 };
    let base = if options.symmetric {
        -unit * distance
    } else {
        Vector3::zeros()
    };
    // The lateral direction: exactly the frame normal for a right prism,
    // so arc walls and their cylinders agree to the last bit.
    let lateral = if lean.abs() >= 1.0 - 1.0e-12 {
        frame.z * sweep.norm()
    } else {
        sweep
    };
    let top_lift = base + lateral;
    let t = *tolerances;
    let mut b = BodyBuilder::new();
    let mut walls = Vec::new();
    let mut swept_loops: Vec<Vec<Swept>> = Vec::new();
    // Where loops touch at a point, or one loop passes a point twice, the
    // solid touches itself along the lateral line there: one vertex at
    // each end, shared by the passes, and one lateral edge per pass, so
    // every edge keeps two faces.
    let touch = close.max(tolerances.linear);
    let mut corners: Vec<(Point2<f64>, VertexId, VertexId)> = Vec::new();
    let mut corner = |b: &mut BodyBuilder, at: Point2<f64>| -> (VertexId, VertexId) {
        if let Some(&(_, bottom, top)) = corners.iter().find(|(p, _, _)| (p - at).norm() <= touch) {
            return (bottom, top);
        }
        let ends = (
            b.add_vertex(frame.at(at, base)),
            b.add_vertex(frame.at(at, top_lift)),
        );
        corners.push((at, ends.0, ends.1));
        ends
    };
    for pieces in &loops {
        let (bottoms, tops): (Vec<VertexId>, Vec<VertexId>) =
            pieces.iter().map(|p| corner(&mut b, p.start())).unzip();
        let n = pieces.len();
        let mut laterals = Vec::with_capacity(n);
        for (i, p) in pieces.iter().enumerate() {
            let from = frame.at(p.start(), base);
            let line = Line3::try_new(from, lateral / lateral.norm())
                .map_err(|_| invalid("the extrusion has no length"))?;
            laterals.push(
                b.add_edge(
                    Curve3::Line(line),
                    (0.0, lateral.norm()),
                    bottoms[i],
                    tops[i],
                    &t,
                )
                .map_err(built)?,
            );
        }
        let mut swept = Vec::with_capacity(n);
        for (i, p) in pieces.iter().enumerate() {
            let j = (i + 1) % n;
            let (bottom, along) = cap_edge(&mut b, &frame, p, base, bottoms[i], bottoms[j], &t)?;
            let (top, _) = cap_edge(&mut b, &frame, p, top_lift, tops[i], tops[j], &t)?;
            let surface = match *p {
                Piece::Line { a, b: to } => {
                    let u = frame.at(to, base) - frame.at(a, base);
                    let u = u / u.norm();
                    let v = lateral - u * u.dot(&lateral);
                    let plane = Plane::try_new(frame.at(a, base), u, v / v.norm())
                        .map_err(|_| invalid("a profile segment has no length"))?;
                    Surface::Plane(plane)
                }
                Piece::Arc {
                    center,
                    radius,
                    start,
                    sweep,
                } => {
                    let low = if sweep > 0.0 { start } else { start + sweep };
                    let x = frame.dir(low);
                    let cylinder = Cylinder::try_new(
                        frame.at(center, base),
                        frame.z,
                        x,
                        frame.z.cross(&x),
                        radius,
                    )
                    .map_err(|_| invalid("a profile arc has no radius"))?;
                    Surface::Cylinder(cylinder)
                }
                Piece::Spline(ref curve) => {
                    let basis = Curve3::Spline(frame.lifted(curve, base));
                    let wall = ExtrusionSurface::try_new(basis, lateral)
                        .map_err(|_| invalid("the extrusion has no length"))?;
                    Surface::Extrusion(wall)
                }
            };
            let sense = match p {
                Piece::Line { .. } | Piece::Spline(_) => true,
                Piece::Arc { sweep, .. } => *sweep > 0.0,
            };
            let uses = vec![
                used(bottom, along),
                used(laterals[j], true),
                used(top, !along),
                used(laterals[i], false),
            ];
            let wall = b
                .add_face(surface, sense, vec![Loop { uses }], &t)
                .map_err(built)?;
            walls.push(wall);
            swept.push(Swept { bottom, top, along });
        }
        swept_loops.push(swept);
    }
    let cap = |lift: Vector3<f64>| {
        Plane::try_new(frame.origin + lift, frame.x, frame.y)
            .map_err(|_| invalid("the profile plane is degenerate"))
    };
    let top_loops: Vec<Loop> = swept_loops
        .iter()
        .map(|swept| Loop {
            uses: swept.iter().map(|s| used(s.top, s.along)).collect(),
        })
        .collect();
    let bottom_loops: Vec<Loop> = swept_loops
        .iter()
        .map(|swept| Loop {
            uses: swept
                .iter()
                .rev()
                .map(|s| used(s.bottom, !s.along))
                .collect(),
        })
        .collect();
    let outer: Vec<bool> = (0..loops.len()).map(|i| i == 0).collect();
    let bottom = b
        .add_face(Surface::Plane(cap(base)?), false, bottom_loops, &t)
        .map_err(built)?;
    b.set_face_outer(bottom, outer.clone()).map_err(built)?;
    let top = b
        .add_face(Surface::Plane(cap(top_lift)?), true, top_loops, &t)
        .map_err(built)?;
    b.set_face_outer(top, outer).map_err(built)?;
    let mut faces = vec![bottom, top];
    faces.extend(walls);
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

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::operations::extrude;
    use ocad_geom::{Circle2, Line2, TrimmedCurve2};
    use ocad_topo::SolidId;
    use std::f64::consts::{FRAC_PI_2, PI};

    fn line(a: [f64; 2], b: [f64; 2]) -> Curve2 {
        let a = Point2::new(a[0], a[1]);
        let b = Point2::new(b[0], b[1]);
        let length = (b - a).norm();
        Curve2::Trimmed(Box::new(TrimmedCurve2 {
            basis: Curve2::Line(Line2::try_new(a, b - a).unwrap()),
            u1: 0.0,
            u2: length,
            sense: true,
        }))
    }

    fn arc(center: [f64; 2], radius: f64, start: f64, sweep: f64) -> Curve2 {
        let circle = Circle2::try_new(
            Point2::new(center[0], center[1]),
            Vector2::x(),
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

    fn xy() -> Plane {
        Plane::try_new(Point3::new(1.0, 2.0, 3.0), Vector3::x(), Vector3::y()).unwrap()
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

    #[test]
    fn an_l_profile_extrudes_to_its_area_times_height() {
        let profile = Profile::new(
            xy(),
            vec![polygon(&[
                [0.0, 0.0],
                [4.0, 0.0],
                [4.0, 1.0],
                [1.0, 1.0],
                [1.0, 3.0],
                [0.0, 3.0],
            ])],
        );
        let t = Tolerances::spike();
        let body = extrude(&profile, Vector3::z(), 2.0, &ExtrudeOptions::default(), &t).unwrap();
        assert_eq!(body.topo().len_faces(), 8);
        let (volume, area) = measures(&body);
        close(volume, 6.0 * 2.0);
        close(area, 2.0 * 6.0 + 14.0 * 2.0);
    }

    /// A rational quadratic from `a` to `b` with its corner at `apex`.
    fn conic(a: [f64; 2], apex: [f64; 2], b: [f64; 2], w: f64) -> Curve2 {
        let at = |p: [f64; 2], w: f64| Vector4::new(p[0], p[1], 0.0, w);
        let knots = vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0];
        let controls = vec![at(a, 1.0), at(apex, w), at(b, 1.0)];
        Curve2::Spline(BSplineCurve::try_new(2, knots, controls).unwrap())
    }

    /// The ellipse of half axes `a` and `b` in four arcs.
    fn ellipse(a: f64, b: f64) -> Vec<Curve2> {
        let w = 0.5_f64.sqrt();
        vec![
            conic([a, 0.0], [a, b], [0.0, b], w),
            conic([0.0, b], [-a, b], [-a, 0.0], w),
            conic([-a, 0.0], [-a, -b], [0.0, -b], w),
            conic([0.0, -b], [a, -b], [a, 0.0], w),
        ]
    }

    #[test]
    fn an_ellipse_in_four_arcs_has_one_wall() {
        let t = Tolerances::spike();
        let profile = Profile::new(xy(), vec![ellipse(3.0, 2.0)]);
        for direction in [Vector3::z(), -Vector3::z()] {
            let options = ExtrudeOptions::default();
            let body = extrude(&profile, direction, 2.0, &options, &t).unwrap();
            assert_eq!(body.topo().len_faces(), 3);
            close(measures(&body).0, 12.0 * PI);
        }
    }

    #[test]
    fn a_parabola_on_a_chord_is_two_thirds_of_its_box() {
        let t = Tolerances::spike();
        let arch = conic([2.0, 0.0], [0.0, 6.0], [-2.0, 0.0], 1.0);
        let profile = Profile::new(xy(), vec![vec![line([-2.0, 0.0], [2.0, 0.0]), arch]]);
        let options = ExtrudeOptions::default();
        let body = extrude(&profile, Vector3::z(), 2.0, &options, &t).unwrap();
        close(measures(&body).0, 2.0 * 4.0 * 3.0 * 2.0 / 3.0);
    }

    #[test]
    fn a_spline_that_crosses_itself_or_its_hole_is_refused() {
        let t = Tolerances::spike();
        let made = |loops: Vec<Vec<Curve2>>| {
            let options = ExtrudeOptions::default();
            extrude(&Profile::new(xy(), loops), Vector3::z(), 1.0, &options, &t)
        };
        let hole = |r: f64| vec![arc([0.0, 0.0], r, 0.0, TAU)];
        assert!(made(vec![ellipse(3.0, 2.0), hole(1.9)]).is_ok());
        made(vec![ellipse(3.0, 2.0), hole(2.0)]).unwrap();
        assert!(made(vec![ellipse(3.0, 2.0), hole(2.1)]).is_err());
        assert!(made(vec![hole(1.0), ellipse(3.0, 2.0)]).is_err());
        let at = |x: f64, y: f64| Vector4::new(x, y, 0.0, 1.0);
        let knots = vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
        let controls = vec![at(-1.0, 0.0), at(5.0, 4.0), at(-5.0, 4.0), at(1.0, 0.0)];
        let twist = Curve2::Spline(BSplineCurve::try_new(3, knots, controls).unwrap());
        assert!(made(vec![vec![twist, line([1.0, 0.0], [-1.0, 0.0])]]).is_err());
    }

    #[test]
    fn a_spline_of_degree_one_is_its_polygon() {
        let t = Tolerances::spike();
        let at = |x: f64, y: f64| Vector4::new(x, y, 0.0, 1.0);
        let knots = vec![0.0, 0.0, 1.0, 2.0, 3.0, 3.0];
        let controls = vec![at(0.0, 0.0), at(3.0, 0.0), at(0.0, 2.0), at(0.0, 0.0)];
        let triangle = Curve2::Spline(BSplineCurve::try_new(1, knots, controls).unwrap());
        let profile = Profile::new(xy(), vec![vec![triangle]]);
        let options = ExtrudeOptions::default();
        let body = extrude(&profile, Vector3::z(), 2.0, &options, &t).unwrap();
        assert_eq!(body.topo().len_faces(), 5);
        close(measures(&body).0, 6.0);
    }

    #[test]
    fn a_clockwise_profile_extruded_against_its_normal_is_the_same_solid() {
        let mut points = vec![
            [0.0, 0.0],
            [4.0, 0.0],
            [4.0, 1.0],
            [1.0, 1.0],
            [1.0, 3.0],
            [0.0, 3.0],
        ];
        points.reverse();
        let profile = Profile::new(xy(), vec![polygon(&points)]);
        let t = Tolerances::spike();
        let body = extrude(&profile, -Vector3::z(), 2.0, &ExtrudeOptions::default(), &t).unwrap();
        let (volume, area) = measures(&body);
        close(volume, 12.0);
        close(area, 40.0);
    }

    #[test]
    fn rounded_and_notched_profiles_take_cylinder_walls() {
        // A 6 x 4 rectangle with its two right corners rounded by 1
        // (convex arcs) and a quarter-round notch of radius 1 cut into
        // its left side's middle (a concave arc), and a hole of radius
        // 0.5, drawn counter-clockwise like the outer loop.
        let outer = vec![
            line([0.0, 0.0], [5.0, 0.0]),
            arc([5.0, 1.0], 1.0, -FRAC_PI_2, FRAC_PI_2),
            line([6.0, 1.0], [6.0, 3.0]),
            arc([5.0, 3.0], 1.0, 0.0, FRAC_PI_2),
            line([5.0, 4.0], [0.0, 4.0]),
            line([0.0, 4.0], [0.0, 3.0]),
            arc([0.0, 2.0], 1.0, FRAC_PI_2, -PI),
            line([0.0, 1.0], [0.0, 0.0]),
        ];
        let hole = vec![arc([3.0, 2.0], 0.5, 0.0, 2.0 * PI)];
        let profile = Profile::new(xy(), vec![outer, hole]);
        let t = Tolerances::spike();
        let h = 1.5;
        let body = extrude(&profile, Vector3::z(), h, &ExtrudeOptions::default(), &t).unwrap();
        let area = 24.0 - 2.0 * (1.0 - PI / 4.0) - PI / 2.0 - PI * 0.25;
        let perimeter = 5.0 + FRAC_PI_2 + 2.0 + FRAC_PI_2 + 5.0 + 1.0 + PI + 1.0 + PI;
        let (volume, surface) = measures(&body);
        close(volume, area * h);
        close(surface, 2.0 * area + perimeter * h);
    }

    #[test]
    fn a_whole_circle_extrudes_to_a_cylinder() {
        let disk =
            Curve2::Circle(Circle2::try_new(Point2::origin(), Vector2::x(), None, 2.0).unwrap());
        let profile = Profile::new(xy(), vec![vec![disk]]);
        let t = Tolerances::spike();
        let options = ExtrudeOptions {
            symmetric: true,
            ..ExtrudeOptions::default()
        };
        let body = extrude(&profile, Vector3::z(), 1.0, &options, &t).unwrap();
        assert_eq!(body.topo().len_faces(), 3);
        let (volume, area) = measures(&body);
        close(volume, PI * 4.0 * 2.0);
        close(area, 2.0 * PI * 4.0 + 2.0 * PI * 2.0 * 2.0);
    }

    #[test]
    fn a_slanted_polygon_extrusion_keeps_its_volume() {
        let profile = Profile::new(xy(), vec![polygon(&[[0.0, 0.0], [2.0, 0.0], [0.0, 2.0]])]);
        let t = Tolerances::spike();
        let direction = Vector3::new(1.0, 0.5, 2.0);
        let body = extrude(&profile, direction, 3.0, &ExtrudeOptions::default(), &t).unwrap();
        let (volume, _) = measures(&body);
        close(volume, 2.0 * 3.0 * 2.0 / direction.norm());
    }

    #[test]
    fn bad_profiles_are_refused() {
        let t = Tolerances::spike();
        let options = ExtrudeOptions::default();
        let open = Profile::new(
            xy(),
            vec![vec![
                line([0.0, 0.0], [1.0, 0.0]),
                line([1.0, 0.0], [1.0, 1.0]),
            ]],
        );
        assert!(matches!(
            extrude(&open, Vector3::z(), 1.0, &options, &t),
            Err(OperationError::InvalidInput { .. })
        ));
        let square = Profile::new(
            xy(),
            vec![polygon(&[[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]])],
        );
        assert!(matches!(
            extrude(&square, Vector3::z(), 0.0, &options, &t),
            Err(OperationError::InvalidInput { .. })
        ));
        assert!(matches!(
            extrude(&square, Vector3::x(), 1.0, &options, &t),
            Err(OperationError::InvalidInput { .. })
        ));
        let disk = Profile::new(xy(), vec![vec![arc([0.0, 0.0], 1.0, 0.0, 2.0 * PI)]]);
        assert!(matches!(
            extrude(&disk, Vector3::new(1.0, 0.0, 1.0), 1.0, &options, &t),
            Err(OperationError::UnsupportedGeometry { .. })
        ));
    }

    fn refused(profile: &Profile) -> bool {
        let t = Tolerances::spike();
        matches!(
            extrude(profile, Vector3::z(), 1.0, &ExtrudeOptions::default(), &t),
            Err(OperationError::InvalidInput { .. })
        )
    }

    /// The protocol's profile rules: loops that cross or run along each
    /// other or themselves, and a hole outside the outline, are refused.
    #[test]
    fn crossing_overlapping_and_stray_hole_profiles_are_refused() {
        let s = 2.885955372278001;
        let stray = Profile::new(
            xy(),
            vec![
                polygon(&[[0.0, 0.0], [s, 0.0], [s, s], [0.0, s]]),
                vec![arc([3.0 * s, 3.0 * s], 1.0, 0.0, -2.0 * PI)],
            ],
        );
        assert!(refused(&stray), "a hole outside the outline");
        // The suite's curved self-crossing: the arc over the triangle cuts
        // both of its slanted sides.
        let r = 0.747255092290559;
        let curved = Profile::new(
            xy(),
            vec![vec![
                line([0.0, 0.0], [1.1208826384358384, 1.494510184581118]),
                line([1.1208826384358384, 1.494510184581118], [2.0 * r, 0.0]),
                arc([r, 0.0], r, 0.0, PI),
            ]],
        );
        assert!(refused(&curved), "an arc crossing its own loop");
        let bow_tie = Profile::new(
            xy(),
            vec![polygon(&[[0.0, 0.0], [2.0, 2.0], [2.0, 0.0], [0.0, 2.0]])],
        );
        assert!(refused(&bow_tie), "a straight self-crossing");
        let doubled = Profile::new(
            xy(),
            vec![polygon(&[[0.0, 0.0], [3.0, 0.0], [1.0, 0.0], [1.0, 2.0]])],
        );
        assert!(refused(&doubled), "a side running back along itself");
        let crossing_hole = Profile::new(
            xy(),
            vec![
                polygon(&[[0.0, 0.0], [4.0, 0.0], [4.0, 4.0], [0.0, 4.0]]),
                vec![arc([4.0, 2.0], 1.0, 0.0, -2.0 * PI)],
            ],
        );
        assert!(refused(&crossing_hole), "a hole crossing the outline");
    }

    /// Loops that touch at isolated points without crossing are built: two
    /// squares meeting at a corner, and a hole touching the outline.
    #[test]
    fn profiles_that_touch_without_crossing_are_built() {
        let t = Tolerances::spike();
        let options = ExtrudeOptions::default();
        let s = 3.0;
        let cubes = Profile::new(
            xy(),
            vec![polygon(&[
                [0.0, 0.0],
                [s, 0.0],
                [s, s],
                [2.0 * s, s],
                [2.0 * s, 2.0 * s],
                [s, 2.0 * s],
                [s, s],
                [0.0, s],
            ])],
        );
        let body = extrude(&cubes, Vector3::z(), s, &options, &t).unwrap();
        close(measures(&body).0, 2.0 * s * s * s);
        // The corner both squares pass is one vertex at each end, with a
        // lateral edge for each pass: 7 corners, 8 laterals.
        assert_eq!(body.topo().len_vertices(), 14);
        assert_eq!(body.topo().len_edges(), 8 * 3);
        let touching_hole = Profile::new(
            xy(),
            vec![
                polygon(&[[0.0, 0.0], [4.0, 0.0], [4.0, 4.0], [0.0, 4.0]]),
                vec![arc([2.0, 1.0], 1.0, 0.0, -2.0 * PI)],
            ],
        );
        let body = extrude(&touching_hole, Vector3::z(), 2.0, &options, &t).unwrap();
        close(measures(&body).0, (16.0 - PI) * 2.0);
    }

    #[test]
    fn spline_walls_cut_each_other_in_rulings() {
        let t = Tolerances::spike();
        let options = ExtrudeOptions::default();
        let prism = |a: f64, b: f64, z: f64| {
            let base = Plane::try_new(Point3::new(0.0, 0.0, z), Vector3::x(), Vector3::y());
            let profile = Profile::new(base.unwrap(), vec![ellipse(a, b)]);
            extrude(&profile, Vector3::z(), 4.0, &options, &t).unwrap()
        };
        let (round, other) = (prism(3.0, 2.0, 0.0), prism(2.0, 3.0, 1.0));
        // Two ellipses crossed at a right angle share `4 a b atan(b / a)`.
        let shared = 4.0 * 6.0 * (2.0_f64 / 3.0).atan() * 3.0;
        let whole = 6.0 * PI * 4.0;
        for (op, want) in [
            (crate::BoolOp::Common, shared),
            (crate::BoolOp::Fuse, 2.0 * whole - shared),
            (crate::BoolOp::Cut, whole - shared),
        ] {
            let body = crate::boolean_with_builder(op, &round, &other, &t).unwrap();
            close(measures(&body).0, want);
        }
    }

    #[test]
    fn a_spline_bar_runs_through_a_spline_post_across_both_seams() {
        let t = Tolerances::spike();
        let options = ExtrudeOptions::default();
        let prism = |base: Plane, a: f64, b: f64, height: f64| {
            let along = base.normal();
            let profile = Profile::new(base, vec![ellipse(a, b)]);
            extrude(&profile, along, height, &options, &t).unwrap()
        };
        let foot = Point3::new(0.0, 0.0, -4.0);
        let post = Plane::try_new(foot, Vector3::x(), Vector3::y()).unwrap();
        let start = Point3::new(-5.0, 0.0, 0.0);
        let bar = Plane::try_new(start, Vector3::y(), Vector3::z()).unwrap();
        let (post, bar) = (prism(post, 3.0, 2.0, 8.0), prism(bar, 1.5, 1.0, 10.0));
        // `12 sqrt(1 - y^2 / 4) sqrt(1 - y^2 / 2.25)` over the bar's width.
        let shared = 26.1131656461;
        for (op, want) in [
            (crate::BoolOp::Common, shared),
            (crate::BoolOp::Cut, 48.0 * PI - shared),
            (crate::BoolOp::Fuse, 63.0 * PI - shared),
        ] {
            let body = crate::boolean_with_builder(op, &post, &bar, &t).unwrap();
            let got: f64 = (0..body.topo().len_solids())
                .map(|k| ocad_topoalgo::solid_volume(&body, SolidId(k as u32), &t).unwrap())
                .sum();
            assert!(
                (got - want).abs() <= 1.0e-5,
                "{op:?}: got {got}, want {want}"
            );
        }
    }

    #[test]
    fn nearly_equal_spline_walls_cross_at_a_slight_angle() {
        let t = Tolerances::spike();
        let options = ExtrudeOptions::default();
        let prism = |half: f64, x: f64, z: f64| {
            let base = Plane::try_new(Point3::new(x, 0.0, z), Vector3::x(), Vector3::y());
            let profile = Profile::new(base.unwrap(), vec![ellipse(half, 2.0)]);
            extrude(&profile, Vector3::z(), 4.0, &options, &t).unwrap()
        };
        let volume = |op, a: &Body, b: &Body| -> f64 {
            let body = crate::boolean_with_builder(op, a, b, &t).unwrap();
            (0..body.topo().len_solids())
                .map(|k| ocad_topoalgo::solid_volume(&body, SolidId(k as u32), &t).unwrap())
                .sum()
        };
        // Two equal circles `d` apart share `2 acos(d / 2) - d sqrt(1 - d^2 / 4)`
        // of a unit radius; the ellipse scales it by both half axes.
        let d = 0.02_f64 / 3.0;
        let even = 6.0 * (2.0 * (d / 2.0).acos() - d * (1.0 - d * d / 4.0).sqrt()) * 3.0;
        // The second pair crosses unevenly: one wall runs outside the other
        // over more than half a turn, the seam within.
        for (half, x, shared) in [(3.0, 0.02, Some(even)), (3.02, 0.015, None)] {
            let (round, other) = (prism(3.0, 0.0, 0.0), prism(half, x, 1.0));
            let (whole, second) = (24.0 * PI, 8.0 * half * PI);
            let common = volume(crate::BoolOp::Common, &round, &other);
            assert!(common > 0.98 * 0.75 * whole && common < 0.75 * whole);
            if let Some(shared) = shared {
                assert!((common - shared).abs() < 1.0e-6, "{common} {shared}");
            }
            let cut = volume(crate::BoolOp::Cut, &round, &other);
            assert!((cut - (whole - common)).abs() < 1.0e-6, "{cut} {common}");
            let fuse = volume(crate::BoolOp::Fuse, &round, &other);
            let sum = whole + second - common;
            assert!((fuse - sum).abs() < 1.0e-6, "{fuse} {sum}");
        }
    }
}
