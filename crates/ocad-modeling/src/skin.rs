//! Solids skinned over stations: the same loops of pieces at each station,
//! joined by lateral edges and walls, and closed by a cap at either end.
//! Ruled lofts, sweeps along lines and arcs, and blocks under a height field
//! are all built this way.
//!
//! Every station's loops lie to the left of their material seen against the
//! travel: the outline counter-clockwise, the holes clockwise. A wall's loop
//! runs forward along the lower station, up, back along the upper one and
//! down, which is counter-clockwise from outside. Whether the wall's carrier
//! agrees with that is read off the carrier itself.

use nalgebra::{Point2, Point3, Vector3, Vector4};
use ocad_brep::{Body, Curve3, ExtrusionSurface, RevolutionSurface, Surface};
use ocad_build::BodyBuilder;
use ocad_geom::{
    BSplineCurve, BSplineSurface, Circle3, Cone, Cylinder, Line3, Plane, Sphere, Torus,
};
use ocad_math::Tolerances;
use ocad_math::deterministic::{atan, cos, sin};
use ocad_topo::{EdgeId, FaceUse, Loop, Sense, VertexId};

use crate::extrude::region::check_region;
use crate::extrude::{Frame, Piece, extent, invalid, oriented_loops, unsupported, used};
use crate::operations::{OperationError, Profile};

mod path;
mod smooth;
mod track;
pub(crate) use path::sweep_along;
pub(crate) use smooth::smooth_loft;
pub(crate) use track::screw_profile;

/// A curve run over `range`, along the loop's travel or against it.
#[derive(Debug, Clone)]
struct Rail {
    curve: Curve3,
    range: (f64, f64),
    along: bool,
}

impl Rail {
    fn line(p: Point3<f64>, q: Point3<f64>) -> Result<Rail, OperationError> {
        let length = (q - p).norm();
        let line = Line3::try_new(p, (q - p) / length)
            .map_err(|_| invalid("an edge of the solid has no length"))?;
        Ok(Rail {
            curve: Curve3::Line(line),
            range: (0.0, length),
            along: true,
        })
    }

    fn spline(curve: BSplineCurve) -> Rail {
        Rail {
            range: curve.domain(),
            curve: Curve3::Spline(curve),
            along: true,
        }
    }

    /// One piece of a profile drawn in `frame`.
    fn drawn(frame: &Frame, piece: &Piece) -> Result<Rail, OperationError> {
        let flat = Vector3::zeros();
        match *piece {
            Piece::Line { a, b } => Rail::line(frame.at(a, flat), frame.at(b, flat)),
            Piece::Arc {
                center,
                radius,
                start,
                sweep,
            } => {
                let x = dir(frame, low(start, sweep));
                let circle = Circle3::try_new(frame.at(center, flat), x, frame.z.cross(&x), radius)
                    .map_err(|_| invalid("a profile arc has no radius"))?;
                Ok(Rail {
                    curve: Curve3::Circle(circle),
                    range: (0.0, sweep.abs()),
                    along: sweep > 0.0,
                })
            }
            Piece::Spline(ref curve) => Ok(Rail::spline(frame.lifted(curve, flat))),
        }
    }

    /// The point halfway along and the direction of travel there.
    fn middle(&self) -> Result<(Point3<f64>, Vector3<f64>), OperationError> {
        let t = 0.5 * (self.range.0 + self.range.1);
        let lost = |_| invalid("an edge of the solid cannot be evaluated");
        let way = self.curve.derivative(t).map_err(lost)?;
        let point = self.curve.point(t).map_err(lost)?;
        Ok((point, if self.along { way } else { -way }))
    }
}

/// The end of an arc from which it turns counter-clockwise.
fn low(start: f64, sweep: f64) -> f64 {
    if sweep > 0.0 { start } else { start + sweep }
}

fn dir(frame: &Frame, angle: f64) -> Vector3<f64> {
    cos(angle) * frame.x + sin(angle) * frame.y
}

/// One loop of the solid: `rails` and `corners` at each station, `laterals`
/// and `walls` between each two.
#[derive(Default)]
struct Side {
    corners: Vec<Vec<Point3<f64>>>,
    rails: Vec<Vec<Rail>>,
    laterals: Vec<Vec<Rail>>,
    walls: Vec<Vec<Surface>>,
}

struct Skin {
    sides: Vec<Side>,
    /// The surfaces closing the first station and the last, and the way out
    /// of the solid there.
    caps: [(Surface, Vector3<f64>); 2],
}

fn built(error: ocad_build::BuildError) -> OperationError {
    unsupported(format!("skin: {error}"))
}

/// Whether `surface`'s own normal at `point` leans along `outward`.
fn faces(
    surface: &Surface,
    point: Point3<f64>,
    outward: &Vector3<f64>,
) -> Result<bool, OperationError> {
    let (u, v) = ocad_topoalgo::surface_to_uv(surface, point)
        .map_err(|_| unsupported("a wall's carrier cannot place its edge"))?;
    let (du, dv) = surface
        .derivatives(u, v)
        .map_err(|_| unsupported("a wall's carrier has no derivatives at its edge"))?;
    Ok(du.cross(&dv).dot(outward) > 0.0)
}

impl Skin {
    fn assemble(self, tolerances: &Tolerances) -> Result<Body, OperationError> {
        let t = *tolerances;
        let mut b = BodyBuilder::new();
        let add = |b: &mut BodyBuilder, rail: &Rail, from: VertexId, to: VertexId| {
            let (first, last) = if rail.along { (from, to) } else { (to, from) };
            b.add_edge(rail.curve.clone(), rail.range, first, last, &t)
                .map_err(built)
        };
        let mut shell = Vec::new();
        let mut caps: [Vec<Loop>; 2] = [Vec::new(), Vec::new()];
        // Loops touching at a point share its vertex.
        let mut known: Vec<(usize, Point3<f64>, VertexId)> = Vec::new();
        for side in &self.sides {
            let last = side.corners.len() - 1;
            let mut lower: Vec<(VertexId, EdgeId)> = Vec::new();
            for (k, corners) in side.corners.iter().enumerate() {
                let vertices: Vec<VertexId> = corners
                    .iter()
                    .map(|&p| {
                        let old = known
                            .iter()
                            .find(|(station, q, _)| *station == k && (q - p).norm() <= t.linear);
                        old.map(|&(_, _, v)| v).unwrap_or_else(|| {
                            let v = b.add_vertex(p);
                            known.push((k, p, v));
                            v
                        })
                    })
                    .collect();
                let n = vertices.len();
                let rails = &side.rails[k];
                let edges = (0..n)
                    .map(|i| add(&mut b, &rails[i], vertices[i], vertices[(i + 1) % n]))
                    .collect::<Result<Vec<_>, _>>()?;
                if k > 0 {
                    let (rises, walls) = (&side.laterals[k - 1], &side.walls[k - 1]);
                    let laterals = (0..n)
                        .map(|i| add(&mut b, &rises[i], lower[i].0, vertices[i]))
                        .collect::<Result<Vec<_>, _>>()?;
                    for (i, wall) in walls.iter().enumerate() {
                        let j = (i + 1) % n;
                        let below = &side.rails[k - 1][i];
                        // Only at their common corner do the two span the wall's
                        // tangent plane.
                        let (at, way) = below.start()?;
                        let (_, rise) = rises[i].start()?;
                        let sense = faces(wall, at, &way.cross(&rise))?;
                        let uses = vec![
                            used(lower[i].1, below.along),
                            used(laterals[j], rises[j].along),
                            used(edges[i], !rails[i].along),
                            used(laterals[i], !rises[i].along),
                        ];
                        shell.push(
                            b.add_face(wall.clone(), sense, vec![Loop { uses }], &t)
                                .map_err(built)?,
                        );
                    }
                }
                let around = || edges.iter().zip(rails).map(|(&e, r)| (e, r.along));
                if k == 0 {
                    let uses = around().rev().map(|(e, along)| used(e, !along)).collect();
                    caps[0].push(Loop { uses });
                }
                if k == last {
                    let uses = around().map(|(e, along)| used(e, along)).collect();
                    caps[1].push(Loop { uses });
                }
                lower = vertices.into_iter().zip(edges).collect();
            }
        }
        for (end, ((surface, outward), loops)) in self.caps.into_iter().zip(caps).enumerate() {
            let stations = &self.sides[0].rails;
            let rails = if end == 0 {
                stations.first()
            } else {
                stations.last()
            };
            let rail = rails
                .and_then(|r| r.first())
                .ok_or_else(|| invalid("the profile has no loops"))?;
            let sense = faces(&surface, rail.middle()?.0, &outward)?;
            let outer = (0..loops.len()).map(|i| i == 0).collect();
            let face = b.add_face(surface, sense, loops, &t).map_err(built)?;
            b.set_face_outer(face, outer).map_err(built)?;
            shell.push(face);
        }
        let shell = shell.into_iter().map(|face| FaceUse {
            face,
            sense: Sense::Forward,
        });
        let shell = b.add_shell(shell.collect(), &t).map_err(built)?;
        b.add_solid(shell).map_err(built)?;
        Ok(b.build())
    }
}

impl Rail {
    /// The point the rail sets out from and its direction there.
    fn start(&self) -> Result<(Point3<f64>, Vector3<f64>), OperationError> {
        let t = if self.along {
            self.range.0
        } else {
            self.range.1
        };
        let lost = |_| invalid("an edge of the solid cannot be evaluated");
        let way = self.curve.derivative(t).map_err(lost)?;
        let point = self.curve.point(t).map_err(lost)?;
        Ok((point, if self.along { way } else { -way }))
    }
}

fn plane_of(frame: &Frame) -> Result<Surface, OperationError> {
    Plane::try_new(frame.origin, frame.x, frame.y)
        .map(Surface::Plane)
        .map_err(|_| invalid("the profile plane is degenerate"))
}

/// The profile's frame turned so that its normal leans along `travel`.
fn frame_along(profile: &Profile, travel: &Vector3<f64>) -> Result<(Frame, bool), OperationError> {
    let plane = &profile.plane;
    let normal = plane.normal();
    let lean = normal.dot(travel);
    if lean.abs() <= 1.0e-9 * travel.norm() {
        return Err(invalid("the travel lies in the profile's plane"));
    }
    let flip = lean < 0.0;
    let turn = if flip { -1.0 } else { 1.0 };
    let frame = Frame {
        origin: plane.origin(),
        x: plane.u_dir().normalize(),
        y: turn * plane.v_dir().normalize(),
        z: turn * normal,
    };
    Ok((frame, flip))
}

/// The profile's loops in its frame, checked to bound one region.
fn region(
    profile: &Profile,
    flip: bool,
    tolerances: &Tolerances,
) -> Result<Vec<Vec<Piece>>, OperationError> {
    if profile.loops.is_empty() {
        return Err(invalid("the profile has no loops"));
    }
    let loops = oriented_loops(profile, flip)?;
    let close = (1.0e-9 * extent(&loops).max(1.0)).max(tolerances.linear);
    for pieces in &loops {
        for (i, p) in pieces.iter().enumerate() {
            let next = &pieces[(i + 1) % pieces.len()];
            if (p.end() - next.start()).norm() > close {
                return Err(invalid("a profile loop is not closed"));
            }
        }
    }
    check_region(&loops, close)?;
    Ok(loops)
}

/// A block standing on the rectangle `size` of `base`'s plane, under the
/// clamped bicubic height field over the unit square with coefficients
/// `heights[i][j]`, placed at the knots' Greville abscissae.
pub(crate) fn height_field_block(
    base: &Plane,
    size: [f64; 2],
    knots: [&[f64]; 2],
    heights: &[Vec<f64>],
    tolerances: &Tolerances,
) -> Result<Body, OperationError> {
    let (rows, columns) = (heights.len(), heights.first().map_or(0, Vec::len));
    if rows < 4 || columns < 4 || heights.iter().any(|row| row.len() != columns) {
        return Err(invalid("the heights form no grid of cubic coefficients"));
    }
    if !size.iter().all(|s| s.is_finite() && *s > 0.0) {
        return Err(invalid("the block's sides must be positive"));
    }
    if !heights.iter().flatten().all(|h| h.is_finite() && *h > 0.0) {
        return Err(invalid("the block's heights must be positive"));
    }
    for (knots, count) in knots.iter().zip([rows, columns]) {
        let clamped = knots.len() == count + 4
            && knots[..4].iter().all(|&k| k == 0.0)
            && knots[count..].iter().all(|&k| k == 1.0)
            && knots.windows(2).all(|w| w[0] <= w[1]);
        if !clamped {
            return Err(invalid("the block's knots are not clamped on [0, 1]"));
        }
    }
    let (x, y) = (base.u_dir().normalize(), base.v_dir().normalize());
    let z = base.normal();
    let place = |knots: &[f64], i: usize| knots[i + 1..=i + 3].iter().sum::<f64>() / 3.0;
    let foot = |i: usize, j: usize| {
        base.origin() + x * (size[0] * place(knots[0], i)) + y * (size[1] * place(knots[1], j))
    };
    let pole = |i: usize, j: usize| (foot(i, j) + z * heights[i][j]).coords.push(1.0);
    let net: Vec<Vector4<f64>> = (0..columns)
        .flat_map(|j| (0..rows).map(move |i| (i, j)))
        .map(|(i, j)| pole(i, j))
        .collect();
    let top = BSplineSurface::try_new(3, 3, knots[0].to_vec(), knots[1].to_vec(), net)
        .map_err(|_| invalid("the height field makes no surface"))?;
    let border = |axis: usize, poles: Vec<Vector4<f64>>, along: bool| {
        let curve = BSplineCurve::try_new(3, knots[axis].to_vec(), poles)
            .map_err(|_| invalid("the height field makes no edge"))?;
        Ok(Rail {
            along,
            ..Rail::spline(curve)
        })
    };
    let (r, c) = (rows - 1, columns - 1);
    let ends = [(0, 0), (r, 0), (r, c), (0, c)];
    let floor = ends.map(|(i, j)| foot(i, j));
    let roof = ends.map(|(i, j)| foot(i, j) + z * heights[i][j]);
    let rails = vec![
        border(0, (0..rows).map(|i| pole(i, 0)).collect(), true)?,
        border(1, (0..columns).map(|j| pole(r, j)).collect(), true)?,
        border(0, (0..rows).map(|i| pole(i, c)).collect(), false)?,
        border(1, (0..columns).map(|j| pole(0, j)).collect(), false)?,
    ];
    let walls = (0..4)
        .map(|k| {
            let way = (floor[(k + 1) % 4] - floor[k]).normalize();
            Plane::try_new(floor[k], way, z)
                .map(Surface::Plane)
                .map_err(|_| invalid("the block's sides must be positive"))
        })
        .collect::<Result<Vec<_>, _>>()?;
    let side = Side {
        rails: vec![
            (0..4)
                .map(|k| Rail::line(floor[k], floor[(k + 1) % 4]))
                .collect::<Result<_, _>>()?,
            rails,
        ],
        laterals: vec![
            (0..4)
                .map(|k| Rail::line(floor[k], roof[k]))
                .collect::<Result<_, _>>()?,
        ],
        walls: vec![walls],
        corners: vec![floor.to_vec(), roof.to_vec()],
    };
    let caps = [
        (Surface::Plane(base.clone()), -z),
        (Surface::Spline(top), z),
    ];
    Skin {
        sides: vec![side],
        caps,
    }
    .assemble(tolerances)
}

/// An arc as a rational quadratic spline over `[0, 1]`, of `spans` pieces.
fn rational_arc(
    center: Point2<f64>,
    radius: f64,
    start: f64,
    sweep: f64,
    spans: usize,
) -> BSplineCurve2 {
    let half = 0.5 * sweep / spans as f64;
    let mut poles = Vec::with_capacity(2 * spans + 1);
    let mut knots = vec![0.0; 3];
    for k in 0..=2 * spans {
        let angle = start + half * k as f64;
        let (w, r) = if k % 2 == 0 {
            (1.0, radius)
        } else {
            (cos(half), radius / cos(half))
        };
        poles.push((
            center + r * nalgebra::Vector2::new(cos(angle), sin(angle)),
            w,
        ));
        if k % 2 == 0 && k > 0 && k < 2 * spans {
            let at = k as f64 / (2 * spans) as f64;
            knots.extend([at, at]);
        }
    }
    knots.extend([1.0; 3]);
    BSplineCurve2 {
        degree: 2,
        knots,
        poles,
    }
}

/// A spline in a profile's plane: poles with their weights.
struct BSplineCurve2 {
    degree: usize,
    knots: Vec<f64>,
    poles: Vec<(Point2<f64>, f64)>,
}

impl BSplineCurve2 {
    fn of(piece: &Piece) -> BSplineCurve2 {
        match *piece {
            Piece::Line { a, b } => BSplineCurve2 {
                degree: 1,
                knots: vec![0.0, 0.0, 1.0, 1.0],
                poles: vec![(a, 1.0), (b, 1.0)],
            },
            Piece::Arc {
                center,
                radius,
                start,
                sweep,
            } => {
                let quarters = sweep.abs() / std::f64::consts::FRAC_PI_2;
                rational_arc(
                    center,
                    radius,
                    start,
                    sweep,
                    quarters.ceil().max(1.0) as usize,
                )
            }
            Piece::Spline(ref curve) => {
                let (lo, hi) = curve.domain();
                BSplineCurve2 {
                    degree: curve.degree(),
                    knots: curve.knots().iter().map(|k| (k - lo) / (hi - lo)).collect(),
                    poles: curve
                        .controls()
                        .iter()
                        .map(|c| (Point2::new(c.x, c.y), c.w))
                        .collect(),
                }
            }
        }
    }

    fn lifted(&self, frame: &Frame) -> Vec<Vector4<f64>> {
        let pole = |&(p, w): &(Point2<f64>, f64)| frame.at(p, Vector3::zeros()).coords.push(w);
        self.poles.iter().map(pole).collect()
    }
}

/// The wall ruled between a piece and the one above it.
fn ruled_wall(frames: [&Frame; 2], pieces: [&Piece; 2]) -> Result<Surface, OperationError> {
    let [below, above] = frames;
    let flat = Vector3::zeros();
    if let [Piece::Line { a, b }, Piece::Line { a: c, b: d }] = pieces {
        let (p, q) = (below.at(*a, flat), below.at(*b, flat));
        let (r, s) = (above.at(*c, flat), above.at(*d, flat));
        let normal = (q - p).cross(&(r - p));
        let reach = (q - p).norm().max((r - p).norm()).max((s - p).norm());
        if (s - p).dot(&normal).abs() <= 1.0e-12 * reach * normal.norm() {
            let u = (q - p).normalize();
            let v = (r - p) - u * u.dot(&(r - p));
            return Plane::try_new(p, u, v.normalize())
                .map(Surface::Plane)
                .map_err(|_| invalid("a profile segment has no length"));
        }
    }
    if let [
        Piece::Arc {
            center: c0,
            radius: r0,
            start: s0,
            sweep: w0,
        },
        Piece::Arc {
            center: c1,
            radius: r1,
            start: s1,
            sweep: w1,
        },
    ] = pieces
    {
        let (hub, far) = (below.at(*c0, flat), above.at(*c1, flat));
        let rise = far - hub;
        let height = rise.norm();
        let x = dir(below, low(*s0, *w0));
        let square = (rise / height - below.z).norm() <= 1.0e-12
            && (above.z - below.z).norm() <= 1.0e-12
            && (dir(above, low(*s1, *w1)) - x).norm() <= 1.0e-9
            && (w0 - w1).abs() <= 1.0e-9;
        if square && (r0 - r1).abs() <= 1.0e-12 * r0 {
            let y = below.z.cross(&x);
            return Cylinder::try_new(hub, below.z, x, y, *r0)
                .map(Surface::Cylinder)
                .map_err(|_| invalid("a profile arc has no radius"));
        }
        if square {
            // The axis runs from the apex toward the wider end.
            let apex = hub + below.z * (height * r0 / (r0 - r1));
            let axis = if r0 > r1 { -below.z } else { below.z };
            let semi = atan((r0 - r1).abs() / height);
            return Cone::try_new(apex, axis, x, axis.cross(&x), semi)
                .map(Surface::Cone)
                .map_err(|_| invalid("a profile arc makes no cone"));
        }
    }
    let (lower, upper) = (BSplineCurve2::of(pieces[0]), BSplineCurve2::of(pieces[1]));
    let alike = lower.degree == upper.degree
        && lower.knots.len() == upper.knots.len()
        && lower
            .knots
            .iter()
            .zip(&upper.knots)
            .all(|(a, b)| (a - b).abs() <= 1.0e-12);
    if !alike {
        return Err(unsupported(
            "a ruled wall between segments of different kinds is not built yet",
        ));
    }
    let mut net = lower.lifted(below);
    net.extend(upper.lifted(above));
    let across = vec![0.0, 0.0, 1.0, 1.0];
    BSplineSurface::try_new(lower.degree, 1, lower.knots, across, net)
        .map(Surface::Spline)
        .map_err(|_| invalid("two profile segments make no wall"))
}

/// Pieces cut so that no free-form wall closes on itself.
fn opened(sections: &mut [Vec<Piece>]) -> Result<(), OperationError> {
    let alone = sections.iter().all(|pieces| pieces.len() == 1);
    if !alone {
        return Ok(());
    }
    let arcs = |s: &Vec<Piece>| match s[0] {
        Piece::Arc { center, .. } => Some(center),
        _ => None,
    };
    let centers: Option<Vec<_>> = sections.iter().map(arcs).collect();
    if let Some(centers) = centers {
        // Circles over each other make a cone, which closes on itself.
        if !centers.windows(2).all(|c| (c[0] - c[1]).norm() <= 1.0e-12) {
            for pieces in sections {
                if let Piece::Arc {
                    center,
                    radius,
                    start,
                    sweep,
                } = pieces[0]
                {
                    let half = |start| Piece::Arc {
                        center,
                        radius,
                        start,
                        sweep: 0.5 * sweep,
                    };
                    *pieces = vec![half(start), half(start + 0.5 * sweep)];
                }
            }
        }
        return Ok(());
    }
    for pieces in sections {
        let Piece::Spline(curve) = &pieces[0] else {
            return Err(unsupported(
                "a loft from a circle to a free-form loop is not built yet",
            ));
        };
        let (lo, hi) = curve.domain();
        let half = 0.5 * (lo + hi);
        let cut = |from, to| {
            curve
                .segment(from, to)
                .map(Piece::Spline)
                .map_err(|_| invalid("a profile spline cannot be cut"))
        };
        *pieces = vec![cut(lo, half)?, cut(half, hi)?];
    }
    Ok(())
}

/// The profile with the loop enclosing the most listed first.
fn outline_first(profile: &Profile) -> Result<Profile, OperationError> {
    let mut sizes = Vec::with_capacity(profile.loops.len());
    for segments in &profile.loops {
        let alone = Profile::new(profile.plane.clone(), vec![segments.clone()]);
        let pieces = oriented_loops(&alone, false)?;
        sizes.push(pieces.iter().flatten().map(Piece::area).sum::<f64>());
    }
    let widest = (0..sizes.len()).max_by(|&i, &j| sizes[i].total_cmp(&sizes[j]).then(j.cmp(&i)));
    let mut profile = profile.clone();
    if let Some(widest) = widest {
        profile.loops[..=widest].rotate_right(1);
    }
    Ok(profile)
}

/// A section's loops of pieces, the outline first.
type Loops = Vec<Vec<Piece>>;

/// The sections' frames, normals along the loft, and their loops there.
fn stations(
    sections: &[Profile],
    tolerances: &Tolerances,
) -> Result<(Vec<Frame>, Vec<Loops>), OperationError> {
    if sections.len() < 2 {
        return Err(invalid("a loft takes two sections or more"));
    }
    let mut frames = Vec::with_capacity(sections.len());
    let mut loops = Vec::with_capacity(sections.len());
    for (k, section) in sections.iter().enumerate() {
        let (from, to) = match sections.get(k + 1) {
            Some(next) => (section, next),
            None => (&sections[k - 1], section),
        };
        let travel = to.plane.origin() - from.plane.origin();
        let (frame, flip) = frame_along(section, &travel)?;
        loops.push(region(&outline_first(section)?, flip, tolerances)?);
        frames.push(frame);
    }
    if loops.iter().any(|l| l.len() != loops[0].len()) {
        return Err(invalid("the sections have different numbers of holes"));
    }
    Ok((frames, loops))
}

fn end_caps(frames: &[Frame]) -> Result<[(Surface, Vector3<f64>); 2], OperationError> {
    let ends = [&frames[0], &frames[frames.len() - 1]];
    Ok([
        (plane_of(ends[0])?, -ends[0].z),
        (plane_of(ends[1])?, ends[1].z),
    ])
}

/// The solid ruled between each section and the next, piece to piece.
pub(crate) fn ruled_loft(
    sections: &[Profile],
    tolerances: &Tolerances,
) -> Result<Body, OperationError> {
    let (frames, loops) = stations(sections, tolerances)?;
    let mut sides = vec![Vec::with_capacity(loops.len()); loops[0].len()];
    for section in loops {
        for (side, row) in sides.iter_mut().zip(section) {
            side.push(row);
        }
    }
    ruled(&frames, sides, tolerances)
}

/// The solid ruled through `rows`, one for each loop: its pieces at each frame.
fn ruled(
    frames: &[Frame],
    loops: Vec<Vec<Vec<Piece>>>,
    tolerances: &Tolerances,
) -> Result<Body, OperationError> {
    let mut sides = Vec::with_capacity(loops.len());
    for mut rows in loops {
        if rows.iter().any(|row| row.len() != rows[0].len()) {
            return Err(unsupported(
                "a loft between loops of different segment counts is not built yet",
            ));
        }
        opened(&mut rows)?;
        let mut side = Side::default();
        for (k, row) in rows.iter().enumerate() {
            let frame = &frames[k];
            let corners: Vec<_> = row
                .iter()
                .map(|p| frame.at(p.start(), Vector3::zeros()))
                .collect();
            let rails = row.iter().map(|p| Rail::drawn(frame, p));
            side.rails.push(rails.collect::<Result<_, _>>()?);
            if let Some(below) = side.corners.last() {
                let rises = below.iter().zip(&corners).map(|(&p, &q)| Rail::line(p, q));
                side.laterals.push(rises.collect::<Result<_, _>>()?);
                let walls = rows[k - 1]
                    .iter()
                    .zip(row)
                    .map(|(a, b)| ruled_wall([&frames[k - 1], frame], [a, b]));
                side.walls.push(walls.collect::<Result<_, _>>()?);
            }
            side.corners.push(corners);
        }
        sides.push(side);
    }
    let caps = end_caps(frames)?;
    Skin { sides, caps }.assemble(tolerances)
}

/// One stage of a sweep: straight on, or turning about an axis square to the
/// travel.
enum Stage {
    Straight(f64),
    Bend {
        hub: Point3<f64>,
        axis: Vector3<f64>,
        angle: f64,
    },
}

/// Reads a path segment, which must set out from `frame`'s origin along its
/// normal.
fn stage(frame: &Frame, curve: &Curve3) -> Result<Stage, OperationError> {
    let Curve3::Trimmed(trim) = curve else {
        return Err(invalid("a path segment has no ends"));
    };
    let astray = || invalid("the path does not run on from the profile along its normal");
    let lost = |_| invalid("a path segment cannot be evaluated");
    let (from, to) = if trim.sense {
        (trim.u1, trim.u2)
    } else {
        (trim.u2, trim.u1)
    };
    let start = trim.basis.point(from).map_err(lost)?;
    let way = trim.basis.derivative(from).map_err(lost)? * (to - from).signum();
    let size = 1.0 + start.coords.norm();
    if (start - frame.origin).norm() > 1.0e-9 * size
        || (way.normalize() - frame.z).norm() > 1.0e-9
        || from == to
    {
        return Err(astray());
    }
    match &trim.basis {
        Curve3::Line(_) => Ok(Stage::Straight((to - from).abs() * way.norm())),
        Curve3::Circle(circle) => Ok(Stage::Bend {
            hub: circle.center(),
            axis: circle.normal() * (to - from).signum(),
            angle: (to - from).abs(),
        }),
        _ => Err(unsupported(
            "a sweep runs along straight lines and circle arcs only",
        )),
    }
}

/// `frame` carried to the far end of the stage.
fn carried(frame: &Frame, stage: &Stage) -> Frame {
    match *stage {
        Stage::Straight(length) => Frame {
            origin: frame.origin + frame.z * length,
            x: frame.x,
            y: frame.y,
            z: frame.z,
        },
        Stage::Bend { hub, axis, angle } => {
            let turned = |v: Vector3<f64>| turn(v, axis, angle);
            Frame {
                origin: hub + turned(frame.origin - hub),
                x: turned(frame.x),
                y: turned(frame.y),
                z: turned(frame.z),
            }
        }
    }
}

fn turn(v: Vector3<f64>, axis: Vector3<f64>, angle: f64) -> Vector3<f64> {
    let along = axis * axis.dot(&v);
    let out = v - along;
    along + out * cos(angle) + axis.cross(&out) * sin(angle)
}

/// The surface a piece sweeps in one stage.
fn swept_wall(frame: &Frame, piece: &Piece, stage: &Stage) -> Result<Surface, OperationError> {
    let flat = Vector3::zeros();
    let (hub, axis) = match *stage {
        Stage::Straight(length) => {
            let mut ahead = carried(frame, stage);
            if let Piece::Spline(curve) = piece {
                let basis = Curve3::Spline(frame.lifted(curve, flat));
                return ExtrusionSurface::try_new(basis, frame.z * length)
                    .map(Surface::Extrusion)
                    .map_err(|_| invalid("a path segment has no length"));
            }
            ahead.z = frame.z;
            return ruled_wall([frame, &ahead], [piece, piece]);
        }
        Stage::Bend { hub, axis, .. } => (hub, axis),
    };
    // Coordinates out from the bend's axis and along it.
    let e = (frame.origin - hub).normalize();
    let side = axis.cross(&e);
    let read = |p: Point2<f64>| {
        let arm = frame.at(p, flat) - hub;
        (arm.dot(&e), arm.dot(&axis))
    };
    match *piece {
        Piece::Line { a, b } => {
            let (p, q) = (read(a), read(b));
            let small = 1.0e-12 * (1.0 + p.0.abs() + q.0.abs());
            if (p.1 - q.1).abs() <= small {
                return Plane::try_new(hub + axis * p.1, e, side)
                    .map(Surface::Plane)
                    .map_err(|_| invalid("a path arc has no radius"));
            }
            if (p.0 - q.0).abs() <= small {
                return Cylinder::try_new(hub, axis, e, side, p.0)
                    .map(Surface::Cylinder)
                    .map_err(|_| invalid("a path arc has no radius"));
            }
            let apex = p.1 - p.0 * (q.1 - p.1) / (q.0 - p.0);
            let far = if p.0 >= q.0 { p } else { q };
            let semi = atan(far.0 / (far.1 - apex));
            Cone::try_new(hub + axis * apex, axis, e, side, semi)
                .map(Surface::Cone)
                .map_err(|_| invalid("a profile segment makes no cone"))
        }
        Piece::Arc { center, radius, .. } => {
            let (out, up) = read(center);
            let middle = hub + axis * up;
            if out.abs() <= 1.0e-9 * radius {
                return Sphere::try_new(middle, e, side, axis, radius)
                    .map(Surface::Sphere)
                    .map_err(|_| invalid("a profile arc makes no sphere"));
            }
            if out < radius {
                return Err(unsupported(
                    "an arc whose circle crosses a bend's axis sweeps a spindle torus",
                ));
            }
            Torus::try_new(middle, e, side, axis, out, radius)
                .map(Surface::Torus)
                .map_err(|_| invalid("a profile arc makes no torus"))
        }
        Piece::Spline(ref curve) => {
            let basis = Curve3::Spline(frame.lifted(curve, flat));
            RevolutionSurface::try_new(basis, hub, axis)
                .map(Surface::Revolution)
                .map_err(|_| invalid("a path arc has no axis"))
        }
    }
}

/// The path a profile corner takes through one stage.
fn swept_edge(p: Point3<f64>, frame: &Frame, stage: &Stage) -> Result<Rail, OperationError> {
    match *stage {
        Stage::Straight(length) => Rail::line(p, p + frame.z * length),
        Stage::Bend { hub, axis, angle } => {
            let middle = hub + axis * axis.dot(&(p - hub));
            let radius = (p - middle).norm();
            let x = (p - middle) / radius;
            let circle = Circle3::try_new(middle, x, axis.cross(&x), radius)
                .map_err(|_| invalid("the profile touches a bend's axis"))?;
            Ok(Rail {
                curve: Curve3::Circle(circle),
                range: (0.0, angle),
                along: true,
            })
        }
    }
}

/// The profile carried square to a path of lines and arcs.
pub(crate) fn sweep_profile(
    profile: &Profile,
    path: &[Curve3],
    tolerances: &Tolerances,
) -> Result<Body, OperationError> {
    let Some(Curve3::Trimmed(first)) = path.first() else {
        return Err(invalid("the path has no segments"));
    };
    let from = if first.sense { first.u1 } else { first.u2 };
    let way = first
        .basis
        .derivative(from)
        .map_err(|_| invalid("a path segment cannot be evaluated"))?;
    let (start, flip) = frame_along(profile, &if first.sense { way } else { -way })?;
    let loops = region(profile, flip, tolerances)?;
    let mut sides: Vec<Side> = loops.iter().map(|_| Side::default()).collect();
    let mut frames = vec![start];
    let mut stages = Vec::with_capacity(path.len());
    for curve in path {
        let frame = &frames[frames.len() - 1];
        let stage = stage(frame, curve)?;
        if let Stage::Bend { hub, .. } = stage {
            let out = (frame.origin - hub).normalize();
            let reach = |p: &Rail| -> Result<f64, OperationError> {
                let mut least = f64::MAX;
                for k in 0..=32 {
                    let t = p.range.0 + (p.range.1 - p.range.0) * f64::from(k) / 32.0;
                    let at = p.curve.point(t);
                    let at = at.map_err(|_| invalid("a profile segment cannot be evaluated"))?;
                    least = least.min((at - hub).dot(&out));
                }
                Ok(least)
            };
            for piece in loops.iter().flatten() {
                if reach(&Rail::drawn(frame, piece)?)? <= tolerances.linear {
                    return Err(invalid("the profile reaches a bend's axis"));
                }
            }
        }
        let next = carried(frame, &stage);
        stages.push(stage);
        frames.push(next);
    }
    for (side, pieces) in sides.iter_mut().zip(&loops) {
        for (k, frame) in frames.iter().enumerate() {
            let corners: Vec<_> = pieces
                .iter()
                .map(|p| frame.at(p.start(), Vector3::zeros()))
                .collect();
            let rails = pieces.iter().map(|p| Rail::drawn(frame, p));
            side.rails.push(rails.collect::<Result<_, _>>()?);
            if let Some(stage) = stages.get(k) {
                let rises = corners.iter().map(|&p| swept_edge(p, frame, stage));
                side.laterals.push(rises.collect::<Result<_, _>>()?);
                let walls = pieces.iter().map(|p| swept_wall(frame, p, stage));
                side.walls.push(walls.collect::<Result<_, _>>()?);
            }
            side.corners.push(corners);
        }
    }
    let ends = [&frames[0], &frames[frames.len() - 1]];
    let caps = [
        (plane_of(ends[0])?, -ends[0].z),
        (plane_of(ends[1])?, ends[1].z),
    ];
    Skin { sides, caps }.assemble(tolerances)
}
