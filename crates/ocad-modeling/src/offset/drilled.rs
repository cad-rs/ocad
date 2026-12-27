//! Outward round offset of a convex block drilled straight through by
//! round holes, built in closed form.
//!
//! The solid `S` is a convex polyhedron `K` less open round cylinders,
//! each hole running straight through `K` between two of its faces, its
//! caps, which stand square to its axis. Grown by `d`, `S` is `K` grown by
//! `d` less, for each hole of radius `r`:
//!
//! - over each cap, the points beyond the cap's plane over the hole's
//!   mouth and farther than `d` from its rim. In the meridian half-plane
//!   (`ρ` out from the axis, `z` out from the cap) that region lies above
//!   the arc of radius `d` about the rim at `(r, 0)`: the torus of major
//!   radius `r` and minor radius `d`, from the moved cap at `(r, d)` down to
//!   `(r − d, 0)` where the hole narrows (`r > d`), or down to the axis at
//!   `(0, √(d² − r²))` where it closes (the outer sheet of a spindle torus);
//! - where the hole narrows, the points of the hole farther than `d` from
//!   its wall: the hole of radius `r − d` from one cap's plane to the
//!   other's.
//!
//! Why: a point outside `K` has one nearest point of `K` (Schneider,
//! *Convex Bodies: The Brunn–Minkowski Theory*, 2nd ed., §1.2). Where that
//! point lies off the mouths it lies in `S` and the point is as far from
//! `S` as from `K`; where it lies in a mouth, the point stands beyond the
//! cap's plane over the mouth and its nearest point of `S` is on the rim.
//! A point of `K` inside a hole is as far from `S` as from the wall. Each
//! mouth lies inside its cap with room to spare and the holes stay apart
//! (both tested), so the regions taken out are apart and meet the grown
//! block only along the moved rims.
//!
//! The grown block comes from the general round offset of `K`; this module
//! copies it, opens each moved cap about its rim, and adds the tori and the
//! narrowed walls. The construction follows springrep's
//! `src/edit/offset_drilled.rs` (MIT OR Apache-2.0, 1ea9490); see
//! `docs/tech-selection.md` §190. The result is checked closed and its
//! volume against the closed form before it is returned; any solid this
//! module does not hold for is left to the general offset.

use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

use nalgebra::{Point2, Point3, Vector2, Vector3};
use ocad_brep::{Body, Curve3, Surface};
use ocad_build::BodyBuilder;
use ocad_geom::{Circle3, Curve2, Cylinder, Line2, Line3, Torus};
use ocad_math::Tolerances;
use ocad_math::deterministic::{acos, asin, atan2};
use ocad_topo::{EdgeId, EdgeUse, FaceId, FaceUse, Loop, Sense, SolidId, VertexId};

use super::{OffsetOptions, OffsetSheetRecord, SheetClass, SheetRole};

/// Samples taken along an edge to place it on a hole's wall.
const SAMPLES: usize = 16;

/// How nearly parallel two directions must be to count as one: square
/// enough that a circle about the axis on a cap's plane, moved out, stays
/// within the linear tolerance of the moved plane.
const PARALLEL: f64 = 1.0e-9;

/// How far apart what must not meet, or coincide, must stay: holes from
/// each other and from their caps' outlines, and a hole's radius from the
/// distance.
fn room(t: &Tolerances) -> f64 {
    10.0 * t.linear
}

/// One end of a hole: the cap it opens in, its rim's edges there, where
/// the axis meets the cap's plane, and the cap's outward normal.
#[derive(Debug, Clone)]
struct End {
    cap: FaceId,
    rims: Vec<EdgeId>,
    centre: Point3<f64>,
    up: Vector3<f64>,
}

/// A hole straight through the block: its wall's faces, its axis from the
/// bottom end to the top one, a direction square to the axis, its radius,
/// and its ends, the top one first.
#[derive(Debug, Clone)]
struct Hole {
    walls: Vec<FaceId>,
    axis: Vector3<f64>,
    x: Vector3<f64>,
    radius: f64,
    ends: [End; 2],
}

impl Hole {
    fn length(&self) -> f64 {
        (self.ends[0].centre - self.ends[1].centre).dot(&self.axis)
    }
}

/// The block `K` and its holes, read off the solid.
#[derive(Debug, Clone)]
struct Drilled {
    /// The plane faces, in the solid's order: `K`'s faces.
    planes: Vec<FaceId>,
    /// Each plane face's outline loop index.
    outlines: Vec<usize>,
    holes: Vec<Hole>,
}

/// `body` grown by `distance` with round joins where it is a convex block
/// drilled straight through by round holes between caps square to their
/// axes, apart from each other and from the caps' outlines, none of radius
/// within [`room`] of the distance. `None` for any other solid, and where
/// the construction fails its checks: the general offset then runs.
pub(super) fn grown_drilled(
    body: &Body,
    distance: f64,
    options: &OffsetOptions,
    t: &Tolerances,
) -> Option<(Body, Vec<OffsetSheetRecord>)> {
    if !(distance.is_finite() && distance > t.linear) {
        return None;
    }
    let drilled = match read_drilled(body, t) {
        Ok(drilled) => drilled,
        Err(reason) => {
            crate::trace!("offset-drilled", "not a drilled block: {reason}");
            return None;
        }
    };
    if let Err(reason) = check_room(body, &drilled, distance, t) {
        crate::trace!("offset-drilled", "refused: {reason}");
        return None;
    }
    match build(body, &drilled, distance, options, t) {
        Ok(result) => Some(result),
        Err(reason) => {
            crate::trace!("offset-drilled", "construction failed: {reason}");
            None
        }
    }
}

pub(super) type Read<T> = Result<T, &'static str>;

/// Points along an edge, evenly in its parameter.
pub(super) fn edge_points(body: &Body, edge: EdgeId) -> Read<Vec<Point3<f64>>> {
    let geometry = body.edge(edge).map_err(|_| "an edge has no geometry")?;
    if geometry.degenerated {
        return Err("a degenerate edge");
    }
    let (t0, t1) = geometry.range;
    (0..=SAMPLES)
        .map(|k| {
            geometry
                .curve
                .point(t0 + (t1 - t0) * k as f64 / SAMPLES as f64)
                .map_err(|_| "an edge cannot be evaluated")
        })
        .collect()
}

pub(super) fn vertex_point(body: &Body, vertex: VertexId) -> Read<Point3<f64>> {
    body.point(vertex).map_err(|_| "a vertex has no point")
}

/// The faces using each edge, once per use.
pub(super) fn edge_faces(body: &Body) -> Read<BTreeMap<EdgeId, Vec<FaceId>>> {
    let mut uses: BTreeMap<EdgeId, Vec<FaceId>> = BTreeMap::new();
    for index in 0..body.topo().len_faces() as u32 {
        let face = FaceId(index);
        if body
            .topo()
            .face_internal_loops(face)
            .is_some_and(|loops| !loops.is_empty())
        {
            return Err("a face with internal loops");
        }
        let loops = body.topo().face_loops(face).ok_or("a face has no loops")?;
        for loop_ in loops {
            for use_ in &loop_.uses {
                uses.entry(use_.edge).or_default().push(face);
            }
        }
    }
    Ok(uses)
}

/// Reads the block and its holes off `body`, or says why it is not one.
fn read_drilled(body: &Body, t: &Tolerances) -> Read<Drilled> {
    if body.topo().len_solids() != 1 {
        return Err("not one solid");
    }
    let solid = body.solid(SolidId(0)).map_err(|_| "no solid")?;
    if !solid.voids.is_empty() {
        return Err("a solid with voids");
    }
    let shell = body.topo().shell_faces(solid.shell).ok_or("no shell")?;
    if shell.len() != body.topo().len_faces() {
        return Err("faces outside the solid's shell");
    }
    let tol = room(t);
    let mut planes = Vec::new();
    let mut walls: Vec<(FaceId, Cylinder)> = Vec::new();
    for use_ in shell {
        let geometry = body.face(use_.face).map_err(|_| "a face has no geometry")?;
        match &geometry.surface {
            Surface::Plane(_) => planes.push(use_.face),
            Surface::Cylinder(cylinder) => walls.push((use_.face, cylinder.clone())),
            _ => return Err("a face that is neither a plane nor a cylinder"),
        }
    }
    if walls.is_empty() {
        return Err("no hole");
    }
    let uses = edge_faces(body)?;
    // The walls about one axis and radius make one hole.
    struct Bore {
        walls: Vec<FaceId>,
        origin: Point3<f64>,
        axis: Vector3<f64>,
        x: Vector3<f64>,
        radius: f64,
    }
    let mut bores: Vec<Bore> = Vec::new();
    for (face, cylinder) in &walls {
        let natural = cylinder.normal(0.0);
        if body.face_outward_normal(*face, natural).dot(&natural) >= 0.0 {
            return Err("a cylinder that faces away from its axis");
        }
        let axis = cylinder.axis().normalize();
        let origin = cylinder.origin();
        let same = bores.iter_mut().find(|bore| {
            let off = origin - bore.origin;
            (bore.radius - cylinder.radius()).abs() <= tol
                && bore.axis.cross(&axis).norm() <= PARALLEL
                && (off - bore.axis * off.dot(&bore.axis)).norm() <= tol
        });
        match same {
            Some(bore) => bore.walls.push(*face),
            None => {
                let x = cylinder.x_dir() - axis * cylinder.x_dir().dot(&axis);
                bores.push(Bore {
                    walls: vec![*face],
                    origin,
                    axis,
                    x: x.normalize(),
                    radius: cylinder.radius(),
                });
            }
        }
    }
    let mut rim_edges: BTreeSet<EdgeId> = BTreeSet::new();
    let mut wall_lines: BTreeSet<EdgeId> = BTreeSet::new();
    let mut holes = Vec::new();
    for bore in &bores {
        let wall_set: BTreeSet<FaceId> = bore.walls.iter().copied().collect();
        let y = bore.axis.cross(&bore.x);
        // Each rim edge's cap, height along the axis and angle swept.
        let mut caps: BTreeMap<FaceId, (Vec<EdgeId>, f64, f64)> = BTreeMap::new();
        let mut seen: BTreeSet<EdgeId> = BTreeSet::new();
        for &wall in &bore.walls {
            let loops = body.topo().face_loops(wall).ok_or("a wall has no loops")?;
            for use_ in loops.iter().flat_map(|loop_| loop_.uses.iter()) {
                let edge = use_.edge;
                if !seen.insert(edge) {
                    continue;
                }
                let points = edge_points(body, edge)?;
                let mut heights = Vec::with_capacity(points.len());
                let mut angles = Vec::with_capacity(points.len());
                for p in &points {
                    let w = p - bore.origin;
                    let along = w.dot(&bore.axis);
                    let radial = w - bore.axis * along;
                    if (radial.norm() - bore.radius).abs() > tol {
                        return Err("a wall's edge off its cylinder");
                    }
                    heights.push(along);
                    angles.push(atan2(radial.dot(&y), radial.dot(&bore.x)));
                }
                let faces = uses.get(&edge).ok_or("an edge without uses")?;
                let (lo, hi) = heights
                    .iter()
                    .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), &h| {
                        (lo.min(h), hi.max(h))
                    });
                let turn: f64 = angles
                    .windows(2)
                    .map(|pair| {
                        let mut step = pair[1] - pair[0];
                        while step > PI {
                            step -= TAU;
                        }
                        while step < -PI {
                            step += TAU;
                        }
                        step
                    })
                    .sum();
                if hi - lo <= tol {
                    // A rim: an arc about the axis, shared with its cap.
                    let [a, b] = faces[..] else {
                        return Err("a rim not used twice");
                    };
                    let cap = match (wall_set.contains(&a), wall_set.contains(&b)) {
                        (true, false) => b,
                        (false, true) => a,
                        _ => return Err("a rim not between a wall and a cap"),
                    };
                    if !planes.contains(&cap) {
                        return Err("a hole opens in a face that is not a plane");
                    }
                    let entry = caps.entry(cap).or_insert((Vec::new(), lo, 0.0));
                    if (entry.1 - lo).abs() > tol {
                        return Err("a cap's rims at different heights");
                    }
                    entry.0.push(edge);
                    entry.2 += turn.abs();
                    rim_edges.insert(edge);
                } else {
                    // A line along the wall, between its faces.
                    if turn.abs() > PARALLEL.sqrt() {
                        return Err("a wall's edge that winds about the axis");
                    }
                    if faces.len() != 2 || faces.iter().any(|f| !wall_set.contains(f)) {
                        return Err("a line on a wall not between the wall's faces");
                    }
                    wall_lines.insert(edge);
                }
            }
        }
        if caps.len() != 2 {
            return Err("a hole that does not run between two caps");
        }
        let mut ends = Vec::with_capacity(2);
        for (cap, (rims, height, turn)) in caps {
            if (turn - TAU).abs() > 1.0e-6 {
                return Err("a hole's rim that is not one whole circle");
            }
            let geometry = body.face(cap).map_err(|_| "a cap has no geometry")?;
            let Surface::Plane(plane) = &geometry.surface else {
                return Err("a cap that is not a plane");
            };
            let up = body.face_outward_normal(cap, plane.normal()).normalize();
            if up.cross(&bore.axis).norm() > PARALLEL {
                return Err("a cap that does not stand square to its hole");
            }
            // Every loop of the cap holding a rim edge holds rims only.
            let loops = body.topo().face_loops(cap).ok_or("a cap has no loops")?;
            for loop_ in loops {
                let held = loop_.uses.iter().filter(|u| rims.contains(&u.edge)).count();
                if held != 0 && held != loop_.uses.len() {
                    return Err("a rim shares its loop with the cap's outline");
                }
            }
            ends.push(End {
                cap,
                rims,
                centre: bore.origin + bore.axis * height,
                up: if up.dot(&bore.axis) > 0.0 {
                    bore.axis
                } else {
                    -bore.axis
                },
            });
        }
        let (Some(second), Some(first)) = (ends.pop(), ends.pop()) else {
            return Err("a hole that does not run between two caps");
        };
        let [top, bottom] = if first.up.dot(&bore.axis) > 0.0 {
            [first, second]
        } else {
            [second, first]
        };
        if top.up.dot(&bottom.up) >= 0.0 {
            return Err("a hole whose caps face the same way");
        }
        let axis = top.up;
        let hole = Hole {
            walls: bore.walls.clone(),
            axis,
            x: bore.x,
            radius: bore.radius,
            ends: [top, bottom],
        };
        if hole.length() <= tol {
            return Err("a hole that does not run across the block");
        }
        holes.push(hole);
    }
    // Every plane's loops: rims, and one outline of lines between planes.
    let plane_set: BTreeSet<FaceId> = planes.iter().copied().collect();
    let mut outlines = Vec::with_capacity(planes.len());
    let mut outline_edges: BTreeSet<EdgeId> = BTreeSet::new();
    for &face in &planes {
        let loops = body.topo().face_loops(face).ok_or("a plane has no loops")?;
        let mut outline = None;
        for (index, loop_) in loops.iter().enumerate() {
            if loop_.uses.iter().all(|u| rim_edges.contains(&u.edge)) {
                continue;
            }
            if outline.replace(index).is_some() {
                return Err("a plane with two outlines");
            }
            for use_ in &loop_.uses {
                let geometry = body
                    .edge(use_.edge)
                    .map_err(|_| "an edge has no geometry")?;
                if !matches!(geometry.curve, Curve3::Line(_)) || geometry.degenerated {
                    return Err("an outline edge that is not a line");
                }
                let faces = uses.get(&use_.edge).ok_or("an edge without uses")?;
                if faces.len() != 2 || faces.iter().any(|f| !plane_set.contains(f)) {
                    return Err("an outline edge not between two planes");
                }
                outline_edges.insert(use_.edge);
            }
        }
        outlines.push(outline.ok_or("a plane without an outline")?);
    }
    if outline_edges.len() + rim_edges.len() + wall_lines.len() != body.topo().len_edges() {
        return Err("an edge outside the block's outlines and the holes");
    }
    let drilled = Drilled {
        planes,
        outlines,
        holes,
    };
    // K is convex: every outline vertex lies behind every plane.
    let corners = outline_points(body, &drilled)?;
    for &face in &drilled.planes {
        let (origin, normal) = outward_plane(body, face)?;
        if corners
            .iter()
            .any(|p| (p - origin).dot(&normal) > t.linear.max(1.0e-12))
        {
            return Err("the block is not convex");
        }
    }
    Ok(drilled)
}

/// A plane face's point and outward unit normal.
fn outward_plane(body: &Body, face: FaceId) -> Read<(Point3<f64>, Vector3<f64>)> {
    let geometry = body.face(face).map_err(|_| "a face has no geometry")?;
    let Surface::Plane(plane) = &geometry.surface else {
        return Err("a face of the block that is not a plane");
    };
    Ok((
        plane.origin(),
        body.face_outward_normal(face, plane.normal()).normalize(),
    ))
}

/// The ends of the edges of every plane face's outline.
fn outline_points(body: &Body, drilled: &Drilled) -> Read<Vec<Point3<f64>>> {
    let mut vertices = BTreeSet::new();
    for (&face, &outline) in drilled.planes.iter().zip(&drilled.outlines) {
        let loops = body.topo().face_loops(face).ok_or("a plane has no loops")?;
        for use_ in &loops[outline].uses {
            vertices.insert(
                body.topo()
                    .edge_start(use_.edge)
                    .ok_or("an edge has no start")?,
            );
            vertices.insert(
                body.topo()
                    .edge_end(use_.edge)
                    .ok_or("an edge has no end")?,
            );
        }
    }
    vertices
        .into_iter()
        .map(|v| vertex_point(body, v))
        .collect()
}

/// The closest distance between segments `[a0, a1]` and `[b0, b1]`.
fn segment_gap(a0: Point3<f64>, a1: Point3<f64>, b0: Point3<f64>, b1: Point3<f64>) -> f64 {
    let (u, v, w) = (a1 - a0, b1 - b0, a0 - b0);
    let (a, b, c, d, e) = (u.dot(&u), u.dot(&v), v.dot(&v), u.dot(&w), v.dot(&w));
    let det = a * c - b * b;
    let mut best = f64::INFINITY;
    let mut try_at = |s: f64, t: f64| {
        let (s, t) = (s.clamp(0.0, 1.0), t.clamp(0.0, 1.0));
        best = best.min(((a0 + u * s) - (b0 + v * t)).norm());
    };
    if det > 1.0e-12 * a * c {
        let s = (b * e - c * d) / det;
        let t = (a * e - b * d) / det;
        try_at(s, t);
    }
    // The ends against the other segment.
    for s in [0.0, 1.0] {
        let p = a0 + u * s;
        try_at(s, if c > 0.0 { (p - b0).dot(&v) / c } else { 0.0 });
    }
    for t in [0.0, 1.0] {
        let q = b0 + v * t;
        try_at(if a > 0.0 { (q - a0).dot(&u) / a } else { 0.0 }, t);
    }
    best
}

/// The holes' mouths inside their caps' outlines and the holes apart, each
/// with [`room`] to spare, and no radius within [`room`] of the distance.
fn check_room(body: &Body, drilled: &Drilled, distance: f64, t: &Tolerances) -> Read<()> {
    let room = room(t);
    for hole in &drilled.holes {
        if (hole.radius - distance).abs() <= room {
            return Err("a hole the distance closes just as the move ends");
        }
        for end in &hole.ends {
            let index = drilled
                .planes
                .iter()
                .position(|&f| f == end.cap)
                .ok_or("a cap outside the block")?;
            let loops = body
                .topo()
                .face_loops(end.cap)
                .ok_or("a cap has no loops")?;
            let outline = &loops[drilled.outlines[index]].uses;
            let mut corners = Vec::with_capacity(outline.len());
            for use_ in outline {
                corners.push(vertex_point(
                    body,
                    body.topo()
                        .edge_start(use_.edge)
                        .ok_or("an edge has no start")?,
                )?);
            }
            let middle = corners
                .iter()
                .fold(Vector3::zeros(), |sum, p| sum + p.coords)
                / corners.len().max(1) as f64;
            for use_ in outline {
                let a = vertex_point(
                    body,
                    body.topo()
                        .edge_start(use_.edge)
                        .ok_or("an edge has no start")?,
                )?;
                let b = vertex_point(
                    body,
                    body.topo()
                        .edge_end(use_.edge)
                        .ok_or("an edge has no end")?,
                )?;
                let along = b - a;
                if along.norm() <= room {
                    return Err("an outline edge of no length");
                }
                let across = end.up.cross(&along).normalize();
                let inside = (middle - a.coords).dot(&across);
                let centre = (end.centre - a).dot(&across);
                if inside.abs() <= room || centre * inside.signum() <= hole.radius + room {
                    return Err("a hole's mouth near its cap's outline");
                }
            }
        }
    }
    for (index, hole) in drilled.holes.iter().enumerate() {
        for other in &drilled.holes[index + 1..] {
            let gap = segment_gap(
                hole.ends[1].centre,
                hole.ends[0].centre,
                other.ends[1].centre,
                other.ends[0].centre,
            );
            if gap <= hole.radius + other.radius + room {
                return Err("two holes near each other");
            }
        }
    }
    Ok(())
}

/// The volume one cap's mouth leaves open between the cap's plane and the
/// moved cap: the disc of radius `r` grown `d` up, less the part within
/// `d` of the rim, turned about the axis in the meridian.
fn mouth_volume(r: f64, d: f64) -> f64 {
    let column = PI * r * r * d;
    let near = if d <= r {
        // ∫₀ᵈ π(r² − (r − s)²) dz with s = √(d² − z²).
        PI * (PI * r * d * d / 2.0 - 2.0 * d * d * d / 3.0)
    } else {
        // Where s ≥ r the whole disc is near; above, the band from r − s.
        let q = (d * d - r * r).sqrt();
        PI * (r * d * d * asin(r / d) - d * d * d + d * d * q + (d * d * d - q * q * q) / 3.0)
    };
    column - near
}

/// Builds `K`, grows it, and opens the holes in the grown block.
fn build(
    body: &Body,
    drilled: &Drilled,
    distance: f64,
    options: &OffsetOptions,
    t: &Tolerances,
) -> Read<(Body, Vec<OffsetSheetRecord>)> {
    let (block, face_of, edge_of, vertex_of) = solid_block(body, drilled, t)?;
    let volume = |b: &Body| ocad_topoalgo::solid_volume(b, SolidId(0), t).ok();
    let (before, full) = (
        volume(body).ok_or("the solid's volume cannot be measured")?,
        volume(&block).ok_or("the block's volume cannot be measured")?,
    );
    let bored: f64 = drilled
        .holes
        .iter()
        .map(|h| PI * h.radius * h.radius * h.length())
        .sum();
    let scale = full.abs().max(1.0);
    if (full.abs() - bored - before.abs()).abs() > 1.0e-9 * scale {
        return Err("the solid is not the block less its holes");
    }
    let (grown, grown_records) =
        super::solid::offset_solid_round_with_records(&block, distance, options, t)
            .map_err(|_| "the block does not grow")?;
    let mut out = BodyBuilder::new();
    let (_, edges) = copy_vertices_and_edges(&mut out, &grown, t)?;
    // Each moved cap of the grown block, and the loop opening it.
    let mut openings: BTreeMap<FaceId, Vec<Loop>> = BTreeMap::new();
    let mut new_faces: Vec<(FaceId, FaceId, SheetRole)> = Vec::new();
    let mut pending: Vec<NewFace> = Vec::new();
    for hole in &drilled.holes {
        let (r, d) = (hole.radius, distance);
        let narrowed = r > d;
        let reach = if narrowed { PI } else { acos(-r / d) };
        let mut wall_rims: Vec<(EdgeId, VertexId)> = Vec::new();
        for end in &hole.ends {
            let up = end.up;
            let x = hole.x;
            let y = up.cross(&x);
            let moved = grown_cap(&grown, end, d, t)?;
            let built = |_: ocad_geom::GeomError| "a hole's curve cannot be built";
            let rim = Circle3::try_new(end.centre + up * d, x, y, r).map_err(built)?;
            let on_cap = out.add_vertex_with_tolerance(rim.point(0.0), t.linear);
            let cap_edge = out
                .add_edge(Curve3::Circle(rim), (0.0, TAU), on_cap, on_cap, t)
                .map_err(|_| "a moved rim cannot be added")?;
            let meridian = Circle3::try_new(end.centre + x * r, x, up, d).map_err(built)?;
            let (inner, foot) = if narrowed {
                let circle = Circle3::try_new(end.centre, x, y, r - d).map_err(built)?;
                let foot = out.add_vertex_with_tolerance(circle.point(0.0), t.linear);
                let edge = out
                    .add_edge(Curve3::Circle(circle), (0.0, TAU), foot, foot, t)
                    .map_err(|_| "a narrowed rim cannot be added")?;
                wall_rims.push((edge, foot));
                (edge, foot)
            } else {
                let apex = out.add_vertex_with_tolerance(meridian.point(reach), t.linear);
                let edge = out
                    .add_degenerated_edge(apex, t)
                    .map_err(|_| "a dimple's apex cannot be added")?;
                (edge, apex)
            };
            let seam = out
                .add_edge(
                    Curve3::Circle(meridian),
                    (FRAC_PI_2, reach),
                    on_cap,
                    foot,
                    t,
                )
                .map_err(|_| "a torus seam cannot be added")?;
            // The moved cap runs its outline counter-clockwise about `up`:
            // the opening runs the rim the other way.
            if loop_area(&grown, moved)?.dot(&up) <= 0.0 {
                return Err("a moved cap that runs its outline the other way");
            }
            openings.entry(moved).or_default().push(Loop {
                uses: vec![EdgeUse {
                    edge: cap_edge,
                    sense: Sense::Reversed,
                }],
            });
            let torus = Torus::try_new(end.centre, x, y, up, r, d)
                .map_err(|_| "a rim's torus cannot be built")?;
            // Counter-clockwise in (u, v): along the moved cap, up the seam
            // at u = 2π, back along the far rim, down the seam at u = 0. A
            // dimple's loop starts at its apex, whose u means nothing: the
            // walk then starts on the seam at u = 0 and every later use
            // continues it without a turn about the apex to guess.
            let inner_curve = uv_line((0.0, reach), (1.0, 0.0))?;
            let mut uses = vec![
                (cap_edge, Sense::Forward),
                (seam, Sense::Forward),
                (inner, Sense::Reversed),
                (seam, Sense::Reversed),
            ];
            if !narrowed {
                uses.rotate_left(2);
            }
            pending.push(NewFace {
                surface: Surface::Torus(torus),
                sense: true,
                uses,
                pcurves: vec![
                    (
                        cap_edge,
                        uv_line((0.0, FRAC_PI_2), (1.0, 0.0))?,
                        (0.0, TAU),
                        None,
                    ),
                    (
                        seam,
                        uv_line((TAU, 0.0), (0.0, 1.0))?,
                        (FRAC_PI_2, reach),
                        Some(Sense::Forward),
                    ),
                    (
                        seam,
                        uv_line((0.0, 0.0), (0.0, 1.0))?,
                        (FRAC_PI_2, reach),
                        Some(Sense::Reversed),
                    ),
                    (inner, inner_curve, (0.0, TAU), None),
                ],
                source: end.cap,
                role: SheetRole::RoundEdge { edge: end.rims[0] },
            });
        }
        if let [(top, top_vertex), (bottom, bottom_vertex)] = wall_rims[..] {
            // The narrowed wall, its material outside: clockwise in (u, v)
            // about the cylinder's own normal, up the seam at u = 0.
            let length = hole.length();
            let base = hole.ends[1].centre;
            let y = hole.axis.cross(&hole.x);
            let from = out
                .peek()
                .point(bottom_vertex)
                .map_err(|_| "a narrowed rim has no vertex")?;
            let to = out
                .peek()
                .point(top_vertex)
                .map_err(|_| "a narrowed rim has no vertex")?;
            if ((to - from) - hole.axis * length).norm() > t.linear {
                return Err("a narrowed wall's rims do not line up");
            }
            let line3 = Line3::try_new(from, hole.axis).map_err(|_| "a wall seam is invalid")?;
            let seam = out
                .add_edge(
                    Curve3::Line(line3),
                    (0.0, length),
                    bottom_vertex,
                    top_vertex,
                    t,
                )
                .map_err(|_| "a wall seam cannot be added")?;
            let wall = Cylinder::try_new(base, hole.axis, hole.x, y, hole.radius - distance)
                .map_err(|_| "a narrowed wall cannot be built")?;
            pending.push(NewFace {
                surface: Surface::Cylinder(wall),
                sense: false,
                uses: vec![
                    (seam, Sense::Forward),
                    (top, Sense::Forward),
                    (seam, Sense::Reversed),
                    (bottom, Sense::Forward),
                ],
                pcurves: vec![
                    (
                        seam,
                        uv_line((0.0, 0.0), (0.0, 1.0))?,
                        (0.0, length),
                        Some(Sense::Forward),
                    ),
                    (
                        seam,
                        uv_line((TAU, 0.0), (0.0, 1.0))?,
                        (0.0, length),
                        Some(Sense::Reversed),
                    ),
                    (top, uv_line((0.0, length), (1.0, 0.0))?, (0.0, TAU), None),
                    (bottom, uv_line((TAU, 0.0), (-1.0, 0.0))?, (0.0, TAU), None),
                ],
                source: hole.walls[0],
                role: SheetRole::OffsetFace {
                    source: hole.walls[0],
                    displacement: distance,
                    class: SheetClass::Regular,
                },
            });
        }
    }
    // The grown block's faces, the moved caps opened.
    let mut faces = copy_faces(&mut out, &grown, &edges, &openings, t)?;
    for face in pending {
        let loop_ = Loop {
            uses: face
                .uses
                .iter()
                .map(|&(edge, sense)| EdgeUse { edge, sense })
                .collect(),
        };
        let mapped = out
            .add_face(face.surface, face.sense, vec![loop_], t)
            .map_err(|_| "a hole's face cannot be added")?;
        for (edge, curve, range, sense) in face.pcurves {
            out.add_face_pcurve_with_sense(mapped, edge, curve, range, sense)
                .map_err(|_| "a hole's pcurve cannot be added")?;
        }
        new_faces.push((mapped, face.source, face.role));
        faces.push(FaceUse {
            face: mapped,
            sense: Sense::Forward,
        });
    }
    let shell = out
        .add_shell(faces, t)
        .map_err(|_| "the shell cannot be built")?;
    out.add_solid(shell)
        .map_err(|_| "the solid cannot be built")?;
    let result = out.build();
    super::validate_closed_result(&result, t).map_err(|_| "the result is not closed")?;
    // The volume against the closed form.
    let grown_volume = volume(&grown).ok_or("the grown block's volume cannot be measured")?;
    let open: f64 = drilled
        .holes
        .iter()
        .map(|h| {
            let wall = if h.radius > distance {
                PI * (h.radius - distance).powi(2) * h.length()
            } else {
                0.0
            };
            2.0 * mouth_volume(h.radius, distance) + wall
        })
        .sum();
    let got = volume(&result).ok_or("the result's volume cannot be measured")?;
    let want = grown_volume.abs() - open;
    if want <= 0.0 || (got.abs() - want).abs() > 1.0e-8 * grown_volume.abs().max(1.0) {
        crate::trace!("offset-drilled", "volume {got} against {want}");
        return Err("the result's volume is not the closed form's");
    }
    if got * grown_volume < 0.0 {
        return Err("the result is turned inside out");
    }
    // Records: the grown block's faces from the block's, the new ones from
    // the holes.
    let mut records = Vec::with_capacity(result.topo().len_faces());
    let source = |face: FaceId| face_of.get(face.0 as usize).copied();
    for record in grown_records {
        let Some(source_face) = source(record.source_face) else {
            return Err("a grown face from no face of the block");
        };
        let role = match record.role {
            SheetRole::OffsetFace {
                source: s,
                displacement,
                class,
            } => SheetRole::OffsetFace {
                source: source(s).ok_or("a grown face from no face of the block")?,
                displacement,
                class,
            },
            SheetRole::StepWall { edge } => SheetRole::StepWall {
                edge: *edge_of
                    .get(edge.0 as usize)
                    .ok_or("a grown face from no edge")?,
            },
            SheetRole::RoundEdge { edge } => SheetRole::RoundEdge {
                edge: *edge_of
                    .get(edge.0 as usize)
                    .ok_or("a grown face from no edge")?,
            },
            SheetRole::ApexCap { vertex } => SheetRole::ApexCap {
                vertex: *vertex_of
                    .get(vertex.0 as usize)
                    .ok_or("a grown face from no vertex")?,
            },
            SheetRole::RoundVertex { vertex } => SheetRole::RoundVertex {
                vertex: *vertex_of
                    .get(vertex.0 as usize)
                    .ok_or("a grown face from no vertex")?,
            },
        };
        records.push(OffsetSheetRecord {
            source_face,
            role,
            ..record
        });
    }
    for (output_face, source_face, role) in new_faces {
        records.push(OffsetSheetRecord {
            output_face,
            source_face,
            role,
            accuracy: ocad_geomalgo::OffsetAccuracy::Exact,
            bound: 0.0,
            tolerance: t.linear,
        });
    }
    Ok((result, records))
}

/// One pcurve of an added face: its edge, curve, range and the loop use
/// it belongs to (`None` for either).
type UvCurve = (EdgeId, Curve2, (f64, f64), Option<Sense>);

/// A face the construction adds: its surface, sense, single loop, pcurves
/// and source.
struct NewFace {
    surface: Surface,
    sense: bool,
    uses: Vec<(EdgeId, Sense)>,
    pcurves: Vec<UvCurve>,
    source: FaceId,
    role: SheetRole,
}

/// The parameter line from `origin` along unit `along`.
fn uv_line(origin: (f64, f64), along: (f64, f64)) -> Read<Curve2> {
    Line2::try_new(
        Point2::new(origin.0, origin.1),
        Vector2::new(along.0, along.1),
    )
    .map(Curve2::Line)
    .map_err(|_| "a parameter line cannot be built")
}

/// The grown block's face that is `end`'s cap moved out by `d`.
fn grown_cap(grown: &Body, end: &End, d: f64, t: &Tolerances) -> Read<FaceId> {
    let at = end.centre + end.up * d;
    let mut found = None;
    for index in 0..grown.topo().len_faces() as u32 {
        let face = FaceId(index);
        let Ok(geometry) = grown.face(face) else {
            continue;
        };
        let Surface::Plane(plane) = &geometry.surface else {
            continue;
        };
        let normal = grown.face_outward_normal(face, plane.normal()).normalize();
        if normal.dot(&end.up) >= 1.0 - PARALLEL
            && (plane.origin() - at).dot(&end.up).abs() <= room(t)
            && found.replace(face).is_some()
        {
            return Err("two grown faces on a moved cap's plane");
        }
    }
    found.ok_or("no grown face on a moved cap's plane")
}

/// The vector area of a face's first loop, sampled along its edges.
pub(super) fn loop_area(body: &Body, face: FaceId) -> Read<Vector3<f64>> {
    let loops = body.topo().face_loops(face).ok_or("a face has no loops")?;
    let first = loops.first().ok_or("a face has no loops")?;
    let mut points = Vec::new();
    for use_ in &first.uses {
        let mut along = edge_points(body, use_.edge)?;
        if !use_.sense.is_forward() {
            along.reverse();
        }
        along.pop();
        points.extend(along);
    }
    let mut area = Vector3::zeros();
    for (index, p) in points.iter().enumerate() {
        let q = points[(index + 1) % points.len()];
        area += p.coords.cross(&q.coords);
    }
    Ok(area * 0.5)
}

/// Copies `source`'s vertices and edges into `out`, in order: the copies'
/// ids, by the source's.
pub(super) fn copy_vertices_and_edges(
    out: &mut BodyBuilder,
    source: &Body,
    t: &Tolerances,
) -> Read<(Vec<VertexId>, Vec<EdgeId>)> {
    let vertices: Vec<VertexId> = (0..source.topo().len_vertices() as u32)
        .map(|index| {
            let vertex = VertexId(index);
            let point = vertex_point(source, vertex)?;
            let tol = source.vertex_tolerance(vertex).unwrap_or(t.linear);
            Ok(out.add_vertex_with_tolerance(point, tol))
        })
        .collect::<Read<_>>()?;
    let mut edges = Vec::with_capacity(source.topo().len_edges());
    for index in 0..source.topo().len_edges() as u32 {
        let edge = EdgeId(index);
        let geometry = source
            .edge(edge)
            .map_err(|_| "a copied edge has no geometry")?;
        let start = source
            .topo()
            .edge_start(edge)
            .ok_or("a copied edge has no start")?;
        let end = source
            .topo()
            .edge_end(edge)
            .ok_or("a copied edge has no end")?;
        let (start, end) = (vertices[start.0 as usize], vertices[end.0 as usize]);
        let mapped = if geometry.degenerated {
            out.add_degenerated_edge(
                start,
                &Tolerances {
                    linear: geometry.tolerance,
                    angular: t.angular,
                },
            )
        } else {
            out.add_edge_unchecked(
                geometry.curve.clone(),
                geometry.range,
                start,
                end,
                geometry.tolerance,
            )
        }
        .map_err(|_| "an edge cannot be copied")?;
        edges.push(mapped);
    }
    Ok((vertices, edges))
}

/// Copies `source`'s faces into `out` in order over the copied `edges`,
/// each face of `openings` given its extra loops as holes: the copies'
/// uses, with the senses `source`'s shell uses them in.
pub(super) fn copy_faces(
    out: &mut BodyBuilder,
    source: &Body,
    edges: &[EdgeId],
    openings: &BTreeMap<FaceId, Vec<Loop>>,
    t: &Tolerances,
) -> Read<Vec<FaceUse>> {
    let mut faces = Vec::with_capacity(source.topo().len_faces());
    for index in 0..source.topo().len_faces() as u32 {
        let face = FaceId(index);
        let geometry = source
            .face(face)
            .map_err(|_| "a copied face has no geometry")?;
        let mut loops: Vec<Loop> = source
            .topo()
            .face_loops(face)
            .ok_or("a copied face has no loops")?
            .iter()
            .map(|loop_| Loop {
                uses: loop_
                    .uses
                    .iter()
                    .map(|u| EdgeUse {
                        edge: edges[u.edge.0 as usize],
                        sense: u.sense,
                    })
                    .collect(),
            })
            .collect();
        let mut outer = geometry.outer.clone();
        outer.resize(loops.len(), false);
        if let Some(extra) = openings.get(&face) {
            outer.extend(std::iter::repeat_n(false, extra.len()));
            loops.extend(extra.iter().cloned());
        }
        let mapped = out
            .add_face(geometry.surface.clone(), geometry.sense, loops, t)
            .map_err(|_| "a face cannot be copied")?;
        if mapped != face {
            return Err("the faces are not copied in order");
        }
        out.set_face_window(mapped, geometry.window)
            .and_then(|()| out.set_face_outer(mapped, outer))
            .map_err(|_| "a copied face's bounds cannot be set")?;
        if source
            .topo()
            .face_internal_loops(face)
            .is_some_and(|loops| !loops.is_empty())
        {
            return Err("a copied face with internal loops");
        }
        for pcurve in &geometry.pcurves {
            out.add_face_pcurve_with_sense(
                mapped,
                edges[pcurve.edge.0 as usize],
                pcurve.curve.clone(),
                pcurve.range,
                pcurve.sense,
            )
            .map_err(|_| "a copied face's pcurve cannot be set")?;
        }
        // An opening's edges take no pcurve: a plane's own parameters
        // place them, and a clockwise circle in a plane's frame has no
        // form in a two-dimensional placement a file can carry.
        faces.push(FaceUse {
            face: mapped,
            sense: Sense::Forward,
        });
    }
    let shell = source
        .solid(SolidId(0))
        .ok()
        .and_then(|solid| {
            source
                .topo()
                .shell_faces(solid.shell)
                .map(<[FaceUse]>::to_vec)
        })
        .ok_or("the copied solid has no shell")?;
    if shell.len() != faces.len() {
        return Err("the copied solid's shell does not hold its faces");
    }
    for use_ in &shell {
        faces[use_.face.0 as usize].sense = use_.sense;
    }
    Ok(faces)
}

/// `K`: the plane faces with their outlines only, as one solid; with each
/// of its faces, edges and vertices' source in `body`.
#[allow(clippy::type_complexity)]
fn solid_block(
    body: &Body,
    drilled: &Drilled,
    t: &Tolerances,
) -> Read<(Body, Vec<FaceId>, Vec<EdgeId>, Vec<VertexId>)> {
    let mut out = BodyBuilder::new();
    let mut vertices: BTreeMap<VertexId, VertexId> = BTreeMap::new();
    let mut vertex_of = Vec::new();
    let mut edges: BTreeMap<EdgeId, EdgeId> = BTreeMap::new();
    let mut edge_of = Vec::new();
    let mut vertex = |out: &mut BodyBuilder, v: VertexId| -> Read<VertexId> {
        if let Some(&mapped) = vertices.get(&v) {
            return Ok(mapped);
        }
        let point = vertex_point(body, v)?;
        let tol = body.vertex_tolerance(v).unwrap_or(t.linear);
        let mapped = out.add_vertex_with_tolerance(point, tol);
        vertices.insert(v, mapped);
        vertex_of.push(v);
        Ok(mapped)
    };
    let shell = body
        .solid(SolidId(0))
        .ok()
        .and_then(|solid| {
            body.topo()
                .shell_faces(solid.shell)
                .map(<[FaceUse]>::to_vec)
        })
        .ok_or("no shell")?;
    let mut uses = Vec::with_capacity(drilled.planes.len());
    for (&face, &outline) in drilled.planes.iter().zip(&drilled.outlines) {
        let geometry = body.face(face).map_err(|_| "a face has no geometry")?;
        let loop_ = &body.topo().face_loops(face).ok_or("a face has no loops")?[outline];
        let mut mapped_uses = Vec::with_capacity(loop_.uses.len());
        for use_ in &loop_.uses {
            let mapped = match edges.get(&use_.edge) {
                Some(&mapped) => mapped,
                None => {
                    let edge = body
                        .edge(use_.edge)
                        .map_err(|_| "an edge has no geometry")?;
                    let start = body.topo().edge_start(use_.edge).ok_or("no start")?;
                    let end = body.topo().edge_end(use_.edge).ok_or("no end")?;
                    let (start, end) = (vertex(&mut out, start)?, vertex(&mut out, end)?);
                    let mapped = out
                        .add_edge_unchecked(
                            edge.curve.clone(),
                            edge.range,
                            start,
                            end,
                            edge.tolerance,
                        )
                        .map_err(|_| "an outline edge cannot be copied")?;
                    edges.insert(use_.edge, mapped);
                    edge_of.push(use_.edge);
                    mapped
                }
            };
            mapped_uses.push(EdgeUse {
                edge: mapped,
                sense: use_.sense,
            });
        }
        let mapped = out
            .add_face(
                geometry.surface.clone(),
                geometry.sense,
                vec![Loop { uses: mapped_uses }],
                t,
            )
            .map_err(|_| "a face of the block cannot be built")?;
        out.set_face_outer(mapped, vec![true])
            .map_err(|_| "a face of the block cannot be bounded")?;
        for pcurve in &geometry.pcurves {
            if let Some(&edge) = edges.get(&pcurve.edge)
                && loop_.uses.iter().any(|u| u.edge == pcurve.edge)
            {
                out.add_face_pcurve_with_sense(
                    mapped,
                    edge,
                    pcurve.curve.clone(),
                    pcurve.range,
                    pcurve.sense,
                )
                .map_err(|_| "a face of the block cannot take its pcurves")?;
            }
        }
        let sense = shell
            .iter()
            .find(|u| u.face == face)
            .map(|u| u.sense)
            .ok_or("a face outside the shell")?;
        uses.push(FaceUse {
            face: mapped,
            sense,
        });
    }
    let shell = out
        .add_shell(uses, t)
        .map_err(|_| "the block's shell cannot be built")?;
    out.add_solid(shell)
        .map_err(|_| "the block cannot be built")?;
    let block = out.build();
    super::validate_closed_result(&block, t).map_err(|_| "the block is not closed")?;
    Ok((block, drilled.planes.clone(), edge_of, vertex_of))
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::extrude::extrude_profile;
    use crate::operations::{ExtrudeOptions, Profile};
    use ocad_geom::{Circle2, Plane, TrimmedCurve2};

    fn tols() -> Tolerances {
        Tolerances {
            linear: 1.0e-9,
            angular: 1.0e-9,
        }
    }

    fn segment(a: [f64; 2], b: [f64; 2]) -> Curve2 {
        let (a, b) = (Point2::from(a), Point2::from(b));
        Curve2::Trimmed(Box::new(TrimmedCurve2 {
            basis: Curve2::Line(Line2::try_new(a, b - a).unwrap()),
            u1: 0.0,
            u2: (b - a).norm(),
            sense: true,
        }))
    }

    fn circle(center: [f64; 2], radius: f64) -> Curve2 {
        Curve2::Circle(
            Circle2::try_new(Point2::from(center), Vector2::new(1.0, 0.0), None, radius).unwrap(),
        )
    }

    /// An `a × b` plate `c` thick drilled through by holes `(x, y, r)`.
    fn plate(a: f64, b: f64, c: f64, holes: &[(f64, f64, f64)]) -> Body {
        let outline = vec![
            segment([0.0, 0.0], [a, 0.0]),
            segment([a, 0.0], [a, b]),
            segment([a, b], [0.0, b]),
            segment([0.0, b], [0.0, 0.0]),
        ];
        let mut loops = vec![outline];
        for &(x, y, r) in holes {
            loops.push(vec![circle([x, y], r)]);
        }
        let plane = Plane::try_new(Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
        extrude_profile(
            &Profile::new(plane, loops),
            Vector3::z(),
            c,
            &ExtrudeOptions::default(),
            &tols(),
        )
        .unwrap()
    }

    /// The protocol's closed form for a block drilled by one hole along z.
    fn drilled_offset(a: f64, b: f64, c: f64, rho: f64, d: f64) -> (f64, f64) {
        if d < rho {
            let v0 = a * b * c - PI * rho * rho * c;
            let s0 = 2.0 * (a * b + b * c + c * a) - 2.0 * PI * rho * rho + TAU * rho * c;
            let m = PI * (a + b + c) + PI * PI * rho - PI * c;
            return (v0 + s0 * d + m * d * d, s0 + 2.0 * m * d);
        }
        let vb = a * b * c
            + 2.0 * (a * b + b * c + c * a) * d
            + PI * (a + b + c) * d * d
            + 4.0 / 3.0 * PI * d * d * d;
        let sb = 2.0 * (a * b + b * c + c * a) + TAU * (a + b + c) * d + 4.0 * PI * d * d;
        let q = (d * d - rho * rho).sqrt();
        let dimple = TAU
            * (d * rho * rho / 2.0 - rho / 2.0 * (rho * q + d * d * (rho / d).asin())
                + (d.powi(3) - q.powi(3)) / 3.0);
        let phi = (rho / d).asin();
        let dimple_area = TAU * d * (rho * phi - d * (1.0 - phi.cos()));
        (
            vb - 2.0 * dimple,
            sb - 2.0 * PI * rho * rho + 2.0 * dimple_area,
        )
    }

    fn measures(body: &Body) -> (f64, f64) {
        let t = tols();
        (
            ocad_topoalgo::solid_volume(body, SolidId(0), &t).unwrap(),
            ocad_topoalgo::solid_area(body, SolidId(0), &t).unwrap(),
        )
    }

    fn round() -> OffsetOptions {
        OffsetOptions {
            join: super::super::OffsetJoin::Round,
            certify: false,
        }
    }

    fn close(got: f64, want: f64, what: &str) {
        assert!(
            (got - want).abs() <= 1.0e-8 * want.abs().max(1.0),
            "{what}: got {got}, want {want}"
        );
    }

    #[test]
    fn the_mouth_volume_meets_itself_where_the_hole_closes() {
        let r = 1.3;
        let below = mouth_volume(r, r * (1.0 - 1.0e-10));
        let above = mouth_volume(r, r * (1.0 + 1.0e-10));
        assert!((below - above).abs() < 1.0e-8, "{below} {above}");
    }

    #[test]
    fn a_drilled_plate_grows_as_its_closed_form_says() {
        let (a, b, c, rho) = (6.0, 5.0, 4.0, 1.2);
        let body = plate(a, b, c, &[(3.0, 2.5, rho)]);
        for d in [0.3, 0.9, 1.5, 2.3] {
            let (grown, records) = grown_drilled(&body, d, &round(), &tols())
                .unwrap_or_else(|| panic!("d {d}: the closed form refused"));
            let (volume, area) = measures(&grown);
            let (want_volume, want_area) = drilled_offset(a, b, c, rho, d);
            close(volume, want_volume, "volume");
            close(area, want_area, "area");
            assert_eq!(records.len(), grown.topo().len_faces());
            // The rounded block's 26 faces, two tori and, narrowed, a wall.
            let faces = if d < rho { 29 } else { 28 };
            assert_eq!(grown.topo().len_faces(), faces, "d {d}");
        }
    }

    #[test]
    fn solids_the_closed_form_does_not_hold_for_are_left_alone() {
        let t = tols();
        // No hole, a radius the distance meets, holes near the outline or
        // each other.
        assert!(grown_drilled(&plate(6.0, 5.0, 4.0, &[]), 1.0, &round(), &t).is_none());
        let one = plate(6.0, 5.0, 4.0, &[(3.0, 2.5, 1.0)]);
        assert!(grown_drilled(&one, 1.0, &round(), &t).is_none());
        let edge = plate(6.0, 5.0, 4.0, &[(1.0 + 5.0e-9, 2.5, 1.0)]);
        assert!(grown_drilled(&edge, 0.5, &round(), &t).is_none());
        let two = plate(6.0, 5.0, 4.0, &[(2.0, 2.5, 0.8), (3.6 + 5.0e-9, 2.5, 0.8)]);
        assert!(grown_drilled(&two, 0.5, &round(), &t).is_none());
    }

    fn placed(body: &Body, rotation: nalgebra::Matrix3<f64>, at: Vector3<f64>) -> Body {
        ocad_build::transformed_body(body, &ocad_math::Rigid3::new(rotation, at))
    }

    #[test]
    fn a_block_drilled_by_a_cut_grows_alike() {
        let t = tols();
        let (a, b, c, rho) = (6.0, 5.0, 4.0, 1.2);
        let block = ocad_build::prim::box_solid([0.0; 3], a, b, c).unwrap();
        let bore = placed(
            &ocad_build::prim::cylinder_solid(rho, c + 2.0).unwrap(),
            nalgebra::Matrix3::identity(),
            Vector3::new(a / 2.0, b / 2.0, -1.0),
        );
        let drilled =
            crate::builder::boolean_with_builder(crate::BoolOp::Cut, &block, &bore, &t).unwrap();
        for d in [0.7, 1.9] {
            let (grown, _) = grown_drilled(&drilled, d, &round(), &t)
                .unwrap_or_else(|| panic!("d {d}: the closed form refused"));
            let (volume, area) = measures(&grown);
            let (want_volume, want_area) = drilled_offset(a, b, c, rho, d);
            close(volume, want_volume, "volume");
            close(area, want_area, "area");
        }
    }

    #[test]
    fn a_turned_plate_grows_alike() {
        let (a, b, c, rho) = (6.0, 5.0, 4.0, 1.0);
        let axis = Vector3::new(1.0, 2.0, 3.0).normalize();
        let rotation =
            *nalgebra::Rotation3::from_axis_angle(&nalgebra::Unit::new_normalize(axis), 0.7)
                .matrix();
        let body = placed(
            &plate(a, b, c, &[(3.0, 2.5, rho)]),
            rotation,
            Vector3::new(0.2, -0.5, 0.8),
        );
        for d in [0.3, 2.5] {
            let (grown, _) = grown_drilled(&body, d, &round(), &tols())
                .unwrap_or_else(|| panic!("d {d}: the closed form refused"));
            let (volume, area) = measures(&grown);
            let (want_volume, want_area) = drilled_offset(a, b, c, rho, d);
            close(volume, want_volume, "volume");
            close(area, want_area, "area");
        }
    }

    /// The protocol's own drawing of a hole, an arc turned clockwise from
    /// a frame a rounding off square: one dimple's apex reads its `u` half
    /// a turn round, which must not count as a turn about it.
    #[test]
    fn a_dimple_measures_alike_whichever_way_its_apex_reads() {
        let (a, b, c) = (5.64974013576462, 6.917123746016168, 3.720847302234475);
        let (rho, d) = (1.2120423077681264, 1.2898065877780305);
        let outline = vec![
            segment([0.0, 0.0], [a, 0.0]),
            segment([a, 0.0], [a, b]),
            segment([a, b], [0.0, b]),
            segment([0.0, b], [0.0, 0.0]),
        ];
        let circle = Circle2::try_new(
            Point2::new(a / 2.0, b / 2.0),
            Vector2::new(1.0, 0.0),
            None,
            rho,
        )
        .unwrap();
        let hole = Curve2::Trimmed(Box::new(TrimmedCurve2 {
            basis: Curve2::Circle(circle),
            u1: -TAU,
            u2: 0.0,
            sense: false,
        }));
        let plane = Plane::try_new(Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
        let body = crate::operations::extrude(
            &Profile::new(plane, vec![outline, vec![hole]]),
            Vector3::z(),
            c,
            &ExtrudeOptions::default(),
            &tols(),
        )
        .unwrap();
        let (grown, _) = grown_drilled(&body, d, &round(), &tols()).expect("the closed form");
        let (volume, area) = measures(&grown);
        let (want_volume, want_area) = drilled_offset(a, b, c, rho, d);
        close(volume, want_volume, "volume");
        close(area, want_area, "area");
    }

    /// Points in a dimple, above the block over the filled hole and
    /// farther than the distance from the rim, lie outside the grown solid;
    /// points just inside its torus lie inside.
    #[test]
    fn points_in_a_dimple_lie_outside() {
        let t = tols();
        let (a, b, c, rho, d) = (5.0, 7.9, 2.97, 1.39, 1.89);
        let (cx, cy) = (a / 2.0, b / 2.0);
        let block = ocad_build::prim::box_solid([0.0; 3], a, b, c).unwrap();
        let bore = placed(
            &ocad_build::prim::cylinder_solid(rho, c + 2.0).unwrap(),
            nalgebra::Matrix3::identity(),
            Vector3::new(cx, cy, -1.0),
        );
        let drilled =
            crate::builder::boolean_with_builder(crate::BoolOp::Cut, &block, &bore, &t).unwrap();
        let (grown, _) = grown_drilled(&drilled, d, &round(), &t).expect("the closed form");
        // (out from the axis, off the cap, toward the rim's distance) in
        // the meridian, on several half-planes, over both caps.
        for (k, &(r, z)) in [
            (0.34, 1.69),
            (1.02, 1.86),
            (0.8, 1.81),
            (0.08, 1.64),
            (0.5, 1.77),
        ]
        .iter()
        .enumerate()
        {
            let angle = 0.9 * k as f64 + 0.3;
            let (x, y) = (cx + r * angle.cos(), cy + r * angle.sin());
            let rim = ((rho - r).powi(2) + z * z).sqrt();
            for (height, want) in [
                (c + z, rim <= d),
                (-z, rim <= d),
                (c + z * 0.9, (rho - r).hypot(z * 0.9) <= d),
            ] {
                let got = ocad_topoalgo::classify_point(
                    &grown,
                    SolidId(0),
                    Point3::new(x, y, height),
                    &t,
                )
                .unwrap();
                let inside = matches!(got, ocad_topoalgo::PointClass::Inside);
                assert_eq!(inside, want, "({x}, {y}, {height}): {got:?}");
            }
        }
    }

    /// Through a STEP file and back, every pcurve still lies on its edge.
    #[test]
    fn a_grown_drilled_block_passes_through_step() {
        let body = plate(6.0, 5.0, 4.0, &[(3.0, 2.5, 1.2)]);
        for d in [0.5, 1.6] {
            let (grown, _) = grown_drilled(&body, d, &round(), &tols()).unwrap();
            let text =
                ocad_step::write_step(&[&grown], &ocad_step::StepWriteOptions::default()).unwrap();
            let mut driver = ocad_step::Driver::new();
            let mut mapper = ocad_step::GeometryMapper::new();
            driver.feed(text.as_bytes(), &mut mapper).unwrap();
            driver.finish(&mut mapper).unwrap();
            let file = mapper.finalize().unwrap();
            let back = file.instantiated_bodies(&tols()).unwrap().remove(0);
            close(measures(&back).0, measures(&grown).0, "volume");
            for f in 0..back.topo().len_faces() as u32 {
                let geometry = back.face(FaceId(f)).unwrap();
                for pcurve in &geometry.pcurves {
                    let edge = back.edge(pcurve.edge).unwrap();
                    if edge.degenerated {
                        continue;
                    }
                    let (lo, hi) = (
                        pcurve.range.0.min(pcurve.range.1),
                        pcurve.range.0.max(pcurve.range.1),
                    );
                    for k in 0..=8 {
                        let at = edge.range.0 + (edge.range.1 - edge.range.0) * k as f64 / 8.0;
                        let uv = pcurve.curve.point(at.clamp(lo, hi));
                        let on = geometry.surface.point(uv.x, uv.y).unwrap();
                        let gap = (on - edge.curve.point(at).unwrap()).norm();
                        assert!(
                            gap <= 1.0e-7,
                            "d {d}: face {f} edge {:?}: {gap}",
                            pcurve.edge
                        );
                    }
                }
            }
        }
    }

    #[test]
    fn a_plate_with_two_holes_grows_both() {
        let (a, b, c) = (8.0, 5.0, 3.0);
        let holes = [(2.0, 2.5, 0.9), (6.0, 2.5, 0.6)];
        let body = plate(a, b, c, &holes);
        for d in [0.4, 0.75, 1.2] {
            let (grown, _) = grown_drilled(&body, d, &round(), &tols())
                .unwrap_or_else(|| panic!("d {d}: the closed form refused"));
            let (volume, _) = measures(&grown);
            let block = a * b * c
                + 2.0 * (a * b + b * c + c * a) * d
                + PI * (a + b + c) * d * d
                + 4.0 / 3.0 * PI * d.powi(3);
            let open: f64 = holes
                .iter()
                .map(|&(_, _, r)| {
                    2.0 * mouth_volume(r, d) + if r > d { PI * (r - d).powi(2) * c } else { 0.0 }
                })
                .sum();
            close(volume, block - open, "volume");
        }
    }
}
