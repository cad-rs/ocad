//! Faces of a solid put on new surfaces: a face moved rigidly, a wall
//! drafted.
//!
//! The topology is kept. Every vertex a changed face reaches moves to where
//! the surfaces round it now meet, and every edge to where its two faces
//! now meet. An edge that shrinks away or turns round, a hole that leaves
//! its face and a face that runs into another show that the change needs
//! another topology, and it is refused. A draft that closes on the way is
//! then cut out by the tilted planes instead.

use std::collections::{BTreeMap, BTreeSet};

use nalgebra::{DMatrix, DVector, Matrix3, Point3, Vector3};
use ocad_brep::{Body, Curve3, EdgeGeometry, Surface};
use ocad_geom::{Circle3, Line3, Plane};
use ocad_math::{Rigid3, Tolerances};
use ocad_topo::{EdgeId, FaceId, ShellId, SolidId, VertexId};
use ocad_topoalgo::{DomainSide, body_bounds_tight, ray_face_hits, surface_to_uv};

use crate::boolean::BoolOp;
use crate::delete::{Made, Room, height, on_face, run, samples_of, unsupported, volume_of};
use crate::operations::OperationError;
use crate::solids::solids_of;

fn invalid(reason: &str) -> OperationError {
    OperationError::InvalidInput {
        reason: reason.into(),
    }
}

/// `faces` of `body` moved by `by`, the faces round them run on to meet
/// them.
pub(crate) fn move_faces(body: &Body, faces: &[FaceId], by: &Rigid3, t: &Tolerances) -> Made<Body> {
    let mut moved = BTreeMap::new();
    for &face in named(body, faces)? {
        moved.insert(face, surface_of(body, face)?.transformed(by));
    }
    Reshape::new(body, &moved, Some(by), t, false)
        .and_then(|reshape| reshape.build())
        .map_err(|refused| {
            if runs_through(body, &moved) {
                invalid("the face moves through the part and leaves nothing of it")
            } else {
                refused
            }
        })
}

/// `body` with faces put on the surfaces `anew`, the faces round them run on,
/// or cut back, to meet them.
pub(crate) fn put_on(body: &Body, anew: &BTreeMap<FaceId, Surface>, t: &Tolerances) -> Made<Body> {
    Reshape::new(body, anew, None, t, false)?.build()
}

/// [`put_on`] for surfaces a hair from the old ones, swept walls among them.
pub(crate) fn settle_on(
    body: &Body,
    anew: &BTreeMap<FaceId, Surface>,
    t: &Tolerances,
) -> Made<Body> {
    Reshape::new(body, anew, None, t, true)?.build()
}

/// Whether one planar face alone is moved so far in that all of `body` lies
/// on its outer side.
fn runs_through(body: &Body, moved: &BTreeMap<FaceId, Surface>) -> bool {
    let mut moved = moved.iter();
    let (Some((&face, Surface::Plane(plane))), None) = (moved.next(), moved.next()) else {
        return false;
    };
    let out = body.face_outward_normal(face, plane.normal());
    let x = out.cross(&least_axis(out)).normalize();
    let rows = Matrix3::from_columns(&[x, out.cross(&x), out]).transpose();
    let level = Rigid3::new(rows, -(rows * plane.origin().coords));
    body_bounds_tight(&ocad_build::transformed_body(body, &level))
        .is_some_and(|bounds| bounds.min.z >= 0.0)
}

/// `faces` of `body` each turned by `angle` about the line where it meets
/// the plane through `neutral` square to `pull`, its outward normal towards
/// `pull`.
pub(crate) fn draft(
    body: &Body,
    faces: &[FaceId],
    neutral: Point3<f64>,
    pull: Vector3<f64>,
    angle: f64,
    t: &Tolerances,
) -> Made<Body> {
    if !(angle > 0.0 && angle < std::f64::consts::FRAC_PI_2) {
        return Err(invalid("a draft angle lies between 0 and a quarter turn"));
    }
    let pull = pull
        .try_normalize(1.0e-12)
        .ok_or_else(|| invalid("a draft needs a pull direction"))?;
    let mut tilted = BTreeMap::new();
    let mut outward = BTreeMap::new();
    for &face in named(body, faces)? {
        let Surface::Plane(plane) = surface_of(body, face)? else {
            return Err(unsupported("drafting a face that is not a plane"));
        };
        let out = body.face_outward_normal(face, plane.normal());
        let up = pull - out * pull.dot(&out);
        let rise = up.norm();
        if rise <= 1.0e-9 {
            return Err(invalid("a face along the neutral plane has no draft"));
        }
        let up = up / rise;
        let hinge = plane.origin() + up * ((neutral - plane.origin()).dot(&pull) / rise);
        let (sin, cos) = (angle.sin(), angle.cos());
        let normal = out * cos + up * sin;
        let along = out.cross(&up);
        // The new plane faces the way the old one did.
        let same = out.dot(&plane.normal()) > 0.0;
        let across = if same {
            normal.cross(&along)
        } else {
            along.cross(&normal)
        };
        let plane = Plane::try_new(hinge, along, across)
            .map_err(|_| unsupported("a tilted plane cannot be built"))?;
        tilted.insert(face, Surface::Plane(plane));
        outward.insert(face, (hinge, normal));
    }
    let kept = Reshape::new(body, &tilted, None, t, false)?.build();
    kept.or_else(|refused| {
        let above = |face: FaceId| {
            samples_of(body, face, t)
                .is_ok_and(|s| s.iter().all(|p| (p - neutral).dot(&pull) >= -t.linear))
        };
        if tilted.keys().all(|&face| above(face)) {
            cut_by(body, &outward, t)
        } else {
            Err(refused)
        }
    })
}

/// `body` without what lies past each tilted plane beside its face.
fn cut_by(
    body: &Body,
    tilted: &BTreeMap<FaceId, (Point3<f64>, Vector3<f64>)>,
    t: &Tolerances,
) -> Made<Body> {
    let bounds = body_bounds_tight(body).ok_or_else(|| unsupported("the solid has no bounds"))?;
    let eps = 1.0e-7 * (bounds.max - bounds.min).norm().max(1.0);
    let room = Room::new(bounds.min, bounds.max)?;
    let mut lost = Vec::new();
    for (&face, &(hinge, normal)) in tilted {
        let x = normal.cross(&least_axis(normal)).normalize();
        let past = Plane::try_new(hinge, x, normal.cross(&x))
            .map_err(|_| unsupported("a tilted plane cannot be built"))?;
        let past = room.clip(body, &Surface::Plane(past), false, t)?;
        for piece in solids_of(&past, t)? {
            let mut touches = false;
            for index in 0..piece.topo().len_faces() as u32 {
                touches |= on_face(body, face, &samples_of(&piece, FaceId(index), t)?, eps, t);
            }
            if touches {
                lost.push(piece);
            }
        }
    }
    let mut out = body.clone();
    for piece in &lost {
        out = run(BoolOp::Cut, &out, piece, t)?;
    }
    if out.topo().len_solids() == 0 || volume_of(&out, t)? <= 0.0 {
        return Err(unsupported("the drafted faces leave no solid"));
    }
    Ok(out)
}

pub(crate) fn least_axis(n: Vector3<f64>) -> Vector3<f64> {
    if n.x.abs() < 0.6 {
        Vector3::x()
    } else {
        Vector3::y()
    }
}

fn named<'a>(body: &Body, faces: &'a [FaceId]) -> Made<&'a [FaceId]> {
    if faces.is_empty() {
        return Err(invalid("no face is named"));
    }
    if faces
        .iter()
        .any(|f| f.0 as usize >= body.topo().len_faces())
    {
        return Err(invalid("a named face is not of the solid"));
    }
    Ok(faces)
}

fn surface_of(body: &Body, face: FaceId) -> Made<&Surface> {
    body.face(face)
        .map(|g| &g.surface)
        .map_err(|_| unsupported("a face has no geometry"))
}

/// A solid being put on new surfaces.
struct Reshape<'a> {
    body: &'a Body,
    moved: &'a BTreeMap<FaceId, Surface>,
    /// The motion that carries all the moved faces, if it is one.
    by: Option<&'a Rigid3>,
    t: &'a Tolerances,
    /// Whether walls swept along a line are moved too, each to one beside it.
    sweeps: bool,
    size: f64,
    /// Each edge's faces, one twice for a seam.
    users: Vec<Vec<FaceId>>,
    points: Vec<Point3<f64>>,
}

impl<'a> Reshape<'a> {
    fn new(
        body: &'a Body,
        moved: &'a BTreeMap<FaceId, Surface>,
        by: Option<&'a Rigid3>,
        t: &'a Tolerances,
        sweeps: bool,
    ) -> Made<Self> {
        let topo = body.topo();
        let bounds =
            body_bounds_tight(body).ok_or_else(|| unsupported("the solid has no bounds"))?;
        let mut users = vec![Vec::new(); topo.len_edges()];
        for index in 0..topo.len_faces() as u32 {
            for use_ in topo.iter_face_edge_uses(FaceId(index)) {
                users[use_.edge.0 as usize].push(FaceId(index));
            }
        }
        let mut made = Reshape {
            body,
            moved,
            by,
            t,
            sweeps,
            size: (bounds.max - bounds.min).norm(),
            users,
            points: Vec::new(),
        };
        made.points = (0..topo.len_vertices() as u32)
            .map(|v| made.vertex(VertexId(v)))
            .collect::<Made<_>>()?;
        Ok(made)
    }

    /// How far a rebuilt point may lie from a surface it is on.
    fn near(&self) -> f64 {
        1.0e-10 * self.size.max(1.0)
    }

    /// How far `p` stands off `s`, on which side.
    fn height(&self, s: &Surface, p: Point3<f64>) -> Option<f64> {
        height(s, p).or_else(|| {
            let Surface::Extrusion(swept) = s else {
                return None;
            };
            if !self.sweeps {
                return None;
            }
            let (u, v) = surface_to_uv(s, p).ok()?;
            let foot = ocad_topoalgo::uv_to_surface_point(s, u, v).ok()?;
            let out = swept.basis.derivative(u).ok()?.cross(&swept.dir);
            Some((p - foot).dot(&out.try_normalize(0.0)?))
        })
    }

    fn surface(&self, face: FaceId) -> Made<&Surface> {
        match self.moved.get(&face) {
            Some(surface) => Ok(surface),
            None => surface_of(self.body, face),
        }
    }

    fn ends(&self, edge: EdgeId) -> Made<(VertexId, VertexId)> {
        let topo = self.body.topo();
        topo.edge_start(edge)
            .zip(topo.edge_end(edge))
            .ok_or_else(|| unsupported("an edge has no ends"))
    }

    fn old_edge(&self, edge: EdgeId) -> Made<&'a EdgeGeometry> {
        self.body
            .edge(edge)
            .map_err(|_| unsupported("an edge has no geometry"))
    }

    /// Where vertex `v` goes: the point nearest where it was that lies on
    /// all the surfaces round it.
    fn vertex(&self, v: VertexId) -> Made<Point3<f64>> {
        let old = self
            .body
            .point(v)
            .map_err(|_| unsupported("a vertex has no point"))?;
        let mut faces: BTreeSet<FaceId> = BTreeSet::new();
        let mut seam = None;
        for (index, users) in self.users.iter().enumerate() {
            let edge = EdgeId(index as u32);
            let (start, end) = self.ends(edge)?;
            if start != v && end != v {
                continue;
            }
            faces.extend(users);
            if users.len() == 2 && users[0] == users[1] {
                seam = Some((edge, users[0]));
            }
        }
        let touched = faces.iter().filter(|f| self.moved.contains_key(f)).count();
        if touched == 0 {
            return Ok(old);
        }
        let carried = self.by.map_or(old, |by| by.apply_point(old));
        if self.by.is_some() && touched == faces.len() {
            return Ok(carried);
        }
        if let Some((edge, wall)) = seam {
            return self.seam_end(edge, wall, &faces, old);
        }
        let surfaces: Vec<&Surface> = faces
            .iter()
            .map(|&f| self.surface(f))
            .collect::<Made<_>>()?;
        // A face the motion slides along itself holds the moved corner too,
        // tangent to a moved one or not.
        let holds = |s: &&Surface| {
            self.height(s, carried)
                .is_some_and(|h| h.abs() <= 0.01 * self.near())
        };
        if surfaces.iter().all(holds) {
            return Ok(carried);
        }
        self.meeting(&surfaces, old)
    }

    /// The point of the wall's surface square off `p`.
    fn onto(&self, wall: FaceId, mut p: Point3<f64>) -> Made<Point3<f64>> {
        let cylinder = match self.surface(wall)? {
            Surface::Cylinder(cylinder) => {
                // A seam goes across with the axis, and so stays on one it
                // was on.
                if let (None, Surface::Cylinder(old)) = (self.by, surface_of(self.body, wall)?) {
                    let axis = cylinder.axis();
                    let across = cylinder.origin() - old.origin();
                    if axis.cross(&old.axis()).norm() <= 1.0e-9 {
                        p += across - axis * across.dot(&axis);
                    }
                }
                cylinder
            }
            // The same place on a section that runs beside the old one.
            Surface::Extrusion(swept) => {
                let (u, _) = surface_to_uv(surface_of(self.body, wall)?, p)
                    .map_err(|_| unsupported("a seam off its wall"))?;
                let q = swept
                    .basis
                    .point(u)
                    .map_err(|_| unsupported("a seam off its wall"))?;
                return Ok(q + swept.dir * (p - q).dot(&swept.dir));
            }
            _ => return Ok(p),
        };
        let off = p - cylinder.origin();
        let flat = off - cylinder.axis() * off.dot(&cylinder.axis());
        let out = flat
            .try_normalize(self.near())
            .ok_or_else(|| unsupported("a seam on the axis of its wall"))?;
        Ok(p + out * (cylinder.radius() - flat.norm()))
    }

    /// The end of a straight seam of `wall`: the one other surface there
    /// crosses the seam's line.
    fn seam_end(
        &self,
        edge: EdgeId,
        wall: FaceId,
        faces: &BTreeSet<FaceId>,
        old: Point3<f64>,
    ) -> Made<Point3<f64>> {
        let refused = || unsupported("moving a face whose seam ends on a curved face");
        let geometry = self.old_edge(edge)?;
        let (a, b) = geometry.range;
        if line_of(&geometry.curve).is_none() {
            return Err(refused());
        }
        let on = |u: f64| {
            let p = geometry.curve.point(u).map_err(|_| refused())?;
            Ok(if self.moved.contains_key(&wall) {
                self.onto(wall, self.by.map_or(p, |by| by.apply_point(p)))?
            } else {
                p
            })
        };
        let (from, to) = (on(a)?, on(b)?);
        let start = if (geometry.curve.point(a).map_err(|_| refused())? - old).norm()
            <= (geometry.curve.point(b).map_err(|_| refused())? - old).norm()
        {
            from
        } else {
            to
        };
        let along = to - from;
        let mut met = None;
        for &face in faces.iter().filter(|&&f| f != wall) {
            let Surface::Plane(plane) = self.surface(face)? else {
                return Err(refused());
            };
            let rate = along.dot(&plane.normal());
            if rate.abs() <= 1.0e-9 * along.norm() {
                return Err(refused());
            }
            let p = start - along * ((start - plane.origin()).dot(&plane.normal()) / rate);
            if met.is_some_and(|q: Point3<f64>| (p - q).norm() > self.near()) {
                return Err(refused());
            }
            met = Some(p);
        }
        met.ok_or_else(refused)
    }

    /// The point on all of `surfaces` nearest `from`, by Newton's steps of
    /// least length.
    fn meeting(&self, surfaces: &[&Surface], from: Point3<f64>) -> Made<Point3<f64>> {
        let apart = || unsupported("the faces round a corner no longer meet in one point");
        let read = |s: &Surface, p: Point3<f64>| {
            let value = self.height(s, p)?;
            let step = 1.0e-5 * self.size;
            let mut slope = Vector3::zeros();
            for k in 0..3 {
                let mut d = Vector3::zeros();
                d[k] = step;
                slope[k] = (self.height(s, p + d)? - self.height(s, p - d)?) / (2.0 * step);
            }
            Some((value, slope.try_normalize(0.0)?))
        };
        let mut p = from;
        for _ in 0..50 {
            let mut slopes = DMatrix::zeros(surfaces.len(), 3);
            let mut values = DVector::zeros(surfaces.len());
            for (row, s) in surfaces.iter().enumerate() {
                let (value, slope) = read(s, p)
                    .ok_or_else(|| unsupported("a corner on a surface with no closed form"))?;
                values[row] = value;
                slopes.set_row(row, &slope.transpose());
            }
            if values.amax() <= 1.0e-3 * self.near() {
                return Ok(p);
            }
            let svd = slopes.svd(true, true);
            if svd.rank(1.0e-7) < 3 {
                return Err(apart());
            }
            let step = svd.solve(&values, 1.0e-12).map_err(|_| apart())?;
            p -= Vector3::new(step[0], step[1], step[2]);
            if step.norm() <= 1.0e-15 * self.size.max(p.coords.norm()) {
                break;
            }
        }
        let off = surfaces
            .iter()
            .map(|s| self.height(s, p).map_or(f64::INFINITY, f64::abs))
            .fold(0.0, f64::max);
        if off <= self.near() {
            Ok(p)
        } else {
            Err(apart())
        }
    }

    fn changed(&self, edge: EdgeId) -> Made<bool> {
        let (start, end) = self.ends(edge)?;
        let shifted = |v: VertexId| {
            self.body
                .point(v)
                .map_or(true, |p| p != self.points[v.0 as usize])
        };
        Ok(self.users[edge.0 as usize]
            .iter()
            .any(|f| self.moved.contains_key(f))
            || shifted(start)
            || shifted(end))
    }

    /// The curve and range of `edge` between its faces' surfaces.
    fn edge(&self, edge: EdgeId) -> Made<(Curve3, (f64, f64))> {
        let geometry = self.old_edge(edge)?;
        if geometry.degenerated || !self.changed(edge)? {
            return Ok((geometry.curve.clone(), geometry.range));
        }
        let users = &self.users[edge.0 as usize];
        let (start, end) = self.ends(edge)?;
        let (from, to) = (self.points[start.0 as usize], self.points[end.0 as usize]);
        let carried = self
            .by
            .filter(|_| users.iter().all(|f| self.moved.contains_key(f)));
        let closing =
            || unsupported("an edge shrinks away or turns round: a face closes on the way");
        let made = if let Some(old) = line_of(&geometry.curve) {
            let reversed = geometry
                .curve
                .derivative(geometry.range.0)
                .is_ok_and(|d| d.dot(&old.derivative()) < 0.0);
            let mut way = old.derivative() * if reversed { -1.0 } else { 1.0 };
            if let Some(by) = carried {
                way = by.apply_vector(way);
            }
            let run = to - from;
            let length = run.norm();
            if length <= 1.0e-6 * self.size.min(1.0) || run.dot(&way) <= 0.0 {
                return Err(closing());
            }
            let line = Line3::try_new(from, run / length).map_err(|_| closing())?;
            (Curve3::Line(line), (0.0, length))
        } else if let Some(by) = carried {
            (geometry.curve.transformed(by), geometry.range)
        } else {
            self.arc(edge, geometry, users, (from, to))?
        };
        let (curve, range) = &made;
        for k in 0..=4 {
            let u = range.0 + (range.1 - range.0) * f64::from(k) / 4.0;
            let p = curve
                .point(u)
                .map_err(|_| unsupported("a rebuilt edge has no point"))?;
            for &face in users {
                if carried.is_none()
                    && self
                        .height(self.surface(face)?, p)
                        .is_none_or(|h| h.abs() > self.near())
                {
                    return Err(unsupported(
                        "an edge between the moved faces and those round them is neither straight nor a circle",
                    ));
                }
            }
        }
        Ok(made)
    }

    /// An edge between a plane and a swept wall square to it: the wall's
    /// section there, run through as before. `None` for other edges.
    fn section(
        &self,
        edge: EdgeId,
        geometry: &EdgeGeometry,
        users: &[FaceId],
        (from, to): (Point3<f64>, Point3<f64>),
    ) -> Made<Option<(Curve3, (f64, f64))>> {
        let (mut plane, mut wall) = (None, None);
        for &face in users {
            match self.surface(face)? {
                Surface::Plane(p) => plane = Some(p),
                Surface::Extrusion(s) if self.sweeps => wall = Some(s),
                _ => return Ok(None),
            }
        }
        let (Some(plane), Some(wall)) = (plane, wall) else {
            return Ok(None);
        };
        let refused = || unsupported("an edge that does not follow its wall's section");
        let n = plane.normal();
        if n.cross(&wall.dir).norm() > 1.0e-9 {
            return Err(refused());
        }
        let (lo, hi) = geometry.range;
        let foot = wall.basis.point(lo).map_err(|_| refused())?;
        let rise = wall.dir * ((plane.origin() - foot).dot(&n) / wall.dir.dot(&n));
        let curve = wall
            .basis
            .transformed(&Rigid3::new(Matrix3::identity(), rise));
        let (start, end) = self.ends(edge)?;
        let range = if start == end {
            (lo, hi)
        } else {
            let near = |p: Point3<f64>, at: f64| {
                let slack = 1.0e-3 * (hi - lo).abs();
                ocad_geom::project::curve_closest_point(&curve, (at - slack, at + slack), p)
                    .map(|(at, _)| at)
                    .map_err(|_| refused())
            };
            (near(from, lo)?, near(to, hi)?)
        };
        let meets = |at: f64, p: Point3<f64>| {
            let q = curve.point(at).map_err(|_| refused())?;
            Ok((q - p).norm() <= 10.0 * self.near())
        };
        if !(meets(range.0, from)? && meets(range.1, to)?) {
            return Err(refused());
        }
        Ok(Some((curve, range)))
    }

    /// A circular edge between a plane and a cylinder square to it.
    fn arc(
        &self,
        edge: EdgeId,
        geometry: &EdgeGeometry,
        users: &[FaceId],
        (from, to): (Point3<f64>, Point3<f64>),
    ) -> Made<(Curve3, (f64, f64))> {
        let refused = || {
            unsupported(
                "moving a curved edge that is not between a plane and a cylinder square to it",
            )
        };
        if let Some(made) = self.section(edge, geometry, users, (from, to))? {
            return Ok(made);
        }
        let mut basis = &geometry.curve;
        while let Curve3::Trimmed(trimmed) = basis {
            if !trimmed.sense {
                return Err(refused());
            }
            basis = &trimmed.basis;
        }
        let Curve3::Circle(circle) = basis else {
            return Err(refused());
        };
        let (mut plane, mut wall) = (None, None);
        for &face in users {
            match self.surface(face)? {
                Surface::Plane(p) => plane = Some(p),
                Surface::Cylinder(c) => wall = Some((face, c)),
                _ => return Err(refused()),
            }
        }
        let (Some(plane), Some((wall, cylinder))) = (plane, wall) else {
            return Err(refused());
        };
        let (n, axis) = (plane.normal(), cylinder.axis());
        let rate = n.dot(&axis);
        if n.cross(&axis).norm() > 1.0e-9 {
            return Err(refused());
        }
        let centre =
            cylinder.origin() + axis * ((plane.origin() - cylinder.origin()).dot(&n) / rate);
        let (mut x, mut y) = (circle.x_dir(), circle.y_dir());
        if let Some(by) = self.by.filter(|_| self.moved.contains_key(&wall)) {
            (x, y) = (by.apply_vector(x), by.apply_vector(y));
        }
        let (mut lo, mut hi) = geometry.range;
        let (start, end) = self.ends(edge)?;
        if start == end {
            // A whole circle starts where its vertex went.
            let v = from - centre;
            let turn = v.dot(&y).atan2(v.dot(&x)) - lo;
            let (sin, cos) = (
                ocad_math::deterministic::sin(turn),
                ocad_math::deterministic::cos(turn),
            );
            (x, y) = (x * cos + y * sin, y * cos - x * sin);
        }
        let made = Circle3::try_new(centre, x, y, cylinder.radius()).map_err(|_| refused())?;
        if start != end {
            let turn = |p: Point3<f64>, old: f64| {
                let v = p - centre;
                let to = v.dot(&y).atan2(v.dot(&x)) - old;
                old + to - std::f64::consts::TAU * (to / std::f64::consts::TAU).round()
            };
            (lo, hi) = (turn(from, lo), turn(to, hi));
            if hi - lo <= 1.0e-6 || hi - lo >= std::f64::consts::TAU {
                return Err(unsupported(
                    "an edge shrinks away or turns round: a face closes on the way",
                ));
            }
        }
        let reach = 10.0 * self.near();
        if (made.point(lo) - from).norm() > reach || (made.point(hi) - to).norm() > reach {
            return Err(refused());
        }
        Ok((Curve3::Circle(made), (lo, hi)))
    }

    fn build(&self) -> Made<Body> {
        let topo = self.body.topo();
        let broken = || unsupported("the moved solid cannot be put together");
        let mut out = Body::new();
        for &p in &self.points {
            out.add_vertex(p);
        }
        let mut changed = BTreeSet::new();
        for index in 0..topo.len_edges() as u32 {
            let edge = EdgeId(index);
            let geometry = self.old_edge(edge)?;
            let (start, end) = self.ends(edge)?;
            if geometry.degenerated {
                out.add_degenerated_edge(start, geometry.tolerance);
                continue;
            }
            if self.changed(edge)? {
                changed.insert(edge);
            }
            let (curve, range) = self.edge(edge)?;
            out.add_edge(start, end, curve, range, geometry.tolerance);
        }
        let mut touched = BTreeSet::new();
        for index in 0..topo.len_faces() as u32 {
            let face = FaceId(index);
            let geometry = self.body.face(face).map_err(|_| broken())?;
            let loops = topo.face_loops(face).ok_or_else(broken)?.to_vec();
            let surface = self.surface(face)?;
            let made = out.add_face(loops, surface.clone(), geometry.sense, geometry.tolerance);
            out.set_face_outer(made, geometry.outer.clone())
                .map_err(|_| broken())?;
            let anew = self.moved.contains_key(&face)
                || topo
                    .iter_face_edge_uses(face)
                    .any(|u| changed.contains(&u.edge));
            if anew {
                // Its edges' images follow from its closed form.
                if self.height(surface, Point3::origin()).is_none() {
                    return Err(unsupported(
                        "a face beside the moved ones has no closed form",
                    ));
                }
                touched.insert(face);
                continue;
            }
            out.set_face_window(made, geometry.window)
                .map_err(|_| broken())?;
            for image in &geometry.pcurves {
                out.add_face_pcurve(made, image.clone())
                    .map_err(|_| broken())?;
            }
        }
        for index in 0..topo.len_shells() as u32 {
            let shell = ShellId(index);
            let faces = topo.shell_faces(shell).ok_or_else(broken)?.to_vec();
            out.add_shell(faces, self.body.shell_tolerance(shell).unwrap_or(0.0));
        }
        for index in 0..topo.len_solids() as u32 {
            let solid = SolidId(index);
            let shell = topo.solid_shell(solid).ok_or_else(broken)?;
            let voids = topo.solid_voids(solid).unwrap_or_default().to_vec();
            out.add_solid_with_voids(shell, voids).ok_or_else(broken)?;
        }
        for index in 0..out.topo().len_solids() as u32 {
            let volume = ocad_topoalgo::solid_volume(&out, SolidId(index), self.t);
            if volume.map_or(true, |v| v <= 0.0) {
                return Err(unsupported("the moved faces turn the solid inside out"));
            }
        }
        for &face in &touched {
            holes_stay(&out, face)?;
        }
        self.clear(&out, &touched, &changed)?;
        Ok(out)
    }

    /// Refuses a result where an edge runs through a face it does not
    /// bound, one of the two changed.
    fn clear(
        &self,
        out: &Body,
        touched: &BTreeSet<FaceId>,
        changed: &BTreeSet<EdgeId>,
    ) -> Made<()> {
        let topo = out.topo();
        let margin = 1.0e-6 * self.size;
        for index in 0..topo.len_edges() as u32 {
            let edge = EdgeId(index);
            if out.edge(edge).map_or(true, |g| g.degenerated) {
                continue;
            }
            let users = &self.users[index as usize];
            let line = outline(out, edge)?;
            for other in (0..topo.len_faces() as u32).map(FaceId) {
                if users.contains(&other) || !(changed.contains(&edge) || touched.contains(&other))
                {
                    continue;
                }
                for pair in line.windows(2) {
                    let run = pair[1] - pair[0];
                    let length = run.norm();
                    if length <= 2.0 * margin {
                        continue;
                    }
                    let hits = ray_face_hits(out, other, pair[0], run / length, self.t)
                        .map_err(|e| unsupported(format!("a moved face cannot be checked: {e}")))?;
                    if hits.hits.iter().any(|hit| {
                        hit.side == DomainSide::Inside
                            && hit.distance > margin
                            && hit.distance < length - margin
                    }) {
                        return Err(unsupported("a moved face runs into another face"));
                    }
                }
            }
        }
        Ok(())
    }
}

/// The straight carrier of `curve`.
fn line_of(curve: &Curve3) -> Option<&Line3> {
    match curve {
        Curve3::Line(line) => Some(line),
        Curve3::Trimmed(trimmed) => line_of(&trimmed.basis),
        _ => None,
    }
}

/// `edge` as chords, start to end.
fn outline(body: &Body, edge: EdgeId) -> Made<Vec<Point3<f64>>> {
    let geometry = body
        .edge(edge)
        .map_err(|_| unsupported("an edge has no geometry"))?;
    let steps = if line_of(&geometry.curve).is_some() {
        1
    } else {
        48
    };
    let (a, b) = geometry.range;
    (0..=steps)
        .map(|k| {
            geometry
                .curve
                .point(a + (b - a) * f64::from(k) / f64::from(steps))
                .map_err(|_| unsupported("an edge has no point"))
        })
        .collect()
}

/// Refuses a planar face with a hole outside its outline or in another
/// hole.
fn holes_stay(body: &Body, face: FaceId) -> Made<()> {
    let surface = surface_of(body, face)?;
    let Some(loops) = body.topo().face_loops(face) else {
        return Ok(());
    };
    if loops.len() < 2 || !matches!(surface, Surface::Plane(_)) {
        return Ok(());
    }
    let mut rings: Vec<Vec<(f64, f64)>> = Vec::new();
    for loop_ in loops {
        let mut ring = Vec::new();
        for use_ in &loop_.uses {
            let mut line = outline(body, use_.edge)?;
            if !use_.sense.is_forward() {
                line.reverse();
            }
            line.pop();
            for p in line {
                ring.push(
                    surface_to_uv(surface, p)
                        .map_err(|_| unsupported("a moved edge leaves its face"))?,
                );
            }
        }
        rings.push(ring);
    }
    let area = |ring: &[(f64, f64)]| -> f64 {
        (0..ring.len())
            .map(|i| {
                let (p, q) = (ring[i], ring[(i + 1) % ring.len()]);
                p.0 * q.1 - q.0 * p.1
            })
            .sum::<f64>()
            .abs()
    };
    let holds = |ring: &[(f64, f64)], p: (f64, f64)| {
        (0..ring.len()).fold(false, |inside, i| {
            let (a, b) = (ring[i], ring[(i + 1) % ring.len()]);
            let crosses =
                (a.1 > p.1) != (b.1 > p.1) && p.0 < a.0 + (b.0 - a.0) * (p.1 - a.1) / (b.1 - a.1);
            inside != crosses
        })
    };
    let Some(outer) = (0..rings.len()).max_by(|&i, &j| area(&rings[i]).total_cmp(&area(&rings[j])))
    else {
        return Ok(());
    };
    for (i, ring) in rings.iter().enumerate().filter(|(i, _)| *i != outer) {
        let astray = ring.iter().any(|&p| {
            !holds(&rings[outer], p)
                || (rings.iter().enumerate())
                    .any(|(j, other)| j != i && j != outer && holds(other, p))
        });
        if astray {
            return Err(unsupported("a moved hole leaves its face or meets another"));
        }
    }
    Ok(())
}
