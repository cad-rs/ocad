//! Independent STEP file checks for the mesh scoring: the length unit, the
//! B-rep vertices, the box the geometry cannot leave and the faces' surfaces
//! are read from the file's own records (through the Part 21 parser, never
//! through the geometry mapper), then held against the kernel's mesh. Ported
//! from the step-conformance `step-check` crate (MIT OR Apache-2.0); the
//! rewrite keeps our nalgebra types and parser records instead of its text
//! scanning. Provenance lives in `docs/tech-selection.md`.

use std::collections::{BTreeMap, BTreeSet};
use std::fmt;

use nalgebra::{Matrix3, Point3, Vector3};
use ocad_step::StepError;
use ocad_step::parser::{Driver, Entity, EntitySink, Param};

const MAX_PLACEMENTS: usize = 100_000;

/// How far a face may stray from its surface, in multiples of the tolerance
/// it was tessellated to. Four, because the reference kernel's own mesh
/// reaches 3.4 times its tolerance on a surface of revolution.
pub const SLACK: f64 = 4.0;

/// A rigid placement: rotation columns and translation, in millimetres.
#[derive(Clone, Copy, Debug)]
struct Frame {
    m: Matrix3<f64>,
    t: Vector3<f64>,
}

impl Frame {
    fn identity() -> Self {
        Self {
            m: Matrix3::identity(),
            t: Vector3::zeros(),
        }
    }

    fn transform_point(&self, p: Point3<f64>) -> Point3<f64> {
        Point3::from(self.m * p.coords + self.t)
    }

    /// `self` after `inner`.
    fn then(&self, inner: &Frame) -> Frame {
        Frame {
            m: self.m * inner.m,
            t: self.m * inner.t + self.t,
        }
    }

    fn inverse(&self) -> Frame {
        let mt = self.m.transpose();
        Frame {
            m: mt,
            t: -(mt * self.t),
        }
    }

    fn z_axis(&self) -> Vector3<f64> {
        self.m * Vector3::z()
    }
}

/// One DATA-section record as the Part 21 parser delivered it.
#[derive(Clone)]
struct Record {
    kind: String,
    params: Vec<Param>,
    groups: Vec<(String, Vec<Param>)>,
}

impl Record {
    fn is_complex(&self) -> bool {
        self.kind.contains('&')
    }

    /// The instance type: its keyword for a simple instance, empty for a
    /// complex one (the reference checker's rule).
    fn simple_kind(&self) -> &str {
        if self.is_complex() { "" } else { &self.kind }
    }

    fn has(&self, name: &str) -> bool {
        self.groups.iter().any(|(k, _)| k == name)
    }

    fn has_containing(&self, part: &str) -> bool {
        self.groups.iter().any(|(k, _)| k.contains(part))
    }

    fn group_params(&self, name: &str) -> Option<&[Param]> {
        self.groups
            .iter()
            .find(|(k, _)| k == name)
            .map(|(_, p)| p.as_slice())
    }
}

#[derive(Default)]
struct Collector {
    records: BTreeMap<u64, Record>,
    pending: Option<Vec<(String, Vec<Param>)>>,
}

impl EntitySink for Collector {
    fn complex_entity(
        &mut self,
        _id: u64,
        groups: &[(String, Vec<Param>)],
    ) -> Result<(), StepError> {
        self.pending = Some(groups.to_vec());
        Ok(())
    }

    fn entity(&mut self, entity: Entity) -> Result<(), StepError> {
        let groups = self
            .pending
            .take()
            .unwrap_or_else(|| vec![(entity.keyword.clone().into_owned(), entity.params.clone())]);
        self.records.insert(
            entity.id,
            Record {
                kind: entity.keyword.clone().into_owned(),
                params: entity.params,
                groups,
            },
        );
        Ok(())
    }
}

fn collect(text: &str) -> Result<BTreeMap<u64, Record>, String> {
    let mut driver = Driver::new();
    let mut collector = Collector::default();
    driver
        .feed(text.as_bytes(), &mut collector)
        .map_err(|e| format!("read file text: {e}"))?;
    driver
        .finish(&mut collector)
        .map_err(|e| format!("read file text: {e}"))?;
    Ok(collector.records)
}

fn flatten_refs(params: &[Param], out: &mut Vec<u64>) {
    for p in params {
        match p {
            Param::Reference(id) => out.push(*id),
            Param::List(items) => flatten_refs(items, out),
            Param::Typed(_, inner) => flatten_refs(std::slice::from_ref(inner), out),
            _ => {}
        }
    }
}

fn refs_of(params: &[Param]) -> Vec<u64> {
    let mut out = Vec::new();
    flatten_refs(params, &mut out);
    out
}

fn refs(rec: &Record) -> Vec<u64> {
    refs_of(&rec.params)
}

fn flatten_numbers(params: &[Param], out: &mut Vec<f64>) {
    for p in params {
        match p {
            Param::Int(v) => out.push(*v as f64),
            Param::Real(v) => out.push(*v),
            Param::Coords2(values) => out.extend_from_slice(values),
            Param::Coords3(values) => out.extend_from_slice(values),
            Param::List(items) => flatten_numbers(items, out),
            Param::Typed(_, inner) => flatten_numbers(std::slice::from_ref(inner), out),
            _ => {}
        }
    }
}

fn numbers(rec: &Record) -> Vec<f64> {
    let mut out = Vec::new();
    flatten_numbers(&rec.params, &mut out);
    out
}

/// The coordinate triple of a point-like record (a `CARTESIAN_POINT` or a
/// `DIRECTION`): the last three-number list among its parameters.
fn point_like(rec: &Record) -> Option<Point3<f64>> {
    for p in rec.params.iter().rev() {
        if let Param::Coords3(values) = p {
            return Some(Point3::new(values[0], values[1], values[2]));
        }
        if let Param::List(items) = p {
            let mut v = Vec::with_capacity(3);
            let mut ok = true;
            for q in items {
                match q {
                    Param::Real(x) => v.push(*x),
                    Param::Int(i) => v.push(*i as f64),
                    _ => {
                        ok = false;
                        break;
                    }
                }
            }
            if ok && v.len() == 3 {
                return Some(Point3::new(v[0], v[1], v[2]));
            }
        }
    }
    None
}

/// A circle, cylinder, sphere or cone is bounded by its one radius; a torus
/// and an ellipse by the sum of their two.
fn radius(rec: &Record) -> f64 {
    let n = numbers(rec);
    match rec.simple_kind() {
        "toroidal_surface" | "ellipse" => n.iter().take(2).map(|v| v.abs()).sum(),
        _ => n.first().map_or(0.0, |v| v.abs()),
    }
}

fn normalize(v: Vector3<f64>) -> Option<Vector3<f64>> {
    let n = v.norm();
    (n.is_finite() && n > 1e-12).then(|| v / n)
}

fn any_orthonormal(z: Vector3<f64>) -> Vector3<f64> {
    let candidate = if z.x.abs() < 0.9 {
        Vector3::x()
    } else {
        Vector3::y()
    };
    normalize(candidate - z * candidate.dot(&z)).unwrap_or_else(Vector3::x)
}

fn bounds<'a>(
    points: impl IntoIterator<Item = &'a Point3<f64>>,
) -> Option<(Point3<f64>, Point3<f64>)> {
    let mut it = points.into_iter();
    let first = *it.next()?;
    Some(it.fold((first, first), |(lo, hi), p| {
        (
            Point3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z)),
            Point3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z)),
        )
    }))
}

/// The frame an `AXIS2_PLACEMENT_3D` stands for, with its origin in
/// millimetres. An axis or reference direction left out (`$`) is the
/// standard one.
fn placement(records: &BTreeMap<u64, Record>, id: u64, s: f64) -> Option<Frame> {
    let rec = records.get(&id)?;
    if rec.simple_kind() != "axis2_placement_3d" {
        return None;
    }
    let at = |i: usize| -> Option<Point3<f64>> {
        let r = match rec.params.get(i)? {
            Param::Reference(r) => *r,
            _ => return None,
        };
        point_like(records.get(&r)?)
    };
    let origin = Point3::from(at(1)?.coords * s);
    let z = normalize(at(2).unwrap_or(Point3::new(0.0, 0.0, 1.0)).coords)?;
    let x = at(3).unwrap_or(Point3::new(1.0, 0.0, 0.0)).coords;
    let x = normalize(x - z * x.dot(&z)).unwrap_or_else(|| any_orthonormal(z));
    let y = z.cross(&x);
    Some(Frame {
        m: Matrix3::from_columns(&[x, y, z]),
        t: origin.coords,
    })
}

fn location(records: &BTreeMap<u64, Record>, id: u64) -> Option<u64> {
    let rec = records.get(&id)?;
    (rec.simple_kind() == "axis2_placement_3d").then(|| refs(rec).first().copied())?
}

/// Where the file puts each piece of its geometry (assemblies place each
/// component with a pair of axis placements tied to the product structure).
#[derive(Debug, Default)]
struct Placements {
    owners: BTreeMap<u64, Vec<usize>>,
    world: Vec<Vec<Frame>>,
    placing: BTreeSet<u64>,
    unplaced: bool,
}

/// Representations kept in one frame by plain relationships.
#[derive(Default)]
struct Frames(BTreeMap<u64, u64>);

impl Frames {
    fn find(&self, mut id: u64) -> u64 {
        for _ in 0..self.0.len() + 1 {
            match self.0.get(&id) {
                Some(&up) if up != id => id = up,
                _ => break,
            }
        }
        id
    }

    fn join(&mut self, a: u64, b: u64) {
        let (a, b) = (self.find(a), self.find(b));
        if a != b {
            self.0.insert(a.max(b), a.min(b));
        }
    }
}

impl Placements {
    fn read(records: &BTreeMap<u64, Record>, s: f64) -> Self {
        let mut out = Self::default();
        let mut frames = Frames::default();
        let mut shape_reps = BTreeSet::new();
        // (relationship, first representation, second, transformation)
        let mut transformed = Vec::new();
        let mut reps_of: BTreeMap<u64, Vec<u64>> = BTreeMap::new();
        let mut usage_of: BTreeMap<u64, u64> = BTreeMap::new();
        let mut transformations = BTreeSet::new();

        for (&id, rec) in records {
            let k = rec.simple_kind();
            let r = refs(rec);
            if rec.has("representation_relationship_with_transformation") {
                if let [a, b, t] = r[..] {
                    transformed.push((id, a, b, t));
                    shape_reps.extend([a, b]);
                } else {
                    out.unplaced = true;
                }
            } else if (k.ends_with("representation_relationship")
                || (k.is_empty() && rec.has("representation_relationship")))
                && r.len() >= 2
            {
                frames.join(r[0], r[1]);
                shape_reps.extend([r[0], r[1]]);
            }
            match k {
                "shape_definition_representation" => {
                    if let [pds, rep, ..] = r[..]
                        && let Some(pd) = records.get(&pds).and_then(|b| refs(b).first().copied())
                    {
                        reps_of.entry(pd).or_default().push(rep);
                        shape_reps.insert(rep);
                    }
                }
                "context_dependent_shape_representation" => {
                    if let [rel, pds, ..] = r[..] {
                        usage_of.insert(rel, pds);
                    }
                }
                "item_defined_transformation" => {
                    transformations.insert(id);
                }
                "mapped_item" | "cartesian_transformation_operator_3d" => out.unplaced = true,
                _ => {}
            }
        }

        // A representation's own axis placements place it, not geometry.
        for rep in &shape_reps {
            let items = records.get(rep).map(refs).unwrap_or_default();
            for item in items {
                if let Some(loc) = location(records, item) {
                    out.placing.insert(loc);
                }
            }
        }

        // Each placed component: child frame -> (parent frame, transform).
        let mut up: BTreeMap<u64, Vec<(u64, Frame)>> = BTreeMap::new();
        for &(rel, a, b, t) in &transformed {
            let edge = (|| {
                let usage = refs(records.get(usage_of.get(&rel)?)?).first().copied()?;
                let usage_body = records.get(&usage)?;
                let usage_refs = refs(usage_body);
                let [parent, child, ..] = usage_refs[..] else {
                    return None;
                };
                let frame_of = |pd: u64| -> BTreeSet<u64> {
                    reps_of
                        .get(&pd)
                        .into_iter()
                        .flatten()
                        .map(|&r| frames.find(r))
                        .collect()
                };
                let (children, parents) = (frame_of(child), frame_of(parent));
                let (fa, fb) = (frames.find(a), frames.find(b));
                let t_refs = refs(records.get(&t)?);
                let [item_a, item_b] = t_refs[..] else {
                    return None;
                };
                let (pa, pb) = (
                    placement(records, item_a, s)?,
                    placement(records, item_b, s)?,
                );
                if let Some(loc) = location(records, item_a) {
                    out.placing.insert(loc);
                }
                if let Some(loc) = location(records, item_b) {
                    out.placing.insert(loc);
                }
                if fa != fb && children.contains(&fa) && parents.contains(&fb) {
                    Some((fa, fb, pb.then(&pa.inverse())))
                } else if fa != fb && children.contains(&fb) && parents.contains(&fa) {
                    Some((fb, fa, pa.then(&pb.inverse())))
                } else {
                    None
                }
            })();
            match edge {
                Some((child, parent, moved)) => {
                    up.entry(child).or_default().push((parent, moved));
                    transformations.remove(&t);
                }
                None => out.unplaced = true,
            }
        }
        out.unplaced |= !transformations.is_empty();
        if up.is_empty() {
            return out;
        }

        // Every frame's ways to the root, then which frame each entity is in.
        let every_frame: BTreeSet<u64> = shape_reps.iter().map(|&r| frames.find(r)).collect();
        let mut memo = BTreeMap::new();
        for frame in every_frame {
            let Some(world) = to_root(frame, &up, &mut memo, 0) else {
                out.unplaced = true;
                return out;
            };
            let index = out.world.len();
            out.world.push(world);
            let mut seen = BTreeSet::new();
            let mut stack: Vec<u64> = shape_reps
                .iter()
                .copied()
                .filter(|&r| frames.find(r) == frame)
                .collect();
            while let Some(id) = stack.pop() {
                if !seen.insert(id) {
                    continue;
                }
                out.owners.entry(id).or_default().push(index);
                if let Some(rec) = records.get(&id) {
                    stack.extend(refs(rec));
                }
            }
        }
        out
    }

    /// Every transform taking entity `id` to where the file puts it: one per
    /// placement of its frames, or the identity when it is in the root.
    fn transforms(&self, id: u64) -> Vec<Frame> {
        match self.owners.get(&id) {
            None => vec![Frame::identity()],
            Some(frames) => frames
                .iter()
                .filter_map(|&f| self.world.get(f))
                .flatten()
                .copied()
                .collect(),
        }
    }

    fn place(&self, id: u64, p: Point3<f64>) -> Vec<Point3<f64>> {
        match self.owners.get(&id) {
            None => vec![p],
            Some(frames) => frames
                .iter()
                .filter_map(|&f| self.world.get(f))
                .flatten()
                .map(|w| w.transform_point(p))
                .collect(),
        }
    }
}

fn to_root(
    frame: u64,
    up: &BTreeMap<u64, Vec<(u64, Frame)>>,
    memo: &mut BTreeMap<u64, Vec<Frame>>,
    depth: u32,
) -> Option<Vec<Frame>> {
    if let Some(w) = memo.get(&frame) {
        return Some(w.clone());
    }
    if depth > 64 {
        return None;
    }
    let mut out = Vec::new();
    match up.get(&frame) {
        None => out.push(Frame::identity()),
        Some(parents) => {
            for &(parent, moved) in parents {
                for w in to_root(parent, up, memo, depth + 1)? {
                    out.push(w.then(&moved));
                }
                if out.len() > MAX_PLACEMENTS {
                    return None;
                }
            }
        }
    }
    memo.insert(frame, out.clone());
    Some(out)
}

/// Every 3D point reachable from `id` through references, in file units,
/// and the largest radius of any circle-like entity on the way.
fn reach(records: &BTreeMap<u64, Record>, id: u64) -> (Vec<Point3<f64>>, f64) {
    let mut seen = BTreeSet::new();
    let mut stack = vec![(id, 0u32)];
    let mut points = Vec::new();
    let mut r: f64 = 0.0;
    while let Some((id, depth)) = stack.pop() {
        if depth > 16 || !seen.insert(id) {
            continue;
        }
        let Some(rec) = records.get(&id) else {
            continue;
        };
        match rec.simple_kind() {
            "cartesian_point" => {
                if let Some(p) = point_like(rec) {
                    points.push(p);
                }
            }
            "circle"
            | "ellipse"
            | "cylindrical_surface"
            | "spherical_surface"
            | "conical_surface"
            | "toroidal_surface" => r = r.max(radius(rec)),
            _ => {}
        }
        stack.extend(refs(rec).into_iter().map(|n| (n, depth + 1)));
    }
    (points, r)
}

fn is_shape_rep(rec: &Record) -> bool {
    rec.groups
        .iter()
        .any(|(k, _)| k.ends_with("shape_representation"))
        && !rec
            .groups
            .iter()
            .any(|(k, _)| k.ends_with("representation_context"))
}

fn is_brep_item(rec: &Record) -> bool {
    rec.kind == "manifold_solid_brep"
        || rec.kind == "brep_with_voids"
        || rec.kind == "faceted_brep"
        || rec.kind.ends_with("shell")
}

/// The unit context the geometry is stated in: the context of the shape
/// representation that carries the B-rep records, falling back to the last
/// context in file order. This is the rule the reference readers use to pick
/// units per representation (and this repo's own mapper); an unreferenced
/// context elsewhere in the file does not conflict with it.
fn select_context(records: &BTreeMap<u64, Record>) -> Option<u64> {
    let mut preferred: Option<u64> = None;
    'reps: for rec in records.values() {
        if !is_shape_rep(rec) {
            continue;
        }
        let Some(Param::List(items)) = rec.params.get(1) else {
            continue;
        };
        let Some(Param::Reference(context)) = rec.params.get(2) else {
            continue;
        };
        for item in items {
            let Param::Reference(id) = item else {
                continue;
            };
            if let Some(item_rec) = records.get(id)
                && is_brep_item(item_rec)
            {
                preferred = Some(*context);
                break 'reps;
            }
        }
    }
    let mut last: Option<u64> = None;
    for (&id, rec) in records {
        if rec.has("global_unit_assigned_context") {
            last = Some(id);
        }
    }
    match preferred {
        Some(p)
            if records
                .get(&p)
                .is_some_and(|r| r.has("global_unit_assigned_context")) =>
        {
            Some(p)
        }
        _ => last,
    }
}

fn angle_unit(records: &BTreeMap<u64, Record>) -> f64 {
    let Some(context) = select_context(records) else {
        return 1.0;
    };
    let Some(units) = records
        .get(&context)
        .and_then(|r| r.group_params("global_unit_assigned_context"))
    else {
        return 1.0;
    };
    for id in refs_of(units) {
        let Some(unit) = records.get(&id) else {
            continue;
        };
        if !unit.has("plane_angle_unit") {
            continue;
        }
        if unit.has("conversion_based_unit")
            && let Some(m) = refs(unit).first().and_then(|&m| records.get(&m))
            && let Some(&f) = numbers(m).first()
            && f > 0.0
        {
            return f;
        }
        return 1.0;
    }
    1.0
}

fn resolve_unit(
    records: &BTreeMap<u64, Record>,
    id: u64,
    depth: u32,
) -> Result<(String, f64), String> {
    let rec = records
        .get(&id)
        .ok_or_else(|| format!("entity #{id} is referenced but not defined"))?;
    if depth > 8 {
        return Err(format!("unrecognised length unit in entity #{id}"));
    }
    if rec.has("si_unit") {
        let params = rec.group_params("si_unit").unwrap_or(&[]);
        let prefix = match params.first() {
            Some(Param::Enumeration(e)) => &**e,
            Some(Param::Unset) | None => "",
            _ => return Err(format!("unrecognised length unit in entity #{id}")),
        };
        let name = match params.get(1) {
            Some(Param::Enumeration(e)) => &**e,
            _ => return Err(format!("unrecognised length unit in entity #{id}")),
        };
        if name != "metre" {
            return Err(format!("unrecognised length unit in entity #{id}"));
        }
        let (mm, label) = match prefix {
            "" => (1000.0, "metre"),
            "deci" => (100.0, "decimetre"),
            "centi" => (10.0, "centimetre"),
            "milli" => (1.0, "millimetre"),
            "micro" => (0.001, "micrometre"),
            "kilo" => (1_000_000.0, "kilometre"),
            _ => return Err(format!("unrecognised length unit in entity #{id}")),
        };
        return Ok((label.to_string(), mm));
    }
    if rec.has("conversion_based_unit") {
        let params = rec.group_params("conversion_based_unit").unwrap_or(&[]);
        let name = match params.first() {
            Some(Param::Str(n)) => n.to_lowercase(),
            _ => String::new(),
        };
        let measure_id = refs_of(params)
            .first()
            .copied()
            .ok_or_else(|| format!("unrecognised length unit in entity #{id}"))?;
        let measure = records
            .get(&measure_id)
            .ok_or_else(|| format!("entity #{measure_id} is referenced but not defined"))?;
        let factor = *numbers(measure)
            .first()
            .ok_or_else(|| format!("unrecognised length unit in entity #{id}"))?;
        let base_id = *refs(measure)
            .first()
            .ok_or_else(|| format!("unrecognised length unit in entity #{id}"))?;
        let (_base_name, base_mm) = resolve_unit(records, base_id, depth + 1)?;
        let mm = factor * base_mm;
        if !(mm.is_finite() && mm > 0.0) {
            return Err(format!("unrecognised length unit in entity #{id}"));
        }
        return Ok((name, mm));
    }
    Err(format!("unrecognised length unit in entity #{id}"))
}

/// The length unit of the context the geometry is stated in.
fn length_unit(records: &BTreeMap<u64, Record>) -> Result<f64, String> {
    let Some(context) = select_context(records) else {
        return Err("the file declares no length unit for its geometry".to_string());
    };
    let Some(units) = records
        .get(&context)
        .and_then(|r| r.group_params("global_unit_assigned_context"))
    else {
        return Err("the file declares no length unit for its geometry".to_string());
    };
    for id in refs_of(units) {
        let Some(unit) = records.get(&id) else {
            return Err(format!("entity #{id} is referenced but not defined"));
        };
        if !unit.has("length_unit") {
            continue;
        }
        let (_name, mm) = resolve_unit(records, id, 0)?;
        return Ok(mm);
    }
    Err("the file declares no length unit for its geometry".to_string())
}

/// A surface whose distance can be taken exactly: a plane, cylinder, cone,
/// sphere or torus, in millimetres where the file puts it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Surface {
    /// Through `origin`, square to `normal`.
    Plane {
        /// A point on it.
        origin: Point3<f64>,
        /// Its unit normal.
        normal: Vector3<f64>,
    },
    /// `radius` from the line through `origin` along `axis`.
    Cylinder {
        /// A point on the axis.
        origin: Point3<f64>,
        /// The axis, a unit vector.
        axis: Vector3<f64>,
        /// The radius.
        radius: f64,
    },
    /// `radius` from the axis at `origin`, widening along `axis` at `half_angle`.
    Cone {
        /// The point on the axis where it is `radius` across.
        origin: Point3<f64>,
        /// The axis, a unit vector, pointing the way the cone widens.
        axis: Vector3<f64>,
        /// Its radius at `origin`.
        radius: f64,
        /// The angle between its side and its axis, radians.
        half_angle: f64,
    },
    /// `radius` from `center`.
    Sphere {
        /// The centre.
        center: Point3<f64>,
        /// The radius.
        radius: f64,
    },
    /// A tube `minor` in radius round a circle `major` in radius about `axis`.
    Torus {
        /// The centre.
        origin: Point3<f64>,
        /// The axis, a unit vector.
        axis: Vector3<f64>,
        /// The radius of the circle the tube follows.
        major: f64,
        /// The radius of the tube.
        minor: f64,
    },
}

impl Surface {
    fn read(records: &BTreeMap<u64, Record>, rec: &Record, s: f64, radians: f64) -> Option<Self> {
        let frame = placement(records, *refs(rec).first()?, s)?;
        let origin = Point3::from(frame.t);
        let axis = frame.z_axis();
        let n = numbers(rec);
        Some(match (rec.simple_kind(), n.as_slice()) {
            ("plane", _) => Surface::Plane {
                origin,
                normal: axis,
            },
            ("cylindrical_surface", [r, ..]) => Surface::Cylinder {
                origin,
                axis,
                radius: r * s,
            },
            ("conical_surface", [r, angle, ..]) => Surface::Cone {
                origin,
                axis,
                radius: r * s,
                half_angle: angle * radians,
            },
            ("spherical_surface", [r, ..]) => Surface::Sphere {
                center: origin,
                radius: r * s,
            },
            ("toroidal_surface", [major, minor, ..]) => Surface::Torus {
                origin,
                axis,
                major: major * s,
                minor: minor * s,
            },
            _ => return None,
        })
    }

    fn moved(self, w: &Frame) -> Self {
        let p = |v: Point3<f64>| w.transform_point(v);
        let d = |v: Vector3<f64>| normalize(w.m * v).unwrap_or(v);
        match self {
            Surface::Plane { origin, normal } => Surface::Plane {
                origin: p(origin),
                normal: d(normal),
            },
            Surface::Cylinder {
                origin,
                axis,
                radius,
            } => Surface::Cylinder {
                origin: p(origin),
                axis: d(axis),
                radius,
            },
            Surface::Cone {
                origin,
                axis,
                radius,
                half_angle,
            } => Surface::Cone {
                origin: p(origin),
                axis: d(axis),
                radius,
                half_angle,
            },
            Surface::Sphere { center, radius } => Surface::Sphere {
                center: p(center),
                radius,
            },
            Surface::Torus {
                origin,
                axis,
                major,
                minor,
            } => Surface::Torus {
                origin: p(origin),
                axis: d(axis),
                major,
                minor,
            },
        }
    }

    /// The apex of a cone, which a face can reach with no point in the file
    /// to mark it.
    fn apex(&self) -> Option<Point3<f64>> {
        match *self {
            Surface::Cone {
                origin,
                axis,
                radius,
                half_angle,
            } if half_angle.tan().abs() > 1e-12 => Some(Point3::from(
                origin.coords - radius / half_angle.tan() * axis,
            )),
            _ => None,
        }
    }

    /// How far `q` is from the surface, taken whole.
    pub fn distance(&self, q: Point3<f64>) -> f64 {
        let meridian = |origin: Point3<f64>, axis: Vector3<f64>| {
            let d = q - origin;
            let z = d.dot(&axis);
            (z, (d - z * axis).norm())
        };
        match *self {
            Surface::Plane { origin, normal } => (q - origin).dot(&normal).abs(),
            Surface::Cylinder {
                origin,
                axis,
                radius,
            } => (meridian(origin, axis).1 - radius).abs(),
            Surface::Cone {
                origin,
                axis,
                radius,
                half_angle,
            } => {
                let (z, r) = meridian(origin, axis);
                let (sin, cos) = half_angle.sin_cos();
                ((r - radius) * cos - z * sin)
                    .abs()
                    .min(((r + radius) * cos + z * sin).abs())
            }
            Surface::Sphere { center, radius } => ((q - center).norm() - radius).abs(),
            Surface::Torus {
                origin,
                axis,
                major,
                minor,
            } => {
                let (z, r) = meridian(origin, axis);
                ((r - major).hypot(z) - minor).abs()
            }
        }
    }
}

/// A face of the file, once for each place the assembly puts it.
#[derive(Debug, Clone)]
pub struct FileFace {
    /// Its entity in the file.
    pub entity: u64,
    /// A box it cannot leave, in millimetres; `None` when its surface is one
    /// this cannot bound.
    pub bounds: Option<(Point3<f64>, Point3<f64>)>,
    /// The surface it lies on, when distance to it is exact.
    pub surface: Option<Surface>,
}

/// What the file says, independently of any kernel.
#[derive(Debug, Clone)]
pub struct StepFacts {
    /// Every point a `VERTEX_POINT` names, in millimetres and placed.
    pub vertices: Vec<Point3<f64>>,
    /// A box the geometry cannot leave, in millimetres.
    pub extent: Option<(Point3<f64>, Point3<f64>)>,
    /// `ADVANCED_FACE` and `FACE_SURFACE` entities.
    pub faces: u64,
    /// Whether some geometry is placed in a way this cannot follow.
    pub unplaced: bool,
    /// Every face, once for each place the assembly puts it.
    pub file_faces: Vec<FileFace>,
}

/// What a kernel makes of a STEP file: triangles in millimetres, grouped by
/// the B-rep face they came from.
#[derive(Debug, Clone, Default)]
pub struct KernelMesh {
    /// Corner positions, in millimetres.
    pub vertices: Vec<Point3<f64>>,
    /// Three per triangle, the triangles in face order.
    pub indices: Vec<usize>,
    /// How many triangles each face gave, in the kernel's order of faces.
    pub face_triangles: Vec<usize>,
}

/// Whether the mesh was checked against the file's own geometry.
#[derive(Debug, Clone, PartialEq)]
pub enum FileCheck {
    /// Both geometric checks ran and passed.
    Passed,
    /// They could not run, and why.
    Skipped(&'static str),
}

/// A mesh that does not match the file it came from.
#[derive(Debug, Clone, PartialEq)]
pub enum Problem {
    /// Fewer faces came out of the kernel than the file defines.
    DroppedFaces {
        /// Faces the file defines.
        in_file: u64,
        /// Faces the kernel gave.
        meshed: u64,
    },
    /// A face came back without a single triangle.
    EmptyFace {
        /// The face, in the kernel's order.
        face: usize,
    },
    /// The faces' triangle counts do not add up to the triangles given.
    Miscounted {
        /// The sum of the faces' counts.
        counted: usize,
        /// Triangles in the mesh.
        triangles: usize,
    },
    /// The mesh extends beyond anything the file describes.
    OutsideFile {
        /// Which axis and side.
        axis: &'static str,
        /// How far, in millimetres.
        by: f64,
    },
    /// The mesh falls short of the file's own vertices.
    ShortOfVertices {
        /// Which axis and side.
        axis: &'static str,
        /// How far, in millimetres.
        by: f64,
    },
    /// A face's triangles lie off every surface the file defines there.
    OffSurface {
        /// The face, in the kernel's order.
        face: usize,
        /// How far off, at worst, in millimetres.
        by: f64,
    },
    /// A face of the file, on a surface measured exactly, has none of the
    /// mesh on it.
    Uncovered {
        /// The face's entity in the file.
        entity: u64,
    },
}

impl fmt::Display for Problem {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Problem::DroppedFaces { in_file, meshed } => write!(
                f,
                "the file defines {in_file} face(s) but only {meshed} arrived"
            ),
            Problem::EmptyFace { face } => write!(f, "face {face} came back with no triangles"),
            Problem::Miscounted { counted, triangles } => write!(
                f,
                "the faces account for {counted} triangles but the mesh has {triangles}"
            ),
            Problem::OutsideFile { axis, by } => {
                write!(
                    f,
                    "the mesh reaches {by:.3} mm outside the file's geometry on {axis}"
                )
            }
            Problem::ShortOfVertices { axis, by } => {
                write!(
                    f,
                    "the mesh stops {by:.3} mm short of the file's vertices on {axis}"
                )
            }
            Problem::OffSurface { face, by } => {
                write!(
                    f,
                    "face {face} lies {by:.3} mm off every file face it could be"
                )
            }
            Problem::Uncovered { entity } => {
                write!(f, "nothing of the mesh lies on the file's face #{entity}")
            }
        }
    }
}

/// How far `inner` sticks out of `outer`, at worst, and where.
fn worst_excess(
    inner: (Point3<f64>, Point3<f64>),
    outer: (Point3<f64>, Point3<f64>),
) -> Option<(&'static str, f64)> {
    let candidates = [
        ("-X", outer.0.x - inner.0.x),
        ("-Y", outer.0.y - inner.0.y),
        ("-Z", outer.0.z - inner.0.z),
        ("+X", inner.1.x - outer.1.x),
        ("+Y", inner.1.y - outer.1.y),
        ("+Z", inner.1.z - outer.1.z),
    ];
    candidates
        .into_iter()
        .filter(|(_, by)| *by > 0.0)
        .max_by(|a, b| a.1.total_cmp(&b.1))
}

fn read_facts(text: &str) -> Result<StepFacts, String> {
    let records = collect(text)?;
    let s = length_unit(&records)?;
    let radians = angle_unit(&records);
    let placements = Placements::read(&records, s);

    let mut points: BTreeMap<u64, Vec<Point3<f64>>> = BTreeMap::new();
    let mut max_radius: f64 = 0.0;
    let mut sweep: f64 = 0.0;
    let mut revolved: Vec<(Point3<f64>, f64)> = Vec::new();
    let mut apexes: Vec<Point3<f64>> = Vec::new();
    let mut faces = 0u64;
    for (&id, rec) in &records {
        match rec.simple_kind() {
            "cartesian_point" => {
                if !placements.placing.contains(&id)
                    && let Some(p) = point_like(rec)
                {
                    let placed = placements.place(id, Point3::from(p.coords * s));
                    points.insert(id, placed);
                }
            }
            "advanced_face" | "face_surface" => faces += 1,
            "circle"
            | "cylindrical_surface"
            | "spherical_surface"
            | "toroidal_surface"
            | "ellipse" => {
                max_radius = max_radius.max(radius(rec) * s);
            }
            "conical_surface" => {
                max_radius = max_radius.max(radius(rec) * s);
                let n = numbers(rec);
                if let (Some(&at), [r, angle, ..]) = (refs(rec).first(), n.as_slice())
                    && let Some(frame) = placement(&records, at, s)
                {
                    let t = (angle * radians).tan();
                    if t.abs() > 1e-12 {
                        let apex = Point3::from(frame.t - (r * s / t) * frame.z_axis());
                        apexes.extend(placements.place(id, apex));
                    }
                }
            }
            "surface_of_revolution" => {
                let r = refs(rec);
                if let (Some(curve), Some(axis)) = (r.first().copied(), r.get(1).copied()) {
                    let centre = records
                        .get(&axis)
                        .and_then(|ar| refs(ar).first().copied())
                        .and_then(|c| {
                            let axis_point = point_like(records.get(&c)?)?;
                            Some((c, axis_point))
                        });
                    if let Some((c, a)) = centre {
                        let a = Point3::from(a.coords * s);
                        let (profile, curve_radius) = reach(&records, curve);
                        let far = profile
                            .iter()
                            .map(|p| (Point3::from(p.coords * s) - a).norm())
                            .fold(0.0, f64::max);
                        for placed in placements.place(c, a) {
                            revolved.push((placed, far + curve_radius * s));
                        }
                    }
                }
            }
            "surface_of_linear_extrusion" => {
                if let Some(v) = refs(rec).get(1).copied()
                    && let Some(vr) = records.get(&v)
                {
                    sweep = sweep.max(numbers(vr).last().map_or(0.0, |m| m.abs()) * s);
                }
            }
            _ => {}
        }
    }

    let extent = bounds(points.values().flatten().chain(&apexes)).map(|(lo, hi)| {
        let grow = max_radius + sweep;
        let (lo, hi) = (
            Point3::new(lo.x - grow, lo.y - grow, lo.z - grow),
            Point3::new(hi.x + grow, hi.y + grow, hi.z + grow),
        );
        revolved.iter().fold((lo, hi), |(lo, hi), (a, r)| {
            (
                Point3::new(lo.x.min(a.x - r), lo.y.min(a.y - r), lo.z.min(a.z - r)),
                Point3::new(hi.x.max(a.x + r), hi.y.max(a.y + r), hi.z.max(a.z + r)),
            )
        })
    });

    let mut file_faces = Vec::new();
    for (&id, rec) in &records {
        if matches!(rec.simple_kind(), "advanced_face" | "face_surface") {
            file_faces.extend(file_face(&records, id, rec, s, radians, &placements));
        }
    }

    let mut vertices = Vec::new();
    for rec in records.values() {
        if rec.simple_kind() == "vertex_point"
            && let Some(&id) = refs(rec).first()
            && let Some(p) = points.get(&id)
        {
            vertices.extend(p.iter().copied());
        }
    }

    Ok(StepFacts {
        vertices,
        extent,
        faces,
        unplaced: placements.unplaced,
        file_faces,
    })
}

/// Read the facts out of a STEP file's text.
pub fn facts(text: &str) -> Result<StepFacts, String> {
    read_facts(text)
}

/// The face `id`, once for each place the file puts it. A face lies inside
/// the box around everything it refers to, grown by the largest radius among
/// them and reaching a cone's apex; a surface that is not bounded by its
/// points leaves the face without a box.
fn file_face(
    records: &BTreeMap<u64, Record>,
    id: u64,
    rec: &Record,
    s: f64,
    radians: f64,
    placements: &Placements,
) -> Vec<FileFace> {
    let Some(surface_id) = refs(rec).last().copied() else {
        return Vec::new();
    };
    let Some(surface_rec) = records.get(&surface_id) else {
        return Vec::new();
    };
    let surface = Surface::read(records, surface_rec, s, radians);
    let bounded = surface.is_some() || surface_rec.has_containing("b_spline_surface");
    let local = if bounded {
        let (pts, radius) = reach(records, id);
        let mut pts: Vec<Point3<f64>> = pts
            .into_iter()
            .map(|p| Point3::from(p.coords * s))
            .collect();
        if let Some(apex) = surface.and_then(|f| f.apex()) {
            pts.push(apex);
        }
        bounds(&pts).map(|(lo, hi)| {
            let grow = radius * s;
            (
                Point3::new(lo.x - grow, lo.y - grow, lo.z - grow),
                Point3::new(hi.x + grow, hi.y + grow, hi.z + grow),
            )
        })
    } else {
        None
    };
    placements
        .transforms(id)
        .iter()
        .map(|w| FileFace {
            entity: id,
            bounds: local.map(|(lo, hi)| {
                let corner = |i: u8| {
                    Point3::new(
                        if i & 1 == 0 { lo.x } else { hi.x },
                        if i & 2 == 0 { lo.y } else { hi.y },
                        if i & 4 == 0 { lo.z } else { hi.z },
                    )
                };
                let placed: Vec<Point3<f64>> =
                    (0..8).map(|i| w.transform_point(corner(i))).collect();
                bounds(&placed).unwrap_or((lo, hi))
            }),
            surface: surface.map(|f| f.moved(w)),
        })
        .collect()
}

/// Where a kernel's face lies among the file's.
struct OnSurface {
    /// Every face of the file it fits: in its box, and within `near` of its surface.
    fits: Vec<usize>,
    /// How far it lies off every face it could be, if it fits none.
    off: Option<f64>,
}

fn on_surface(
    file: &[FileFace],
    vertices: &[Point3<f64>],
    corners: &[usize],
    near: f64,
) -> OnSurface {
    let nowhere = |off| OnSurface {
        fits: Vec::new(),
        off,
    };
    let nan = Point3::new(f64::NAN, f64::NAN, f64::NAN);
    let mut points = Vec::with_capacity(corners.len() / 3 * 4);
    for t in corners.chunks_exact(3) {
        let a = vertices.get(t[0]).copied().unwrap_or(nan);
        let b = vertices.get(t[1]).copied().unwrap_or(nan);
        let c = vertices.get(t[2]).copied().unwrap_or(nan);
        let centre = Point3::from((a.coords + b.coords + c.coords) / 3.0);
        points.extend([a, b, c, centre]);
    }
    let Some(held) = bounds(&points) else {
        return nowhere(None);
    };
    let holds = |f: &FileFace| {
        f.bounds.is_none_or(|(lo, hi)| {
            worst_excess(
                held,
                (
                    Point3::new(lo.x - near, lo.y - near, lo.z - near),
                    Point3::new(hi.x + near, hi.y + near, hi.z + near),
                ),
            )
            .is_none()
        })
    };
    let could_be: Vec<(usize, &FileFace)> =
        file.iter().enumerate().filter(|(_, f)| holds(f)).collect();
    if could_be.is_empty() {
        return nowhere(
            file.iter()
                .filter_map(|f| f.bounds)
                .filter_map(|(lo, hi)| worst_excess(held, (lo, hi)).map(|(_, by)| by))
                .min_by(f64::total_cmp),
        );
    }
    let unmeasured = could_be.iter().any(|(_, f)| f.surface.is_none());
    let triangles = points.len() / 4;
    let step = (triangles / 64).max(1);
    let sample = |s: &Surface| {
        points
            .chunks(4)
            .step_by(step)
            .flatten()
            .map(|p| s.distance(*p))
            .fold(0.0, f64::max)
    };
    let mut ranked: Vec<(f64, usize, Surface)> = could_be
        .iter()
        .filter_map(|&(i, f)| f.surface.map(|s| (sample(&s), i, s)))
        .collect();
    ranked.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut fits = Vec::new();
    let mut nearest = f64::INFINITY;
    for (_, i, s) in ranked {
        let worst = points.iter().map(|p| s.distance(*p)).fold(0.0, f64::max);
        if worst <= near {
            fits.push(i);
        }
        nearest = nearest.min(worst);
    }
    let off = (fits.is_empty() && !unmeasured).then_some(nearest);
    OnSurface { fits, off }
}

/// Hold `mesh`, tessellated to within `tolerance` millimetres, up against
/// what the file says.
pub fn check(facts: &StepFacts, mesh: &KernelMesh, tolerance: f64) -> Result<FileCheck, Problem> {
    let meshed = mesh.face_triangles.len() as u64;
    if meshed < facts.faces {
        return Err(Problem::DroppedFaces {
            in_file: facts.faces,
            meshed,
        });
    }
    if let Some(face) = mesh.face_triangles.iter().position(|&n| n == 0) {
        return Err(Problem::EmptyFace { face });
    }
    let counted: usize = mesh.face_triangles.iter().sum();
    if counted * 3 != mesh.indices.len() {
        return Err(Problem::Miscounted {
            counted,
            triangles: mesh.indices.len() / 3,
        });
    }

    if facts.unplaced {
        return Ok(FileCheck::Skipped(
            "geometry is placed by transforms this cannot follow, so the file's raw coordinates bound nothing",
        ));
    }
    let used: Vec<Point3<f64>> = mesh
        .indices
        .iter()
        .filter_map(|&i| mesh.vertices.get(i).copied())
        .collect();
    let (Some(extent), Some(on_part), Some(got)) =
        (facts.extent, bounds(&facts.vertices), bounds(&used))
    else {
        return Ok(FileCheck::Skipped(
            "the file has no vertices to check against",
        ));
    };

    let size = (extent.1.x - extent.0.x)
        .max(extent.1.y - extent.0.y)
        .max(extent.1.z - extent.0.z)
        .max(1.0);
    let slack = tolerance + size * 1e-9;

    let (lo, hi) = (
        Point3::new(extent.0.x - slack, extent.0.y - slack, extent.0.z - slack),
        Point3::new(extent.1.x + slack, extent.1.y + slack, extent.1.z + slack),
    );
    if let Some((axis, by)) = worst_excess(got, (lo, hi)) {
        return Err(Problem::OutsideFile { axis, by });
    }

    let (lo, hi) = (
        Point3::new(got.0.x - slack, got.0.y - slack, got.0.z - slack),
        Point3::new(got.1.x + slack, got.1.y + slack, got.1.z + slack),
    );
    if let Some((axis, by)) = worst_excess(on_part, (lo, hi)) {
        return Err(Problem::ShortOfVertices { axis, by });
    }

    let near = SLACK * tolerance + size * 1e-9;
    let mut covered = vec![false; facts.file_faces.len()];
    let mut first = 0usize;
    for (face, &n) in mesh.face_triangles.iter().enumerate() {
        let corners = mesh
            .indices
            .get(first * 3..first * 3 + n * 3)
            .unwrap_or_default();
        first += n;
        let on = on_surface(&facts.file_faces, &mesh.vertices, corners, near);
        for i in on.fits {
            if let Some(c) = covered.get_mut(i) {
                *c = true;
            }
        }
        if let Some(by) = on.off {
            return Err(Problem::OffSurface { face, by });
        }
    }
    if let Some(f) = facts
        .file_faces
        .iter()
        .zip(&covered)
        .find(|(f, covered)| f.surface.is_some() && !**covered)
    {
        return Err(Problem::Uncovered { entity: f.0.entity });
    }
    Ok(FileCheck::Passed)
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used)]
mod tests {
    use super::*;

    /// One 10 mm square face, its four corners the file's vertices.
    const SQUARE: &str = "ISO-10303-21;
HEADER; FILE_SCHEMA (('AUTOMOTIVE_DESIGN'));
ENDSEC;
DATA;
#1=CARTESIAN_POINT('',(0.,0.,0.));
#2=CARTESIAN_POINT('',(10.,0.,0.));
#3=CARTESIAN_POINT('',(10.,10.,0.));
#4=CARTESIAN_POINT('',(0.,10.,0.));
#11=VERTEX_POINT('',#1);
#12=VERTEX_POINT('',#2);
#13=VERTEX_POINT('',#3);
#14=VERTEX_POINT('',#4);
#20=ADVANCED_FACE('',(#21),#22,.T.);
#900=( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#901)) REPRESENTATION_CONTEXT('','3D') );
#901=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );
ENDSEC;
END-ISO-10303-21;
";

    fn square(scale: f64) -> KernelMesh {
        KernelMesh {
            vertices: [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)]
                .iter()
                .map(|&(x, y)| Point3::new(x * scale, y * scale, 0.0))
                .collect(),
            indices: vec![0, 1, 2, 0, 2, 3],
            face_triangles: vec![2],
        }
    }

    /// A context nobody references does not conflict with the context the
    /// geometry's shape representation carries: the reader rule picks the
    /// shape representation's context (here inch) over the orphan (mm).
    #[test]
    fn an_unused_unit_context_does_not_conflict_with_the_geometry_context() {
        let text = "ISO-10303-21;\nHEADER; FILE_SCHEMA (('AUTOMOTIVE_DESIGN'));\nENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#2=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(25.4),#1);\n\
#3=( LENGTH_UNIT() NAMED_UNIT(*) CONVERSION_BASED_UNIT('INCH',#2) );\n\
#10=( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#1)) REPRESENTATION_CONTEXT('','3D') );\n\
#11=( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#3)) REPRESENTATION_CONTEXT('','3D') );\n\
#20=SHAPE_REPRESENTATION('',(#21),#11);\n\
#21=MANIFOLD_SOLID_BREP('',#22);\n\
#22=CLOSED_SHELL('',(#21));\n\
#30=CARTESIAN_POINT('',(1.,0.,0.));\n\
#31=VERTEX_POINT('',#30);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let facts = facts(text).unwrap();
        assert_eq!(facts.vertices.len(), 1);
        assert!(
            (facts.vertices[0].x - 25.4).abs() < 1e-12,
            "expected the inch context: {:?}",
            facts.vertices[0]
        );
    }

    #[test]
    fn the_right_mesh_passes() {
        let facts = facts(SQUARE).unwrap();
        assert_eq!(check(&facts, &square(1.0), 0.01), Ok(FileCheck::Passed));
    }

    #[test]
    fn a_mesh_at_the_wrong_scale_is_refused_either_way() {
        let facts = facts(SQUARE).unwrap();
        assert!(matches!(
            check(&facts, &square(25.4), 0.01),
            Err(Problem::OutsideFile { .. })
        ));
        assert!(matches!(
            check(&facts, &square(1.0 / 25.4), 0.01),
            Err(Problem::ShortOfVertices { .. })
        ));
    }

    #[test]
    fn missing_and_empty_faces_are_refused() {
        let facts = facts(SQUARE).unwrap();
        let none = KernelMesh::default();
        assert_eq!(
            check(&facts, &none, 0.01),
            Err(Problem::DroppedFaces {
                in_file: 1,
                meshed: 0
            })
        );
        let mut empty = square(1.0);
        empty.face_triangles = vec![2, 0];
        assert_eq!(
            check(&facts, &empty, 0.01),
            Err(Problem::EmptyFace { face: 1 })
        );
        let mut miscounted = square(1.0);
        miscounted.face_triangles = vec![1];
        assert!(matches!(
            check(&facts, &miscounted, 0.01),
            Err(Problem::Miscounted { .. })
        ));
    }

    /// The generated cylinder: 20 mm across and 30 tall, its base on the
    /// origin, its side bounded only by its two circles.
    const CYLINDER: &str = "ISO-10303-21;
HEADER; FILE_SCHEMA (('AUTOMOTIVE_DESIGN'));
ENDSEC;
DATA;
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );
#2=( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) );
#3=( NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT() );
#4=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-7),#1,'distance_accuracy_value','confusion accuracy');
#5=( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#4)) GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2,#3)) REPRESENTATION_CONTEXT('','3D') );
#6=APPLICATION_CONTEXT('automotive design');
#7=APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,#6);
#8=PRODUCT_CONTEXT('',#6,'mechanical');
#9=PRODUCT_DEFINITION_CONTEXT('part definition',#6,'design');
#10=PRODUCT('cylinder','cylinder','',(#8));
#11=PRODUCT_DEFINITION_FORMATION('','',#10);
#12=PRODUCT_DEFINITION('design','',#11,#9);
#13=PRODUCT_DEFINITION_SHAPE('','',#12);
#14=CARTESIAN_POINT('',(0.0,0.0,0.0));
#15=DIRECTION('',(0.0,0.0,1.0));
#16=DIRECTION('',(1.0,0.0,0.0));
#17=AXIS2_PLACEMENT_3D('',#14,#15,#16);
#18=CARTESIAN_POINT('',(0.0,0.0,0.0));
#19=DIRECTION('',(0.0,0.0,1.0));
#20=DIRECTION('',(1.0,0.0,0.0));
#21=AXIS2_PLACEMENT_3D('',#18,#19,#20);
#22=CIRCLE('',#21,10.0);
#23=CARTESIAN_POINT('',(10.0,0.0,0.0));
#24=VERTEX_POINT('',#23);
#25=EDGE_CURVE('',#24,#24,#22,.T.);
#26=CARTESIAN_POINT('',(0.0,0.0,30.0));
#27=DIRECTION('',(0.0,0.0,1.0));
#28=DIRECTION('',(1.0,0.0,0.0));
#29=AXIS2_PLACEMENT_3D('',#26,#27,#28);
#30=CIRCLE('',#29,10.0);
#31=CARTESIAN_POINT('',(10.0,0.0,30.0));
#32=VERTEX_POINT('',#31);
#33=EDGE_CURVE('',#32,#32,#30,.T.);
#34=CARTESIAN_POINT('',(0.0,0.0,0.0));
#35=DIRECTION('',(0.0,0.0,1.0));
#36=DIRECTION('',(1.0,0.0,0.0));
#37=AXIS2_PLACEMENT_3D('',#34,#35,#36);
#38=PLANE('',#37);
#39=ORIENTED_EDGE('',*,*,#25,.F.);
#40=EDGE_LOOP('',(#39));
#41=FACE_OUTER_BOUND('',#40,.T.);
#42=ADVANCED_FACE('',(#41),#38,.F.);
#43=CARTESIAN_POINT('',(0.0,0.0,0.0));
#44=DIRECTION('',(0.0,0.0,1.0));
#45=DIRECTION('',(1.0,0.0,0.0));
#46=AXIS2_PLACEMENT_3D('',#43,#44,#45);
#47=CYLINDRICAL_SURFACE('',#46,10.0);
#48=ORIENTED_EDGE('',*,*,#25,.T.);
#49=EDGE_LOOP('',(#48));
#50=ORIENTED_EDGE('',*,*,#33,.F.);
#51=EDGE_LOOP('',(#50));
#52=FACE_OUTER_BOUND('',#49,.T.);
#53=FACE_BOUND('',#51,.T.);
#54=ADVANCED_FACE('',(#52,#53),#47,.T.);
#55=CARTESIAN_POINT('',(0.0,0.0,30.0));
#56=DIRECTION('',(0.0,0.0,1.0));
#57=DIRECTION('',(1.0,0.0,0.0));
#58=AXIS2_PLACEMENT_3D('',#55,#56,#57);
#59=PLANE('',#58);
#60=ORIENTED_EDGE('',*,*,#33,.T.);
#61=EDGE_LOOP('',(#60));
#62=FACE_OUTER_BOUND('',#61,.T.);
#63=ADVANCED_FACE('',(#62),#59,.T.);
#64=CLOSED_SHELL('',(#42,#54,#63));
#65=MANIFOLD_SOLID_BREP('',#64);
#66=ADVANCED_BREP_SHAPE_REPRESENTATION('',(#17,#65),#5);
#67=SHAPE_DEFINITION_REPRESENTATION(#13,#66);
ENDSEC;
END-ISO-10303-21;
";

    /// The cylinder as a kernel might mesh it: a fan on each end, a strip
    /// round the side, 64 steps round. `side` is the side's radius and `top`
    /// the height of the top face, so either can be put where the file has
    /// no surface.
    fn cylinder(side: f64, top: f64) -> KernelMesh {
        let ring = |r: f64, z: f64| {
            (0..64).map(move |k| {
                let t = std::f64::consts::TAU * k as f64 / 64.0;
                Point3::new(r * t.cos(), r * t.sin(), z)
            })
        };
        let mut m = KernelMesh::default();
        {
            let c = m.vertices.len();
            m.vertices.push(Point3::new(0.0, 0.0, 0.0));
            m.vertices.extend(ring(10.0, 0.0));
            for k in 0..64 {
                let (a, b) = (c + 1 + k, c + 1 + (k + 1) % 64);
                m.indices.extend([c, b, a]);
            }
            m.face_triangles.push(64);
        }
        let base = m.vertices.len();
        m.vertices.extend(ring(side, 0.0));
        m.vertices.extend(ring(side, 30.0));
        for k in 0..64 {
            let (a, b) = (base + k, base + (k + 1) % 64);
            m.indices.extend([a, b, b + 64, a, b + 64, a + 64]);
        }
        m.face_triangles.push(128);
        {
            let c = m.vertices.len();
            m.vertices.push(Point3::new(0.0, 0.0, top));
            m.vertices.extend(ring(10.0, top));
            for k in 0..64 {
                let (a, b) = (c + 1 + k, c + 1 + (k + 1) % 64);
                m.indices.extend([c, a, b]);
            }
            m.face_triangles.push(64);
        }
        m
    }

    #[test]
    fn a_mesh_on_the_file_s_surfaces_passes() {
        let facts = facts(CYLINDER).unwrap();
        assert_eq!(
            check(&facts, &cylinder(10.0, 30.0), 0.05),
            Ok(FileCheck::Passed)
        );
    }

    #[test]
    fn a_face_off_its_surface_inside_the_part_is_refused() {
        let facts = facts(CYLINDER).unwrap();
        let sunk = check(&facts, &cylinder(9.0, 30.0), 0.05);
        assert!(
            matches!(sunk, Err(Problem::OffSurface { face: 1, by }) if (by - 1.0).abs() < 0.01),
            "{sunk:?}"
        );
        let lifted = check(&facts, &cylinder(10.0, 31.0), 0.05);
        assert!(
            matches!(lifted, Err(Problem::OffSurface { face: 2, .. })),
            "{lifted:?}"
        );
    }

    #[test]
    fn a_face_lost_into_another_s_surface_is_refused() {
        let facts = facts(CYLINDER).unwrap();
        let mut flat = cylinder(10.0, 30.0);
        for v in &mut flat.vertices[65 + 64..65 + 128] {
            *v = Point3::new(v.x / 2.0, v.y / 2.0, 0.0);
        }
        let got = check(&facts, &flat, 0.05);
        assert!(matches!(got, Err(Problem::Uncovered { .. })), "{got:?}");
    }

    #[test]
    fn excess_names_the_worst_side() {
        let outer = (Point3::new(0.0, 0.0, 0.0), Point3::new(2.0, 2.0, 2.0));
        let inner = (Point3::new(-1.0, 0.0, 0.0), Point3::new(1.0, 3.5, 1.0));
        assert_eq!(worst_excess(inner, outer), Some(("+Y", 1.5)));
        let inside = (Point3::new(0.5, 0.5, 0.5), Point3::new(1.5, 1.5, 1.5));
        assert_eq!(worst_excess(inside, outer), None);
    }
}
