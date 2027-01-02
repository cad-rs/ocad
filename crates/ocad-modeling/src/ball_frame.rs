//! Turning a solid that a turn does not change, for its frame to suit the
//! other operand.
//!
//! A ball turned about its centre is the same solid. Its poles and its seam
//! are only where its parameters meet, and a section that passes one of them
//! by a hair is hard for no reason of its geometry. A solid of revolution
//! turned about its axis is the same one too, and two that share a free-form
//! carrier share its parameters only once they start at one meridian.

use nalgebra::{Point3, Rotation3, Unit, Vector3};
use ocad_brep::{Body, Curve3, RevolutionSurface, Surface};
use ocad_geom::{Cylinder, Sphere};
use ocad_math::{Rigid3, deterministic};
use ocad_topo::{FaceId, SolidId};

/// The clearance, against the radius, a pole has to have to be left alone.
const CLEAR: f64 = 0.05;

/// How far two axes may part, as a sine or against the size of the body, and
/// be one.
const ALIGNED: f64 = 1.0e-9;

/// How many directions are tried for the pole.
const TRIED: usize = 96;

/// `body` turned about its own centre when it is one whole ball with a pole
/// close to a face of `other`; `None` when it may stay as it is.
pub(crate) fn turned_clear_of(body: &Body, other: &Body) -> Option<Body> {
    let ball = whole_ball(body)?;
    let carriers: Vec<&Surface> = (0..other.topo().len_faces() as u32)
        .filter_map(|face| other.face(FaceId(face)).ok())
        .map(|face| &face.surface)
        .collect();
    let same = |s: &Sphere| {
        (s.center() - ball.center()).norm() <= CLEAR * ball.radius()
            && (s.radius() - ball.radius()).abs() <= CLEAR * ball.radius()
    };
    if carriers
        .iter()
        .any(|carrier| matches!(carrier, Surface::Sphere(s) if same(s)))
    {
        // Balls that share a carrier have to share its frame too.
        return None;
    }
    let clearance = |direction: Vector3<f64>| -> f64 {
        let reach = direction * ball.radius();
        [ball.center() + reach, ball.center() - reach]
            .iter()
            .flat_map(|p| carriers.iter().filter_map(|carrier| distance(carrier, *p)))
            .fold(f64::INFINITY, f64::min)
    };
    if clearance(ball.z_dir()) >= CLEAR * ball.radius() {
        return None;
    }
    let mut best = (0.0, ball.z_dir());
    for k in 0..TRIED {
        /// The turn between neighbours of a golden spiral, radians.
        const GOLDEN: f64 = 2.399_963_229_728_653;
        let height = (k as f64 + 0.5) / TRIED as f64;
        let around = (1.0 - height * height).sqrt();
        let turn = GOLDEN * k as f64;
        let direction = Vector3::new(
            around * deterministic::cos(turn),
            around * deterministic::sin(turn),
            height,
        );
        let clear = clearance(direction);
        if clear > best.0 {
            best = (clear, direction);
        }
    }
    let axis = Unit::try_new(ball.z_dir().cross(&best.1), 1.0e-9)?;
    let angle = deterministic::atan2(
        ball.z_dir().cross(&best.1).norm(),
        ball.z_dir().dot(&best.1),
    );
    let turn = Rotation3::from_axis_angle(&axis, angle);
    let center = ball.center().coords;
    let motion = Rigid3::new(turn.into_inner(), center - turn * center);
    Some(ocad_build::transformed_body(body, &motion))
}

/// `body` turned about its own axis to start at the meridian a free-form
/// revolution of `other` about the same axis starts at; `None` when no turn is
/// due or a turn would change the body.
pub(crate) fn turned_to_meridian_of(body: &Body, other: &Body) -> Option<Body> {
    let turned = |of: &Body| -> Vec<RevolutionSurface> {
        (0..of.topo().len_faces() as u32)
            .filter_map(|face| match &of.face(FaceId(face)).ok()?.surface {
                Surface::Revolution(s) => Some(s.clone()),
                _ => None,
            })
            .collect()
    };
    let (own, theirs) = (turned(body), turned(other));
    let axis = own.first()?;
    let (origin, dir) = (axis.origin, axis.dir);
    let reach = ocad_topoalgo::body_bounds(body).map(|b| (b.max - b.min).norm())?;
    let model = theirs.iter().find(|s| {
        let across = s.origin - origin;
        s.dir.cross(&dir).norm() <= ALIGNED && across.cross(&dir).norm() <= ALIGNED * reach.max(1.0)
    })?;
    let outward = |s: &RevolutionSurface| -> Option<Vector3<f64>> {
        let (lo, hi) = s.basis.domain();
        let d = s.basis.point(0.5 * (lo + hi)).ok()? - origin;
        (d - dir * d.dot(&dir)).try_normalize(ALIGNED * reach)
    };
    let (from, to) = (outward(axis)?, outward(model)?);
    let angle = deterministic::atan2(from.cross(&to).dot(&dir), from.dot(&to));
    if angle.abs() <= ALIGNED || !goes_all_round(body, origin, dir, reach) {
        return None;
    }
    let turn = Rotation3::from_axis_angle(&Unit::try_new(dir, 0.0)?, angle);
    let motion = Rigid3::new(turn.into_inner(), origin.coords - turn * origin.coords);
    Some(ocad_build::transformed_body(body, &motion))
}

/// `body` turned about the axis of a cylindrical wall whose seam lies beside a
/// line where it crosses a wall of `other` that runs along it a little aside:
/// the ends of the two are then too near to tell apart. The seam goes where
/// the walls are farthest from each other. `None` when no turn is due or a
/// turn would change the body.
pub(crate) fn turned_off_crossing_of(body: &Body, other: &Body) -> Option<Body> {
    /// The axes' distance, against the radius, above which a seam is told from
    /// a crossing wherever it lies.
    const ASIDE: f64 = 1.0e-3;
    /// How near the crossing, as an angle, a seam is turned away.
    const BESIDE: f64 = 0.1;
    let walls = |of: &Body| -> Vec<(FaceId, Cylinder)> {
        (0..of.topo().len_faces() as u32)
            .filter_map(|face| match &of.face(FaceId(face)).ok()?.surface {
                Surface::Cylinder(wall) => Some((FaceId(face), wall.clone())),
                _ => None,
            })
            .collect()
    };
    let theirs = walls(other);
    let reach = ocad_topoalgo::body_bounds(body).map(|b| (b.max - b.min).norm())?;
    walls(body).into_iter().find_map(|(face, wall)| {
        let (dir, radius) = (wall.axis(), wall.radius());
        let aside = theirs.iter().find_map(|other| {
            let between = other.1.origin() - wall.origin();
            let across = between - dir * between.dot(&dir);
            let apart = across.norm();
            (other.1.axis().cross(&dir).norm() <= ALIGNED
                && apart > ALIGNED * reach.max(1.0)
                && apart <= ASIDE * radius
                && (other.1.radius() - radius).abs() < apart)
                .then(|| (across / apart, apart, other.1.radius()))
        });
        let (way, apart, theirs) = aside?;
        let uses = body.topo().face_loops(face)?.iter().flat_map(|l| &l.uses);
        let uses: Vec<_> = uses.map(|use_| use_.edge).collect();
        let seam = uses
            .iter()
            .find(|edge| uses.iter().filter(|other| other == edge).count() == 2)?;
        let geometry = body.edge(*seam).ok()?;
        let foot = geometry.curve.point(geometry.range.0).ok()? - wall.origin();
        let out = (foot - dir * foot.dot(&dir)).try_normalize(ALIGNED)?;
        // The walls cross where this is the cosine from the way across.
        let crossing = (radius * radius - theirs * theirs + apart * apart) / (2.0 * apart * radius);
        if (out.dot(&way) - crossing).abs() > BESIDE
            || !goes_all_round(body, wall.origin(), dir, reach)
        {
            return None;
        }
        let to = if crossing > 0.0 { -way } else { way };
        let angle = deterministic::atan2(out.cross(&to).dot(&dir), out.dot(&to));
        let turn = Rotation3::from_axis_angle(&Unit::try_new(dir, 0.0)?, angle);
        let origin = wall.origin().coords;
        let motion = Rigid3::new(turn.into_inner(), origin - turn * origin);
        Some(ocad_build::transformed_body(body, &motion))
    })
}

/// Whether a turn about the axis leaves the solid what it is: each edge is a
/// circle round the axis, or a seam its one face runs along both ways.
fn goes_all_round(body: &Body, origin: Point3<f64>, dir: Vector3<f64>, reach: f64) -> bool {
    let topo = body.topo();
    let mut uses = std::collections::BTreeMap::new();
    for face in 0..topo.len_faces() as u32 {
        for use_ in topo.iter_face_edge_uses(FaceId(face)) {
            uses.entry(use_.edge).or_insert_with(Vec::new).push(face);
        }
    }
    topo.len_solids() == 1
        && uses.iter().all(|(&edge, faces)| {
            let Ok(geometry) = body.edge(edge) else {
                return false;
            };
            let round = |circle: &ocad_geom::Circle3| {
                circle.normal().cross(&dir).norm() <= ALIGNED
                    && (circle.center() - origin).cross(&dir).norm() <= ALIGNED * reach.max(1.0)
            };
            geometry.degenerated
                || matches!(faces[..], [a, b] if a == b)
                || matches!(&geometry.curve, Curve3::Circle(circle) if round(circle))
        })
}

/// The ball a body is, when it is nothing but one whole ball.
fn whole_ball(body: &Body) -> Option<Sphere> {
    let topo = body.topo();
    if (topo.len_solids(), topo.len_shells(), topo.len_faces()) != (1, 1, 1) {
        return None;
    }
    let use_ = body.solid_faces(SolidId(0)).ok()?.iter().next()?;
    let Surface::Sphere(sphere) = &body.face(use_.face).ok()?.surface else {
        return None;
    };
    let mut one_way = std::collections::BTreeSet::new();
    for edge in topo.face_loops(use_.face)?.iter().flat_map(|l| &l.uses) {
        if body.edge(edge.edge).ok()?.degenerated {
            continue;
        }
        if !one_way.remove(&(edge.edge, !edge.sense.is_forward())) {
            one_way.insert((edge.edge, edge.sense.is_forward()));
        }
    }
    one_way.is_empty().then(|| sphere.clone())
}

/// How far `p` lies from a carrier; `None` where no closed form tells.
fn distance(surface: &Surface, p: Point3<f64>) -> Option<f64> {
    let split = |origin: Point3<f64>, axis: Vector3<f64>| -> (f64, f64) {
        let d = p - origin;
        let along = d.dot(&axis);
        (along, (d - axis * along).norm())
    };
    Some(match surface {
        Surface::Plane(s) => (p - s.origin()).dot(&s.normal()).abs(),
        Surface::Sphere(s) => ((p - s.center()).norm() - s.radius()).abs(),
        Surface::Cylinder(s) => (split(s.origin(), s.axis()).1 - s.radius()).abs(),
        Surface::Cone(s) => {
            let (along, off) = split(s.apex(), s.axis());
            let (sin, cos) = (
                deterministic::sin(s.semi_angle()),
                deterministic::cos(s.semi_angle()),
            );
            (off * cos - along.abs() * sin).abs()
        }
        Surface::Torus(s) => {
            let (along, off) = split(s.center(), s.z_dir());
            ((off - s.major_radius()).hypot(along) - s.minor_radius()).abs()
        }
        _ => return None,
    })
}
