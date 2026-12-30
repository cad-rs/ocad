//! Turning a whole ball so that its poles keep clear of the other operand.
//!
//! A ball turned about its centre is the same solid. Its poles and its seam
//! are only where its parameters meet, and a section that passes one of them
//! by a hair is hard for no reason of its geometry.

use nalgebra::{Point3, Rotation3, Unit, Vector3};
use ocad_brep::{Body, Surface};
use ocad_geom::Sphere;
use ocad_math::{Rigid3, deterministic};
use ocad_topo::{FaceId, SolidId};

/// The clearance, against the radius, a pole has to have to be left alone.
const CLEAR: f64 = 0.05;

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
