//! Faces of two operands that lie on each other, or touch, but for a hair, put
//! on one surface or brought to touch before the operands are combined.

use std::collections::BTreeMap;

use nalgebra::{Matrix3, Point3, Vector3};
use ocad_brep::{Body, ExtrusionSurface, Surface};
use ocad_geom::{Cylinder, Plane, Torus};
use ocad_math::{Rigid3, Tolerances};
use ocad_topo::FaceId;

/// Faces this near everywhere are one: their surfaces cross, if at all, in
/// lines no edge between them can be told from.
const HAIR: f64 = 1.0e-6;

/// How far apart two faces that cross at a grazing angle may lie.
const GRAZING: f64 = 1.0e-4;

/// Surfaces this near are one already.
const SAME: f64 = 1.0e-13;

/// Axes that turn by less are parallel.
const TILT: f64 = 1.0e-8;

/// Which faces are moved.
#[derive(Clone, Copy, PartialEq)]
pub(crate) enum Reach {
    /// Those a hair apart, or a hair from touching.
    Hair,
    /// Planes and swept walls that cross at a grazing angle, and equal
    /// cylinders whose axes all but cross, as well. The wedge between two
    /// faces may be all the material there is, so this is for an operation
    /// that failed without.
    Grazing,
}

struct Target<'a> {
    surface: &'a Surface,
    points: Vec<Point3<f64>>,
}

/// `b` with each face that lies within reach of a face of `a`, or of touching
/// it, moved there, and the faces round it run on to it. `None` where there is
/// no such face, or `b` would not keep its faces and edges.
pub(crate) fn settled_on(b: &Body, a: &Body, reach: Reach, t: &Tolerances) -> Option<Body> {
    let targets: Vec<Target> = surfaces(a)
        .map(|(face, surface)| Target {
            surface,
            points: outline(a, face),
        })
        .collect();
    if let Some(ball) = ball_moved(b, &targets) {
        return Some(ball);
    }
    let mut anew = BTreeMap::new();
    for (face, surface) in surfaces(b) {
        let own = outline(b, face);
        let moves = targets
            .iter()
            .filter_map(|target| moved(surface, &own, target, reach));
        if let Some((_, onto)) = moves.min_by(|x, y| x.0.total_cmp(&y.0)) {
            anew.insert(face, onto);
        }
    }
    if anew.is_empty() {
        return None;
    }
    if let Ok(made) = crate::reshape::settle_on(b, &anew, t) {
        return Some(made);
    }
    // Two neighbours moved onto different faces may not meet any more: keep
    // those that do, one after another.
    let mut kept = BTreeMap::new();
    let mut made = None;
    for (face, surface) in anew {
        kept.insert(face, surface);
        match crate::reshape::settle_on(b, &kept, t) {
            Ok(body) => made = Some(body),
            Err(_) => {
                kept.remove(&face);
            }
        }
    }
    made
}

/// Where a face on `surface` goes for `target`, and how far.
fn moved(
    surface: &Surface,
    own: &[Point3<f64>],
    target: &Target,
    reach: Reach,
) -> Option<(f64, Surface)> {
    let round = |cylinder: &Cylinder| cylinder.radius();
    let (away, onto) = match (target.surface, surface) {
        (Surface::Plane(other), Surface::Plane(plane)) => {
            let most = if reach == Reach::Hair { HAIR } else { GRAZING };
            if plane.normal().cross(&other.normal()).norm() > 1.0e-2
                || !near(own, &target.points, most)
            {
                return None;
            }
            let away = farthest(other, own);
            if away > most {
                return None;
            }
            (away, Surface::Plane(laid_on(plane, other)?))
        }
        (Surface::Cylinder(other), Surface::Cylinder(cylinder)) => {
            let wide = round(cylinder).max(round(other));
            if !near(own, &target.points, 0.1 * wide) {
                return None;
            }
            let crossing = || crossed(cylinder, other).filter(|_| reach == Reach::Grazing);
            beside_cylinder(cylinder, other).or_else(crossing)?
        }
        (Surface::Torus(other), Surface::Plane(plane)) => {
            if !near(own, &target.points, HAIR) {
                return None;
            }
            let (by, n) = (beside_ring(plane, other)?, plane.normal());
            let moved = Plane::try_new(plane.origin() + n * by, plane.u_dir(), plane.v_dir());
            (by.abs(), Surface::Plane(moved.ok()?))
        }
        (Surface::Plane(other), Surface::Cylinder(cylinder)) => {
            let n = other.normal();
            if n.dot(&cylinder.axis()).abs() > TILT
                || !near(own, &target.points, 0.1 * round(cylinder))
            {
                return None;
            }
            let high = (cylinder.origin() - other.origin()).dot(&n);
            let by = high.signum() * round(cylinder) - high;
            (by.abs(), shifted(cylinder, n * by)?)
        }
        (Surface::Cylinder(other), Surface::Plane(plane)) => {
            let n = plane.normal();
            if n.dot(&other.axis()).abs() > TILT || !near(own, &target.points, 0.1 * round(other)) {
                return None;
            }
            let high = (plane.origin() - other.origin()).dot(&n);
            let by = high.signum() * round(other) - high;
            let moved = Plane::try_new(plane.origin() + n * by, plane.u_dir(), plane.v_dir());
            (by.abs(), Surface::Plane(moved.ok()?))
        }
        (Surface::Extrusion(other), Surface::Extrusion(swept)) => {
            let most = if reach == Reach::Hair { HAIR } else { GRAZING };
            if !near(own, &target.points, most) {
                return None;
            }
            beside_swept(swept, other, target.surface, own, most)?
        }
        _ => return None,
    };
    let most = match (target.surface, surface) {
        (Surface::Plane(_), Surface::Cylinder(_))
        | (Surface::Cylinder(_) | Surface::Torus(_), Surface::Plane(_)) => HAIR,
        _ => GRAZING,
    };
    (away > SAME && away <= most).then_some((away, onto))
}

fn shifted(cylinder: &Cylinder, by: Vector3<f64>) -> Option<Surface> {
    let shift = Rigid3::new(Matrix3::identity(), by);
    Some(Surface::Cylinder(cylinder.transformed(&shift)))
}

/// A cylinder put on a parallel one it lies a hair from, or moved across to
/// touch it.
fn beside_cylinder(cylinder: &Cylinder, other: &Cylinder) -> Option<(f64, Surface)> {
    let axis = other.axis();
    if axis.cross(&cylinder.axis()).norm() > TILT {
        return None;
    }
    let between = cylinder.origin() - other.origin();
    let off = between - axis * between.dot(&axis);
    let apart = off.norm();
    let (inner, outer) = (cylinder.radius(), other.radius());
    let uneven = (inner - outer).abs();
    if apart <= HAIR && uneven <= HAIR {
        let way = if axis.dot(&cylinder.axis()) < 0.0 {
            -axis
        } else {
            axis
        };
        let origin = cylinder.origin() - off;
        let x = (cylinder.x_dir() - way * cylinder.x_dir().dot(&way)).try_normalize(0.5)?;
        let moved = Cylinder::try_new(origin, way, x, way.cross(&x), outer).ok()?;
        return Some((apart.max(uneven), Surface::Cylinder(moved)));
    }
    let by = [inner + outer, uneven]
        .into_iter()
        .map(|touch| touch - apart)
        .find(|by| by.abs() <= HAIR)?;
    Some((by.abs(), shifted(cylinder, off * (by / apart))?))
}

/// A cylinder moved across to cross the axis of an equal one it all but
/// crosses: where their walls touch, four arcs of their meeting come together.
fn crossed(cylinder: &Cylinder, other: &Cylinder) -> Option<(f64, Surface)> {
    let (radius, equal) = (cylinder.radius(), other.radius());
    let n = cylinder.axis().cross(&other.axis());
    if (radius - equal).abs() > SAME * radius || n.norm() < 0.1 {
        return None;
    }
    let n = n.normalize();
    let by = (other.origin() - cylinder.origin()).dot(&n);
    Some((by.abs(), shifted(cylinder, n * by)?))
}

/// How far along its normal a plane square to a ring's axis, or parallel to
/// it, lies from touching the ring.
fn beside_ring(plane: &Plane, ring: &Torus) -> Option<f64> {
    let n = plane.normal();
    let high = (plane.origin() - ring.center()).dot(&n);
    let tilt = n.dot(&ring.z_dir()).abs();
    let (major, minor) = (ring.major_radius(), ring.minor_radius());
    let touching = if tilt <= TILT {
        [major + minor, (major - minor).abs()]
    } else if n.cross(&ring.z_dir()).norm() <= TILT {
        [minor, minor]
    } else {
        return None;
    };
    touching
        .into_iter()
        .map(|touch| high.signum() * touch - high)
        .find(|by| by.abs() <= HAIR)
}

/// A swept wall on the section of another that follows it all the way.
fn beside_swept(
    swept: &ExtrusionSurface,
    other: &ExtrusionSurface,
    surface: &Surface,
    own: &[Point3<f64>],
    reach: f64,
) -> Option<(f64, Surface)> {
    if swept.dir.cross(&other.dir).norm() > TILT {
        return None;
    }
    let mut most = 0.0_f64;
    for &p in own {
        let (u, v) = ocad_topoalgo::surface_to_uv(surface, p).ok()?;
        let foot = ocad_topoalgo::uv_to_surface_point(surface, u, v).ok()?;
        most = most.max((foot - p).norm());
        if most > reach {
            return None;
        }
    }
    let onto = ExtrusionSurface::try_new(other.basis.clone(), swept.dir).ok()?;
    // Sections that agree at every point tried may still be written apart.
    (swept.basis != other.basis).then(|| (most.max(2.0 * SAME), Surface::Extrusion(onto)))
}

/// A whole ball moved to touch another, or onto its centre.
fn ball_moved(body: &Body, targets: &[Target]) -> Option<Body> {
    if body.topo().len_faces() != 1 {
        return None;
    }
    let Surface::Sphere(ball) = &body.face(FaceId(0)).ok()?.surface else {
        return None;
    };
    targets.iter().find_map(|target| {
        let Surface::Sphere(other) = target.surface else {
            return None;
        };
        let off = ball.center() - other.center();
        let apart = off.norm();
        let (r, s) = (ball.radius(), other.radius());
        let by = if apart <= HAIR && (r - s).abs() <= HAIR {
            -apart
        } else {
            [r + s, (r - s).abs()]
                .into_iter()
                .map(|touch| touch - apart)
                .find(|by| by.abs() <= HAIR)?
        };
        let way = off.try_normalize(SAME)?;
        (by.abs() > SAME).then(|| {
            let shift = Rigid3::new(Matrix3::identity(), way * by);
            ocad_build::transformed_body(body, &shift)
        })
    })
}

fn surfaces(body: &Body) -> impl Iterator<Item = (FaceId, &Surface)> {
    (0..body.topo().len_faces() as u32)
        .map(FaceId)
        .filter_map(|face| Some((face, &body.face(face).ok()?.surface)))
}

/// Points along the edges of a face: a plane's distance from a planar face is
/// greatest on its boundary, and a wall's from one of its kind nearly so.
fn outline(body: &Body, face: FaceId) -> Vec<Point3<f64>> {
    const PARTS: u32 = 16;
    let loops = body.topo().face_loops(face).into_iter().flatten();
    loops
        .flat_map(|l| l.uses.iter())
        .filter_map(|use_| body.edge(use_.edge).ok())
        .flat_map(|edge| {
            let (from, to) = edge.range;
            (0..=PARTS).filter_map(move |k| {
                let s = f64::from(k) / f64::from(PARTS);
                edge.curve.point(from + (to - from) * s).ok()
            })
        })
        .collect()
}

fn farthest(plane: &Plane, points: &[Point3<f64>]) -> f64 {
    points.iter().fold(0.0, |most: f64, p| {
        most.max((p - plane.origin()).dot(&plane.normal()).abs())
    })
}

/// Whether the boxes about two sets of points come within `reach`.
fn near(a: &[Point3<f64>], b: &[Point3<f64>], reach: f64) -> bool {
    let span = |points: &[Point3<f64>], k: usize| {
        points
            .iter()
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), p| {
                (lo.min(p[k]), hi.max(p[k]))
            })
    };
    (0..3).all(|k| {
        let ((a0, a1), (b0, b1)) = (span(a, k), span(b, k));
        a0 <= b1 + reach && b0 <= a1 + reach
    })
}

/// The plane `target` with the frame of `plane`, as near as it goes.
fn laid_on(plane: &Plane, target: &Plane) -> Option<Plane> {
    let n: Vector3<f64> = target.normal();
    let origin = plane.origin() - n * (plane.origin() - target.origin()).dot(&n);
    let u = (plane.u_dir() - n * plane.u_dir().dot(&n)).try_normalize(0.5)?;
    let v = n.cross(&u);
    let v = if v.dot(&plane.v_dir()) < 0.0 { -v } else { v };
    Plane::try_new(origin, u, v).ok()
}
