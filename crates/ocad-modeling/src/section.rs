//! The curves in which a plane meets a body, and the area they bound.
//!
//! Each curve is run with the material on its left, as the outward normal of
//! the face it lies on tells. The area is then a sum over the curves, without
//! joining them into loops, and holds for slivers no solid could be built of.

use nalgebra::{Point3, Vector3};
use ocad_brep::{Body, Curve3, Surface};
use ocad_build::BodyBuilder;
use ocad_geom::{Line3, Plane};
use ocad_math::Tolerances;
use ocad_math::gauss_points::{gauss_points, gauss_weights};
use ocad_topo::{EdgeUse, FaceUse, Loop, Sense, SolidId};

use crate::boolean::BoolError;

/// How far apart the intersection engine can merge two curves.
const MERGED: f64 = 2.0e-6;

/// The boundary of a plane's cut through a body.
#[derive(Debug, Clone)]
pub struct PlaneSection {
    /// The curves with their ranges; a decreasing range runs its curve back,
    /// for the material to lie on the left seen against the plane's normal.
    pub curves: Vec<(Curve3, (f64, f64))>,
    /// The area of the cut.
    pub area: f64,
}

/// Whether some solid has edges further than `margin` on both sides of the
/// plane, so that the plane must cut it.
fn a_solid_straddles(body: &Body, origin: Point3<f64>, normal: Vector3<f64>, margin: f64) -> bool {
    let topo = body.topo();
    (0..topo.len_solids() as u32).any(|solid| {
        let Ok(data) = body.solid(SolidId(solid)) else {
            return false;
        };
        let (mut lo, mut hi) = (0.0_f64, 0.0_f64);
        let faces = topo.shell_faces(data.shell).into_iter().flatten();
        let loops = faces.flat_map(|use_| topo.face_loops(use_.face).into_iter().flatten());
        for edge in loops
            .flat_map(|l| &l.uses)
            .filter_map(|u| body.edge(u.edge).ok())
        {
            let (from, to) = edge.range;
            for k in 0..=8 {
                let s = from + (to - from) * f64::from(k) / 8.0;
                if let Ok(p) = edge.curve.point(s) {
                    let height = (p - origin).dot(&normal);
                    (lo, hi) = (lo.min(height), hi.max(height));
                }
            }
        }
        lo < -margin && hi > margin
    })
}

/// The cut of the plane through `origin` with the unit normal `normal` through
/// the solids of `body`.
///
/// `None` where the plane carries a face of the body, whose edges do not tell
/// what the cut holds beyond them, or where the curves found do not close.
pub fn plane_section(
    body: &Body,
    origin: Point3<f64>,
    normal: Vector3<f64>,
    t: &Tolerances,
) -> Result<Option<PlaneSection>, BoolError> {
    let empty = PlaneSection {
        curves: Vec::new(),
        area: 0.0,
    };
    let Some(bounds) = ocad_topoalgo::body_bounds(body) else {
        return Ok(Some(empty));
    };
    let centre = nalgebra::center(&bounds.min, &bounds.max);
    let reach = (bounds.max - bounds.min).norm();
    let height = (centre - origin).dot(&normal);
    if height.abs() > reach {
        return Ok(Some(empty));
    }
    if carries_a_face(body, origin, normal, t) {
        return Ok(None);
    }
    let middle = centre - normal * height;
    let Some(sheet) = sheet(middle, normal, reach, t) else {
        return Ok(None);
    };
    /// Two sides of a sliver lie closer than this only where it is nothing.
    const APART: f64 = 1.0e-8;
    let (edges, _) = crate::builder::section_edges(body, &sheet, APART, t)?;
    let mut section = empty;
    let mut ends: Vec<(Point3<f64>, f64)> = Vec::new();
    for edge in edges {
        let Some(forward) = runs_forward(body, &edge.curve, edge.range, normal, t) else {
            continue;
        };
        let (a, b) = edge.range;
        let range = if forward { (a, b) } else { (b, a) };
        let (Ok(from), Ok(to)) = (edge.curve.point(range.0), edge.curve.point(range.1)) else {
            return Ok(None);
        };
        ends.extend([(from, 1.0), (to, -1.0)]);
        let Some(swept) = swept_area(&edge.curve, range, middle, normal) else {
            return Ok(None);
        };
        section.area += swept;
        section.curves.push((edge.curve.clone(), range));
    }
    if section.curves.is_empty() {
        let missed = a_solid_straddles(body, origin, normal, 1.0e-6 * reach.max(1.0));
        return Ok((!missed).then_some(section));
    }
    let open = unpaired(ends, 1.0e-6 * reach.max(1.0));
    if open.is_empty() {
        return Ok(Some(section));
    }
    // The two sides of a sliver merge where they come within the engine's
    // tolerance: the chord stands for the side that went missing.
    let [(p, sign), (q, _)] = open[..] else {
        return Ok(None);
    };
    let (from, to) = if sign < 0.0 { (p, q) } else { (q, p) };
    let chord = to - from;
    let on_boundary = [0.25, 0.5, 0.75].into_iter().all(|part| {
        let p = from + chord * part;
        ocad_topoalgo::query::closest_point(body, p, t).is_ok_and(|q| (q - p).norm() <= MERGED)
    });
    if !on_boundary {
        return Ok(None);
    }
    let line = Line3::try_new(from, chord.normalize())
        .map_err(|e| BoolError::InvalidResult(format!("section chord: {e}")))?;
    section.area += 0.5 * (from - middle).cross(&chord).dot(&normal);
    let range = (0.0, chord.norm());
    section.curves.push((Curve3::Line(line), range));
    Ok(Some(section))
}

fn carries_a_face(body: &Body, origin: Point3<f64>, normal: Vector3<f64>, t: &Tolerances) -> bool {
    (0..body.topo().len_faces() as u32).any(|face| {
        let Ok(geometry) = body.face(ocad_topo::FaceId(face)) else {
            return false;
        };
        ocad_topoalgo::domain::geometric_plane(&geometry.surface).is_some_and(|plane| {
            plane.normal().normalize().cross(&normal).norm() <= 1.0e-9
                && (plane.origin() - origin).dot(&normal).abs() <= t.linear
        })
    })
}

/// A square of the plane, `reach` from its `middle` to each side, as a body.
fn sheet(middle: Point3<f64>, normal: Vector3<f64>, reach: f64, t: &Tolerances) -> Option<Body> {
    let aside = if normal.x.abs() < 0.9 {
        Vector3::x()
    } else {
        Vector3::y()
    };
    let x = normal.cross(&aside).normalize();
    let y = normal.cross(&x);
    let mut out = BodyBuilder::new();
    let corners = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)]
        .map(|(a, b)| middle + (x * a + y * b) * reach);
    let vertices = corners.map(|p| out.add_vertex(p));
    let mut uses = Vec::new();
    for k in 0..4 {
        let next = (k + 1) % 4;
        let along = corners[next] - corners[k];
        let line = Line3::try_new(corners[k], along.normalize()).ok()?;
        let range = (0.0, along.norm());
        let edge = out
            .add_edge(Curve3::Line(line), range, vertices[k], vertices[next], t)
            .ok()?;
        uses.push(EdgeUse {
            edge,
            sense: Sense::Forward,
        });
    }
    let plane = Plane::try_new(middle, x, y).ok()?;
    let face = out
        .add_face(Surface::Plane(plane), true, vec![Loop { uses }], t)
        .ok()?;
    let use_ = FaceUse {
        face,
        sense: Sense::Forward,
    };
    out.add_shell(vec![use_], t).ok()?;
    Some(out.build())
}

/// Whether the material in the plane lies on the left of the curve as it runs;
/// `None` where it lies on both sides or on neither.
fn runs_forward(
    body: &Body,
    curve: &Curve3,
    range: (f64, f64),
    normal: Vector3<f64>,
    t: &Tolerances,
) -> Option<bool> {
    /// Least sine between a face and the plane that tells a side.
    const LEANS: f64 = 1.0e-7;
    [0.5, 0.31, 0.77].into_iter().find_map(|part| {
        let at = range.0 + part * (range.1 - range.0);
        let point = curve.point(at).ok()?;
        let left = normal.cross(&curve.derivative(at).ok()?).normalize();
        let normals = ocad_topoalgo::query::outward_normals_at(body, point, t).ok()?;
        let leans: Vec<f64> = normals.iter().map(|n| n.dot(&left)).collect();
        if !leans.is_empty() && leans.iter().all(|&lean| lean < -LEANS) {
            Some(true)
        } else if !leans.is_empty() && leans.iter().all(|&lean| lean > LEANS) {
            Some(false)
        } else {
            None
        }
    })
}

/// The area the segment from `middle` to the curve's point sweeps over.
fn swept_area(
    curve: &Curve3,
    range: (f64, f64),
    middle: Point3<f64>,
    normal: Vector3<f64>,
) -> Option<f64> {
    const ORDER: usize = 8;
    const PIECES: usize = 16;
    let (lo, hi) = (range.0.min(range.1), range.0.max(range.1));
    let mut cuts = vec![lo, hi];
    match curve {
        Curve3::Line(_) => {}
        Curve3::Spline(spline) => {
            cuts.extend(spline.knots().iter().filter(|&&k| k > lo && k < hi));
        }
        _ => cuts.extend((1..PIECES).map(|k| lo + (hi - lo) * k as f64 / PIECES as f64)),
    }
    cuts.sort_by(f64::total_cmp);
    cuts.dedup();
    let (nodes, weights) = (gauss_points(ORDER), gauss_weights(ORDER));
    let mut area = 0.0;
    for piece in cuts.windows(2) {
        let (mid, half) = (0.5 * (piece[0] + piece[1]), 0.5 * (piece[1] - piece[0]));
        for (x, w) in nodes.iter().zip(&weights) {
            let at = mid + half * x;
            let (point, rate) = (curve.point(at).ok()?, curve.derivative(at).ok()?);
            area += 0.5 * w * half * (point - middle).cross(&rate).dot(&normal);
        }
    }
    Some(if range.1 >= range.0 { area } else { -area })
}

/// The places, no two within `close`, where not as many curves begin as end,
/// with how many more begin.
fn unpaired(mut ends: Vec<(Point3<f64>, f64)>, close: f64) -> Vec<(Point3<f64>, f64)> {
    let mut open = Vec::new();
    while let Some((place, mut sum)) = ends.pop() {
        ends.retain(|(other, sign)| {
            let here = (other - place).norm() <= close;
            if here {
                sum += sign;
            }
            !here
        });
        if sum != 0.0 {
            open.push((place, sum));
        }
    }
    open
}
