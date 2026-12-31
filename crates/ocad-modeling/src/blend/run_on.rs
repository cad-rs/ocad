//! A round in a concave corner that runs on past the ends of its edge, over
//! whatever narrow face stands there, until the walls beyond take all of it.

use super::faces::{into_face, sides, turns_out};
use super::onto_round::trimmed;
use super::*;
use crate::BoolOp;
use nalgebra::{Point2, Vector2};
use ocad_geom::{Circle2, Curve2, Line2};
use ocad_topoalgo::{PointClass, classify_point};

/// Fills the corner along each edge, straight and between plane faces, by the
/// prism of the round's section, sunk into the walls past the edge's ends.
pub(super) fn into_walls(
    body: &Body,
    edges: &[EdgeId],
    radius: f64,
    t: &Tolerances,
) -> Option<Body> {
    let beside = sides(body);
    let fills = edges
        .iter()
        .map(|&edge| fill(body, edge, radius, &beside, t))
        .collect::<Option<Vec<_>>>()?;
    let mut made = body.clone();
    for fill in &fills {
        made = crate::delete::run(BoolOp::Fuse, &made, fill, t).ok()?;
    }
    (!fills.is_empty()).then_some(made)
}

/// The corner's fill, from inside one wall to inside the other.
fn fill(
    body: &Body,
    edge: EdgeId,
    radius: f64,
    beside: &BTreeMap<EdgeId, BTreeSet<FaceId>>,
    t: &Tolerances,
) -> Option<Body> {
    if body.topo().len_solids() != 1 || turns_out(body, edge, beside)? {
        return None;
    }
    let geometry = body.edge(edge).ok()?;
    let Curve3::Line(line) = &geometry.curve else {
        return None;
    };
    let (low, high) = (
        geometry.range.0.min(geometry.range.1),
        geometry.range.0.max(geometry.range.1),
    );
    let (from, to) = (line.point(low), line.point(high));
    let along = (to - from).try_normalize(t.linear)?;
    let length = (to - from).norm();
    let faces: Vec<FaceId> = beside.get(&edge)?.iter().copied().collect();
    let &[one, two] = &faces[..] else {
        return None;
    };
    let way = |face| {
        let plane = matches!(body.face(face).ok()?.surface, Surface::Plane(_));
        plane
            .then(|| into_face(body, face, edge, 0.5 * (low + high)))
            .flatten()
    };
    let (x, other) = (way(one)?, way(two)?);
    let y = along.cross(&x).try_normalize(1.0e-12)?;
    let step = Vector2::new(other.dot(&x), other.dot(&y));
    let open = step.x.clamp(-1.0, 1.0).acos();
    let back = radius / (0.5 * open).tan();
    if !back.is_finite() || back <= t.linear {
        return None;
    }
    let contacts = [Point2::new(back, 0.0), Point2::from(step * back)];
    let center = Point2::new(back, radius * step.y.signum());
    let lowest = center + (Point2::origin() - center).normalize() * radius;
    let at = |place: Point2<f64>, s: f64| from + x * place.x + y * place.y + along * s;
    let class = |place, s| classify_point(body, SolidId(0), at(place, s), t).ok();

    // How far past an end the section is sunk in the walls whole.
    let sunk = |end: f64, out: f64| -> Option<f64> {
        let mut stops: Vec<f64> = (0..body.topo().len_vertices() as u32)
            .filter_map(|vertex| body.point(VertexId(vertex)).ok())
            .map(|point| ((point - from).dot(&along) - end) * out)
            .filter(|&reach| reach > -t.linear)
            .map(|reach| reach.max(0.0))
            .collect();
        stops.sort_by(f64::total_cmp);
        stops.dedup_by(|a, b| (*a - *b).abs() <= t.linear);
        stops.into_iter().find_map(|stop| {
            let whole = [0.25, 0.5].iter().all(|deep| {
                let s = end + out * (stop + deep * radius);
                [contacts[0], contacts[1], lowest, Point2::origin()]
                    .iter()
                    .all(|&place| class(place, s) == Some(PointClass::Inside))
            });
            whole.then_some(stop + 0.5 * radius)
        })
    };
    let (before, after) = (sunk(0.0, -1.0)?, sunk(length, 1.0)?);

    // The ball rests on solid all the way.
    const PLACES: usize = 48;
    let whole = before + length + after;
    let rests = (0..PLACES).all(|k| {
        let s = whole * (k as f64 + 0.5) / PLACES as f64 - before;
        contacts
            .iter()
            .all(|&place| class(place, s).is_some_and(|class| class != PointClass::Outside))
    });
    if !rests {
        return None;
    }

    let straight = |a: Point2<f64>, b: Point2<f64>| {
        let line = Line2::try_new(a, b - a).ok()?;
        Some(trimmed(Curve2::Line(line), (b - a).norm()))
    };
    let (a, b) = (contacts[0] - center, contacts[1] - center);
    let turn = (a.x * b.y - a.y * b.x).atan2(a.dot(&b));
    let square = Vector2::new(-a.y, a.x) * turn.signum();
    let arc = Circle2::try_new(center, a, Some(square), radius).ok()?;
    let profile = vec![
        straight(Point2::origin(), contacts[0])?,
        trimmed(Curve2::Circle(arc), turn.abs()),
        straight(contacts[1], Point2::origin())?,
    ];
    let sketch = Plane::try_new(from - along * before, x, y).ok()?;
    let options = crate::ExtrudeOptions::default();
    let profile = crate::Profile::new(sketch, vec![profile]);
    crate::extrude(&profile, along, whole, &options, t).ok()
}
