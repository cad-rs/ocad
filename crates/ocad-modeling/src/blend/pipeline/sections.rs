//! Stage 2: the strip along each edge.
//!
//! A fillet's section is the arc between the feet of a ball touching both
//! faces: its centre lies on both faces' offsets, and the arc about it
//! through its feet lies on the surface the ball sweeps. A chamfer's is the
//! chord between the points of the faces at its distances from the edge, in
//! the plane square to it. A conic's is the arc between two such points that
//! is tangent to both faces there. A smooth section runs between a ball's
//! feet and starts as straight as the faces, which are planes.

use super::classify::{Rim, Spoke};
use super::*;
use nalgebra::{Matrix4, Vector4};
use ocad_geom::{BSplineCurve, BSplineSurface};
use std::collections::VecDeque;

/// What is asked for along one edge.
#[derive(Debug, Clone, Copy)]
pub(super) enum Size {
    Ball(f64),
    /// A ball whose radius runs evenly from the rim's start to its end.
    Tapered([f64; 2]),
    /// Straight distances from the edge, in the order of the rim's sides.
    Setbacks([f64; 2]),
    /// The straight distance from the edge to both contacts, and how far out
    /// from their chord to the corner of their tangents the arc stands.
    Conic {
        setback: f64,
        rho: f64,
    },
    /// The radius of the ball that shares its contacts, and its own radius of
    /// curvature at its middle.
    Smooth {
        offset: f64,
        center: f64,
    },
}

impl Size {
    /// The size at a place along the rim.
    fn here(self, rim: &Rim, x: f64) -> Option<Size> {
        let Size::Tapered([from, to]) = self else {
            return Some(self);
        };
        let radius = from + (to - from) * rim.along(x);
        (radius > 0.0).then_some(Size::Ball(radius))
    }

    /// The farthest a contact can stand off, roughly.
    pub fn reach(self) -> f64 {
        match self {
            Size::Ball(r) => r,
            Size::Tapered(ends) | Size::Setbacks(ends) => ends[0].max(ends[1]),
            Size::Conic { setback, .. } => setback,
            Size::Smooth { offset, .. } => offset,
        }
    }

    /// Degree of a section's arcs.
    fn degree(self) -> usize {
        match self {
            Size::Ball(_) | Size::Tapered(_) | Size::Conic { .. } => 2,
            Size::Setbacks(_) => 1,
            Size::Smooth { .. } => 5,
        }
    }

    pub fn of(rim: &Rim, spec: BlendSpec, plan: Option<&ChamferPlan>) -> Option<Size> {
        let entry = plan.and_then(|plan| {
            plan.entries
                .values()
                .zip(plan.entries.keys())
                .find(|(_, edge)| rim.has(**edge))
                .map(|(entry, _)| entry)
        });
        let spec = match (spec, entry) {
            (BlendSpec::Fillet { radius }, _) => return Some(Size::Ball(radius)),
            (BlendSpec::Chamfer(_), Some(entry)) => entry.spec,
            (BlendSpec::Chamfer(spec), None) => spec,
        };
        match spec {
            ChamferSpec::Symmetric(d) => Some(Size::Setbacks([d, d])),
            ChamferSpec::TwoDistances(a, b) => {
                let second = entry
                    .and_then(|entry| entry.face)
                    .is_some_and(|face| face == rim.sides[1].face);
                Some(Size::Setbacks(if second { [b, a] } else { [a, b] }))
            }
            ChamferSpec::DistanceAngle { .. } => None,
        }
    }
}

/// The section at one place along the edge.
#[derive(Debug, Clone)]
pub(super) struct Station {
    /// Its place, in turns from the strip's start.
    pub x: f64,
    pub edge_point: Point3<f64>,
    /// Parameters of the contacts, unrolled along the strip.
    pub uv: [(f64, f64); 2],
    pub contacts: [Point3<f64>; 2],
    /// The ball's centre; the chord's middle for a chamfer; the corner of the
    /// two contacts' tangents for a conic.
    pub center: Point3<f64>,
    /// How the faces curve away from their tangents in the section's plane at
    /// the contacts, which only a smooth section takes up.
    pub bends: [Vector3<f64>; 2],
}

/// A rim's strip: `u` runs once round the rim, or over an open one's reach,
/// and `v` from the first side's rail to the second's.
pub(super) struct Strip {
    pub stations: Vec<Station>,
    pub surface: Surface,
    pub rails: [Curve3; 2],
    /// The section at the strip's start, over `v`.
    pub seam: Curve3,
    /// Where along the strip the rail crosses each of the rim's spokes.
    pub crossings: Vec<f64>,
    /// How far the strip strays from the exact sections.
    pub error: f64,
    /// Whether what it takes off is told by its chords, not by arcs.
    pub flat: bool,
    /// The arcs each section is made of.
    pub arcs: usize,
}

impl Strip {
    /// The section the strip ends with, over `v`.
    pub fn last(&self, size: Size) -> Option<Curve3> {
        let rows = across(self.stations.last()?, size, self.arcs)?;
        let degree = size.degree();
        let mut knots = vec![0.0; degree + 1];
        if self.arcs == 2 {
            knots.extend([0.5; 2]);
        }
        knots.extend(vec![1.0; degree + 1]);
        let controls = rows
            .iter()
            .map(|p| Vector4::new(p.x / p.w, p.y / p.w, p.z / p.w, p.w))
            .collect();
        BSplineCurve::try_new(degree, knots, controls)
            .map(Curve3::Spline)
            .ok()
    }

    /// The outward normal's rough direction halfway along a rolling ball's
    /// strip, with that place.
    pub fn outward(&self, convex: bool) -> Option<(f64, Vector3<f64>)> {
        let station = &self.stations[self.stations.len() / 2];
        let out = if self.flat {
            let [a, b] = station.contacts;
            station.edge_point - nalgebra::center(&a, &b)
        } else {
            self.surface.point(station.x, 0.5).ok()? - station.center
        };
        Some((station.x, if convex { out } else { -out }))
    }

    /// Whether `q` lies between the edge and the strip.
    pub fn swallows(&self, q: Point3<f64>) -> bool {
        // `p` along `a` and `b`, by least squares in their plane.
        let parts = |p: Vector3<f64>, a: Vector3<f64>, b: Vector3<f64>| {
            let (aa, ab, bb) = (a.dot(&a), a.dot(&b), b.dot(&b));
            let det = aa * bb - ab * ab;
            let (pa, pb) = (p.dot(&a), p.dot(&b));
            ((pa * bb - pb * ab) / det, (pb * aa - pa * ab) / det)
        };
        let nearest = self.stations.iter().min_by(|a, b| {
            let far = |s: &Station| (q - s.edge_point).norm_squared();
            far(a).total_cmp(&far(b))
        });
        nearest.is_some_and(|station| {
            let (edge, hub, [a, b]) = (station.edge_point, station.center, station.contacts);
            let (s, t) = parts(q - edge, a - edge, b - edge);
            if s <= 0.0 || t <= 0.0 {
                return false;
            }
            if self.flat {
                return s + t < 1.0;
            }
            let (s, t) = parts(q - hub, a - hub, b - hub);
            s > 0.0 && t > 0.0 && (q - hub).norm() > (a - hub).norm()
        })
    }

    /// Whether `q` is past an end of the strip.
    pub fn ends_before(&self, q: Point3<f64>) -> bool {
        let far = |k: &usize| (q - self.stations[*k].edge_point).norm_squared();
        let last = self.stations.len() - 1;
        let nearest = (0..=last).min_by(|a, b| far(a).total_cmp(&far(b)));
        nearest.is_some_and(|k| k == 0 || k == last)
    }

    /// [`Self::swallows`], between the strip's ends and no farther out than
    /// the edge.
    pub fn swallows_within(&self, q: Point3<f64>) -> bool {
        let far = |k: &usize| (q - self.stations[*k].edge_point).norm_squared();
        let nearest = (0..self.stations.len()).min_by(|a, b| far(a).total_cmp(&far(b)));
        nearest.is_some_and(|k| {
            let station = &self.stations[k];
            let out = (station.edge_point - station.center).norm();
            k > 0
                && k + 1 < self.stations.len()
                && (q - station.center).norm() < 1.05 * out
                && self.swallows(q)
        })
    }

    /// Gives each station the point its contacts' tangents meet in for the
    /// edge's, where the strip was laid along its ball's centres.
    pub fn on_tangents(&mut self) {
        for station in &mut self.stations {
            let [a, b] = station.contacts.map(|contact| contact - station.center);
            let part = a.norm_squared() / (a.norm_squared() + a.dot(&b));
            station.edge_point = station.center + (a + b) * part;
        }
    }

    /// The place of the station whose contact on the side is nearest `q`.
    pub fn nearest(&self, side: usize, q: Point3<f64>) -> Option<f64> {
        let far = |station: &Station| (q - station.contacts[side]).norm_squared();
        let nearest = self
            .stations
            .iter()
            .min_by(|a, b| far(a).total_cmp(&far(b)));
        nearest.map(|station| station.x)
    }

    /// Whether `q`, a point of the side's face, lies between edge and rail.
    pub fn covers(&self, side: usize, q: Point3<f64>) -> bool {
        self.reaches(side, q, 0.0)
    }

    /// [`Self::covers`], a rail as good as at `q` included.
    pub fn reaches(&self, side: usize, q: Point3<f64>, slack: f64) -> bool {
        self.stations
            .iter()
            .map(|station| ((q - station.edge_point).norm(), station))
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .is_some_and(|(distance, station)| {
                distance < (station.contacts[side] - station.edge_point).norm() + slack
            })
    }
}

/// Turns apart at which two crossings are one vertex.
const SAME_PLACE: f64 = 1.0e-9;
/// Stations before any refinement.
const COARSE: usize = 48;
/// Degree of the strip along the edge.
const DEGREE: usize = 5;
/// Stations the interpolation runs on past each end of a closed strip.
const WRAP: usize = 12;
/// Stations a strip may take.
const LIMIT: usize = 4097;

/// The strip along `rim`, or `None` where a contact leaves the reach of its
/// face's surface.
pub(super) fn strip(rim: &Rim, size: Size, t: &Tolerances) -> Result<Option<Strip>, BlendError> {
    let Some(coarse) = march(rim, size, 0.0)? else {
        return Ok(None);
    };
    let mut places = Vec::with_capacity(rim.spokes.len());
    for spoke in &rim.spokes {
        let Some(place) = spoke_crossing(rim, size, spoke, &coarse) else {
            return Ok(None);
        };
        places.push(place);
    }
    let start = places.first().copied().unwrap_or(0.0);
    let Some(stations) = march(rim, size, start)? else {
        return Ok(None);
    };
    let mut crossings = Vec::with_capacity(places.len());
    for place in places {
        let x = (place - start).rem_euclid(1.0);
        if x.min(1.0 - x) <= SAME_PLACE {
            crossings.push(0.0);
            continue;
        }
        if let Some(&near) = crossings
            .iter()
            .find(|&&c: &&f64| (c - x).abs() <= SAME_PLACE)
        {
            crossings.push(near);
            continue;
        }
        crossings.push(x);
    }
    check_bends(rim, size, start, &stations)?;
    check_advance(rim, start, &stations)?;
    let mut strip = fit(size, rim.ends.is_none(), stations, t, |a, b, x| {
        settled(rim, size, start, x, between(a, b, x))
    })?;
    strip.crossings = crossings;
    Ok(Some(strip))
}

/// Stations along a rim that dies out at an end, from its middle outward:
/// the closer its faces come to touch, the less Newton can do without a seed.
fn march_to_ends(rim: &Rim, size: Size) -> Option<Vec<Station>> {
    let x = |k: usize| k as f64 / COARSE as f64;
    let dies = rim.dies();
    let middle = COARSE / 2;
    let first = solve(rim, size, 0.0, x(middle), opening(rim, size, x(middle))?)?;
    let mut stations = VecDeque::from([first]);
    for back in [true, false] {
        for step in 1..=middle {
            let k = if back { middle - step } else { middle + step };
            let place = |n: usize| {
                if back {
                    stations.get(n)
                } else {
                    stations
                        .len()
                        .checked_sub(n + 1)
                        .and_then(|n| stations.get(n))
                }
            };
            let last = place(0)?;
            let seed = place(1).map_or(last.uv, |before| between(before, last, x(k)));
            let station = if step == middle && dies[usize::from(!back)] {
                closed(rim, size, x(k), seed)?
            } else {
                solve(rim, size, 0.0, x(k), seed)
                    .or_else(|| solve(rim, size, 0.0, x(k), last.uv))?
            };
            if back {
                stations.push_front(station);
            } else {
                stations.push_back(station);
            }
        }
    }
    Some(stations.into())
}

/// The same parameters on the branch nearest `near`.
fn unrolled(surface: &Surface, uv: (f64, f64), near: (f64, f64)) -> (f64, f64) {
    let periods = ocad_topoalgo::projection::surface_periods(surface);
    let unroll = |x: f64, period: f64, near: f64| {
        if period > 0.0 {
            x + ((near - x) / period).round() * period
        } else {
            x
        }
    };
    (
        unroll(uv.0, periods.0, near.0),
        unroll(uv.1, periods.1, near.1),
    )
}

/// The section where the rim's faces touch: a point.
fn closed(rim: &Rim, size: Size, x: f64, near: [(f64, f64); 2]) -> Option<Station> {
    let Size::Ball(radius) = size.here(rim, x)? else {
        return None;
    };
    let (mut point, _) = rim.at(x)?;
    let [a, b] = rim.normals_at(point)?;
    let out = (a + b).try_normalize(1.0e-9)?;
    let reach = if rim.convex { -radius } else { radius };
    if rim.of_centres {
        point -= out * reach;
    }
    let uv = |side: usize| {
        let surface = &rim.sides[side].surface;
        let (u, v) = ocad_topoalgo::surface_to_uv(surface, point).ok()?;
        Some(unrolled(surface, (u, v), near[side]))
    };
    Some(Station {
        x,
        edge_point: point,
        uv: [uv(0)?, uv(1)?],
        contacts: [point; 2],
        center: point + out * reach,
        bends: [Vector3::zeros(); 2],
    })
}

/// Whether both contacts stand off the edge into their faces: a distance from
/// the edge is kept on its other side as well.
fn goes_in(rim: &Rim, size: Size, start: f64, station: &Station) -> bool {
    !matches!(size, Size::Setbacks(_) | Size::Conic { .. }) || stands_in(rim, start, station)
}

fn stands_in(rim: &Rim, start: f64, station: &Station) -> bool {
    rim.at(start + station.x).is_some_and(|(point, tangent)| {
        (0..2).all(|side| {
            let into = rim.toward_face(side, point, tangent);
            into.is_some_and(|into| (station.contacts[side] - point).dot(&into) > 0.0)
        })
    })
}

/// Stations once round the rim from `start`, the last on the first.
fn march(rim: &Rim, size: Size, start: f64) -> Result<Option<Vec<Station>>, BlendError> {
    if rim.dies().contains(&true) {
        return Ok(march_to_ends(rim, size));
    }
    let Some(first) =
        opening(rim, size, start).and_then(|seed| settled(rim, size, start, 0.0, seed))
    else {
        return Err(BlendError::Degenerate(
            "no blend section where the edge starts".to_string(),
        ));
    };
    let mut stations = vec![first];
    for k in 1..=COARSE {
        let x = k as f64 / COARSE as f64;
        let last = &stations[stations.len() - 1];
        // The neighbours' parameters carry the unrolled period on.
        let seed = match stations.len() {
            1 => last.uv,
            n => {
                let before = &stations[n - 2];
                let on = |a: (f64, f64), b: (f64, f64)| (2.0 * b.0 - a.0, 2.0 * b.1 - a.1);
                [on(before.uv[0], last.uv[0]), on(before.uv[1], last.uv[1])]
            }
        };
        let at = |seed| settled(rim, size, start, x, seed).filter(|q| goes_in(rim, size, start, q));
        let Some(mut station) = at(seed)
            .or_else(|| at(last.uv))
            .or_else(|| at(opening(rim, size, start + x)?))
        else {
            return Ok(None);
        };
        // Steps past a pole may have gone round it any number of times.
        for (side, near) in last.uv.iter().enumerate() {
            station.uv[side] = unrolled(&rim.sides[side].surface, station.uv[side], *near);
        }
        stations.push(station);
    }
    if rim.ends.is_some() {
        return Ok(Some(stations));
    }
    let (first, last) = (stations[0].clone(), stations.len() - 1);
    for side in 0..2 {
        // Round once, the section is the first again or the march changed root.
        if (stations[last].contacts[side] - first.contacts[side]).norm()
            > 1.0e-6 * (1.0 + (first.contacts[side] - first.edge_point).norm())
        {
            return Ok(None);
        }
    }
    let closing = &mut stations[last];
    closing.contacts = first.contacts;
    closing.center = first.center;
    closing.edge_point = first.edge_point;
    Ok(Some(stations))
}

/// Sets an open rim's reach so that its first and last sections stand wholly
/// outside its end faces. `None` where the sections do not get there.
pub(super) fn run_past_ends(rim: &mut Rim, size: Size) -> Option<()> {
    let Some(ends) = rim.ends.clone() else {
        return Some(());
    };
    rim.reach = (0.0, 1.0);
    let reach = size.reach();
    let stride = (0.25 * reach / rim.length()).min(0.05);
    let mut span = [0.0, 1.0];
    for (k, end) in ends.iter().enumerate() {
        let Some(end) = &end.wall else {
            continue;
        };
        let out = if k == 0 { -stride } else { stride };
        if end.graze.is_some_and(|graze| graze.short) {
            span[k] += 2.0 * out;
            continue;
        }
        let mut seed = opening(rim, size, span[k])?;
        let mut clear = false;
        for _ in 0..64 {
            let station = solve(rim, size, 0.0, span[k], seed)?;
            seed = station.uv;
            let rows = across(&station, size, 2)?;
            clear = [0.0, 0.25, 0.5, 0.75, 1.0].iter().all(|&v| {
                end.beyond(section_point(&rows, v))
                    .is_some_and(|d| d > 0.01 * reach)
            });
            if clear {
                break;
            }
            span[k] += out;
        }
        if !clear {
            return None;
        }
    }
    rim.reach = (span[0], span[1]);
    Some(())
}

/// The contacts at `x` of a ball grown from nothing to its full size there:
/// `Some(None)` where the faces come to leave it no room on the way, and
/// `None` where that cannot be told.
pub(super) fn widened(rim: &Rim, size: Size, x: f64) -> Option<Option<[(f64, f64); 2]>> {
    let Size::Ball(full) = size.here(rim, x)? else {
        return None;
    };
    const LEAST: f64 = 1.0e-7;
    let (mut share, mut stride) = (0.02, 0.05);
    let first = Size::Ball(share * full);
    let mut uv = solve(rim, first, 0.0, x, opening(rim, first, x)?)?.uv;
    while share < 1.0 {
        let next = (share + stride).min(1.0);
        let seen = solve(rim, Size::Ball(next * full), 0.0, x, uv).filter(|station| {
            // A long way for a short step is another root.
            [0, 1].into_iter().all(|side| {
                let was = rim.sides[side].partials(uv[side]).map(|(p, _, _)| p);
                was.is_some_and(|was| {
                    let moved = (station.contacts[side] - was).norm();
                    moved <= 40.0 * (next - share).sqrt() * full
                })
            })
        });
        match seen {
            Some(station) => {
                (share, uv) = (next, station.uv);
                stride = (2.0 * stride).min(0.05);
            }
            None if stride < LEAST => return Some(None),
            None => stride *= 0.25,
        }
    }
    Some(Some(uv))
}

/// Whether the ball, run on past an end of a rim that is part of a circle,
/// comes round again without ever standing clear of the face there.
pub(super) fn never_ends(rim: &Rim, size: Size) -> bool {
    const PLACES: usize = 48;
    let (Some(ends), Size::Ball(radius)) = (&rim.ends, size) else {
        return false;
    };
    let Some(turn) = rim.round() else {
        return false;
    };
    let Some(first) = opening(rim, size, 0.5) else {
        return false;
    };
    ends.iter().filter_map(|end| end.wall.as_ref()).any(|wall| {
        let mut seed = first;
        (0..=PLACES).all(|k| {
            let x = 0.5 + turn * k as f64 / PLACES as f64;
            let Some(station) = solve(rim, size, 0.0, x, seed) else {
                return false;
            };
            seed = station.uv;
            across(&station, size, 2).is_some_and(|rows| {
                [0.0, 0.25, 0.5, 0.75, 1.0].iter().any(|&v| {
                    wall.beyond(section_point(&rows, v))
                        .is_some_and(|d| d <= 1.0e-6 * radius)
                })
            })
        })
    })
}

/// Seed parameters at a place: each contact of the wedge the two tangent
/// planes make there.
fn opening(rim: &Rim, size: Size, start: f64) -> Option<[(f64, f64); 2]> {
    let (point, tangent) = rim.at(start)?;
    if rim.of_centres {
        let foot = |side: usize| ocad_topoalgo::surface_to_uv(&rim.sides[side].surface, point).ok();
        return Some([foot(0)?, foot(1)?]);
    }
    let into = [
        rim.toward_face(0, point, tangent)?,
        rim.toward_face(1, point, tangent)?,
    ];
    let back = match size.here(rim, start)? {
        Size::Setbacks(d) => d,
        Size::Conic { setback, .. } => [setback; 2],
        Size::Tapered(_) => return None,
        Size::Ball(radius) | Size::Smooth { offset: radius, .. } => {
            let half = 0.5 * into[0].dot(&into[1]).clamp(-1.0, 1.0).acos();
            let straight = radius / half.tan().max(1.0e-3);
            [folded_reach(rim, point, into, radius, straight).unwrap_or(straight); 2]
        }
    };
    let uv = |side: usize| {
        ocad_topoalgo::surface_to_uv(&rim.sides[side].surface, point + into[side] * back[side]).ok()
    };
    Some([uv(0)?, uv(1)?])
}

/// How far from an edge whose faces fold back on each other a ball touches
/// them: about where they stand its breadth apart. `None` where that is
/// farther than `straight`, as between the tangent planes.
fn folded_reach(
    rim: &Rim,
    point: Point3<f64>,
    into: [Vector3<f64>; 2],
    radius: f64,
    straight: f64,
) -> Option<f64> {
    if into[0].dot(&into[1]) < 0.99 {
        return None;
    }
    let gap = |far: f64| {
        let feet = [0, 1].map(|side| rim.sides[side].at_foot(point + into[side] * far));
        feet[0].zip(feet[1]).map(|(a, b)| (a - b).norm())
    };
    let (mut near, mut far) = (0.0, radius);
    while gap(far)? < 2.0 * radius {
        (near, far) = (far, 1.5 * far);
        if far > straight {
            return None;
        }
    }
    for _ in 0..20 {
        let middle = 0.5 * (near + far);
        if gap(middle)? < 2.0 * radius {
            near = middle;
        } else {
            far = middle;
        }
    }
    Some(far)
}

fn between(a: &Station, b: &Station, x: f64) -> [(f64, f64); 2] {
    let f = (x - a.x) / (b.x - a.x);
    let mix = |p: (f64, f64), q: (f64, f64)| (p.0 + (q.0 - p.0) * f, p.1 + (q.1 - p.1) * f);
    [mix(a.uv[0], b.uv[0]), mix(a.uv[1], b.uv[1])]
}

/// The contacts of the section at `x`.
pub(super) fn contacts_at(rim: &Rim, size: Size, x: f64) -> Option<[Point3<f64>; 2]> {
    solve(rim, size, 0.0, x, opening(rim, size, x)?).map(|station| station.contacts)
}

/// The centre of the ball that touches both sides in the plane through
/// `point` square to `along`.
pub(super) fn ball_beside(
    sides: &[classify::Side; 2],
    point: Point3<f64>,
    along: Vector3<f64>,
    reach: f64,
) -> Option<Point3<f64>> {
    let normal = |side: &classify::Side, q: Point3<f64>| {
        let uv = ocad_topoalgo::surface_to_uv(&side.surface, q).ok()?;
        Some((side.partials(uv)?.0, side.normal(uv)?))
    };
    let (a, b) = (normal(&sides[0], point)?.1, normal(&sides[1], point)?.1);
    let mut q = point + (a + b) * (reach / (1.0 + a.dot(&b)));
    for _ in 0..50 {
        let ((p, a), (r, b)) = (normal(&sides[0], q)?, normal(&sides[1], q)?);
        let rows = nalgebra::Matrix3::from_rows(&[a.transpose(), b.transpose(), along.transpose()]);
        let rest = Vector3::new(
            reach - (q - p).dot(&a),
            reach - (q - r).dot(&b),
            (point - q).dot(&along),
        );
        let moved = rows.lu().solve(&rest)?;
        q += moved;
        if moved.norm() < 1.0e-13 * (1.0 + q.coords.norm()) {
            return Some(q);
        }
    }
    None
}

/// The section [`solve`] finds from `seed` if its ball touches the faces on
/// their side of the edge, or else the one found by way of its centre: where
/// a contact passes a pole, steps in the parameters lead to another ball.
fn settled(rim: &Rim, size: Size, start: f64, x: f64, seed: [(f64, f64); 2]) -> Option<Station> {
    let found = solve(rim, size, start, x, seed);
    let kept = |q: &Station| rim.of_centres || stands_in(rim, start, q);
    if found.as_ref().is_some_and(kept) {
        return found;
    }
    let by_centre = || {
        let Size::Ball(radius) = size.here(rim, start + x)? else {
            return None;
        };
        let (point, tangent) = rim.at(start + x)?;
        let reach = if rim.convex { -radius } else { radius };
        let center = ball_beside(&rim.sides, point, tangent, reach)?;
        let mut uv = seed;
        let mut contacts = [point; 2];
        for side in 0..2 {
            let face = &rim.sides[side];
            let on = |p: Point3<f64>| ocad_topoalgo::surface_to_uv(&face.surface, p).ok();
            let contact = center - face.normal(on(center)?)? * reach;
            uv[side] = unrolled(&face.surface, on(contact)?, seed[side]);
            contacts[side] = face.partials(uv[side])?.0;
            if (contacts[side] - contact).norm() > 1.0e-9 * (1.0 + contact.coords.norm()) {
                return None;
            }
        }
        let station = Station {
            x,
            edge_point: point,
            uv,
            contacts,
            center,
            bends: [Vector3::zeros(); 2],
        };
        kept(&station).then_some(station)
    };
    by_centre().or(found)
}

/// The section `x` turns past `start`, by Newton from `seed`.
fn solve(rim: &Rim, size: Size, start: f64, x: f64, seed: [(f64, f64); 2]) -> Option<Station> {
    let (point, tangent) = rim.at(start + x)?;
    let mut uv = seed;
    let sides = &rim.sides;
    let size = size.here(rim, start + x)?;
    let mut bends = [Vector3::zeros(); 2];
    let (contacts, center) = match size {
        Size::Tapered(_) => return None,
        Size::Ball(radius) | Size::Smooth { offset: radius, .. } => {
            let reach = if rim.convex { -radius } else { radius };
            let mut best = f64::INFINITY;
            let mut stalled = 0;
            for _ in 0..60 {
                let [a, b] = [
                    offset_partials(&sides[0], uv[0], reach)?,
                    offset_partials(&sides[1], uv[1], reach)?,
                ];
                let gap = a.0 - b.0;
                let residual = Vector4::new(gap.x, gap.y, gap.z, (a.0 - point).dot(&tangent));
                let size = residual.norm();
                if size <= 1.0e-15 * (1.0 + point.coords.norm()) {
                    break;
                }
                stalled = if size < 0.5 * best { 0 } else { stalled + 1 };
                best = best.min(size);
                if stalled > 3 && best <= 1.0e-11 * (1.0 + point.coords.norm() + radius) {
                    break;
                }
                let matrix = Matrix4::new(
                    a.1.x,
                    a.2.x,
                    -b.1.x,
                    -b.2.x, //
                    a.1.y,
                    a.2.y,
                    -b.1.y,
                    -b.2.y, //
                    a.1.z,
                    a.2.z,
                    -b.1.z,
                    -b.2.z, //
                    tangent.dot(&a.1),
                    tangent.dot(&a.2),
                    0.0,
                    0.0,
                );
                let step = matrix.lu().solve(&-residual)?;
                let moved = (a.1 * step[0] + a.2 * step[1])
                    .norm()
                    .max((b.1 * step[2] + b.2 * step[3]).norm());
                let f = (radius / moved).min(1.0);
                uv[0] = (uv[0].0 + step[0] * f, uv[0].1 + step[1] * f);
                uv[1] = (uv[1].0 + step[2] * f, uv[1].1 + step[3] * f);
            }
            let a = offset_partials(&sides[0], uv[0], reach)?.0;
            let b = offset_partials(&sides[1], uv[1], reach)?.0;
            let slack = 1.0e-10 * (1.0 + point.coords.norm() + radius);
            if (a - b).norm() > slack || (a - point).dot(&tangent).abs() > slack {
                return None;
            }
            let contacts = [sides[0].partials(uv[0])?.0, sides[1].partials(uv[1])?.0];
            let hub = if matches!(size, Size::Smooth { .. }) {
                tangents_corner(sides, uv, contacts, tangent)?
            } else {
                nalgebra::center(&a, &b)
            };
            if matches!(size, Size::Smooth { .. }) {
                bends = [
                    bend(&sides[0], uv[0], tangent)?,
                    bend(&sides[1], uv[1], tangent)?,
                ];
            }
            (contacts, hub)
        }
        Size::Setbacks(_) | Size::Conic { .. } => {
            let distances = match size {
                Size::Setbacks(distances) => distances,
                _ => [size.reach(); 2],
            };
            let mut contacts = [point; 2];
            for side in 0..2 {
                let d = distances[side];
                let slack = 1.0e-10 * (1.0 + point.coords.norm() + d);
                let mut miss = f64::INFINITY;
                for _ in 0..60 {
                    let (p, du, dv) = sides[side].partials(uv[side])?;
                    let arm = p - point;
                    let (f, g) = (arm.dot(&tangent), 0.5 * (arm.norm_squared() / d - d));
                    let now = f.hypot(g);
                    if now >= miss && now <= slack {
                        break;
                    }
                    miss = now;
                    let (fu, fv) = (du.dot(&tangent), dv.dot(&tangent));
                    let (gu, gv) = (arm.dot(&du) / d, arm.dot(&dv) / d);
                    let det = fu * gv - fv * gu;
                    if det.abs() <= 1.0e-14 * (du.norm() * dv.norm()) {
                        return None;
                    }
                    let (su, sv) = ((fv * g - gv * f) / det, (gu * f - fu * g) / det);
                    let limit = (d / (du * su + dv * sv).norm()).min(1.0);
                    uv[side] = (uv[side].0 + su * limit, uv[side].1 + sv * limit);
                }
                contacts[side] = sides[side].partials(uv[side])?.0;
                let arm = contacts[side] - point;
                if arm.dot(&tangent).abs() > slack || (arm.norm() - d).abs() > slack {
                    return None;
                }
            }
            let hub = if matches!(size, Size::Conic { .. }) {
                tangents_corner(sides, uv, contacts, tangent)?
            } else {
                nalgebra::center(&contacts[0], &contacts[1])
            };
            (contacts, hub)
        }
    };
    Some(Station {
        x,
        edge_point: point,
        uv,
        contacts,
        center,
        bends,
    })
}

/// The thumbweight at which the smooth section between `a` and `b`, with its
/// corner at `apex`, has the radius of curvature `center` at its middle.
fn thumbweight(apex: Point3<f64>, a: Point3<f64>, b: Point3<f64>, center: f64) -> Option<f64> {
    let scale = (b - a).norm().powi(3) / (2.0 * (a - apex).cross(&(b - apex)).norm());
    // Speed and acceleration of each leg's share at the middle.
    let radius = |w: f64| {
        let q = 1.0 - 0.5 * w;
        let speed = (1.0 - w) * (1.5 / q + 0.5 / (q * q));
        let turn = (1.0 - w) * (6.0 / (q * q) + w / (q * q * q));
        scale * speed * speed / turn
    };
    // It falls all the way, without bound below and to nothing at one.
    let (mut low, mut high) = (-1.0, 1.0);
    while radius(low) < center {
        high = low;
        low = 2.0 * low - 1.0;
        if low < -1.0e6 {
            return None;
        }
    }
    for _ in 0..60 {
        let w = 0.5 * (low + high);
        if radius(w) > center {
            low = w;
        } else {
            high = w;
        }
    }
    Some(0.5 * (low + high))
}

/// The smooth section `apex + f (1 - p)(a - apex) + (1 - f) q (b - apex)`
/// with `f = (1-t)^3 / ((1-t)^3 + t^3)`, `p = t / (1 - w + w t)` and
/// `q = t (1 - w) / (1 - w t)`, over its common denominator.
/// Its third control from either end is moved off the leg for the section to
/// start with the curvature `bends` gives there.
fn smooth_section(
    apex: Point3<f64>,
    [a, b]: [Point3<f64>; 2],
    bends: [Vector3<f64>; 2],
    w: f64,
) -> Vec<Vector4<f64>> {
    let rest = 1.0 - w;
    let middle = 0.2 * (1.0 + rest * rest);
    let weights = [rest, middle, 0.1 * rest, 0.1 * rest, middle, rest];
    // Each leg's share: all of the first control, a fifth of a factor on.
    let near = [rest, 0.2 * rest * rest];
    let (toward_a, toward_b) = (a - apex, b - apex);
    let mut rows: Vec<Vector4<f64>> = weights
        .iter()
        .map(|&w| Vector4::new(apex.x * w, apex.y * w, apex.z * w, w))
        .collect();
    for (k, share) in near.into_iter().enumerate() {
        rows[k] += (toward_a * share).push(0.0);
        rows[5 - k] += (toward_b * share).push(0.0);
    }
    // A degree five curve bends at its end by `4/5 w0 w2 / w1²` times its
    // third control's height over the square of its first leg.
    let first_leg = 1.0 - near[1] / middle;
    let lift = 1.25 * middle * middle / rest * first_leg * first_leg;
    rows[2] += (bends[0] * (lift * toward_a.norm_squared())).push(0.0);
    rows[3] += (bends[1] * (lift * toward_b.norm_squared())).push(0.0);
    rows
}

/// Where the faces' tangents at two contacts cross, in the plane square to
/// the edge.
fn tangents_corner(
    sides: &[classify::Side; 2],
    uv: [(f64, f64); 2],
    contacts: [Point3<f64>; 2],
    tangent: Vector3<f64>,
) -> Option<Point3<f64>> {
    let along = |side: usize| {
        let normal = sides[side].normal(uv[side])?;
        normal.cross(&tangent).try_normalize(1.0e-9)
    };
    let (a, b) = (along(0)?, along(1)?);
    let turn = a.cross(&b).dot(&tangent);
    if turn.abs() < 1.0e-6 {
        return None;
    }
    let s = (contacts[1] - contacts[0]).cross(&b).dot(&tangent) / turn;
    Some(contacts[0] + a * s)
}

/// The curvature, square to the way there, of the line in which the plane
/// square to `tangent` cuts a side's surface. `None` where the surface's normal
/// leans out of that plane.
fn bend(side: &classify::Side, uv: (f64, f64), tangent: Vector3<f64>) -> Option<Vector3<f64>> {
    if matches!(side.surface, Surface::Plane(_)) {
        return Some(Vector3::zeros());
    }
    let normal = side.normal(uv)?;
    if normal.dot(&tangent).abs() > 1.0e-9 {
        return None;
    }
    let way = normal.cross(&tangent).try_normalize(1.0e-9)?;
    let (point, du, dv) = side.partials(uv)?;
    let moved = offset_partials(side, uv, 1.0)?;
    debug_assert!((moved.0 - point - normal).norm() < 1.0e-9);
    let (aa, ab, bb) = (du.dot(&du), du.dot(&dv), dv.dot(&dv));
    let det = aa * bb - ab * ab;
    if det <= 1.0e-14 * aa * bb {
        return None;
    }
    let (wu, wv) = (way.dot(&du), way.dot(&dv));
    let (s, t) = ((wu * bb - wv * ab) / det, (wv * aa - wu * ab) / det);
    let turn = (moved.1 - du) * s + (moved.2 - dv) * t;
    Some(normal * -turn.dot(&way))
}

/// Point and partials of a side's surface offset by `reach` along its
/// outward normal.
fn offset_partials(
    side: &classify::Side,
    uv: (f64, f64),
    reach: f64,
) -> Option<ocad_brep::SurfacePartials> {
    let (point, du, dv) = side.partials(uv)?;
    let normal = side.normal(uv)?;
    let turn = |along_u: bool| -> Option<Vector3<f64>> {
        let h = 1.0e-5 * (1.0 + if along_u { uv.0.abs() } else { uv.1.abs() });
        let at = |s: f64| {
            side.normal(if along_u {
                (uv.0 + s, uv.1)
            } else {
                (uv.0, uv.1 + s)
            })
        };
        Some((at(h)? - at(-h)?) / (2.0 * h))
    };
    Some((
        point + normal * reach,
        du + turn(true)? * reach,
        dv + turn(false)? * reach,
    ))
}

/// Where the rail crosses a spoke, nearest the rim's vertex it ends on, or
/// `None` when the spoke is no line of constant parameter.
fn spoke_crossing(rim: &Rim, size: Size, spoke: &Spoke, coarse: &[Station]) -> Option<f64> {
    let side = &rim.sides[spoke.side];
    let on_rim = ocad_topoalgo::surface_to_uv(&side.surface, rim.at(spoke.place)?.0).ok()?;
    let periods = ocad_topoalgo::projection::surface_periods(&side.surface);
    // A seam closes the parameter that runs round; the rim's own tangent
    // tells the two of a torus apart.
    let (_, du, dv) = side.partials(on_rim)?;
    let tangent = rim.at(spoke.place)?.1;
    let along = |d: Vector3<f64>| {
        d.try_normalize(1.0e-12)
            .map_or(0.0, |d| d.dot(&tangent).abs())
    };
    type Pick = fn((f64, f64)) -> f64;
    let (pick, period): (Pick, f64) =
        if periods.0 > 0.0 && (periods.1 == 0.0 || along(du) >= along(dv)) {
            (|uv| uv.0, periods.0)
        } else if periods.1 > 0.0 {
            (|uv| uv.1, periods.1)
        } else {
            return None;
        };
    // How far past the spoke, on the branch nearest it.
    let past = |station: &Station| {
        let gap = pick(station.uv[spoke.side]) - pick(on_rim);
        gap - (gap / period).round() * period
    };
    let apart = |x: f64| {
        let d = (x - spoke.place).rem_euclid(1.0);
        d.min(1.0 - d)
    };
    // A spoke that ends where the march starts crosses at a station itself,
    // where the sign of a rounding error tells nothing.
    if let Some(on) = coarse
        .iter()
        .filter(|station| past(station).abs() <= 1.0e-13 * period)
        .min_by(|a, b| apart(a.x).total_cmp(&apart(b.x)))
        && apart(on.x) <= 0.25
    {
        return Some(on.x.rem_euclid(1.0));
    }
    let k = (0..coarse.len() - 1)
        .filter(|&k| {
            let (a, b) = (past(&coarse[k]), past(&coarse[k + 1]));
            (a <= 0.0) != (b <= 0.0) && (a - b).abs() < 0.5 * period
        })
        .min_by(|&a, &b| {
            let middle = |k: usize| apart(0.5 * (coarse[k].x + coarse[k + 1].x));
            middle(a).total_cmp(&middle(b))
        })?;
    let (mut low, mut high) = (coarse[k].clone(), coarse[k + 1].clone());
    let below = past(&low) <= 0.0;
    for _ in 0..60 {
        let x = 0.5 * (low.x + high.x);
        if x <= low.x || x >= high.x {
            break;
        }
        let middle = settled(rim, size, 0.0, x, between(&low, &high, x))?;
        if (past(&middle) <= 0.0) == below {
            low = middle;
        } else {
            high = middle;
        }
    }
    Some(if past(&low).abs() < past(&high).abs() {
        low.x
    } else {
        high.x
    })
}

/// The strip of a ball that rolls on `side`'s fellow while it rides an edge
/// where `side`'s own face ends. `edge` gives the edge's point and tangent
/// over `[0, 1]`, and `seed` the other contact where the ride begins. `None`
/// where the ball cannot follow the edge.
pub(super) fn ridden(
    rim: &Rim,
    radius: f64,
    side: usize,
    edge: impl Fn(f64) -> Option<(Point3<f64>, Vector3<f64>)>,
    seed: (f64, f64),
    t: &Tolerances,
) -> Option<Strip> {
    let other = 1 - side;
    let on = &rim.sides[other];
    let reach = if rim.convex { -radius } else { radius };
    let solve = |x: f64, mut uv: (f64, f64)| -> Option<Station> {
        let (point, tangent) = edge(x)?;
        let slack = 1.0e-10 * (1.0 + point.coords.norm() + radius);
        let mut miss = f64::INFINITY;
        for _ in 0..60 {
            let (hub, du, dv) = offset_partials(on, uv, reach)?;
            let arm = hub - point;
            let f = arm.dot(&tangent);
            let g = 0.5 * (arm.norm_squared() / radius - radius);
            let now = f.hypot(g);
            if now >= miss && now <= slack {
                break;
            }
            miss = now;
            let (fu, fv) = (du.dot(&tangent), dv.dot(&tangent));
            let (gu, gv) = (arm.dot(&du) / radius, arm.dot(&dv) / radius);
            let det = fu * gv - fv * gu;
            if det.abs() <= 1.0e-14 * (du.norm() * dv.norm()) {
                return None;
            }
            let (su, sv) = ((fv * g - gv * f) / det, (gu * f - fu * g) / det);
            let limit = (0.5 * radius / (du * su + dv * sv).norm()).min(1.0);
            uv = (uv.0 + su * limit, uv.1 + sv * limit);
        }
        let center = offset_partials(on, uv, reach)?.0;
        let arm = center - point;
        if arm.dot(&tangent).abs() > slack || (arm.norm() - radius).abs() > slack {
            return None;
        }
        let mut contacts = [point; 2];
        contacts[other] = on.partials(uv)?.0;
        Some(Station {
            x,
            edge_point: point,
            uv: [uv; 2],
            contacts,
            center,
            bends: [Vector3::zeros(); 2],
        })
    };
    let mut stations = vec![solve(0.0, seed)?];
    for k in 1..=COARSE {
        let last = &stations[k - 1];
        let next = solve(k as f64 / COARSE as f64, last.uv[other])?;
        // Neither the ball nor its contact turns back.
        if k > 1 {
            let before = &stations[k - 2];
            let back = |at: fn(&Station, usize) -> Point3<f64>| {
                let (a, b, c) = (at(before, other), at(last, other), at(&next, other));
                (b - a).dot(&(c - b)) <= 0.0
            };
            if back(|s, side| s.contacts[side]) || back(|s, _| s.center) {
                return None;
            }
        }
        stations.push(next);
    }
    fit(Size::Ball(radius), false, stations, t, |a, b, x| {
        solve(x, between(a, b, x)[other])
    })
    .ok()
}

/// The arc of a ball between two places on it, about `center`.
pub(super) struct Arc {
    pub center: Point3<f64>,
    pub contacts: [Point3<f64>; 2],
}

/// The strip of the arcs `at` gives over `[0, 1]`, its first rail through
/// their first ends and its second through the others. The arcs may shrink to
/// a point where the strip starts.
pub(super) fn arcs_strip(
    radius: f64,
    at: impl Fn(f64) -> Option<Arc>,
    t: &Tolerances,
) -> Option<Strip> {
    let station = |x: f64| {
        let arc = at(x)?;
        Some(Station {
            x,
            edge_point: arc.center,
            uv: [(0.0, 0.0); 2],
            contacts: arc.contacts,
            center: arc.center,
            bends: [Vector3::zeros(); 2],
        })
    };
    let stations = (0..=COARSE)
        .map(|k| station(k as f64 / COARSE as f64))
        .collect::<Option<Vec<_>>>()?;
    fit(Size::Tapered([radius; 2]), false, stations, t, |_, _, x| {
        station(x)
    })
    .ok()
}

/// Refuses a strip that folds: a contact running back against the edge.
fn check_advance(rim: &Rim, start: f64, stations: &[Station]) -> Result<(), BlendError> {
    for pair in stations.windows(2) {
        let (_, tangent) = rim
            .at(start + 0.5 * (pair[0].x + pair[1].x))
            .ok_or(BlendError::Missing)?;
        for side in 0..2 {
            if (pair[1].contacts[side] - pair[0].contacts[side]).dot(&tangent) <= 0.0 {
                return Err(BlendError::Unsupported(
                    "a blend whose edge turns more tightly than its section reaches".to_string(),
                ));
            }
        }
    }
    Ok(())
}

/// Refuses a strip that folds between two stations, where the edge turns most:
/// a stretch too short to show in their chords.
fn check_bends(rim: &Rim, size: Size, start: f64, stations: &[Station]) -> Result<(), BlendError> {
    const STEP: f64 = 1.0e-5;
    let ends = (stations[0].x, stations[stations.len() - 1].x);
    for (k, station) in stations.iter().enumerate() {
        let (before, after) = (
            &stations[k.saturating_sub(1)],
            &stations[(k + 1).min(stations.len() - 1)],
        );
        // How fast each contact runs along the edge, in parts of the edge's
        // own way.
        let advance = |x: f64, step: f64| -> Option<[f64; 2]> {
            let x = x.clamp(ends.0 + step, ends.1 - step);
            let near = |x: f64| {
                let pair = if x < station.x {
                    [before, station]
                } else {
                    [station, after]
                };
                let seed = if pair[0].x < pair[1].x {
                    between(pair[0], pair[1], x)
                } else {
                    station.uv
                };
                solve(rim, size, start, x, seed)
            };
            let (low, high) = (near(x - step)?, near(x + step)?);
            let (_, tangent) = rim.at(start + x)?;
            let run = (high.edge_point - low.edge_point).dot(&tangent);
            Some([0, 1].map(|side| (high.contacts[side] - low.contacts[side]).dot(&tangent) / run))
        };
        let Some(here) = advance(station.x, STEP) else {
            continue;
        };
        for side in 0..2 {
            if here[side] > 0.5 {
                continue;
            }
            let at = |x: f64| advance(x, STEP).map_or(f64::INFINITY, |rates| rates[side]);
            let (mut low, mut high) = (before.x, after.x);
            if at(low) < here[side] || at(high) < here[side] {
                continue;
            }
            for _ in 0..40 {
                let third = (high - low) / 3.0;
                if at(low + third) < at(high - third) {
                    high -= third;
                } else {
                    low += third;
                }
            }
            let x = 0.5 * (low + high);
            // At a slight kink the contacts step back whatever the size: there
            // the rate has no limit.
            let finer = advance(x, 0.25 * STEP).map_or(f64::INFINITY, |rates| rates[side]);
            if at(x) < 0.0 && finer < 0.0 && finer > 2.0 * at(x) - 0.5 {
                return Err(BlendError::InvalidInput(
                    "a blend whose edge turns more tightly than its section reaches".to_string(),
                ));
            }
        }
    }
    Ok(())
}

/// The section's control points across the strip, as `(w·p, w)`: one
/// rational arc, or two when the section turns far.
fn across(station: &Station, size: Size, arcs: usize) -> Option<Vec<Vector4<f64>>> {
    let lift = |p: Point3<f64>, w: f64| Vector4::new(p.x * w, p.y * w, p.z * w, w);
    let [a, b] = station.contacts;
    let radius = match size {
        Size::Ball(radius) => radius,
        Size::Tapered(_) => (a - station.center).norm(),
        Size::Setbacks(_) => return Some(vec![lift(a, 1.0), lift(b, 1.0)]),
        Size::Smooth { center, .. } => {
            let w = thumbweight(station.center, a, b, center)?;
            return Some(smooth_section(station.center, [a, b], station.bends, w));
        }
        Size::Conic { rho, .. } => {
            let w = rho / (1.0 - rho);
            return Some(vec![lift(a, 1.0), lift(station.center, w), lift(b, 1.0)]);
        }
    };
    let (from, to) = (
        (a - station.center).try_normalize(1.0e-12)?,
        (b - station.center).try_normalize(1.0e-12)?,
    );
    let middle = (from + to).try_normalize(1.0e-9)?;
    let stops: Vec<Vector3<f64>> = if arcs == 1 {
        vec![from, to]
    } else {
        vec![from, middle, to]
    };
    let mut rows = vec![lift(a, 1.0)];
    for (k, pair) in stops.windows(2).enumerate() {
        let toward = (pair[0] + pair[1]).try_normalize(1.0e-9)?;
        let w = toward.dot(&pair[0]);
        rows.push(lift(station.center + toward * (radius / w), w));
        rows.push(if k + 2 == stops.len() {
            lift(b, 1.0)
        } else {
            lift(station.center + pair[1] * radius, 1.0)
        });
    }
    Some(rows)
}

/// The point at `v` of a section given by [`across`].
fn section_point(rows: &[Vector4<f64>], v: f64) -> Point3<f64> {
    let mixed = if rows.len() != 3 && rows.len() != 5 {
        let mut row = rows.to_vec();
        while row.len() > 1 {
            row = row
                .windows(2)
                .map(|p| p[0] * (1.0 - v) + p[1] * v)
                .collect();
        }
        row[0]
    } else {
        let arcs = (rows.len() - 1) / 2;
        let k = ((v * arcs as f64) as usize).min(arcs - 1);
        let s = v * arcs as f64 - k as f64;
        rows[2 * k] * ((1.0 - s) * (1.0 - s))
            + rows[2 * k + 1] * (2.0 * s * (1.0 - s))
            + rows[2 * k + 2] * (s * s)
    };
    Point3::from(mixed.xyz() / mixed.w)
}

/// Interpolates the stations, adding more where the strip misses the exact
/// section between two of them.
fn fit(
    size: Size,
    closed: bool,
    mut stations: Vec<Station>,
    t: &Tolerances,
    solve: impl Fn(&Station, &Station, f64) -> Option<Station>,
) -> Result<Strip, BlendError> {
    let widest = stations
        .iter()
        .map(|s| (s.contacts[0] - s.center).angle(&(s.contacts[1] - s.center)))
        .fold(0.0, f64::max);
    let round = matches!(size, Size::Ball(_) | Size::Tapered(_));
    let arcs = if round && widest > std::f64::consts::FRAC_PI_2 {
        2
    } else {
        1
    };
    let reach = size.reach();
    // The rails bound the shrunk faces, so the checker holds their distance
    // from the faces to the tolerance of a point on a face.
    let target = 1.0e-10 * (1.0 + reach);
    let mut middles: BTreeMap<u64, Station> = BTreeMap::new();
    loop {
        let (surface, rails, seam) = interpolate(&stations, size, arcs, closed)?;
        let mut error = 0.0_f64;
        let mut added = Vec::new();
        for pair in stations.windows(2) {
            let x = 0.5 * (pair[0].x + pair[1].x);
            let middle = match middles.get(&x.to_bits()) {
                Some(middle) => middle.clone(),
                None => {
                    let middle = solve(&pair[0], &pair[1], x).ok_or_else(|| {
                        BlendError::Degenerate("the blend section was lost".to_string())
                    })?;
                    middles.insert(x.to_bits(), middle.clone());
                    middle
                }
            };
            let rows = across(&middle, size, arcs).ok_or(BlendError::Missing)?;
            let mut miss = 0.0_f64;
            for v in [0.0, 0.3, 0.7, 1.0] {
                // The edge's tangent is less exact than its points, so a
                // section can stand a little further along: that slides
                // within the strip and is no error of it. A strip that comes
                // down to a point has no way on there.
                let (p, along, _) = surface
                    .point_and_derivatives(x, v)
                    .map_err(|_| BlendError::Missing)?;
                let off = p - section_point(&rows, v);
                let along = along.try_normalize(1.0e-12).unwrap_or_default();
                miss = miss.max((off - along * off.dot(&along)).norm());
            }
            error = error.max(miss);
            if miss > target {
                added.push(middle);
            }
        }
        if added.is_empty() || stations.len() + added.len() > LIMIT {
            if error > t.linear {
                return Err(BlendError::Degenerate(
                    "the blend strip does not settle on its sections".to_string(),
                ));
            }
            return Ok(Strip {
                stations,
                surface,
                rails,
                seam,
                crossings: Vec::new(),
                error,
                flat: !round,
                arcs,
            });
        }
        stations.extend(added);
        stations.sort_by(|a, b| a.x.total_cmp(&b.x));
    }
}

/// The strip's surface, its rails and its first section, through `stations`.
fn interpolate(
    stations: &[Station],
    size: Size,
    arcs: usize,
    closed: bool,
) -> Result<(Surface, [Curve3; 2], Curve3), BlendError> {
    let failed = || BlendError::Degenerate("the blend strip cannot be interpolated".to_string());
    // The strip closes on itself, so its stations go on past both ends: a
    // curve through one turn alone would be free there, and stray.
    let n = stations.len() - 1;
    let wrap = WRAP.min(n);
    let turns: Vec<(usize, f64)> = if closed {
        (n - wrap..n)
            .map(|k| (k, -1.0))
            .chain((0..n).map(|k| (k, 0.0)))
            .chain((0..=wrap).map(|k| (k, 1.0)))
            .collect()
    } else {
        (0..=n).map(|k| (k, 0.0)).collect()
    };
    let (places, params): (Vec<usize>, Vec<f64>) = turns
        .into_iter()
        .map(|(k, turn)| (k, stations[k].x + turn))
        .unzip();
    let sections: Vec<Vec<Vector4<f64>>> = stations
        .iter()
        .map(|station| across(station, size, arcs))
        .collect::<Option<_>>()
        .ok_or_else(failed)?;
    let plain = |p: &Vector4<f64>| Vector4::new(p.x / p.w, p.y / p.w, p.z / p.w, p.w);
    let mut knots = Vec::new();
    let mut rows: Vec<Vec<Vector4<f64>>> = Vec::with_capacity(sections[0].len());
    for (k, _) in sections[0].iter().enumerate() {
        let row: Vec<Vector4<f64>> = places.iter().map(|&at| sections[at][k]).collect();
        let curve = ocad_geom::interpolate::interpolate_curve_of_degree(&row, &params, DEGREE)
            .map_err(|_| failed())?;
        if curve.controls().iter().any(|p| p.w <= 0.0) {
            return Err(failed());
        }
        let turn = BSplineCurve::try_new(
            curve.degree(),
            curve.knots().to_vec(),
            curve.controls().iter().map(plain).collect(),
        )
        .and_then(|curve| curve.segment(0.0, 1.0))
        .map_err(|_| failed())?;
        knots = turn.knots().to_vec();
        let mut row = turn.controls().to_vec();
        // Cutting the turn out rounds its ends; they are the first section.
        let last = row.len() - 1;
        row[0] = plain(&sections[0][k]);
        row[last] = plain(&sections[if closed { 0 } else { n }][k]);
        rows.push(row);
    }
    let last = knots.len() - 1;
    for k in 0..=DEGREE {
        knots[k] = 0.0;
        knots[last - k] = 1.0;
    }
    let degree = DEGREE;
    let across_degree = size.degree();
    let mut across_knots = vec![0.0; across_degree + 1];
    if arcs == 2 {
        across_knots.extend([0.5; 2]);
    }
    across_knots.extend(vec![1.0; across_degree + 1]);
    let rail = |row: &Vec<Vector4<f64>>| {
        BSplineCurve::try_new(degree, knots.clone(), row.clone())
            .map(Curve3::Spline)
            .map_err(|_| failed())
    };
    let rails = [rail(&rows[0])?, rail(&rows[rows.len() - 1])?];
    let first = sections[0].iter().map(plain).collect();
    let seam = BSplineCurve::try_new(across_degree, across_knots.clone(), first)
        .map(Curve3::Spline)
        .map_err(|_| failed())?;
    let surface =
        BSplineSurface::try_new(degree, across_degree, knots, across_knots, rows.concat())
            .map(Surface::Spline)
            .map_err(|_| failed())?;
    Ok((surface, rails, seam))
}
