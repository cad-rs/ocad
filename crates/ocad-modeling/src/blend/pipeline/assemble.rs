//! Stage 5: the result built once from the shrunk faces and the strips.

use super::classify::Rim;
use super::sections::Strip;
use super::vertices::Cut;
use super::*;
use ocad_geom::{Curve2, Line2};

/// What replaces a rim.
struct Laid {
    rails: [Rail; 2],
    across: Across,
}

/// The edges across a strip, each from the first rail to the second.
enum Across {
    /// A closed strip's seam.
    Seam(EdgeId),
    /// An open strip's start and end.
    Ends([EdgeId; 2]),
}

/// One side's rail: its vertices in the rim's direction, the first at the
/// strip's start, and the edge from each to the next.
struct Rail {
    stops: Vec<(f64, VertexId, Point3<f64>)>,
    edges: Vec<(EdgeId, (f64, f64))>,
}

impl Rail {
    fn stop(&self, x: f64) -> Option<usize> {
        self.stops.iter().position(|stop| stop.0 == x)
    }

    /// The rail's edges in the rim's direction from one stop on to another,
    /// once round when they are the same.
    fn run(&self, from: usize, to: usize) -> Vec<(EdgeId, (f64, f64))> {
        let n = self.edges.len();
        let count = if to > from { to - from } else { to + n - from };
        (0..count).map(|k| self.edges[(from + k) % n]).collect()
    }
}

/// The solid with every rim's edge replaced by its strip, or `None` where a
/// seam does not end on its rail.
pub(super) fn assemble(
    body: &Body,
    rims: &[Rim],
    strips: &[Strip],
    cuts: &[Vec<Cut>],
    t: &Tolerances,
) -> Result<Option<Body>, BlendError> {
    let mut builder = BodyBuilder::new();
    let gone: BTreeSet<VertexId> = rims
        .iter()
        .flat_map(|rim| &rim.pieces)
        .flat_map(|piece| {
            [
                body.topo().edge_start(piece.edge),
                body.topo().edge_end(piece.edge),
            ]
        })
        .flatten()
        .collect();
    let mut vertices = BTreeMap::new();
    for index in 0..body.topo().len_vertices() {
        let vertex = VertexId(index as u32);
        if gone.contains(&vertex) {
            continue;
        }
        let point = body.point(vertex).map_err(|_| BlendError::Missing)?;
        let tolerance = body.vertex_tolerance(vertex).unwrap_or(t.linear);
        vertices.insert(vertex, builder.add_vertex_with_tolerance(point, tolerance));
    }
    let mut laid = Vec::with_capacity(rims.len());
    for ((rim, strip), cuts) in rims.iter().zip(strips).zip(cuts) {
        laid.push(lay(&mut builder, rim, strip, cuts, t)?);
    }

    let mut edges = BTreeMap::new();
    for index in 0..body.topo().len_edges() {
        let edge = EdgeId(index as u32);
        if rims.iter().any(|rim| rim.has(edge)) {
            continue;
        }
        let geometry = body.edge(edge).map_err(|_| BlendError::Missing)?;
        let ends = [body.topo().edge_start(edge), body.topo().edge_end(edge)];
        let mut range = [geometry.range.0, geometry.range.1];
        let mut mapped = Vec::with_capacity(2);
        for (which, end) in ends.into_iter().enumerate() {
            let end = end.ok_or(BlendError::Missing)?;
            if let Some(&vertex) = vertices.get(&end) {
                mapped.push(vertex);
                continue;
            }
            // A seam now ends where its rail crosses it.
            let Some((vertex, target)) = rims
                .iter()
                .zip(strips)
                .zip(&laid)
                .find_map(|((rim, strip), laid)| spoke_end(rim, strip, laid, edge, end))
            else {
                return Ok(None);
            };
            let within = if rims.iter().any(|rim| rim.ends_on(edge)) {
                run_on(&geometry.curve, geometry.range, which)
            } else {
                geometry.range
            };
            let (at, off) = ocad_geom::project::curve_closest_point(
                &geometry.curve,
                (within.0.min(within.1), within.0.max(within.1)),
                target,
            )
            .map_err(|_| BlendError::Missing)?;
            let old = body.point(end).map_err(|_| BlendError::Missing)?;
            let reach = geometry
                .curve
                .point(range[which])
                .map_err(|_| BlendError::Missing)?;
            let astray = if rims.iter().any(|rim| rim.ends_on(edge)) {
                t.linear
            } else {
                10.0 * t.linear
            };
            if off > astray || (reach - old).norm() > 10.0 * match_tol(t, 1.0) {
                return Ok(None);
            }
            range[which] = at;
            mapped.push(vertex);
        }
        let added = if geometry.degenerated {
            builder.add_degenerated_edge(mapped[0], t)
        } else {
            builder.add_edge_unchecked(
                geometry.curve.clone(),
                (range[0], range[1]),
                mapped[0],
                mapped[1],
                geometry.tolerance,
            )
        };
        edges.insert(edge, added.map_err(map_build_error)?);
    }

    let mut faces = Vec::with_capacity(body.topo().len_faces());
    let mut tolerances = Vec::new();
    for index in 0..body.topo().len_faces() {
        let face = FaceId(index as u32);
        let geometry = body.face(face).map_err(|_| BlendError::Missing)?;
        let mut loops = Vec::new();
        for loop_ in body.topo().face_loops(face).ok_or(BlendError::Missing)? {
            let Some(uses) = shrunk_loop(body, face, &loop_.uses, rims, strips, &laid, &edges)
            else {
                return Ok(None);
            };
            loops.push(Loop { uses });
        }
        let kept = loops.len() == geometry.outer.len();
        let added = builder
            .add_face(geometry.surface.clone(), geometry.sense, loops, t)
            .map_err(map_build_error)?;
        if geometry.window.is_some() {
            builder
                .set_face_window(added, geometry.window)
                .map_err(map_build_error)?;
        }
        if kept && !geometry.outer.is_empty() {
            builder
                .set_face_outer(added, geometry.outer.clone())
                .map_err(map_build_error)?;
        }
        for pcurve in &geometry.pcurves {
            let trimmed = rims.iter().any(|rim| {
                rim.ends_on(pcurve.edge) || rim.spokes.iter().any(|spoke| spoke.edge == pcurve.edge)
            });
            if let (false, Some(&edge)) = (trimmed, edges.get(&pcurve.edge)) {
                builder
                    .add_face_pcurve_with_sense(
                        added,
                        edge,
                        pcurve.curve.clone(),
                        pcurve.range,
                        pcurve.sense,
                    )
                    .map_err(map_build_error)?;
            }
        }
        tolerances.push((added, geometry.tolerance));
        faces.push(added);
    }
    let mut bands = Vec::with_capacity(rims.len());
    for ((rim, strip), laid) in rims.iter().zip(strips).zip(&laid) {
        bands.push(band(&mut builder, rim, strip, laid, t)?);
    }

    let mut shells = Vec::with_capacity(body.topo().len_shells());
    for index in 0..body.topo().len_shells() {
        let old = body
            .topo()
            .shell_faces(ShellId(index as u32))
            .ok_or(BlendError::Missing)?;
        let mut uses: Vec<FaceUse> = old
            .iter()
            .map(|use_| FaceUse {
                face: faces[use_.face.0 as usize],
                sense: use_.sense,
            })
            .collect();
        for (rim, &face) in rims.iter().zip(&bands) {
            if let Some(use_) = old.iter().find(|use_| use_.face == rim.sides[0].face) {
                uses.push(FaceUse {
                    face,
                    sense: use_.sense,
                });
            }
        }
        shells.push(builder.add_shell(uses, t).map_err(map_build_error)?);
    }
    for index in 0..body.topo().len_solids() {
        let solid = body
            .solid(SolidId(index as u32))
            .map_err(|_| BlendError::Missing)?;
        let shell = |id: ShellId| {
            shells
                .get(id.0 as usize)
                .copied()
                .ok_or(BlendError::Missing)
        };
        let voids = solid
            .voids
            .iter()
            .map(|&id| shell(id))
            .collect::<Result<Vec<_>, _>>()?;
        builder
            .add_solid_with_voids(shell(solid.shell)?, voids)
            .map_err(map_build_error)?;
    }
    let mut result = builder.build();
    for (face, tolerance) in tolerances {
        let _ = result.set_face_tolerance(face, tolerance);
    }
    Ok(Some(result))
}

/// An edge's range with its end `which` run on along the edge's own curve: a
/// strip that fills a corner ends past the vertex, not before it.
fn run_on(curve: &Curve3, range: (f64, f64), which: usize) -> (f64, f64) {
    let span = range.1 - range.0;
    let more = match curve {
        Curve3::Line(_) => span,
        // Short of coming round to the edge's other end.
        Curve3::Circle(_) | Curve3::Ellipse(_) => {
            let left = 0.5 * (std::f64::consts::TAU - span.abs()).max(0.0);
            span.signum() * left.min(span.abs())
        }
        _ => 0.0,
    };
    if which == 0 {
        (range.0 - more, range.1)
    } else {
        (range.0, range.1 + more)
    }
}

/// Where a spoke of the rim, or an edge its end cuts short, ends now.
fn spoke_end(
    rim: &Rim,
    strip: &Strip,
    laid: &Laid,
    edge: EdgeId,
    vertex: VertexId,
) -> Option<(VertexId, Point3<f64>)> {
    for (k, end) in rim.ends.iter().flatten().enumerate() {
        if end.vertex == vertex
            && let Some(side) = end.edges.iter().position(|&e| e == edge)
        {
            let stop = laid.rails[side].stops[k];
            return Some((stop.1, stop.2));
        }
    }
    let k = rim
        .spokes
        .iter()
        .position(|spoke| spoke.edge == edge && spoke.vertex == vertex)?;
    let rail = &laid.rails[rim.spokes[k].side];
    let stop = rail.stops[rail.stop(strip.crossings[k])?];
    Some((stop.1, stop.2))
}

/// A loop with each run of a rim's edges replaced by the rail between the
/// spokes the run lies between.
fn shrunk_loop(
    body: &Body,
    face: FaceId,
    uses: &[EdgeUse],
    rims: &[Rim],
    strips: &[Strip],
    laid: &[Laid],
    edges: &BTreeMap<EdgeId, EdgeId>,
) -> Option<Vec<EdgeUse>> {
    let rim_of = |use_: &EdgeUse| rims.iter().position(|rim| rim.has(use_.edge));
    let n = uses.len();
    // Start where no run is cut in two.
    let first = (0..n).find(|&k| rim_of(&uses[k]).is_none());
    let turned: Vec<EdgeUse> = (0..n).map(|k| uses[(first.unwrap_or(0) + k) % n]).collect();
    let mut out = Vec::with_capacity(n);
    let mut k = 0;
    while k < n {
        let Some(r) = rim_of(&turned[k]) else {
            out.push(EdgeUse {
                edge: *edges.get(&turned[k].edge)?,
                sense: turned[k].sense,
            });
            // Round an end face, the strip's end comes between the two edges
            // it cuts short.
            let corner = head(body, &turned[k])?;
            for (rim, laid) in rims.iter().zip(laid) {
                let ends = rim.ends.iter().flatten().enumerate();
                for (which, end) in ends {
                    if end.face != face || end.vertex != corner {
                        continue;
                    }
                    let Across::Ends(across) = &laid.across else {
                        return None;
                    };
                    out.push(EdgeUse {
                        edge: across[which],
                        sense: Sense::from_bool(end.edges[0] == turned[k].edge),
                    });
                }
            }
            k += 1;
            continue;
        };
        let mut end = k + 1;
        while end < n && rim_of(&turned[end]) == Some(r) {
            end += 1;
        }
        let side = usize::from(rims[r].sides[1].face == face);
        let sense = turned[k].sense;
        let rail = &laid[r].rails[side];
        let run = if first.is_none() {
            rail.run(0, 0)
        } else {
            let (from, to) = (tail(body, &turned[k])?, head(body, &turned[end - 1])?);
            let stop = |vertex: VertexId| {
                if let Some(ends) = &rims[r].ends {
                    return ends.iter().position(|end| end.vertex == vertex);
                }
                let k = rims[r]
                    .spokes
                    .iter()
                    .position(|spoke| spoke.side == side && spoke.vertex == vertex)?;
                rail.stop(strips[r].crossings[k])
            };
            let (from, to) = (stop(from)?, stop(to)?);
            if sense.is_forward() {
                rail.run(from, to)
            } else {
                rail.run(to, from)
            }
        };
        out.extend(rail_uses(&run, sense));
        k = end;
    }
    Some(out)
}

fn tail(body: &Body, use_: &EdgeUse) -> Option<VertexId> {
    if use_.sense.is_forward() {
        body.topo().edge_start(use_.edge)
    } else {
        body.topo().edge_end(use_.edge)
    }
}

fn head(body: &Body, use_: &EdgeUse) -> Option<VertexId> {
    if use_.sense.is_forward() {
        body.topo().edge_end(use_.edge)
    } else {
        body.topo().edge_start(use_.edge)
    }
}

/// Adds a strip's vertices, rail edges and seam.
fn lay(
    builder: &mut BodyBuilder,
    rim: &Rim,
    strip: &Strip,
    cuts: &[Cut],
    t: &Tolerances,
) -> Result<Laid, BlendError> {
    let tolerance = t.linear.max(strip.error);
    if let [start, end] = cuts {
        return lay_open(builder, strip, [start, end], tolerance);
    }
    let mut rails = Vec::with_capacity(2);
    for side in 0..2 {
        let mut places: Vec<f64> = rim
            .spokes
            .iter()
            .zip(&strip.crossings)
            .filter_map(|(spoke, &x)| (spoke.side == side).then_some(x))
            .chain([0.0])
            .collect();
        places.sort_by(f64::total_cmp);
        places.dedup();
        let mut stops = Vec::with_capacity(places.len());
        for x in places {
            let point = strip.rails[side]
                .point(x)
                .map_err(|_| BlendError::Missing)?;
            stops.push((
                x,
                builder.add_vertex_with_tolerance(point, tolerance),
                point,
            ));
        }
        let mut edges = Vec::with_capacity(stops.len());
        for (k, stop) in stops.iter().enumerate() {
            let next = stops.get(k + 1);
            let range = (stop.0, next.map_or(1.0, |next| next.0));
            let edge = builder
                .add_edge_unchecked(
                    strip.rails[side].clone(),
                    range,
                    stop.1,
                    next.unwrap_or(&stops[0]).1,
                    tolerance,
                )
                .map_err(map_build_error)?;
            edges.push((edge, range));
        }
        rails.push(Rail { stops, edges });
    }
    let rails = <[Rail; 2]>::try_from(rails).map_err(|_| BlendError::Missing)?;
    let seam = builder
        .add_edge_unchecked(
            strip.seam.clone(),
            (0.0, 1.0),
            rails[0].stops[0].1,
            rails[1].stops[0].1,
            tolerance,
        )
        .map_err(map_build_error)?;
    Ok(Laid {
        rails,
        across: Across::Seam(seam),
    })
}

/// Adds an open strip's four corners, its rails between them and its ends.
fn lay_open(
    builder: &mut BodyBuilder,
    strip: &Strip,
    cuts: [&Cut; 2],
    tolerance: f64,
) -> Result<Laid, BlendError> {
    let mut rails = Vec::with_capacity(2);
    for (side, curve) in strip.rails.iter().enumerate() {
        let mut stops = Vec::with_capacity(2);
        for cut in cuts {
            let x = cut.rails[side];
            let point = curve.point(x).map_err(|_| BlendError::Missing)?;
            let vertex = builder.add_vertex_with_tolerance(point, tolerance);
            stops.push((x, vertex, point));
        }
        let range = (stops[0].0, stops[1].0);
        let edge = builder
            .add_edge_unchecked(curve.clone(), range, stops[0].1, stops[1].1, tolerance)
            .map_err(map_build_error)?;
        rails.push(Rail {
            stops,
            edges: vec![(edge, range)],
        });
    }
    let rails = <[Rail; 2]>::try_from(rails).map_err(|_| BlendError::Missing)?;
    let mut end = |k: usize| {
        let (from, to) = (rails[0].stops[k].1, rails[1].stops[k].1);
        builder
            .add_edge_unchecked(cuts[k].curve.clone(), (0.0, 1.0), from, to, tolerance)
            .map_err(map_build_error)
    };
    let across = Across::Ends([end(0)?, end(1)?]);
    Ok(Laid { rails, across })
}

fn rail_uses(rail: &[(EdgeId, (f64, f64))], sense: Sense) -> Vec<EdgeUse> {
    let mut uses: Vec<EdgeUse> = rail
        .iter()
        .map(|&(edge, _)| EdgeUse { edge, sense })
        .collect();
    if !sense.is_forward() {
        uses.reverse();
    }
    uses
}

/// Adds the strip's face, its outward side the one its two faces share.
fn band(
    builder: &mut BodyBuilder,
    rim: &Rim,
    strip: &Strip,
    laid: &Laid,
    t: &Tolerances,
) -> Result<FaceId, BlendError> {
    // The edges across where the first rail's run comes to, and goes from.
    let [to, from] = match laid.across {
        Across::Seam(seam) => [seam, seam],
        Across::Ends([start, end]) if rim.sides[0].sense.is_forward() => [start, end],
        Across::Ends([start, end]) => [end, start],
    };
    let mut uses = rail_uses(&laid.rails[0].edges, rim.sides[0].sense.flipped());
    uses.push(EdgeUse {
        edge: to,
        sense: Sense::Forward,
    });
    uses.extend(rail_uses(
        &laid.rails[1].edges,
        rim.sides[1].sense.flipped(),
    ));
    uses.push(EdgeUse {
        edge: from,
        sense: Sense::Reversed,
    });
    let station = &strip.stations[strip.stations.len() / 2];
    let (_, du, dv) = strip
        .surface
        .point_and_derivatives(station.x, 0.5)
        .map_err(|_| BlendError::Missing)?;
    let shared = rim.sides[0]
        .normal(station.uv[0])
        .zip(rim.sides[1].normal(station.uv[1]))
        .map(|(a, b)| a + b)
        .ok_or(BlendError::Missing)?;
    let sense = du.cross(&dv).dot(&shared) >= 0.0;
    let face = builder
        .add_face(strip.surface.clone(), sense, vec![Loop { uses }], t)
        .map_err(map_build_error)?;
    let mut line = |edge: EdgeId, from: [f64; 2], along: [f64; 2], range, sense| {
        let line = Line2::try_new(from.into(), along.into())
            .map_err(|_| BlendError::Missing)
            .map(Curve2::Line)?;
        builder
            .add_face_pcurve_with_sense(face, edge, line, range, sense)
            .map_err(map_build_error)
    };
    for (side, v) in [(0, 0.0), (1, 1.0)] {
        for &(edge, range) in &laid.rails[side].edges {
            line(edge, [0.0, v], [1.0, 0.0], range, None)?;
        }
    }
    // The first rail, run forward, comes to the seam from its far end.
    let far = if rim.sides[0].sense.is_forward() {
        0.0
    } else {
        1.0
    };
    let Across::Seam(seam) = laid.across else {
        return Ok(face);
    };
    line(
        seam,
        [far, 0.0],
        [0.0, 1.0],
        (0.0, 1.0),
        Some(Sense::Forward),
    )?;
    line(
        seam,
        [1.0 - far, 0.0],
        [0.0, 1.0],
        (0.0, 1.0),
        Some(Sense::Reversed),
    )?;
    Ok(face)
}
