//! Stage 5: the result built once from the shrunk faces and the strips.

use super::bites::{Bite, Way};
use super::classify::Rim;
use super::sections::{Size, Strip};
use super::vertices::Cut;
use super::*;
use ocad_geom::{Curve2, Line2};

/// What replaces a rim.
struct Laid {
    rails: [Rail; 2],
    across: Across,
    bites: Vec<Bitten>,
}

/// The edges round a bite cut out, from its first place on the rail to its
/// second, and the vertices they join, those two among them. A ridden bite has
/// no such edges, only those two.
struct Bitten {
    vertices: Vec<VertexId>,
    edges: Vec<EdgeId>,
    /// The sections a ride begins and ends with.
    sections: Option<[EdgeId; 2]>,
}

impl Bitten {
    /// The uses that lead round the bite between two of its vertices.
    fn way(&self, from: VertexId, to: VertexId) -> Option<Vec<EdgeUse>> {
        let place = |vertex| self.vertices.iter().position(|&v| v == vertex);
        let (from, to) = (place(from)?, place(to)?);
        let along = |range: std::ops::Range<usize>, sense| {
            range.map(move |k| (k, sense)).collect::<Vec<_>>()
        };
        let mut steps = along(from.min(to)..from.max(to), Sense::from_bool(from < to));
        if from > to {
            steps.reverse();
        }
        let edge = |(k, sense): (usize, Sense)| EdgeUse {
            edge: self.edges[k],
            sense,
        };
        Some(steps.into_iter().map(edge).collect())
    }
}

/// The edges across a strip, each from the first rail to the second.
enum Across {
    /// A closed strip's seam.
    Seam(EdgeId),
    /// An open strip's start and end, and whether each runs the other way.
    Ends([(EdgeId, bool); 2]),
}

/// One side's rail: its vertices in the rim's direction, the first at the
/// strip's start, and the edge from each to the next.
struct Rail {
    stops: Vec<(f64, VertexId, Point3<f64>)>,
    edges: Vec<Stretch>,
}

/// What leads from one stop of a rail to the next.
#[derive(Clone, Copy)]
enum Stretch {
    Edge(EdgeId, (f64, f64)),
    /// Nothing of the rail, but the way round this bite.
    Bite(usize),
}

impl Rail {
    fn stop(&self, x: f64) -> Option<usize> {
        self.stops.iter().position(|stop| stop.0 == x)
    }

    /// The stop at an open rail's start or end.
    fn end(&self, which: usize) -> usize {
        which * (self.stops.len() - 1)
    }

    /// The rail's edges in the rim's direction from one stop on to another,
    /// once round when they are the same.
    fn run(&self, from: usize, to: usize) -> Vec<Stretch> {
        let n = self.edges.len();
        let count = if to > from { to - from } else { to + n - from };
        (0..count).map(|k| self.edges[(from + k) % n]).collect()
    }
}

/// The solid with every rim's edge replaced by its strip, or `None` where a
/// seam does not end on its rail.
pub(super) fn assemble(
    body: &Body,
    (rims, sizes): (&[Rim], &[Size]),
    strips: &[Strip],
    cuts: &[Vec<Cut>],
    bites: &[Vec<Bite>],
    t: &Tolerances,
) -> Result<Option<Body>, BlendError> {
    let mut builder = BodyBuilder::new();
    let stays = |vertex: &VertexId| {
        let mut ends = rims.iter().flat_map(|rim| rim.ends.iter().flatten());
        ends.any(|end| end.vertex == *vertex && end.wall.is_none())
    };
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
        .filter(|vertex| !stays(vertex))
        .chain(
            bites
                .iter()
                .flatten()
                .filter_map(Bite::cutout)
                .flat_map(|cutout| cutout.gone.clone()),
        )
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
    let mut laid: Vec<Laid> = Vec::with_capacity(rims.len());
    for (((rim, strip), cuts), (bites, &size)) in rims
        .iter()
        .zip(strips)
        .zip(cuts)
        .zip(bites.iter().zip(sizes))
    {
        let given = [0, 1].map(|which| {
            let end = &rim.ends.as_ref()?[which];
            if let Some(((r, k), flipped)) = cuts[which].shared {
                let theirs: &Laid = &laid[r];
                let Across::Ends(across) = &theirs.across else {
                    return None;
                };
                let corners = [0, 1].map(|side: usize| {
                    let rail = &theirs.rails[if flipped { 1 - side } else { side }];
                    rail.stops[rail.end(k)].1
                });
                return Some((corners, Some((across[k].0, across[k].1 != flipped))));
            }
            let wall = end.wall.as_ref();
            wall.is_none().then(|| ([vertices[&end.vertex]; 2], None))
        });
        let ends = (&cuts[..], given);
        let Some(lay) = lay(&mut builder, rim, (strip, size), ends, bites, t)? else {
            return Ok(None);
        };
        laid.push(lay);
    }
    let bitten: Vec<(&Bite, &Bitten)> = bites
        .iter()
        .zip(&laid)
        .flat_map(|(bites, laid)| bites.iter().zip(&laid.bites))
        .collect();

    let mut edges: BTreeMap<EdgeId, Vec<Step>> = BTreeMap::new();
    for index in 0..body.topo().len_edges() {
        let edge = EdgeId(index as u32);
        if rims.iter().any(|rim| rim.has(edge)) {
            continue;
        }
        let geometry = body.edge(edge).map_err(|_| BlendError::Missing)?;
        let ends = [body.topo().edge_start(edge), body.topo().edge_end(edge)];
        let of = |(_, (bite, _)): &(usize, &(&Bite, &Bitten))| bite.parts.contains_key(&edge);
        if let Some((k, (bite, round))) = bitten.iter().enumerate().find(of) {
            let mut steps = Vec::new();
            for part in &bite.parts[&edge] {
                if part.inside && bite.ride().is_none() {
                    steps.push(Step::Round(k));
                    continue;
                }
                let mut mapped = Vec::with_capacity(2);
                for (place, end) in part.ends.into_iter().zip(ends) {
                    let last = round.vertices.len() - 1;
                    let vertex = match place {
                        Some(place) => Some(round.vertices[place * last]),
                        None => end.and_then(|end| vertices.get(&end).copied()),
                    };
                    let Some(vertex) = vertex else {
                        return Ok(None);
                    };
                    mapped.push(vertex);
                }
                let [from, to] = mapped[..] else {
                    return Ok(None);
                };
                let added = builder
                    .add_edge_unchecked(
                        geometry.curve.clone(),
                        part.range,
                        from,
                        to,
                        geometry.tolerance,
                    )
                    .map_err(map_build_error)?;
                steps.push(if part.inside {
                    Step::Ridden(added, [from, to])
                } else {
                    Step::Edge(added, [from, to])
                });
            }
            edges.insert(edge, steps);
            continue;
        }
        let mut range = [geometry.range.0, geometry.range.1];
        let mut mapped = Vec::with_capacity(2);
        for (which, end) in ends.into_iter().enumerate() {
            let end = end.ok_or(BlendError::Missing)?;
            if let Some(&vertex) = vertices.get(&end) {
                mapped.push(vertex);
                continue;
            }
            let shortened = bitten.iter().find_map(|(bite, round)| {
                let of = |spoke: &(EdgeId, VertexId, f64, f64)| spoke.0 == edge && spoke.1 == end;
                let spokes = &bite.cutout()?.spokes;
                let k = spokes.iter().position(of)?;
                Some((round.vertices[k + 1], spokes[k].2))
            });
            if let Some((vertex, at)) = shortened {
                range[which] = at;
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
            let within = if rims.iter().any(|rim| rim.may_grow(edge)) {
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
                slack(t)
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
        if range[0] >= range[1] && !geometry.degenerated && geometry.range.0 < geometry.range.1 {
            return Ok(None);
        }
        let step = Step::Edge(added.map_err(map_build_error)?, [mapped[0], mapped[1]]);
        edges.insert(edge, vec![step]);
    }

    let mut faces = Vec::with_capacity(body.topo().len_faces());
    let mut tolerances = Vec::new();
    for index in 0..body.topo().len_faces() {
        let face = FaceId(index as u32);
        let geometry = body.face(face).map_err(|_| BlendError::Missing)?;
        let mut loops = Vec::new();
        let mut outer = Vec::new();
        let old = body.topo().face_loops(face).ok_or(BlendError::Missing)?;
        for (index, loop_) in old.iter().enumerate() {
            // A bitten feature's rim is part of the loop its rail is in.
            let merged = rims.iter().zip(bites).any(|(rim, bites)| {
                let mut rims = bites
                    .iter()
                    .map(|bite| (rim.sides[bite.side].face, bite.rim));
                rims.any(|rim| rim == (face, index))
            });
            if merged {
                continue;
            }
            let new = Shrunk {
                body,
                face,
                rims,
                strips,
                laid: &laid,
                bites,
                bitten: &bitten,
                edges: &edges,
            };
            let Some(uses) = new.shrunk_loop(&loop_.uses) else {
                return Ok(None);
            };
            loops.push(Loop { uses });
            outer.extend(geometry.outer.get(index));
        }
        let kept = loops.len() == outer.len();
        let added = builder
            .add_face(geometry.surface.clone(), geometry.sense, loops, t)
            .map_err(map_build_error)?;
        if geometry.window.is_some() {
            builder
                .set_face_window(added, geometry.window)
                .map_err(map_build_error)?;
        }
        if kept && !outer.is_empty() {
            builder
                .set_face_outer(added, outer)
                .map_err(map_build_error)?;
        }
        for pcurve in &geometry.pcurves {
            let trimmed = rims.iter().any(|rim| {
                rim.ends_on(pcurve.edge) || rim.spokes.iter().any(|spoke| spoke.edge == pcurve.edge)
            }) || bitten.iter().any(|(bite, _)| bite.touches(pcurve.edge));
            if let (false, Some([Step::Edge(edge, _)])) =
                (trimmed, edges.get(&pcurve.edge).map(Vec::as_slice))
            {
                builder
                    .add_face_pcurve_with_sense(
                        added,
                        *edge,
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
    for (((rim, strip), laid), bites) in rims.iter().zip(strips).zip(&laid).zip(bites) {
        let Some(mut faces) = strip_faces(&mut builder, rim, strip, laid, bites, t)? else {
            return Ok(None);
        };
        for (bite, round) in bites.iter().zip(&laid.bites) {
            if bite.ride().is_some() {
                let Some(face) = ridden_band(&mut builder, rim, bite, laid, round, &edges, t)?
                else {
                    return Ok(None);
                };
                faces.push(face);
            }
        }
        bands.push(faces);
    }

    let beside: Vec<(FaceId, &[FaceId])> = rims
        .iter()
        .zip(&bands)
        .map(|(rim, bands)| (rim.sides[0].face, bands.as_slice()))
        .collect();
    close(&mut builder, body, &faces, &beside, t)?;
    let mut result = builder.build();
    for (face, tolerance) in tolerances {
        let _ = result.set_face_tolerance(face, tolerance);
    }
    Ok(Some(result))
}

/// Adds the shells and solids of `body` anew: `faces` stand for its faces, in
/// their order, where there is any left of them, and each new face joins the shell of the old one it is beside.
pub(super) fn close(
    builder: &mut BodyBuilder,
    body: &Body,
    faces: &[impl Copy + Into<Option<FaceId>>],
    beside: &[(FaceId, &[FaceId])],
    t: &Tolerances,
) -> Result<(), BlendError> {
    let mut shells = Vec::with_capacity(body.topo().len_shells());
    for index in 0..body.topo().len_shells() {
        let old = body
            .topo()
            .shell_faces(ShellId(index as u32))
            .ok_or(BlendError::Missing)?;
        let mut uses: Vec<FaceUse> = old
            .iter()
            .filter_map(|use_| {
                Some(FaceUse {
                    face: faces[use_.face.0 as usize].into()?,
                    sense: use_.sense,
                })
            })
            .collect();
        for (home, added) in beside {
            if let Some(use_) = old.iter().find(|use_| use_.face == *home) {
                uses.extend(added.iter().map(|&face| FaceUse {
                    face,
                    sense: use_.sense,
                }));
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
    Ok(())
}

/// An edge's range with its end `which` run on along the edge's own curve: a
/// strip that fills a corner ends past the vertex, not before it.
pub(super) fn run_on(curve: &Curve3, range: (f64, f64), which: usize) -> (f64, f64) {
    let span = range.1 - range.0;
    let more = match curve {
        Curve3::Line(_) => span,
        // Short of coming round to the edge's other end.
        Curve3::Circle(_) | Curve3::Ellipse(_) => {
            let left = 0.5 * (std::f64::consts::TAU - span.abs()).max(0.0);
            span.signum() * left.min(span.abs())
        }
        // The rest of a curve the edge is only part of.
        Curve3::Spline(spline) => {
            let (lo, hi) = spline.domain();
            return if which == 0 {
                (lo.max(range.0 - span), range.1)
            } else {
                (range.0, hi.min(range.1 + span))
            };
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
            && let Some(wall) = &end.wall
            && let Some(side) = wall.edges.iter().position(|&e| e == edge)
        {
            let rail = &laid.rails[side];
            let stop = rail.stops[rail.end(k)];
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

/// What stands for a stretch of an old edge.
#[derive(Clone, Copy)]
enum Step {
    /// An edge from the first vertex to the second.
    Edge(EdgeId, [VertexId; 2]),
    /// The same, of a rim a ball rides: the face beside the rail loses it.
    Ridden(EdgeId, [VertexId; 2]),
    /// The way round a bite, from wherever the loop comes to it.
    Round(usize),
}

/// One old face, with what its loops are made anew from.
struct Shrunk<'a> {
    body: &'a Body,
    face: FaceId,
    rims: &'a [Rim],
    strips: &'a [Strip],
    laid: &'a [Laid],
    bites: &'a [Vec<Bite>],
    /// Every rim's bites, one after another.
    bitten: &'a [(&'a Bite, &'a Bitten)],
    edges: &'a BTreeMap<EdgeId, Vec<Step>>,
}

impl Shrunk<'_> {
    /// A loop with each run of a rim's edges replaced by the rail between the
    /// spokes the run lies between.
    fn shrunk_loop(&self, uses: &[EdgeUse]) -> Option<Vec<EdgeUse>> {
        let (body, face, rims) = (self.body, self.face, self.rims);
        let rim_of = |use_: &EdgeUse| rims.iter().position(|rim| rim.has(use_.edge));
        let n = uses.len();
        // Start where no run is cut in two.
        let first = (0..n)
            .find(|&k| rim_of(&uses[k]).is_none())
            .or_else(|| (0..n).find(|&k| rim_of(&uses[k]) != rim_of(&uses[(k + n - 1) % n])));
        let turned: Vec<EdgeUse> = (0..n).map(|k| uses[(first.unwrap_or(0) + k) % n]).collect();
        let mut out: Vec<(Step, Sense)> = Vec::with_capacity(n);
        let mut k = 0;
        while k < n {
            let Some(r) = rim_of(&turned[k]) else {
                out.extend(self.steps(turned[k])?);
                // Round an end face, the strip's end comes between the two
                // edges it cuts short.
                let corner = head(body, &turned[k])?;
                for (rim, laid) in rims.iter().zip(self.laid) {
                    let ends = rim.ends.iter().flatten().enumerate();
                    for (which, end) in ends {
                        let Some(wall) = end.wall.as_ref().filter(|wall| wall.face == face) else {
                            continue;
                        };
                        if end.vertex != corner || end.meets.is_some() {
                            continue;
                        }
                        let Across::Ends(across) = &laid.across else {
                            return None;
                        };
                        let corners = [0, 1].map(|side| {
                            let rail = &laid.rails[side];
                            rail.stops[rail.end(which)].1
                        });
                        out.push((
                            Step::Edge(across[which].0, corners),
                            Sense::from_bool(wall.edges[0] == turned[k].edge),
                        ));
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
            // Its pieces may run either way along their own curves.
            let sense = rims[r].sides[side].sense;
            let rail = &self.laid[r].rails[side];
            let run = if first.is_none() {
                rail.run(0, 0)
            } else {
                let (from, to) = (tail(body, &turned[k])?, head(body, &turned[end - 1])?);
                let stop = |vertex: VertexId| {
                    if let Some(ends) = &rims[r].ends {
                        let which = ends.iter().position(|end| end.vertex == vertex)?;
                        return Some(rail.end(which));
                    }
                    let k = rims[r]
                        .spokes
                        .iter()
                        .position(|spoke| spoke.side == side && spoke.vertex == vertex)?;
                    rail.stop(self.strips[r].crossings[k])
                };
                let (from, to) = (stop(from)?, stop(to)?);
                if sense.is_forward() {
                    rail.run(from, to)
                } else {
                    rail.run(to, from)
                }
            };
            for stretch in ordered(&run, sense) {
                match stretch {
                    Stretch::Edge(edge, _) => {
                        let ends = self.ends_of(rail, edge)?;
                        out.push((Step::Edge(edge, ends), sense));
                    }
                    Stretch::Bite(k) => out.extend(self.rest_of_rim(&self.bites[r][k])?),
                }
            }
            k = end;
        }
        self.joined(&out)
    }

    /// The vertices a rail's edge joins.
    fn ends_of(&self, rail: &Rail, edge: EdgeId) -> Option<[VertexId; 2]> {
        let k = rail
            .edges
            .iter()
            .position(|stretch| matches!(stretch, Stretch::Edge(e, _) if *e == edge))?;
        let n = rail.stops.len();
        Some([rail.stops[k].1, rail.stops[(k + 1) % n].1])
    }

    /// An old use as the new edges that stand for it, in its direction.
    fn steps(&self, use_: EdgeUse) -> Option<Vec<(Step, Sense)>> {
        let mut steps: Vec<_> = self
            .edges
            .get(&use_.edge)?
            .iter()
            .map(|&step| (step, use_.sense))
            .collect();
        if !use_.sense.is_forward() {
            steps.reverse();
        }
        Some(steps)
    }

    /// What is left of a bitten feature's rim in the face the rail bounds.
    fn rest_of_rim(&self, bite: &Bite) -> Option<Vec<(Step, Sense)>> {
        let loop_ = self.body.topo().face_loops(self.face)?.get(bite.rim)?;
        let mut steps = Vec::new();
        for &use_ in &loop_.uses {
            steps.extend(self.steps(use_)?);
        }
        let round = |step: &(Step, Sense)| matches!(step.0, Step::Round(_) | Step::Ridden(..));
        // From where it leaves the strip's way.
        let n = steps.len();
        let start = (0..n).find(|&k| round(&steps[(k + n - 1) % n]) && !round(&steps[k]))?;
        steps.rotate_left(start);
        steps.retain(|step| !round(step));
        Some(steps)
    }

    /// The uses the steps come to, those round a bite between the vertices
    /// the steps beside them leave open.
    fn joined(&self, steps: &[(Step, Sense)]) -> Option<Vec<EdgeUse>> {
        let n = steps.len();
        let first = steps
            .iter()
            .position(|step| !matches!(step.0, Step::Round(_)))?;
        let mut uses = Vec::with_capacity(n);
        let mut at: Option<VertexId> = None;
        let mut open: Option<usize> = None;
        for k in 0..=n {
            let (step, sense) = steps[(first + k) % n];
            match step {
                Step::Round(bite) => open = Some(bite),
                Step::Edge(edge, [a, b]) | Step::Ridden(edge, [a, b]) => {
                    let (from, to) = if sense.is_forward() { (a, b) } else { (b, a) };
                    if let Some(bite) = open.take() {
                        uses.extend(self.bitten.get(bite)?.1.way(at?, from)?);
                    }
                    if k < n {
                        uses.push(EdgeUse { edge, sense });
                    }
                    at = Some(to);
                }
            }
        }
        Some(uses)
    }
}

pub(super) fn tail(body: &Body, use_: &EdgeUse) -> Option<VertexId> {
    if use_.sense.is_forward() {
        body.topo().edge_start(use_.edge)
    } else {
        body.topo().edge_end(use_.edge)
    }
}

pub(super) fn head(body: &Body, use_: &EdgeUse) -> Option<VertexId> {
    if use_.sense.is_forward() {
        body.topo().edge_end(use_.edge)
    } else {
        body.topo().edge_start(use_.edge)
    }
}

/// What is there already of an open strip's end: the rails' vertices, and the
/// edge across with whether it runs from the second rail to the first.
type Given = ([VertexId; 2], Option<(EdgeId, bool)>);

/// Adds a strip's vertices, its rails' edges, those across it and those round
/// its bites. `None` where a bite takes in another stop of its rail.
fn lay(
    builder: &mut BodyBuilder,
    rim: &Rim,
    (strip, size): (&Strip, Size),
    (cuts, given): (&[Cut], [Option<Given>; 2]),
    bites: &[Bite],
    t: &Tolerances,
) -> Result<Option<Laid>, BlendError> {
    let tolerance = t.linear.max(strip.error);
    let mut rails = Vec::with_capacity(2);
    for side in 0..2 {
        let mut places: Vec<f64> = rim
            .spokes
            .iter()
            .zip(&strip.crossings)
            .filter_map(|(spoke, &x)| (spoke.side == side).then_some(x))
            .chain(match cuts {
                [start, end] => vec![start.rails[side], end.rails[side]],
                _ => vec![0.0],
            })
            .chain(
                bites
                    .iter()
                    .filter(|b| b.side == side || b.ride().is_some())
                    .flat_map(|b| b.places),
            )
            .collect();
        places.sort_by(f64::total_cmp);
        places.dedup();
        let mut stops = Vec::with_capacity(places.len());
        let last = places.len() - 1;
        for (k, x) in places.into_iter().enumerate() {
            let point = strip.rails[side]
                .point(x)
                .map_err(|_| BlendError::Missing)?;
            let tip = match k {
                0 => given[0],
                k if k == last => given[1],
                _ => None,
            };
            let tip = tip.map(|(corners, _)| corners[side]);
            let vertex = tip.unwrap_or_else(|| builder.add_vertex_with_tolerance(point, tolerance));
            stops.push((x, vertex, point));
        }
        let mut edges = Vec::with_capacity(stops.len());
        for (k, stop) in stops.iter().enumerate() {
            let next = stops.get(k + 1);
            if next.is_none() && !cuts.is_empty() {
                break;
            }
            let from = |b: &Bite| (b.side == side || b.ride().is_some()) && b.places[0] == stop.0;
            if let Some(bite) = bites.iter().position(from) {
                let Some(next) = next.filter(|next| next.0 == bites[bite].places[1]) else {
                    return Ok(None);
                };
                if let Some((ridden, _)) = bites[bite].ride().filter(|_| bites[bite].side != side) {
                    let range = (0.0, 1.0);
                    let curve = ridden.rails[side].clone();
                    let edge = builder
                        .add_edge_unchecked(curve, range, stop.1, next.1, tolerance)
                        .map_err(map_build_error)?;
                    edges.push(Stretch::Edge(edge, range));
                    continue;
                }
                edges.push(Stretch::Bite(bite));
                continue;
            }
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
            edges.push(Stretch::Edge(edge, range));
        }
        rails.push(Rail { stops, edges });
    }
    let rails = <[Rail; 2]>::try_from(rails).map_err(|_| BlendError::Missing)?;
    // A strip begins and ends whole.
    let whole = |bite: &Bite| {
        let rail = &rails[bite.side];
        let [a, b] = bite.places.map(|x| rail.stop(x));
        a != Some(0) && (cuts.is_empty() || b != Some(rail.end(1)))
    };
    if !bites.iter().all(whole) {
        return Ok(None);
    }
    let mut round = Vec::with_capacity(bites.len());
    for bite in bites {
        round.push(lay_bite(builder, bite, &rails, size, tolerance)?);
    }
    if let [start, end] = cuts {
        let mut across = |k: usize, cut: &Cut| {
            if let Some((_, Some(shared))) = given[k] {
                return Ok(shared);
            }
            let [from, to] = [0, 1].map(|side: usize| rails[side].stops[rails[side].end(k)].1);
            match &cut.curve {
                Some(curve) => {
                    builder.add_edge_unchecked(curve.clone(), (0.0, 1.0), from, to, tolerance)
                }
                None => builder.add_degenerated_edge(from, t),
            }
            .map(|edge| (edge, false))
            .map_err(map_build_error)
        };
        let across = Across::Ends([across(0, start)?, across(1, end)?]);
        return Ok(Some(Laid {
            rails,
            across,
            bites: round,
        }));
    }
    let seam = builder
        .add_edge_unchecked(
            strip.seam.clone(),
            (0.0, 1.0),
            rails[0].stops[0].1,
            rails[1].stops[0].1,
            tolerance,
        )
        .map_err(map_build_error)?;
    Ok(Some(Laid {
        rails,
        across: Across::Seam(seam),
        bites: round,
    }))
}

/// Adds the edges round a bite, parted where the wall's own edges end.
fn lay_bite(
    builder: &mut BodyBuilder,
    bite: &Bite,
    rails: &[Rail; 2],
    size: Size,
    tolerance: f64,
) -> Result<Bitten, BlendError> {
    let on = |side: usize, k: usize| {
        let rail = &rails[side];
        let stop = rail.stop(bite.places[k]).ok_or(BlendError::Missing)?;
        Ok::<VertexId, BlendError>(rail.stops[stop].1)
    };
    let at = |k: usize| on(bite.side, k);
    let bite = match &bite.way {
        Way::Cut(cutout) => cutout,
        Way::Ride(strip, _) => {
            let last = strip.last(size).ok_or(BlendError::Missing)?;
            let mut sections = Vec::with_capacity(2);
            for (k, curve) in [strip.seam.clone(), last].into_iter().enumerate() {
                let added =
                    builder.add_edge_unchecked(curve, (0.0, 1.0), on(0, k)?, on(1, k)?, tolerance);
                sections.push(added.map_err(map_build_error)?);
            }
            return Ok(Bitten {
                vertices: vec![at(0)?, at(1)?],
                edges: Vec::new(),
                sections: sections.try_into().ok(),
            });
        }
    };
    let mut vertices = vec![at(0)?];
    let mut places = vec![0.0];
    for &(.., s) in &bite.spokes {
        let point = bite.curve.point(s).map_err(|_| BlendError::Missing)?;
        vertices.push(builder.add_vertex_with_tolerance(point, tolerance));
        places.push(s);
    }
    vertices.push(at(1)?);
    places.push(1.0);
    let mut edges = Vec::with_capacity(places.len() - 1);
    for k in 1..places.len() {
        let range = (places[k - 1], places[k]);
        let curve = bite.curve.clone();
        let added =
            builder.add_edge_unchecked(curve, range, vertices[k - 1], vertices[k], tolerance);
        edges.push(added.map_err(map_build_error)?);
    }
    Ok(Bitten {
        vertices,
        edges,
        sections: None,
    })
}

/// A run of a rail in the direction it is used in.
fn ordered(run: &[Stretch], sense: Sense) -> Vec<Stretch> {
    let mut run = run.to_vec();
    if !sense.is_forward() {
        run.reverse();
    }
    run
}

/// A strip's own uses of a stretch of one of its rails, round its bites.
fn rail_uses(laid: &Laid, run: &[Stretch], sense: Sense) -> Vec<EdgeUse> {
    let mut uses = Vec::new();
    for stretch in ordered(run, sense) {
        match stretch {
            Stretch::Edge(edge, _) => uses.push(EdgeUse { edge, sense }),
            Stretch::Bite(k) => {
                let mut round = laid.bites[k].edges.clone();
                if !sense.is_forward() {
                    round.reverse();
                }
                uses.extend(round.into_iter().map(|edge| EdgeUse { edge, sense }));
            }
        }
    }
    uses
}

/// An edge across a strip, and the stops of the two rails it joins.
#[derive(Clone, Copy)]
struct Crosspiece {
    edge: EdgeId,
    /// Whether the edge runs from the second rail to the first.
    flipped: bool,
    stops: [usize; 2],
}

/// Adds the strip's faces, the ball's rides left out.
fn strip_faces(
    builder: &mut BodyBuilder,
    rim: &Rim,
    strip: &Strip,
    laid: &Laid,
    bites: &[Bite],
    t: &Tolerances,
) -> Result<Option<Vec<FaceId>>, BlendError> {
    let at_end = |(edge, flipped), which| Crosspiece {
        edge,
        flipped,
        stops: [0, 1].map(|side: usize| which * laid.rails[side].edges.len()),
    };
    let [start, end] = match laid.across {
        Across::Seam(seam) => [at_end((seam, false), 0), at_end((seam, false), 1)],
        Across::Ends([start, end]) => [at_end(start, 0), at_end(end, 1)],
    };
    let mut rides: Vec<(&Bite, [EdgeId; 2])> = bites
        .iter()
        .zip(&laid.bites)
        .filter_map(|(bite, round)| Some((bite, round.sections?)))
        .collect();
    rides.sort_by(|a, b| a.0.places[0].total_cmp(&b.0.places[0]));
    let mut crosspieces = vec![start];
    for (bite, sections) in rides {
        for (edge, x) in sections.into_iter().zip(bite.places) {
            let [Some(a), Some(b)] = [0, 1].map(|side: usize| laid.rails[side].stop(x)) else {
                return Ok(None);
            };
            crosspieces.push(Crosspiece {
                edge,
                flipped: false,
                stops: [a, b],
            });
        }
    }
    crosspieces.push(end);
    let faces = crosspieces
        .chunks_exact(2)
        .map(|pair| band(builder, rim, strip, laid, [pair[0], pair[1]], t))
        .collect::<Result<_, _>>()?;
    Ok(Some(faces))
}

/// The loop round a stretch of a strip: along its first rail to one of the
/// edges across it, over to the second rail, back along that and over the
/// other edge.
fn band_loop(
    rim: &Rim,
    rails: [Vec<EdgeUse>; 2],
    [start, end]: [(EdgeId, bool); 2],
) -> Vec<EdgeUse> {
    let [to, from] = if rim.sides[0].sense.is_forward() {
        [start, end]
    } else {
        [end, start]
    };
    let [mut uses, second] = rails;
    uses.push(EdgeUse {
        edge: to.0,
        sense: Sense::from_bool(!to.1),
    });
    uses.extend(second);
    uses.push(EdgeUse {
        edge: from.0,
        sense: Sense::from_bool(from.1),
    });
    uses
}

/// Adds the face of the strip on which the ball rides a feature's rim, or
/// `None` where the rim's edges do not lead from one end of it to the other.
fn ridden_band(
    builder: &mut BodyBuilder,
    rim: &Rim,
    bite: &Bite,
    laid: &Laid,
    round: &Bitten,
    edges: &BTreeMap<EdgeId, Vec<Step>>,
    t: &Tolerances,
) -> Result<Option<FaceId>, BlendError> {
    let (Some((strip, run)), Some(sections)) = (bite.ride(), round.sections) else {
        return Ok(None);
    };
    let mut ridden = Vec::with_capacity(run.len());
    for &(edge, range) in run {
        let (low, forward) = (range.0.min(range.1), range.0 < range.1);
        let part = bite.parts[&edge]
            .iter()
            .position(|part| part.range.0 == low);
        let step = part.and_then(|k| edges.get(&edge)?.get(k));
        let Some(&Step::Ridden(edge, _)) = step else {
            return Ok(None);
        };
        ridden.push(EdgeUse {
            edge,
            sense: Sense::from_bool(forward),
        });
    }
    let rails = [0, 1].map(|side: usize| {
        let sense = rim.sides[side].sense.flipped();
        if side != bite.side {
            let rail = &laid.rails[side];
            let from = rail.stop(bite.places[0]);
            return from.map_or(Vec::new(), |k| rail_uses(laid, &rail.edges[k..=k], sense));
        }
        let mut uses = ridden.clone();
        if !sense.is_forward() {
            uses.reverse();
            for use_ in &mut uses {
                use_.sense = use_.sense.flipped();
            }
        }
        uses
    });
    let uses = band_loop(rim, rails, sections.map(|edge| (edge, false)));
    let (x, outward) = strip.outward(rim.convex).ok_or(BlendError::Missing)?;
    let (_, du, dv) = strip
        .surface
        .point_and_derivatives(x, 0.5)
        .map_err(|_| BlendError::Missing)?;
    let sense = du.cross(&dv).dot(&outward) >= 0.0;
    builder
        .add_face(strip.surface.clone(), sense, vec![Loop { uses }], t)
        .map(Some)
        .map_err(map_build_error)
}

/// The cylinder a ball rolls out along a straight edge between walls that run
/// along it. What is built on the solid next comes nearer to its rails on it
/// than on a surface that stops there.
fn tube(rim: &Rim, strip: &Strip) -> Option<Surface> {
    if strip.flat || rim.ends.is_none() {
        return None;
    }
    let (first, last) = (strip.stations.first()?, strip.stations.last()?);
    let axis = (last.center - first.center).try_normalize(1.0e-9)?;
    let straight = rim.sides.iter().all(|side| match &side.surface {
        Surface::Plane(_) => true,
        Surface::Cylinder(wall) => wall.axis().cross(&axis).norm() <= 1.0e-12,
        _ => false,
    });
    if !straight {
        return None;
    }
    let radius = (first.contacts[0] - first.center).norm();
    let middle = strip.surface.point(first.x, 0.5).ok()?;
    let x = (first.center - middle).try_normalize(1.0e-9)?;
    let x = (x - axis * x.dot(&axis)).try_normalize(1.0e-9)?;
    let off = |p: Point3<f64>| {
        let from = p - first.center;
        (from - axis * from.dot(&axis)).norm() - radius
    };
    let on = strip.stations.iter().all(|station| {
        [0.0, 0.25, 0.5, 0.75, 1.0].iter().all(|&v| {
            let point = strip.surface.point(station.x, v);
            point.is_ok_and(|p| off(p).abs() <= 1.0e-11 * (1.0 + p.coords.norm()))
        })
    });
    let tube = || Cylinder::try_new(first.center, axis, x, axis.cross(&x), radius).ok();
    on.then(tube).flatten().map(Surface::Cylinder)
}

/// Adds a strip's face from one edge across it to the next, its outward side
/// the one its two faces share.
fn band(
    builder: &mut BodyBuilder,
    rim: &Rim,
    strip: &Strip,
    laid: &Laid,
    [start, end]: [Crosspiece; 2],
    t: &Tolerances,
) -> Result<FaceId, BlendError> {
    let runs =
        [0, 1].map(|side: usize| &laid.rails[side].edges[start.stops[side]..end.stops[side]]);
    let rails =
        [0, 1].map(|side: usize| rail_uses(laid, runs[side], rim.sides[side].sense.flipped()));
    let uses = band_loop(rim, rails, [start, end].map(|end| (end.edge, end.flipped)));
    let (end_edge, end_stops) = (end.edge, end.stops);
    let station = &strip.stations[strip.stations.len() / 2];
    let tube = tube(rim, strip);
    let (_, du, dv) = match &tube {
        // Its seam is opposite the strip.
        Some(tube) => tube.point_and_derivatives(std::f64::consts::PI, 0.0),
        None => strip.surface.point_and_derivatives(station.x, 0.5),
    }
    .map_err(|_| BlendError::Missing)?;
    let shared = rim.sides[0]
        .normal(station.uv[0])
        .zip(rim.sides[1].normal(station.uv[1]))
        .map(|(a, b)| a + b)
        .ok_or(BlendError::Missing)?;
    let sense = du.cross(&dv).dot(&shared) >= 0.0;
    let exact = tube.is_some();
    let surface = tube.unwrap_or_else(|| strip.surface.clone());
    let face = builder
        .add_face(surface, sense, vec![Loop { uses }], t)
        .map_err(map_build_error)?;
    if exact {
        return Ok(face);
    }
    let mut line = |edge: EdgeId, from: [f64; 2], along: [f64; 2], range, sense| {
        let line = Line2::try_new(from.into(), along.into())
            .map_err(|_| BlendError::Missing)
            .map(Curve2::Line)?;
        builder
            .add_face_pcurve_with_sense(face, edge, line, range, sense)
            .map_err(map_build_error)
    };
    for (side, v) in [(0, 0.0), (1, 1.0)] {
        for stretch in runs[side] {
            if let &Stretch::Edge(edge, range) = stretch {
                line(edge, [0.0, v], [1.0, 0.0], range, None)?;
            }
        }
    }
    for (which, end) in rim.ends.iter().flatten().enumerate() {
        let (edge, stop) = (
            [start.edge, end_edge][which],
            [start.stops, end_stops][which],
        );
        let tip = stop[0] == laid.rails[0].end(which);
        if end.wall.is_none() && tip {
            line(edge, [which as f64, 0.0], [0.0, 1.0], (0.0, 1.0), None)?;
        }
    }
    // The first rail, run forward, comes to the seam from its far end.
    let far = if rim.sides[0].sense.is_forward() {
        0.0
    } else {
        1.0
    };
    // Only a strip that goes round whole has both its ends on the seam.
    if start.edge != end.edge {
        return Ok(face);
    }
    let seam = start.edge;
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
