//! The face arrangement and the third wire-splitting round
//! (docs/tech-selection.md §26 layers 3-4; the reference's wire sorter and
//! face-areas stage are the proven shape, read before writing per rule 6).
//!
//! The arrangement pieces come from [`crate::pcurve`] (exact uv endpoints,
//! static branch contract). The walk consumes them through the reference's
//! rules, translated to a half-edge model (every stored copy carries both
//! directions; a partition uses each undirected piece exactly once):
//!
//! - **nodes are 3D vertices; closure needs the 2D coordinates to agree
//!   per component** — returning to a vertex at its OTHER periodic branch
//!   does not close, which is what kills the degenerate seam round-trips
//!   both earlier rounds died of;
//! - **the next edge is the smallest clockwise turn** from the incoming
//!   travel direction; stepping straight through a node and stepping back
//!   along the same edge are both pressed to the last resort; a single
//!   unpassed way out is taken without measuring, even across a periodic
//!   branch;
//! - **closure scans the path stack top-down** for the first node match
//!   with matching 2D coordinates, emits the shortest loop, truncates the
//!   stack, and keeps walking the prefix — one path can close several
//!   nested loops;
//! - a two-copies-of-one-edge degenerate is dropped without ending the
//!   walk.
//!
//! The traced cycles partition the surface: positive-area cycles are
//! region boundaries, negative-area cycles that enclose other cycles are
//! the outer complement (they have no region side — dropped), and
//! negative-area cycles enclosing nothing are genuine holes attached to
//! the smallest positive cycle containing them. The reference gets the
//! same effect from its input multiplicity (edges appear once per
//! adjacent region side, so complement rings never arise); this is a
//! recorded divergence, docs/tech-selection.md §26.

use std::collections::BTreeMap;

use ocad_brep::{Body, Curve3, Surface};
use ocad_geom::Curve2;
use ocad_math::Tolerances;
use ocad_topo::{FaceId, Sense};

use crate::BoolError;
use crate::boolean::{Side, Split};
use crate::pcurve::{EdgePcurve, PcurveCopy, PcurveForm, unwrap_to_branch};

/// One OCCURRENCE of a piece in a face's 2D arrangement: the global piece
/// index, its static-branch pcurve copy, the pool vertex ids of its raw
/// ends, the raw range, and the raw 3D curve (rebuild reads the last two).
/// Section pieces (region-sharing) appear once per adjacent region side —
/// the reference's input multiplicity, which is what keeps every region's
/// boundary complete: ring pieces appear once.
#[derive(Debug, Clone)]
pub struct ArrPiece {
    /// Global piece index (sections first, then edge pieces).
    pub piece: usize,
    /// The static-branch pcurve copy (exact uv traversal).
    pub copy: PcurveCopy,
    /// Pool vertex ids of the raw ends (raw parametrization order).
    pub ends: (usize, usize),
    /// Raw parameter range of the piece.
    pub range: (f64, f64),
    /// The piece's raw 3D curve.
    pub curve: Curve3,
    /// Whether the piece is a section (interior, bounding two regions)
    /// rather than a ring edge of the operand's own boundary.
    pub section: bool,
    /// Whether the section is a same-domain imprint (the partner's own
    /// boundary): regions it separates weld into ONE face, splicing the
    /// imprint out of their rings.
    pub same_domain: bool,
    /// The occurrence index of a section (0 = the first direction, 1 = the
    /// opposite); 0 for boundary pieces.
    pub occurrence: usize,
}

/// The 2D arrangement of one face: pieces in ring order plus the bordering
/// section pieces, with the surface they live on.
#[derive(Debug, Clone)]
pub struct Arrangement {
    /// The face the arrangement was built for.
    pub face: FaceId,
    /// The carried surface.
    pub surface: Surface,
    /// The arrangement pieces.
    pub pieces: Vec<ArrPiece>,
}

impl Arrangement {
    /// The 2D arrangement pieces of one face: loop-edge pieces in ring
    /// order (each use placed at the running u cursor the previous copy
    /// exited at) plus the section pieces bordering the face (placed in
    /// the face's branch window).
    pub(crate) fn build(
        own: &Body,
        side: Side,
        face: FaceId,
        split: &Split,
        t: &Tolerances,
    ) -> Result<Arrangement, BoolError> {
        let geometry = own.face(face).map_err(|_| BoolError::Missing)?;
        let surface = geometry.surface.clone();
        let tau = std::f64::consts::TAU;
        let to_uv = |p: nalgebra::Point3<f64>| -> Result<(f64, f64), BoolError> {
            ocad_topoalgo::surface_to_uv(&surface, p)
                .map_err(|_| BoolError::UnsupportedGeometry("uv of unsupported surface".into()))
        };
        let periodic = matches!(surface, Surface::Cylinder(_));
        // Branch anchor: the face's own meridian (seam ruling); a wall
        // with no meridian anchors at zero.
        let anchor = match &surface {
            Surface::Cylinder(cyl) => {
                let mut found = 0.0f64;
                'anchor: for uses in own.topo().face_loops(face).ok_or(BoolError::Missing)? {
                    for use_ in &uses.uses {
                        let Ok(g) = own.edge(use_.edge) else {
                            continue;
                        };
                        if let Curve3::Line(line) = &g.curve {
                            if line.derivative().cross(&cyl.axis()).norm() <= t.linear {
                                found = to_uv(line.point(g.range.0))?.0.rem_euclid(tau);
                                break 'anchor;
                            }
                        }
                    }
                }
                found
            }
            _ => 0.0,
        };
        let pieces_of_edge: BTreeMap<ocad_topo::EdgeId, Vec<usize>> = {
            let mut map: BTreeMap<ocad_topo::EdgeId, Vec<usize>> = BTreeMap::new();
            for (index, piece) in split.edges.iter().enumerate() {
                if piece.side == side {
                    map.entry(piece.edge)
                        .or_default()
                        .push(split.sections.len() + index);
                }
            }
            map
        };
        let mut pieces = Vec::new();
        let mut cursor: Option<f64> = None;
        let loops = own.topo().face_loops(face).ok_or(BoolError::Missing)?;
        for uses in loops.iter() {
            for use_ in &uses.uses {
                let Some(indices) = pieces_of_edge.get(&use_.edge) else {
                    continue;
                };
                // A split edge contributes its pieces in ascending param
                // order; a reversed use walks them in reverse.
                let mut indices = indices.clone();
                if !use_.sense.is_forward() {
                    indices.reverse();
                }
                for index in indices {
                    let piece = &split.edges[index - split.sections.len()];
                    let entry_point = split.point(if use_.sense.is_forward() {
                        piece.ends.0
                    } else {
                        piece.ends.1
                    });
                    let raw_u = to_uv(entry_point)?.0;
                    // The branch window exists only on u-periodic faces; a
                    // plane takes the raw uv outright.
                    let entry_u = if periodic {
                        match cursor {
                            Some(c) => unwrap_to_branch(raw_u, c),
                            None => unwrap_to_branch(raw_u, anchor),
                        }
                    } else {
                        raw_u
                    };
                    let view =
                        EdgePcurve::on_curve(&surface, &piece.curve, piece.range, use_.sense);
                    let copy = view
                        .copy(entry_u, t)
                        .map_err(|e| BoolError::UnsupportedGeometry(e.to_string()))?;
                    cursor = Some(copy.to.0);
                    pieces.push(ArrPiece {
                        piece: index,
                        copy,
                        ends: piece.ends,
                        range: piece.range,
                        curve: piece.curve.clone(),
                        section: false,
                        same_domain: false,
                        occurrence: 0,
                    });
                }
            }
        }
        // Section pieces: placed in the face's branch window, each from its
        // own start point. A section borders two regions of the face, so it
        // enters the arrangement ONCE PER REGION SIDE (the reference's
        // input multiplicity): two independent occurrences, each with its
        // own two half-edges, so neither region's boundary starves the
        // other.
        for (index, sp) in split.sections.iter().enumerate() {
            if !sp
                .faces
                .iter()
                .any(|(piece_side, f)| *piece_side == side && *f == face)
            {
                continue;
            }
            let entry_point = split.point(sp.ends_v.0);
            let raw_u = to_uv(entry_point)?.0;
            let entry_u = if periodic {
                unwrap_to_branch(raw_u, anchor)
            } else {
                raw_u
            };
            let curve = split.piece_curve(index);
            let range = split.piece_range(index);
            let view = EdgePcurve::on_curve(&surface, &curve, range, Sense::Forward);
            let copy = view
                .copy(entry_u, t)
                .map_err(|e| BoolError::UnsupportedGeometry(e.to_string()))?;
            for occurrence in 0..2 {
                pieces.push(ArrPiece {
                    piece: index,
                    copy: copy.clone(),
                    ends: sp.ends_v,
                    range,
                    curve: curve.clone(),
                    section: true,
                    same_domain: sp.same_domain,
                    occurrence,
                });
            }
        }
        Ok(Arrangement {
            face,
            surface,
            pieces,
        })
    }
}

/// One traced cycle: directed half-edges with their traversal sense
/// against the stored copy, and the signed uv area. The usize is the
/// ARRANGEMENT POSITION of the occurrence (sections appear more than
/// once); partition maps positions to global piece ids at the end.
#[derive(Debug, Clone)]
pub struct ArrCycle {
    /// `(arrangement position, traversal sense against the stored copy)`
    /// in walk order.
    pub uses: Vec<(usize, Sense)>,
    /// Signed uv area (chord shoelace + exact arc corrections).
    pub area: f64,
}

impl ArrCycle {
    /// A probe point strictly inside the cycle: the midpoint of its first
    /// piece's longer run, offset toward the interior side (left of
    /// travel for positive cycles, right for negative ones).
    fn probe(&self, arrangement: &Arrangement, hug: f64) -> (f64, f64) {
        let Some(&(occ, sense)) = self.uses.first() else {
            return (f64::NAN, f64::NAN);
        };
        let copy = &arrangement.pieces[occ].copy;
        let (a, b) = if sense.is_forward() {
            (copy.from, copy.to)
        } else {
            (copy.to, copy.from)
        };
        let (d, n) = (b.0 - a.0, b.1 - a.1);
        let len = (d * d + n * n).sqrt();
        // Unit left normal of the travel direction.
        let (lx, ly) = if len > 0.0 {
            (-n / len, d / len)
        } else {
            (1.0, 0.0)
        };
        let side = if self.area >= 0.0 { 1.0 } else { -1.0 };
        (
            a.0 + d / 2.0 + hug * lx * side,
            a.1 + n / 2.0 + hug * ly * side,
        )
    }
}

/// One directed half-edge: a stored copy's traversal, or its reverse.
#[derive(Debug, Clone)]
struct Half {
    piece: usize,
    /// Whether this runs along the stored copy's from -> to.
    along_stored: bool,
    node_from: usize,
    node_to: usize,
    uv_from: (f64, f64),
    uv_to: (f64, f64),
    /// Travel direction angle at `uv_from` (the Out angle).
    angle_out: f64,
    /// The reversed travel angle at `uv_to` (the reference's In angle).
    angle_in: f64,
    passed: bool,
    /// The piece borders two regions (a section): the interior flag of the
    /// reference's wire splitter.
    inside: bool,
}

impl Half {
    fn flip(&self) -> Half {
        Half {
            piece: self.piece,
            along_stored: !self.along_stored,
            node_from: self.node_to,
            node_to: self.node_from,
            uv_from: self.uv_to,
            uv_to: self.uv_from,
            angle_out: self.angle_in,
            angle_in: self.angle_out,
            passed: false,
            inside: self.inside,
        }
    }
}

/// The smallest clockwise turn from the incoming travel direction to the
/// outgoing one, in (0, 2π]; exactly-straight continuations return 2π (the
/// last resort — the reference's `ClockWiseAngle`).
fn clockwise_angle(angle_in: f64, angle_out: f64) -> f64 {
    let tau = std::f64::consts::TAU;
    // angle_in is the reversed travel angle, so +π restores the travel.
    let a1 = (angle_in + std::f64::consts::PI).rem_euclid(tau);
    let mut d_a = a1 - angle_out;
    if d_a <= 0.0 {
        d_a += tau;
    }
    if d_a <= 1e-14 {
        d_a = tau;
    }
    d_a
}

/// The direction angle in the reference's frame: [0, 2pi), never negative
/// (the clockwise-angle arithmetic compares raw angles).
fn angle_of(d: (f64, f64)) -> f64 {
    ocad_math::deterministic::atan2(d.1, d.0).rem_euclid(std::f64::consts::TAU)
}

impl Arrangement {
    /// Traces the cycles over the arrangement with the reference's rules.
    /// Every half-edge is passed at most once; the walk restarts from
    /// every unpassed departure until none is left.
    pub fn walk(&self, t: &Tolerances) -> Result<Vec<ArrCycle>, BoolError> {
        let tau = std::f64::consts::TAU;
        let mut halves: Vec<Half> = Vec::with_capacity(2 * self.pieces.len());
        for (position, piece) in self.pieces.iter().enumerate() {
            let copy = &piece.copy;
            // The travel direction: exact for the straight-in-uv wall
            // forms; for a curved direct payload the exact tangent at the
            // endpoint (the chord only approximates it).
            let dir = self.travel_direction(copy)?;
            // The stored copy's from-end is the raw start only when the
            // copy runs along the raw parametrization; a reversed-use copy
            // starts at the raw END vertex.
            let (node_from_raw, node_to_raw) = if copy.along_raw {
                (piece.ends.0, piece.ends.1)
            } else {
                (piece.ends.1, piece.ends.0)
            };
            // The input multiplicity, verbatim from the reference's face
            // builder: ordinary ring pieces enter ONCE (their own
            // direction); CLOSED-ON-FACE pieces (uv endpoints coincide:
            // full-turn edges, seam rulings) and section pieces enter
            // TWICE, forward and reversed. The splitter's degenerate drop
            // eats the closed pieces' round-trip pairs; the regions weave
            // through everything else. The exterior sweep and the mirrors
            // are structurally impossible with this input.
            let closed_on_face = (copy.from.0 - copy.to.0).abs() <= t.linear
                && (copy.from.1 - copy.to.1).abs() <= t.linear;
            let forward = Half {
                piece: position,
                along_stored: true,
                node_from: node_from_raw,
                node_to: node_to_raw,
                uv_from: copy.from,
                uv_to: copy.to,
                angle_out: angle_of(dir),
                angle_in: angle_of((-dir.0, -dir.1)),
                passed: false,
                inside: piece.section,
            };
            match (piece.section || closed_on_face, piece.occurrence) {
                (false, _) => halves.push(forward),
                (true, 0) => {
                    halves.push(forward.flip());
                    halves.push(forward);
                }
                (true, _) => halves.push(forward.flip()),
            }
        }
        let _ = tau;
        // The node index: pool vertex -> half-edge positions departing it.
        let mut departures: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
        for (position, half) in halves.iter().enumerate() {
            departures.entry(half.node_from).or_default().push(position);
        }
        let mut cycles = Vec::new();
        for start in 0..halves.len() {
            if halves[start].passed {
                continue;
            }
            cycles.extend(self.trace(&mut halves, &departures, start, t));
        }
        Ok(cycles)
    }

    /// The exact travel direction at a copy's start: the chord for
    /// straight-in-uv forms, the payload's own tangent for curved ones.
    fn travel_direction(&self, copy: &PcurveCopy) -> Result<(f64, f64), BoolError> {
        match &copy.curve {
            Curve2::Circle(circle) if copy.form == PcurveForm::Direct => {
                // The uv parameter of the start point in the payload's
                // frame, then the exact circle tangent there.
                let c = circle.center();
                let (x, y) = (circle.x_dir(), circle.y_dir());
                let rel = (copy.from.0 - c.x, copy.from.1 - c.y);
                let theta = ocad_math::deterministic::atan2(
                    rel.0 * y.x + rel.1 * y.y,
                    rel.0 * x.x + rel.1 * x.y,
                );
                let d1 = circle.derivative(theta);
                Ok((d1.x, d1.y))
            }
            _ => Ok((copy.to.0 - copy.from.0, copy.to.1 - copy.from.1)),
        }
    }

    /// One walk from the unpassed departure `start`, per the reference's
    /// Path: the stack scans for closure top-down, emitted loops truncate
    /// the stack and the walk continues on the prefix, the next edge is
    /// the smallest clockwise turn (a single unpassed way out is taken
    /// without measuring), and there is no backtracking — a path that
    /// cannot continue just ends.
    fn trace(
        &self,
        halves: &mut [Half],
        departures: &BTreeMap<usize, Vec<usize>>,
        start: usize,
        t: &Tolerances,
    ) -> Vec<ArrCycle> {
        let mut emitted = Vec::new();
        // The path stack: (half position, node, uv at that node).
        let mut stack: Vec<(usize, usize, (f64, f64))> = Vec::new();
        let mut current = start;
        loop {
            // Do not escape through the edge you entered by.
            if stack.len() == 1 && halves[stack[0].0].piece == halves[current].piece {
                return emitted;
            }
            halves[current].passed = true;
            stack.push((current, halves[current].node_from, halves[current].uv_from));
            let (node, arrival_uv) = (halves[current].node_to, halves[current].uv_to);
            let _ = &departures;
            // Closure: the first stack entry with the same node AND the
            // same 2D coordinates (per component; the other periodic
            // branch of the same vertex does not match).
            let mut closed_at: Option<usize> = None;
            for i in (0..stack.len()).rev() {
                let (_, v, uv) = stack[i];
                if v == node
                    && (uv.0 - arrival_uv.0).abs() <= 2.0 * t.linear
                    && (uv.1 - arrival_uv.1).abs() <= 2.0 * t.linear
                {
                    closed_at = Some(i);
                    break;
                }
            }
            if let Some(i) = closed_at {
                let loop_halves: Vec<usize> = stack[i..].iter().map(|(h, _, _)| *h).collect();
                // A two-copies-of-one-edge degenerate is dropped; the walk
                // continues on the prefix either way.
                let degenerate = loop_halves.len() == 2
                    && self.pieces[halves[loop_halves[0]].piece].piece
                        == self.pieces[halves[loop_halves[1]].piece].piece;
                if !degenerate {
                    let uses: Vec<(usize, Sense)> = loop_halves
                        .iter()
                        .map(|&h| {
                            (
                                halves[h].piece,
                                if halves[h].along_stored {
                                    Sense::Forward
                                } else {
                                    Sense::Reversed
                                },
                            )
                        })
                        .collect();
                    let area = self.cycle_area(&uses, t);
                    emitted.push(ArrCycle { uses, area });
                }
                if std::env::var("OCAD_ARR_DEBUG").is_ok() {
                    let loop_pieces: Vec<usize> =
                        loop_halves.iter().map(|&h| halves[h].piece).collect();
                    eprintln!(
                        "face {:?} closed@{i} loop {:?} degenerate {degenerate}",
                        self.face, loop_pieces
                    );
                }
                stack.truncate(i);
                if stack.is_empty() {
                    return emitted;
                }
                // Continue from the prefix: the closure node is the
                // prefix's last edge's arrival node; pick the next edge
                // there (falling through to the choice step).
                let prefix = stack[stack.len() - 1].0;
                match self.choose(halves, departures, node, arrival_uv, prefix, t) {
                    Some(next) => current = next,
                    None => return emitted,
                }
                continue;
            }
            match self.choose(halves, departures, node, arrival_uv, current, t) {
                Some(next) => current = next,
                None => return emitted,
            }
            if stack.len() > 2 * self.pieces.len() + 1 {
                return emitted;
            }
        }
    }

    /// The next edge from a node: the only unpassed departure wins
    /// outright (even across a periodic branch); otherwise the branch
    /// filter applies and the smallest clockwise turn wins, with stepping
    /// back along the same edge pressed to the last resort.
    fn choose(
        &self,
        halves: &mut [Half],
        departures: &BTreeMap<usize, Vec<usize>>,
        node: usize,
        arrival_uv: (f64, f64),
        current: usize,
        t: &Tolerances,
    ) -> Option<usize> {
        let tau = std::f64::consts::TAU;
        let angle_in = halves[current].angle_in;
        let candidates = departures.get(&node)?;
        let unpassed: Vec<usize> = candidates
            .iter()
            .copied()
            .filter(|&c| !halves[c].passed)
            .collect();
        if unpassed.is_empty() {
            return None;
        }
        if unpassed.len() == 1 {
            return Some(unpassed[0]);
        }
        // Walking a boundary edge with exactly one way onto an interior
        // (shared) piece: that way is the continuation (the reference's
        // NbWaysInside override - it keeps the boundary walk from cutting
        // across a region through the interior).
        let on_boundary = !halves[current].inside;
        if on_boundary {
            let interior_ways: Vec<usize> = unpassed
                .iter()
                .copied()
                .filter(|&c| {
                    halves[c].inside
                        && (halves[c].uv_from.0 - arrival_uv.0).abs() <= 2.0 * t.linear
                        && (halves[c].uv_from.1 - arrival_uv.1).abs() <= 2.0 * t.linear
                })
                .collect();
            if interior_ways.len() == 1 {
                return Some(interior_ways[0]);
            }
        }
        let mut best: Option<usize> = None;
        let mut best_angle = f64::INFINITY;
        for &cand in &unpassed {
            let half = &halves[cand];
            // At a periodic node the candidate must start at the arrival's
            // own 2D location (the branch filter).
            let branch_ok = (half.uv_from.0 - arrival_uv.0).abs() <= 2.0 * t.linear
                && (half.uv_from.1 - arrival_uv.1).abs() <= 2.0 * t.linear;
            if !branch_ok {
                continue;
            }
            let same_edge =
                self.pieces[half.piece].piece == self.pieces[halves[current].piece].piece;
            let angle = if same_edge {
                // Stepping back along the same edge, in either occurrence:
                // the last resort (the reference's IsSame guard).
                tau
            } else {
                clockwise_angle(angle_in, half.angle_out)
            };
            if angle < best_angle {
                best_angle = angle;
                best = Some(cand);
            }
        }
        best
    }

    /// Signed uv area of one cycle: chord shoelace plus the exact segment
    /// correction for curved direct payloads.
    fn cycle_area(&self, uses: &[(usize, Sense)], t: &Tolerances) -> f64 {
        let mut twice = 0.0;
        for &(occ, sense) in uses {
            let copy = &self.pieces[occ].copy;
            let (a, b) = if sense.is_forward() {
                (copy.from, copy.to)
            } else {
                (copy.to, copy.from)
            };
            twice += a.0 * b.1 - b.0 * a.1;
            if let Curve2::Circle(circle) = &copy.curve {
                if copy.form == PcurveForm::Direct {
                    // Exact circular-segment correction: the sweep is the
                    // signed parameter advance through the payload frame;
                    // a CLOSED edge's endpoints coincide, and its traversal
                    // sweeps the FULL circle (plus tau forward, minus tau
                    // backward).
                    let tau = std::f64::consts::TAU;
                    let delta = if (a.0 - b.0).abs() <= t.linear && (a.1 - b.1).abs() <= t.linear {
                        if sense.is_forward() { tau } else { -tau }
                    } else {
                        let c = circle.center();
                        let (x, y) = (circle.x_dir(), circle.y_dir());
                        let theta = |p: (f64, f64)| {
                            let rel = (p.0 - c.x, p.1 - c.y);
                            ocad_math::deterministic::atan2(
                                rel.0 * y.x + rel.1 * y.y,
                                rel.0 * x.x + rel.1 * x.y,
                            )
                        };
                        let raw = theta(b) - theta(a);
                        if raw > std::f64::consts::PI {
                            raw - tau
                        } else if raw < -std::f64::consts::PI {
                            raw + tau
                        } else {
                            raw
                        }
                    };
                    twice += circle.radius()
                        * circle.radius()
                        * (delta - ocad_math::deterministic::sin(delta));
                }
            }
        }
        twice / 2.0
    }
}

/// The partition of one arrangement's traced cycles into regions with
/// their holes. The walk yields both directions of every undirected
/// piece, so the cycle set needs three cleanups before it is a face
/// partition:
/// 1. a negative cycle whose piece set equals a positive's is that
///    region's mirror (the unused direction) - dropped;
/// 2. a negative cycle whose interior holds another surviving cycle's
///    probe is the outer complement - it has no region side - dropped;
/// 3. the surviving cycles classify by parity depth: even depth is a
///    region boundary (negative ones flip to positive), odd depth is a
///    genuine hole, attached to the smallest region containing it.
pub(crate) fn partition(
    arrangement: &Arrangement,
    cycles: Vec<ArrCycle>,
    t: &Tolerances,
) -> Vec<(ArrCycle, Vec<ArrCycle>)> {
    // The reference's PerformAreas (docs/tech-selection.md §26): every wire
    // classifies INDEPENDENTLY by point classification against the face's
    // full piece set - a cycle whose probe lands IN bounds material (a
    // growth, the region); OUT bounds a hole or the exterior sweep. Holes
    // attach to the smallest growth containing them; unattached evens are
    // exterior sweeps - dropped. No sign rules, no mirrors, no probe-side
    // conventions: the classification is the whole decision.
    // Even-odd at `point` over the face's physical pieces (deduplicated by
    // global id: a piece crossed an odd number of times contributes one
    // crossing - the identified-seam copies count once).
    let inside_face = |point: (f64, f64)| -> bool {
        let mut crossing: std::collections::BTreeMap<usize, bool> =
            std::collections::BTreeMap::new();
        for cycle in &cycles {
            for &(occ, sense) in &cycle.uses {
                let copy = &arrangement.pieces[occ].copy;
                let (a, b) = if sense.is_forward() {
                    (copy.from, copy.to)
                } else {
                    (copy.to, copy.from)
                };
                if (a.1 > point.1) != (b.1 > point.1) {
                    let s = (point.1 - a.1) / (b.1 - a.1);
                    let x = a.0 + s * (b.0 - a.0);
                    if x > point.0 {
                        let piece = arrangement.pieces[occ].piece;
                        let entry = crossing.entry(piece).or_insert(false);
                        *entry = !*entry;
                    }
                }
            }
        }
        crossing.values().filter(|&&crossed| crossed).count() % 2 == 1
    };
    // Per-cycle classification: sample one witness probe per used piece
    // (midpoint toward the cycle's own interior side) and take the majority
    // parity over the face classification - the reference's robustness by
    // multiple classification rays.
    let hug = 1e-6 * t.linear.max(1e-12) + 1e-9;
    let mut growths: Vec<ArrCycle> = Vec::new();
    let mut holes: Vec<ArrCycle> = Vec::new();
    for cycle in &cycles {
        let side = if cycle.area >= 0.0 { 1.0 } else { -1.0 };
        let mut votes_in = 0usize;
        let mut votes_out = 0usize;
        for &(occ, sense) in cycle.uses.iter().take(16) {
            let copy = &arrangement.pieces[occ].copy;
            let (a, b) = if sense.is_forward() {
                (copy.from, copy.to)
            } else {
                (copy.to, copy.from)
            };
            let (d, n) = (b.0 - a.0, b.1 - a.1);
            let len = (d * d + n * n).sqrt();
            if len <= t.linear {
                continue;
            }
            let (lx, ly) = (-n / len, d / len);
            let point = (a.0 + d / 2.0 + hug * lx * side, a.1 + n / 2.0 + hug * ly * side);
            if inside_face(point) {
                votes_in += 1;
            } else {
                votes_out += 1;
            }
        }
        if votes_in >= votes_out {
            growths.push(cycle.clone());
        } else {
            holes.push(cycle.clone());
        }
    }
    // Attach each hole to the smallest growth containing its probe (the
    // reference's innermost-growth attachment). Unattached holes are
    // exterior sweeps - dropped.
    let mut regions: Vec<(ArrCycle, Vec<ArrCycle>)> = growths
        .into_iter()
        .map(|g| (g, Vec::new()))
        .collect();
    for hole in holes {
        let probe = hole.probe(arrangement, hug);
        let mut best: Option<usize> = None;
        let mut best_area = f64::INFINITY;
        for (index, (growth, _)) in regions.iter().enumerate() {
            if probe_inside_cycle(growth, probe, arrangement) && growth.area < best_area {
                best_area = growth.area;
                best = Some(index);
            }
        }
        if let Some(index) = best {
            regions[index].1.push(hole);
        }
    }
    regions
}

/// Even-odd containment of `point` inside one cycle's own boundary.
fn probe_inside_cycle(cycle: &ArrCycle, point: (f64, f64), arrangement: &Arrangement) -> bool {
    let mut crossings = 0usize;
    for &(occ, sense) in &cycle.uses {
        let copy = &arrangement.pieces[occ].copy;
        let (a, b) = if sense.is_forward() {
            (copy.from, copy.to)
        } else {
            (copy.to, copy.from)
        };
        if (a.1 > point.1) != (b.1 > point.1) {
            let s = (point.1 - a.1) / (b.1 - a.1);
            let x = a.0 + s * (b.0 - a.0);
            if x > point.0 {
                crossings += 1;
            }
        }
    }
    crossings % 2 == 1
}

/// One cycle's reversal: uses reversed with flipped senses, area negated.
fn flip(cycle: &ArrCycle) -> ArrCycle {
    let mut uses = cycle.uses.clone();
    uses.reverse();
    for use_ in uses.iter_mut() {
        use_.1 = use_.1.flipped();
    }
    ArrCycle {
        uses,
        area: -cycle.area,
    }
}
