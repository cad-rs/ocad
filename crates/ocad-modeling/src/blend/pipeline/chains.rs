//! A smooth chain round a plane face, from wall to wall.
//!
//! The ball's centre runs level with the plane, the floor, where the offsets
//! of the floor and of each wall meet: a straight run leaves a cylinder, an
//! arc on a wall that leans evenly a torus, or a sphere where the ball fills
//! the arc and only turns in it. Round a leaning cylinder the centre follows
//! an ellipse, and one strip passes into the next along the line the walls
//! touch in, not square to the edge.
//!
//! Where an arc is smaller than the ball, the path of centres turns sharply
//! instead. The runs on either side are then laid as if the arc were not
//! there, and the crease between them is rounded by the ball that touches the
//! arc's own wall, shrinking to nothing on the floor where the runs' centres
//! meet: what the same rounds leave when the narrow one is made last.
//!
//! Edges of the chain may ask for balls of their own. The ball then changes
//! its size along an arc between them, evenly at both ends of it, and leaves
//! the envelope of the balls on the way.

mod bevelled;
mod ridden;
mod rolled;
mod slid;
mod sunk;
mod swelling;

pub(in crate::blend) use bevelled::try_bevelled;
pub(in crate::blend) use rolled::{Narrower, narrower};
pub(in crate::blend) use slid::{try_covering, try_slid};
pub(in crate::blend) use sunk::try_sunk;

use super::assemble::{close, head, run_on, tail};
use super::sections::{Arc, Size, arcs_strip};
use super::*;
use ocad_geom::{Curve2, Line2};
use ridden::{Rides, ridden_all};
use std::f64::consts::FRAC_PI_2;

/// An edge of the chain, in the direction of the floor's loop.
struct Piece {
    edge: EdgeId,
    floor: FaceId,
    wall: FaceId,
    path: Path,
    /// How far the wall's contact stands above the ball's centre, as an
    /// angle: all along a [`Path::Slant`] it changes, and this is its start's.
    lean: f64,
    ends: [VertexId; 2],
    /// The ball's radius at its start and its end.
    radii: [f64; 2],
}

impl Piece {
    fn changes(&self) -> bool {
        self.radii[0] != self.radii[1]
    }

    /// The ball's radius a part `x` of the way along, and how fast it changes.
    /// Round an arc it is in proportion to how far the centre is from the
    /// axis: one that grows faster than it moves leaves a strip that folds.
    fn radius_at(&self, x: f64) -> (f64, f64) {
        let [from, to] = self.radii;
        let grown = x * x * (3.0 - 2.0 * x);
        let rate = 6.0 * x * (1.0 - x);
        if let Path::Round { radius, side, .. } = &self.path {
            let inset = side * Chain::inset(self.lean, 1.0);
            let [a, b] = self.radii.map(|ball| radius - inset * ball);
            if a > 0.0 && b > 0.0 {
                let ratio = (b / a).ln();
                let arm = a * (ratio * grown).exp();
                return ((radius - arm) / inset, -arm * ratio * rate / inset);
            }
        }
        (from + (to - from) * grown, (to - from) * rate)
    }
}

/// A ball on the chain.
struct Ball {
    center: Point3<f64>,
    /// The way from there to its contact with the wall.
    wall: Vector3<f64>,
    radius: f64,
}

/// The way an edge runs along the floor.
enum Path {
    Straight {
        from: Point3<f64>,
        to: Point3<f64>,
        /// Level, away from the ball.
        out: Vector3<f64>,
    },
    Round {
        center: Point3<f64>,
        radius: f64,
        /// The axis it turns about, and the way to its start.
        about: Vector3<f64>,
        start: Vector3<f64>,
        sweep: f64,
        /// One where the ball is inside the arc, minus one outside.
        side: f64,
    },
    /// Round a cylinder that does not stand square on the floor.
    Slant {
        /// Where its axis meets the floor.
        foot: Point3<f64>,
        radius: f64,
        about: Vector3<f64>,
        start: Vector3<f64>,
        sweep: f64,
        side: f64,
    },
    /// Between curved faces; its strip is laid as the chain is read.
    Rolled,
}

impl Path {
    /// The point at the start or the end, and the level way out there.
    fn end(&self, last: bool) -> (Point3<f64>, Vector3<f64>) {
        match self {
            Path::Straight { from, to, out } => (if last { *to } else { *from }, *out),
            Path::Round {
                center,
                radius,
                about,
                start,
                sweep,
                side,
            } => {
                let arm = if last {
                    turned(*start, *about, *sweep)
                } else {
                    *start
                };
                (center + arm * *radius, arm * *side)
            }
            Path::Slant {
                foot, start, side, ..
            } => (*foot, *start * *side),
            Path::Rolled => (Point3::origin(), Vector3::zeros()),
        }
    }
}

fn turned(arm: Vector3<f64>, about: Vector3<f64>, angle: f64) -> Vector3<f64> {
    let (sin, cos) = angle.sin_cos();
    arm * cos + about.cross(&arm) * sin
}

/// The chain and the ball on it.
struct Chain {
    floor: FaceId,
    /// From the ball to the floor, square to it.
    up: Vector3<f64>,
    convex: bool,
    pieces: Vec<Piece>,
    closed: bool,
    /// The way of a centre no longer than this is a point.
    still: f64,
}

/// A curve over a range.
type Bit = (Curve3, (f64, f64));

/// What a piece of the chain becomes.
struct Laid {
    surface: Surface,
    sense: bool,
    /// Along the floor; none where the ball passes over the piece.
    floor: Option<Bit>,
    wall: Bit,
}

/// Where the strips of two pieces meet, or one ends: the contacts on the
/// floor and the wall, and the section from the first to the second.
struct Joint {
    contacts: [Point3<f64>; 2],
    section: Bit,
    /// The vertex the strip closes on, where the faces come to touch.
    tip: Option<VertexId>,
}

impl Chain {
    /// How far a ball's centre stands in from an edge whose wall leans so.
    fn inset(lean: f64, radius: f64) -> f64 {
        radius * (1.0 - lean.sin()) / lean.cos()
    }

    /// From the ball's centre to its contact with a wall.
    fn toward_wall(&self, out: Vector3<f64>, lean: f64) -> Vector3<f64> {
        out * lean.cos() + self.up * lean.sin()
    }

    fn center(&self, at: (Point3<f64>, Vector3<f64>), lean: f64, radius: f64) -> Point3<f64> {
        at.0 - at.1 * Self::inset(lean, radius) - self.up * radius
    }

    /// The radius the ball's centre turns with along an arc, the least where
    /// the ball changes.
    fn run_radius(&self, piece: &Piece) -> Option<f64> {
        let with = |ball: f64| match &piece.path {
            Path::Straight { .. } | Path::Rolled => None,
            Path::Round { radius, side, .. } => Some(radius - side * Self::inset(piece.lean, ball)),
            Path::Slant { radius, side, .. } => Some(radius - side * ball),
        };
        let [from, to] = piece.radii;
        Some(with(from)?.min(with(to)?))
    }

    /// The ball fills the arc and turns in it on one spot.
    fn pivots(&self, k: usize) -> bool {
        self.run_radius(&self.pieces[k])
            .is_some_and(|radius| radius.abs() <= self.still)
    }

    fn swallowed(&self, k: usize) -> bool {
        self.run_radius(&self.pieces[k])
            .is_some_and(|radius| radius < -self.still)
    }

    /// Whether the piece's strip leaves nothing along the floor.
    fn lost(&self, k: usize) -> bool {
        self.pivots(k) || self.swallowed(k)
    }

    /// The ball a part `x` of the way round a slant: its centre, and the way
    /// from there to the wall.
    fn on_slant(&self, piece: &Piece, x: f64) -> Option<Ball> {
        let Path::Slant {
            foot,
            radius,
            about,
            start,
            sweep,
            side,
        } = &piece.path
        else {
            return None;
        };
        let ball = piece.radii[0];
        let arm = turned(*start, *about, sweep * x);
        let run = arm * (radius - side * ball);
        let along = -(ball + run.dot(&self.up)) / about.dot(&self.up);
        Some(Ball {
            center: foot + run + about * along,
            wall: arm * *side,
            radius: ball,
        })
    }

    /// The ball at the start or the end of a piece.
    fn ball(&self, k: usize, last: bool) -> Ball {
        let piece = &self.pieces[k];
        self.on_slant(piece, f64::from(u8::from(last)))
            .unwrap_or_else(|| {
                let at = piece.path.end(last);
                let radius = piece.radii[usize::from(last)];
                Ball {
                    center: self.center(at, piece.lean, radius),
                    wall: self.toward_wall(at.1, piece.lean),
                    radius,
                }
            })
    }

    fn joints(&self) -> usize {
        self.pieces.len() + usize::from(!self.closed)
    }

    /// The joint at the start or the end of a piece.
    fn joint_of(&self, k: usize, last: bool) -> usize {
        (k + usize::from(last)) % self.joints()
    }

    /// The section of a ball in the plane of its contacts.
    fn plain(&self, ball: &Ball) -> Option<Joint> {
        let (center, arm, radius) = (ball.center, ball.wall, ball.radius);
        let out = (arm - self.up * arm.dot(&self.up)).try_normalize(1.0e-9)?;
        let circle = Circle3::try_new(center, self.up, out, radius).ok()?;
        Some(Joint {
            contacts: [center + self.up * radius, center + arm * radius],
            section: (Curve3::Circle(circle), (0.0, self.up.angle(&arm))),
            tip: None,
        })
    }

    /// The strips and the joints, or `None` where a run between two turns is
    /// used up or a turn does not lie between two straight runs.
    fn lay(&self, t: &Tolerances) -> Option<(Vec<Laid>, Vec<Joint>)> {
        let n = self.pieces.len();
        let slant = |k: usize| matches!(self.pieces[k].path, Path::Slant { .. });
        // Only an arc the ball runs along has room for it to change.
        if (0..n).any(|k| {
            let piece = &self.pieces[k];
            piece.changes() && (self.lost(k) || !matches!(piece.path, Path::Round { .. }))
        }) {
            return None;
        }
        if !self.closed && [0, n - 1].iter().any(|&k| slant(k) || self.pivots(k)) {
            return None;
        }
        // Two such in a row would share their point on the floor.
        if (0..n).any(|k| self.pivots(k) && (self.lost((k + 1) % n) || self.lost((k + n - 1) % n)))
        {
            return None;
        }
        let mut joints: Vec<Option<Joint>> = (0..self.joints()).map(|_| None).collect();
        let mut patches: BTreeMap<usize, Laid> = BTreeMap::new();
        for k in (0..n).filter(|&k| self.swallowed(k)) {
            if !self.closed && (k == 0 || k + 1 == n) {
                return None;
            }
            let (before, after) = ((k + n - 1) % n, (k + 1) % n);
            if before == after {
                return None;
            }
            let (patch, creases) = self.turn(before, k, after, t)?;
            for (last, crease) in [false, true].into_iter().zip(creases) {
                let joint = &mut joints[self.joint_of(k, last)];
                if joint.is_some() {
                    return None;
                }
                *joint = Some(crease);
            }
            patches.insert(k, patch);
        }
        // A slant says where its neighbours end.
        let (slants, rest): (Vec<usize>, Vec<usize>) = (0..n).partition(|&k| slant(k));
        for k in slants.into_iter().chain(rest) {
            for last in [false, true] {
                let joint = &mut joints[self.joint_of(k, last)];
                if joint.is_none() {
                    *joint = Some(self.plain(&self.ball(k, last))?);
                }
            }
        }
        let joints: Vec<Joint> = joints.into_iter().collect::<Option<_>>()?;
        let mut laid = Vec::with_capacity(n);
        for k in 0..n {
            if let Some(patch) = patches.remove(&k) {
                laid.push(patch);
                continue;
            }
            let [from, to] = [false, true].map(|last| joints[self.joint_of(k, last)].contacts);
            laid.push(if self.pivots(k) {
                self.turned_ball(k)?
            } else {
                self.strip(&self.pieces[k], from, to, t)?
            });
        }
        Some((laid, joints))
    }

    /// The part of the ball it leaves turning on one spot.
    fn turned_ball(&self, k: usize) -> Option<Laid> {
        let r = self.pieces[k].radii[0];
        let Ball {
            center: start,
            wall: arm,
            ..
        } = self.ball(k, false);
        let Ball {
            center: end,
            wall: other,
            ..
        } = self.ball(k, true);
        let (Path::Round { about, sweep, .. } | Path::Slant { about, sweep, .. }) =
            &self.pieces[k].path
        else {
            return None;
        };
        if *sweep > 3.0 {
            return None;
        }
        let center = nalgebra::center(&start, &end);
        // Seam and poles keep clear of the patch.
        let middle = turned(arm, *about, 0.5 * sweep);
        let z = self.up.cross(&middle).try_normalize(1.0e-9)?;
        let x = -(self.up + middle).try_normalize(1.0e-9)?;
        let ball = ocad_geom::Sphere::try_new(center, x, z.cross(&x), z, r).ok()?;
        let lift = about * arm.dot(about);
        let level = arm - lift;
        let toward = level.try_normalize(1.0e-9)?;
        let ring = Circle3::try_new(
            center + lift * r,
            toward,
            about.cross(&toward),
            level.norm() * r,
        )
        .ok()?;
        ((turned(arm, *about, *sweep) - other).norm() < 1.0e-6).then_some(Laid {
            surface: Surface::Sphere(ball),
            sense: self.convex,
            floor: None,
            wall: (Curve3::Circle(ring), (0.0, *sweep)),
        })
    }

    /// The strip along a piece the ball can follow.
    fn strip(
        &self,
        piece: &Piece,
        from: [Point3<f64>; 2],
        to: [Point3<f64>; 2],
        t: &Tolerances,
    ) -> Option<Laid> {
        let Piece { path, lean, .. } = piece;
        let r = piece.radii[0];
        // The middle of the sections, for the surface's seam to lie across.
        let middle = |out: Vector3<f64>| (self.up + self.toward_wall(out, *lean)).normalize();
        match path {
            Path::Straight { out, .. } => {
                let along = self.along(path)?;
                let line = |side: usize| {
                    let length = (to[side] - from[side]).dot(&along);
                    let line = ocad_geom::Line3::try_new(from[side], along).ok()?;
                    (length > slack(t)).then_some((Curve3::Line(line), (0.0, length)))
                };
                let x = -middle(*out);
                let origin = from[0] - self.up * r;
                let tube = Cylinder::try_new(origin, along, x, along.cross(&x), r).ok()?;
                Some(Laid {
                    surface: Surface::Cylinder(tube),
                    sense: self.convex,
                    floor: Some(line(0)?),
                    wall: line(1)?,
                })
            }
            Path::Round {
                center,
                radius,
                about,
                start,
                sweep,
                side,
            } if piece.changes() => {
                let part = Self::inset(*lean, 1.0);
                let arc = |x: f64| {
                    let (ball, rate) = piece.radius_at(x);
                    let arm = turned(*start, *about, sweep * x);
                    let run = radius - side * part * ball;
                    let spot = center + arm * run - self.up * ball;
                    let speed =
                        about.cross(&arm) * (sweep * run) - (arm * (side * part) + self.up) * rate;
                    // The ball touches the next one in a circle square to its
                    // way.
                    let center = spot - speed * (ball * rate / speed.norm_squared());
                    let ways = [self.up, self.toward_wall(arm * *side, *lean)];
                    let contacts = ways.map(|way| spot + way * ball);
                    Some(Arc { center, contacts })
                };
                self.enveloped(arc, piece.radii[0].max(piece.radii[1]), t)
            }
            Path::Round {
                center,
                about,
                start,
                sweep,
                side,
                ..
            } => {
                let run = self.run_radius(piece)?;
                let hub = center - self.up * r;
                let ring = |lift: f64, radius: f64| {
                    let y = about.cross(start);
                    let circle = Circle3::try_new(hub + self.up * lift, *start, y, radius).ok()?;
                    Some((Curve3::Circle(circle), (0.0, *sweep)))
                };
                let x = -turned(*start, *about, 0.5 * sweep);
                let tube =
                    ocad_geom::Torus::try_new(hub, x, about.cross(&x), *about, run, r).ok()?;
                Some(Laid {
                    surface: Surface::Torus(tube),
                    sense: self.convex,
                    floor: Some(ring(r, run)?),
                    wall: ring(r * lean.sin(), run + side * r * lean.cos())?,
                })
            }
            Path::Slant { .. } => {
                let arc = |x: f64| {
                    let Ball { center, wall, .. } = self.on_slant(piece, x)?;
                    let contacts = [self.up, wall].map(|way| center + way * r);
                    Some(Arc { center, contacts })
                };
                self.enveloped(arc, r, t)
            }
            Path::Rolled => None,
        }
    }

    /// The strip of the arcs, each from the floor to the wall.
    fn enveloped(
        &self,
        arc: impl Fn(f64) -> Option<Arc>,
        radius: f64,
        t: &Tolerances,
    ) -> Option<Laid> {
        let strip = arcs_strip(radius, &arc, t)?;
        let [floor, wall] = strip.rails.clone();
        Some(Laid {
            sense: self.faces_out(&strip.surface, arc(0.5)?.center)?,
            surface: strip.surface,
            floor: Some((floor, (0.0, 1.0))),
            wall: (wall, (0.0, 1.0)),
        })
    }

    /// The sense of a face on a strip, by the ball's centre half along it.
    fn faces_out(&self, surface: &Surface, center: Point3<f64>) -> Option<bool> {
        let (p, du, dv) = surface.point_and_derivatives(0.5, 0.5).ok()?;
        Some(((p - center).dot(&du.cross(&dv)) > 0.0) == self.convex)
    }

    fn along(&self, path: &Path) -> Option<Vector3<f64>> {
        match path {
            Path::Straight { from, to, .. } => (to - from).try_normalize(1.0e-12),
            Path::Round { .. } | Path::Slant { .. } | Path::Rolled => None,
        }
    }

    /// The rounded crease over piece `k`, between the straight runs before
    /// and after it, and its two sides.
    fn turn(
        &self,
        before: usize,
        k: usize,
        after: usize,
        t: &Tolerances,
    ) -> Option<(Laid, [Joint; 2])> {
        // One ball for the crease and the runs beside it.
        let r = self.pieces[k].radii[0];
        if [before, k, after]
            .iter()
            .any(|&k| self.pieces[k].radii != [r; 2])
        {
            return None;
        }
        let runs = [before, after].map(|k| &self.pieces[k].path);
        let ways = [self.along(runs[0])?, self.along(runs[1])?];
        let outs = [runs[0].end(true).1, runs[1].end(false).1];
        let lean = self.pieces[k].lean;
        let starts = [
            self.center(runs[0].end(true), lean, r),
            self.center(runs[1].end(false), lean, r),
        ];
        // Where the runs' centres meet.
        let square = ways[0].cross(&ways[1]);
        let part = (starts[1] - starts[0]).cross(&ways[1]).dot(&square) / square.norm_squared();
        let hub = starts[0] + ways[0] * part;
        let out = (outs[0] + outs[1]).try_normalize(1.0e-6)?;
        let half = out.dot(&outs[0]);
        let Path::Round { center, .. } = &self.pieces[k].path else {
            return None;
        };
        // How far short of the runs' radius the ball in the crease is: where
        // it touches the arc's own wall, and from there on to the floor. It
        // starts to change as that wall narrows, so the two meet smoothly.
        let (sin, cos) = lean.sin_cos();
        let first = (center - hub).dot(&out) * half / cos;
        if first <= 0.0 || first >= r {
            return None;
        }
        let rate = first * sin / cos;
        let short = |angle: f64| {
            let gone = angle - lean;
            // Neither the ball nor what it falls short by runs out.
            if rate > 0.0 {
                let small = r - first;
                let small_now = small * small / (small + rate * gone);
                (r - small_now, rate * (small_now / small).powi(2))
            } else {
                let now = first * first / (first - rate * gone);
                (now, rate * (now / first).powi(2))
            }
        };
        let arc = |x: f64| {
            let angle = FRAC_PI_2 + (lean - FRAC_PI_2) * x;
            let (q, dq) = short(angle);
            let (sin, cos) = if x == 0.0 {
                (1.0, 0.0)
            } else {
                angle.sin_cos()
            };
            let level = out * (q * cos / half);
            let ball = hub + level + self.up * (q * sin);
            let speed = out * ((dq * cos - q * sin) / half) + self.up * (dq * sin + q * cos);
            // The ball touches the next one in a circle square to its way.
            let center = ball + speed * ((r - q) * dq / speed.norm_squared());
            let contacts = [0, 1].map(|side| {
                let foot = hub + ways[side] * level.dot(&ways[side]);
                foot + (outs[side] * cos + self.up * sin) * r
            });
            Some(Arc { center, contacts })
        };
        let strip = arcs_strip(r, arc, t)?;
        let last = strip.last(Size::Tapered([r; 2]))?;
        let top = hub + self.up * r;
        let foot = arc(1.0)?.contacts;
        let joint = |side: usize| Joint {
            contacts: [top, foot[side]],
            section: (strip.rails[side].clone(), (0.0, 1.0)),
            tip: None,
        };
        let joints = [joint(0), joint(1)];
        let patch = Laid {
            sense: self.faces_out(&strip.surface, arc(0.5)?.center)?,
            surface: strip.surface,
            floor: None,
            wall: (last, (0.0, 1.0)),
        };
        Some((patch, joints))
    }

    /// The ball on a piece that has `q` in the plane of its section.
    fn ball_beside(&self, piece: &Piece, q: Point3<f64>) -> Option<Ball> {
        let within = |level: Vector3<f64>, about: &Vector3<f64>, start: &Vector3<f64>, sweep| {
            let level = level.try_normalize(1.0e-12)?;
            let angle = about.cross(start).dot(&level).atan2(start.dot(&level));
            let angle = angle.rem_euclid(std::f64::consts::TAU);
            (angle <= sweep).then_some((level, angle / sweep))
        };
        let (at, out, x) = match &piece.path {
            Path::Straight { from, to, out } => {
                let along = (to - from).normalize();
                let part = (q - from).dot(&along);
                if part < 0.0 || part > (to - from).norm() {
                    return None;
                }
                (from + along * part, *out, 0.0)
            }
            Path::Round {
                center,
                radius,
                about,
                start,
                sweep,
                side,
            } => {
                let arm = q - center;
                let (level, x) = within(arm - about * arm.dot(about), about, start, *sweep)?;
                (center + level * *radius, level * *side, x)
            }
            Path::Slant {
                about,
                start,
                sweep,
                side,
                ..
            } => {
                if self.run_radius(piece)?.abs() <= self.still {
                    let ball = self.on_slant(piece, 0.0)?;
                    let arm = q - ball.center;
                    let level = arm - self.up * (arm.dot(about) / self.up.dot(about));
                    let (level, _) = within(level, about, start, *sweep)?;
                    return Some(Ball {
                        wall: level * *side,
                        ..ball
                    });
                }
                // Square to the way of the centres is where one is nearest.
                const PARTS: u32 = 32;
                let far = |x: f64| {
                    self.on_slant(piece, x)
                        .map_or(f64::INFINITY, |ball| (ball.center - q).norm())
                };
                let near = (0..=PARTS)
                    .map(|k| f64::from(k) / f64::from(PARTS))
                    .min_by(|a, b| far(*a).total_cmp(&far(*b)))?;
                let step = 1.0 / f64::from(PARTS);
                let (mut low, mut high) = ((near - step).max(0.0), (near + step).min(1.0));
                for _ in 0..60 {
                    let third = (high - low) / 3.0;
                    if far(low + third) < far(high - third) {
                        high -= third;
                    } else {
                        low += third;
                    }
                }
                let x = 0.5 * (low + high);
                return if (1.0e-6..=1.0 - 1.0e-6).contains(&x) {
                    self.on_slant(piece, x)
                } else {
                    None
                };
            }
            Path::Rolled => return None,
        };
        let (radius, _) = piece.radius_at(x);
        Some(Ball {
            center: self.center((at, out), piece.lean, radius),
            wall: self.toward_wall(out, piece.lean),
            radius,
        })
    }

    /// Whether `q` lies between the chain and the ball's way along it.
    fn takes(&self, q: Point3<f64>, slack: f64) -> bool {
        self.pieces.iter().any(|piece| {
            let Some(Ball {
                center,
                wall,
                radius,
            }) = self.ball_beside(piece, q)
            else {
                return false;
            };
            let arm = q - center;
            let lean = wall.dot(&self.up).asin();
            let out = (wall - self.up * lean.sin()) / lean.cos();
            let angle = arm.dot(&self.up).atan2(arm.dot(&out));
            angle > lean
                && angle < FRAC_PI_2
                && arm.norm() > radius + slack
                && arm.dot(&wall) < radius - slack
                && arm.dot(&self.up) < radius - slack
        })
    }

    /// Whether `q` on the floor lies under the strip of piece `k`.
    fn covers(&self, k: usize, q: Point3<f64>, slack: f64) -> bool {
        !self.lost(k)
            && self.ball_beside(&self.pieces[k], q).is_some_and(|ball| {
                let arm = q - ball.center;
                let level = arm - self.up * arm.dot(&self.up);
                level.dot(&ball.wall) > slack && arm.dot(&ball.wall) < ball.radius - slack
            })
    }
}

/// What the solid's faces and edges hold, for reading a chain off it.
struct Reader<'a> {
    body: &'a Body,
    faces: BTreeMap<EdgeId, Vec<FaceId>>,
    around: BTreeMap<VertexId, BTreeSet<EdgeId>>,
}

impl<'a> Reader<'a> {
    fn new(body: &'a Body) -> Option<Self> {
        let faces = blend_edge_face_map(body);
        let mut around: BTreeMap<VertexId, BTreeSet<EdgeId>> = BTreeMap::new();
        for edge in (0..body.topo().len_edges() as u32).map(EdgeId) {
            for vertex in [body.topo().edge_start(edge)?, body.topo().edge_end(edge)?] {
                around.entry(vertex).or_default().insert(edge);
            }
        }
        Some(Self {
            body,
            faces,
            around,
        })
    }

    fn fellow(&self, edge: EdgeId, face: FaceId) -> Option<FaceId> {
        match self.faces.get(&edge)?[..] {
            [a, b] if a == face && b != face => Some(b),
            [a, b] if b == face && a != face => Some(a),
            _ => None,
        }
    }

    /// The third edge at a vertex of the chain.
    fn third(&self, vertex: VertexId, two: [EdgeId; 2]) -> Option<EdgeId> {
        let mut others = self
            .around
            .get(&vertex)?
            .iter()
            .filter(|edge| !two.contains(edge));
        let third = others.next()?;
        others.next().is_none().then_some(*third)
    }

    /// The chain through `edge` round `floor`, and what each vertex of it
    /// cuts short: the walls' common edges, and the edges of an end face.
    fn chain(&self, floor: FaceId, edge: EdgeId, radius: f64, tol: f64) -> Option<Chain> {
        const SMOOTH: f64 = 1.0e-6;
        let geometry = self.body.face(floor).ok()?;
        if !matches!(geometry.surface, Surface::Plane(_)) {
            return None;
        }
        let uses = self
            .body
            .topo()
            .face_loops(floor)?
            .iter()
            .map(|loop_| &loop_.uses)
            .find(|uses| uses.iter().any(|use_| use_.edge == edge))?;
        let n = uses.len();
        let at = uses.iter().position(|use_| use_.edge == edge)?;
        let smooth = |a: usize, b: usize| -> Option<bool> {
            let (_, along) = self.end_of(&uses[a], true)?;
            let (_, next) = self.end_of(&uses[b], false)?;
            Some(along.angle(&next) < SMOOTH)
        };
        let mut run = vec![at];
        let mut closed = false;
        while smooth(run[run.len() - 1], (run[run.len() - 1] + 1) % n)? {
            let next = (run[run.len() - 1] + 1) % n;
            if next == at {
                closed = true;
                break;
            }
            run.push(next);
        }
        while !closed && smooth((run[0] + n - 1) % n, run[0])? {
            run.insert(0, (run[0] + n - 1) % n);
        }
        let normal = self.outward(floor, self.end_of(&uses[at], false)?.0)?;
        let mut sign: Option<bool> = None;
        let mut sides: Vec<[Vector3<f64>; 2]> = Vec::with_capacity(run.len());
        let mut pieces = Vec::with_capacity(run.len());
        for k in run {
            let use_ = &uses[k];
            let wall = self.fellow(use_.edge, floor)?;
            let wall_face = wall;
            let (start, along) = self.end_of(use_, false)?;
            let (end, _) = self.end_of(use_, true)?;
            let side = self.outward(wall, start)?;
            let convex = normal.cross(&along).dot(&side) < 0.0;
            if sign.is_some_and(|sign| sign != convex) {
                return None;
            }
            sign = Some(convex);
            sides.push([side, self.outward(wall, end)?]);
            let (up, side) = if convex {
                (normal, side)
            } else {
                (-normal, -side)
            };
            let lean = side.dot(&up).asin();
            if lean.abs() > 1.2 {
                return None;
            }
            let out = (side - up * side.dot(&up)).normalize();
            let edge = self.body.edge(use_.edge).ok()?;
            let path = match (&edge.curve, &self.body.face(wall).ok()?.surface) {
                (Curve3::Line(_), Surface::Plane(_)) => Path::Straight {
                    from: start,
                    to: end,
                    out,
                },
                (Curve3::Circle(circle), surface)
                    if matches!(surface, Surface::Cylinder(_) | Surface::Cone(_))
                        && circle_surface_coaxial(surface, circle, tol) =>
                {
                    let arm = (start - circle.center()).normalize();
                    let about = arm.cross(&along).normalize();
                    if about.cross(&up).norm() > SMOOTH {
                        return None;
                    }
                    Path::Round {
                        center: circle.center(),
                        radius: circle.radius(),
                        about,
                        start: arm,
                        sweep: (edge.range.1 - edge.range.0).abs(),
                        side: arm.dot(&out).signum(),
                    }
                }
                (curve, Surface::Cylinder(wall)) => {
                    let axis = wall.axis();
                    if axis.dot(&up).abs() < 0.3 {
                        return None;
                    }
                    let foot =
                        wall.origin() + axis * ((start - wall.origin()).dot(&up) / axis.dot(&up));
                    let level = |p: Point3<f64>| {
                        let arm = p - foot;
                        (arm - axis * arm.dot(&axis)).try_normalize(1.0e-12)
                    };
                    let [start, end] = [
                        self.on_upright(tail(self.body, use_)?, wall_face, floor, start),
                        self.on_upright(head(self.body, use_)?, wall_face, floor, end),
                    ];
                    let arm = level(start)?;
                    let about = axis * axis.cross(&arm).dot(&along).signum();
                    let angle = |p: Point3<f64>| {
                        let way = level(p)?;
                        let angle = about.cross(&arm).dot(&way).atan2(arm.dot(&way));
                        Some(angle.rem_euclid(std::f64::consts::TAU))
                    };
                    let middle = curve.point(0.5 * (edge.range.0 + edge.range.1)).ok()?;
                    let sweep = angle(end)?;
                    if angle(middle)? >= sweep || sweep > 4.0 {
                        return None;
                    }
                    // Round the outside of the cylinder the strip lies within
                    // the bend of the centres' ellipse: it must not fold.
                    let tightest = (wall.radius() + radius) * axis.dot(&up).abs();
                    if arm.dot(&side) < 0.0 && tightest <= radius {
                        return None;
                    }
                    Path::Slant {
                        foot,
                        radius: wall.radius(),
                        about,
                        start: arm,
                        sweep,
                        side: arm.dot(&side).signum(),
                    }
                }
                _ => return None,
            };
            pieces.push(Piece {
                edge: use_.edge,
                floor,
                wall,
                path,
                lean,
                ends: [tail(self.body, use_)?, head(self.body, use_)?],
                radii: [radius; 2],
            });
        }
        // Along each joint the walls touch, so one ball serves both.
        let n = pieces.len();
        let touch = |k: usize| sides[k][1].angle(&sides[(k + 1) % n][0]) < SMOOTH;
        if !(0..n - usize::from(!closed)).all(touch) {
            return None;
        }
        let convex = sign?;
        Some(Chain {
            floor,
            up: if convex { normal } else { -normal },
            convex,
            pieces,
            closed,
            still: tol,
        })
    }

    /// The point `p` of a vertex, on the edge the wall has there besides the
    /// floor's: where walls only touch, the vertex is found less surely.
    fn on_upright(
        &self,
        vertex: VertexId,
        wall: FaceId,
        floor: FaceId,
        p: Point3<f64>,
    ) -> Point3<f64> {
        let edges = self.around.get(&vertex).into_iter().flatten();
        let upright = edges.copied().find(|edge| {
            let faces = self.faces.get(edge);
            faces.is_some_and(|faces| faces.contains(&wall) && !faces.contains(&floor))
        });
        upright
            .and_then(|edge| {
                let edge = self.body.edge(edge).ok()?;
                let range = (
                    edge.range.0.min(edge.range.1),
                    edge.range.0.max(edge.range.1),
                );
                let (at, _) =
                    ocad_geom::project::curve_closest_point(&edge.curve, range, p).ok()?;
                edge.curve.point(at).ok()
            })
            .unwrap_or(p)
    }

    /// The point where a use ends or starts, and the way it runs there.
    fn end_of(&self, use_: &EdgeUse, last: bool) -> Option<(Point3<f64>, Vector3<f64>)> {
        let edge = self.body.edge(use_.edge).ok()?;
        if edge.degenerated {
            return None;
        }
        let forward = use_.sense.is_forward();
        let s = if last == forward {
            edge.range.1
        } else {
            edge.range.0
        };
        let along = edge.curve.derivative(s).ok()?.try_normalize(1.0e-12)?;
        let along = if forward { along } else { -along };
        Some((edge.curve.point(s).ok()?, along))
    }

    fn outward(&self, face: FaceId, p: Point3<f64>) -> Option<Vector3<f64>> {
        ocad_topoalgo::face_normal_at(self.body, face, p)?.try_normalize(1.0e-12)
    }

    /// What ends at each joint of the chain and is cut short there: an edge,
    /// and the contact it ends at now. `None` where the chain ends on
    /// anything but a plane across it.
    fn cut_short(&self, chain: &Chain) -> Option<Vec<(EdgeId, VertexId, usize, usize)>> {
        let n = chain.pieces.len();
        let mut cut = Vec::new();
        for (k, piece) in chain.pieces.iter().enumerate() {
            let next = &chain.pieces[(k + 1) % n];
            if k + 1 == n && !chain.closed {
                break;
            }
            let vertex = piece.ends[1];
            let upright = self.third(vertex, [piece.edge, next.edge])?;
            if self.fellow(upright, piece.wall) != Some(next.wall) {
                return None;
            }
            cut.push((upright, vertex, chain.joint_of(k, true), 1));
        }
        if chain.closed {
            return Some(cut);
        }
        for (k, last) in [(0, false), (n - 1, true)] {
            let piece = &chain.pieces[k];
            let vertex = piece.ends[usize::from(last)];
            let others: Vec<EdgeId> = self
                .around
                .get(&vertex)?
                .iter()
                .copied()
                .filter(|&edge| edge != piece.edge)
                .collect();
            let &[a, b] = &others[..] else {
                return None;
            };
            let on_floor = if self.fellow(a, chain.floor).is_some() {
                [a, b]
            } else {
                [b, a]
            };
            let across = self.fellow(on_floor[0], chain.floor)?;
            if self.fellow(on_floor[1], piece.wall) != Some(across) {
                return None;
            }
            let Surface::Plane(plane) = &self.body.face(across).ok()?.surface else {
                return None;
            };
            let (_, out) = piece.path.end(last);
            if plane.normal().cross(&chain.up.cross(&out)).norm() > 1.0e-9 {
                return None;
            }
            for (side, edge) in on_floor.into_iter().enumerate() {
                cut.push((edge, vertex, chain.joint_of(k, last), side));
            }
        }
        Some(cut)
    }
}

/// Gives each piece of a chain the ball its edge asks for, and lets the ball
/// change on an arc between two that differ. `None` where there is no arc
/// between them.
fn share_out(chain: &mut Chain, radii: &BTreeMap<EdgeId, f64>) -> Option<()> {
    let n = chain.pieces.len();
    let asked: Vec<(usize, f64)> = (chain.pieces.iter().enumerate())
        .filter_map(|(k, piece)| Some((k, *radii.get(&piece.edge)?)))
        .collect();
    let (&(first, start), &(last, end)) = (asked.first()?, asked.last()?);
    for &(k, radius) in &asked {
        chain.pieces[k].radii = [radius; 2];
    }
    let mut stretches: Vec<_> = asked.windows(2).map(|pair| (pair[0], pair[1])).collect();
    if chain.closed {
        stretches.push(((last, end), (first + n, start)));
    } else {
        chain.pieces[..first]
            .iter_mut()
            .for_each(|piece| piece.radii = [start; 2]);
        chain.pieces[last..]
            .iter_mut()
            .for_each(|piece| piece.radii = [end; 2]);
    }
    for ((from, before), (to, after)) in stretches {
        let mut changed = before == after;
        for k in (from + 1..to).map(|k| k % n) {
            let piece = &mut chain.pieces[k];
            piece.radii = if changed {
                [after; 2]
            } else if matches!(piece.path, Path::Round { .. }) {
                changed = true;
                [before, after]
            } else {
                [before; 2]
            };
        }
        if !changed {
            return None;
        }
    }
    Some(())
}

/// Rounds `edges` where they run in chains round plane faces and at least one
/// passes from wall to wall. `None` for any other request.
pub(in crate::blend) fn try_chains(
    body: &Body,
    edges: &[EdgeId],
    radius: f64,
    t: &Tolerances,
) -> Result<Option<Body>, BlendError> {
    try_sized(body, &edges.iter().map(|&edge| (edge, radius)).collect(), t)
}

/// [`try_chains`] with a radius for each edge; the ball changes its size on an
/// arc between two edges that ask for different ones.
pub(in crate::blend) fn try_sized(
    body: &Body,
    radii: &BTreeMap<EdgeId, f64>,
    t: &Tolerances,
) -> Result<Option<Body>, BlendError> {
    let Some(reader) = Reader::new(body) else {
        return Ok(None);
    };
    // Its strips are exact where it answers, which later rounds build on.
    let on_a_plane = along_planes(&reader, radii, t);
    if matches!(on_a_plane, Ok(Some(_))) {
        return on_a_plane;
    }
    let works = rolled_all(&reader, radii, t).or_else(|| ridden_all(&reader, radii, t));
    match works {
        Some(works) => finished(body, &works, t),
        None => on_a_plane,
    }
}

/// Every edge as part of a chain round one plane.
fn along_planes(
    reader: &Reader,
    radii: &BTreeMap<EdgeId, f64>,
    t: &Tolerances,
) -> Result<Option<Body>, BlendError> {
    let body = reader.body;
    let tol = match_tol(t, 1.0);
    let passes = |chain: &Chain| chain.pieces.len() > 1;
    let mut left: BTreeSet<EdgeId> = radii.keys().copied().collect();
    let mut chains: Vec<Chain> = Vec::new();
    while let Some(edge) = left.first().copied() {
        let faces = reader.faces.get(&edge).cloned().unwrap_or_default();
        let radius = radii[&edge];
        let mut read: Vec<Chain> = faces
            .into_iter()
            .filter_map(|floor| {
                let mut chain = reader.chain(floor, edge, radius, tol)?;
                share_out(&mut chain, radii)?;
                Some(chain)
            })
            .collect();
        read.sort_by_key(|chain| std::cmp::Reverse(chain.pieces.len()));
        if read.is_empty() {
            return Ok(None);
        }
        let chain = read.swap_remove(0);
        left.retain(|&named| chain.pieces.iter().all(|piece| piece.edge != named));
        chains.push(chain);
    }
    if !chains.iter().any(passes) {
        return Ok(None);
    }
    let mut corners = BTreeSet::new();
    let mut works = Vec::with_capacity(chains.len());
    for chain in chains {
        let ends: BTreeSet<VertexId> = chain.pieces.iter().flat_map(|p| p.ends).collect();
        if ends.iter().any(|&vertex| !corners.insert(vertex)) {
            return Ok(None);
        }
        let Some((laid, joints)) = chain.lay(t) else {
            return Ok(None);
        };
        let Some(cut) = reader.cut_short(&chain) else {
            return Ok(None);
        };
        let own: BTreeSet<EdgeId> = chain
            .pieces
            .iter()
            .map(|piece| piece.edge)
            .chain(cut.iter().map(|cut| cut.0))
            .collect();
        for edge in (0..body.topo().len_edges() as u32).map(EdgeId) {
            if own.contains(&edge) {
                continue;
            }
            let on_floor = (reader.faces.get(&edge)).is_some_and(|f| f.contains(&chain.floor));
            let under = |q| (0..chain.pieces.len()).any(|k| chain.covers(k, q, tol));
            if setbacks::edge_points(body, edge)?
                .iter()
                .any(|&q| chain.takes(q, tol) || (on_floor && under(q)))
            {
                return Ok(None);
            }
        }
        works.push(Work {
            chain,
            laid,
            joints,
            cut,
            rides: Rides::default(),
            covered: None,
        });
    }
    if works
        .iter()
        .any(|work| works.iter().any(|by| overlap(work, by, tol)))
    {
        return Ok(None);
    }
    finished(body, &works, t)
}

fn finished(body: &Body, works: &[Work], t: &Tolerances) -> Result<Option<Body>, BlendError> {
    let Some(result) = rebuilt(body, works, t)? else {
        return Ok(None);
    };
    validate_result_like(&result, body, t)?;
    Ok(Some(result))
}

/// Every edge as part of a chain between curved faces.
fn rolled_all(reader: &Reader, radii: &BTreeMap<EdgeId, f64>, t: &Tolerances) -> Option<Vec<Work>> {
    let mut left = radii.clone();
    let mut works: Vec<Work> = Vec::new();
    while let Some((&edge, &radius)) = left.first_key_value() {
        let work = reader.rolled(edge, radius, t)?;
        for piece in &work.chain.pieces {
            if left
                .remove(&piece.edge)
                .is_some_and(|asked| asked != radius)
            {
                return None;
            }
        }
        let ends = |work: &Work| -> BTreeSet<VertexId> {
            work.chain.pieces.iter().flat_map(|p| p.ends).collect()
        };
        if works.iter().any(|by| !ends(by).is_disjoint(&ends(&work))) {
            return None;
        }
        works.push(work);
    }
    Some(works)
}

/// Whether a strip of `work` runs under one of `by` that is not its
/// neighbour.
fn overlap(work: &Work, by: &Work, slack: f64) -> bool {
    let n = by.chain.pieces.len();
    let apart = |k: usize, other: usize| {
        !std::ptr::eq(work, by) || ![0, 1, n - 1].contains(&((other + n - k) % n))
    };
    work.chain.floor == by.chain.floor
        && work.laid.iter().enumerate().any(|(k, laid)| {
            let Some((curve, range)) = &laid.floor else {
                return false;
            };
            (0..=8).any(|part| {
                let s = range.0 + (range.1 - range.0) * f64::from(part) / 8.0;
                curve.point(s).is_ok_and(|q| {
                    (0..n).any(|other| apart(k, other) && by.chain.covers(other, q, slack))
                })
            })
        })
}

/// A face the strips of a closed chain take away whole.
struct Covered {
    face: FaceId,
    /// Its edges past the chain, by the piece whose strip ends on the face
    /// beyond.
    edges: BTreeMap<EdgeId, usize>,
    vertices: BTreeSet<VertexId>,
}

struct Work {
    chain: Chain,
    laid: Vec<Laid>,
    joints: Vec<Joint>,
    /// Edges cut short: the edge, its old end, and the joint's contact.
    cut: Vec<(EdgeId, VertexId, usize, usize)>,
    rides: Rides,
    covered: Option<Covered>,
}

/// A chain's new edges.
struct Added {
    /// Each joint's vertices, on the floor and on the wall.
    vertices: Vec<[VertexId; 2]>,
    /// None where a strip closes on a point.
    sections: Vec<Option<EdgeId>>,
    /// Along the floor, where there is a stretch of it, and along the wall.
    rails: Vec<(Option<EdgeId>, Vec<EdgeUse>)>,
    /// Bits of upright edges the ball rides.
    segments: Vec<EdgeId>,
}

fn rebuilt(body: &Body, works: &[Work], t: &Tolerances) -> Result<Option<Body>, BlendError> {
    let mut builder = BodyBuilder::new();
    let covered: Vec<(usize, &Covered)> = (works.iter().enumerate())
        .filter_map(|(w, work)| Some((w, work.covered.as_ref()?)))
        .collect();
    let beyond = |edge: EdgeId| {
        (covered.iter()).find_map(|(w, covered)| Some((*w, *covered.edges.get(&edge)?)))
    };
    let tips: BTreeSet<VertexId> = works
        .iter()
        .flat_map(|work| &work.joints)
        .filter_map(|joint| joint.tip)
        .collect();
    let gone: BTreeSet<VertexId> = works
        .iter()
        .flat_map(|work| &work.chain.pieces)
        .flat_map(|piece| piece.ends)
        .filter(|vertex| !tips.contains(vertex))
        .chain((covered.iter()).flat_map(|(_, covered)| covered.vertices.iter().copied()))
        .collect();
    let mut vertices = BTreeMap::new();
    for vertex in (0..body.topo().len_vertices() as u32).map(VertexId) {
        if !gone.contains(&vertex) {
            let point = body.point(vertex).map_err(|_| BlendError::Missing)?;
            let tolerance = body.vertex_tolerance(vertex).unwrap_or(t.linear);
            vertices.insert(vertex, builder.add_vertex_with_tolerance(point, tolerance));
        }
    }
    let added = works
        .iter()
        .map(|work| add_edges(&mut builder, work, &vertices, t))
        .collect::<Result<Vec<_>, _>>()?;

    // The first and the last piece along each edge.
    let mut chained: BTreeMap<EdgeId, (usize, [usize; 2])> = BTreeMap::new();
    for (w, work) in works.iter().enumerate() {
        for (k, piece) in work.chain.pieces.iter().enumerate() {
            if !work.rides.rails.contains_key(&k) {
                let along = chained.entry(piece.edge).or_insert((w, [k, k]));
                along.1[1] = k;
            }
        }
    }
    let mut edges = BTreeMap::new();
    let mut shortened = BTreeSet::new();
    for edge in (0..body.topo().len_edges() as u32).map(EdgeId) {
        if chained.contains_key(&edge) || beyond(edge).is_some() {
            continue;
        }
        let geometry = body.edge(edge).map_err(|_| BlendError::Missing)?;
        let mut range = [geometry.range.0, geometry.range.1];
        let ends = [body.topo().edge_start(edge), body.topo().edge_end(edge)];
        let mut mapped = Vec::with_capacity(2);
        for (which, end) in ends.into_iter().enumerate() {
            let end = end.ok_or(BlendError::Missing)?;
            if let Some(&vertex) = vertices.get(&end) {
                mapped.push(vertex);
                continue;
            }
            let found = works.iter().zip(&added).find_map(|(work, added)| {
                let of = |cut: &&(EdgeId, VertexId, usize, usize)| cut.0 == edge && cut.1 == end;
                let &(_, _, joint, side) = work.cut.iter().find(of)?;
                Some((
                    work.joints[joint].contacts[side],
                    added.vertices[joint][side],
                ))
            });
            let Some((target, vertex)) = found else {
                return Ok(None);
            };
            let nearest = |(a, b): (f64, f64)| {
                let range = (a.min(b), a.max(b));
                ocad_geom::project::curve_closest_point(&geometry.curve, range, target)
                    .map_err(|_| BlendError::Missing)
            };
            let (mut at, mut off) = nearest(geometry.range)?;
            if off > match_tol(t, 1.0) {
                // A strip that fills a corner ends past the vertex.
                (at, off) = nearest(run_on(&geometry.curve, geometry.range, which))?;
            }
            if off > match_tol(t, 1.0) {
                return Ok(None);
            }
            range[which] = at;
            mapped.push(vertex);
            shortened.insert(edge);
        }
        let new = if geometry.degenerated {
            builder.add_degenerated_edge(mapped[0], t)
        } else {
            if (range[1] - range[0]) * (geometry.range.1 - geometry.range.0) <= 0.0 {
                return Ok(None);
            }
            builder.add_edge_unchecked(
                geometry.curve.clone(),
                (range[0], range[1]),
                mapped[0],
                mapped[1],
                geometry.tolerance,
            )
        };
        edges.insert(edge, new.map_err(map_build_error)?);
    }

    let mut faces = Vec::with_capacity(body.topo().len_faces());
    let mut tolerances = Vec::new();
    for face in (0..body.topo().len_faces() as u32).map(FaceId) {
        if covered.iter().any(|(_, covered)| covered.face == face) {
            faces.push(None);
            continue;
        }
        let geometry = body.face(face).map_err(|_| BlendError::Missing)?;
        let mut loops = Vec::new();
        for loop_ in body.topo().face_loops(face).ok_or(BlendError::Missing)? {
            let mut uses = Vec::with_capacity(loop_.uses.len());
            for use_ in &loop_.uses {
                if let Some((w, k)) = beyond(use_.edge) {
                    uses.push(EdgeUse {
                        edge: added[w].rails[k].0.ok_or(BlendError::Missing)?,
                        sense: Sense::Forward,
                    });
                    continue;
                }
                if let Some(&(w, [first, last])) = chained.get(&use_.edge) {
                    let rails = &added[w].rails;
                    if works[w].chain.pieces[first].floor == face {
                        let rides = &works[w].rides.rails;
                        let after = (last + 1..).take_while(|next| rides.contains_key(next));
                        let floors = (first..=last).chain(after).filter_map(|k| rails[k].0);
                        uses.extend(floors.map(|edge| EdgeUse {
                            edge,
                            sense: Sense::Forward,
                        }));
                    } else {
                        let beside = |k: usize, at_end: bool| {
                            let segment = works[w].rides.beside.get(&(k, at_end))?;
                            Some(EdgeUse {
                                edge: added[w].segments[*segment],
                                sense: Sense::Reversed,
                            })
                        };
                        uses.extend(beside(last, true));
                        let walls = rails[first..=last].iter().rev();
                        let walls = walls.flat_map(|(_, wall)| wall.iter().rev());
                        uses.extend(walls.map(|use_| EdgeUse {
                            sense: use_.sense.flipped(),
                            ..*use_
                        }));
                        uses.extend(beside(first, false));
                    }
                    continue;
                }
                uses.push(EdgeUse {
                    edge: edges[&use_.edge],
                    sense: use_.sense,
                });
                // Round an end face, the section comes between the two edges
                // the chain's end cuts short.
                let corner = head(body, use_).ok_or(BlendError::Missing)?;
                for (work, added) in works.iter().zip(&added) {
                    let cut = |side: usize| {
                        work.cut
                            .iter()
                            .find(|cut| cut.0 == use_.edge && cut.1 == corner && cut.3 == side)
                    };
                    let on_end = !work.chain.closed
                        && (work.chain.pieces.iter())
                            .all(|piece| ![piece.floor, piece.wall].contains(&face));
                    if !on_end {
                        continue;
                    }
                    for (side, sense) in [(0, Sense::Forward), (1, Sense::Reversed)] {
                        if let Some(&(_, _, joint, _)) = cut(side) {
                            uses.push(EdgeUse {
                                edge: added.sections[joint].ok_or(BlendError::Missing)?,
                                sense,
                            });
                        }
                    }
                }
            }
            loops.push(Loop { uses });
        }
        let new = builder
            .add_face(geometry.surface.clone(), geometry.sense, loops, t)
            .map_err(map_build_error)?;
        if geometry.window.is_some() {
            builder
                .set_face_window(new, geometry.window)
                .map_err(map_build_error)?;
        }
        if !geometry.outer.is_empty() {
            builder
                .set_face_outer(new, geometry.outer.clone())
                .map_err(map_build_error)?;
        }
        for pcurve in &geometry.pcurves {
            if let (false, Some(&edge)) =
                (shortened.contains(&pcurve.edge), edges.get(&pcurve.edge))
            {
                builder
                    .add_face_pcurve_with_sense(
                        new,
                        edge,
                        pcurve.curve.clone(),
                        pcurve.range,
                        pcurve.sense,
                    )
                    .map_err(map_build_error)?;
            }
        }
        tolerances.push((new, geometry.tolerance));
        faces.push(Some(new));
    }
    let mut bands = Vec::with_capacity(works.len());
    for (work, added) in works.iter().zip(&added) {
        bands.push(add_faces(&mut builder, work, added, t)?);
    }
    let beside: Vec<(FaceId, &[FaceId])> = works
        .iter()
        .zip(&bands)
        .map(|(work, bands)| (work.chain.floor, bands.as_slice()))
        .collect();
    close(&mut builder, body, &faces, &beside, t)?;
    let mut result = builder.build();
    for (face, tolerance) in tolerances {
        let _ = result.set_face_tolerance(face, tolerance);
    }
    Ok(Some(result))
}

fn add_edges(
    builder: &mut BodyBuilder,
    work: &Work,
    kept: &BTreeMap<VertexId, VertexId>,
    t: &Tolerances,
) -> Result<Added, BlendError> {
    let chain = &work.chain;
    let mut vertices: Vec<[VertexId; 2]> = Vec::with_capacity(work.joints.len());
    for (index, joint) in work.joints.iter().enumerate() {
        if let Some(tip) = joint.tip {
            vertices.push([*kept.get(&tip).ok_or(BlendError::Missing)?; 2]);
            continue;
        }
        // Both sections of a turn start in one point of the floor.
        let turn = |k: &usize| work.laid[*k].floor.is_none();
        let twin = (0..chain.pieces.len())
            .filter(turn)
            .map(|k| [false, true].map(|last| chain.joint_of(k, last)))
            .find(|pair| pair.contains(&index))
            .and_then(|[a, b]| vertices.get(a.min(b)).map(|known| known[0]));
        let mut add =
            |side: usize| builder.add_vertex_with_tolerance(joint.contacts[side], t.linear);
        let floor = twin.unwrap_or_else(|| add(0));
        let met = work.rides.twins.get(&index);
        let wall = met.map_or_else(|| add(1), |&known| vertices[known][1]);
        vertices.push([floor, wall]);
    }
    let edge = |builder: &mut BodyBuilder, bit: &Bit, from: VertexId, to: VertexId| {
        builder
            .add_edge_unchecked(bit.0.clone(), bit.1, from, to, t.linear)
            .map_err(map_build_error)
    };
    let mut sections = Vec::with_capacity(work.joints.len());
    for (joint, ends) in work.joints.iter().zip(&vertices) {
        sections.push(if joint.tip.is_some() {
            None
        } else {
            Some(edge(builder, &joint.section, ends[0], ends[1])?)
        });
    }
    let segments = work
        .rides
        .segments
        .iter()
        .map(|segment| {
            let [from, to] = segment.joints.map(|joint| vertices[joint][1]);
            edge(builder, &segment.bit, from, to)
        })
        .collect::<Result<Vec<_>, _>>()?;
    let mut rails = Vec::with_capacity(work.laid.len());
    for (k, laid) in work.laid.iter().enumerate() {
        let [from, to] = [false, true].map(|last| vertices[chain.joint_of(k, last)]);
        let floor = match &laid.floor {
            Some(bit) => Some(edge(builder, bit, from[0], to[0])?),
            None => None,
        };
        let wall = match work.rides.rails.get(&k) {
            Some(run) if run.is_empty() => vec![EdgeUse {
                edge: builder
                    .add_degenerated_edge(from[1], t)
                    .map_err(map_build_error)?,
                sense: Sense::Forward,
            }],
            Some(run) => run
                .iter()
                .map(|&(segment, sense)| EdgeUse {
                    edge: segments[segment],
                    sense,
                })
                .collect(),
            None => vec![EdgeUse {
                edge: edge(builder, &laid.wall, from[1], to[1])?,
                sense: Sense::Forward,
            }],
        };
        rails.push((floor, wall));
    }
    Ok(Added {
        vertices,
        sections,
        rails,
        segments,
    })
}

fn add_faces(
    builder: &mut BodyBuilder,
    work: &Work,
    added: &Added,
    t: &Tolerances,
) -> Result<Vec<FaceId>, BlendError> {
    let chain = &work.chain;
    let mut faces = Vec::with_capacity(work.laid.len());
    for (k, laid) in work.laid.iter().enumerate() {
        let [start, end] = [false, true].map(|last| chain.joint_of(k, last));
        let (floor, ref walls) = added.rails[k];
        let wall = walls.first().ok_or(BlendError::Missing)?.edge;
        let use_ = |edge, sense| EdgeUse { edge, sense };
        // A ball that only turns leaves a part of itself, with nothing of a
        // seam where it closes on a point.
        let turns = matches!(laid.surface, Surface::Sphere(_));
        let across = [start, end].map(|joint| added.sections[joint]);
        let shut = |builder: &mut BodyBuilder| {
            builder
                .add_degenerated_edge(added.vertices[start][0], t)
                .map_err(map_build_error)
        };
        let back = match floor {
            Some(edge) => Some(edge),
            None if turns => None,
            None => Some(shut(builder)?),
        };
        let mut tips = [None; 2];
        for (tip, joint) in tips.iter_mut().zip([start, end]) {
            if added.sections[joint].is_none() && !turns {
                let point = added.vertices[joint][0];
                let edge = builder.add_degenerated_edge(point, t);
                *tip = Some(edge.map_err(map_build_error)?);
            }
        }
        let [from, to] = [0, 1].map(|which: usize| across[which].or(tips[which]));
        let mut uses: Vec<EdgeUse> = Vec::with_capacity(5);
        uses.extend(from.map(|edge| use_(edge, Sense::Forward)));
        uses.extend(walls);
        uses.extend(to.map(|edge| use_(edge, Sense::Reversed)));
        uses.extend(back.map(|edge| use_(edge, Sense::Reversed)));
        let face = builder
            .add_face(laid.surface.clone(), laid.sense, vec![Loop { uses }], t)
            .map_err(map_build_error)?;
        faces.push(face);
        let Some(back) = back.filter(|_| !turns) else {
            continue;
        };
        for (at, tip) in [0.0, 1.0].into_iter().zip(tips) {
            if let Some(edge) = tip {
                iso(builder, face, edge, [at, 0.0], [0.0, 1.0])?;
            }
        }
        let still = work.rides.rails.get(&k).is_some_and(Vec::is_empty);
        if still || tips != [None; 2] {
            iso(builder, face, back, [0.0, 0.0], [1.0, 0.0])?;
            iso(builder, face, wall, [0.0, 1.0], [1.0, 0.0])?;
        }
        if floor.is_some() {
            continue;
        }
        for (edge, from, along) in [
            (across[0], [0.0, 0.0], [1.0, 0.0]),
            (across[1], [0.0, 1.0], [1.0, 0.0]),
            (Some(wall), [1.0, 0.0], [0.0, 1.0]),
            (Some(back), [0.0, 0.0], [0.0, 1.0]),
        ] {
            let edge = edge.ok_or(BlendError::Missing)?;
            iso(builder, face, edge, from, along)?;
        }
    }
    Ok(faces)
}

/// The straight curve of an edge in a strip's parameters, over `[0, 1]`.
fn iso(
    builder: &mut BodyBuilder,
    face: FaceId,
    edge: EdgeId,
    from: [f64; 2],
    along: [f64; 2],
) -> Result<(), BlendError> {
    let line = Line2::try_new(from.into(), along.into())
        .map(Curve2::Line)
        .map_err(|_| BlendError::Missing)?;
    builder
        .add_face_pcurve_with_sense(face, edge, line, (0.0, 1.0), None)
        .map(|_| ())
        .map_err(map_build_error)
}
