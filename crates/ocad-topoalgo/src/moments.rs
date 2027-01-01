//! Volume moments of a solid set (E-04): volume, first moments and second
//! moments about a reference point, by the divergence theorem over each
//! closed shell.
//!
//! With `q = p - c`, the identities `div(q) = 3`, `div(q q_i) = 4 q_i` and
//! `div(q q_i q_j) = 5 q_i q_j` turn every volume moment into a boundary
//! integral of `(q . n)` times a monomial of degree 0, 1 or 2. Each face
//! integral is reduced to a loop integral in the face's own parameters by
//! Green's theorem, the same boundary-integral route the exact volume takes
//! for spline faces: the inner integral of the density runs along one
//! parameter by adaptive Gauss rules, the outer one along the boundary edges
//! by the edge quadrature of [`crate::measure`].
//!
//! Every shell's degree-0 moment must reproduce the exact shell volume of
//! [`crate::measure::face_volume`]. A shell that does not is refused instead
//! of answered, so a wrong unwrapping or orientation never leaks out as a
//! wrong moment.

use nalgebra::{Matrix3, Point3, Vector3};
use ocad_brep::{Body, Surface};
use ocad_math::{Tolerances, deterministic};
use ocad_topo::{FaceId, Loop, ShellId, SolidId};

use crate::domain::{canonical_surface, geometric_plane, surface_to_uv_seeded};
use crate::measure::{boundary_edge_quadrature, face_volume};

const COMPONENTS: usize = 10;

type Density = [f64; COMPONENTS];

/// Gauss order of one adaptive panel.
const PANEL_ORDER: usize = 16;

/// Bisection depth limit of the adaptive inner integral.
const MAX_DEPTH: u32 = 8;

/// Carrier evaluations one body's moments may spend before the query is
/// refused instead of left running.
const EVALUATION_BUDGET: u64 = 20_000_000;

/// Relative agreement between a panel and its two halves that ends the
/// bisection, measured against the panel's absolute integral.
const PANEL_AGREEMENT: f64 = 1.0e-11;

/// How close in `v` two boundary nodes must lie to a pole for a jump in
/// `u` between them to count as a passage through it.
const POLE_REACH: f64 = 0.35;

/// Initial panel length along a non-linear parameter.
const PANEL_SPAN: f64 = std::f64::consts::PI / 8.0;

/// Relative agreement between the integrated and the exact shell volume,
/// against the sum of the faces' absolute volumes, below which the shell's
/// moments are accepted. A wrong unwrapping or orientation is off by a
/// whole face volume; two sound quadratures differ far below this.
const VOLUME_AGREEMENT: f64 = 1.0e-7;

/// The volume a boundary known to within `linear` leaves uncertain: the
/// body's bounding-box area times that tolerance. The sum of the faces'
/// absolute volumes is taken about the reference point, so it no longer
/// grows with the body's distance from the origin, and a sliver a millionth
/// thick, its section edges as true as the tolerance, needs this slack.
fn boundary_slack(body: &Body, tolerances: &Tolerances) -> f64 {
    crate::bounds::body_bounds(body)
        .filter(crate::bounds::BodyBounds::is_valid)
        .map_or(0.0, |bounds| {
            let d = bounds.max - bounds.min;
            2.0 * (d.x * d.y + d.y * d.z + d.z * d.x) * tolerances.linear
        })
}

/// Volume moments of a body about a reference point.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct VolumeMoments {
    /// The point the moments are taken about.
    pub reference: Point3<f64>,
    /// Enclosed volume.
    pub volume: f64,
    /// First moment `integral q dV`, `q = p - reference`.
    pub first: Vector3<f64>,
    /// Second moment `integral q q^T dV`.
    pub second: Matrix3<f64>,
}

/// Why the moments could not be integrated.
#[derive(Debug, Clone, PartialEq)]
pub(crate) enum MomentError {
    /// A face lies outside the integrator's support.
    Unsupported(String),
    /// A referenced entity has no bound geometry.
    Missing,
}

impl MomentError {
    pub(crate) fn reason(&self) -> String {
        match self {
            MomentError::Unsupported(reason) => reason.clone(),
            MomentError::Missing => "an entity of the body has no bound geometry".to_string(),
        }
    }
}

fn unsupported(reason: &str) -> MomentError {
    MomentError::Unsupported(reason.to_string())
}

/// The volume moments of every solid of `body` about `reference`, with
/// outer shells counted outward and voids subtracted.
pub(crate) fn body_moments(
    body: &Body,
    reference: Point3<f64>,
    tolerances: &Tolerances,
) -> Result<VolumeMoments, MomentError> {
    let rule = Rule::new();
    let slack = boundary_slack(body, tolerances);
    let mut total = [0.0; COMPONENTS];
    for index in 0..body.topo().len_solids() {
        let solid = body
            .solid(SolidId(index as u32))
            .map_err(|_| MomentError::Missing)?;
        let outer = shell_moments(body, solid.shell, reference, tolerances, &rule, slack)?;
        let outer_sign = outer[0].signum();
        add_scaled(&mut total, &outer, outer_sign);
        for void in solid.voids {
            let cavity = shell_moments(body, void, reference, tolerances, &rule, slack)?;
            add_scaled(&mut total, &cavity, -cavity[0].signum());
        }
    }
    Ok(VolumeMoments {
        reference,
        volume: total[0],
        first: Vector3::new(total[1], total[2], total[3]),
        second: Matrix3::new(
            total[4], total[5], total[6], total[5], total[7], total[8], total[6], total[8],
            total[9],
        ),
    })
}

/// Moments of the region one closed shell bounds, scaled from the raw
/// boundary integrals (`1/3`, `1/4`, `1/5` by degree) and checked against
/// the exact shell volume.
fn shell_moments(
    body: &Body,
    shell: ShellId,
    reference: Point3<f64>,
    tolerances: &Tolerances,
    rule: &Rule,
    slack: f64,
) -> Result<Density, MomentError> {
    let faces = body.topo().shell_faces(shell).ok_or(MomentError::Missing)?;
    let mut raw = [0.0; COMPONENTS];
    let mut exact = 0.0;
    let mut exact_scale = 0.0;
    for use_ in faces {
        let face_exact = face_volume(body, use_, tolerances)
            .map_err(|_| unsupported("the exact volume does not support a face of this body"))?;
        exact += face_exact;
        exact_scale += face_exact.abs();
        let integral = face_integral(body, use_.face, reference, rule)?;
        add_scaled(&mut raw, &integral, 1.0);
    }
    let mut moments = raw;
    moments[0] /= 3.0;
    for value in &mut moments[1..4] {
        *value /= 4.0;
    }
    for value in &mut moments[4..] {
        *value /= 5.0;
    }
    let bound = VOLUME_AGREEMENT * exact_scale.max(exact.abs()) + slack + f64::MIN_POSITIVE;
    if !(moments[0] - exact).abs().le(&bound) {
        return Err(MomentError::Unsupported(format!(
            "the moment integration of shell {} gives volume {} against the exact {}",
            shell.0, moments[0], exact
        )));
    }
    Ok(moments)
}

/// The raw boundary integral `integral (q . n_out) m(q) dA` of one face for
/// the ten monomials `m` of degree 0 to 2.
fn face_integral(
    body: &Body,
    face: FaceId,
    reference: Point3<f64>,
    rule: &Rule,
) -> Result<Density, MomentError> {
    let geometry = body.face(face).map_err(|_| MomentError::Missing)?;
    let loops = body.topo().face_loops(face).ok_or(MomentError::Missing)?;
    let canonical = canonical_surface(&geometry.surface);
    let surface = canonical.as_ref().unwrap_or(&geometry.surface);
    if let Some(plane) = geometric_plane(surface) {
        let normal = body.face_outward_normal(face, plane.normal());
        return planar_face_integral(body, loops, plane.origin(), normal, reference, rule);
    }
    let carrier = Carrier::new(surface);
    let mut bounded = false;
    for loop_ in loops {
        for use_ in &loop_.uses {
            bounded |= !body
                .edge(use_.edge)
                .map_err(|_| MomentError::Missing)?
                .degenerated;
        }
    }
    if !bounded {
        // No loop runs anywhere but along poles or single vertices: the
        // face covers its carrier's whole natural domain.
        let sign = if geometry.sense { 1.0 } else { -1.0 };
        let mut integral = carrier.natural_integral(reference, rule)?;
        scale(&mut integral, sign);
        return Ok(integral);
    }
    if let Surface::Sphere(sphere) = surface {
        return ball_face_integral(body, loops, sphere, geometry.sense, reference);
    }
    carrier.loop_integral(body, loops, geometry.sense, reference, rule)
}

/// Green's theorem on a ball's face about an axis chosen for the face, so no
/// outline comes near the one pole where the potential is singular: the
/// densities integrated along the meridians from the pole opposite it. The
/// outline fixes the integral up to whole spheres, and the area says which.
fn ball_face_integral(
    body: &Body,
    loops: &[Loop],
    sphere: &ocad_geom::Sphere,
    sense: bool,
    reference: Point3<f64>,
) -> Result<Density, MomentError> {
    /// The share of the ball below which an area is rounding.
    const SPECK: f64 = 1.0e-9;
    let (center, radius) = (sphere.center(), sphere.radius());
    // Outline nodes as directions from the centre, with their weighted rates.
    let mut nodes: Vec<(Vector3<f64>, Vector3<f64>)> = Vec::new();
    for use_ in loops.iter().flat_map(|loop_| &loop_.uses) {
        let edge = body.edge(use_.edge).map_err(|_| MomentError::Missing)?;
        if edge.degenerated {
            continue;
        }
        let (t0, t1) = edge.range;
        let (first, last) = if use_.sense.is_forward() {
            (t0, t1)
        } else {
            (t1, t0)
        };
        for (t, weight) in quadrature_by_span(&edge.curve, first, last) {
            let out = edge.curve.point(t).map_err(|_| MomentError::Missing)? - center;
            let rate = edge.curve.derivative(t).map_err(|_| MomentError::Missing)?;
            let size = out.norm();
            nodes.push((out / size, rate * (weight / size)));
        }
    }
    let pole = -farthest_direction(&nodes);
    let xs = ocad_math::gauss_points::gauss_points(PANEL_ORDER);
    let ws = ocad_math::gauss_points::gauss_weights(PANEL_ORDER);
    // The densities per radian of longitude and their area, along the
    // meridian towards `side` as far as `reach`.
    let along = |side: Vector3<f64>, reach: f64| -> (Density, f64) {
        let mut sum = [0.0; COMPONENTS];
        for (&x, &w) in xs.iter().zip(&ws) {
            let angle = 0.5 * reach * (1.0 + x);
            let (s, c) = (deterministic::sin(angle), deterministic::cos(angle));
            let out = pole * c + side * s;
            let area = 0.5 * reach * w * radius * radius * s;
            add_scaled(
                &mut sum,
                &density(center + out * radius - reference, out),
                area,
            );
        }
        (sum, radius * radius * (1.0 - deterministic::cos(reach)))
    };
    let mut total = [0.0; COMPONENTS];
    let mut area = 0.0;
    for (out, rate) in nodes {
        let across = out - pole * pole.dot(&out);
        let off = across.norm();
        if off <= 1.0e-12 {
            continue;
        }
        let turn = pole.dot(&out.cross(&rate)) / (off * off);
        let reach = deterministic::atan2(off, pole.dot(&out));
        let (value, swept) = along(across / off, reach);
        add_scaled(&mut total, &value, turn);
        area += swept * turn;
    }
    let sign = if sense { 1.0 } else { -1.0 };
    let whole = 4.0 * std::f64::consts::PI * radius * radius;
    let share = sign * area / whole;
    // A ball bounded by its seam alone, in one edge or in two that coincide,
    // sweeps nothing; a face within the tolerance of nothing is no face.
    let missing = 1.0 - (share - SPECK).ceil();
    if missing != 0.0 {
        const MERIDIANS: usize = 12;
        let side = pole
            .cross(&if pole.x.abs() < 0.6 {
                Vector3::x()
            } else {
                Vector3::y()
            })
            .normalize();
        let other = pole.cross(&side);
        let step = std::f64::consts::TAU / MERIDIANS as f64;
        for k in 0..MERIDIANS {
            let turn = step * k as f64;
            let towards = side * deterministic::cos(turn) + other * deterministic::sin(turn);
            let (value, _) = along(towards, std::f64::consts::PI);
            add_scaled(&mut total, &value, sign * missing * step);
        }
    }
    Ok(total)
}

/// The direction that keeps farthest from every node of an outline, among
/// directions spread evenly over the ball.
fn farthest_direction(nodes: &[(Vector3<f64>, Vector3<f64>)]) -> Vector3<f64> {
    const TRIED: usize = 200;
    /// The turn between neighbours of a golden spiral, radians.
    const GOLDEN: f64 = 2.399_963_229_728_653;
    let mut best = (f64::INFINITY, Vector3::z());
    for k in 0..TRIED {
        let height = 1.0 - (2 * k + 1) as f64 / TRIED as f64;
        let around = (1.0 - height * height).sqrt();
        let turn = GOLDEN * k as f64;
        let tried = Vector3::new(
            around * deterministic::cos(turn),
            around * deterministic::sin(turn),
            height,
        );
        let nearest = nodes
            .iter()
            .map(|(out, _)| tried.dot(out))
            .fold(f64::NEG_INFINITY, f64::max);
        if nearest < best.0 {
            best = (nearest, tried);
        }
    }
    best.1
}

/// Quadrature of an edge span by span: a rule across the knots of a curve
/// fitted to an intersection sees its rate break at each of them, and misses
/// the seventh digit.
fn quadrature_by_span(curve: &ocad_brep::Curve3, first: f64, last: f64) -> Vec<(f64, f64)> {
    const ORDER: usize = 6;
    let ocad_brep::Curve3::Spline(spline) = curve else {
        return boundary_edge_quadrature(curve, first, last);
    };
    let (lo, hi) = (first.min(last), first.max(last));
    let mut cuts = vec![lo, hi];
    cuts.extend(spline.knots().iter().copied().filter(|&k| k > lo && k < hi));
    if cuts.len() <= 32 {
        return boundary_edge_quadrature(curve, first, last);
    }
    cuts.sort_by(f64::total_cmp);
    cuts.dedup();
    let sign = if last >= first { 1.0 } else { -1.0 };
    let xs = ocad_math::gauss_points::gauss_points(ORDER);
    let ws = ocad_math::gauss_points::gauss_weights(ORDER);
    cuts.windows(2)
        .flat_map(|pair| {
            let (mid, half) = (0.5 * (pair[0] + pair[1]), 0.5 * (pair[1] - pair[0]));
            xs.iter()
                .zip(&ws)
                .map(move |(&x, &w)| (mid + half * x, half * sign * w))
        })
        .collect()
}

/// Quadrature of an edge that comes close to the axis its carrier turns
/// round: the longitude turns fast there, so the panels shrink towards the
/// closest place.
fn quadrature_past_axis(
    curve: &ocad_brep::Curve3,
    (first, last): (f64, f64),
    axis: Option<(Point3<f64>, Vector3<f64>)>,
) -> Result<Vec<(f64, f64)>, MomentError> {
    const SAMPLES: usize = 64;
    /// How close, against the edge's farthest place, counts as close.
    const CLOSE: f64 = 0.2;
    /// The halvings towards a place on the axis itself.
    const HALVINGS: usize = 24;
    let Some((origin, dir)) = axis else {
        return Ok(boundary_edge_quadrature(curve, first, last));
    };
    let plain = || quadrature_by_span(curve, first, last);
    let off = |t: f64| -> Result<f64, MomentError> {
        let p = curve.point(t).map_err(|_| MomentError::Missing)? - origin;
        Ok(p.cross(&dir).norm())
    };
    let at = |k: usize| crate::projection::parameter_at((first, last), k, SAMPLES);
    let mut nearest = (f64::INFINITY, 0);
    let mut farthest = 0.0_f64;
    for k in 0..=SAMPLES {
        let r = off(at(k))?;
        farthest = farthest.max(r);
        if r < nearest.0 {
            nearest = (r, k);
        }
    }
    // An edge that ends on the axis runs along a meridian there.
    if nearest.0 > CLOSE * farthest || nearest.1 == 0 || nearest.1 == SAMPLES {
        return Ok(plain());
    }
    let (mut lo, mut hi) = (at(nearest.1 - 1), at(nearest.1 + 1));
    for _ in 0..60 {
        let (a, b) = (lo + (hi - lo) / 3.0, hi - (hi - lo) / 3.0);
        if off(a)? <= off(b)? {
            hi = b;
        } else {
            lo = a;
        }
    }
    let place = 0.5 * (lo + hi);
    let closest = off(place)?;
    let mut cuts = vec![first, place, last];
    for end in [first, last] {
        let mut step = end - place;
        for _ in 0..HALVINGS {
            step *= 0.5;
            cuts.push(place + step);
            if off(place + step)? <= 2.0 * closest {
                break;
            }
        }
    }
    cuts.sort_by(f64::total_cmp);
    if last < first {
        cuts.reverse();
    }
    Ok(cuts
        .windows(2)
        .filter(|pair| pair[0] != pair[1])
        .flat_map(|pair| quadrature_by_span(curve, pair[0], pair[1]))
        .collect())
}

/// The box the face's loops span in the unwrapped parameters they walk in,
/// pole runs included; the carrier's natural bounds for a face whose loops
/// run nowhere but along poles. `None` when neither is finite.
pub(crate) fn face_parameter_box(
    body: &Body,
    face: FaceId,
    carrier: &Carrier,
) -> Result<Option<(f64, f64, f64, f64)>, MomentError> {
    let geometry = body.face(face).map_err(|_| MomentError::Missing)?;
    let loops = body.topo().face_loops(face).ok_or(MomentError::Missing)?;
    let (mut u0, mut u1, mut v0, mut v1) = (
        f64::INFINITY,
        f64::NEG_INFINITY,
        f64::INFINITY,
        f64::NEG_INFINITY,
    );
    for loop_ in loops {
        let walk = carrier.walk(body, loop_, geometry.sense != carrier.left_handed)?;
        for node in &walk.nodes {
            u0 = u0.min(node.u);
            u1 = u1.max(node.u);
            v0 = v0.min(node.v);
            v1 = v1.max(node.v);
        }
        for run in &walk.poles {
            u0 = u0.min(run.u0.min(run.u1));
            u1 = u1.max(run.u0.max(run.u1));
            v0 = v0.min(run.v);
            v1 = v1.max(run.v);
        }
    }
    if u0.is_finite() && u1.is_finite() && v0.is_finite() && v1.is_finite() {
        return Ok(Some((u0, u1, v0, v1)));
    }
    let (a, b, c, d) = carrier.bounds;
    Ok((a.is_finite() && b.is_finite() && c.is_finite() && d.is_finite()).then_some((a, b, c, d)))
}

/// The ten densities `(q . n) m(q)` at one sample.
fn density(q: Vector3<f64>, n: Vector3<f64>) -> Density {
    let flux = q.dot(&n);
    [
        flux,
        flux * q.x,
        flux * q.y,
        flux * q.z,
        flux * q.x * q.x,
        flux * q.x * q.y,
        flux * q.x * q.z,
        flux * q.y * q.y,
        flux * q.y * q.z,
        flux * q.z * q.z,
    ]
}

fn add_scaled(total: &mut Density, value: &Density, factor: f64) {
    for (slot, item) in total.iter_mut().zip(value) {
        *slot += factor * item;
    }
}

fn scale(value: &mut Density, factor: f64) {
    for slot in value.iter_mut() {
        *slot *= factor;
    }
}

/// One Gauss-Legendre panel rule.
struct Rule {
    xs: Vec<f64>,
    ws: Vec<f64>,
    evaluations: std::cell::Cell<u64>,
}

impl Rule {
    fn new() -> Rule {
        Rule {
            xs: ocad_math::gauss_points::gauss_points(PANEL_ORDER),
            ws: ocad_math::gauss_points::gauss_weights(PANEL_ORDER),
            evaluations: std::cell::Cell::new(0),
        }
    }

    /// The panel integral of `f` on `[a, b]` and the panel integral of `|f|`.
    fn panel(
        &self,
        a: f64,
        b: f64,
        f: &mut dyn FnMut(f64) -> Result<Density, MomentError>,
    ) -> Result<(Density, Density), MomentError> {
        let spent = self.evaluations.get() + self.xs.len() as u64;
        if spent > EVALUATION_BUDGET {
            return Err(unsupported(
                "the moment integration exceeds its evaluation budget",
            ));
        }
        self.evaluations.set(spent);
        let mid = 0.5 * (a + b);
        let half = 0.5 * (b - a);
        let mut sum = [0.0; COMPONENTS];
        let mut magnitude = [0.0; COMPONENTS];
        for (&x, &w) in self.xs.iter().zip(&self.ws) {
            let value = f(mid + half * x)?;
            for ((total, size), item) in sum.iter_mut().zip(magnitude.iter_mut()).zip(value) {
                let term = w * half * item;
                *total += term;
                *size += term.abs();
            }
        }
        Ok((sum, magnitude))
    }

    /// The integral of `f` from `a` to `b` (either order), split into
    /// panels of at most `span` and bisected until each panel agrees with
    /// its halves. Without a `span` the integrand is a polynomial of low
    /// degree: one panel is exact, and halves would only differ by rounding,
    /// which can stay above the agreement down to the deepest level.
    fn integrate(
        &self,
        a: f64,
        b: f64,
        span: Option<f64>,
        breaks: &[f64],
        f: &mut dyn FnMut(f64) -> Result<Density, MomentError>,
    ) -> Result<Density, MomentError> {
        if a == b {
            return Ok([0.0; COMPONENTS]);
        }
        let (lo, hi, sign) = if a < b { (a, b, 1.0) } else { (b, a, -1.0) };
        let mut cuts = vec![lo];
        cuts.extend(breaks.iter().copied().filter(|&t| t > lo && t < hi));
        cuts.push(hi);
        cuts.sort_by(f64::total_cmp);
        cuts.dedup();
        let mut total = [0.0; COMPONENTS];
        for pair in cuts.windows(2) {
            let (left, right) = (pair[0], pair[1]);
            let pieces = match span {
                Some(span) => ((right - left) / span).ceil().clamp(1.0, 256.0) as usize,
                None => 1,
            };
            let step = (right - left) / pieces as f64;
            for index in 0..pieces {
                let x0 = left + step * index as f64;
                let x1 = if index + 1 == pieces {
                    right
                } else {
                    x0 + step
                };
                let (whole, _) = self.panel(x0, x1, f)?;
                let piece = if span.is_some() {
                    self.refine(x0, x1, whole, 0, f)?
                } else {
                    whole
                };
                add_scaled(&mut total, &piece, 1.0);
            }
        }
        scale(&mut total, sign);
        Ok(total)
    }

    /// The composite panel integral of `f` from `a` to `b` without
    /// bisection: the outer rule over an inner adaptive integral, whose
    /// value is not smooth below its own agreement and would bisect
    /// without end.
    fn integrate_fixed(
        &self,
        a: f64,
        b: f64,
        span: f64,
        breaks: &[f64],
        f: &mut dyn FnMut(f64) -> Result<Density, MomentError>,
    ) -> Result<Density, MomentError> {
        if a == b {
            return Ok([0.0; COMPONENTS]);
        }
        let (lo, hi, sign) = if a < b { (a, b, 1.0) } else { (b, a, -1.0) };
        let mut cuts = vec![lo];
        cuts.extend(breaks.iter().copied().filter(|&t| t > lo && t < hi));
        cuts.push(hi);
        cuts.sort_by(f64::total_cmp);
        cuts.dedup();
        let mut total = [0.0; COMPONENTS];
        for pair in cuts.windows(2) {
            let (left, right) = (pair[0], pair[1]);
            let pieces = ((right - left) / span).ceil().clamp(1.0, 256.0) as usize;
            let step = (right - left) / pieces as f64;
            for index in 0..pieces {
                let x0 = left + step * index as f64;
                let x1 = if index + 1 == pieces {
                    right
                } else {
                    x0 + step
                };
                let (piece, _) = self.panel(x0, x1, f)?;
                add_scaled(&mut total, &piece, 1.0);
            }
        }
        scale(&mut total, sign);
        Ok(total)
    }

    fn refine(
        &self,
        a: f64,
        b: f64,
        whole: Density,
        depth: u32,
        f: &mut dyn FnMut(f64) -> Result<Density, MomentError>,
    ) -> Result<Density, MomentError> {
        let mid = 0.5 * (a + b);
        let (left, left_abs) = self.panel(a, mid, f)?;
        let (right, right_abs) = self.panel(mid, b, f)?;
        let mut halves = left;
        add_scaled(&mut halves, &right, 1.0);
        let agreed = (0..COMPONENTS).all(|k| {
            let magnitude = left_abs[k] + right_abs[k];
            (halves[k] - whole[k]).abs() <= PANEL_AGREEMENT * magnitude
        });
        if agreed || depth >= MAX_DEPTH || !(mid > a && mid < b) {
            return Ok(halves);
        }
        let mut total = self.refine(a, mid, left, depth + 1, f)?;
        let upper = self.refine(mid, b, right, depth + 1, f)?;
        add_scaled(&mut total, &upper, 1.0);
        Ok(total)
    }
}

/// Green's theorem on a planar face in the plane's own orthonormal frame:
/// `integral_D f ds dt = loop integral of P dt`, `P = integral f ds`.
fn planar_face_integral(
    body: &Body,
    loops: &[Loop],
    origin: Point3<f64>,
    normal: Vector3<f64>,
    reference: Point3<f64>,
    rule: &Rule,
) -> Result<Density, MomentError> {
    let n = normal
        .try_normalize(f64::MIN_POSITIVE)
        .ok_or_else(|| unsupported("a planar face has no normal"))?;
    let seed = if n.x.abs() < 0.9 {
        Vector3::x()
    } else {
        Vector3::y()
    };
    let e1 = (seed - n * seed.dot(&n)).normalize();
    let e2 = n.cross(&e1);
    let base = origin - reference;
    let f = |s: f64, t: f64| density(base + e1 * s + e2 * t, n);
    let mut s_ref: Option<f64> = None;
    let mut total = [0.0; COMPONENTS];
    for loop_ in loops {
        for use_ in &loop_.uses {
            let edge = body.edge(use_.edge).map_err(|_| MomentError::Missing)?;
            if edge.degenerated {
                continue;
            }
            let (t0, t1) = edge.range;
            let (start, end) = if use_.sense.is_forward() {
                (t0, t1)
            } else {
                (t1, t0)
            };
            for (param, weight) in quadrature_by_span(&edge.curve, start, end) {
                let p = edge.curve.point(param).map_err(|_| MomentError::Missing)?;
                let dp = edge
                    .curve
                    .derivative(param)
                    .map_err(|_| MomentError::Missing)?;
                let local = p - origin;
                let (s, t) = (local.dot(&e1), local.dot(&e2));
                let dt = dp.dot(&e2) * weight;
                let anchor = *s_ref.get_or_insert(s);
                let potential = rule.integrate(anchor, s, None, &[], &mut |x| Ok(f(x, t)))?;
                add_scaled(&mut total, &potential, dt);
            }
        }
    }
    Ok(total)
}

/// One boundary quadrature node in the face's unwrapped parameters, with
/// the parameter rates already multiplied by the quadrature weight.
#[derive(Clone, Copy)]
struct Node {
    u: f64,
    v: f64,
    du: f64,
    dv: f64,
}

/// A collapsed pole edge: a straight run in `u` at constant `v`.
#[derive(Clone, Copy)]
struct PoleRun {
    u0: f64,
    u1: f64,
    v: f64,
}

/// A loop walked in unwrapped parameters.
struct LoopWalk {
    nodes: Vec<Node>,
    poles: Vec<PoleRun>,
    /// Whether an edge runs through a pole between two nodes, where `u`
    /// jumps along the edge.
    crosses_pole: bool,
    winding_u: i64,
    winding_v: i64,
}

/// A curved face carrier, with the parameter facts the walk needs.
pub(crate) struct Carrier<'a> {
    surface: &'a Surface,
    /// Whether the carrier of revolution sits on a left-handed frame: a
    /// face's sense is read against the right-handed normal, so its loops
    /// run clockwise in these parameters where they would otherwise run
    /// counter-clockwise.
    left_handed: bool,
    period_u: Option<f64>,
    period_v: Option<f64>,
    bounds: (f64, f64, f64, f64),
    linear_u: bool,
    linear_v: bool,
    knots_u: Vec<f64>,
    knots_v: Vec<f64>,
}

impl<'a> Carrier<'a> {
    pub(crate) fn new(surface: &'a Surface) -> Carrier<'a> {
        let (pu, pv) = crate::projection::surface_periods(surface);
        let (linear_u, linear_v) = match surface {
            Surface::Cylinder(_) | Surface::Cone(_) => (false, true),
            Surface::Extrusion(_) => (false, true),
            _ => (false, false),
        };
        let (knots_u, knots_v) = match surface {
            Surface::Spline(spline) => (spline.knots_u().to_vec(), spline.knots_v().to_vec()),
            _ => (Vec::new(), Vec::new()),
        };
        let frame = match surface {
            Surface::Cylinder(c) => Some((c.x_dir(), c.y_dir(), c.axis())),
            Surface::Cone(c) => Some((c.x_dir(), c.y_dir(), c.axis())),
            Surface::Sphere(c) => Some((c.x_dir(), c.y_dir(), c.z_dir())),
            Surface::Torus(c) => Some((c.x_dir(), c.y_dir(), c.z_dir())),
            _ => None,
        };
        let left_handed = frame.is_some_and(|(x, y, z)| z.dot(&x.cross(&y)) < 0.0);
        Carrier {
            surface,
            left_handed,
            period_u: (pu > 0.0).then_some(pu),
            period_v: (pv > 0.0).then_some(pv),
            bounds: surface.uv_bounds(),
            linear_u,
            linear_v,
            knots_u,
            knots_v,
        }
    }

    /// The axis the carrier turns round along `u`.
    fn axis(&self) -> Option<(Point3<f64>, Vector3<f64>)> {
        match self.surface {
            Surface::Revolution(s) => Some((s.origin, s.dir)),
            Surface::Cone(s) => Some((s.apex(), s.axis())),
            Surface::Cylinder(s) => Some((s.origin(), s.axis())),
            Surface::Torus(s) => Some((s.center(), s.z_dir())),
            _ => None,
        }
    }

    /// Whether each parameter is periodic.
    pub(crate) fn periods(&self) -> (Option<f64>, Option<f64>) {
        (self.period_u, self.period_v)
    }

    pub(crate) fn periodic(&self) -> (bool, bool) {
        (self.period_u.is_some(), self.period_v.is_some())
    }

    /// The parameter inside the natural domain on a periodic axis.
    fn wrap(value: f64, lo: f64, period: Option<f64>) -> f64 {
        match period {
            Some(p) if lo.is_finite() => lo + (value - lo).rem_euclid(p),
            _ => value,
        }
    }

    fn unwrap_near(raw: f64, anchor: Option<f64>, period: Option<f64>) -> f64 {
        match (anchor, period) {
            (Some(anchor), Some(p)) => raw + ((anchor - raw) / p).round() * p,
            _ => raw,
        }
    }

    pub(crate) fn partials(
        &self,
        u: f64,
        v: f64,
    ) -> Result<ocad_brep::SurfacePartials, MomentError> {
        let u = Self::wrap(u, self.bounds.0, self.period_u);
        let v = Self::wrap(v, self.bounds.2, self.period_v);
        self.surface
            .point_and_derivatives(u, v)
            .map_err(|_| unsupported("a face carrier cannot be evaluated at a boundary node"))
    }

    fn density_at(&self, u: f64, v: f64, reference: Point3<f64>) -> Result<Density, MomentError> {
        let (point, su, sv) = self.partials(u, v)?;
        Ok(density(point - reference, su.cross(&sv)))
    }

    pub(crate) fn uv(
        &self,
        p: Point3<f64>,
        seed: Option<(f64, f64)>,
    ) -> Result<(f64, f64), MomentError> {
        let wrapped = seed.map(|(u, v)| {
            (
                Self::wrap(u, self.bounds.0, self.period_u),
                Self::wrap(v, self.bounds.2, self.period_v),
            )
        });
        let (raw_u, raw_v) = surface_to_uv_seeded(self.surface, p, wrapped)
            .map_err(|_| unsupported("a boundary point has no face parameters"))?;
        Ok((
            Self::unwrap_near(raw_u, seed.map(|s| s.0), self.period_u),
            Self::unwrap_near(raw_v, seed.map(|s| s.1), self.period_v),
        ))
    }

    fn span(&self, linear: bool) -> Option<f64> {
        (!linear).then_some(PANEL_SPAN)
    }

    /// Knot breaks shifted by whole periods so they cover `[a, b]`.
    fn breaks(knots: &[f64], period: Option<f64>, a: f64, b: f64) -> Vec<f64> {
        let (lo, hi) = if a <= b { (a, b) } else { (b, a) };
        match period {
            Some(p) if !knots.is_empty() => {
                let first = knots[0];
                let turns_lo = ((lo - first) / p).floor() as i64 - 1;
                let turns_hi = ((hi - first) / p).ceil() as i64 + 1;
                let mut out = Vec::new();
                for turn in turns_lo..=turns_hi {
                    for knot in knots {
                        let shifted = knot + turn as f64 * p;
                        if shifted > lo && shifted < hi {
                            out.push(shifted);
                        }
                    }
                }
                out
            }
            _ => knots.to_vec(),
        }
    }

    /// `integral_{a}^{b} f(x, v) dx` along `u`.
    fn along_u(
        &self,
        a: f64,
        b: f64,
        v: f64,
        reference: Point3<f64>,
        rule: &Rule,
    ) -> Result<Density, MomentError> {
        if self.axis().is_some() {
            return self.along_turn((a, b), v, reference);
        }
        let breaks = Self::breaks(&self.knots_u, self.period_u, a, b);
        rule.integrate(a, b, self.span(self.linear_u), &breaks, &mut |u| {
            self.density_at(u, v, reference)
        })
    }

    /// [`Self::along_u`] round an axis: a point there and the normal turn
    /// with the angle, so the densities hold no harmonic beyond the third and
    /// a few samples give their antiderivative exactly.
    fn along_turn(
        &self,
        (a, b): (f64, f64),
        v: f64,
        reference: Point3<f64>,
    ) -> Result<Density, MomentError> {
        const SAMPLES: usize = 12;
        const HARMONICS: usize = 3;
        let mut total = [0.0; COMPONENTS];
        for k in 0..SAMPLES {
            let u = std::f64::consts::TAU * k as f64 / SAMPLES as f64;
            // The antiderivative's share of this sample.
            let mut share = b - a;
            for m in 1..=HARMONICS {
                let m = m as f64;
                share +=
                    2.0 / m * (deterministic::sin(m * (b - u)) - deterministic::sin(m * (a - u)));
            }
            let value = self.density_at(u, v, reference)?;
            add_scaled(&mut total, &value, share / SAMPLES as f64);
        }
        Ok(total)
    }

    /// `integral_{a}^{b} f(u, y) dy` along `v`.
    fn along_v(
        &self,
        a: f64,
        b: f64,
        u: f64,
        reference: Point3<f64>,
        rule: &Rule,
    ) -> Result<Density, MomentError> {
        let breaks = Self::breaks(&self.knots_v, self.period_v, a, b);
        rule.integrate(a, b, self.span(self.linear_v), &breaks, &mut |v| {
            self.density_at(u, v, reference)
        })
    }

    /// A face with no loops covers the carrier's natural domain.
    fn natural_integral(
        &self,
        reference: Point3<f64>,
        rule: &Rule,
    ) -> Result<Density, MomentError> {
        let (u0, u1, v0, v1) = self.bounds;
        if !(u0.is_finite() && u1.is_finite() && v0.is_finite() && v1.is_finite()) {
            return Err(unsupported(
                "a face without loops lies on an unbounded carrier",
            ));
        }
        let breaks = Self::breaks(&self.knots_u, self.period_u, u0, u1);
        rule.integrate_fixed(u0, u1, PANEL_SPAN, &breaks, &mut |u| {
            self.along_v(v0, v1, u, reference, rule)
        })
    }

    /// Whether the carrier collapses to a point along `v = const`, as a
    /// sphere does at its poles and a cone at its apex.
    fn is_pole(&self, v: f64) -> Result<bool, MomentError> {
        if self.period_u.is_none() {
            return Ok(false);
        }
        let (_, su, sv) = self.partials(0.0, v)?;
        Ok(su.norm() <= 1.0e-9 * sv.norm().max(f64::MIN_POSITIVE))
    }

    /// The pole two consecutive boundary nodes straddle: both lie near the
    /// same collapsed end of the carrier and `u` turns by more than a
    /// quarter period between them, which only a passage through the pole
    /// explains.
    fn crossed_pole(&self, u0: f64, v0: f64, u1: f64, v1: f64) -> Result<Option<f64>, MomentError> {
        let Some(period) = self.period_u else {
            return Ok(None);
        };
        if (u1 - u0).abs() <= 0.25 * period {
            return Ok(None);
        }
        let (_, _, v_min, v_max) = self.bounds;
        for end in [v_min, v_max] {
            let near = |v: f64| (v - end).abs() <= POLE_REACH;
            if end.is_finite() && near(v0) && near(v1) && self.is_pole(end)? {
                return Ok(Some(end));
            }
        }
        Ok(None)
    }

    /// The run along a pole from `from` to the branch of `to`, in the
    /// direction that keeps the face on the loop's left: increasing `u` at a
    /// pole below the face, decreasing at a pole above it, both flipped on a
    /// face whose sense opposes its carrier. A run that comes back to its
    /// own `u` closes a whole period when the loop returns along the same
    /// edge, as a seam bounded at the pole does.
    fn pole_run(
        &self,
        from: f64,
        to: f64,
        v_pole: f64,
        v_face: f64,
        sense: bool,
        twin: bool,
    ) -> PoleRun {
        let period = self.period_u.unwrap_or(std::f64::consts::TAU);
        let below = if v_face > v_pole { 1.0 } else { -1.0 };
        let direction = if sense { below } else { -below };
        let mut delta = direction * (direction * (to - from)).rem_euclid(period);
        if twin && delta.abs() <= 1.0e-9 * period {
            delta = direction * period;
        }
        if (delta.abs() - period).abs() <= 1.0e-9 * period && !twin {
            // A full turn only closes round a seam; anything else meets
            // its own meridian again.
            delta = 0.0;
        }
        PoleRun {
            u0: from,
            u1: from + delta,
            v: v_pole,
        }
    }

    fn walk(&self, body: &Body, loop_: &Loop, sense: bool) -> Result<LoopWalk, MomentError> {
        let topo = body.topo();
        let mut nodes = Vec::new();
        let mut poles = Vec::new();
        let mut cursor: Option<(f64, f64)> = None;
        let mut start: Option<(f64, f64)> = None;
        // A pole the loop reached, with the edge that led there, before
        // the run along it is known from the node that leaves it.
        let mut pending: Option<(f64, Option<ocad_topo::EdgeId>)> = None;
        // A pole the loop opens on, closed against the last node.
        let mut opening: Option<f64> = None;
        let mut first_edge: Option<ocad_topo::EdgeId> = None;
        let mut last_edge: Option<ocad_topo::EdgeId> = None;
        let mut crosses_pole = false;
        for use_ in &loop_.uses {
            let edge = body.edge(use_.edge).map_err(|_| MomentError::Missing)?;
            if edge.degenerated {
                // A collapsed edge marks a pole; how far the loop runs along
                // it follows from the nodes on either side. On a carrier that
                // does not close, that is the step from one to the other.
                if self.period_u.is_none() {
                    continue;
                }
                let vertex = topo.edge_start(use_.edge).ok_or(MomentError::Missing)?;
                let pole = body.point(vertex).map_err(|_| MomentError::Missing)?;
                let (_, v) = self.uv(pole, cursor)?;
                if last_edge.is_none() {
                    opening = Some(v);
                } else {
                    pending = Some((v, last_edge));
                }
                continue;
            }
            first_edge.get_or_insert(use_.edge);
            let (t0, t1) = edge.range;
            let (first, last) = if use_.sense.is_forward() {
                (t0, t1)
            } else {
                (t1, t0)
            };
            // Edge ends are never inverted for `u`: at a pole it is
            // undefined. Each node unwraps next to the node before it.
            let mut previous = cursor;
            let mut quadrature = quadrature_past_axis(&edge.curve, (first, last), self.axis())?;
            if last >= first {
                quadrature.sort_by(|a, b| a.0.total_cmp(&b.0));
            } else {
                quadrature.sort_by(|a, b| b.0.total_cmp(&a.0));
            }
            for (param, weight) in quadrature {
                let p = edge.curve.point(param).map_err(|_| MomentError::Missing)?;
                let dp = edge
                    .curve
                    .derivative(param)
                    .map_err(|_| MomentError::Missing)?;
                let (mut u, v) = self.uv(p, previous)?;
                let run = match (pending.take(), previous) {
                    (Some((v_pole, before)), Some((pu, _))) => {
                        // Leaving a pole the loop reached at an edge end.
                        Some(self.pole_run(pu, u, v_pole, v, sense, before == Some(use_.edge)))
                    }
                    (None, Some((pu, pv))) => match self.crossed_pole(pu, pv, u, v)? {
                        Some(v_pole) => {
                            // The edge runs through a pole between two nodes.
                            crosses_pole = true;
                            Some(self.pole_run(pu, u, v_pole, v, sense, false))
                        }
                        None => None,
                    },
                    _ => None,
                };
                if let Some(run) = run {
                    if let Some(period) = self.period_u {
                        // The node sits on the branch the run reaches.
                        u += ((run.u1 - u) / period).round() * period;
                    }
                    poles.push(run);
                }
                previous = Some((u, v));
                start.get_or_insert((u, v));
                let (_, su, sv) = self.partials(u, v)?;
                let (g00, g01, g11) = (su.dot(&su), su.dot(&sv), sv.dot(&sv));
                let det = g00 * g11 - g01 * g01;
                if !det.is_finite() || det <= 1.0e-30 {
                    // Singular boundary nodes carry no defined parameter rates.
                    continue;
                }
                let (a, b) = (su.dot(&dp), sv.dot(&dp));
                nodes.push(Node {
                    u,
                    v,
                    du: (g11 * a - g01 * b) / det * weight,
                    dv: (g00 * b - g01 * a) / det * weight,
                });
            }
            cursor = previous;
            last_edge = Some(use_.edge);
            let tail = if use_.sense.is_forward() {
                topo.edge_end(use_.edge)
            } else {
                topo.edge_start(use_.edge)
            };
            if let Some(vertex) = tail {
                let point = body.point(vertex).map_err(|_| MomentError::Missing)?;
                let (_, v_tail) = self.uv(point, cursor)?;
                if self.is_pole(v_tail)? {
                    pending = Some((v_tail, last_edge));
                }
            }
        }
        let mut end = cursor;
        let closing = pending.or(opening.map(|v| (v, last_edge)));
        if let (Some((v_pole, before)), Some((cu, cv)), Some((su, sv))) = (closing, cursor, start) {
            // The loop closes across a pole back to its first node.
            let run = self.pole_run(cu, su, v_pole, cv, sense, before == first_edge);
            end = Some((run.u1, sv));
            poles.push(run);
        }
        let winding = |delta: f64, period: Option<f64>| -> i64 {
            period.map_or(0, |p| (delta / p).round() as i64)
        };
        let (winding_u, winding_v) = match (start, end) {
            (Some(s), Some(e)) => (
                winding(e.0 - s.0, self.period_u),
                winding(e.1 - s.1, self.period_v),
            ),
            _ => (0, 0),
        };
        Ok(LoopWalk {
            nodes,
            poles,
            crosses_pole,
            winding_u,
            winding_v,
        })
    }

    /// Green's theorem over the face's loops, as traversed: the loops carry
    /// the face orientation, so the density uses the carrier's own
    /// `Du x Dv` and no sense factor.
    fn loop_integral(
        &self,
        body: &Body,
        loops: &[Loop],
        sense: bool,
        reference: Point3<f64>,
        rule: &Rule,
    ) -> Result<Density, MomentError> {
        // Counter-clockwise in these parameters, as the pole runs read it.
        let sense = sense != self.left_handed;
        let walks = loops
            .iter()
            .map(|loop_| self.walk(body, loop_, sense))
            .collect::<Result<Vec<_>, _>>()?;
        let closed_u = walks.iter().all(|w| w.winding_u == 0);
        let closed_v = walks.iter().all(|w| w.winding_v == 0);
        let net_u: i64 = walks.iter().map(|w| w.winding_u).sum();
        let net_v: i64 = walks.iter().map(|w| w.winding_v).sum();
        let mut total = [0.0; COMPONENTS];
        let first = walks.iter().flat_map(|w| w.nodes.first()).next().copied();
        let Some(first) = first else {
            return Ok(total);
        };
        // Along an edge through a pole `u` jumps, so `P = integral f du`
        // jumps with it; `Q = integral f dv` stays smooth there.
        let crosses_pole = walks.iter().any(|w| w.crosses_pole);
        // A loop can jump where a side of the carrier shrinks to a point,
        // along the parameter of that side. The jump adds nothing to the
        // integral over the other parameter, and is missed by the one over
        // its own. Where neither jumps, the inner integral crosses the
        // fewer knots.
        let jumps = |rate: fn(&Node) -> f64| {
            walks.iter().any(|walk| {
                let (sum, size) = walk.nodes.iter().fold((0.0, 0.0), |(sum, size), node| {
                    (sum + rate(node), size + rate(node).abs())
                });
                f64::abs(sum) > 1.0e-4 * size
            })
        };
        let across_v = closed_v
            && net_u == 0
            && closed_u
            && self.period_v.is_none()
            && !crosses_pole
            && walks.iter().all(|w| w.poles.is_empty())
            && !jumps(|node| node.du)
            && (self.knots_v.len() < self.knots_u.len() || jumps(|node| node.dv));
        // Along its rulings an extruded wall's density is a polynomial; across
        // them it breaks at every knot of the basis.
        let ruled = matches!(self.surface, Surface::Extrusion(_)) && closed_v && net_u == 0;
        if closed_u && net_v == 0 && !(crosses_pole && closed_v) && !across_v && !ruled {
            // `integral f du dv = loop integral of P dv`, `P = integral f du`.
            for walk in &walks {
                for node in walk.nodes.iter().filter(|node| node.dv != 0.0) {
                    let potential = self.along_u(first.u, node.u, node.v, reference, rule)?;
                    add_scaled(&mut total, &potential, node.dv);
                }
            }
            return Ok(total);
        }
        if closed_v {
            // A net turn round `u` means the face reaches a pole that no
            // loop runs along, as a cap bounded by its rim does: the run
            // along that pole closes the turn, on the side the face lies.
            let implied = if net_u == 0 {
                None
            } else {
                let (_, _, v_min, v_max) = self.bounds;
                let v_end = if (net_u > 0) == sense { v_max } else { v_min };
                let period = self
                    .period_u
                    .ok_or_else(|| unsupported("a loop winds round a non-periodic parameter"))?;
                if !(v_end.is_finite() && self.is_pole(v_end)?) {
                    return Err(unsupported(
                        "the face's loops wind round a period that no pole closes",
                    ));
                }
                Some(PoleRun {
                    u0: 0.0,
                    u1: -(net_u as f64) * period,
                    v: v_end,
                })
            };
            // `integral f du dv = -loop integral of Q du`, `Q = integral f dv`.
            if let Some(run) = &implied {
                let breaks = Self::breaks(&self.knots_u, self.period_u, run.u0, run.u1);
                let along =
                    rule.integrate_fixed(run.u0, run.u1, PANEL_SPAN, &breaks, &mut |u| {
                        self.along_v(first.v, run.v, u, reference, rule)
                    })?;
                add_scaled(&mut total, &along, -1.0);
            }
            for walk in &walks {
                for node in walk.nodes.iter().filter(|node| node.du != 0.0) {
                    let potential = self.along_v(first.v, node.v, node.u, reference, rule)?;
                    add_scaled(&mut total, &potential, -node.du);
                }
                for pole in &walk.poles {
                    let breaks = Self::breaks(&self.knots_u, self.period_u, pole.u0, pole.u1);
                    let run =
                        rule.integrate_fixed(pole.u0, pole.u1, PANEL_SPAN, &breaks, &mut |u| {
                            self.along_v(first.v, pole.v, u, reference, rule)
                        })?;
                    add_scaled(&mut total, &run, -1.0);
                }
            }
            return Ok(total);
        }
        Err(unsupported(
            "the face's loops wind round both parameter periods",
        ))
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use nalgebra::Rotation3;
    use std::f64::consts::PI;

    fn moments(body: &Body, reference: Point3<f64>) -> VolumeMoments {
        match body_moments(body, reference, &Tolerances::spike()) {
            Ok(m) => m,
            Err(error) => panic!("moments failed: {}", error.reason()),
        }
    }

    fn close(a: f64, b: f64, scale: f64) -> bool {
        (a - b).abs() <= 1.0e-10 * scale.max(1.0)
    }

    #[test]
    fn box_moments_meet_the_closed_forms() -> Result<(), String> {
        let body = ocad_build::prim::box_solid([1.0, 2.0, 3.0], 10.0, 20.0, 30.0)
            .map_err(|e| e.to_string())?;
        let m = moments(&body, Point3::origin());
        let v = 6000.0;
        assert!(close(m.volume, v, v));
        let c = Vector3::new(6.0, 12.0, 18.0);
        assert!(
            (m.first - c * v).norm() <= 1.0e-9 * v * 20.0,
            "first {:?}",
            m.first
        );
        // integral x^2 over [1, 11] times the other two extents.
        let sxx = (11f64.powi(3) - 1.0) / 3.0 * 20.0 * 30.0;
        let sxy = (121.0 - 1.0) / 2.0 * (22f64.powi(2) - 4.0) / 2.0 * 30.0;
        assert!(
            close(m.second[(0, 0)], sxx, sxx),
            "sxx {}",
            m.second[(0, 0)]
        );
        assert!(
            close(m.second[(0, 1)], sxy, sxy),
            "sxy {}",
            m.second[(0, 1)]
        );
        Ok(())
    }

    #[test]
    fn round_primitives_meet_the_closed_forms() -> Result<(), String> {
        let cylinder = ocad_build::prim::cylinder_solid(5.0, 20.0).map_err(|e| e.to_string())?;
        let m = moments(&cylinder, Point3::new(1.0, -2.0, 3.0));
        let v = PI * 25.0 * 20.0;
        assert!(close(m.volume, v, v), "cylinder volume {}", m.volume);
        // About the centroid (0, 0, 10): Ixx-style second moments.
        let c = Point3::new(0.0, 0.0, 10.0);
        let mc = moments(&cylinder, c);
        let sxx = v * 25.0 / 4.0;
        let szz = v * 400.0 / 12.0;
        assert!(
            close(mc.second[(0, 0)], sxx, sxx),
            "cyl sxx {}",
            mc.second[(0, 0)]
        );
        assert!(
            close(mc.second[(2, 2)], szz, szz),
            "cyl szz {}",
            mc.second[(2, 2)]
        );
        assert!(mc.first.norm() <= 1.0e-9 * v * 10.0);

        let sphere = ocad_build::prim::sphere_solid(3.0).map_err(|e| e.to_string())?;
        let ms = moments(&sphere, Point3::origin());
        let vs = 4.0 / 3.0 * PI * 27.0;
        assert!(close(ms.volume, vs, vs), "sphere volume {}", ms.volume);
        let s = vs * 9.0 / 5.0;
        for k in 0..3 {
            assert!(
                close(ms.second[(k, k)], s, s),
                "sphere s{k} {}",
                ms.second[(k, k)]
            );
        }

        let torus = ocad_build::prim::torus_solid(10.0, 2.0).map_err(|e| e.to_string())?;
        let mt = moments(&torus, Point3::origin());
        let vt = 2.0 * PI * PI * 10.0 * 4.0;
        assert!(close(mt.volume, vt, vt), "torus volume {}", mt.volume);
        // integral z^2 dV = vt * r^2 / 4; integral x^2 dV = vt (R^2 / 2 + 3 r^2 / 8).
        let szz = vt * 4.0 / 4.0;
        let sxx = vt * (100.0 / 2.0 + 3.0 * 4.0 / 8.0);
        assert!(
            close(mt.second[(2, 2)], szz, szz),
            "torus szz {}",
            mt.second[(2, 2)]
        );
        assert!(
            close(mt.second[(0, 0)], sxx, sxx),
            "torus sxx {}",
            mt.second[(0, 0)]
        );

        let cone = ocad_build::prim::cone_solid(5.0, 2.0, 10.0).map_err(|e| e.to_string())?;
        let mk = moments(&cone, Point3::origin());
        let vk = PI * 10.0 / 3.0 * (25.0 + 10.0 + 4.0);
        assert!(close(mk.volume, vk, vk), "cone volume {}", mk.volume);
        // Frustum centroid height h (R^2 + 2 R r + 3 r^2) / (4 (R^2 + R r + r^2)).
        let zc = 10.0 * (25.0 + 20.0 + 12.0) / (4.0 * 39.0);
        assert!(
            close(mk.first.z / mk.volume, zc, zc),
            "cone zc {}",
            mk.first.z / mk.volume
        );
        Ok(())
    }

    #[test]
    fn moments_follow_a_rigid_motion() -> Result<(), String> {
        let body = ocad_build::prim::cylinder_solid(4.0, 9.0).map_err(|e| e.to_string())?;
        let rotation = Rotation3::from_euler_angles(0.3, -0.7, 1.1);
        let shift = Vector3::new(5.0, -3.0, 2.0);
        let rigid = ocad_math::Rigid3::new(*rotation.matrix(), shift);
        let moved = ocad_build::transformed_body(&body, &rigid);
        let before = moments(&body, Point3::origin());
        let after = moments(&moved, Point3::origin());
        assert!(close(after.volume, before.volume, before.volume));
        let centroid = rotation * (before.first / before.volume) + shift;
        assert!(
            (after.first / after.volume - centroid).norm() <= 1.0e-9,
            "moved centroid {:?} against {:?}",
            after.first / after.volume,
            centroid
        );
        Ok(())
    }
}
