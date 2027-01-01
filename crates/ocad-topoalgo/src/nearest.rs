//! Nearest boundary points of a body (E-03 slice): for a query point, the
//! point of each face nearest it, from the face's interior feet, its edges
//! and its vertices; and the outward normal and principal curvatures of a
//! face at such a point.
//!
//! The decomposition follows the reference's shape-to-shape distance: every
//! sub-shape pair gives its own extrema, and a face's interior solutions
//! count only where they fall inside the face's trimmed domain; the face's
//! boundary is covered by its edges and vertices. Interior feet come from a
//! damped Gauss-Newton descent on the squared distance from a grid of seeds
//! over the face's parameter box, so every local minimum the grid separates
//! is found, not only the carrier's global one.

use nalgebra::{Matrix2, Matrix4, Point3, Vector3, Vector4};
use ocad_brep::{Body, Surface};
use ocad_math::Tolerances;
use ocad_topo::{FaceId, SolidId};

use crate::domain::{DomainSide, canonical_surface, point_in_domain};
use crate::moments::{Carrier, MomentError, face_parameter_box};

/// Seeds per parameter direction of the interior foot search.
const SEEDS: usize = 7;

/// Descent steps of one seed.
const STEPS: usize = 60;

/// The residual length, relative to the point's distance from the origin,
/// that rounding alone leaves between a point on a carrier and its foot.
const FOOT_ROUNDING: f64 = 1.0e-13;

/// The point of one face nearest a query point.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct FaceFoot {
    /// The face.
    pub face: FaceId,
    /// The nearest point of the face.
    pub point: Point3<f64>,
    /// Its distance from the query point.
    pub distance: f64,
    /// The carrier parameters, when the point is an interior foot.
    pub uv: Option<(f64, f64)>,
}

/// The faces of the body's solids, each once, in id order.
pub(crate) fn solid_faces(body: &Body) -> Result<Vec<FaceId>, MomentError> {
    let topo = body.topo();
    let mut faces = std::collections::BTreeSet::new();
    for index in 0..topo.len_solids() {
        let data = body
            .solid(SolidId(index as u32))
            .map_err(|_| MomentError::Missing)?;
        for shell in std::iter::once(data.shell).chain(data.voids.iter().copied()) {
            for use_ in topo.shell_faces(shell).unwrap_or(&[]) {
                faces.insert(use_.face.0);
            }
        }
    }
    Ok(faces.into_iter().map(FaceId).collect())
}

/// The nearest point of every face of the body's solids to `p`.
#[cfg(test)]
pub(crate) fn face_feet(
    body: &Body,
    p: Point3<f64>,
    tolerances: &Tolerances,
) -> Result<Vec<FaceFoot>, MomentError> {
    solid_faces(body)?
        .into_iter()
        .map(|face| face_foot(body, face, p, tolerances))
        .collect()
}

/// The feet of `p` on every face that can lie within `margin` of the
/// nearest foot, in no particular order. Faces are taken in order of their
/// conservative box's distance from `p`, and the search stops at the first
/// box farther than the nearest foot so far plus `margin`: no face beyond
/// it can come nearer. A face with no box is always searched. A filleted
/// part asked for normals at hundreds of boundary points otherwise searched
/// every blend patch for each.
pub(crate) fn near_face_feet(
    body: &Body,
    p: Point3<f64>,
    margin: f64,
    tolerances: &Tolerances,
) -> Result<Vec<FaceFoot>, MomentError> {
    let mut order: Vec<(f64, FaceId)> = solid_faces(body)?
        .into_iter()
        .map(|face| {
            let gap = crate::bounds::faces_bounds(body, &[face]).map_or(0.0, |b| {
                let d = Vector3::new(
                    (b.min.x - p.x).max(p.x - b.max.x).max(0.0),
                    (b.min.y - p.y).max(p.y - b.max.y).max(0.0),
                    (b.min.z - p.z).max(p.z - b.max.z).max(0.0),
                );
                d.norm()
            });
            (gap, face)
        })
        .collect();
    order.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
    let mut nearest = f64::INFINITY;
    let mut feet = Vec::new();
    for (gap, face) in order {
        if gap > nearest + margin {
            break;
        }
        let foot = face_foot(body, face, p, tolerances)?;
        nearest = nearest.min(foot.distance);
        feet.push(foot);
    }
    Ok(feet)
}

fn surface_of(body: &Body, face: FaceId) -> Result<Surface, MomentError> {
    let geometry = body.face(face).map_err(|_| MomentError::Missing)?;
    Ok(canonical_surface(&geometry.surface).unwrap_or_else(|| geometry.surface.clone()))
}

/// The nearest point of one face to `p`.
pub(crate) fn face_foot(
    body: &Body,
    face: FaceId,
    p: Point3<f64>,
    tolerances: &Tolerances,
) -> Result<FaceFoot, MomentError> {
    let topo = body.topo();
    let surface = surface_of(body, face)?;
    let carrier = Carrier::new(&surface);
    let mut best = FaceFoot {
        face,
        point: p,
        distance: f64::INFINITY,
        uv: None,
    };
    let mut offer = |point: Point3<f64>, uv: Option<(f64, f64)>| {
        let distance = (point - p).norm();
        if distance < best.distance {
            best = FaceFoot {
                face,
                point,
                distance,
                uv,
            };
        }
    };
    for loop_ in topo.face_loops(face).ok_or(MomentError::Missing)? {
        for use_ in &loop_.uses {
            for vertex in [topo.edge_start(use_.edge), topo.edge_end(use_.edge)]
                .into_iter()
                .flatten()
            {
                offer(body.point(vertex).map_err(|_| MomentError::Missing)?, None);
            }
            let edge = body.edge(use_.edge).map_err(|_| MomentError::Missing)?;
            if edge.degenerated {
                continue;
            }
            let (a, b) = edge.range;
            let range = (a.min(b), a.max(b));
            let (t, _) = ocad_geom::project::curve_closest_point(&edge.curve, range, p)
                .map_err(|_| MomentError::Unsupported("an edge has no closest point".into()))?;
            offer(edge.curve.point(t).map_err(|_| MomentError::Missing)?, None);
        }
    }
    if let Some(bounds) = face_parameter_box(body, face, &carrier)? {
        if let Surface::Spline(spline) = &surface {
            // No point of a patch is nearer than the box of its controls, so
            // the patches are taken from the nearest box on until the best
            // foot so far beats the rest.
            for patch in patches(spline, p) {
                if patch.gap > best.distance {
                    break;
                }
                for seed in patch.seeds(&carrier, bounds) {
                    let Some((u, v)) = descend(&carrier, p, seed, bounds) else {
                        continue;
                    };
                    let (point, _, _) = carrier.partials(u, v)?;
                    let distance = (point - p).norm();
                    if distance >= best.distance {
                        continue;
                    }
                    let side = point_in_domain(body, face, u, v, tolerances).map_err(|_| {
                        MomentError::Unsupported("a foot cannot be placed in its face".into())
                    })?;
                    if side != DomainSide::Outside {
                        best = FaceFoot {
                            face,
                            point,
                            distance,
                            uv: Some((u, v)),
                        };
                    }
                }
            }
            return Ok(best);
        }
        for (u, v) in interior_feet(&carrier, p, bounds) {
            let side = point_in_domain(body, face, u, v, tolerances).map_err(|_| {
                MomentError::Unsupported("a foot cannot be placed in its face".into())
            })?;
            if side != DomainSide::Outside {
                let (point, _, _) = carrier.partials(u, v)?;
                offer(point, Some((u, v)));
            }
        }
    }
    Ok(best)
}

/// One polynomial patch of a spline surface.
struct Patch {
    /// A lower bound of its distance from the query point.
    gap: f64,
    u: (f64, f64),
    v: (f64, f64),
    /// Seeds along `u` and along `v`.
    counts: [usize; 2],
}

impl Patch {
    /// Its seeds, those of a periodic direction brought round to where the
    /// face's own parameters lie.
    fn seeds(&self, carrier: &Carrier, bounds: (f64, f64, f64, f64)) -> Vec<(f64, f64)> {
        let (period_u, period_v) = carrier.periods();
        let round = |x: f64, lo: f64, period: Option<f64>| match period {
            Some(period) => x + ((lo - x) / period).ceil() * period,
            None => x,
        };
        let along = |(a, b): (f64, f64), count: usize| {
            (0..count).map(move |k| a + (b - a) * (k as f64 + 0.5) / count as f64)
        };
        let mut seeds = Vec::with_capacity(self.counts[0] * self.counts[1]);
        for u in along(self.u, self.counts[0]) {
            for v in along(self.v, self.counts[1]) {
                seeds.push((round(u, bounds.0, period_u), round(v, bounds.2, period_v)));
            }
        }
        seeds
    }
}

/// The patches of a spline surface, those whose controls' box lies nearest
/// `p` first.
fn patches(spline: &ocad_geom::BSplineSurface, p: Point3<f64>) -> Vec<Patch> {
    /// Seeds a patch gets each way, however many patches there are.
    const LEAST: usize = 2;
    let spans = |knots: &[f64], degree: usize, n: usize| -> Vec<usize> {
        (degree..n).filter(|&k| knots[k + 1] > knots[k]).collect()
    };
    let (knots_u, knots_v) = (spline.knots_u(), spline.knots_v());
    let along_u = spans(knots_u, spline.degree_u(), spline.n_u());
    let along_v = spans(knots_v, spline.degree_v(), spline.n_v());
    let count = |spans: usize| SEEDS.div_ceil(spans.max(1)).max(LEAST);
    let counts = [count(along_u.len()), count(along_v.len())];
    let mut found = Vec::with_capacity(along_u.len() * along_v.len());
    for &kv in &along_v {
        for &ku in &along_u {
            let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
            for j in kv - spline.degree_v()..=kv {
                for i in ku - spline.degree_u()..=ku {
                    let control = &spline.controls()[j * spline.n_u() + i];
                    for axis in 0..3 {
                        lo[axis] = lo[axis].min(control[axis]);
                        hi[axis] = hi[axis].max(control[axis]);
                    }
                }
            }
            let out =
                Vector3::from_fn(|axis, _| (lo[axis] - p[axis]).max(p[axis] - hi[axis]).max(0.0));
            found.push(Patch {
                gap: out.norm(),
                u: (knots_u[ku], knots_u[ku + 1]),
                v: (knots_v[kv], knots_v[kv + 1]),
                counts,
            });
        }
    }
    found.sort_by(|a, b| a.gap.total_cmp(&b.gap));
    found
}

/// The local minima of the distance from `p` to the carrier that a grid of
/// seeds over `bounds` descends to, in the carrier's own parameters.
fn interior_feet(
    carrier: &Carrier,
    p: Point3<f64>,
    bounds: (f64, f64, f64, f64),
) -> Vec<(f64, f64)> {
    let (u0, u1, v0, v1) = bounds;
    let span = (u1 - u0).abs().max((v1 - v0).abs()).max(1.0);
    let mut feet: Vec<(f64, f64)> = Vec::new();
    for i in 0..SEEDS {
        let su = u0 + (u1 - u0) * (i as f64 + 0.5) / SEEDS as f64;
        for j in 0..SEEDS {
            let sv = v0 + (v1 - v0) * (j as f64 + 0.5) / SEEDS as f64;
            let Some((u, v)) = descend(carrier, p, (su, sv), bounds) else {
                continue;
            };
            let known = feet
                .iter()
                .any(|&(a, b)| (a - u).abs() + (b - v).abs() <= 1.0e-9 * span);
            if !known {
                feet.push((u, v));
            }
        }
    }
    feet
}

/// Damped Gauss-Newton on `|S(u, v) - p|^2` from one seed, non-periodic
/// parameters held inside `bounds`; the foot when the residual ends square
/// to both partials. The descent stops on its step, not on the distance:
/// near the foot a tangential error moves the distance only at second
/// order, below rounding long before the residual is square.
fn descend(
    carrier: &Carrier,
    p: Point3<f64>,
    (mut u, mut v): (f64, f64),
    bounds: (f64, f64, f64, f64),
) -> Option<(f64, f64)> {
    let (u0, u1, v0, v1) = bounds;
    let span = (u1 - u0).abs().max((v1 - v0).abs()).max(1.0);
    let (periodic_u, periodic_v) = carrier.periodic();
    let hold = |u: f64, v: f64| {
        (
            if periodic_u {
                u
            } else {
                u.clamp(u0.min(u1), u0.max(u1))
            },
            if periodic_v {
                v
            } else {
                v.clamp(v0.min(v1), v0.max(v1))
            },
        )
    };
    for _ in 0..STEPS {
        let (q, su, sv) = carrier.partials(u, v).ok()?;
        let r = p - q;
        let distance = r.norm_squared();
        let metric = Matrix2::new(su.dot(&su), su.dot(&sv), su.dot(&sv), sv.dot(&sv));
        let gradient = nalgebra::Vector2::new(su.dot(&r), sv.dot(&r));
        // Newton on the distance where its Hessian `J^T J - r . S''` is
        // positive definite, the Gauss-Newton step elsewhere: Gauss-Newton
        // alone stalls once the distance exceeds the curvature radius.
        let hessian = second_partials(carrier, u, v).map(|(suu, suv, svv)| {
            metric - Matrix2::new(r.dot(&suu), r.dot(&suv), r.dot(&suv), r.dot(&svv))
        });
        let newton = hessian
            .filter(|h| h.determinant() > 0.0 && h.trace() > 0.0)
            .and_then(|h| h.try_inverse())
            .map(|inverse| inverse * gradient);
        let step = match newton {
            Some(step) => step,
            None => metric.try_inverse()? * gradient,
        };
        let limit = 0.25 * span;
        let scale = if step.norm() > limit {
            limit / step.norm()
        } else {
            1.0
        };
        let mut factor = scale;
        let mut moved = None;
        for _ in 0..30 {
            let (tu, tv) = hold(u + step.x * factor, v + step.y * factor);
            if let Ok((trial, _, _)) = carrier.partials(tu, tv)
                && (p - trial).norm_squared() <= distance * (1.0 + 1.0e-14) + f64::MIN_POSITIVE
            {
                moved = Some((tu, tv));
                break;
            }
            factor *= 0.5;
        }
        let (nu, nv) = moved?;
        let shift = (nu - u).abs() + (nv - v).abs();
        u = nu;
        v = nv;
        if shift <= 1.0e-15 * (1.0 + u.abs() + v.abs()) {
            break;
        }
    }
    let (q, su, sv) = carrier.partials(u, v).ok()?;
    let r = p - q;
    // A point on the carrier leaves a residual of rounding alone, a few ulps
    // of its coordinates pointing anywhere: square only to within that noise,
    // or a foot on a carrier away from the axes would never count.
    let noise = FOOT_ROUNDING * (1.0 + p.coords.norm());
    let square = |d: Vector3<f64>| r.dot(&d).abs() <= (1.0e-9 * r.norm() + noise) * d.norm();
    (square(su) && square(sv)).then_some((u, v))
}

/// Newton steps of [`common_normal`].
const NORMAL_STEPS: usize = 24;

/// Singular values below this part of the largest are directions the two
/// faces run along together, where any point is as good as the next.
const RUNS_ALONG: f64 = 1.0e-7;

/// A point on each of two faces.
type Chord = (Point3<f64>, Point3<f64>);

/// The points of two faces, near interior points of both, where one line is
/// normal to the two: their least distance there, their touching point, or
/// where one is deepest in the other. `None` when the search leaves either
/// face or does not settle.
///
/// The four conditions are the chord square to one face and that face's
/// tangents square to the other's normal. Unlike the squared distance they
/// stay regular as the faces come to touch, where alternating between
/// nearest points slows to a crawl.
pub(crate) fn common_normal(
    (a, face_a, uv_a): (&Body, FaceId, (f64, f64)),
    (b, face_b, uv_b): (&Body, FaceId, (f64, f64)),
    tolerances: &Tolerances,
) -> Result<Option<Chord>, MomentError> {
    let (surface_a, surface_b) = (surface_of(a, face_a)?, surface_of(b, face_b)?);
    let (carrier_a, carrier_b) = (Carrier::new(&surface_a), Carrier::new(&surface_b));
    let mut at = Vector4::new(uv_a.0, uv_a.1, uv_b.0, uv_b.1);
    // The chord's part along the first face, and the tilt of the normals.
    let residual = |x: &Vector4<f64>| -> Option<(Vector4<f64>, [f64; 4])> {
        let (p, pu, pv) = carrier_a.partials(x[0], x[1]).ok()?;
        let (q, qu, qv) = carrier_b.partials(x[2], x[3]).ok()?;
        let normal = qu.cross(&qv).try_normalize(0.0)?;
        let (along, across) = (pu.try_normalize(0.0)?, pv.try_normalize(0.0)?);
        let chord = p - q;
        Some((
            Vector4::new(
                chord.dot(&along),
                chord.dot(&across),
                normal.dot(&along),
                normal.dot(&across),
            ),
            [pu.norm(), pv.norm(), qu.norm(), qv.norm()],
        ))
    };
    let mut settled = false;
    for _ in 0..NORMAL_STEPS {
        let Some((value, speeds)) = residual(&at) else {
            return Ok(None);
        };
        let mut slope = Matrix4::zeros();
        for k in 0..4 {
            let h = 1.0e-5 * (1.0 + at[k].abs());
            let (mut up, mut down) = (at, at);
            up[k] += h;
            down[k] -= h;
            let (Some((up, _)), Some((down, _))) = (residual(&up), residual(&down)) else {
                return Ok(None);
            };
            // Columns per unit length, whatever the parameters measure.
            slope.set_column(k, &((up - down) / (2.0 * h * speeds[k])));
        }
        let bend = slope.fixed_rows::<2>(2).amax();
        let reach = if bend > 0.0 { 1.0 / bend } else { 0.0 };
        let scaled = Vector4::new(value[0], value[1], value[2] * reach, value[3] * reach);
        slope.fixed_rows_mut::<2>(2).scale_mut(reach);
        let svd = slope.svd(true, true);
        let cut = RUNS_ALONG * svd.singular_values.max();
        let Ok(step) = svd.solve(&scaled, cut) else {
            return Ok(None);
        };
        for k in 0..4 {
            at[k] -= step[k] / speeds[k];
        }
        if !at.iter().all(|x| x.is_finite()) {
            return Ok(None);
        }
        if step.norm() <= 1.0e-3 * tolerances.linear {
            settled = true;
            break;
        }
    }
    if !settled {
        return Ok(None);
    }
    for (body, face, u, v) in [(a, face_a, at[0], at[1]), (b, face_b, at[2], at[3])] {
        let side = point_in_domain(body, face, u, v, tolerances)
            .map_err(|_| MomentError::Unsupported("a foot cannot be placed in its face".into()))?;
        if side == DomainSide::Outside {
            return Ok(None);
        }
    }
    let (p, _, _) = carrier_a.partials(at[0], at[1])?;
    let (q, _, _) = carrier_b.partials(at[2], at[3])?;
    Ok(Some((p, q)))
}

/// Second partials `(Suu, Suv, Svv)` by central differences of the exact
/// first partials.
fn second_partials(
    carrier: &Carrier,
    u: f64,
    v: f64,
) -> Option<(Vector3<f64>, Vector3<f64>, Vector3<f64>)> {
    let hu = 1.0e-5 * (1.0 + u.abs());
    let hv = 1.0e-5 * (1.0 + v.abs());
    let (_, su_up, sv_up) = carrier.partials(u + hu, v).ok()?;
    let (_, su_down, sv_down) = carrier.partials(u - hu, v).ok()?;
    let (_, su_right, sv_right) = carrier.partials(u, v + hv).ok()?;
    let (_, su_left, sv_left) = carrier.partials(u, v - hv).ok()?;
    let suu = (su_up - su_down) / (2.0 * hu);
    let svv = (sv_right - sv_left) / (2.0 * hv);
    let suv = 0.5 * ((su_right - su_left) / (2.0 * hv) + (sv_up - sv_down) / (2.0 * hu));
    Some((suu, suv, svv))
}

/// Points of the body's boundary that seed a distance search, each with a
/// face it lies on: a grid over every face's parameter box kept where it
/// falls inside the face, points along every edge, and every vertex.
pub(crate) fn boundary_samples(
    body: &Body,
    per_side: usize,
    tolerances: &Tolerances,
) -> Result<Vec<(Point3<f64>, FaceId)>, MomentError> {
    let topo = body.topo();
    let mut samples = Vec::new();
    for face in solid_faces(body)? {
        let surface = surface_of(body, face)?;
        let carrier = Carrier::new(&surface);
        let inner = inner_samples(body, face, &carrier, per_side, tolerances)?;
        samples.extend(inner.into_iter().map(|p| (p, face)));
        for loop_ in topo.face_loops(face).ok_or(MomentError::Missing)? {
            for use_ in &loop_.uses {
                let edge = body.edge(use_.edge).map_err(|_| MomentError::Missing)?;
                if let Some(vertex) = topo.edge_start(use_.edge) {
                    samples.push((body.point(vertex).map_err(|_| MomentError::Missing)?, face));
                }
                if edge.degenerated {
                    continue;
                }
                let (a, b) = edge.range;
                for k in 1..per_side {
                    let t = a + (b - a) * k as f64 / per_side as f64;
                    samples.push((edge.curve.point(t).map_err(|_| MomentError::Missing)?, face));
                }
            }
        }
    }
    Ok(samples)
}

/// Points strictly inside `face`: those of a `per_side` by `per_side` grid
/// over its parameter box that fall in it. Empty for a face the grid misses.
pub fn face_samples(
    body: &Body,
    face: FaceId,
    per_side: usize,
    tolerances: &Tolerances,
) -> Result<Vec<Point3<f64>>, crate::QueryError> {
    let surface = surface_of(body, face)?;
    let carrier = Carrier::new(&surface);
    Ok(inner_samples(body, face, &carrier, per_side, tolerances)?)
}

fn inner_samples(
    body: &Body,
    face: FaceId,
    carrier: &Carrier,
    per_side: usize,
    tolerances: &Tolerances,
) -> Result<Vec<Point3<f64>>, MomentError> {
    let mut samples = Vec::new();
    let Some((u0, u1, v0, v1)) = face_parameter_box(body, face, carrier)? else {
        return Ok(samples);
    };
    for i in 0..per_side {
        let u = u0 + (u1 - u0) * (i as f64 + 0.5) / per_side as f64;
        for j in 0..per_side {
            let v = v0 + (v1 - v0) * (j as f64 + 0.5) / per_side as f64;
            let side = point_in_domain(body, face, u, v, tolerances).map_err(|_| {
                MomentError::Unsupported("a sample cannot be placed in its face".into())
            })?;
            if side == DomainSide::Inside {
                samples.push(carrier.partials(u, v)?.0);
            }
        }
    }
    Ok(samples)
}

/// The outward unit normal of `face` at its point `point`; `None` where the
/// face has no tangent plane there.
pub fn face_normal_at(body: &Body, face: FaceId, point: Point3<f64>) -> Option<Vector3<f64>> {
    outward_normal(body, face, point, None).ok().flatten()
}

/// The outward unit normal of `face` at its point `point`, `None` where the
/// face has no tangent plane there (a cone's apex).
pub(crate) fn outward_normal(
    body: &Body,
    face: FaceId,
    point: Point3<f64>,
    uv: Option<(f64, f64)>,
) -> Result<Option<Vector3<f64>>, MomentError> {
    let surface = surface_of(body, face)?;
    if let Surface::Sphere(sphere) = &surface {
        // The poles collapse the parametrization, not the tangent plane.
        let radial = (point - sphere.center()).normalize();
        let sign = body.face_outward_normal(face, radial).dot(&radial).signum();
        return Ok(Some(radial * sign));
    }
    let carrier = Carrier::new(&surface);
    let (u, v) = match uv {
        Some(uv) => uv,
        None => carrier.uv(point, None)?,
    };
    let (_, su, sv) = carrier.partials(u, v)?;
    let n = su.cross(&sv) * frame_sign(&surface);
    if n.norm() <= 1.0e-12 * (su.norm() * sv.norm()).max(f64::MIN_POSITIVE) {
        return Ok(None);
    }
    Ok(Some(body.face_outward_normal(face, n).normalize()))
}

/// `-1` for an analytic carrier of revolution on a left-handed frame, else
/// `1`. A face's sense is read against the carrier's normal on its
/// right-handed frame, as the kernel's closed-form measures and analytic
/// offsets read it: the primitive cone that narrows upward carries its
/// axis down on an unchanged `x, y`, so `Du x Dv` there points inward
/// while its forward sense means outward.
pub fn frame_sign(surface: &Surface) -> f64 {
    let (x, y, z) = match surface {
        Surface::Cylinder(c) => (c.x_dir(), c.y_dir(), c.axis()),
        Surface::Cone(c) => (c.x_dir(), c.y_dir(), c.axis()),
        Surface::Torus(t) => (t.x_dir(), t.y_dir(), t.z_dir()),
        _ => return 1.0,
    };
    if z.dot(&x.cross(&y)) < 0.0 { -1.0 } else { 1.0 }
}

/// The principal curvatures `[k1, k2]`, `k1 >= k2`, of `face` at its point
/// `point`, positive where the face bends away from its outward normal.
/// `None` where the parametrization collapses and no closed form stands in.
pub(crate) fn principal_curvatures(
    body: &Body,
    face: FaceId,
    point: Point3<f64>,
    uv: Option<(f64, f64)>,
) -> Result<Option<[f64; 2]>, MomentError> {
    let surface = surface_of(body, face)?;
    if let Surface::Sphere(sphere) = &surface {
        let radial = (point - sphere.center()).normalize();
        let bulges = body.face_outward_normal(face, radial).dot(&radial) > 0.0;
        let k = if bulges { 1.0 } else { -1.0 } / sphere.radius();
        return Ok(Some([k, k]));
    }
    let Some(normal) = outward_normal(body, face, point, uv)? else {
        return Ok(None);
    };
    let carrier = Carrier::new(&surface);
    let (u, v) = match uv {
        Some(uv) => uv,
        None => carrier.uv(point, None)?,
    };
    let (_, su, sv) = carrier.partials(u, v)?;
    let Some((suu, suv, svv)) = second_partials(&carrier, u, v) else {
        return Ok(None);
    };
    let first = Matrix2::new(su.dot(&su), su.dot(&sv), su.dot(&sv), sv.dot(&sv));
    let second = Matrix2::new(
        suu.dot(&normal),
        suv.dot(&normal),
        suv.dot(&normal),
        svv.dot(&normal),
    );
    let Some(inverse) = first.try_inverse() else {
        return Ok(None);
    };
    let shape = inverse * second;
    let trace = shape.trace();
    let det = shape.determinant();
    let root = (0.25 * trace * trace - det).max(0.0).sqrt();
    let (a, b) = (0.5 * trace + root, 0.5 * trace - root);
    // The shape operator bends toward the normal where positive; the
    // protocol counts bending away from the outward normal as positive.
    let (k1, k2) = (-b, -a);
    Ok(Some([k1.max(k2), k1.min(k2)]))
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;

    fn nearest(body: &Body, p: Point3<f64>) -> FaceFoot {
        let feet = face_feet(body, p, &Tolerances::spike()).expect("feet");
        feet.into_iter()
            .min_by(|a, b| a.distance.total_cmp(&b.distance))
            .expect("a face")
    }

    /// The pruned search finds the nearest foot, and every foot near it,
    /// that the search over every face does, on and off a body of curved
    /// and flat faces.
    #[test]
    fn the_pruned_foot_search_keeps_the_nearest_feet() {
        let t = Tolerances::spike();
        let rod = ocad_build::prim::cylinder_solid(2.0, 5.0).unwrap();
        let margin = 100.0 * t.linear;
        for p in [
            Point3::new(2.0, 0.0, 2.5),
            Point3::new(0.0, 0.0, 5.0),
            Point3::new(2.0, 0.0, 5.0),
            Point3::new(3.0, 1.0, 7.0),
            Point3::new(0.5, 0.2, 1.0),
            Point3::new(-9.0, 4.0, -3.0),
        ] {
            let all = face_feet(&rod, p, &t).unwrap();
            let near = near_face_feet(&rod, p, margin, &t).unwrap();
            let least = |feet: &[FaceFoot]| {
                feet.iter()
                    .map(|f| f.distance)
                    .fold(f64::INFINITY, f64::min)
            };
            let d = least(&all);
            assert_eq!(least(&near), d, "{p:?}");
            for foot in all.iter().filter(|f| f.distance <= d + margin) {
                assert!(near.contains(foot), "{p:?}: {foot:?} pruned");
            }
        }
    }

    #[test]
    fn nearest_points_of_round_primitives() {
        let ball = ocad_build::prim::sphere_solid(3.0).unwrap();
        let foot = nearest(&ball, Point3::new(0.0, 0.0, 10.0));
        assert!(
            (foot.point - Point3::new(0.0, 0.0, 3.0)).norm() < 1e-9,
            "{foot:?}"
        );
        let rod = ocad_build::prim::cylinder_solid(5.0, 20.0).unwrap();
        let foot = nearest(&rod, Point3::new(8.0, 0.0, 10.0));
        assert!(
            (foot.point - Point3::new(5.0, 0.0, 10.0)).norm() < 1e-9,
            "{foot:?}"
        );
        let foot = nearest(&rod, Point3::new(8.0, 0.0, 25.0));
        assert!(
            (foot.point - Point3::new(5.0, 0.0, 20.0)).norm() < 1e-9,
            "{foot:?}"
        );
        let ring = ocad_build::prim::torus_solid(10.0, 2.0).unwrap();
        let foot = nearest(&ring, Point3::new(0.0, 15.0, 0.0));
        assert!(
            (foot.point - Point3::new(0.0, 12.0, 0.0)).norm() < 1e-9,
            "{foot:?}"
        );
    }

    #[test]
    fn normals_and_curvatures_of_round_primitives() {
        let rod = ocad_build::prim::cylinder_solid(5.0, 20.0).unwrap();
        let foot = nearest(&rod, Point3::new(5.0, 0.0, 10.0));
        let n = outward_normal(&rod, foot.face, foot.point, foot.uv)
            .unwrap()
            .unwrap();
        assert!((n - Vector3::x()).norm() < 1e-9, "{n}");
        let k = principal_curvatures(&rod, foot.face, foot.point, foot.uv)
            .unwrap()
            .unwrap();
        assert!((k[0] - 0.2).abs() < 1e-7 && k[1].abs() < 1e-7, "{k:?}");
        let ring = ocad_build::prim::torus_solid(10.0, 2.0).unwrap();
        let foot = nearest(&ring, Point3::new(12.0, 0.0, 0.0));
        let k = principal_curvatures(&ring, foot.face, foot.point, foot.uv)
            .unwrap()
            .unwrap();
        assert!(
            (k[0] - 0.5).abs() < 1e-7 && (k[1] - 1.0 / 12.0).abs() < 1e-7,
            "{k:?}"
        );
        let ball = ocad_build::prim::sphere_solid(3.0).unwrap();
        let foot = nearest(&ball, Point3::new(0.0, 0.0, 3.0));
        let k = principal_curvatures(&ball, foot.face, foot.point, foot.uv)
            .unwrap()
            .unwrap();
        assert!((k[0] - 1.0 / 3.0).abs() < 1e-12, "{k:?}");
    }
}
