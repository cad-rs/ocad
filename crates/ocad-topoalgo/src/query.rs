//! Body-level query API surface: mass properties, distances, interference,
//! sections, topology counts, normals, curvatures and ray meetings.
//!
//! These signatures are the kernel-side API for the conformance adapter,
//! the shared benchmark runner and the SolidCraft backend adapter. A query
//! whose implementation has not landed returns
//! [`QueryError::NotImplemented`] with the query name; no query panics or
//! returns a guessed value. `centroid`, `inertia`, `betti`, `raycast`,
//! `closest_point`, `normal_at`, `curvature_at`, `distance`, and the
//! naming lookups `edge_at` and `face_at` are implemented.

use std::collections::{BTreeMap, BTreeSet};

use nalgebra::{Matrix3, Point3, Vector3};
use ocad_brep::Body;
use ocad_math::Tolerances;
use ocad_topo::{FaceId, ShellId, SolidId, VertexId};

use crate::bounds::{BodyBounds, faces_bounds};
use crate::moments::{MomentError, VolumeMoments, body_moments};

/// Typed failures of the body-level queries.
#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
pub enum QueryError {
    /// The API exists but the implementation has not landed.
    #[error("{query} is not implemented")]
    NotImplemented {
        /// Query name as the operation catalogue and protocol use it.
        query: &'static str,
    },
    /// The request has invalid arguments.
    #[error("invalid input: {reason}")]
    InvalidInput {
        /// Short reason.
        reason: String,
    },
    /// The geometry lies outside this query's support.
    #[error("unsupported geometry: {reason}")]
    UnsupportedGeometry {
        /// Short reason.
        reason: String,
    },
}

/// Shared volume and gap of two bodies, as [`interference`] reports them.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Interference {
    /// Volume shared by both bodies, or zero when they are apart or touching.
    pub volume: f64,
    /// Least distance between a point of one body and a point of the other.
    pub gap: f64,
}

impl From<MomentError> for QueryError {
    fn from(error: MomentError) -> Self {
        QueryError::UnsupportedGeometry {
            reason: error.reason(),
        }
    }
}

/// The moments of `body` about the centre of its bounds, `None` for a body
/// with no solid. Taking them about a nearby point keeps the second moments
/// clear of the cancellation a far origin brings.
///
/// The body is first moved so that the centre lies at the origin. A carrier
/// far from the origin evaluates with the rounding of its coordinates, noise
/// that the adaptive panels chase until their budget runs out (a cone 6e4 mm
/// out took 4 s against 14 ms at the origin); moved, the same moments come
/// from evaluations near zero.
fn moments_about_bounds(
    body: &Body,
    tolerances: &Tolerances,
) -> Result<Option<VolumeMoments>, QueryError> {
    if body.topo().len_solids() == 0 {
        return Ok(None);
    }
    let reference = crate::bounds::body_bounds(body)
        .filter(BodyBounds::is_valid)
        .map_or(Point3::origin(), |bounds| {
            nalgebra::center(&bounds.min, &bounds.max)
        });
    let moved;
    let (target, about) = if reference == Point3::origin() {
        (body, reference)
    } else {
        let shift = ocad_math::Rigid3::new(Matrix3::identity(), -reference.coords);
        moved = ocad_build::transformed_body(body, &shift);
        (&moved, Point3::origin())
    };
    let mut moments = body_moments(target, about, tolerances)?;
    moments.reference = reference;
    if !(moments.volume.is_finite() && moments.volume > 0.0) {
        return Err(QueryError::UnsupportedGeometry {
            reason: format!("the body encloses no positive volume ({})", moments.volume),
        });
    }
    Ok(Some(moments))
}

/// The balance point of a body of uniform density, `integral p dV / V`, or
/// `None` for a body with no solid.
///
/// The volume moments come from the divergence theorem over every shell,
/// each face integral reduced to its boundary by Green's theorem; a shell
/// whose integrated volume does not reproduce its exact volume is refused
/// as [`QueryError::UnsupportedGeometry`].
pub fn centroid(body: &Body, tolerances: &Tolerances) -> Result<Option<Point3<f64>>, QueryError> {
    Ok(mass_moments(body, tolerances)?.map(|(centroid, _)| centroid))
}

/// A body's centroid and its inertia tensor about the centroid.
pub type MassMoments = (Point3<f64>, Matrix3<f64>);

/// [`centroid`] and [`inertia`] from one moment integration, for a caller
/// that wants both: `None` for a body with no solid (whose inertia is
/// zero), and the two refused together.
pub fn mass_moments(
    body: &Body,
    tolerances: &Tolerances,
) -> Result<Option<MassMoments>, QueryError> {
    Ok(moments_about_bounds(body, tolerances)?.map(|moments| {
        let offset = moments.first / moments.volume;
        let spread = moments.second - offset * offset.transpose() * moments.volume;
        let tensor = Matrix3::identity() * spread.trace() - spread;
        (
            moments.reference + offset,
            (tensor + tensor.transpose()) * 0.5,
        )
    }))
}

/// The inertia tensor of a body of uniform density 1 about its centroid,
/// `integral (|d|^2 I - d d^T) dV` with `d = p - centroid`, in length^5.
/// Every entry is zero for a body with no solid.
///
/// Shares the moment integration and its refusal rule with [`centroid`].
pub fn inertia(body: &Body, tolerances: &Tolerances) -> Result<Matrix3<f64>, QueryError> {
    Ok(mass_moments(body, tolerances)?.map_or_else(Matrix3::zeros, |(_, tensor)| tensor))
}

/// Boundary samples per face side of the distance search.
const DISTANCE_SAMPLES: usize = 9;

/// Face pairs the distance search refines, nearest sample pairs first.
const DISTANCE_SEEDS: usize = 12;

/// Alternating projection steps of one seed.
const DISTANCE_STEPS: usize = 200;

/// Alternating steps between two tries at the pair's common normal.
const DISTANCE_REFINES: usize = 10;

/// The nearest sample pair of one face pair: its distance and the two
/// sample points.
type SamplePair = (f64, Point3<f64>, Point3<f64>);

/// The least distance between two bodies, their interiors included: zero
/// where they share material, touch, or one holds the other.
///
/// Exact boundary samples of both bodies (face grids kept inside their
/// faces, edge points, vertices) decide shared material first: a sample of
/// one that the other holds or touches gives zero. Otherwise the nearest
/// sample pair of every face pair seeds a search, nearest pairs first: the
/// search alternates between the two faces' nearest points (each face's
/// interior, edges and vertices), which never lets the distance grow, and
/// the least converged distance answers. Between two face interiors the
/// alternation slows as they near touching, so the search also solves for
/// the line normal to both; where that finds one body inside the other,
/// deeper than any sample saw, the distance is zero.
pub fn distance(a: &Body, b: &Body, tolerances: &Tolerances) -> Result<f64, QueryError> {
    if a.topo().len_solids() == 0 || b.topo().len_solids() == 0 {
        return Err(QueryError::InvalidInput {
            reason: "a distance needs two non-empty bodies".to_string(),
        });
    }
    let samples_a = crate::nearest::boundary_samples(a, DISTANCE_SAMPLES, tolerances)?;
    let samples_b = crate::nearest::boundary_samples(b, DISTANCE_SAMPLES, tolerances)?;
    let mut caches = [(); 2].map(|()| crate::classify::ClassifyCache::new());
    let [cache_a, cache_b] = &mut caches;
    for (points, holder, cache) in [
        (&samples_a, b, &mut *cache_b),
        (&samples_b, a, &mut *cache_a),
    ] {
        for (point, _) in points.iter() {
            if holds(holder, *point, tolerances, cache)? {
                return Ok(0.0);
            }
        }
    }
    let mut pairs: BTreeMap<(u32, u32), SamplePair> = BTreeMap::new();
    for (pa, fa) in &samples_a {
        for (pb, fb) in &samples_b {
            let d = (pa - pb).norm();
            let slot = pairs
                .entry((fa.0, fb.0))
                .or_insert((f64::INFINITY, *pa, *pb));
            if d < slot.0 {
                *slot = (d, *pa, *pb);
            }
        }
    }
    let mut seeds: Vec<((u32, u32), SamplePair)> = pairs.into_iter().collect();
    seeds.sort_by(|x, y| x.1.0.total_cmp(&y.1.0).then(x.0.cmp(&y.0)));
    let mut least = f64::INFINITY;
    for ((fa, fb), (start, mut p, _)) in seeds.into_iter().take(DISTANCE_SEEDS) {
        let mut d = start;
        if let Some((there, on_a)) = across_a_ball((a, FaceId(fa)), (b, FaceId(fb)), tolerances)?
            && there < d
        {
            d = there;
            p = on_a;
        }
        for step in 1..=DISTANCE_STEPS {
            let foot_b = crate::nearest::face_foot(b, FaceId(fb), p, tolerances)?;
            let q = foot_b.point;
            let foot_a = crate::nearest::face_foot(a, FaceId(fa), q, tolerances)?;
            p = foot_a.point;
            let next = (p - q).norm();
            let settled = d - next <= 1.0e-14 * (1.0 + d);
            d = d.min(next);
            if (settled || step % DISTANCE_REFINES == 0)
                && let Some(uv_a) = foot_a.uv.or_else(|| place_on(a, FaceId(fa), p))
                && let Some(uv_b) = foot_b.uv.or_else(|| place_on(b, FaceId(fb), q))
                && let Some((on_a, on_b)) = crate::nearest::common_normal(
                    (a, FaceId(fa), uv_a),
                    (b, FaceId(fb), uv_b),
                    tolerances,
                )?
            {
                if holds(b, on_a, tolerances, cache_b)? || holds(a, on_b, tolerances, cache_a)? {
                    return Ok(0.0);
                }
                let there = (on_a - on_b).norm();
                if there <= d {
                    d = there;
                    p = on_a;
                }
            }
            if settled {
                break;
            }
        }
        least = least.min(d);
    }
    Ok(if least <= tolerances.linear {
        0.0
    } else {
        least
    })
}

/// Where a point on a face's boundary lies on its surface. Faces that touch
/// along a line do so at their edges as well.
fn place_on(body: &Body, face: FaceId, point: Point3<f64>) -> Option<(f64, f64)> {
    crate::domain::surface_to_uv(&body.face(face).ok()?.surface, point).ok()
}

/// The gap between two faces along the line from a ball's centre to the other
/// face, and its end on the first face. The nearest pair lies on such a line
/// where the ball face reaches it; the alternation creeps there when the gap
/// is small against the ball.
fn across_a_ball(
    (a, fa): (&Body, FaceId),
    (b, fb): (&Body, FaceId),
    tolerances: &Tolerances,
) -> Result<Option<(f64, Point3<f64>)>, QueryError> {
    let center = |body: &Body, face: FaceId| match body.face(face).map(|g| &g.surface) {
        Ok(ocad_brep::Surface::Sphere(sphere)) => Some(sphere.center()),
        _ => None,
    };
    let mut best: Option<(f64, Point3<f64>)> = None;
    if let Some(c) = center(b, fb) {
        let p = crate::nearest::face_foot(a, fa, c, tolerances)?.point;
        let q = crate::nearest::face_foot(b, fb, p, tolerances)?.point;
        best = Some(((p - q).norm(), p));
    }
    if let Some(c) = center(a, fa) {
        let q = crate::nearest::face_foot(b, fb, c, tolerances)?.point;
        let p = crate::nearest::face_foot(a, fa, q, tolerances)?.point;
        let there = (p - q).norm();
        if best.is_none_or(|(least, _)| there < least) {
            best = Some((there, p));
        }
    }
    Ok(best)
}

/// Whether `body` holds `point`, its boundary included. `cache` keeps what is
/// learnt of the body for the next point.
fn holds(
    body: &Body,
    point: Point3<f64>,
    tolerances: &Tolerances,
    cache: &mut crate::classify::ClassifyCache,
) -> Result<bool, QueryError> {
    crate::classify::classify_point_in_body(body, point, tolerances, cache)
        .map(|class| class != crate::classify::PointClass::Outside)
        .map_err(|error| QueryError::UnsupportedGeometry {
            reason: format!("classify: {error}"),
        })
}

/// The point of `body` nearest `point`, the interior included: `point`
/// itself when a solid holds it, else the nearest point of the boundary,
/// on a face, an edge or a vertex.
pub fn closest_point(
    body: &Body,
    point: Point3<f64>,
    tolerances: &Tolerances,
) -> Result<Point3<f64>, QueryError> {
    if body.topo().len_solids() == 0 {
        return Err(QueryError::InvalidInput {
            reason: "an empty body has no nearest point".to_string(),
        });
    }
    let mut cache = crate::classify::ClassifyCache::new();
    match crate::classify::classify_point_in_body(body, point, tolerances, &mut cache) {
        Ok(crate::classify::PointClass::Inside | crate::classify::PointClass::OnBoundary) => {
            return Ok(point);
        }
        Ok(crate::classify::PointClass::Outside) => {}
        Err(error) => {
            return Err(QueryError::UnsupportedGeometry {
                reason: format!("classify: {error}"),
            });
        }
    }
    nearest_feet(body, point, tolerances)?
        .first()
        .map(|foot| foot.point)
        .ok_or_else(|| QueryError::UnsupportedGeometry {
            reason: "the body has no boundary face".to_string(),
        })
}

/// How far `point` is from the boundary of `body`, on whichever side.
pub fn distance_to_boundary(
    body: &Body,
    point: Point3<f64>,
    tolerances: &Tolerances,
) -> Result<f64, QueryError> {
    let feet = nearest_feet(body, point, tolerances)?;
    Ok(feet.first().map_or(f64::INFINITY, |foot| foot.distance))
}

/// The edge of `body` nearest `point`, when it passes within `reach` of it:
/// how a caller names an edge by a point on it. Ties go to the lower id.
pub fn edge_at(
    body: &Body,
    point: Point3<f64>,
    reach: f64,
) -> Result<Option<ocad_topo::EdgeId>, QueryError> {
    if !(reach.is_finite() && reach >= 0.0) {
        return Err(QueryError::InvalidInput {
            reason: "the reach must be finite and not negative".to_string(),
        });
    }
    let mut best: Option<(f64, ocad_topo::EdgeId)> = None;
    for index in 0..body.topo().len_edges() as u32 {
        let edge = ocad_topo::EdgeId(index);
        // A collapsed edge has no curve: it names a point, not an edge.
        let Ok(geometry) = body.edge(edge) else {
            continue;
        };
        let (lo, hi) = geometry.range;
        if hi.partial_cmp(&lo) != Some(std::cmp::Ordering::Greater) {
            continue;
        }
        let Ok((_, gap)) =
            ocad_geom::project::curve_closest_point(&geometry.curve, (lo, hi), point)
        else {
            continue;
        };
        if gap <= reach && best.is_none_or(|(least, _)| gap < least) {
            best = Some((gap, edge));
        }
    }
    Ok(best.map(|(_, edge)| edge))
}

/// The face of `body`'s solids nearest `point`, when it lies within `reach`
/// of it: how a caller names a face by a point on it. Ties go to the lower
/// id.
pub fn face_at(
    body: &Body,
    point: Point3<f64>,
    reach: f64,
    tolerances: &Tolerances,
) -> Result<Option<FaceId>, QueryError> {
    if !(reach.is_finite() && reach >= 0.0) {
        return Err(QueryError::InvalidInput {
            reason: "the reach must be finite and not negative".to_string(),
        });
    }
    Ok(nearest_feet(body, point, tolerances)?
        .first()
        .filter(|foot| foot.distance <= reach)
        .map(|foot| foot.face))
}

/// The face feet of `point`, nearest first.
fn nearest_feet(
    body: &Body,
    point: Point3<f64>,
    tolerances: &Tolerances,
) -> Result<Vec<crate::nearest::FaceFoot>, QueryError> {
    // Every caller reads the nearest foot, or the feet within ten times the
    // linear tolerance of it: faces farther than that need no search.
    let margin = 100.0 * tolerances.linear.max(1.0e-12);
    let mut feet = crate::nearest::near_face_feet(body, point, margin, tolerances)?;
    feet.sort_by(|a, b| a.distance.total_cmp(&b.distance).then(a.face.cmp(&b.face)));
    Ok(feet)
}

/// Angle, in radians, within which the normals of faces meeting at a point
/// count as one tangent plane.
const TANGENT_AGREEMENT: f64 = 1.0e-6;

/// The outward normals of the faces whose nearest points lie within
/// `reach` of the nearest one, or `None` when they disagree (a crease) or
/// one has no tangent plane.
fn shared_normal(
    body: &Body,
    feet: &[crate::nearest::FaceFoot],
    reach: f64,
) -> Result<Option<Vector3<f64>>, QueryError> {
    let Some(first) = feet.first() else {
        return Ok(None);
    };
    let mut shared: Option<Vector3<f64>> = None;
    for foot in feet
        .iter()
        .filter(|foot| foot.distance <= first.distance + reach)
    {
        let Some(normal) = crate::nearest::outward_normal(body, foot.face, foot.point, foot.uv)?
        else {
            return Ok(None);
        };
        match shared {
            None => shared = Some(normal),
            Some(n) if (n - normal).norm() <= TANGENT_AGREEMENT => {}
            Some(_) => return Ok(None),
        }
    }
    Ok(shared)
}

/// Shared volume and gap between two bodies.
///
/// API placeholder: returns [`QueryError::NotImplemented`] until pairwise
/// interference lands.
pub fn interference(
    a: &Body,
    b: &Body,
    tolerances: &Tolerances,
) -> Result<Interference, QueryError> {
    let _ = (a, b, tolerances);
    Err(QueryError::NotImplemented {
        query: "interference",
    })
}

/// Betti numbers `[b0, b1, b2]` of the body's solid set: pieces, tunnels
/// and voids.
///
/// Each closed shell's genus follows from its Euler characteristic
/// `V - E + F - R` (collapsed pole edges left out, `R` the inner loops), and
/// for a solid in space the tunnels number the genera of all its shells
/// together. A shell that touches itself along an edge is counted from the
/// space outside, so a void that touches the skin along a curve is a void
/// still. Pieces that touch count as one piece; separate solids are
/// counted apart only when their bounds keep them apart by more than the
/// linear tolerance, and the query refuses solids it cannot tell apart.
pub fn betti(body: &Body, tolerances: &Tolerances) -> Result<[u64; 3], QueryError> {
    let topo = body.topo();
    let solids = topo.len_solids();
    let unsupported = |reason: &str| QueryError::UnsupportedGeometry {
        reason: reason.to_string(),
    };
    let mut tunnels = 0u64;
    let mut voids = 0u64;
    let mut solid_faces: Vec<Vec<FaceId>> = Vec::with_capacity(solids);
    let mut solid_vertices: Vec<Vec<VertexId>> = Vec::with_capacity(solids);
    for index in 0..solids {
        let data = body
            .solid(SolidId(index as u32))
            .map_err(|_| unsupported("a solid of the body has no shell"))?;
        let mut faces = Vec::new();
        let mut vertices = Vec::new();
        for shell in std::iter::once(data.shell).chain(data.voids.iter().copied()) {
            let count = shell_counts(body, shell)?;
            match crate::contact::seen_from_outside(body, shell, tolerances.linear) {
                Some(outside) => {
                    tunnels += outside.genus;
                    voids += outside.surfaces - 1;
                }
                None => tunnels += count.genus,
            }
            faces.extend(count.faces);
            vertices.extend(count.vertices);
        }
        voids += data.voids.len() as u64;
        solid_faces.push(faces);
        solid_vertices.push(vertices);
    }
    if solids > 1 {
        let mut owner: BTreeMap<u32, usize> = BTreeMap::new();
        for (index, vertices) in solid_vertices.iter().enumerate() {
            for vertex in vertices {
                if let Some(&other) = owner.get(&vertex.0)
                    && other != index
                {
                    return Err(unsupported(
                        "solids of the body share a vertex, so their contact is undecided",
                    ));
                }
                owner.insert(vertex.0, index);
            }
        }
        let bounds = solid_faces
            .iter()
            .map(|faces| faces_bounds(body, faces))
            .collect::<Option<Vec<_>>>()
            .ok_or_else(|| unsupported("a solid of the body has no conservative bounds"))?;
        let margin = tolerances.linear.max(0.0);
        for (index, a) in bounds.iter().enumerate() {
            for b in &bounds[index + 1..] {
                if boxes_meet(&a.expanded(margin), b) {
                    return Err(unsupported(
                        "separate solids of the body may touch, so their pieces are undecided",
                    ));
                }
            }
        }
    }
    Ok([solids as u64, tunnels, voids])
}

fn boxes_meet(a: &BodyBounds, b: &BodyBounds) -> bool {
    a.min.x <= b.max.x
        && b.min.x <= a.max.x
        && a.min.y <= b.max.y
        && b.min.y <= a.max.y
        && a.min.z <= b.max.z
        && b.min.z <= a.max.z
}

/// The genus of one closed shell with the faces and vertices it uses.
struct ShellCounts {
    genus: u64,
    faces: Vec<FaceId>,
    vertices: Vec<VertexId>,
}

fn shell_counts(body: &Body, shell: ShellId) -> Result<ShellCounts, QueryError> {
    let topo = body.topo();
    let unsupported = |reason: &str| QueryError::UnsupportedGeometry {
        reason: reason.to_string(),
    };
    let uses = topo
        .shell_faces(shell)
        .ok_or_else(|| unsupported("a shell of the body has no faces"))?;
    let mut faces = Vec::with_capacity(uses.len());
    let mut inner_loops = 0i64;
    let mut edge_uses: BTreeMap<u32, u32> = BTreeMap::new();
    let mut vertices: BTreeSet<u32> = BTreeSet::new();
    for use_ in uses {
        faces.push(use_.face);
        let loops = topo
            .face_loops(use_.face)
            .ok_or_else(|| unsupported("a face of the body has no loops"))?;
        if loops.is_empty() {
            return Err(unsupported(
                "a face without boundary loops has no Euler count",
            ));
        }
        // Loops that touch in a vertex bound the face as one.
        let mut bounds: Vec<BTreeSet<u32>> = Vec::with_capacity(loops.len());
        for loop_ in loops {
            let mut bound = BTreeSet::new();
            for edge_use in &loop_.uses {
                let edge = edge_use.edge;
                for vertex in [topo.edge_start(edge), topo.edge_end(edge)]
                    .into_iter()
                    .flatten()
                {
                    vertices.insert(vertex.0);
                    bound.insert(vertex.0);
                }
                let collapsed = body
                    .edge(edge)
                    .map_err(|_| unsupported("an edge of the body has no geometry"))?
                    .degenerated;
                if !collapsed {
                    *edge_uses.entry(edge.0).or_insert(0) += 1;
                }
            }
            let (touching, apart): (Vec<_>, Vec<_>) = bounds
                .into_iter()
                .partition(|other| !other.is_disjoint(&bound));
            bound.extend(touching.into_iter().flatten());
            bounds = apart;
            bounds.push(bound);
        }
        inner_loops += bounds.len() as i64 - 1;
    }
    if edge_uses.values().any(|&count| count != 2) {
        return Err(unsupported(
            "a shell edge is not used exactly twice, so the shell is open or non-manifold",
        ));
    }
    let euler = vertices.len() as i64 - edge_uses.len() as i64 + faces.len() as i64 - inner_loops;
    if euler > 2 || (2 - euler) % 2 != 0 {
        return Err(QueryError::UnsupportedGeometry {
            reason: format!("a shell has Euler characteristic {euler}, not a closed surface's"),
        });
    }
    Ok(ShellCounts {
        genus: ((2 - euler) / 2) as u64,
        faces,
        vertices: vertices.into_iter().map(VertexId).collect(),
    })
}

/// The outward unit normals of the faces that come nearest to `point`: one
/// inside a face, one a face on an edge.
pub fn outward_normals_at(
    body: &Body,
    point: Point3<f64>,
    tolerances: &Tolerances,
) -> Result<Vec<Vector3<f64>>, QueryError> {
    let reach = 10.0 * tolerances.linear;
    let feet = nearest_feet(body, point, tolerances)?;
    let least = feet.first().map_or(0.0, |foot| foot.distance);
    let mut normals = Vec::new();
    for foot in feet.iter().filter(|foot| foot.distance <= least + reach) {
        normals.extend(crate::nearest::outward_normal(
            body, foot.face, foot.point, foot.uv,
        )?);
    }
    Ok(normals)
}

/// Outward unit normal at a boundary point: `None` at a crease, where the
/// faces through the point meet at an angle, at a point with no tangent
/// plane (a cone's apex), and off the boundary by more than ten linear
/// tolerances. Faces that meet smoothly share their normal.
pub fn normal_at(
    body: &Body,
    point: Point3<f64>,
    tolerances: &Tolerances,
) -> Result<Option<Vector3<f64>>, QueryError> {
    let reach = 10.0 * tolerances.linear;
    let feet = nearest_feet(body, point, tolerances)?;
    if feet.first().is_none_or(|foot| foot.distance > reach) {
        return Ok(None);
    }
    shared_normal(body, &feet, reach)
}

/// Principal curvatures `[k1, k2]`, `k1 >= k2`, at the boundary point
/// nearest `point`, positive where the boundary bends away from its outward
/// normal (a ball) and negative round a hole; `None` where that point lies
/// on a crease or has no tangent plane.
pub fn curvature_at(
    body: &Body,
    point: Point3<f64>,
    tolerances: &Tolerances,
) -> Result<Option<[f64; 2]>, QueryError> {
    let reach = 10.0 * tolerances.linear;
    let feet = nearest_feet(body, point, tolerances)?;
    if shared_normal(body, &feet, reach)?.is_none() {
        return Ok(None);
    }
    let Some(first) = feet.first() else {
        return Ok(None);
    };
    // Prefer a face whose nearest point is an interior foot.
    let chosen = feet
        .iter()
        .filter(|foot| foot.distance <= first.distance + reach)
        .find(|foot| foot.uv.is_some())
        .unwrap_or(first);
    Ok(crate::nearest::principal_curvatures(
        body,
        chosen.face,
        chosen.point,
        chosen.uv,
    )?)
}

/// Distances from `origin` along `direction` to every meeting of the ray
/// with the faces of the body's solids, sorted, in length units whatever
/// the length of `direction`.
///
/// Each face reports the hits that land inside its trimmed domain or on
/// its boundary, so a ray through an edge meets every face there and may
/// list that point once per face; meetings behind the origin by more than
/// the linear tolerance are dropped.
pub fn raycast(
    body: &Body,
    origin: Point3<f64>,
    direction: Vector3<f64>,
    tolerances: &Tolerances,
) -> Result<Vec<f64>, QueryError> {
    raycast_cached(
        body,
        origin,
        direction,
        tolerances,
        &mut crate::classify::ClassifyCache::new(),
    )
}

/// [`raycast`] backed by a per-body cache of the faces' ray tables, for a
/// caller casting many rays at one body: each spline face's patches and
/// each swept face's domain are built once, not once per ray (a filleted
/// part took some 60 ms a ray).
pub fn raycast_cached(
    body: &Body,
    origin: Point3<f64>,
    direction: Vector3<f64>,
    tolerances: &Tolerances,
    cache: &mut crate::classify::ClassifyCache,
) -> Result<Vec<f64>, QueryError> {
    let length = direction.norm();
    if !(length.is_finite() && length > 0.0) || !origin.coords.iter().all(|c| c.is_finite()) {
        return Err(QueryError::InvalidInput {
            reason: "a ray needs a finite origin and a nonzero direction".to_string(),
        });
    }
    let unit = direction / length;
    let topo = body.topo();
    let mut faces = BTreeSet::new();
    for index in 0..topo.len_solids() {
        let data =
            body.solid(SolidId(index as u32))
                .map_err(|_| QueryError::UnsupportedGeometry {
                    reason: "a solid of the body has no shell".to_string(),
                })?;
        for shell in std::iter::once(data.shell).chain(data.voids.iter().copied()) {
            for use_ in topo.shell_faces(shell).unwrap_or(&[]) {
                faces.insert(use_.face.0);
            }
        }
    }
    let mut distances = Vec::new();
    for face in faces {
        let unsupported = |error: crate::classify::ClassifyError| QueryError::UnsupportedGeometry {
            reason: format!("ray against face {face}: {error}"),
        };
        let (swept, patches) = cache.ray_tables(body, FaceId(face)).map_err(unsupported)?;
        let hits = crate::classify::ray_face_hits_prepared(
            body,
            FaceId(face),
            origin,
            unit,
            tolerances,
            swept,
            patches,
        )
        .map_err(unsupported)?;
        for hit in hits.hits {
            if hit.side != crate::domain::DomainSide::Outside && hit.distance >= -tolerances.linear
            {
                distances.push(hit.distance.max(0.0));
            }
        }
    }
    distances.sort_by(f64::total_cmp);
    Ok(distances)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_box() -> Result<Body, String> {
        sample_box_sized([0.0; 3], [10.0, 10.0, 10.0])
    }

    fn sample_box_sized(origin: [f64; 3], size: [f64; 3]) -> Result<Body, String> {
        ocad_build::prim::box_solid(origin, size[0], size[1], size[2])
            .map_err(|error| error.to_string())
    }

    #[test]
    fn box_centroid_and_inertia_meet_the_protocol_example() -> Result<(), String> {
        let body = sample_box_sized([0.0; 3], [10.0, 20.0, 30.0])?;
        let t = Tolerances::spike();
        let c = centroid(&body, &t)
            .map_err(|e| e.to_string())?
            .ok_or("box has a centroid")?;
        assert!(
            (c - Point3::new(5.0, 10.0, 15.0)).norm() < 1e-9,
            "centroid {c:?}"
        );
        let j = inertia(&body, &t).map_err(|e| e.to_string())?;
        let expected = Matrix3::from_diagonal(&Vector3::new(650000.0, 500000.0, 250000.0));
        assert!((j - expected).norm() < 1e-6, "inertia {j}");
        Ok(())
    }

    #[test]
    fn points_name_the_edge_and_face_they_lie_on() -> Result<(), String> {
        let body = sample_box_sized([0.0; 3], [4.0, 3.0, 2.0])?;
        let t = Tolerances::spike();
        let edge = edge_at(&body, Point3::new(4.0, 3.0, 1.0), 1.0e-6)
            .map_err(|e| e.to_string())?
            .ok_or("a point on the box's vertical edge names it")?;
        let geometry = body.edge(edge).map_err(|e| e.to_string())?;
        for at in [geometry.range.0, geometry.range.1] {
            let p = geometry.curve.point(at).map_err(|e| e.to_string())?;
            assert!(
                (p.x - 4.0).abs() < 1e-12 && (p.y - 3.0).abs() < 1e-12,
                "{p:?}"
            );
        }
        let none = edge_at(&body, Point3::new(2.0, 1.5, 2.0), 1.0e-6).map_err(|e| e.to_string())?;
        assert_eq!(none, None, "the middle of the top face is on no edge");
        let face = face_at(&body, Point3::new(2.0, 1.5, 2.0), 1.0e-6, &t)
            .map_err(|e| e.to_string())?
            .ok_or("a point on the top face names it")?;
        let normal = normal_at(&body, Point3::new(2.0, 1.5, 2.0), &t).map_err(|e| e.to_string())?;
        assert_eq!(normal.map(|n| n.z > 0.5), Some(true));
        let top = body.face(face).map_err(|e| e.to_string())?;
        let ocad_brep::Surface::Plane(plane) = &top.surface else {
            return Err("the top face is planar".to_string());
        };
        assert!((plane.origin().z - 2.0).abs() < 1e-12);
        let off =
            face_at(&body, Point3::new(2.0, 1.5, 3.0), 1.0e-6, &t).map_err(|e| e.to_string())?;
        assert_eq!(off, None, "a point off the box is on no face");
        Ok(())
    }

    #[test]
    fn points_name_the_faces_of_a_body_moved_off_the_axes() -> Result<(), String> {
        // A point on a face of a body away from the axes sits off its
        // carrier by rounding alone, a residual pointing anywhere: the foot
        // search must still take it as the foot.
        let rotation = nalgebra::Rotation3::from_axis_angle(
            &nalgebra::Unit::new_normalize(Vector3::new(0.87, 0.03, 0.49)),
            1.1,
        )
        .into_inner();
        let motion = ocad_math::Rigid3::new(rotation, Vector3::new(-9.45, 17.84, 19.70));
        let body =
            ocad_build::transformed_body(&sample_box_sized([0.0; 3], [4.0, 3.0, 2.0])?, &motion);
        let t = Tolerances::spike();
        let middles = [
            [2.0, 1.5, 0.0],
            [2.0, 1.5, 2.0],
            [2.0, 0.0, 1.0],
            [2.0, 3.0, 1.0],
            [0.0, 1.5, 1.0],
            [4.0, 1.5, 1.0],
        ];
        let mut named = Vec::new();
        for local in middles {
            let p = motion.apply_point(Point3::from(local));
            let face = face_at(&body, p, 1.0e-6, &t)
                .map_err(|e| e.to_string())?
                .ok_or(format!("the middle {local:?} of a face names it"))?;
            named.push(face);
        }
        named.sort();
        named.dedup();
        assert_eq!(named.len(), 6, "each middle names its own face");
        Ok(())
    }

    /// The suite's `booleans/scale/far-from-origin-cone-and-cylinder`
    /// operand: a cone 6e4 mm out has the moments of the same cone at the
    /// origin, moved (and is integrated as fast).
    #[test]
    fn a_far_cone_has_the_moments_of_the_cone_at_the_origin() -> Result<(), String> {
        let t = Tolerances::spike();
        let x = Vector3::new(0.16793767469963738, 0.9633642370150739, 0.20910830747926631);
        let y = Vector3::new(
            0.9545567266659245,
            -0.21189328669061225,
            0.20957740964208402,
        );
        let rotation = Matrix3::from_columns(&[x, y, x.cross(&y)]);
        let far = Vector3::new(13246.55462927438, -3944.8600246909677, -55908.839291808545);
        let cone = ocad_build::prim::cone_solid(6.0, 3.0, 9.0).map_err(|e| e.to_string())?;
        let near = ocad_build::transformed_body(
            &cone,
            &ocad_math::Rigid3::new(rotation, Vector3::zeros()),
        );
        let away = ocad_build::transformed_body(&cone, &ocad_math::Rigid3::new(rotation, far));
        let (c0, j0) = mass_moments(&near, &t)
            .map_err(|e| e.to_string())?
            .ok_or("the cone has moments")?;
        let (c1, j1) = mass_moments(&away, &t)
            .map_err(|e| e.to_string())?
            .ok_or("the far cone has moments")?;
        assert!(
            (c1 - (c0 + far)).norm() < 1e-9,
            "{c1:?} against {:?}",
            c0 + far
        );
        assert!((j1 - j0).norm() < 1e-7 * j0.norm(), "{j1} against {j0}");
        Ok(())
    }

    #[test]
    fn empty_body_has_no_centroid_and_zero_inertia() -> Result<(), String> {
        let t = Tolerances::spike();
        let empty = Body::new();
        assert_eq!(centroid(&empty, &t).map_err(|e| e.to_string())?, None);
        assert_eq!(
            inertia(&empty, &t).map_err(|e| e.to_string())?,
            Matrix3::zeros()
        );
        assert_eq!(betti(&empty, &t).map_err(|e| e.to_string())?, [0, 0, 0]);
        Ok(())
    }

    #[test]
    fn betti_counts_pieces_tunnels_and_voids() -> Result<(), String> {
        let t = Tolerances::spike();
        let cube = sample_box()?;
        assert_eq!(betti(&cube, &t).map_err(|e| e.to_string())?, [1, 0, 0]);
        let ring = ocad_build::prim::torus_solid(10.0, 2.0).map_err(|e| e.to_string())?;
        assert_eq!(betti(&ring, &t).map_err(|e| e.to_string())?, [1, 1, 0]);
        let ball = ocad_build::prim::sphere_solid(3.0).map_err(|e| e.to_string())?;
        assert_eq!(betti(&ball, &t).map_err(|e| e.to_string())?, [1, 0, 0]);
        let rod = ocad_build::prim::cylinder_solid(2.0, 5.0).map_err(|e| e.to_string())?;
        assert_eq!(betti(&rod, &t).map_err(|e| e.to_string())?, [1, 0, 0]);
        let cone = ocad_build::prim::cone_solid(3.0, 0.0, 5.0).map_err(|e| e.to_string())?;
        assert_eq!(betti(&cone, &t).map_err(|e| e.to_string())?, [1, 0, 0]);
        Ok(())
    }

    #[test]
    fn rays_meet_the_box_faces_at_their_distances() -> Result<(), String> {
        let body = sample_box_sized([0.0; 3], [10.0, 20.0, 30.0])?;
        let t = Tolerances::spike();
        let hits = raycast(
            &body,
            Point3::new(-5.0, 10.0, 15.0),
            Vector3::new(2.0, 0.0, 0.0),
            &t,
        )
        .map_err(|e| e.to_string())?;
        assert_eq!(hits.len(), 2, "{hits:?}");
        assert!(
            (hits[0] - 5.0).abs() < 1e-9 && (hits[1] - 15.0).abs() < 1e-9,
            "{hits:?}"
        );
        let miss = raycast(&body, Point3::new(-5.0, 30.0, 15.0), Vector3::x(), &t)
            .map_err(|e| e.to_string())?;
        assert!(miss.is_empty(), "{miss:?}");
        let inside = raycast(&body, Point3::new(5.0, 10.0, 15.0), Vector3::z(), &t)
            .map_err(|e| e.to_string())?;
        assert_eq!(inside.len(), 1, "{inside:?}");
        assert!((inside[0] - 15.0).abs() < 1e-9);
        let ball = ocad_build::prim::sphere_solid(3.0).map_err(|e| e.to_string())?;
        let through = raycast(&ball, Point3::new(-10.0, 0.5, 0.2), Vector3::x(), &t)
            .map_err(|e| e.to_string())?;
        let half = (9.0f64 - 0.25 - 0.04).sqrt();
        assert_eq!(through.len(), 2, "{through:?}");
        assert!((through[0] - (10.0 - half)).abs() < 1e-9, "{through:?}");
        assert!((through[1] - (10.0 + half)).abs() < 1e-9, "{through:?}");
        Ok(())
    }

    #[test]
    fn distances_meet_the_closed_forms() -> Result<(), String> {
        let t = Tolerances::spike();
        let prism = sample_box_sized([0.0; 3], [10.0, 20.0, 30.0])?;
        let ball = ocad_build::transformed_body(
            &ocad_build::prim::sphere_solid(5.0).map_err(|e| e.to_string())?,
            &ocad_math::Rigid3::new(Matrix3::identity(), Vector3::new(30.0, 0.0, 0.0)),
        );
        let d = distance(&prism, &ball, &t).map_err(|e| e.to_string())?;
        assert!((d - 15.0).abs() < 1e-9, "box to ball {d}");
        let back = distance(&ball, &prism, &t).map_err(|e| e.to_string())?;
        assert!((back - d).abs() < 1e-9, "both ways round {back}");
        let corner = ocad_build::transformed_body(
            &ocad_build::prim::sphere_solid(1.0).map_err(|e| e.to_string())?,
            &ocad_math::Rigid3::new(Matrix3::identity(), Vector3::new(13.0, 24.0, 30.0)),
        );
        let d = distance(&prism, &corner, &t).map_err(|e| e.to_string())?;
        assert!(
            (d - (25.0f64.sqrt() - 1.0)).abs() < 1e-9,
            "edge to ball {d}"
        );
        let inside = ocad_build::transformed_body(
            &ocad_build::prim::sphere_solid(2.0).map_err(|e| e.to_string())?,
            &ocad_math::Rigid3::new(Matrix3::identity(), Vector3::new(5.0, 10.0, 15.0)),
        );
        assert_eq!(
            distance(&prism, &inside, &t).map_err(|e| e.to_string())?,
            0.0
        );
        let rod = ocad_build::transformed_body(
            &ocad_build::prim::cylinder_solid(2.0, 10.0).map_err(|e| e.to_string())?,
            &ocad_math::Rigid3::new(Matrix3::identity(), Vector3::new(16.0, 10.0, 5.0)),
        );
        let d = distance(&prism, &rod, &t).map_err(|e| e.to_string())?;
        assert!((d - 4.0).abs() < 1e-9, "box to rod {d}");
        Ok(())
    }

    #[test]
    fn round_faces_near_touching_keep_their_closed_forms() -> Result<(), String> {
        let t = Tolerances::spike();
        let ball = ocad_build::prim::sphere_solid(5.0).map_err(|e| e.to_string())?;
        let rod = ocad_build::prim::cylinder_solid(3.0, 40.0).map_err(|e| e.to_string())?;
        // The rod's axis along x, its middle over the ball or the other rod.
        let lying = |up: f64| {
            let turn = Matrix3::new(0.0, 0.0, 1.0, 0.0, 1.0, 0.0, -1.0, 0.0, 0.0);
            let by = ocad_math::Rigid3::new(turn, Vector3::new(-20.3, 0.7, up));
            ocad_build::transformed_body(&rod, &by)
        };
        let upright = {
            let turn = Matrix3::new(1.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 1.0, 0.0);
            let by = ocad_math::Rigid3::new(turn, Vector3::new(0.4, 20.0, 0.0));
            ocad_build::transformed_body(&rod, &by)
        };
        for gap in [1.0, 1.0e-2, 1.0e-4, 0.0, -1.0e-4, -1.0e-2] {
            let want = f64::max(gap, 0.0);
            let off = ((8.0f64 + gap).powi(2) - 0.49).sqrt();
            for (a, b) in [(&ball, &lying(off)), (&upright, &lying(6.0 + gap))] {
                for (a, b) in [(a, b), (b, a)] {
                    let d = distance(a, b, &t).map_err(|e| e.to_string())?;
                    assert!((d - want).abs() < 1e-7, "{d} at a gap of {gap}");
                }
            }
        }
        Ok(())
    }

    #[test]
    fn query_stubs_return_not_implemented() -> Result<(), String> {
        let body = sample_box()?;
        let tolerances = Tolerances::spike();
        assert!(matches!(
            interference(&body, &body, &tolerances),
            Err(QueryError::NotImplemented {
                query: "interference"
            })
        ));
        Ok(())
    }
}
