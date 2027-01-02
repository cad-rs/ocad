//! Fast paths: answers the general algorithm would give, reached sooner,
//! registered in one place and run under a policy.
//!
//! A fast path is one of four kinds ([`Tier`]):
//!
//! - a **closed form**: the same quantity by formula (a torus's parameters
//!   by `atan2`, a distance to an analytic carrier);
//! - a **recognition**: a carrier seen as the simpler one it is (a spline
//!   patch that is a plane, an extrusion that is a cylinder);
//! - a **shortcut**: a stage skipped because its outcome is known (two
//!   operands proved apart);
//! - a **construction**: the answer for a recognised class of input built
//!   in closed form (a prism shelled open at a cap); the general algorithm
//!   may not reach it at all.
//!
//! Each is registered once in the table below as a [`PathId`], with its
//! tier, the state it starts in and where it runs. The code that runs one
//! asks through [`attempt`] (the fast path may decline with `None`),
//! [`attempt_result`] (the same, for a fallible fast path) or [`choose`]
//! (an alternative that always answers when allowed). Wherever a fast
//! path is not allowed, or declines, the general algorithm follows: no
//! call site needs to know why.
//!
//! Which fast paths may run is a [`Policy`]. The process starts from the
//! registry's states, or from `OCAD_FAST_PATHS` (see [`Policy::parse`]);
//! [`with_policy`] sets another for the duration of a call on this
//! thread, so one test can run an operation both ways and compare.
//!
//! Every ask is counted on its thread, as taken, declined, failed or
//! skipped by the policy, in a [`Record`]: which paths answered can be
//! asserted in tests and printed beside timings (`cargo xtask paths`).
//!
//! A fast path is admitted under these rules (`docs/tech-selection.md`
//! §193):
//!
//! 1. It gives the general algorithm's answer, within the operation's
//!    tolerance, or declines. A faster path that changes an answer is a
//!    defect, not an optimisation.
//! 2. Declining leaves nothing behind: no state is changed before the
//!    fast path knows it will answer.
//! 3. Declining is not failing. `None` hands the case to the general
//!    algorithm; an error is a real failure and propagates.
//! 4. Its result passes the same checks as the general algorithm's.
//! 5. `cargo xtask paths` holds it to the general algorithm on a corpus,
//!    for answers and for time.

use std::cell::Cell;
use std::fmt;
use std::sync::OnceLock;

/// The kind of answer a fast path gives.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Tier {
    /// The same quantity by formula.
    ClosedForm,
    /// A carrier seen as the simpler one it is.
    Recognition,
    /// A stage skipped because its outcome is known.
    Shortcut,
    /// The answer for a recognised class of input built in closed form.
    Construction,
}

impl Tier {
    /// Every tier, in order.
    pub const ALL: [Tier; 4] = [
        Tier::ClosedForm,
        Tier::Recognition,
        Tier::Shortcut,
        Tier::Construction,
    ];

    /// The tier's name in a policy spec.
    pub const fn name(self) -> &'static str {
        match self {
            Tier::ClosedForm => "closed-form",
            Tier::Recognition => "recognition",
            Tier::Shortcut => "shortcut",
            Tier::Construction => "construction",
        }
    }
}

macro_rules! registry {
    ($(
        $(#[doc = $doc:literal])*
        $id:ident = $name:literal, $tier:ident, $state:ident;
    )*) => {
        /// One registered fast path. The table in this module is the
        /// index of them all: its name in a policy spec, its tier, the
        /// state it starts in, and (in its documentation) where it runs
        /// and what it replaces.
        #[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
        pub enum PathId {
            $( $(#[doc = $doc])* $id, )*
        }

        impl PathId {
            /// Every registered fast path, in registry order.
            pub const ALL: &'static [PathId] = &[ $( PathId::$id, )* ];

            /// The fast path's name in a policy spec and in reports.
            pub const fn name(self) -> &'static str {
                match self { $( PathId::$id => $name, )* }
            }

            /// The fast path's tier.
            pub const fn tier(self) -> Tier {
                match self { $( PathId::$id => Tier::$tier, )* }
            }

            /// The fast path's entry in the table: where it runs and what
            /// it replaces.
            pub fn summary(self) -> &'static str {
                match self { $( PathId::$id => concat!($($doc),*).trim_start(), )* }
            }

            /// Whether the fast path runs under the registry's policy.
            pub const fn starts_on(self) -> bool {
                match self { $( PathId::$id => registry!(@on $state), )* }
            }
        }
    };
    (@on on) => { true };
    (@on off) => { false };
}

registry! {
    // Closed forms.
    /// `ocad-geom` `project::curve_closest_point`: the foot on a line by
    /// projection, instead of the general curve extremum search.
    LineClosestPoint = "line-closest-point", ClosedForm, on;
    /// `ocad-topoalgo` `projection::point_to_uv_seeded`: a torus's
    /// parameters by `atan2`, instead of the seeded general inverse.
    TorusUv = "torus-uv", ClosedForm, on;
    /// `ocad-topoalgo` `domain::surface_to_uv_seeded`: an affine or
    /// bilinear spline patch inverted in closed form, instead of the
    /// windowed Newton inverse.
    SplineUv = "spline-uv", ClosedForm, on;
    /// `ocad-topoalgo` `domain::surface_to_uv_seeded`: an offset of a
    /// linear extrusion inverted through its profile, instead of the
    /// basis-seeded refinement on the offset carrier.
    OffsetExtrusionUv = "offset-extrusion-uv", ClosedForm, on;
    /// `ocad-topoalgo` `classify::surface_distance`: the distance to an
    /// analytic or swept carrier in closed form, instead of the
    /// projection and its foot.
    SurfaceDistance = "surface-distance", ClosedForm, on;
    /// `ocad-topoalgo` `make_blocks::surface_normal_at`: an analytic
    /// carrier's own normal, instead of the cross product of partials.
    SurfaceNormal = "surface-normal", ClosedForm, on;
    /// `ocad-topoalgo` `classify::ray_face_hits_with_swept`: a ray against
    /// a bilinear patch solved as a quadratic, instead of the general
    /// spline ray march.
    BilinearRayHits = "bilinear-ray-hits", ClosedForm, on;
    /// `ocad-topoalgo` `measure::face_area`: a planar carrier's area from
    /// its loops' uv area, instead of the general surface integral.
    PlanarFaceArea = "planar-face-area", ClosedForm, on;
    /// `ocad-topoalgo` `phases` edge/edge common parts: two straight
    /// segments (degree-one splines included) meet as lines.
    StraightEdgesMeet = "straight-edges-meet", ClosedForm, on;
    /// `ocad-topoalgo` `phases` edge/edge common parts: a line or spline
    /// against a spline by the dedicated intersectors, instead of the
    /// general curve/curve common parts.
    SplineEdgesMeet = "spline-edges-meet", ClosedForm, on;
    /// `ocad-topoalgo` `ruled::rulings_through`: a quadric cut by the
    /// rulings of an extruded wall or of a spline surface straight one way,
    /// as a thread's flank is, or a sphere by a cylinder's or cone's,
    /// at the roots of a quadratic, instead of a marched section.
    RuledQuadricSection = "ruled-quadric-section", ClosedForm, on;
    /// `ocad-topoalgo` `turned::revolution_cylinder_curves`: a turned surface
    /// cut by a cylinder lying square across its axis, circle by circle,
    /// instead of a marched section.
    TurnedCylinderSection = "turned-cylinder-section", ClosedForm, on;

    // Recognitions.
    /// `ocad-brep` `Surface::analytic_primitive`: an extrusion recognised
    /// as the plane or cylinder it is, for the section and split paths.
    ExtrusionAsPrimitive = "extrusion-as-primitive", Recognition, on;
    /// `ocad-brep` `ExtrusionSurface::as_plane`: a straight-basis extrusion
    /// square to its basis as a plane with the same parameters.
    ExtrusionAsPlane = "extrusion-as-plane", Recognition, on;
    /// `ocad-brep` `ExtrusionSurface::as_plane_geometric`: a straight-basis
    /// extrusion as the plane it lies in, its parameters not kept.
    ExtrusionAsObliquePlane = "extrusion-as-oblique-plane", Recognition, on;
    /// `ocad-brep` `ExtrusionSurface::as_cylinder`: a circle extruded along
    /// its normal as a right circular cylinder.
    ExtrusionAsCylinder = "extrusion-as-cylinder", Recognition, on;
    /// `ocad-topoalgo` `domain::canonical_offset`: an offset of an
    /// analytic or reducible carrier as the analytic carrier it is.
    OffsetAsAnalytic = "offset-as-analytic", Recognition, on;
    /// `ocad-topoalgo` `domain::plane_view`: an affine planar spline patch
    /// or straight extrusion as a plane with the same parameters.
    SplineAsPlane = "spline-as-plane", Recognition, on;
    /// `ocad-topoalgo` `domain::geometric_plane`: an oblique bilinear patch
    /// or straight extrusion as the plane it lies in.
    ObliquePlane = "oblique-plane", Recognition, on;
    /// `ocad-topoalgo` `domain::line_view`: a degree-one spline edge as the
    /// line it is.
    SplineAsLine = "spline-as-line", Recognition, on;
    /// `ocad-topoalgo` `domain::canonical_surface`: the plane or cylinder
    /// a planar spline or extrusion carrier reduces to.
    CanonicalSurface = "canonical-surface", Recognition, on;
    /// `ocad-topoalgo` `domain::canonical_curve`: the line a degree-one
    /// spline edge reduces to.
    CanonicalCurve = "canonical-curve", Recognition, on;
    /// `ocad-topoalgo` `measure::is_bilinear_patch`: a degree-one, two by
    /// two unit-weight patch, whose area and moments are polynomial.
    BilinearPatch = "bilinear-patch", Recognition, on;
    /// `ocad-modeling` `boolean::boolean`: an operand's planar spline
    /// faces recast as planes before the region pipeline.
    PlanarSplinesInBoolean = "planar-splines-in-boolean", Recognition, on;
    /// `ocad-modeling` `builder::halfspace_plane`: a one-face half-space on
    /// a planar spline or straight extrusion seen as a plane.
    HalfSpaceCarrier = "half-space-carrier", Recognition, on;
    /// `ocad-step` revolved profiles: a degree-one spline profile edge read
    /// as a line, so the revolution canonicalises to a quadric.
    StraightRevolutionProfile = "straight-revolution-profile", Recognition, on;

    // Shortcuts.
    /// `ocad-topoalgo` `measure::spline_face_covers_domain`: a spline face
    /// whose loops cover its whole domain integrates over the domain.
    SplineFaceCoversDomain = "spline-face-covers-domain", Shortcut, on;
    /// `ocad-topoalgo` `domain` swept-face tables: a quadric wall bounded
    /// by two latitude rims classifies by its `v` window alone.
    WallVWindow = "wall-v-window", Shortcut, on;
    /// `ocad-topoalgo` `domain` swept-face tables: an untrimmed torus seam
    /// wire covers the whole torus.
    FullTorusWire = "full-torus-wire", Shortcut, on;
    /// `ocad-topoalgo` `domain` swept-face tables: which carriers need the
    /// sampled ring rather than their analytic uv arms.
    SweptRingCarriers = "swept-ring-carriers", Shortcut, on;
    /// `ocad-modeling` `builder::same_domain_carrier`: two carriers of one
    /// kind compared by their parameters, instead of by projecting a
    /// sample point.
    SameDomainCarrier = "same-domain-carrier", Shortcut, on;
    /// `ocad-hlr` silhouettes: a planar face has none.
    PlanarSilhouette = "planar-silhouette", Shortcut, on;
    /// `ocad-modeling` `boolean::boolean` stage 0: operands proved apart
    /// or one inside the other settle the operation without sections.
    BooleanRelation = "boolean-relation", Shortcut, on;
    /// `ocad-modeling` `builder::boolean_with_builder`: two solids whose
    /// vertices, edges and faces all coincide are one, without sections.
    SameSolid = "same-solid", Shortcut, on;
    /// `ocad-modeling` `builder::boolean_with_builder`: a solid whose faces
    /// all keep clear of the other's, and which lies inside it, settles by
    /// one point of each, without sections.
    SolidWithin = "solid-within", Shortcut, on;
    /// `ocad-modeling` `boolean::boolean`: sheets on one carrier, one
    /// inside the other, settle without sections.
    SheetSameCarrier = "sheet-same-carrier", Shortcut, on;
    /// `ocad-modeling` `builder::boolean_with_builder`: solids sharing a
    /// carrier face, one inside the other, settle without sections.
    SolidSameCarrier = "solid-same-carrier", Shortcut, on;
    /// `ocad-modeling` `fuse_disjoint` callers: tools proved apart from one
    /// another cut as one tool, instead of one cut each.
    DisjointTools = "disjoint-tools", Shortcut, on;

    // Constructions.
    /// `ocad-modeling` `builder::boolean_with_builder`: a solid clipped by
    /// a one-face half-space on a plane.
    HalfSpaceClip = "half-space-clip", Construction, on;
    /// `ocad-modeling` `builder::boolean_with_builder`: operands of
    /// spheres and planes on one sphere carrier, through the region pipeline.
    SharedSphereCarrier = "shared-sphere-carrier", Construction, on;
    /// `ocad-modeling` `offset::drilled`: a convex block drilled through by
    /// round holes, grown round in closed form (§190).
    DrilledBlockOffset = "drilled-block-offset", Construction, on;
    /// `ocad-modeling` `offset::solid`: a cone to its apex grown round,
    /// its apex a ball.
    ApexConeOffset = "apex-cone-offset", Construction, on;
    /// `ocad-modeling` `offset::revolved`: a solid of revolution grown by
    /// its meridian where the general round offset fails (§192).
    RevolvedOffset = "revolved-offset", Construction, on;
    /// `ocad-modeling` `offset::closing`: faces moved until some close, those
    /// deleted first, or groups moved apart, where the general offset fails
    /// (§228).
    ClosingOffset = "closing-offset", Construction, on;
    /// `ocad-modeling` `offset::revolved`: a closed round shell's cavity
    /// shrunk by its meridian (§192).
    RevolvedCavity = "revolved-cavity", Construction, on;
    /// `ocad-modeling` `offset::prism_shell`: a convex prism shelled open
    /// at a cap (§191).
    OpenPrismShell = "open-prism-shell", Construction, on;
    /// `ocad-modeling` `blend::pipeline`: a smooth chain round a plane face
    /// rounded by cylinders, tori, balls and pipes, wall by wall (§210).
    SmoothChainRound = "smooth-chain-round", Construction, on;
    /// `ocad-modeling` `blend::pipeline`: a chamfer along a smooth chain that
    /// passes between curved faces, cut where its contacts cross from one face
    /// to the next (§252).
    SmoothChainBevel = "smooth-chain-bevel", Construction, on;
    /// `ocad-modeling` `blend::pipeline`: a round whose ball slides off the
    /// face beside its edge onto the next one, which touches it (§253).
    SlidingRound = "sliding-round", Construction, on;
    /// `ocad-modeling` `blend::pipeline`: rounds each made a solid of its own,
    /// run on into the walls that close round its ends, and joined to the body
    /// or cut from it one after another (§253).
    SunkRounds = "sunk-rounds", Construction, on;
    /// `ocad-modeling` `blend::pipeline`: a blend beside a torus whose seams
    /// run into its holes, on the same torus with its seams clear of them
    /// (§254).
    TorusSeamsAside = "torus-seams-aside", Construction, on;
    /// `ocad-modeling` `blend::opened`: every edge of a convex polyhedron
    /// rounded by one ball, its corners of any number of edges, from the
    /// polyhedron its centre can reach (§226).
    RoundedPolyhedron = "rounded-polyhedron", Construction, on;
    /// `ocad-modeling` `blend::onto_round`: a round whose ball reaches over
    /// the plane beside its edge to an earlier round that turns the other way,
    /// as the prism between the ball and the faces (§233).
    RoundOntoRound = "round-onto-round", Construction, on;
    /// `ocad-modeling` `blend::run_on`: a round in a concave corner that runs
    /// on past a narrow face at its edge's end into the walls beyond, as a
    /// prism joined on (§235).
    RoundIntoWalls = "round-into-walls", Construction, on;
    /// `ocad-modeling` `blend::stages`: every edge of a prism, drafted or
    /// not, with concave uprights: those rounded first, then the convex
    /// ones, then the loops round its caps (§233).
    PrismInStages = "prism-in-stages", Construction, on;
    /// `ocad-modeling` `blend::narrow_last`: a round whose chain runs on over
    /// an earlier, narrower one that its ball does not fit in: that one taken
    /// off, and made again last (§240).
    NarrowRoundLast = "narrow-round-last", Construction, on;
    /// `ocad-modeling` `blend::swallowed`: a solid blended without its
    /// voids, which are cut out again, or without the holes the blend takes
    /// off whole (§233).
    FeaturesSetAside = "features-set-aside", Construction, on;
    /// `ocad-modeling` `blend::pipeline::flips`: an edge that turns from
    /// convex to concave where its faces touch, as two edges that end there
    /// (§234).
    TurningEdge = "turning-edge", Construction, on;
    /// `ocad-modeling` `delete`: faces taken out of a solid whose other
    /// faces bound the closed solid by themselves, without cutting the solid
    /// out of it and joining the rest back on (§235).
    GapFilledWhole = "gap-filled-whole", Shortcut, on;
    /// `ocad-modeling` `offset::solid`: a cylinder shelled open at one cap
    /// or both.
    OpenCylinderShell = "open-cylinder-shell", Construction, on;
    /// `ocad-modeling` `offset::solid`: a cone frustum shelled open at a
    /// cap.
    OpenConeShell = "open-cone-shell", Construction, on;
}

/// How many fast paths are registered.
pub const COUNT: usize = PathId::ALL.len();

const _: () = assert!(COUNT <= 64, "the policy is a 64-bit set");

impl PathId {
    const fn bit(self) -> u64 {
        1 << (self as u32)
    }

    /// The registered fast path with this name.
    pub fn from_name(name: &str) -> Option<PathId> {
        PathId::ALL.iter().copied().find(|id| id.name() == name)
    }
}

impl fmt::Display for PathId {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.name())
    }
}

/// Which fast paths may run.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
pub struct Policy {
    allowed: u64,
}

impl Policy {
    /// No fast path: the general algorithm alone.
    pub const GENERAL: Policy = Policy { allowed: 0 };

    /// Every fast path.
    pub const ALL: Policy = Policy {
        allowed: if COUNT == 64 {
            u64::MAX
        } else {
            (1 << COUNT) - 1
        },
    };

    /// The registry's states: the fast paths the table starts on.
    pub const REGISTRY: Policy = {
        let mut allowed = 0;
        let mut index = 0;
        while index < COUNT {
            let id = PathId::ALL[index];
            if id.starts_on() {
                allowed |= id.bit();
            }
            index += 1;
        }
        Policy { allowed }
    };

    /// Whether the policy lets `id` run.
    pub const fn allows(self, id: PathId) -> bool {
        self.allowed & id.bit() != 0
    }

    /// The policy with `id` allowed.
    pub const fn with(self, id: PathId) -> Policy {
        Policy {
            allowed: self.allowed | id.bit(),
        }
    }

    /// The policy with `id` not allowed.
    pub const fn without(self, id: PathId) -> Policy {
        Policy {
            allowed: self.allowed & !id.bit(),
        }
    }

    /// The policy with every fast path of `tier` allowed, or none of
    /// them.
    pub fn with_tier(self, tier: Tier, allowed: bool) -> Policy {
        PathId::ALL
            .iter()
            .filter(|id| id.tier() == tier)
            .fold(self, |policy, &id| {
                if allowed {
                    policy.with(id)
                } else {
                    policy.without(id)
                }
            })
    }

    /// The allowed fast paths, in registry order.
    pub fn allowed(self) -> impl Iterator<Item = PathId> {
        PathId::ALL
            .iter()
            .copied()
            .filter(move |&id| self.allows(id))
    }

    /// Reads a policy from a spec: comma-separated words, applied in
    /// order. A first word may name a base: `registry` (the table's
    /// states, also the base when none is named), `all`, or `general`
    /// (no fast path). Then each word names a fast path or a tier
    /// (`closed-form`, `recognition`, `shortcut`, `construction`),
    /// allowed when bare or after `+`, not allowed after `-`. For
    /// example `all,-wall-v-window`, or `general,+closed-form`.
    pub fn parse(spec: &str) -> Result<Policy, String> {
        let mut policy = Policy::REGISTRY;
        for (index, word) in spec.split(',').map(str::trim).enumerate() {
            if word.is_empty() {
                continue;
            }
            if index == 0 {
                let base = match word {
                    "registry" | "default" => Some(Policy::REGISTRY),
                    "all" => Some(Policy::ALL),
                    "general" | "none" => Some(Policy::GENERAL),
                    _ => None,
                };
                if let Some(base) = base {
                    policy = base;
                    continue;
                }
            }
            let (allowed, name) = match word.as_bytes()[0] {
                b'+' => (true, &word[1..]),
                b'-' => (false, &word[1..]),
                _ => (true, word),
            };
            if let Some(tier) = Tier::ALL.iter().find(|tier| tier.name() == name) {
                policy = policy.with_tier(*tier, allowed);
            } else if let Some(id) = PathId::from_name(name) {
                policy = if allowed {
                    policy.with(id)
                } else {
                    policy.without(id)
                };
            } else {
                return Err(format!("`{name}` names no fast path or tier"));
            }
        }
        Ok(policy)
    }
}

impl fmt::Debug for Policy {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_list().entries(self.allowed()).finish()
    }
}

impl fmt::Display for Policy {
    /// The shortest spec that reads back as this policy, against the
    /// registry's states.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let (base, from) = [
            ("registry", Policy::REGISTRY),
            ("all", Policy::ALL),
            ("general", Policy::GENERAL),
        ]
        .into_iter()
        .min_by_key(|(_, base)| (base.allowed ^ self.allowed).count_ones())
        .unwrap_or(("registry", Policy::REGISTRY));
        f.write_str(base)?;
        for &id in PathId::ALL {
            match (from.allows(id), self.allows(id)) {
                (false, true) => write!(f, ",+{id}")?,
                (true, false) => write!(f, ",-{id}")?,
                _ => {}
            }
        }
        Ok(())
    }
}

/// The fast paths the older `SKIP_FAST_PATH` switched before the registry:
/// the closed forms, the recognitions and these shortcuts.
const SWITCHED_SHORTCUTS: [PathId; 6] = [
    PathId::SplineFaceCoversDomain,
    PathId::WallVWindow,
    PathId::FullTorusWire,
    PathId::SweptRingCarriers,
    PathId::SameDomainCarrier,
    PathId::PlanarSilhouette,
];

/// The process's policy: `OCAD_FAST_PATHS` when set (see
/// [`Policy::parse`]), else the registry's states. The older
/// `SKIP_FAST_PATH` still reads: `0`, `false`, `no`, `off` or `none`
/// allows every fast path; any other value skips the geometric reductions
/// it used to switch (the closed forms, the recognitions and the shortcuts
/// that answered from the carriers' shapes).
pub fn process_policy() -> Policy {
    static POLICY: OnceLock<Policy> = OnceLock::new();
    *POLICY.get_or_init(|| {
        policy_from_env(
            std::env::var("OCAD_FAST_PATHS").ok().as_deref(),
            std::env::var("SKIP_FAST_PATH").ok().as_deref(),
        )
    })
}

fn policy_from_env(spec: Option<&str>, legacy_skip: Option<&str>) -> Policy {
    if let Some(spec) = spec {
        return Policy::parse(spec).unwrap_or_else(|error| {
            eprintln!("OCAD_FAST_PATHS: {error}; the registry's states apply");
            Policy::REGISTRY
        });
    }
    match legacy_skip.map(|raw| raw.trim().to_ascii_lowercase()) {
        None => Policy::REGISTRY,
        Some(raw) if matches!(raw.as_str(), "0" | "false" | "no" | "off" | "none") => Policy::ALL,
        Some(_) => SWITCHED_SHORTCUTS.iter().fold(
            Policy::REGISTRY
                .with_tier(Tier::ClosedForm, false)
                .with_tier(Tier::Recognition, false),
            |policy, &id| policy.without(id),
        ),
    }
}

thread_local! {
    static OVERRIDE: Cell<Option<Policy>> = const { Cell::new(None) };
    static COUNTS: [Cell<Counts>; COUNT] = const { [const { Cell::new(Counts::ZERO) }; COUNT] };
}

/// The policy in force on this thread: the innermost [`with_policy`], else
/// the process's.
pub fn current() -> Policy {
    OVERRIDE.with(Cell::get).unwrap_or_else(process_policy)
}

/// Runs `f` with `policy` in force on this thread, restoring the previous
/// policy afterwards, panic or not.
pub fn with_policy<R>(policy: Policy, f: impl FnOnce() -> R) -> R {
    struct Restore(Option<Policy>);
    impl Drop for Restore {
        fn drop(&mut self) {
            OVERRIDE.with(|cell| cell.set(self.0));
        }
    }
    let _restore = Restore(OVERRIDE.with(|cell| cell.replace(Some(policy))));
    f()
}

/// Whether the policy in force lets `id` run (not counted: prefer
/// [`attempt`] or [`choose`] at a call site).
pub fn allows(id: PathId) -> bool {
    current().allows(id)
}

/// How often one fast path was asked for on this thread.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Counts {
    /// It ran and answered.
    pub taken: u64,
    /// It ran and declined: the general algorithm followed.
    pub declined: u64,
    /// It ran and failed with an error.
    pub failed: u64,
    /// The policy did not let it run: the general algorithm followed.
    pub skipped: u64,
}

impl Counts {
    const ZERO: Counts = Counts {
        taken: 0,
        declined: 0,
        failed: 0,
        skipped: 0,
    };

    /// How often it was asked for.
    pub const fn asked(self) -> u64 {
        self.taken + self.declined + self.failed + self.skipped
    }
}

#[derive(Clone, Copy)]
enum Outcome {
    Taken,
    Declined,
    Failed,
    Skipped,
}

fn count(id: PathId, outcome: Outcome) {
    COUNTS.with(|counts| {
        let cell = &counts[id as usize];
        let mut c = cell.get();
        match outcome {
            Outcome::Taken => c.taken += 1,
            Outcome::Declined => c.declined += 1,
            Outcome::Failed => c.failed += 1,
            Outcome::Skipped => c.skipped += 1,
        }
        cell.set(c);
    });
}

/// Runs the fast path `fast` when the policy lets `id` run: its answer,
/// or `None` when it declines or may not run, the general algorithm then
/// following at the call site.
#[inline]
pub fn attempt<T>(id: PathId, fast: impl FnOnce() -> Option<T>) -> Option<T> {
    if !current().allows(id) {
        count(id, Outcome::Skipped);
        return None;
    }
    let answer = fast();
    count(
        id,
        if answer.is_some() {
            Outcome::Taken
        } else {
            Outcome::Declined
        },
    );
    answer
}

/// [`attempt`] for a fast path that can fail: its error propagates.
#[inline]
pub fn attempt_result<T, E>(
    id: PathId,
    fast: impl FnOnce() -> Result<Option<T>, E>,
) -> Result<Option<T>, E> {
    if !current().allows(id) {
        count(id, Outcome::Skipped);
        return Ok(None);
    }
    let answer = fast();
    count(
        id,
        match &answer {
            Ok(Some(_)) => Outcome::Taken,
            Ok(None) => Outcome::Declined,
            Err(_) => Outcome::Failed,
        },
    );
    answer
}

/// Whether to take the fast path `id`, an alternative that always answers
/// when it runs: `true` when the policy lets it run (counted as taken).
#[inline]
pub fn choose(id: PathId) -> bool {
    let allowed = current().allows(id);
    count(
        id,
        if allowed {
            Outcome::Taken
        } else {
            Outcome::Skipped
        },
    );
    allowed
}

/// What the fast paths did on one thread: the counts of each.
#[derive(Clone, PartialEq, Eq)]
pub struct Record {
    counts: [Counts; COUNT],
}

impl Record {
    /// The counts of one fast path.
    pub fn get(&self, id: PathId) -> Counts {
        self.counts[id as usize]
    }

    /// What happened since `earlier`, a record taken before on the same
    /// thread.
    pub fn since(&self, earlier: &Record) -> Record {
        let mut counts = self.counts;
        for (c, e) in counts.iter_mut().zip(earlier.counts.iter()) {
            c.taken -= e.taken;
            c.declined -= e.declined;
            c.failed -= e.failed;
            c.skipped -= e.skipped;
        }
        Record { counts }
    }

    /// The fast paths asked for at least once, in registry order.
    pub fn asked(&self) -> impl Iterator<Item = (PathId, Counts)> + '_ {
        PathId::ALL
            .iter()
            .map(|&id| (id, self.get(id)))
            .filter(|(_, c)| c.asked() > 0)
    }

    /// The fast paths that answered at least once, in registry order.
    pub fn taken(&self) -> impl Iterator<Item = (PathId, u64)> + '_ {
        self.asked()
            .filter(|(_, c)| c.taken > 0)
            .map(|(id, c)| (id, c.taken))
    }
}

impl fmt::Debug for Record {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_map().entries(self.asked()).finish()
    }
}

impl fmt::Display for Record {
    /// One line per fast path asked for: name, tier, and the four counts.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        for (id, c) in self.asked() {
            writeln!(
                f,
                "{:<28} {:<12} taken {:>8} declined {:>8} failed {:>4} skipped {:>8}",
                id.name(),
                id.tier().name(),
                c.taken,
                c.declined,
                c.failed,
                c.skipped
            )?;
        }
        Ok(())
    }
}

/// What the fast paths did on this thread so far.
pub fn record() -> Record {
    let mut counts = [Counts::ZERO; COUNT];
    COUNTS.with(|cells| {
        for (c, cell) in counts.iter_mut().zip(cells.iter()) {
            *c = cell.get();
        }
    });
    Record { counts }
}

/// Clears this thread's counts.
pub fn reset_record() {
    COUNTS.with(|cells| {
        for cell in cells {
            cell.set(Counts::ZERO);
        }
    });
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;

    #[test]
    fn names_are_unique_and_read_back() {
        for (index, id) in PathId::ALL.iter().enumerate() {
            assert_eq!(*id as usize, index);
            assert_eq!(PathId::from_name(id.name()), Some(*id));
            assert!(
                PathId::ALL[..index]
                    .iter()
                    .all(|other| other.name() != id.name()),
                "{id} registered twice"
            );
            assert!(Tier::ALL.iter().all(|tier| tier.name() != id.name()));
        }
    }

    #[test]
    fn specs_read_bases_tiers_and_names() {
        assert_eq!(Policy::parse("").unwrap(), Policy::REGISTRY);
        assert_eq!(Policy::parse("registry").unwrap(), Policy::REGISTRY);
        assert_eq!(Policy::parse("all").unwrap(), Policy::ALL);
        assert_eq!(Policy::parse("general").unwrap(), Policy::GENERAL);
        let p = Policy::parse("general,+closed-form,-torus-uv").unwrap();
        assert!(p.allows(PathId::SurfaceDistance));
        assert!(!p.allows(PathId::TorusUv));
        assert!(!p.allows(PathId::SplineAsPlane));
        let q = Policy::parse("all, -wall-v-window").unwrap();
        assert_eq!(q, Policy::ALL.without(PathId::WallVWindow));
        assert!(Policy::parse("all,no-such-path").is_err());
        for policy in [Policy::REGISTRY, Policy::ALL, Policy::GENERAL, p, q] {
            assert_eq!(Policy::parse(&policy.to_string()).unwrap(), policy);
        }
    }

    #[test]
    fn the_older_switch_still_reads() {
        assert_eq!(policy_from_env(None, None), Policy::REGISTRY);
        let skip = policy_from_env(None, Some("1"));
        assert!(!skip.allows(PathId::SurfaceDistance) && !skip.allows(PathId::SplineAsPlane));
        assert!(!skip.allows(PathId::WallVWindow) && !skip.allows(PathId::SweptRingCarriers));
        assert!(skip.allows(PathId::OpenPrismShell) && skip.allows(PathId::DisjointTools));
        for off in ["0", "false", "OFF", "none"] {
            assert_eq!(policy_from_env(None, Some(off)), Policy::ALL);
        }
        assert_eq!(policy_from_env(Some("general"), Some("0")), Policy::GENERAL);
    }

    #[test]
    fn a_scoped_policy_counts_and_restores() {
        reset_record();
        let outer = current();
        let taken = with_policy(Policy::ALL, || {
            attempt(PathId::TorusUv, || Some(1)).unwrap_or(0)
                + attempt(PathId::TorusUv, || None::<i32>).unwrap_or(10)
                + i32::from(choose(PathId::SplineEdgesMeet))
        });
        assert_eq!(taken, 12);
        let skipped = with_policy(Policy::GENERAL, || {
            attempt(PathId::TorusUv, || Some(1)).is_none() && !choose(PathId::SplineEdgesMeet)
        });
        assert!(skipped);
        let failed: Result<Option<()>, ()> = with_policy(Policy::ALL, || {
            attempt_result(PathId::SurfaceDistance, || Err(()))
        });
        assert!(failed.is_err());
        assert_eq!(current(), outer);
        let r = record();
        assert_eq!(
            r.get(PathId::TorusUv),
            Counts {
                taken: 1,
                declined: 1,
                failed: 0,
                skipped: 1
            }
        );
        assert_eq!(r.get(PathId::SplineEdgesMeet).taken, 1);
        assert_eq!(r.get(PathId::SplineEdgesMeet).skipped, 1);
        assert_eq!(r.get(PathId::SurfaceDistance).failed, 1);
        assert_eq!(
            r.taken().collect::<Vec<_>>(),
            vec![(PathId::TorusUv, 1), (PathId::SplineEdgesMeet, 1)]
        );
        let later = record();
        assert_eq!(later.since(&r).asked().count(), 0);
    }

    #[test]
    fn a_panic_inside_restores_the_policy() {
        let outer = current();
        let result = std::panic::catch_unwind(|| {
            with_policy(Policy::GENERAL, || panic!("inside"));
        });
        assert!(result.is_err());
        assert_eq!(current(), outer);
    }
}
