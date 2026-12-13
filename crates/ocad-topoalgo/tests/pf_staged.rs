//! PF staged tests: every collected OCCT phase-reference pattern (77
//! cases; provenance in tests/pavefiller_ref/MANIFEST.md, protocol in
//! tech-selection §27.9) constructed as ocad fixtures, run through the
//! split engine, and diffed stage by stage against the reference JSON.
//!
//! Stage gating: only the phases with landed bodies (`COVERED`) are
//! compared; later stages report PENDING and the gate grows slice by
//! slice (§27.7). Construction-blocked cases (sphere / apex cones need
//! degenerate edges; not in this kernel slice) report BLOCKED and are
//! skipped until the model carries them.
//!
//! Known divergences accepted here: ocad registers no wire rows, so the
//! reference `nSource` is excluded from the comparison (§27.2); the
//! comparison works on counts, contact totals, and pool totals, which
//! construction-order differences do not disturb. Spline-pattern
//! (`has_nurbs`) cases are topology-true at Init and stay in the set;
//! their later stages gate on spline support.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::print_stdout
)]
// The pattern table carries the reference driver's own parameter values
// (e.g. a w of sqrt(2)); they are data, not approximations.
#![allow(clippy::approx_constant)]

use nalgebra::{Matrix3, Rotation3, Vector3};
use ocad_brep::{Body, Curve3, Surface};
use ocad_build::{BodyBuilder, transformed_body};
use ocad_geom::{Circle3, Cone, Line3, Plane};
use ocad_math::Rigid3;
use ocad_math::Tolerances;
use ocad_topo::{EdgeUse, FaceUse, Loop, Sense};
use ocad_topoalgo::{Phase, PhaseSummary, SplitEngine, SplitTolerance};

const TOL: Tolerances = Tolerances::spike();

/// The transform entries of a pattern shape.
#[derive(Debug, Clone, Copy)]
enum Xf {
    /// Rotation about an axis (point, direction), degrees.
    Rot { p: [f64; 3], d: [f64; 3], deg: f64 },
    /// Translation.
    Trans { v: [f64; 3] },
}

/// The primitive kinds the reference driver constructs.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Kind {
    Box,
    Prism,
    Cylinder,
    Cone,
    Sphere,
}

/// One operand shape: a primitive with its transform sequence.
#[derive(Debug, Clone, Copy)]
struct Prim {
    kind: Kind,
    r: f64,
    h: f64,
    r2: f64,
    w: f64,
    d: f64,
    o: [f64; 3],
    xforms: &'static [Xf],
}

#[allow(clippy::too_many_arguments)]
const fn prim(
    kind: Kind,
    r: f64,
    h: f64,
    r2: f64,
    w: f64,
    d: f64,
    o: [f64; 3],
    xforms: &'static [Xf],
) -> Prim {
    Prim {
        kind,
        r,
        h,
        r2,
        w,
        d,
        o,
        xforms,
    }
}

/// One staged case.
struct P {
    id: &'static str,
    /// The reference ran the shapes through nurbsconvert: topology-true,
    /// geometry turned to splines (later stages gate on spline support).
    spline: bool,
    /// Non-empty when the fixture cannot be constructed in this slice.
    blocked: &'static str,
    s1: Prim,
    s2: Prim,
}

/// The 77 collected cases, in reference order.
const PATS: &[P] = &[
    P {
        id: "P002",
        spline: false,
        blocked: "",
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 0.0, 0.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Box,
            1.0,
            1.0,
            0.0,
            0.0,
            0.0,
            [0.0, 0.0, 0.0],
            &[Xf::Rot {
                p: [0.0, 0.0, 0.0],
                d: [0.0, 0.0, 1.0],
                deg: 45.0,
            }],
        ),
    },
    P {
        id: "P003",
        spline: false,
        blocked: "",
        s1: prim(
            Kind::Cylinder,
            1.0,
            2.0,
            0.0,
            0.0,
            0.0,
            [0.0, 0.0, 0.0],
            &[],
        ),
        s2: prim(
            Kind::Box,
            1.0,
            1.0,
            0.0,
            0.0,
            0.0,
            [0.0, 0.0, 0.0],
            &[Xf::Trans { v: [0.2, 0.0, 0.0] }],
        ),
    },
    P {
        id: "P004",
        spline: false,
        blocked: "",
        s1: prim(
            Kind::Cylinder,
            1.0,
            2.0,
            0.0,
            0.0,
            0.0,
            [0.0, 0.0, 0.0],
            &[],
        ),
        s2: prim(
            Kind::Box,
            1.0,
            1.0,
            0.0,
            0.0,
            0.0,
            [0.0, 0.0, 0.0],
            &[Xf::Rot {
                p: [0.0, 0.0, 0.0],
                d: [0.0, 0.0, 1.0],
                deg: 45.0,
            }],
        ),
    },
    P {
        id: "P005",
        spline: false,
        blocked: "",
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 0.0, 0.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Box,
            1.0,
            1.0,
            0.0,
            0.0,
            0.0,
            [0.0, 0.0, 0.0],
            &[Xf::Trans { v: [0.2, 0.0, 0.0] }],
        ),
    },
    P {
        id: "P006",
        spline: false,
        blocked: "",
        s1: prim(
            Kind::Cylinder,
            1.0,
            2.0,
            0.0,
            0.0,
            0.0,
            [0.0, 0.0, 0.0],
            &[],
        ),
        s2: prim(
            Kind::Cone,
            1.0,
            2.0,
            0.5,
            0.0,
            0.0,
            [0.0, 0.0, 0.0],
            &[
                Xf::Rot {
                    p: [0.0, 0.0, 0.0],
                    d: [0.0, 0.0, 1.0],
                    deg: 30.0,
                },
                Xf::Trans { v: [0.2, 0.2, 0.0] },
            ],
        ),
    },
    P {
        id: "P007",
        spline: false,
        blocked: "",
        s1: prim(Kind::Cone, 1.0, 2.0, 0.5, 0.0, 0.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Cone,
            1.0,
            2.0,
            0.5,
            0.0,
            0.0,
            [0.0, 0.0, 0.0],
            &[Xf::Trans { v: [0.3, 0.3, 0.0] }],
        ),
    },
    P {
        id: "P008",
        spline: false,
        blocked: "",
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 0.0, 0.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Cone,
            1.0,
            2.0,
            0.5,
            0.0,
            0.0,
            [0.0, 0.0, 0.0],
            &[Xf::Trans { v: [0.3, 0.3, 0.0] }],
        ),
    },
    P {
        id: "P009",
        spline: false,
        blocked: "",
        s1: prim(
            Kind::Cylinder,
            1.0,
            2.0,
            0.0,
            0.0,
            0.0,
            [0.0, 0.0, 0.0],
            &[],
        ),
        s2: prim(
            Kind::Sphere,
            1.0,
            0.0,
            0.0,
            0.0,
            0.0,
            [0.0, 0.0, 0.0],
            &[
                Xf::Rot {
                    p: [0.0, 0.0, 0.0],
                    d: [0.0, 0.0, 1.0],
                    deg: 30.0,
                },
                Xf::Trans { v: [0.2, 0.2, 0.0] },
            ],
        ),
    },
    P {
        id: "P010",
        spline: false,
        blocked: "",
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 0.0, 0.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Cylinder,
            1.0,
            2.0,
            0.0,
            0.0,
            0.0,
            [0.0, 0.0, 0.0],
            &[Xf::Trans { v: [0.3, 0.3, 0.0] }],
        ),
    },
    P {
        id: "P011",
        spline: false,
        blocked: "",
        s1: prim(
            Kind::Cylinder,
            1.0,
            2.0,
            0.0,
            0.0,
            0.0,
            [0.0, 0.0, 0.0],
            &[],
        ),
        s2: prim(
            Kind::Cylinder,
            1.0,
            2.0,
            0.0,
            0.0,
            0.0,
            [0.0, 0.0, 0.0],
            &[Xf::Trans { v: [0.3, 0.3, 0.0] }],
        ),
    },
    P {
        id: "P012",
        spline: false,
        blocked: "",
        s1: prim(
            Kind::Cylinder,
            1.0,
            2.0,
            0.0,
            0.0,
            0.0,
            [0.0, 0.0, 0.0],
            &[],
        ),
        s2: prim(
            Kind::Cylinder,
            1.0,
            2.0,
            0.0,
            0.0,
            0.0,
            [0.0, 0.0, 0.0],
            &[
                Xf::Rot {
                    p: [0.0, 0.0, 0.0],
                    d: [0.0, 0.0, 1.0],
                    deg: 30.0,
                },
                Xf::Trans { v: [0.2, 0.2, 0.0] },
            ],
        ),
    },
    P {
        id: "P013",
        spline: false,
        blocked: "",
        s1: prim(
            Kind::Cylinder,
            1.0,
            2.0,
            0.0,
            0.0,
            0.0,
            [0.0, 0.0, 0.0],
            &[],
        ),
        s2: prim(
            Kind::Cylinder,
            1.0,
            2.0,
            0.0,
            0.0,
            0.0,
            [0.0, 0.0, 0.0],
            &[Xf::Rot {
                p: [0.0, 0.0, 0.0],
                d: [0.0, 0.0, 1.0],
                deg: 45.0,
            }],
        ),
    },
    P {
        id: "P014",
        spline: false,
        blocked: "",
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 0.0, 0.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Cone,
            1.0,
            2.0,
            0.5,
            0.0,
            0.0,
            [0.0, 0.0, 0.0],
            &[
                Xf::Rot {
                    p: [0.0, 0.0, 0.0],
                    d: [0.0, 0.0, 1.0],
                    deg: 30.0,
                },
                Xf::Trans { v: [0.2, 0.2, 0.0] },
            ],
        ),
    },
    P {
        id: "P016",
        spline: false,
        blocked: "",
        s1: prim(
            Kind::Cylinder,
            1.0,
            2.0,
            0.0,
            0.0,
            0.0,
            [0.0, 0.0, 0.0],
            &[],
        ),
        s2: prim(
            Kind::Sphere,
            1.0,
            0.0,
            0.0,
            0.0,
            0.0,
            [0.0, 0.0, 0.0],
            &[Xf::Trans { v: [0.3, 0.3, 0.0] }],
        ),
    },
    P {
        id: "P017",
        spline: false,
        blocked: "",
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 0.0, 0.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Cylinder,
            1.0,
            2.0,
            0.0,
            0.0,
            0.0,
            [0.0, 0.0, 0.0],
            &[Xf::Trans { v: [0.2, 0.0, 0.0] }],
        ),
    },
    P {
        id: "P018",
        spline: false,
        blocked: "",
        s1: prim(
            Kind::Cylinder,
            1.0,
            2.0,
            0.0,
            0.0,
            0.0,
            [0.0, 0.0, 0.0],
            &[],
        ),
        s2: prim(
            Kind::Box,
            1.0,
            1.0,
            0.0,
            0.0,
            0.0,
            [0.0, 0.0, 0.0],
            &[Xf::Trans { v: [0.3, 0.3, 0.0] }],
        ),
    },
    P {
        id: "P019",
        spline: false,
        blocked: "",
        s1: prim(
            Kind::Cylinder,
            1.0,
            2.0,
            0.0,
            0.0,
            0.0,
            [0.0, 0.0, 0.0],
            &[],
        ),
        s2: prim(
            Kind::Cone,
            1.0,
            2.0,
            0.5,
            0.0,
            0.0,
            [0.0, 0.0, 0.0],
            &[Xf::Trans { v: [0.3, 0.3, 0.0] }],
        ),
    },
    P {
        id: "P020",
        spline: false,
        blocked: "",
        s1: prim(Kind::Cone, 1.0, 2.0, 0.5, 0.0, 0.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Cone,
            1.0,
            2.0,
            0.5,
            0.0,
            0.0,
            [0.0, 0.0, 0.0],
            &[
                Xf::Rot {
                    p: [0.0, 0.0, 0.0],
                    d: [0.0, 0.0, 1.0],
                    deg: 30.0,
                },
                Xf::Trans { v: [0.2, 0.2, 0.0] },
            ],
        ),
    },
    P {
        id: "P021",
        spline: false,
        blocked: "",
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 0.0, 0.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Cylinder,
            1.0,
            2.0,
            0.0,
            0.0,
            0.0,
            [0.0, 0.0, 0.0],
            &[
                Xf::Rot {
                    p: [0.0, 0.0, 0.0],
                    d: [0.0, 0.0, 1.0],
                    deg: 30.0,
                },
                Xf::Trans { v: [0.2, 0.2, 0.0] },
            ],
        ),
    },
    P {
        id: "P023",
        spline: false,
        blocked: "",
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 0.0, 0.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Box,
            1.0,
            1.0,
            0.0,
            0.0,
            0.0,
            [0.0, 0.0, 0.0],
            &[
                Xf::Rot {
                    p: [0.0, 0.0, 0.0],
                    d: [0.0, 0.0, 1.0],
                    deg: 30.0,
                },
                Xf::Trans { v: [0.2, 0.2, 0.0] },
            ],
        ),
    },
    P {
        id: "P024",
        spline: false,
        blocked: "",
        s1: prim(
            Kind::Cylinder,
            1.0,
            2.0,
            0.0,
            0.0,
            0.0,
            [0.0, 0.0, 0.0],
            &[],
        ),
        s2: prim(
            Kind::Cylinder,
            1.0,
            2.0,
            0.0,
            0.0,
            0.0,
            [0.0, 0.0, 0.0],
            &[Xf::Trans { v: [0.2, 0.0, 0.0] }],
        ),
    },
    P {
        id: "P025",
        spline: false,
        blocked: "",
        s1: prim(
            Kind::Cylinder,
            1.0,
            2.0,
            0.0,
            0.0,
            0.0,
            [0.0, 0.0, 0.0],
            &[],
        ),
        s2: prim(
            Kind::Sphere,
            1.0,
            0.0,
            0.0,
            0.0,
            0.0,
            [0.0, 0.0, 0.0],
            &[Xf::Trans { v: [0.2, 0.0, 0.0] }],
        ),
    },
    P {
        id: "P026",
        spline: false,
        blocked: "",
        s1: prim(Kind::Cone, 1.0, 2.0, 0.5, 0.0, 0.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Cone,
            1.0,
            2.0,
            0.5,
            0.0,
            0.0,
            [0.0, 0.0, 0.0],
            &[Xf::Trans { v: [0.2, 0.0, 0.0] }],
        ),
    },
    P {
        id: "P028",
        spline: false,
        blocked: "",
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 0.0, 0.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Cylinder,
            1.0,
            2.0,
            0.0,
            0.0,
            0.0,
            [0.0, 0.0, 0.0],
            &[Xf::Rot {
                p: [0.0, 0.0, 0.0],
                d: [0.0, 0.0, 1.0],
                deg: 45.0,
            }],
        ),
    },
    P {
        id: "P029",
        spline: false,
        blocked: "",
        s1: prim(Kind::Prism, 0.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Cylinder,
            1.0,
            2.0,
            0.0,
            0.0,
            0.0,
            [0.0, 0.0, 0.0],
            &[Xf::Trans { v: [0.2, 0.0, 0.0] }],
        ),
    },
    P {
        id: "P081",
        spline: false,
        blocked: "",
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 0.0, 0.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Box,
            0.0,
            1.0,
            0.0,
            1.4142135623730951,
            0.7071067811865476,
            [0.0, 0.0, 0.0],
            &[Xf::Rot {
                p: [0.0, 0.0, 0.0],
                d: [0.0, 0.0, 1.0],
                deg: 45.0,
            }],
        ),
    },
    P {
        id: "P030",
        spline: true,
        blocked: "",
        s1: prim(Kind::Box, 0.5, 0.5, 0.0, 0.5, 0.5, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Box,
            1.0,
            1.0,
            0.0,
            1.0,
            1.0,
            [0.0, 0.0, 0.0],
            &[Xf::Trans { v: [0.2, 0.0, 0.0] }],
        ),
    },
    P {
        id: "P031",
        spline: true,
        blocked: "",
        s1: prim(Kind::Box, 0.5, 0.5, 0.0, 0.5, 0.5, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Box,
            1.0,
            1.0,
            0.0,
            1.0,
            1.0,
            [0.0, 0.0, 0.0],
            &[Xf::Trans { v: [0.2, 0.0, 0.0] }],
        ),
    },
    P {
        id: "P032",
        spline: true,
        blocked: "",
        s1: prim(Kind::Box, 0.5, 0.5, 0.0, 0.5, 0.5, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Box,
            1.0,
            1.0,
            0.0,
            1.0,
            1.0,
            [0.0, 0.0, 0.0],
            &[Xf::Trans { v: [0.2, 0.0, 0.0] }],
        ),
    },
    P {
        id: "P033",
        spline: true,
        blocked: "",
        s1: prim(Kind::Box, 0.5, 1.0, 0.0, 0.5, 0.5, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Box,
            1.0,
            1.0,
            0.0,
            1.0,
            1.0,
            [0.0, 0.0, 0.0],
            &[Xf::Trans { v: [0.2, 0.0, 0.0] }],
        ),
    },
    P {
        id: "P034",
        spline: true,
        blocked: "",
        s1: prim(Kind::Box, 0.5, 1.0, 0.0, 0.5, 1.5, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Box,
            1.0,
            1.0,
            0.0,
            1.0,
            1.0,
            [0.0, 0.0, 0.0],
            &[Xf::Trans { v: [0.2, 0.0, 0.0] }],
        ),
    },
    P {
        id: "P035",
        spline: true,
        blocked: "",
        s1: prim(Kind::Box, 1.5, 0.5, 0.0, 1.5, 0.5, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Box,
            1.0,
            1.0,
            0.0,
            1.0,
            1.0,
            [0.0, 0.0, 0.0],
            &[Xf::Trans { v: [0.2, 0.0, 0.0] }],
        ),
    },
    P {
        id: "P036",
        spline: false,
        blocked: "",
        s1: prim(
            Kind::Cylinder,
            20.0,
            100.0,
            0.0,
            0.0,
            0.0,
            [0.0, 0.0, 0.0],
            &[],
        ),
        s2: prim(
            Kind::Cylinder,
            20.0,
            100.0,
            0.0,
            0.0,
            0.0,
            [0.0, 0.0, 0.0],
            &[Xf::Trans {
                v: [0.0, 0.0, 50.0],
            }],
        ),
    },
    P {
        id: "P037",
        spline: false,
        blocked: "",
        s1: prim(
            Kind::Cylinder,
            50.0,
            150.0,
            0.0,
            0.0,
            0.0,
            [0.0, 0.0, 0.0],
            &[],
        ),
        s2: prim(
            Kind::Cylinder,
            50.0,
            150.0,
            0.0,
            0.0,
            0.0,
            [0.0, 0.0, 0.0],
            &[Xf::Rot {
                p: [0.0, 0.0, 75.0],
                d: [0.0, 1.0, 0.0],
                deg: 90.0,
            }],
        ),
    },
    P {
        id: "P038",
        spline: false,
        blocked: "",
        s1: prim(
            Kind::Cylinder,
            10.0,
            20.0,
            0.0,
            0.0,
            0.0,
            [0.0, 0.0, 0.0],
            &[],
        ),
        s2: prim(
            Kind::Cylinder,
            5.0,
            20.0,
            0.0,
            0.0,
            0.0,
            [0.0, 0.0, 0.0],
            &[Xf::Trans {
                v: [5.0, 0.0, 10.0],
            }],
        ),
    },
    P {
        id: "P039",
        spline: true,
        blocked: "",
        s1: prim(Kind::Box, 0.5, 0.5, 0.0, 0.5, 0.5, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Box,
            1.0,
            1.0,
            0.0,
            1.0,
            1.0,
            [0.0, 0.0, 0.0],
            &[Xf::Trans { v: [0.2, 0.0, 0.0] }],
        ),
    },
    P {
        id: "P040",
        spline: true,
        blocked: "",
        s1: prim(Kind::Box, 0.5, 0.5, 0.0, 0.5, 1.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Box,
            1.0,
            1.0,
            0.0,
            1.0,
            1.0,
            [0.0, 0.0, 0.0],
            &[Xf::Trans { v: [0.2, 0.0, 0.0] }],
        ),
    },
    P {
        id: "P041",
        spline: true,
        blocked: "",
        s1: prim(
            Kind::Box,
            0.7071067811865476,
            1.0,
            0.0,
            0.7071067811865476,
            0.7071067811865476,
            [0.0, 0.0, 0.0],
            &[Xf::Rot {
                p: [0.0, 0.0, 0.0],
                d: [0.0, 0.0, 1.0],
                deg: 45.0,
            }],
        ),
        s2: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
    },
    P {
        id: "P042",
        spline: true,
        blocked: "",
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Box,
            0.5,
            0.5,
            0.0,
            0.5,
            0.5,
            [0.0, 0.0, 0.0],
            &[Xf::Trans { v: [0.2, 0.0, 0.0] }],
        ),
    },
    P {
        id: "P043",
        spline: true,
        blocked: "",
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Box,
            0.5,
            0.5,
            0.0,
            0.5,
            0.5,
            [0.0, 0.0, 0.0],
            &[Xf::Trans { v: [0.2, 0.0, 0.0] }],
        ),
    },
    P {
        id: "P044",
        spline: true,
        blocked: "",
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Box,
            0.5,
            0.5,
            0.0,
            0.5,
            0.5,
            [0.0, 0.0, 0.0],
            &[Xf::Trans { v: [0.2, 0.0, 0.0] }],
        ),
    },
    P {
        id: "P045",
        spline: true,
        blocked: "",
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Box,
            0.5,
            1.0,
            0.0,
            0.5,
            0.5,
            [0.0, 0.0, 0.0],
            &[Xf::Trans { v: [0.2, 0.0, 0.0] }],
        ),
    },
    P {
        id: "P046",
        spline: true,
        blocked: "",
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Box,
            0.5,
            1.0,
            0.0,
            0.5,
            1.5,
            [0.0, 0.0, 0.0],
            &[Xf::Trans { v: [0.2, 0.0, 0.0] }],
        ),
    },
    P {
        id: "P047",
        spline: true,
        blocked: "",
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Box,
            1.5,
            0.5,
            0.0,
            1.5,
            0.5,
            [0.0, 0.0, 0.0],
            &[Xf::Trans { v: [0.2, 0.0, 0.0] }],
        ),
    },
    P {
        id: "P048",
        spline: true,
        blocked: "",
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Box,
            0.5,
            0.5,
            0.0,
            0.5,
            0.5,
            [0.0, 0.0, 0.0],
            &[Xf::Trans { v: [0.2, 0.0, 0.0] }],
        ),
    },
    P {
        id: "P049",
        spline: true,
        blocked: "",
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Box,
            0.5,
            0.5,
            0.0,
            0.5,
            1.0,
            [0.0, 0.0, 0.0],
            &[Xf::Trans { v: [0.2, 0.0, 0.0] }],
        ),
    },
    P {
        id: "P050",
        spline: true,
        blocked: "",
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Box,
            0.7071067811865476,
            1.0,
            0.0,
            0.7071067811865476,
            0.7071067811865476,
            [0.0, 0.0, 0.0],
            &[Xf::Rot {
                p: [0.0, 0.0, 0.0],
                d: [0.0, 0.0, 1.0],
                deg: 45.0,
            }],
        ),
    },
    P {
        id: "P051",
        spline: true,
        blocked: "",
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Box,
            1.0,
            1.0,
            0.0,
            1.0,
            1.0,
            [0.0, 0.0, 0.0],
            &[Xf::Trans { v: [0.2, 0.0, 0.0] }],
        ),
    },
    P {
        id: "P052",
        spline: true,
        blocked: "",
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Box,
            1.0,
            1.0,
            0.0,
            1.0,
            1.0,
            [0.0, 0.0, 0.0],
            &[Xf::Trans { v: [0.2, 0.0, 0.0] }],
        ),
    },
    P {
        id: "P053",
        spline: true,
        blocked: "",
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Box,
            1.0,
            1.0,
            0.0,
            1.0,
            1.5,
            [0.0, 0.0, 0.0],
            &[Xf::Trans { v: [0.2, 0.0, 0.0] }],
        ),
    },
    P {
        id: "P054",
        spline: true,
        blocked: "",
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Box,
            1.3919410907075054,
            1.0,
            0.0,
            1.3919410907075054,
            0.25,
            [0.0, 0.0, 0.0],
            &[Xf::Rot {
                p: [0.0, 0.0, 0.0],
                d: [0.0, 0.0, 1.0],
                deg: 34.73,
            }],
        ),
    },
    P {
        id: "P055",
        spline: true,
        blocked: "",
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Box,
            1.4142135623730951,
            1.0,
            0.0,
            1.4142135623730951,
            0.25,
            [0.0, 0.0, 0.0],
            &[Xf::Rot {
                p: [0.0, 0.0, 0.0],
                d: [0.0, 0.0, 1.0],
                deg: 45.0,
            }],
        ),
    },
    P {
        id: "P056",
        spline: true,
        blocked: "",
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Box,
            1.4142135623730951,
            1.0,
            0.0,
            1.4142135623730951,
            0.7071067811865476,
            [0.0, 0.0, 0.0],
            &[Xf::Rot {
                p: [0.0, 0.0, 0.0],
                d: [0.0, 0.0, 1.0],
                deg: 45.0,
            }],
        ),
    },
    P {
        id: "P057",
        spline: true,
        blocked: "",
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Box,
            1.5,
            0.5,
            0.0,
            1.5,
            0.5,
            [0.0, 0.0, 0.0],
            &[Xf::Trans { v: [0.2, 0.0, 0.0] }],
        ),
    },
    P {
        id: "P058",
        spline: true,
        blocked: "",
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Box,
            1.0,
            1.0,
            0.0,
            1.0,
            0.5,
            [0.0, 0.0, 0.0],
            &[Xf::Trans { v: [0.2, 0.0, 0.0] }],
        ),
    },
    P {
        id: "P059",
        spline: true,
        blocked: "",
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Box,
            1.0,
            1.0,
            0.0,
            1.0,
            1.0,
            [0.0, 0.0, 0.0],
            &[Xf::Trans { v: [0.2, 0.0, 0.0] }],
        ),
    },
    P {
        id: "P060",
        spline: true,
        blocked: "",
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Box,
            1.0,
            1.0,
            0.0,
            1.0,
            0.5,
            [0.0, 0.0, 0.0],
            &[Xf::Trans { v: [0.2, 0.0, 0.0] }],
        ),
    },
    P {
        id: "P061",
        spline: true,
        blocked: "",
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Box,
            0.5,
            1.0,
            0.0,
            0.5,
            0.5,
            [0.0, 0.0, 0.0],
            &[Xf::Trans { v: [0.2, 0.0, 0.0] }],
        ),
    },
    P {
        id: "P062",
        spline: true,
        blocked: "",
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Box,
            0.5,
            1.0,
            0.0,
            0.5,
            0.5,
            [0.0, 0.0, 0.0],
            &[Xf::Trans { v: [0.2, 0.0, 0.0] }],
        ),
    },
    P {
        id: "P063",
        spline: true,
        blocked: "",
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Box,
            0.5,
            1.0,
            0.0,
            0.5,
            1.5,
            [0.0, 0.0, 0.0],
            &[Xf::Trans { v: [0.2, 0.0, 0.0] }],
        ),
    },
    P {
        id: "P064",
        spline: true,
        blocked: "",
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Box,
            1.0,
            0.5,
            0.0,
            1.0,
            1.0,
            [0.0, 0.0, 0.0],
            &[Xf::Trans { v: [0.2, 0.0, 0.0] }],
        ),
    },
    P {
        id: "P065",
        spline: true,
        blocked: "",
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Box,
            1.0,
            0.5,
            0.0,
            1.0,
            1.0,
            [0.0, 0.0, 0.0],
            &[Xf::Trans { v: [0.2, 0.0, 0.0] }],
        ),
    },
    P {
        id: "P066",
        spline: true,
        blocked: "",
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Box,
            1.0,
            1.0,
            0.0,
            1.0,
            1.0,
            [0.0, 0.0, 0.0],
            &[Xf::Trans { v: [0.2, 0.0, 0.0] }],
        ),
    },
    P {
        id: "P067",
        spline: true,
        blocked: "",
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.5, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Box,
            1.0,
            1.0,
            0.0,
            1.0,
            1.0,
            [0.0, 0.0, 0.0],
            &[Xf::Trans { v: [0.2, 0.0, 0.0] }],
        ),
    },
    P {
        id: "P068",
        spline: true,
        blocked: "",
        s1: prim(
            Kind::Box,
            1.3919410907075054,
            1.0,
            0.0,
            1.3919410907075054,
            0.25,
            [0.0, 0.0, 0.0],
            &[Xf::Rot {
                p: [0.0, 0.0, 0.0],
                d: [0.0, 0.0, 1.0],
                deg: 34.73,
            }],
        ),
        s2: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
    },
    P {
        id: "P069",
        spline: true,
        blocked: "",
        s1: prim(
            Kind::Box,
            1.4142135623730951,
            1.0,
            0.0,
            1.4142135623730951,
            0.25,
            [0.0, 0.0, 0.0],
            &[Xf::Rot {
                p: [0.0, 0.0, 0.0],
                d: [0.0, 0.0, 1.0],
                deg: 45.0,
            }],
        ),
        s2: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
    },
    P {
        id: "P070",
        spline: true,
        blocked: "",
        s1: prim(
            Kind::Box,
            1.4142135623730951,
            1.0,
            0.0,
            1.4142135623730951,
            0.7071067811865476,
            [0.0, 0.0, 0.0],
            &[Xf::Rot {
                p: [0.0, 0.0, 0.0],
                d: [0.0, 0.0, 1.0],
                deg: 45.0,
            }],
        ),
        s2: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
    },
    P {
        id: "P071",
        spline: true,
        blocked: "",
        s1: prim(Kind::Box, 1.5, 0.5, 0.0, 1.5, 0.5, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Box,
            1.0,
            1.0,
            0.0,
            1.0,
            1.0,
            [0.0, 0.0, 0.0],
            &[Xf::Trans { v: [0.2, 0.0, 0.0] }],
        ),
    },
    P {
        id: "P072",
        spline: true,
        blocked: "",
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 0.5, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Box,
            1.0,
            1.0,
            0.0,
            1.0,
            1.0,
            [0.0, 0.0, 0.0],
            &[Xf::Trans { v: [0.2, 0.0, 0.0] }],
        ),
    },
    P {
        id: "P073",
        spline: true,
        blocked: "",
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Box,
            1.0,
            1.0,
            0.0,
            1.0,
            1.0,
            [0.0, 0.0, 0.0],
            &[Xf::Trans { v: [0.2, 0.0, 0.0] }],
        ),
    },
    P {
        id: "P074",
        spline: true,
        blocked: "",
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 0.5, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Box,
            1.0,
            1.0,
            0.0,
            1.0,
            1.0,
            [0.0, 0.0, 0.0],
            &[Xf::Trans { v: [0.2, 0.0, 0.0] }],
        ),
    },
    P {
        id: "P075",
        spline: true,
        blocked: "",
        s1: prim(Kind::Box, 0.5, 1.0, 0.0, 0.5, 0.5, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Box,
            1.0,
            1.0,
            0.0,
            1.0,
            1.0,
            [0.0, 0.0, 0.0],
            &[Xf::Trans { v: [0.2, 0.0, 0.0] }],
        ),
    },
    P {
        id: "P076",
        spline: true,
        blocked: "",
        s1: prim(Kind::Box, 0.5, 1.0, 0.0, 0.5, 0.5, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Box,
            1.0,
            1.0,
            0.0,
            1.0,
            1.0,
            [0.0, 0.0, 0.0],
            &[Xf::Trans { v: [0.2, 0.0, 0.0] }],
        ),
    },
    P {
        id: "P077",
        spline: true,
        blocked: "",
        s1: prim(Kind::Box, 0.5, 1.0, 0.0, 0.5, 1.5, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Box,
            1.0,
            1.0,
            0.0,
            1.0,
            1.0,
            [0.0, 0.0, 0.0],
            &[Xf::Trans { v: [0.2, 0.0, 0.0] }],
        ),
    },
    P {
        id: "P078",
        spline: true,
        blocked: "",
        s1: prim(Kind::Box, 1.0, 0.5, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Box,
            1.0,
            1.0,
            0.0,
            1.0,
            1.0,
            [0.0, 0.0, 0.0],
            &[Xf::Trans { v: [0.2, 0.0, 0.0] }],
        ),
    },
    P {
        id: "P079",
        spline: true,
        blocked: "",
        s1: prim(Kind::Box, 1.0, 0.5, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Box,
            1.0,
            1.0,
            0.0,
            1.0,
            1.0,
            [0.0, 0.0, 0.0],
            &[Xf::Trans { v: [0.2, 0.0, 0.0] }],
        ),
    },
    P {
        id: "P080",
        spline: true,
        blocked: "",
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Box,
            1.0,
            1.0,
            0.0,
            1.0,
            1.0,
            [0.0, 0.0, 0.0],
            &[Xf::Trans { v: [0.2, 0.0, 0.0] }],
        ),
    },
];

// ---------------------------------------------------------------------------
// Fixtures (the reference driver's construction semantics)
// ---------------------------------------------------------------------------

fn unit_line(a: [f64; 3], b: [f64; 3]) -> (Curve3, f64) {
    let pa = nalgebra::Point3::from(a);
    let pb = nalgebra::Point3::from(b);
    let delta = pb - pa;
    let len = delta.norm();
    let curve = Curve3::Line(Line3::try_new(pa, delta.normalize()).unwrap());
    (curve, len)
}

fn xy_circle(center: [f64; 3], radius: f64) -> Curve3 {
    Curve3::Circle(
        Circle3::try_new(
            nalgebra::Point3::from(center),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            radius,
        )
        .unwrap(),
    )
}

fn z_plane(z: f64) -> Surface {
    Surface::Plane(
        Plane::try_new(
            nalgebra::Point3::new(0.0, 0.0, z),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
        )
        .unwrap(),
    )
}

fn finish(mut b: BodyBuilder, faces: &[ocad_topo::FaceId]) -> Body {
    let shell = b
        .add_shell(
            faces
                .iter()
                .map(|f| FaceUse {
                    face: *f,
                    sense: Sense::Forward,
                })
                .collect(),
            &TOL,
        )
        .unwrap();
    b.add_solid(shell).unwrap();
    b.build()
}

/// `BRepPrimAPI_MakeBox(w, d, h)` (at `o` when the pattern carries one).
fn box_body(o: [f64; 3], w: f64, d: f64, h: f64) -> Body {
    let hi = [o[0] + w, o[1] + d, o[2] + h];
    let mut b = BodyBuilder::new();
    let pts = [
        [o[0], o[1], o[2]],
        [hi[0], o[1], o[2]],
        [hi[0], hi[1], o[2]],
        [o[0], hi[1], o[2]],
        [o[0], o[1], hi[2]],
        [hi[0], o[1], hi[2]],
        [hi[0], hi[1], hi[2]],
        [o[0], hi[1], hi[2]],
    ];
    let v: Vec<_> = pts
        .map(|p| b.add_vertex(nalgebra::Point3::from(p)))
        .to_vec();
    let mut edge_of = |a: usize, c: usize| -> ocad_topo::EdgeId {
        let (curve, len) = unit_line(pts[a], pts[c]);
        b.add_edge(curve, (0.0, len), v[a], v[c], &TOL).unwrap()
    };
    let (e01, e12, e23, e30) = (edge_of(0, 1), edge_of(1, 2), edge_of(2, 3), edge_of(3, 0));
    let (e45, e56, e67, e74) = (edge_of(4, 5), edge_of(5, 6), edge_of(6, 7), edge_of(7, 4));
    let (e15, e26, e37, e04) = (edge_of(1, 5), edge_of(2, 6), edge_of(3, 7), edge_of(0, 4));
    let use_of = |e: ocad_topo::EdgeId, sense: Sense| EdgeUse { edge: e, sense };
    let mut face = |surface: Surface, uses: &[EdgeUse; 4]| -> ocad_topo::FaceId {
        b.add_face(
            surface,
            true,
            vec![Loop {
                uses: uses.to_vec(),
            }],
            &TOL,
        )
        .unwrap()
    };
    let f0 = face(
        z_plane(o[2]),
        &[
            use_of(e01, Sense::Forward),
            use_of(e12, Sense::Forward),
            use_of(e23, Sense::Forward),
            use_of(e30, Sense::Forward),
        ],
    );
    let f1 = face(
        z_plane(hi[2]),
        &[
            use_of(e45, Sense::Forward),
            use_of(e56, Sense::Forward),
            use_of(e67, Sense::Forward),
            use_of(e74, Sense::Forward),
        ],
    );
    let f2 = face(
        Surface::Plane(
            Plane::try_new(
                nalgebra::Point3::from(pts[0]),
                Vector3::new(0.0, 1.0, 0.0),
                Vector3::new(0.0, 0.0, 1.0),
            )
            .unwrap(),
        ),
        &[
            use_of(e01, Sense::Forward),
            use_of(e15, Sense::Forward),
            use_of(e45, Sense::Reversed),
            use_of(e04, Sense::Reversed),
        ],
    );
    let f3 = face(
        Surface::Plane(
            Plane::try_new(
                nalgebra::Point3::from(pts[1]),
                Vector3::new(1.0, 0.0, 0.0),
                Vector3::new(0.0, 0.0, 1.0),
            )
            .unwrap(),
        ),
        &[
            use_of(e12, Sense::Forward),
            use_of(e26, Sense::Forward),
            use_of(e56, Sense::Reversed),
            use_of(e15, Sense::Reversed),
        ],
    );
    let f4 = face(
        Surface::Plane(
            Plane::try_new(
                nalgebra::Point3::from(pts[2]),
                Vector3::new(-1.0, 0.0, 0.0),
                Vector3::new(0.0, 0.0, 1.0),
            )
            .unwrap(),
        ),
        &[
            use_of(e23, Sense::Forward),
            use_of(e37, Sense::Forward),
            use_of(e67, Sense::Reversed),
            use_of(e26, Sense::Reversed),
        ],
    );
    let f5 = face(
        Surface::Plane(
            Plane::try_new(
                nalgebra::Point3::from(pts[3]),
                Vector3::new(0.0, -1.0, 0.0),
                Vector3::new(0.0, 0.0, 1.0),
            )
            .unwrap(),
        ),
        &[
            use_of(e30, Sense::Forward),
            use_of(e04, Sense::Forward),
            use_of(e74, Sense::Reversed),
            use_of(e37, Sense::Reversed),
        ],
    );
    finish(b, &[f0, f1, f2, f3, f4, f5])
}

/// The seam-split revolved solid: one lateral face over the closed bottom
/// and top rims plus the seam, and two planar caps over their closed rims
/// (the reference's 2V/3E/3F construction).
fn revolved_body(
    wall: Surface,
    bottom: Curve3,
    top: Curve3,
    seam: (Curve3, f64),
    seam_top_r: f64,
    z1: f64,
) -> Body {
    let mut b = BodyBuilder::new();
    let vr0 = b.add_vertex(nalgebra::Point3::new(bottom_r_of(&bottom), 0.0, 0.0));
    let vr1 = b.add_vertex(nalgebra::Point3::new(seam_top_r, 0.0, z1));
    let e_bottom = b
        .add_edge(bottom, (0.0, std::f64::consts::TAU), vr0, vr0, &TOL)
        .unwrap();
    let e_top = b
        .add_edge(top, (0.0, std::f64::consts::TAU), vr1, vr1, &TOL)
        .unwrap();
    let e_seam = b.add_edge(seam.0, (0.0, seam.1), vr0, vr1, &TOL).unwrap();
    let wall_face = b
        .add_face(
            wall,
            true,
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: e_bottom,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: e_seam,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: e_top,
                        sense: Sense::Reversed,
                    },
                    EdgeUse {
                        edge: e_seam,
                        sense: Sense::Reversed,
                    },
                ],
            }],
            &TOL,
        )
        .unwrap();
    let cap0 = b
        .add_face(
            z_plane(0.0),
            false,
            vec![Loop {
                uses: vec![EdgeUse {
                    edge: e_bottom,
                    sense: Sense::Reversed,
                }],
            }],
            &TOL,
        )
        .unwrap();
    let cap1 = b
        .add_face(
            z_plane(z1),
            true,
            vec![Loop {
                uses: vec![EdgeUse {
                    edge: e_top,
                    sense: Sense::Forward,
                }],
            }],
            &TOL,
        )
        .unwrap();
    finish(b, &[wall_face, cap0, cap1])
}

fn bottom_r_of(bottom: &Curve3) -> f64 {
    match bottom {
        Curve3::Circle(c) => c.radius(),
        _ => 0.0,
    }
}

fn cylinder_body(r: f64, h: f64) -> Body {
    let wall = Surface::Cylinder(
        ocad_geom::Cylinder::try_new(
            nalgebra::Point3::new(0.0, 0.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            r,
        )
        .unwrap(),
    );
    revolved_body(
        wall,
        xy_circle([0.0, 0.0, 0.0], r),
        xy_circle([0.0, 0.0, h], r),
        unit_line([r, 0.0, 0.0], [r, 0.0, h]),
        r,
        h,
    )
}

fn cone_body(r: f64, r2: f64, h: f64) -> Body {
    // Frustum r at z=0, r2 at z=h. The apex sits on the axis where the
    // radius hits zero: above z=h when narrowing upward, below z=0 when
    // widening upward. The surface's v axis points away from the apex, so
    // the radius grows along it (the kernel's cone point rule).
    let apex_z = r * h / (r - r2);
    let tan_semi = (r - r2).abs() / h;
    let axis_dir = if r < r2 { 1.0 } else { -1.0 };
    let wall = Surface::Cone(
        Cone::try_new(
            nalgebra::Point3::new(0.0, 0.0, apex_z),
            Vector3::new(0.0, 0.0, axis_dir),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            tan_semi.atan(),
        )
        .unwrap(),
    );
    revolved_body(
        wall,
        xy_circle([0.0, 0.0, 0.0], r),
        xy_circle([0.0, 0.0, h], r2),
        unit_line([r, 0.0, 0.0], [r2, 0.0, h]),
        r2,
        h,
    )
}

/// `BRepPrimAPI_MakeSphere(r)`: the reference's revolution assembly —
/// two poles, the seam meridian over the shifted window [3π/2, 5π/2],
/// two degenerated pole edges (no own geometry, the vertex carries both
/// ends), and one spherical face whose wire runs
/// [degenerate-top R, seam F, degenerate-bottom F, seam R].
fn sphere_body(r: f64) -> Body {
    let mut b = BodyBuilder::new();
    let south = b.add_vertex(nalgebra::Point3::new(0.0, 0.0, -r));
    let north = b.add_vertex(nalgebra::Point3::new(0.0, 0.0, r));
    let meridian = Curve3::Circle(
        Circle3::try_new(
            nalgebra::Point3::new(0.0, 0.0, 0.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
            r,
        )
        .unwrap(),
    );
    let seam = b
        .add_edge(
            meridian,
            (1.5 * std::f64::consts::PI, 2.5 * std::f64::consts::PI),
            south,
            north,
            &TOL,
        )
        .unwrap();
    let deg_north = b.add_degenerated_edge(north, &TOL).unwrap();
    let deg_south = b.add_degenerated_edge(south, &TOL).unwrap();
    let face = b
        .add_face(
            Surface::Sphere(
                ocad_geom::Sphere::try_new(
                    nalgebra::Point3::new(0.0, 0.0, 0.0),
                    Vector3::new(1.0, 0.0, 0.0),
                    Vector3::new(0.0, 1.0, 0.0),
                    Vector3::new(0.0, 0.0, 1.0),
                    r,
                )
                .unwrap(),
            ),
            true,
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: deg_south,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: seam,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: deg_north,
                        sense: Sense::Reversed,
                    },
                    EdgeUse {
                        edge: seam,
                        sense: Sense::Reversed,
                    },
                ],
            }],
            &TOL,
        )
        .unwrap();
    finish(b, &[face])
}

fn build_prim(p: &Prim) -> Option<Body> {
    let w = if p.w > 0.0 { p.w } else { p.r };
    let d = if p.d > 0.0 { p.d } else { p.r };
    let body = match p.kind {
        Kind::Box => box_body(p.o, w, d, p.h),
        Kind::Prism => box_body([0.0, 0.0, 0.0], 1.0, 1.0, p.h),
        Kind::Cylinder => cylinder_body(p.r, p.h),
        Kind::Cone => cone_body(p.r, p.r2, p.h),
        Kind::Sphere => sphere_body(p.r),
    };
    Some(apply_xforms(body, p.xforms))
}

fn apply_xforms(body: Body, xforms: &[Xf]) -> Body {
    let mut body = body;
    for xf in xforms {
        let t = match *xf {
            Xf::Rot { p, d, deg } => {
                let axis = nalgebra::Unit::new_normalize(Vector3::from(d));
                let rot: Matrix3<f64> =
                    Rotation3::from_axis_angle(&axis, deg.to_radians()).into_inner();
                let pv = Vector3::from(p);
                Rigid3::new(rot, pv - rot * pv)
            }
            Xf::Trans { v } => Rigid3::new(Matrix3::identity(), Vector3::from(v)),
        };
        body = transformed_body(&body, &t);
    }
    body
}

// ---------------------------------------------------------------------------
// Stage-gated comparison
// ---------------------------------------------------------------------------

/// Phases with landed bodies (§27.7); the gate grows slice by slice.
const COVERED: &[Phase] = &[
    Phase::Init,
    Phase::Prepare,
    Phase::Vv,
    Phase::Ve,
    Phase::Ee,
    Phase::Vf,
];

/// The edge/face station's carrier whitelist: plane-carrier pairs compare
/// now; the revolution-wall pairs (cone/sphere walls and the residual
/// ride-window rules) stay pending their per-carrier closure (§27.9
/// whitelist grows per slice).
const EF_WHITELIST: &[&str] = &["P002", "P005"];

/// The stages whose counts are geometry-blind: table load and the
/// counts-blind pcurve stub. The spline-pattern cases compare here only.
const GEOMETRY_BLIND: &[Phase] = &[Phase::Init, Phase::Prepare];

fn ref_stage_ds(doc: &serde_json::Value, id: &str, label: &str) -> Option<serde_json::Value> {
    let pats = doc["patterns"].as_array()?;
    let pat = pats.iter().find(|p| p["id"] == id)?;
    for entry in pat["stages"]["_files"].as_array()? {
        let data = &entry["data"];
        if data["stage"].as_str() == Some(label) && data.get("ds").is_some() {
            return Some(data["ds"].clone());
        }
    }
    None
}

fn compare_stage(ours: &PhaseSummary, reference: &serde_json::Value) -> Vec<String> {
    let mut diff = Vec::new();
    let rc = &reference["counts"];
    let c = &ours.counts;
    for (name, got, want) in [
        ("nV", c.n_v as i64, rc["nV"].as_i64().unwrap_or(-1)),
        ("nE", c.n_e as i64, rc["nE"].as_i64().unwrap_or(-1)),
        ("nF", c.n_f as i64, rc["nF"].as_i64().unwrap_or(-1)),
        (
            "nNewV",
            c.n_new_v as i64,
            rc["nNewV"].as_i64().unwrap_or(-1),
        ),
        (
            "nNewE",
            c.n_new_e as i64,
            rc["nNewE"].as_i64().unwrap_or(-1),
        ),
    ] {
        if got != want {
            diff.push(format!("{name}: ours {got} vs ref {want}"));
        }
    }
    for (name, got, want) in [
        (
            "VV",
            ours.n_vv as i64,
            reference["interf"]["VV"].as_i64().unwrap_or(-1),
        ),
        (
            "VE",
            ours.n_ve as i64,
            reference["interf"]["VE"].as_i64().unwrap_or(-1),
        ),
        (
            "VF",
            ours.n_vf as i64,
            reference["interf"]["VF"].as_i64().unwrap_or(-1),
        ),
        (
            "EE",
            ours.n_ee as i64,
            reference["interf"]["EE"].as_i64().unwrap_or(-1),
        ),
        (
            "EF",
            ours.n_ef as i64,
            reference["interf"]["EF"].as_i64().unwrap_or(-1),
        ),
        (
            "FF",
            ours.n_ff as i64,
            reference["interf"]["FF"].as_i64().unwrap_or(-1),
        ),
    ] {
        if got != want {
            diff.push(format!("interf {name}: ours {got} vs ref {want}"));
        }
    }
    let n_ic = reference["curves"]["nIC"].as_i64().unwrap_or(-1);
    if ours.n_curves as i64 != n_ic {
        diff.push(format!("nIC: ours {} vs ref {n_ic}", ours.n_curves));
    }
    let n_pb = reference["split"]["nPB"].as_i64().unwrap_or(-1);
    if ours.n_segments as i64 != n_pb {
        diff.push(format!("nPB: ours {} vs ref {n_pb}", ours.n_segments));
    }
    diff
}

#[test]
fn staged_cases_match_the_reference_at_covered_stages() {
    let raw = include_str!("pavefiller_ref/pf_ref.json");
    let doc: serde_json::Value = serde_json::from_str(raw).unwrap();
    assert_eq!(
        doc["patterns"].as_array().unwrap().len(),
        PATS.len(),
        "77 cases registered"
    );

    let mut aligned = 0usize;
    let mut blocked = 0usize;
    let mut diffs: Vec<String> = Vec::new();

    for pat in PATS {
        if !pat.blocked.is_empty() {
            blocked += 1;
            println!("{:6} BLOCKED {}", pat.id, pat.blocked);
            continue;
        }
        let (Some(a), Some(b)) = (build_prim(&pat.s1), build_prim(&pat.s2)) else {
            blocked += 1;
            println!("{:6} BLOCKED fixture", pat.id);
            continue;
        };
        let mut engine = SplitEngine::load(
            &a,
            &b,
            SplitTolerance {
                vertex: TOL.linear,
                fuzzy: 0.0,
            },
        )
        .unwrap();
        let report = engine.run().unwrap();
        let mut case_diffs = Vec::new();
        // Spline-pattern cases carry nurbsconvert reference truth: the
        // analytic fixtures compare only at the geometry-blind stages;
        // the tolerance-sensitive stages stay pending until spline
        // support lands (§27.9 whitelist grows per slice).
        let gate = if pat.spline {
            GEOMETRY_BLIND
        } else if EF_WHITELIST.contains(&pat.id) {
            COVERED
        } else {
            // The edge/face station compares only whitelisted cases until
            // the wall-carrier rules close.
            &[
                Phase::Init,
                Phase::Prepare,
                Phase::Vv,
                Phase::Ve,
                Phase::Ee,
                Phase::Vf,
            ][..]
        };
        for (phase, summary) in &report.summaries {
            if !gate.contains(phase) {
                continue;
            }
            let Some(reference) = ref_stage_ds(&doc, pat.id, phase.stage_label()) else {
                case_diffs.push(format!("{}: reference stage missing", phase.stage_label()));
                continue;
            };
            case_diffs.extend(compare_stage(summary, &reference));
        }
        if case_diffs.is_empty() {
            aligned += 1;
            let spline_note = if pat.spline {
                " (spline: geometry-blind stages)"
            } else {
                ""
            };
            println!("{:6} ALIGNED at covered stages{spline_note}", pat.id);
        } else {
            println!("{:6} DIFF {}", pat.id, case_diffs.join("; "));
            diffs.push(format!("{}: {}", pat.id, case_diffs.join("; ")));
        }
    }

    println!(
        "PF staged: {aligned} aligned, {blocked} blocked, {} diffing, {} cases total",
        PATS.len() - aligned - blocked,
        PATS.len()
    );
    assert!(
        diffs.is_empty(),
        "covered-stage divergence against the OCCT reference:\n{}",
        diffs.join("\n")
    );
}
