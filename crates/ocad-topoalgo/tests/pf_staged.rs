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

#[path = "pf_stage_expect.rs"]
mod pf_stage_expect;

use nalgebra::{Matrix3, Rotation3, Vector3};
use ocad_brep::Body;
use ocad_build::{prim, transformed_body};
use ocad_math::Rigid3;
use ocad_topoalgo::{Phase, SplitEngine, SplitTolerance};

/// The reference primitives' vertex tolerance (their builder's linear
/// confusion).
const VERTEX_TOL: f64 = 1.0e-7;

/// The transform entries of a pattern shape.
#[derive(Debug, Clone, Copy)]
pub enum Xf {
    /// Rotation about an axis (point, direction), degrees.
    Rot { p: [f64; 3], d: [f64; 3], deg: f64 },
    /// Translation.
    Trans { v: [f64; 3] },
}

/// The primitive kinds the reference driver constructs.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Kind {
    Box,
    Prism,
    Cylinder,
    Cone,
    Sphere,
}

/// One operand shape: a primitive with its transform sequence.
#[derive(Debug, Clone, Copy)]
pub struct Prim {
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
pub const fn prim(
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
pub struct P {
    pub id: &'static str,
    /// The reference ran the shapes through nurbsconvert: topology-true,
    /// geometry turned to splines (later stages gate on spline support).
    pub spline: bool,
    /// Non-empty when the fixture cannot be constructed in this slice.
    pub blocked: &'static str,
    pub s1: Prim,
    pub s2: Prim,
}

/// The 77 collected cases, in reference order.
pub const PATS: &[P] = &[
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
// Fixtures (the reference primitive construction, via ocad_build::prim)
// ---------------------------------------------------------------------------

pub fn build_prim(p: &Prim) -> Option<Body> {
    let w = if p.w > 0.0 { p.w } else { p.r };
    let d = if p.d > 0.0 { p.d } else { p.r };
    let body = match p.kind {
        Kind::Box => prim::box_solid(p.o, w, d, p.h).ok()?,
        Kind::Prism => prim::box_solid([0.0, 0.0, 0.0], 1.0, 1.0, p.h).ok()?,
        Kind::Cylinder => prim::cylinder_solid(p.r, p.h).ok()?,
        Kind::Cone => prim::cone_solid(p.r, p.r2, p.h).ok()?,
        Kind::Sphere => prim::sphere_solid(p.r).ok()?,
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
    Phase::RepeatIntersection,
    Phase::ForceEe,
    Phase::ForceEf,
    Phase::Ff,
    Phase::MakeSplitEdges,
    Phase::MakeBlocks,
    Phase::MakePcurves,
    Phase::ProcessDe,
];

/// The edge/face station compares every analytic case; the spline
/// patterns stay geometry-blind until their tolerance-sensitive phases
/// land (§27.9).
const EF_WHITELIST: &[&str] = &[
    "P002", "P003", "P004", "P005", "P006", "P007", "P008", "P009", "P010", "P011", "P012", "P013",
    "P014", "P016", "P017", "P018", "P019", "P020", "P021", "P023", "P024", "P025", "P026", "P028",
    "P029", "P036", "P037", "P038", "P081",
];

/// The whitelist cases' gate: the landed stations plus the Ef stage.
const EF_COVERED: &[Phase] = &[
    Phase::Init,
    Phase::Prepare,
    Phase::Vv,
    Phase::Ve,
    Phase::Ee,
    Phase::Vf,
    Phase::Ef,
    Phase::RepeatIntersection,
    Phase::ForceEe,
    Phase::ForceEf,
    Phase::Ff,
    Phase::MakeSplitEdges,
    Phase::MakeBlocks,
    Phase::MakePcurves,
    Phase::ProcessDe,
];

/// The stages whose counts are geometry-blind: table load and the
/// counts-blind pcurve stub. The spline-pattern cases compare here only.
const GEOMETRY_BLIND: &[Phase] = &[Phase::Init, Phase::Prepare];

/// One entity's ledger row from (operand, ordinal) through the table's
/// own registration (the depth-first first-touch layout); the generated
/// table's (op, ord) pairs are layout-independent.
fn entity_row(
    table: &ocad_topoalgo::SplitTable,
    op: usize,
    ord: usize,
    slot: u8,
) -> ocad_topoalgo::RowId {
    match slot {
        1 => table.edge_row(op as u8, ocad_topo::EdgeId(ord as u32)),
        _ => table.face_row(op as u8, ocad_topo::FaceId(ord as u32)),
    }
}

/// Fine-grained comparison of one stage against the generated static
/// table (the reference test's per-field form): counts and interference
/// totals everywhere; vertices, per-edge pave counts, and decoded
/// per-pair interferences for analytic cases. The per-face books stay
/// known-gap (printed): the reference builds them at prepare time and
/// updates in every phase while ours grow lazily.
#[allow(clippy::too_many_arguments)]
fn compare_expect(
    pat: &P,
    stage: &str,
    engine: &SplitEngine,
    summary: &ocad_topoalgo::PhaseSummary,
    se: &pf_stage_expect::StageExpect,
    diffs: &mut Vec<String>,
) {
    let got_counts = [
        summary.counts.n_v,
        summary.counts.n_e,
        summary.counts.n_f,
        summary.counts.n_new_v,
        summary.counts.n_new_e,
    ];
    for (i, name) in ["nV", "nE", "nF", "nNewV", "nNewE"].iter().enumerate() {
        if got_counts[i] != se.counts[i] {
            diffs.push(format!(
                "{name}: ours {} vs ref {}",
                got_counts[i], se.counts[i]
            ));
        }
    }
    let got_interf = [
        summary.n_vv,
        summary.n_ve,
        summary.n_vf,
        summary.n_ee,
        summary.n_ef,
        summary.n_ff,
    ];
    for (i, name) in ["VV", "VE", "VF", "EE", "EF", "FF"].iter().enumerate() {
        if got_interf[i] != se.interf[i] {
            diffs.push(format!(
                "interf {name}: ours {} vs ref {}",
                got_interf[i], se.interf[i]
            ));
        }
    }
    if summary.n_curves != se.n_ic {
        diffs.push(format!("nIC: ours {} vs ref {}", summary.n_curves, se.n_ic));
    }
    if summary.n_segments != se.n_pb {
        diffs.push(format!(
            "nPB: ours {} vs ref {}",
            summary.n_segments, se.n_pb
        ));
    }
    if pat.spline {
        return; // geometry-blind: counts and totals only
    }
    for (i, rv) in se.vertices.iter().enumerate() {
        let Some(gv) = summary.vertices.get(i) else {
            diffs.push(format!("vertex {i}: ours missing"));
            continue;
        };
        for (name, got, want) in [
            ("x", gv.point.x, rv.0),
            ("y", gv.point.y, rv.1),
            ("z", gv.point.z, rv.2),
        ] {
            let scale = want.abs().max(1.0);
            if (got - want).abs() > 1.0e-12 * scale {
                diffs.push(format!("vertex {i}.{name}: ours {got} vs ref {want}"));
            }
        }
        let tol_scale = rv.3.abs().max(1.0);
        if (gv.tolerance - rv.3).abs() > 1.0e-12 * tol_scale {
            diffs.push(format!(
                "vertex {i}.tol: ours {} vs ref {}",
                gv.tolerance, rv.3
            ));
        }
    }
    for &(op, ord, want) in se.edge_pb {
        let row = entity_row(&engine.table, op, ord, 1);
        let got = engine.table.segments_of(row).len();
        if got != want {
            diffs.push(format!("e{op}.{ord} nPB: ours {got} vs ref {want}"));
        }
    }
    for &(op, ord, pb_in, pb_on, pb_sc, nav, v_in, v_on) in se.face_info {
        let row = entity_row(&engine.table, op, ord, 2);
        let got = summary
            .faces
            .iter()
            .find(|f| f.face == row)
            .map(|f| [f.pb_in, f.pb_on, f.pb_sc, f.n_alone_v, f.n_v_in, f.n_v_on])
            .unwrap_or([0, 0, 0, 0, 0, 0]);
        let want = [pb_in, pb_on, pb_sc, nav, v_in, v_on];
        if got != want {
            diffs.push(format!(
                "{stage}: face f{op}.{ord} books ours {got:?} vs ref pbIn={pb_in} pbOn={pb_on} pbSc={pb_sc} nAV={nav} nVIn={v_in} nVOn={v_on}"
            ));
        }
    }
    let mut got_ef: Vec<(usize, usize, usize, usize)> = engine
        .table
        .contacts_ef()
        .iter()
        .map(|ct| {
            let e = engine.table.row(ct.edge);
            let f = engine.table.row(ct.face);
            (
                e.operand as usize,
                e.source as usize,
                f.operand as usize,
                f.source as usize,
            )
        })
        .collect();
    got_ef.sort();
    let mut want_ef: Vec<_> = se.ef_pairs.to_vec();
    want_ef.sort();
    if got_ef != want_ef {
        diffs.push(format!("EF pairs ours {got_ef:?} vs ref {want_ef:?}"));
    }
    let mut got_ee: Vec<(usize, usize, usize, usize)> = engine
        .table
        .contacts_ee()
        .iter()
        .map(|ct| {
            let a = engine.table.row(ct.e1);
            let b = engine.table.row(ct.e2);
            let key = (
                a.operand as usize,
                a.source as usize,
                b.operand as usize,
                b.source as usize,
            );
            let rev = (
                b.operand as usize,
                b.source as usize,
                a.operand as usize,
                a.source as usize,
            );
            if rev < key { rev } else { key }
        })
        .collect();
    got_ee.sort();
    let mut want_ee: Vec<_> = se.ee_pairs.to_vec();
    want_ee.sort();
    if got_ee != want_ee {
        diffs.push(format!("EE pairs ours {got_ee:?} vs ref {want_ee:?}"));
    }
}

#[test]
fn staged_cases_match_the_reference_at_covered_stages() {
    assert_eq!(
        pf_stage_expect::CASES.len(),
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
        let mut case_diffs = Vec::new();
        // Spline-pattern cases carry nurbsconvert reference truth: the
        // analytic fixtures compare only at the geometry-blind stages;
        // the tolerance-sensitive stages stay pending until spline
        // support lands (§27.9 whitelist grows per slice).
        let gate: &[Phase] = if pat.spline {
            GEOMETRY_BLIND
        } else if EF_WHITELIST.contains(&pat.id) {
            // The edge/face station compares only whitelisted cases until
            // the wall-carrier rules close.
            EF_COVERED
        } else {
            COVERED
        };
        // The reference test's stop-after form: a fresh engine per gated
        // stage, each field asserted against the generated static table.
        let Some(expect) = pf_stage_expect::CASES.iter().find(|c| c.id == pat.id) else {
            diffs.push(format!("{}: no generated expectation", pat.id));
            continue;
        };
        for phase in gate {
            let mut engine = SplitEngine::load(
                &a,
                &b,
                SplitTolerance {
                    vertex: VERTEX_TOL,
                    fuzzy: 0.0,
                },
            )
            .unwrap();
            engine.stop_after = Some(*phase);
            let report = engine.run().unwrap();
            let Some((_, summary)) = report.summaries.last() else {
                case_diffs.push(format!("{}: no summary", phase.stage_label()));
                continue;
            };
            let Some(se) = expect
                .stages
                .iter()
                .find(|s| s.stage == phase.stage_label())
            else {
                case_diffs.push(format!(
                    "{}: stage missing in generated table",
                    phase.stage_label()
                ));
                continue;
            };
            // The reference's prism is the extrusion assembly whose
            // vertex order follows the profile, not the box DFS order;
            // prim carries no prism_solid yet, so prism cases assert
            // totals only (known gap, §27).
            if pat.s1.kind == Kind::Prism || pat.s2.kind == Kind::Prism {
                let got_interf = [
                    summary.n_vv,
                    summary.n_ve,
                    summary.n_vf,
                    summary.n_ee,
                    summary.n_ef,
                    summary.n_ff,
                ];
                for (i, name) in ["VV", "VE", "VF", "EE", "EF", "FF"].iter().enumerate() {
                    if got_interf[i] != se.interf[i] {
                        case_diffs.push(format!(
                            "interf {name}: ours {} vs ref {}",
                            got_interf[i], se.interf[i]
                        ));
                    }
                }
                if summary.counts.n_new_v != se.counts[3]
                    || summary.counts.n_new_e != se.counts[4]
                    || summary.n_segments != se.n_pb
                {
                    case_diffs.push(format!(
                        "{}: nNewV/nNewE/nPB vs ref {}/{}/{}",
                        phase.stage_label(),
                        se.counts[3],
                        se.counts[4],
                        se.n_pb
                    ));
                }
                continue;
            }
            compare_expect(
                pat,
                phase.stage_label(),
                &engine,
                summary,
                se,
                &mut case_diffs,
            );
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

// ---------------------------------------------------------------------------
// Pcurve attachment contract (§27.21)
// ---------------------------------------------------------------------------

/// The (edge, face) pairs the pcurve phase is asked to cover for one
/// engine at the end of the phase: every block of the three face books
/// on its face, plus every section edge on both faces of its curve.
fn pcurve_pairs(engine: &SplitEngine) -> Vec<(ocad_topoalgo::RowId, ocad_topoalgo::RowId)> {
    let table = &engine.table;
    let mut pairs = Vec::new();
    for i in 0..table.nb_source() {
        let face = ocad_topoalgo::RowId(i as u32);
        if table.row(face).kind != ocad_topoalgo::RowKind::Face {
            continue;
        }
        let Some(sides) = table.sides_of(face) else {
            continue;
        };
        for &sid in sides
            .blocks_in
            .iter()
            .chain(sides.blocks_on.iter())
            .chain(sides.blocks_sc.iter())
        {
            if let Some(edge) = table.segment(sid).edge {
                pairs.push((edge, face));
            }
        }
    }
    for contact in table.contacts_ff() {
        for &ci in &contact.curves {
            for &sid in &table.section_curves()[ci].segments {
                if let Some(edge) = table.segment(sid).edge {
                    pairs.push((edge, contact.f1));
                    pairs.push((edge, contact.f2));
                }
            }
        }
    }
    pairs.sort();
    pairs.dedup();
    pairs
}

/// The staged analytic cases after the pcurve phase: every booked pair
/// carries an image, and every lifted image meets its edge curve within
/// the edge tolerance the phase left behind (the reference dump carries
/// no pcurve truth, so the phase's own contract is the gate).
#[test]
fn staged_cases_attach_pcurves_for_every_booked_pair() {
    let mut problems = Vec::new();
    let (mut checked, mut attached) = (0usize, 0usize);
    let mut worst_ratio = 0.0f64;
    let mut worst_case = String::new();
    for pat in PATS.iter().filter(|p| p.blocked.is_empty() && !p.spline) {
        let (Some(a), Some(b)) = (build_prim(&pat.s1), build_prim(&pat.s2)) else {
            continue;
        };
        let mut engine = SplitEngine::load(
            &a,
            &b,
            SplitTolerance {
                vertex: VERTEX_TOL,
                fuzzy: 0.0,
            },
        )
        .unwrap();
        engine.stop_after = Some(Phase::MakePcurves);
        let _ = engine.run().unwrap();
        let table = &engine.table;
        for (edge, face) in pcurve_pairs(&engine) {
            checked += 1;
            let Some(pcurve) = table.pcurve_of(edge, face) else {
                problems.push(format!(
                    "{}: edge {} has no pcurve on face {}",
                    pat.id, edge.0, face.0
                ));
                continue;
            };
            attached += 1;
            let row = table.row(face);
            let surface = engine.bodies[row.operand as usize]
                .face(ocad_topo::FaceId(row.source))
                .unwrap()
                .surface
                .clone();
            let curve = table.edge_curve(edge).unwrap();
            let range = table.row(edge).edge_range.unwrap();
            let deviation =
                ocad_topoalgo::image_deviation(&surface, curve, range, &pcurve.curve, 64).unwrap();
            let allowed = table.tolerance_of(edge).max(1.0e-7);
            let ratio = deviation / allowed;
            if ratio > worst_ratio {
                worst_ratio = ratio;
                worst_case = format!(
                    "{}: edge {} on face {} deviates {deviation:e} over tolerance {}",
                    pat.id,
                    edge.0,
                    face.0,
                    table.tolerance_of(edge)
                );
            }
            if ratio > 2.0 {
                problems.push(worst_case.clone());
            }
        }
    }
    println!(
        "PF pcurves: {attached}/{checked} booked pairs attached; worst deviation/tolerance {worst_ratio:.3} ({worst_case})"
    );
    assert!(
        problems.is_empty(),
        "pcurve attachment contract violated:\n{}",
        problems.join("\n")
    );
}
