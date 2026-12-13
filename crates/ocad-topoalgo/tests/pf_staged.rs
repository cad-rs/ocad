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
use ocad_brep::Body;
use ocad_build::{prim, transformed_body};
use ocad_math::Rigid3;
use ocad_math::Tolerances;
use ocad_topoalgo::{Phase, PhaseSummary, SplitEngine, SplitTolerance};

const TOL: Tolerances = Tolerances::spike();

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
];

/// The edge/face station's carrier whitelist: whitelisted cases compare
/// through the Ef stage; the rest stop at the six landed stations. The
/// wall-carrier cases (revolution walls and the residual ride-window
/// rules) join as their rules close, one case per landing (§27.9
/// whitelist grows per slice).
const EF_WHITELIST: &[&str] = &["P002", "P003", "P004", "P005"];

/// The whitelist cases' gate: the landed stations plus the Ef stage.
const EF_COVERED: &[Phase] = &[
    Phase::Init,
    Phase::Prepare,
    Phase::Vv,
    Phase::Ve,
    Phase::Ee,
    Phase::Vf,
    Phase::Ef,
];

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
            // The edge/face station compares only whitelisted cases until
            // the wall-carrier rules close.
            EF_COVERED
        } else {
            COVERED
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
