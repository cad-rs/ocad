//! Builder stage tests: the collected reference builder stage patterns
//! (77 analytic cases × FUSE/CUT/COMMON × 10 stages; provenance in
//! tests/builder_ref/MANIFEST.md) constructed as ocad fixtures, run through
//! the intersection stage and the staged builder, and diffed stage by stage
//! against the generated reference table.
//!
//! The split-table counts are frozen across every builder stage and assert
//! for all cases. Result topology counts assert through the stages whose
//! result bodies have landed; later result stages stay a printed pending gap
//! until the builder reconstruction stages land.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::print_stdout
)]
// The pattern table carries the reference driver's own parameter values
// (e.g. a w of sqrt(2)); they are data, not approximations.
#![allow(clippy::approx_constant)]

#[path = "builder_stage_expect.rs"]
mod builder_stage_expect;

use nalgebra::{Matrix3, Rotation3, Vector3};
use ocad_brep::Body;
use ocad_build::{prim, transformed_body};
use ocad_math::Rigid3;
use ocad_math::Tolerances;
use ocad_modeling::{BoolOp, Builder, STAGE_ORDER};
use ocad_topoalgo::{SplitEngine, SplitTolerance};

/// The reference primitives' vertex tolerance.
const VERTEX_TOL: f64 = 1.0e-7;

/// The operation kinds the reference builder table covers.
const OPS: [(&str, BoolOp); 3] = [
    ("FUSE", BoolOp::Fuse),
    ("CUT", BoolOp::Cut),
    ("COMMON", BoolOp::Common),
];

/// Result topology assertions cover the full reference builder pipeline.
const RESULT_COVERED_STAGES: &[&str] = &[
    "after_FillImagesVertices",
    "after_FillImagesEdges",
    "after_BuildResultWire",
    "after_FillImagesFaces",
    "after_BuildResultShell",
    "after_FillImagesSolids",
    "after_BuildResultCompSolid",
    "after_FillImagesCompounds",
    "after_PrepareHistory",
    "after_PostTreat",
];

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

/// One builder staged case.
pub struct P {
    pub id: &'static str,
    pub nurbs1: bool,
    pub nurbs2: bool,
    pub s1: Prim,
    pub s2: Prim,
}

/// The 77 collected builder reference patterns, in reference order.
pub const PATS: &[P] = &[
    P {
        id: "P002",
        nurbs1: false,
        nurbs2: false,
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
        nurbs1: false,
        nurbs2: false,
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
        nurbs1: false,
        nurbs2: false,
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
        nurbs1: false,
        nurbs2: false,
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
        nurbs1: false,
        nurbs2: false,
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
        nurbs1: false,
        nurbs2: false,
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
        nurbs1: false,
        nurbs2: false,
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
        nurbs1: false,
        nurbs2: false,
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
        nurbs1: false,
        nurbs2: false,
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
        nurbs1: false,
        nurbs2: false,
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
        nurbs1: false,
        nurbs2: false,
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
        nurbs1: false,
        nurbs2: false,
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
        nurbs1: false,
        nurbs2: false,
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
        nurbs1: false,
        nurbs2: false,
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
        nurbs1: false,
        nurbs2: false,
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
        nurbs1: false,
        nurbs2: false,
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
        nurbs1: false,
        nurbs2: false,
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
        nurbs1: false,
        nurbs2: false,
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
        nurbs1: false,
        nurbs2: false,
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
        nurbs1: false,
        nurbs2: false,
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
        nurbs1: false,
        nurbs2: false,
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
        nurbs1: false,
        nurbs2: false,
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
        nurbs1: false,
        nurbs2: false,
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
        nurbs1: false,
        nurbs2: false,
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
        nurbs1: false,
        nurbs2: false,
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
        nurbs1: false,
        nurbs2: false,
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 0.0, 0.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(
            Kind::Box,
            1.0,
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
        nurbs1: false,
        nurbs2: true,
        s1: prim(Kind::Box, 0.5, 0.5, 0.0, 0.5, 0.5, [-0.5, -0.5, -0.5], &[]),
        s2: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
    },
    P {
        id: "P031",
        nurbs1: false,
        nurbs2: true,
        s1: prim(Kind::Box, 0.5, 0.5, 0.0, 0.5, 0.5, [0.0, -0.5, -0.5], &[]),
        s2: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
    },
    P {
        id: "P032",
        nurbs1: false,
        nurbs2: true,
        s1: prim(Kind::Box, 0.5, 0.5, 0.0, 0.5, 0.5, [0.0, -0.5, 0.0], &[]),
        s2: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
    },
    P {
        id: "P033",
        nurbs1: false,
        nurbs2: true,
        s1: prim(Kind::Box, 0.5, 1.0, 0.0, 0.5, 0.5, [0.0, -0.5, 0.0], &[]),
        s2: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
    },
    P {
        id: "P034",
        nurbs1: false,
        nurbs2: true,
        s1: prim(Kind::Box, 0.5, 1.0, 0.0, 0.5, 1.5, [0.0, -0.5, 0.0], &[]),
        s2: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
    },
    P {
        id: "P035",
        nurbs1: false,
        nurbs2: true,
        s1: prim(Kind::Box, 1.5, 0.5, 0.0, 1.5, 0.5, [0.0, -0.5, 0.0], &[]),
        s2: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
    },
    P {
        id: "P036",
        nurbs1: false,
        nurbs2: false,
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
        nurbs1: false,
        nurbs2: false,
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
        nurbs1: false,
        nurbs2: false,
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
        nurbs1: false,
        nurbs2: true,
        s1: prim(Kind::Box, 0.5, 0.5, 0.0, 0.5, 0.5, [0.0, 0.0, 0.0], &[]),
        s2: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
    },
    P {
        id: "P040",
        nurbs1: false,
        nurbs2: true,
        s1: prim(Kind::Box, 0.5, 0.5, 0.0, 0.5, 1.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
    },
    P {
        id: "P041",
        nurbs1: false,
        nurbs2: true,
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
        nurbs1: true,
        nurbs2: false,
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(Kind::Box, 0.5, 0.5, 0.0, 0.5, 0.5, [-0.5, -0.5, -0.5], &[]),
    },
    P {
        id: "P043",
        nurbs1: true,
        nurbs2: false,
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(Kind::Box, 0.5, 0.5, 0.0, 0.5, 0.5, [0.0, -0.5, -0.5], &[]),
    },
    P {
        id: "P044",
        nurbs1: true,
        nurbs2: false,
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(Kind::Box, 0.5, 0.5, 0.0, 0.5, 0.5, [0.0, -0.5, 0.0], &[]),
    },
    P {
        id: "P045",
        nurbs1: true,
        nurbs2: false,
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(Kind::Box, 0.5, 1.0, 0.0, 0.5, 0.5, [0.0, -0.5, 0.0], &[]),
    },
    P {
        id: "P046",
        nurbs1: true,
        nurbs2: false,
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(Kind::Box, 0.5, 1.0, 0.0, 0.5, 1.5, [0.0, -0.5, 0.0], &[]),
    },
    P {
        id: "P047",
        nurbs1: true,
        nurbs2: false,
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(Kind::Box, 1.5, 0.5, 0.0, 1.5, 0.5, [0.0, -0.5, 0.0], &[]),
    },
    P {
        id: "P048",
        nurbs1: true,
        nurbs2: false,
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(Kind::Box, 0.5, 0.5, 0.0, 0.5, 0.5, [0.0, 0.0, 0.0], &[]),
    },
    P {
        id: "P049",
        nurbs1: true,
        nurbs2: false,
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(Kind::Box, 0.5, 0.5, 0.0, 0.5, 1.0, [0.0, 0.0, 0.0], &[]),
    },
    P {
        id: "P050",
        nurbs1: true,
        nurbs2: false,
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
        nurbs1: false,
        nurbs2: true,
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
    },
    P {
        id: "P052",
        nurbs1: true,
        nurbs2: false,
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
    },
    P {
        id: "P053",
        nurbs1: true,
        nurbs2: false,
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.5, [0.0, 0.0, 0.0], &[]),
    },
    P {
        id: "P054",
        nurbs1: true,
        nurbs2: false,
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
        nurbs1: true,
        nurbs2: false,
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
        nurbs1: true,
        nurbs2: false,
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
        nurbs1: true,
        nurbs2: false,
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(Kind::Box, 1.5, 0.5, 0.0, 1.5, 0.5, [0.0, 0.0, 0.0], &[]),
    },
    P {
        id: "P058",
        nurbs1: true,
        nurbs2: false,
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 0.5, [0.0, 0.25, 0.0], &[]),
    },
    P {
        id: "P059",
        nurbs1: true,
        nurbs2: false,
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.5, 0.0], &[]),
    },
    P {
        id: "P060",
        nurbs1: true,
        nurbs2: false,
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 0.5, [0.0, 1.0, 0.0], &[]),
    },
    P {
        id: "P061",
        nurbs1: true,
        nurbs2: false,
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(Kind::Box, 0.5, 1.0, 0.0, 0.5, 0.5, [0.25, -0.5, 0.0], &[]),
    },
    P {
        id: "P062",
        nurbs1: true,
        nurbs2: false,
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(Kind::Box, 0.5, 1.0, 0.0, 0.5, 0.5, [0.25, 0.0, 0.0], &[]),
    },
    P {
        id: "P063",
        nurbs1: true,
        nurbs2: false,
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(Kind::Box, 0.5, 1.0, 0.0, 0.5, 1.5, [0.25, 0.0, 0.0], &[]),
    },
    P {
        id: "P064",
        nurbs1: true,
        nurbs2: false,
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(Kind::Box, 1.0, 0.5, 0.0, 1.0, 1.0, [0.5, 0.0, -0.5], &[]),
    },
    P {
        id: "P065",
        nurbs1: true,
        nurbs2: false,
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(Kind::Box, 1.0, 0.5, 0.0, 1.0, 1.0, [0.5, 0.0, 0.0], &[]),
    },
    P {
        id: "P066",
        nurbs1: true,
        nurbs2: false,
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
        s2: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [1.0, 1.0, 0.0], &[]),
    },
    P {
        id: "P067",
        nurbs1: false,
        nurbs2: true,
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.5, [0.0, 0.0, 0.0], &[]),
        s2: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
    },
    P {
        id: "P068",
        nurbs1: false,
        nurbs2: true,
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
        nurbs1: false,
        nurbs2: true,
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
        nurbs1: false,
        nurbs2: true,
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
        nurbs1: false,
        nurbs2: true,
        s1: prim(Kind::Box, 1.5, 0.5, 0.0, 1.5, 0.5, [0.0, 0.0, 0.0], &[]),
        s2: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
    },
    P {
        id: "P072",
        nurbs1: false,
        nurbs2: true,
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 0.5, [0.0, 0.25, 0.0], &[]),
        s2: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
    },
    P {
        id: "P073",
        nurbs1: false,
        nurbs2: true,
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.5, 0.0], &[]),
        s2: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
    },
    P {
        id: "P074",
        nurbs1: false,
        nurbs2: true,
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 0.5, [0.0, 1.0, 0.0], &[]),
        s2: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
    },
    P {
        id: "P075",
        nurbs1: false,
        nurbs2: true,
        s1: prim(Kind::Box, 0.5, 1.0, 0.0, 0.5, 0.5, [0.25, -0.5, 0.0], &[]),
        s2: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
    },
    P {
        id: "P076",
        nurbs1: false,
        nurbs2: true,
        s1: prim(Kind::Box, 0.5, 1.0, 0.0, 0.5, 0.5, [0.25, 0.0, 0.0], &[]),
        s2: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
    },
    P {
        id: "P077",
        nurbs1: false,
        nurbs2: true,
        s1: prim(Kind::Box, 0.5, 1.0, 0.0, 0.5, 1.5, [0.25, 0.0, 0.0], &[]),
        s2: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
    },
    P {
        id: "P078",
        nurbs1: false,
        nurbs2: true,
        s1: prim(Kind::Box, 1.0, 0.5, 0.0, 1.0, 1.0, [0.5, 0.0, -0.5], &[]),
        s2: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
    },
    P {
        id: "P079",
        nurbs1: false,
        nurbs2: true,
        s1: prim(Kind::Box, 1.0, 0.5, 0.0, 1.0, 1.0, [0.5, 0.0, 0.0], &[]),
        s2: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
    },
    P {
        id: "P080",
        nurbs1: false,
        nurbs2: true,
        s1: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [1.0, 1.0, 0.0], &[]),
        s2: prim(Kind::Box, 1.0, 1.0, 0.0, 1.0, 1.0, [0.0, 0.0, 0.0], &[]),
    },
];

pub fn build_prim(p: &Prim) -> Option<Body> {
    let w = if p.w > 0.0 { p.w } else { p.r };
    let d = if p.d > 0.0 { p.d } else { p.r };
    let body = match p.kind {
        Kind::Box => prim::box_solid(p.o, w, d, p.h).ok()?,
        Kind::Prism => prim::prism_solid(1.0, 1.0, p.h).ok()?,
        Kind::Cylinder => prim::cylinder_solid(p.r, p.h).ok()?,
        Kind::Cone => prim::cone_solid(p.r, p.r2, p.h).ok()?,
        Kind::Sphere => prim::sphere_solid(p.r).ok()?,
    };
    Some(apply_xforms(body, p.xforms))
}

fn build_operand(p: &Prim, nurbs: bool) -> Option<Body> {
    let body = build_prim(p)?;
    if nurbs {
        ocad_build::nurbs_convert_body(&body, &Tolerances::spike()).ok()
    } else {
        Some(body)
    }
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

fn operation_of(key: &str) -> Option<BoolOp> {
    OPS.iter()
        .find_map(|&(name, op)| (name == key).then_some(op))
}

/// Differences from the reference that stand: these cylinder and sphere pairs
/// are cut along their exact section, where the reference fits a looser one
/// (docs/tech-selection.md 213.6). Each difference of a case must hold
/// one of its entries, and each entry must still occur.
const STOCK_DIVERGENCES: &[(&str, &[&str])] = &[
    ("P009", &["DS IC: ours 5 vs ref 6"]),
    ("P016", &["DS IC: ours 4 vs ref 5"]),
    ("P025", &["DS IC: ours 5 vs ref 6"]),
];

/// The differences of a case that its registered divergences do not explain.
fn unexplained(id: &str, found: &[String]) -> Vec<String> {
    let known = STOCK_DIVERGENCES
        .iter()
        .find(|(case, _)| *case == id)
        .map_or(&[][..], |(_, known)| *known);
    let strays = found
        .iter()
        .filter(|diff| !known.iter().any(|entry| diff.contains(entry)))
        .cloned();
    let gone = known
        .iter()
        .filter(|entry| !found.iter().any(|diff| diff.contains(**entry)))
        .map(|entry| format!("registered divergence no longer occurs: {entry}"));
    strays.chain(gone).collect()
}

#[test]
#[ignore = "slow: reference stage diff over every collected case; run with cargo xtask ci --full"]
fn collected_cases_match_the_reference_at_covered_builder_stages() {
    assert_eq!(PATS.len(), builder_stage_expect::CASES.len(), "77 cases");
    let t = Tolerances::spike();
    let mut aligned = 0usize;
    let mut diffs: Vec<String> = Vec::new();
    let mut pending_result_stages = 0usize;
    let mut pending_result_matches = 0usize;

    for pat in PATS {
        let Some(expect) = builder_stage_expect::CASES
            .iter()
            .find(|case| case.id == pat.id)
        else {
            diffs.push(format!("{}: no generated expectation", pat.id));
            continue;
        };
        let (Some(a), Some(b)) = (
            build_operand(&pat.s1, pat.nurbs1),
            build_operand(&pat.s2, pat.nurbs2),
        ) else {
            diffs.push(format!("{}: fixture construction failed", pat.id));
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
        engine.run().unwrap();
        let mut case_diffs = Vec::new();
        for op_expect in expect.ops {
            let Some(op) = operation_of(op_expect.op) else {
                case_diffs.push(format!("unknown op {}", op_expect.op));
                continue;
            };
            let (_body, snaps) = Builder::new(&engine, op, t)
                .build_with_history_stage_by_stage()
                .unwrap();
            if snaps.len() != op_expect.stages.len() {
                case_diffs.push(format!(
                    "{} stages: ours {} vs ref {}",
                    op_expect.op,
                    snaps.len(),
                    op_expect.stages.len()
                ));
                continue;
            }
            for (snap, se) in snaps.iter().zip(op_expect.stages) {
                if snap.stage_name != se.stage {
                    case_diffs.push(format!(
                        "{} stage name: ours {} vs ref {}",
                        op_expect.op, snap.stage_name, se.stage
                    ));
                    continue;
                }
                let ds_got = [
                    snap.n_ds_vertices,
                    snap.n_ds_edges,
                    snap.n_ds_faces,
                    snap.n_ds_pave_blocks,
                    snap.n_ds_intersection_curves,
                    snap.n_ds_interf_ff,
                ];
                let ds_ref = [se.n_v, se.n_e, se.n_f, se.n_pb, se.n_ic, se.n_if];
                for (i, name) in ["DS V", "DS E", "DS F", "DS PB", "DS IC", "DS IF"]
                    .iter()
                    .enumerate()
                {
                    if ds_got[i] != ds_ref[i] {
                        case_diffs.push(format!(
                            "{} [{}] {name}: ours {} vs ref {}",
                            op_expect.op, se.stage, ds_got[i], ds_ref[i]
                        ));
                    }
                }
                let res_got = [
                    snap.n_brep_vertices,
                    snap.n_brep_edges,
                    snap.n_brep_faces,
                    snap.n_brep_shells,
                    snap.n_brep_solids,
                ];
                let res_ref = [
                    se.brep_v,
                    se.brep_e,
                    se.brep_f,
                    se.brep_shell,
                    se.brep_solid,
                ];
                if RESULT_COVERED_STAGES.contains(&se.stage) {
                    for (i, name) in [
                        "result V",
                        "result E",
                        "result F",
                        "result Shell",
                        "result Solid",
                    ]
                    .iter()
                    .enumerate()
                    {
                        if res_got[i] != res_ref[i] {
                            case_diffs.push(format!(
                                "{} [{}] {name}: ours {} vs ref {}",
                                op_expect.op, se.stage, res_got[i], res_ref[i]
                            ));
                        }
                    }
                } else {
                    pending_result_stages += 1;
                    if res_got == res_ref {
                        pending_result_matches += 1;
                    }
                }
            }
        }
        let registered = !case_diffs.is_empty();
        let case_diffs = unexplained(pat.id, &case_diffs);
        if case_diffs.is_empty() {
            aligned += 1;
            let how = if registered {
                "ALIGNED but for registered divergences"
            } else {
                "ALIGNED"
            };
            println!("{:6} {how} at covered builder stages", pat.id);
        } else {
            println!("{:6} DIFF {}", pat.id, case_diffs.join("; "));
            diffs.push(format!("{}: {}", pat.id, case_diffs.join("; ")));
        }
    }

    println!(
        "Builder staged: {aligned} aligned, {} diffing, {} cases total; {} result stage checks pending ({} already match)",
        PATS.len() - aligned,
        PATS.len(),
        pending_result_stages,
        pending_result_matches
    );
    assert!(
        diffs.is_empty(),
        "covered builder-stage divergence against the reference:\n{}",
        diffs.join("\n")
    );
}

#[test]
fn reference_stage_order_is_the_builder_contract() {
    let expect = &builder_stage_expect::CASES[0];
    for op in expect.ops {
        let names: Vec<&str> = op.stages.iter().map(|stage| stage.stage).collect();
        assert_eq!(names, STAGE_ORDER.to_vec());
    }
}

/// The staged builder API keeps the ten-stage sequence and frozen DS counts
/// on a simple overlap body.
#[test]
fn staged_builder_smoke() {
    let a = prim::box_solid([0.0, 0.0, 0.0], 1.0, 1.0, 1.0).unwrap();
    let b = prim::box_solid([0.5, 0.0, 0.0], 1.0, 1.0, 1.0).unwrap();
    let mut engine = SplitEngine::load(
        &a,
        &b,
        SplitTolerance {
            vertex: VERTEX_TOL,
            fuzzy: 0.0,
        },
    )
    .unwrap();
    engine.run().unwrap();
    let (body, snaps) = Builder::new(&engine, BoolOp::Fuse, Tolerances::spike())
        .build_with_history_stage_by_stage()
        .unwrap();
    assert_eq!(snaps.len(), STAGE_ORDER.len());
    for (index, snap) in snaps.iter().enumerate() {
        assert_eq!(snap.stage as usize, index + 1);
        assert_eq!(snap.stage_name, STAGE_ORDER[index]);
        assert!(snap.n_ds_vertices > 0);
        assert!(snap.n_ds_edges > 0);
        assert!(snap.n_ds_faces > 0);
        assert_eq!(snap.n_ds_vertices, snaps[0].n_ds_vertices);
        assert_eq!(snap.n_ds_edges, snaps[0].n_ds_edges);
        assert_eq!(snap.n_ds_faces, snaps[0].n_ds_faces);
    }
    for window in snaps[..snaps.len() - 2].windows(2) {
        assert!(window[1].n_brep_faces >= window[0].n_brep_faces);
        assert!(window[1].n_brep_vertices >= window[0].n_brep_vertices);
    }
    let last = snaps.last().unwrap();
    let topo = body.topo();
    assert_eq!(last.n_brep_vertices, topo.len_vertices());
    assert_eq!(last.n_brep_edges, topo.len_edges());
    assert_eq!(last.n_brep_faces, topo.len_faces());
    assert_eq!(last.n_brep_shells, topo.len_shells());
    assert_eq!(last.n_brep_solids, topo.len_solids());
}
