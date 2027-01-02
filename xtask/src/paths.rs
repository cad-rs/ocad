//! The fast-path registry, and the general algorithm held against the fast
//! paths on a corpus, for answers and for time (`docs/tech-selection.md`
//! §193).
//!
//! Invocation:
//!   cargo xtask paths list
//!   cargo xtask paths compare [--policy SPEC] [--against SPEC] [--repeat N]
//!                             [--quick] [--case TEXT]
//!
//! `compare` runs every case of the corpus under two policies (by default
//! the registry's states against the general algorithm alone, see
//! `ocad_kernel::fast_path::Policy::parse`), and reports for each case its
//! median time under both, the fast paths that answered, and whether the
//! answers agree. It fails when an answer differs (volume, area or
//! validity, or a classification) or when the policy refuses a case the
//! other answers. `--quick` keeps the cases fast enough for the CI gate.

use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::time::Instant;

use nalgebra::{Matrix3, Point2, Point3, Vector2, Vector3, Vector4};
use ocad_brep::{Body, Curve3, Surface};
use ocad_geom::{Circle2, Curve2, Line2, Plane, TrimmedCurve2};
use ocad_kernel::fast_path::{self, PathId, Policy};
use ocad_math::{Rigid3, Tolerances};
use ocad_modeling::{BoolOp, OffsetJoin, OffsetOptions, Profile, ShellOptions};
use ocad_topo::{EdgeId, FaceId, SolidId};

pub fn run(args: &[String]) -> Result<(), String> {
    match args.first().map(String::as_str) {
        Some("list") => {
            list();
            Ok(())
        }
        Some("compare") => compare(&args[1..]),
        _ => Err(usage()),
    }
}

fn usage() -> String {
    "usage: cargo xtask paths list\n       cargo xtask paths compare [--policy SPEC] [--against SPEC] [--repeat N] [--quick] [--case TEXT]".to_string()
}

fn list() {
    let process = fast_path::process_policy();
    println!(
        "{} fast paths; the process policy is `{process}`",
        PathId::ALL.len()
    );
    for &id in PathId::ALL {
        println!(
            "{:<28} {:<12} {:<3} {}",
            id.name(),
            id.tier().name(),
            if process.allows(id) { "on" } else { "off" },
            id.summary()
        );
    }
}

fn tols() -> Tolerances {
    Tolerances {
        linear: 1.0e-9,
        angular: 1.0e-9,
    }
}

/// What a case produced: a body, or classifications of points. Each is
/// measured as soon as it is made, so the size of the body variant costs
/// nothing.
#[allow(clippy::large_enum_variant)]
enum Answer {
    Body(Body),
    Classes(Vec<u8>),
}

/// A case's answer, measured for comparison.
#[derive(Debug, Clone, PartialEq)]
enum Measured {
    Body {
        volume: f64,
        area: f64,
        valid: bool,
        counts: [usize; 3],
    },
    Classes(Vec<u8>),
}

struct Case {
    name: &'static str,
    quick: bool,
    run: fn(&Tolerances) -> Result<Answer, String>,
    /// The case's true answer in closed form, where there is one: it
    /// decides between two runs that disagree.
    truth: Option<fn() -> Truth>,
}

/// A true answer: a volume (and area, where known), or classifications.
enum Truth {
    Measures { volume: f64, area: Option<f64> },
    Classes(Vec<u8>),
}

fn close(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1.0e-8 * a.abs().max(b.abs()).max(1.0)
}

/// Whether a measured answer is the true one.
fn is_true(answer: &Measured, truth: &Truth) -> bool {
    match (answer, truth) {
        (Measured::Body { volume, area, .. }, Truth::Measures { volume: v, area: a }) => {
            close(*volume, *v) && a.is_none_or(|a| close(*area, a))
        }
        (Measured::Classes(x), Truth::Classes(y)) => x == y,
        _ => false,
    }
}

/// One case under one policy: the median time, the measured answer or the
/// refusal, and the fast paths that answered on the first run.
struct Run {
    millis: f64,
    answer: Result<Measured, String>,
    taken: Vec<(PathId, u64)>,
}

fn measure(answer: Answer, t: &Tolerances) -> Result<Measured, String> {
    match answer {
        Answer::Classes(classes) => Ok(Measured::Classes(classes)),
        Answer::Body(body) => {
            if body.topo().len_solids() == 0 {
                return Err("no solid".into());
            }
            let (mut volume, mut area) = (0.0, 0.0);
            for index in 0..body.topo().len_solids() as u32 {
                volume += ocad_topoalgo::solid_volume(&body, SolidId(index), t)
                    .map_err(|e| format!("volume: {e:?}"))?;
                area += ocad_topoalgo::solid_area(&body, SolidId(index), t)
                    .map_err(|e| format!("area: {e:?}"))?;
            }
            let options = ocad_healing::HealingOptions::new(*t);
            let valid = ocad_healing::analyze(&body, &options).is_valid();
            let topo = body.topo();
            Ok(Measured::Body {
                volume,
                area,
                valid,
                counts: [topo.len_faces(), topo.len_edges(), topo.len_vertices()],
            })
        }
    }
}

fn run_case(case: &Case, policy: Policy, repeat: usize, t: &Tolerances) -> Run {
    fast_path::with_policy(policy, || {
        let mut times = Vec::with_capacity(repeat);
        let mut first = None;
        for _ in 0..repeat.max(1) {
            let before = fast_path::record();
            let start = Instant::now();
            let answer = (case.run)(t);
            times.push(start.elapsed().as_secs_f64() * 1.0e3);
            if first.is_none() {
                let taken = fast_path::record().since(&before).taken().collect();
                first = Some((answer, taken));
            }
        }
        times.sort_by(f64::total_cmp);
        let (answer, taken) = first.unwrap_or_else(|| (Err("not run".into()), Vec::new()));
        Run {
            millis: times[times.len() / 2],
            answer: answer.and_then(|a| measure(a, t)),
            taken,
        }
    })
}

/// How two runs' answers relate.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Verdict {
    /// The same answer (topology counts may differ).
    Same,
    /// The same answer, built from a different number of faces, edges or
    /// vertices.
    SameShape,
    /// Different answers, and no true answer to decide: a defect.
    Differs,
    /// The policy's answer is not the true one: a defect.
    PolicyWrong,
    /// Different answers, the policy's the true one: the other is wrong.
    AgainstWrong,
    /// The policy answers where the other refuses.
    Gains,
    /// The policy refuses where the other answers: a defect.
    Loses,
    /// Both refuse.
    BothRefuse,
}

impl Verdict {
    fn failed(self) -> bool {
        matches!(
            self,
            Verdict::Differs | Verdict::PolicyWrong | Verdict::Loses
        )
    }

    fn word(self) -> &'static str {
        match self {
            Verdict::Same => "same",
            Verdict::SameShape => "same shape",
            Verdict::Differs => "DIFFERS",
            Verdict::PolicyWrong => "WRONG",
            Verdict::AgainstWrong => "other wrong",
            Verdict::Gains => "gains",
            Verdict::Loses => "LOSES",
            Verdict::BothRefuse => "both refuse",
        }
    }
}

fn verdict(policy: &Run, against: &Run, truth: Option<&Truth>) -> Verdict {
    if let (Ok(answer), Some(truth)) = (&policy.answer, truth) {
        if !is_true(answer, truth) {
            return Verdict::PolicyWrong;
        }
    }
    match (agreement(policy, against), truth) {
        (Verdict::Differs, Some(_)) => Verdict::AgainstWrong,
        (agree, _) => agree,
    }
}

fn agreement(policy: &Run, against: &Run) -> Verdict {
    match (&policy.answer, &against.answer) {
        (Ok(a), Ok(b)) => match (a, b) {
            (
                Measured::Body {
                    volume: va,
                    area: aa,
                    valid: ka,
                    counts: ca,
                },
                Measured::Body {
                    volume: vb,
                    area: ab,
                    valid: kb,
                    counts: cb,
                },
            ) => {
                if !close(*va, *vb) || !close(*aa, *ab) || ka != kb {
                    Verdict::Differs
                } else if ca != cb {
                    Verdict::SameShape
                } else {
                    Verdict::Same
                }
            }
            (Measured::Classes(x), Measured::Classes(y)) if x == y => Verdict::Same,
            _ => Verdict::Differs,
        },
        (Ok(_), Err(_)) => Verdict::Gains,
        (Err(_), Ok(_)) => Verdict::Loses,
        (Err(_), Err(_)) => Verdict::BothRefuse,
    }
}

fn compare(args: &[String]) -> Result<(), String> {
    let mut policy = Policy::REGISTRY;
    let mut against = Policy::GENERAL;
    let mut repeat = 3usize;
    let mut quick = false;
    let mut filter: Option<String> = None;
    let mut it = args.iter();
    while let Some(arg) = it.next() {
        let mut value = |name: &str| it.next().cloned().ok_or(format!("{name} needs a value"));
        match arg.as_str() {
            "--policy" => policy = Policy::parse(&value("--policy")?)?,
            "--against" => against = Policy::parse(&value("--against")?)?,
            "--repeat" => {
                repeat = value("--repeat")?
                    .parse()
                    .map_err(|_| "--repeat takes a count".to_string())?
            }
            "--quick" => quick = true,
            "--case" => filter = Some(value("--case")?),
            other => return Err(format!("unknown argument {other}\n{}", usage())),
        }
    }
    let t = tols();
    let cases: Vec<&Case> = CORPUS
        .iter()
        .filter(|case| !quick || case.quick)
        .filter(|case| filter.as_deref().is_none_or(|f| case.name.contains(f)))
        .collect();
    println!("policy `{policy}` against `{against}`, median of {repeat}");
    println!(
        "{:<26} {:>11} {:>11} {:>8}  {:<12} fast paths that answered",
        "case", "policy ms", "against ms", "speedup", "answers"
    );
    let mut failures = Vec::new();
    let mut log_speedup = 0.0;
    let mut timed = 0usize;
    for case in cases {
        let ours = run_case(case, policy, repeat, &t);
        let theirs = run_case(case, against, repeat, &t);
        let truth = case.truth.map(|truth| truth());
        let v = verdict(&ours, &theirs, truth.as_ref());
        let speedup = theirs.millis / ours.millis.max(1.0e-6);
        if matches!(v, Verdict::Same | Verdict::SameShape) {
            log_speedup += speedup.ln();
            timed += 1;
        }
        let taken: Vec<String> = ours
            .taken
            .iter()
            .map(|(id, n)| format!("{id}×{n}"))
            .collect();
        println!(
            "{:<26} {:>11.2} {:>11.2} {:>7.2}×  {:<12} {}",
            case.name,
            ours.millis,
            theirs.millis,
            speedup,
            v.word(),
            taken.join(", ")
        );
        if v.failed() {
            failures.push(format!(
                "{}: {} (policy {:?}, against {:?})",
                case.name,
                v.word(),
                ours.answer,
                theirs.answer
            ));
        }
    }
    if timed > 0 {
        println!(
            "geometric mean speedup over {timed} agreeing cases: {:.2}×",
            (log_speedup / timed as f64).exp()
        );
    }
    if failures.is_empty() {
        Ok(())
    } else {
        Err(format!("fast paths disagree:\n  {}", failures.join("\n  ")))
    }
}

// ---------------------------------------------------------------------
// The corpus: small solids that reach the registered fast paths and the
// general algorithm alike.
// ---------------------------------------------------------------------

const CORPUS: &[Case] = &[
    Case {
        name: "box-cut-cylinder",
        quick: true,
        run: box_cut_cylinder,
        truth: Some(|| Truth::Measures {
            volume: 32.0 - TAU,
            area: Some(64.0 + TAU),
        }),
    },
    Case {
        name: "boxes-fuse",
        quick: true,
        run: boxes_fuse,
        truth: Some(|| Truth::Measures {
            volume: 21.75,
            area: None,
        }),
    },
    Case {
        name: "cylinder-common-sphere",
        quick: true,
        run: cylinder_common_sphere,
        truth: Some(|| Truth::Measures {
            volume: 4.0 / 3.0 * PI * (1.6f64.powi(3) - (1.6f64 * 1.6 - 1.0).powf(1.5)),
            area: None,
        }),
    },
    Case {
        name: "cylinder-off-axis-sphere",
        quick: true,
        run: cylinder_off_axis_sphere,
        truth: Some(|| ball_column_truth(2.0, &[&rod_outline])),
    },
    Case {
        name: "bowed-prism-sphere",
        quick: true,
        run: bowed_prism_sphere,
        truth: Some(bowed_prism_truth),
    },
    Case {
        name: "barrel-cross-bore",
        quick: true,
        run: barrel_cross_bore,
        truth: Some(barrel_bore_truth),
    },
    Case {
        name: "thread-core",
        quick: true,
        run: thread_core,
        // The profile's moment about the axis within the core, by the angle.
        truth: Some(|| Truth::Measures {
            volume: 2.0 * TAU * (1.2 - 0.7 / 24.0),
            area: None,
        }),
    },
    Case {
        name: "thread-within-a-block",
        quick: true,
        run: thread_within_a_block,
        // The profile's moment about the axis, by the angle.
        truth: Some(|| Truth::Measures {
            volume: 2.0 * TAU * 28.0 / 15.0,
            area: None,
        }),
    },
    Case {
        name: "boxes-apart-fuse",
        quick: true,
        run: boxes_apart_fuse,
        truth: Some(|| Truth::Measures {
            volume: 2.0,
            area: Some(12.0),
        }),
    },
    Case {
        name: "rod-meets-itself",
        quick: true,
        run: rod_meets_itself,
        truth: Some(|| Truth::Measures {
            volume: 4.0 * PI * 5.0,
            area: Some(2.0 * 4.0 * PI + 4.0 * PI * 5.0),
        }),
    },
    Case {
        name: "box-inside-box-cut",
        quick: true,
        run: box_inside_box_cut,
        truth: Some(|| Truth::Measures {
            volume: 56.0,
            area: Some(96.0 + 24.0),
        }),
    },
    Case {
        name: "plate-9-holes",
        quick: true,
        run: plate_9_holes,
        truth: Some(|| plate_truth(3)),
    },
    Case {
        name: "plate-25-holes",
        quick: false,
        run: plate_25_holes,
        truth: Some(|| plate_truth(5)),
    },
    Case {
        name: "plate-100-holes",
        quick: false,
        run: plate_100_holes,
        truth: Some(|| plate_truth(10)),
    },
    Case {
        name: "spline-box-cut-cylinder",
        quick: true,
        run: spline_box_cut_cylinder,
        truth: Some(|| Truth::Measures {
            volume: 32.0 - TAU,
            area: Some(64.0 + TAU),
        }),
    },
    Case {
        name: "spline-box-measure",
        quick: true,
        run: spline_box_measure,
        truth: Some(|| Truth::Measures {
            volume: 11.25,
            area: Some(31.5),
        }),
    },
    Case {
        name: "torus-classify",
        quick: true,
        run: torus_classify,
        truth: Some(torus_truth),
    },
    Case {
        name: "octahedron-all-edges",
        quick: true,
        run: octahedron_all_edges,
        truth: Some(octahedron_truth),
    },
    Case {
        name: "rounds-offset-past-closing",
        quick: true,
        run: rounds_offset_past_closing,
        truth: Some(|| Truth::Measures {
            volume: 7.0 * 5.0 * 3.0,
            area: Some(2.0 * (35.0 + 21.0 + 15.0)),
        }),
    },
    Case {
        name: "box-fillet-edges",
        quick: true,
        run: box_fillet_edges,
        truth: Some(|| Truth::Measures {
            volume: 24.0 - 4.0 * (1.0 - PI / 4.0) * 0.25 * 2.0,
            area: None,
        }),
    },
    Case {
        name: "round-onto-round",
        quick: true,
        run: round_onto_round,
        truth: Some(|| Truth::Measures {
            volume: 4.0 * (109.0 + (1.0 - PI / 4.0) * (1.8 * 1.8 - 1.2 * 1.2)),
            area: None,
        }),
    },
    Case {
        name: "narrow-round-last",
        quick: false,
        run: narrow_round_last,
        truth: Some(|| held(&CROWNED_BAR_POINTS)),
    },
    Case {
        name: "obround-post-chamfer",
        quick: false,
        run: obround_post_chamfer,
        truth: Some(|| held(&OBROUND_POST_POINTS)),
    },
    Case {
        name: "eave-onto-a-rim",
        quick: true,
        run: eave_onto_a_rim,
        truth: Some(|| held(&EAVE_POINTS)),
    },
    Case {
        name: "rounds-at-a-leaning-wall",
        quick: false,
        run: rounds_at_a_leaning_wall,
        truth: Some(|| held(&leaning_wall_points())),
    },
    Case {
        name: "round-over-a-torus-seam-crossing",
        quick: true,
        run: round_over_a_torus_seam_crossing,
        truth: Some(|| held(&torus_rod_points())),
    },
    Case {
        name: "l-prism-all-edges",
        quick: true,
        run: l_prism_all_edges,
        truth: Some(l_prism_all_edges_truth),
    },
    Case {
        name: "fillet-swallows-a-hole",
        quick: true,
        run: fillet_swallows_a_hole,
        truth: Some(|| Truth::Measures {
            volume: 480.0 - 10.0 * 4.0 * (1.0 - PI / 4.0),
            area: None,
        }),
    },
    Case {
        name: "round-past-a-chamfer",
        quick: true,
        run: round_past_a_chamfer,
        truth: Some(round_past_a_chamfer_truth),
    },
    Case {
        name: "delete-a-flat",
        quick: true,
        run: delete_a_flat,
        truth: Some(|| Truth::Measures {
            volume: PI * 25.0 * 8.0,
            area: Some(PI * (2.0 * 25.0 + 10.0 * 8.0)),
        }),
    },
    Case {
        name: "fillet-turns-over",
        quick: false,
        run: fillet_turns_over,
        // Half a turn about the x axis at z = 10 swaps solid and air.
        truth: Some(|| Truth::Measures {
            volume: 4000.0,
            area: None,
        }),
    },
    Case {
        name: "rounded-box-rim",
        quick: true,
        run: rounded_box_rim,
        truth: Some(|| rim_round_truth(9.0, 7.0, 5.0, 1.6, 0.7)),
    },
    Case {
        name: "rounded-box-rim-ball",
        quick: true,
        run: rounded_box_rim_ball,
        truth: Some(|| rim_round_truth(9.0, 7.0, 5.0, 0.8, 0.8)),
    },
    Case {
        name: "rounded-box-shell",
        quick: true,
        run: rounded_box_shell,
        truth: Some(|| shelled_round_truth(10.0, 8.0, 6.0, 1.2, 0.5)),
    },
    Case {
        name: "cylinder-shell-open",
        quick: true,
        run: cylinder_shell_open,
        truth: Some(|| Truth::Measures {
            volume: PI * (9.0 * 5.0 - 2.4 * 2.4 * 4.4),
            area: None,
        }),
    },
    Case {
        name: "frustum-shell-open",
        quick: true,
        run: frustum_shell_open,
        truth: None,
    },
    Case {
        name: "puck-shell-closed",
        quick: true,
        run: puck_shell_closed,
        truth: Some(puck_truth),
    },
    Case {
        name: "box-shell-closed",
        quick: true,
        run: box_shell_closed,
        truth: Some(|| Truth::Measures {
            volume: 7.5,
            area: Some(2.0 * (6.0 + 5.0 + 7.5) + 2.0 * (3.75 + 3.0 + 5.0)),
        }),
    },
    Case {
        name: "drilled-plate-offset",
        quick: true,
        run: drilled_plate_offset,
        truth: None,
    },
    Case {
        name: "boss-offset",
        quick: true,
        run: boss_offset,
        truth: None,
    },
    Case {
        name: "cone-offset",
        quick: true,
        run: cone_offset,
        truth: None,
    },
    Case {
        name: "box-offset",
        quick: true,
        run: box_offset,
        truth: Some(|| Truth::Measures {
            volume: 24.0 + 52.0 * 0.5 + PI / 4.0 * 36.0 * 0.25 + 4.0 / 3.0 * PI * 0.125,
            area: None,
        }),
    },
    Case {
        name: "shell-through-step",
        quick: true,
        run: shell_through_step,
        truth: Some(|| shelled_round_truth(9.0, 7.0, 5.0, 1.0, 0.6)),
    },
];

/// A plane point and its velocity.
type Moving = ([f64; 2], [f64; 2]);

/// The part of a ball about the origin inside an upright column through it:
/// the chord height over the column's section, turned by Green's theorem into
/// one integral round the outline, whose pieces run over `[0, 1]`.
fn ball_column_truth(radius: f64, outline: &[&dyn Fn(f64) -> Moving]) -> Truth {
    const STEPS: usize = 2000;
    let density = |([x, y], [dx, dy]): Moving| {
        let square = x * x + y * y;
        let within = 2.0 / 3.0 * (radius.powi(3) - (radius * radius - square).powf(1.5));
        within * (x * dy - y * dx) / square
    };
    let simpson = |piece: &dyn Fn(f64) -> Moving| {
        let sum: f64 = (0..=STEPS)
            .map(|k| {
                let weight = match k {
                    0 | STEPS => 1.0,
                    _ if k % 2 == 1 => 4.0,
                    _ => 2.0,
                };
                weight * density(piece(k as f64 / STEPS as f64))
            })
            .sum();
        sum / (3.0 * STEPS as f64)
    };
    Truth::Measures {
        volume: outline.iter().map(|piece| simpson(*piece)).sum(),
        area: None,
    }
}

/// The outline of `cylinder_off_axis_sphere`'s cylinder.
fn rod_outline(s: f64) -> Moving {
    let (sin, cos) = (TAU * s).sin_cos();
    ([0.6 + cos, 0.2 + sin], [-TAU * sin, TAU * cos])
}

fn bowed_prism_truth() -> Truth {
    let side = |a: [f64; 2], b: [f64; 2]| {
        let way = [b[0] - a[0], b[1] - a[1]];
        move |s: f64| ([a[0] + way[0] * s, a[1] + way[1] * s], way)
    };
    let bow = |s: f64| {
        (
            [1.3 - 2.0 * s, 1.2 + 2.0 * s * (1.0 - s)],
            [-2.0, 2.0 - 4.0 * s],
        )
    };
    ball_column_truth(
        3.0,
        &[
            &side([-0.7, -0.8], [1.3, -0.8]),
            &side([1.3, -0.8], [1.3, 1.2]),
            &bow,
            &side([-0.7, 1.2], [-0.7, -0.8]),
        ],
    )
}

/// How deep the barrel reaches along the bore from `x = 0`, over the bore's
/// disc: spokes evenly, and Simpson's rule out along each.
fn barrel_bore_truth() -> Truth {
    const STEPS: usize = 400;
    let mut volume = 0.0;
    for i in 0..=STEPS {
        let r = i as f64 / STEPS as f64;
        let weight = match i {
            0 | STEPS => 1.0,
            _ if i % 2 == 1 => 4.0,
            _ => 2.0,
        };
        for k in 0..STEPS {
            let (sin, cos) = (TAU * k as f64 / STEPS as f64).sin_cos();
            let (y, s) = (0.7 + r * cos, (5.0 + r * sin) / 9.0);
            let radius = 5.5 + 2.0 * s * (1.0 - s);
            volume += weight * (radius * radius - y * y).sqrt() * r;
        }
    }
    Truth::Measures {
        volume: volume * TAU / (3 * STEPS * STEPS) as f64,
        area: None,
    }
}

fn plate_truth(side: usize) -> Truth {
    let (s, r, h) = (2.0, 0.6, 2.0);
    let w = side as f64 * s;
    let n = (side * side) as f64;
    Truth::Measures {
        volume: (w * w - n * PI * r * r) * h,
        area: Some(2.0 * (w * w - n * PI * r * r) + 4.0 * w * h + n * TAU * r * h),
    }
}

fn torus_truth() -> Truth {
    let mut classes = Vec::new();
    for i in 0..12 {
        for j in 0..12 {
            for k in 0..4 {
                let (x, y, z) = (
                    -4.3 + 0.71 * i as f64,
                    -4.1 + 0.69 * j as f64,
                    -1.3 + 0.83 * k as f64,
                );
                let ring = (x * x + y * y).sqrt() - 3.0;
                let class = if ring * ring + z * z < 1.0 {
                    ocad_topoalgo::PointClass::Inside
                } else {
                    ocad_topoalgo::PointClass::Outside
                };
                classes.push(class as u8);
            }
        }
    }
    Truth::Classes(classes)
}

/// The protocol's closed form for a `w × d × h` box with upright edges
/// rounded by `rho`, shelled `t` thick open at its top.
fn shelled_round_truth(w: f64, d: f64, h: f64, rho: f64, t: f64) -> Truth {
    let measure = |w: f64, d: f64, c: f64| {
        let c = c.max(0.0);
        (w * d - (4.0 - PI) * c * c, 2.0 * (w + d) - (8.0 - TAU) * c)
    };
    let (ao, lo) = measure(w, d, rho);
    let (ai, li) = measure(w - 2.0 * t, d - 2.0 * t, rho - t);
    Truth::Measures {
        volume: ao * h - ai * (h - t),
        area: Some(ao + lo * h + (ao - ai) + li * (h - t) + ai),
    }
}

/// The puck of `puck_shell_closed` less its cavity, the puck shrunk by the
/// wall with its rims closed to sharp corners (Pappus on the section).
fn puck_truth() -> Truth {
    let (rad, h, round, t) = (5.0f64, 4.0f64, 0.9f64, 1.4f64);
    let c = rad - round;
    // Each rounded rim takes the square corner less the quarter disc kept.
    let square = PI * round * (rad * rad - c * c);
    let quarter = 2.0 * PI * (PI * round * round / 4.0) * (c + 4.0 * round / (3.0 * PI));
    let base_volume = PI * rad * rad * h - 2.0 * (square - quarter);
    let band = TAU * round * (c * FRAC_PI_2 + round);
    let base_area = 2.0 * PI * c * c + TAU * rad * (h - 2.0 * round) + 2.0 * band;
    let (vr, vh) = (rad - t, h - 2.0 * t);
    Truth::Measures {
        volume: base_volume - PI * vr * vr * vh,
        area: Some(base_area + TAU * vr * vh + 2.0 * PI * vr * vr),
    }
}

fn built<T, E: std::fmt::Debug>(r: Result<T, E>) -> Result<T, String> {
    r.map_err(|e| format!("{e:?}"))
}

fn placed(body: &Body, at: [f64; 3]) -> Body {
    ocad_build::transformed_body(
        body,
        &Rigid3::new(Matrix3::identity(), Vector3::new(at[0], at[1], at[2])),
    )
}

fn block(at: [f64; 3], size: [f64; 3]) -> Result<Body, String> {
    built(ocad_build::prim::box_solid(at, size[0], size[1], size[2]))
}

fn rod(at: [f64; 3], radius: f64, height: f64) -> Result<Body, String> {
    Ok(placed(
        &built(ocad_build::prim::cylinder_solid(radius, height))?,
        at,
    ))
}

fn boolean(op: BoolOp, a: &Body, b: &Body, t: &Tolerances) -> Result<Answer, String> {
    built(ocad_modeling::boolean_with_builder(op, a, b, t)).map(Answer::Body)
}

fn box_cut_cylinder(t: &Tolerances) -> Result<Answer, String> {
    let a = block([0.0; 3], [4.0, 4.0, 2.0])?;
    boolean(BoolOp::Cut, &a, &rod([2.0, 2.0, -1.0], 1.0, 4.0)?, t)
}

fn boxes_fuse(t: &Tolerances) -> Result<Answer, String> {
    let a = block([0.0; 3], [3.0, 2.0, 2.0])?;
    let b = block([1.5, 1.0, 0.5], [3.0, 2.0, 2.0])?;
    boolean(BoolOp::Fuse, &a, &b, t)
}

fn cylinder_common_sphere(t: &Tolerances) -> Result<Answer, String> {
    let a = rod([0.0, 0.0, -2.0], 1.0, 4.0)?;
    let b = built(ocad_build::prim::sphere_solid(1.6))?;
    boolean(BoolOp::Common, &a, &b, t)
}

fn cylinder_off_axis_sphere(t: &Tolerances) -> Result<Answer, String> {
    let a = rod([0.6, 0.2, -4.0], 1.0, 8.0)?;
    let b = built(ocad_build::prim::sphere_solid(2.0))?;
    boolean(BoolOp::Common, &a, &b, t)
}

/// A prism whose fourth wall is a parabola's, in a ball about the origin.
fn bowed_prism_sphere(t: &Tolerances) -> Result<Answer, String> {
    let poles = [(1.3, 1.2), (0.3, 2.2), (-0.7, 1.2)].map(|(x, y)| Vector4::new(x, y, 0.0, 1.0));
    let bow = built(ocad_geom::BSplineCurve::try_new(
        2,
        vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
        poles.to_vec(),
    ))?;
    let prism = extruded(
        vec![vec![
            segment([-0.7, -0.8], [1.3, -0.8])?,
            segment([1.3, -0.8], [1.3, 1.2])?,
            Curve2::Spline(bow),
            segment([-0.7, 1.2], [-0.7, -0.8])?,
        ]],
        8.0,
        t,
    )?;
    let ball = built(ocad_build::prim::sphere_solid(3.0))?;
    boolean(BoolOp::Common, &placed(&prism, [0.0, 0.0, -4.0]), &ball, t)
}

/// What a bore across a barrel, beside its axis, takes from one half of it.
fn barrel_cross_bore(t: &Tolerances) -> Result<Answer, String> {
    let poles = [(5.5, 0.0), (6.5, 4.5), (5.5, 9.0)].map(|(x, z)| Vector4::new(x, z, 0.0, 1.0));
    let bow = built(ocad_geom::BSplineCurve::try_new(
        2,
        vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
        poles.to_vec(),
    ))?;
    let barrel = turned(
        vec![
            segment([0.0, 0.0], [5.5, 0.0])?,
            Curve2::Spline(bow),
            segment([5.5, 9.0], [0.0, 9.0])?,
            segment([0.0, 9.0], [0.0, 0.0])?,
        ],
        t,
    )?;
    let across = Matrix3::new(0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0);
    let tool = ocad_build::transformed_body(
        &built(ocad_build::prim::cylinder_solid(1.0, 9.0))?,
        &Rigid3::new(across, Vector3::new(0.0, 0.7, 5.0)),
    );
    boolean(BoolOp::Common, &barrel, &tool, t)
}

/// Two turns of a thread.
fn thread_of_two_turns(t: &Tolerances) -> Result<Body, String> {
    let corners = [[3.0, 0.0], [4.0, 0.35], [4.0, 0.55], [3.0, 0.9]];
    let outline = (0..4)
        .map(|k| segment(corners[k], corners[(k + 1) % 4]))
        .collect::<Result<Vec<_>, _>>()?;
    let plane = built(Plane::try_new(Point3::origin(), Vector3::x(), Vector3::z()))?;
    built(ocad_modeling::screw(
        &Profile::new(plane, vec![outline]),
        Point3::origin(),
        Vector3::z(),
        1.25 / TAU,
        2.0 * TAU,
        t,
    ))
}

/// What a cylinder about its axis takes of two turns of a thread.
fn thread_core(t: &Tolerances) -> Result<Answer, String> {
    let thread = thread_of_two_turns(t)?;
    let core = built(ocad_build::prim::cylinder_solid(3.5, 6.0))?;
    boolean(BoolOp::Common, &thread, &placed(&core, [0.0, 0.0, -1.0]), t)
}

/// What a block that holds a thread whole has in common with it.
fn thread_within_a_block(t: &Tolerances) -> Result<Answer, String> {
    let around = block([-5.0, -5.0, -1.0], [10.0, 10.0, 6.0])?;
    boolean(BoolOp::Common, &around, &thread_of_two_turns(t)?, t)
}

fn boxes_apart_fuse(t: &Tolerances) -> Result<Answer, String> {
    let a = block([0.0; 3], [1.0, 1.0, 1.0])?;
    let b = block([3.0, 0.0, 0.0], [1.0, 1.0, 1.0])?;
    boolean(BoolOp::Fuse, &a, &b, t)
}

fn rod_meets_itself(t: &Tolerances) -> Result<Answer, String> {
    let rod = built(ocad_build::prim::cylinder_solid(2.0, 5.0))?;
    boolean(BoolOp::Common, &rod, &rod, t)
}

fn box_inside_box_cut(t: &Tolerances) -> Result<Answer, String> {
    let a = block([0.0; 3], [4.0, 4.0, 4.0])?;
    let b = block([1.0, 1.0, 1.0], [2.0, 2.0, 2.0])?;
    boolean(BoolOp::Cut, &a, &b, t)
}

/// A plate drilled by a grid of holes, cut as the adapter's
/// `difference_all` does: the tools proved apart cut as one, else one by
/// one.
fn plate_with_holes(side: usize, t: &Tolerances) -> Result<Answer, String> {
    let (s, r, h) = (2.0, 0.6, 2.0);
    let plate = block([0.0; 3], [side as f64 * s, side as f64 * s, h])?;
    let mut tools = Vec::new();
    for i in 0..side {
        for j in 0..side {
            tools.push(rod(
                [(i as f64 + 0.5) * s, (j as f64 + 0.5) * s, -1.0],
                r,
                h + 2.0,
            )?);
        }
    }
    let refs: Vec<&Body> = tools.iter().collect();
    if let Some(body) = fast_path::attempt(PathId::DisjointTools, || {
        let fused = ocad_modeling::fuse_disjoint(&refs, t).ok()??;
        ocad_modeling::boolean_with_builder(BoolOp::Cut, &plate, &fused, t).ok()
    }) {
        return Ok(Answer::Body(body));
    }
    let mut result = plate;
    for tool in &tools {
        result = built(ocad_modeling::boolean_with_builder(
            BoolOp::Cut,
            &result,
            tool,
            t,
        ))?;
    }
    Ok(Answer::Body(result))
}

fn plate_9_holes(t: &Tolerances) -> Result<Answer, String> {
    plate_with_holes(3, t)
}

fn plate_25_holes(t: &Tolerances) -> Result<Answer, String> {
    plate_with_holes(5, t)
}

fn plate_100_holes(t: &Tolerances) -> Result<Answer, String> {
    plate_with_holes(10, t)
}

/// A box whose plane faces are recast as the bilinear spline patches they
/// span, parameters kept.
fn spline_box(at: [f64; 3], size: [f64; 3]) -> Result<Body, String> {
    let mut body = block(at, size)?;
    for index in 0..body.topo().len_faces() as u32 {
        let face = FaceId(index);
        let geometry = built(body.face(face))?;
        let Surface::Plane(plane) = &geometry.surface else {
            continue;
        };
        let (mut lo, mut hi) = (
            Point2::new(f64::INFINITY, f64::INFINITY),
            Point2::new(f64::NEG_INFINITY, f64::NEG_INFINITY),
        );
        for loop_ in body.topo().face_loops(face).unwrap_or_default() {
            for use_ in &loop_.uses {
                for vertex in [
                    body.topo().edge_start(use_.edge),
                    body.topo().edge_end(use_.edge),
                ]
                .into_iter()
                .flatten()
                {
                    let d = built(body.point(vertex))? - plane.origin();
                    let uv = Point2::new(d.dot(&plane.u_dir()), d.dot(&plane.v_dir()));
                    lo = lo.inf(&uv);
                    hi = hi.sup(&uv);
                }
            }
        }
        let pad = 0.25 * (hi - lo).norm().max(1.0);
        let spline = built(ocad_geom::convert_surface::plane_to_bspline(
            plane,
            lo.x - pad,
            hi.x + pad,
            lo.y - pad,
            hi.y + pad,
        ))?;
        built(body.set_face_surface(face, Surface::Spline(spline)))?;
    }
    Ok(body)
}

fn spline_box_cut_cylinder(t: &Tolerances) -> Result<Answer, String> {
    let a = spline_box([0.0; 3], [4.0, 4.0, 2.0])?;
    boolean(BoolOp::Cut, &a, &rod([2.0, 2.0, -1.0], 1.0, 4.0)?, t)
}

fn spline_box_measure(_: &Tolerances) -> Result<Answer, String> {
    spline_box([0.5, -1.0, 2.0], [3.0, 2.5, 1.5]).map(Answer::Body)
}

fn torus_classify(t: &Tolerances) -> Result<Answer, String> {
    let torus = built(ocad_build::prim::torus_solid(3.0, 1.0))?;
    let mut classes = Vec::new();
    for i in 0..12 {
        for j in 0..12 {
            for k in 0..4 {
                let p = Point3::new(
                    -4.3 + 0.71 * i as f64,
                    -4.1 + 0.69 * j as f64,
                    -1.3 + 0.83 * k as f64,
                );
                let class = built(ocad_topoalgo::classify_point(&torus, SolidId(0), p, t))?;
                classes.push(class as u8);
            }
        }
    }
    Ok(Answer::Classes(classes))
}

/// How far the octahedron's corners stand out, and its ball.
const OCTAHEDRON: [f64; 2] = [10.0, 1.5];

/// Four edges meet at every corner.
fn octahedron_all_edges(t: &Tolerances) -> Result<Answer, String> {
    let [out, radius] = OCTAHEDRON;
    let half = block([-100.0, -100.0, -200.0], [200.0, 200.0, 200.0])?;
    let mut body: Option<Body> = None;
    for k in 0..8 {
        let sign = |bit: u32| if k & bit == 0 { 1.0 } else { -1.0 };
        let normal = Vector3::new(sign(1), sign(2), sign(4)).normalize();
        let turn = nalgebra::Rotation3::rotation_between(&Vector3::z(), &normal)
            .ok_or("no turn to the face")?;
        let motion = ocad_math::Rigid3::new(turn.into_inner(), normal * out / 3.0_f64.sqrt());
        let half = ocad_build::transformed_body(&half, &motion);
        body = Some(match body {
            None => half,
            Some(body) => built(ocad_modeling::boolean_with_builder(
                BoolOp::Common,
                &body,
                &half,
                t,
            ))?,
        });
    }
    let body = body.ok_or("no faces")?;
    let every: Vec<_> = (0..body.topo().len_edges() as u32).map(EdgeId).collect();
    built(ocad_modeling::fillet(&body, &every, radius, t)).map(Answer::Body)
}

/// Steiner's formula over the octahedron the ball's centre reaches.
fn octahedron_truth() -> Truth {
    let [out, r] = OCTAHEDRON;
    let a = out - r * 3.0_f64.sqrt();
    let edge = a * 2.0_f64.sqrt();
    let turn = PI - (-1.0_f64 / 3.0).acos();
    let area = 2.0 * 3.0_f64.sqrt() * edge * edge;
    let bend = 6.0 * edge * turn;
    Truth::Measures {
        volume: 4.0 / 3.0 * a.powi(3) + area * r + bend * r * r + 4.0 / 3.0 * PI * r.powi(3),
        area: Some(area + 2.0 * bend * r + 4.0 * PI * r * r),
    }
}

/// The edge of `body` through a point, rounded by `r`.
fn round_at(body: &Body, at: [f64; 3], r: f64, t: &Tolerances) -> Result<Body, String> {
    let edge = ocad_topoalgo::edge_at(body, Point3::from(at), 1.0e-6)
        .map_err(|error| error.to_string())?
        .ok_or("no edge there")?;
    built(ocad_modeling::fillet(body, &[edge], r, t))
}

/// An L prism, 4 high, its concave corner at (7, 6).
fn l_prism(t: &Tolerances) -> Result<Body, String> {
    let corners = [
        [0.0, 0.0],
        [10.0, 0.0],
        [10.0, 6.0],
        [7.0, 6.0],
        [7.0, 13.0],
        [0.0, 13.0],
    ];
    let side = |k: usize| {
        let (a, b) = (Point2::from(corners[k]), Point2::from(corners[(k + 1) % 6]));
        Ok(Curve2::Trimmed(Box::new(TrimmedCurve2 {
            basis: Curve2::Line(built(Line2::try_new(a, b - a))?),
            u1: 0.0,
            u2: (b - a).norm(),
            sense: true,
        })))
    };
    let outline = (0..6).map(side).collect::<Result<_, String>>()?;
    let plane = built(Plane::try_new(Point3::origin(), Vector3::x(), Vector3::y()))?;
    let options = ocad_modeling::ExtrudeOptions::default();
    let profile = Profile::new(plane, vec![outline]);
    built(ocad_modeling::extrude(
        &profile,
        Vector3::z(),
        4.0,
        &options,
        t,
    ))
}

/// Its step of 3 taken up by a concave round of 1.8 and a convex one of 1.2.
fn round_onto_round(t: &Tolerances) -> Result<Answer, String> {
    let one = round_at(&l_prism(t)?, [7.0, 6.0, 2.0], 1.8, t)?;
    round_at(&one, [10.0, 6.0, 2.0], 1.2, t).map(Answer::Body)
}

/// Whether each of the points lies in the solid.
fn held(points: &[([f64; 3], bool)]) -> Truth {
    let class = |(_, inside): &([f64; 3], bool)| {
        if *inside {
            ocad_topoalgo::PointClass::Inside as u8
        } else {
            ocad_topoalgo::PointClass::Outside as u8
        }
    };
    Truth::Classes(points.iter().map(class).collect())
}

fn classes(body: &Body, points: &[([f64; 3], bool)], t: &Tolerances) -> Result<Answer, String> {
    let class = |(at, _): &([f64; 3], bool)| {
        let class = ocad_topoalgo::classify_point(body, SolidId(0), Point3::from(*at), t);
        built(class).map(|class| class as u8)
    };
    let classes: Result<_, String> = points.iter().map(class).collect();
    classes.map(Answer::Classes)
}

/// A few hundredths on either side of the middle of the chamfer's section,
/// beside the post and at its outer end.
const OBROUND_POST_POINTS: [([f64; 3], bool); 6] = [
    ([6.09, 1.78, 19.25], true),
    ([6.09, 1.82, 19.31], false),
    ([6.09, -1.78, 19.25], true),
    ([6.09, -1.82, 19.31], false),
    ([10.73, 0.0, 17.14], true),
    ([10.78, 0.0, 17.19], false),
];

/// An obround post on a ball of 20, its foot chamfered by 0.6.
fn obround_post_chamfer(t: &Tolerances) -> Result<Answer, String> {
    let outline = vec![
        segment([3.0, -1.5], [9.0, -1.5])?,
        arc([9.0, 0.0], 1.5, -FRAC_PI_2, PI)?,
        segment([9.0, 1.5], [3.0, 1.5])?,
        arc([3.0, 0.0], 1.5, FRAC_PI_2, PI)?,
    ];
    let post = extruded(vec![outline], 30.0, t)?;
    let ball = built(ocad_build::prim::sphere_solid(20.0))?;
    let solid = ocad_modeling::boolean_with_builder(BoolOp::Fuse, &ball, &post, t);
    let solid = built(solid)?;
    let foot = Point3::new(6.0, 1.5, (400.0_f64 - 36.0 - 2.25).sqrt());
    let edge = built(ocad_topoalgo::edge_at(&solid, foot, 1.0e-6))?.ok_or("no edge there")?;
    let size = ocad_modeling::ChamferSpec::Symmetric(0.6);
    let made = built(ocad_modeling::chamfer(&solid, &[edge], size, t))?;
    classes(&made, &OBROUND_POST_POINTS, t)
}

/// A few hundredths on either side of the middle of the eave's round, under
/// the slab's long side and at its outer end.
const EAVE_POINTS: [([f64; 3], bool); 6] = [
    ([4.0, -2.18, 2.84], true),
    ([4.0, -2.23, 2.79], false),
    ([4.0, 2.18, 2.84], true),
    ([4.0, 2.23, 2.79], false),
    ([10.18, 0.0, 2.84], true),
    ([10.23, 0.0, 2.79], false),
];

/// An obround post under a slab that stands 0.9 past it, the slab's rim
/// rounded by 0.4 and then the eave by 0.7, which reaches onto that.
fn eave_onto_a_rim(t: &Tolerances) -> Result<Answer, String> {
    let obround = |half: f64, z: f64, height: f64| {
        let outline = vec![
            segment([0.0, -half], [8.0, -half])?,
            arc([8.0, 0.0], half, -FRAC_PI_2, PI)?,
            segment([8.0, half], [0.0, half])?,
            arc([0.0, 0.0], half, FRAC_PI_2, PI)?,
        ];
        Ok::<_, String>(placed(&extruded(vec![outline], height, t)?, [0.0, 0.0, z]))
    };
    let (post, slab) = (obround(2.0, 0.0, 4.0)?, obround(2.9, 3.0, 2.0)?);
    let solid = ocad_modeling::boolean_with_builder(BoolOp::Fuse, &post, &slab, t);
    let rimmed = round_at(&built(solid)?, [4.0, -2.9, 3.0], 0.4, t)?;
    let made = round_at(&rimmed, [4.0, -2.0, 3.0], 0.7, t)?;
    classes(&made, &EAVE_POINTS, t)
}

/// A thousandth on either side of the middle of a round of 0.15 above and
/// below a rod, across the torus's tube. There the ball touches the tube's
/// circle and a line of the rod.
fn torus_rod_points() -> Vec<([f64; 3], bool)> {
    let (ball, far): (f64, f64) = (0.15, 1.15);
    let mut points = Vec::new();
    for (height, to_rod) in [(0.8_f64, -1.0), (-0.1, 1.0)] {
        let along = (far * far - height * height).sqrt();
        let way = Vector2::new(-along / far, -height / far + to_rod).normalize();
        for (reach, inside) in [(ball + 1.0e-3, true), (ball - 1.0e-3, false)] {
            let p = Vector2::new(3.0 + along, height) + way * reach;
            points.push(([p.x, 0.0, p.y], inside));
        }
    }
    points
}

/// A rod of 0.3 that stands out of a torus, its axis 0.35 above the middle
/// plane. The round between them covers the point where the seams cross.
fn round_over_a_torus_seam_crossing(t: &Tolerances) -> Result<Answer, String> {
    let torus = built(ocad_build::prim::torus_solid(3.0, 1.0))?;
    let rod = built(ocad_build::prim::cylinder_solid(0.3, 3.5))?;
    let along = Matrix3::from_columns(&[Vector3::y(), Vector3::z(), Vector3::x()]);
    let at = Vector3::new(2.5, 0.0, 0.35);
    let rod = ocad_build::transformed_body(&rod, &Rigid3::new(along, at));
    let solid = ocad_modeling::boolean_with_builder(BoolOp::Fuse, &torus, &rod, t);
    let (y, z) = (0.3 * 0.3_f64.cos(), 0.35 + 0.3 * 0.3_f64.sin());
    let reach = 3.0 + (1.0 - z * z).sqrt();
    let foot = [(reach * reach - y * y).sqrt(), y, z];
    let made = round_at(&built(solid)?, foot, 0.15, t)?;
    classes(&made, &torus_rod_points(), t)
}

/// The slope, back from its foot, of a wall with a hole of radius 2 half sunk
/// in it. The hole runs along the wall, its axis 1 before it.
const LEANING: f64 = 0.14;

/// The ways along that wall and out of it.
fn leaning_ways() -> [Vector3<f64>; 2] {
    [[0.0, LEANING, 1.0], [0.0, -1.0, LEANING]].map(|way| Vector3::from(way).normalize())
}

/// A few hundredths on either side of the middle of each round of 0.8, by the
/// ball that touches the floor and the wall or the hole.
fn leaning_wall_points() -> Vec<([f64; 3], bool)> {
    let [up, out] = leaning_ways();
    let ball = |foot: Vector3<f64>, way: Vector3<f64>| {
        let center = foot + up * ((0.8 - foot.z) / up.z);
        let past = (way - Vector3::z()).normalize();
        [(0.77, true), (0.83, false)].map(|(far, solid)| ((center + past * far).into(), solid))
    };
    let mut points = Vec::new();
    points.extend(ball(out * 3.8, -out));
    for x in [-6.0, 6.0] {
        points.extend(ball(Vector3::x() * x + out * 0.8, -out));
    }
    points
}

/// Both the wall's and the hole's edges on the floor rounded by 0.8.
fn rounds_at_a_leaning_wall(t: &Tolerances) -> Result<Answer, String> {
    let drawn = |plane: Plane, outline: Vec<Curve2>, height: f64| {
        let way = plane.normal();
        let profile = Profile::new(plane, vec![outline]);
        let options = ocad_modeling::ExtrudeOptions::default();
        built(ocad_modeling::extrude(&profile, way, height, &options, t))
    };
    let corners = [[-10.0, 0.0], [0.0, 0.0], [6.0 * LEANING, 6.0], [-10.0, 6.0]];
    let outline = (0..4)
        .map(|k| segment(corners[k], corners[(k + 1) % 4]))
        .collect::<Result<Vec<_>, _>>()?;
    let side = Plane::try_new(Point3::new(-10.0, 0.0, 0.0), Vector3::y(), Vector3::z());
    let wall = drawn(built(side)?, outline, 20.0)?;
    let [up, out] = leaning_ways();
    let end = Plane::try_new(Point3::from(out - up), Vector3::x(), -out);
    let hole = drawn(built(end)?, vec![arc([0.0, 0.0], 2.0, 0.0, TAU)?], 9.0)?;
    let body = ocad_modeling::boolean_with_builder(BoolOp::Cut, &wall, &hole, t);
    let body = built(body)?;
    let mut edges = Vec::new();
    for foot in [out * 3.0, Vector3::x() * -6.0, Vector3::x() * 6.0] {
        let at = Point3::from(foot - up * (foot.z / up.z));
        edges.push(built(ocad_topoalgo::edge_at(&body, at, 1.0e-6))?.ok_or("no edge there")?);
    }
    let made = built(ocad_modeling::fillet(&body, &edges, 0.8, t))?;
    classes(&made, &leaning_wall_points(), t)
}

/// Beside the crowned bar's rounds of 1, the side edges' and, where they run on
/// down it, the end's: what they take off, and what they leave.
const CROWNED_BAR_POINTS: [([f64; 3], bool); 7] = [
    ([7.0, 1.48, 5.05], false),
    ([7.0, -1.48, 5.05], false),
    ([13.98, 1.48, 1.0], false),
    ([13.98, -1.48, 1.0], false),
    ([13.5, 1.0, 1.0], true),
    ([13.5, -1.0, 1.0], true),
    ([13.7, 0.0, 5.0], true),
];

/// A bar whose top is a cylinder of 3, its end's top edge rounded by 0.8 and
/// then its side edges by 1, which does not fit in that.
fn narrow_round_last(t: &Tolerances) -> Result<Answer, String> {
    let high = 2.5 + 6.75_f64.sqrt();
    let turned = Rigid3::new(
        Matrix3::new(0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0),
        Vector3::new(-1.0, 0.0, 2.5),
    );
    let crown = ocad_build::transformed_body(&rod([0.0; 3], 3.0, 16.0)?, &turned);
    let post = block([0.0, -1.5, 0.0], [14.0, 3.0, 7.0])?;
    let top = built(ocad_modeling::boolean_with_builder(
        BoolOp::Common,
        &post,
        &crown,
        t,
    ))?;
    let foot = block([0.0, -1.5, 0.0], [14.0, 3.0, 2.5])?;
    let bar = built(ocad_modeling::boolean_with_builder(
        BoolOp::Fuse,
        &top,
        &foot,
        t,
    ))?;
    let bar = round_at(&bar, [14.0, 0.0, 5.5], 0.8, t)?;
    let sides = [1.5, -1.5].map(|y| {
        let edge = ocad_topoalgo::edge_at(&bar, Point3::new(7.0, y, high), 1.0e-6);
        built(edge)?.ok_or("no edge there".to_string())
    });
    let [one, two] = sides;
    let made = built(ocad_modeling::fillet(&bar, &[one?, two?], 1.0, t))?;
    classes(&made, &CROWNED_BAR_POINTS, t)
}

/// Every edge of it rounded.
fn l_prism_all_edges(t: &Tolerances) -> Result<Answer, String> {
    let body = l_prism(t)?;
    let every: Vec<EdgeId> = (0..body.topo().len_edges() as u32).map(EdgeId).collect();
    built(ocad_modeling::fillet(&body, &every, 0.8, t)).map(Answer::Body)
}

/// The prism the ball's centre keeps to, its concave corner filled, grown by
/// the ball: Steiner's formula.
fn l_prism_all_edges_truth() -> Truth {
    let r = 0.8;
    let fill = 2.0 * r;
    let (w, h) = (10.0 - 2.0 * r, 4.0 - 2.0 * r);
    let face = w * (6.0 - 2.0 * r) + (7.0 - 2.0 * r) * 7.0 + (1.0 - PI / 4.0) * fill * fill;
    let rim = 2.0 * (w + 13.0 - 2.0 * r) - 2.0 * fill + FRAC_PI_2 * fill;
    let skin = 2.0 * face + rim * h;
    let bend = FRAC_PI_2 * rim + PI * h;
    Truth::Measures {
        volume: face * h + skin * r + bend * r * r + 4.0 / 3.0 * PI * r.powi(3),
        area: Some(skin + 2.0 * bend * r + 4.0 * PI * r * r),
    }
}

fn fillet_swallows_a_hole(t: &Tolerances) -> Result<Answer, String> {
    let bar = block([0.0; 3], [8.0, 6.0, 10.0])?;
    let drill = rod([0.3, 0.3, -1.0], 0.2, 12.0)?;
    let drilled = built(ocad_modeling::boolean_with_builder(
        BoolOp::Cut,
        &bar,
        &drill,
        t,
    ))?;
    round_at(&drilled, [0.0, 0.0, 4.0], 2.0, t).map(Answer::Body)
}

/// One floor edge of a pocket whose corners have chamfers of 0.6 rounded by
/// 1.5, so that it runs on past them to the end walls.
fn round_past_a_chamfer(t: &Tolerances) -> Result<Answer, String> {
    let slab = block([0.0; 3], [30.0, 20.0, 10.0])?;
    let pocket = block([5.0, 5.0, 4.0], [20.0, 10.0, 7.0])?;
    let mut uprights = Vec::new();
    for at in [[5.0, 5.0], [25.0, 5.0], [25.0, 15.0], [5.0, 15.0]] {
        let at = Point3::new(at[0], at[1], 7.0);
        uprights.push(built(ocad_topoalgo::edge_at(&pocket, at, 1.0e-6))?.ok_or("no edge there")?);
    }
    let spec = ocad_modeling::ChamferSpec::Symmetric(0.6);
    let pocket = built(ocad_modeling::chamfer(&pocket, &uprights, spec, t))?;
    let body = built(ocad_modeling::boolean_with_builder(
        BoolOp::Cut,
        &slab,
        &pocket,
        t,
    ))?;
    round_at(&body, [15.0, 5.0, 4.0], 1.5, t).map(Answer::Body)
}

/// Its fill by slices at their depth from the side wall.
fn round_past_a_chamfer_truth() -> Truth {
    let (r, leg, steps) = (1.5_f64, 0.6, 200_000_u32);
    let slice = |k: u32| {
        let s = (f64::from(k) + 0.5) / f64::from(steps);
        let depth = r * s * s;
        let height = r - (2.0 * r * depth - depth * depth).sqrt();
        height * (20.0 - 2.0 * leg + 2.0 * depth.min(leg)) * 2.0 * r * s / f64::from(steps)
    };
    let fill: f64 = (0..steps).map(slice).sum();
    Truth::Measures {
        volume: 6000.0 - 6.0 * (200.0 - 2.0 * leg * leg) + fill,
        area: None,
    }
}

/// A rod of radius 5 with a flat at x = 4 taken off again.
fn delete_a_flat(t: &Tolerances) -> Result<Answer, String> {
    let side = block([4.0, -6.0, -1.0], [3.0, 12.0, 10.0])?;
    let rod = built(ocad_modeling::boolean_with_builder(
        BoolOp::Cut,
        &rod([0.0; 3], 5.0, 8.0)?,
        &side,
        t,
    ))?;
    let flat = built(ocad_topoalgo::face_at(
        &rod,
        Point3::new(4.0, 1.0, 4.0),
        1.0e-6,
        t,
    ))?
    .ok_or("no face there")?;
    built(ocad_modeling::delete_faces(&rod, &[flat], t)).map(Answer::Body)
}

/// The edge between a level top and a saddle, convex to where they touch and
/// concave from there.
fn fillet_turns_over(t: &Tolerances) -> Result<Answer, String> {
    let base = built(Plane::try_new(
        Point3::new(0.0, -10.0, 0.0),
        Vector3::x(),
        Vector3::y(),
    ))?;
    let knots = [0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
    let third = |k: u8, size: f64| f64::from(k) * size / 3.0;
    let height = |i, j| 10.0 + third(i, 10.0) * (third(j, 20.0) - 10.0) / 50.0;
    let heights: Vec<Vec<f64>> = (0..4)
        .map(|i| (0..4).map(|j| height(i, j)).collect())
        .collect();
    let saddle = built(ocad_modeling::height_field_block(
        &base,
        [10.0, 20.0],
        [&knots, &knots],
        &heights,
        t,
    ))?;
    let level = block([-10.0, -10.0, 0.0], [10.0, 20.0, 10.0])?;
    let body = built(ocad_modeling::boolean_with_builder(
        BoolOp::Fuse,
        &level,
        &saddle,
        t,
    ))?;
    let options = ocad_healing::HealingOptions::new(*t);
    let body = built(ocad_healing::unify_planar_faces(&body, &options))?.body;
    round_at(&body, [0.0, 3.0, 10.0], 1.0, t).map(Answer::Body)
}

fn box_fillet_edges(t: &Tolerances) -> Result<Answer, String> {
    let b = block([0.0; 3], [4.0, 3.0, 2.0])?;
    let upright: Vec<EdgeId> = (0..b.topo().len_edges() as u32)
        .map(EdgeId)
        .filter(|&e| {
            matches!(&b.edge(e).map(|g| g.curve.clone()), Ok(Curve3::Line(l)) if l.derivative().cross(&Vector3::z()).norm() < 1.0e-9)
        })
        .collect();
    built(ocad_modeling::fillet(&b, &upright, 0.5, t)).map(Answer::Body)
}

fn segment(a: [f64; 2], b: [f64; 2]) -> Result<Curve2, String> {
    let (a, b) = (Point2::from(a), Point2::from(b));
    Ok(Curve2::Trimmed(Box::new(TrimmedCurve2 {
        basis: Curve2::Line(built(Line2::try_new(a, b - a))?),
        u1: 0.0,
        u2: (b - a).norm(),
        sense: true,
    })))
}

fn arc(centre: [f64; 2], radius: f64, start: f64, sweep: f64) -> Result<Curve2, String> {
    let (u1, u2, sense) = if sweep > 0.0 {
        (start, start + sweep, true)
    } else {
        (start + sweep, start, false)
    };
    Ok(Curve2::Trimmed(Box::new(TrimmedCurve2 {
        basis: Curve2::Circle(built(Circle2::try_new(
            Point2::from(centre),
            Vector2::x(),
            None,
            radius,
        ))?),
        u1,
        u2,
        sense,
    })))
}

fn extruded(curves: Vec<Vec<Curve2>>, height: f64, t: &Tolerances) -> Result<Body, String> {
    let plane = built(Plane::try_new(Point3::origin(), Vector3::x(), Vector3::y()))?;
    built(ocad_modeling::extrude(
        &Profile::new(plane, curves),
        Vector3::z(),
        height,
        &ocad_modeling::ExtrudeOptions::default(),
        t,
    ))
}

fn turned(curves: Vec<Curve2>, t: &Tolerances) -> Result<Body, String> {
    let plane = built(Plane::try_new(Point3::origin(), Vector3::x(), Vector3::z()))?;
    built(ocad_modeling::revolve(
        &Profile::new(plane, vec![curves]),
        Point3::origin(),
        Vector3::z(),
        TAU,
        t,
    ))
}

/// The plane face whose outward normal is `+z` or `-z`.
fn cap(body: &Body, up: bool) -> Result<FaceId, String> {
    (0..body.topo().len_faces() as u32)
        .map(FaceId)
        .find(|&face| {
            body.face(face).is_ok_and(|g| match &g.surface {
                Surface::Plane(p) => {
                    let n = body.face_outward_normal(face, p.normal());
                    (n.z - if up { 1.0 } else { -1.0 }).abs() < 1.0e-9
                }
                _ => false,
            })
        })
        .ok_or_else(|| "no cap".to_string())
}

fn round_shell(
    body: &Body,
    open: &[FaceId],
    thickness: f64,
    t: &Tolerances,
) -> Result<Answer, String> {
    let options = ShellOptions {
        join: OffsetJoin::Round,
        ..ShellOptions::default()
    };
    built(ocad_modeling::shell(body, open, thickness, &options, t)).map(Answer::Body)
}

fn rounded_box(w: f64, d: f64, rho: f64, h: f64, t: &Tolerances) -> Result<Body, String> {
    extruded(
        vec![vec![
            segment([rho, 0.0], [w - rho, 0.0])?,
            arc([w - rho, rho], rho, -FRAC_PI_2, FRAC_PI_2)?,
            segment([w, rho], [w, d - rho])?,
            arc([w - rho, d - rho], rho, 0.0, FRAC_PI_2)?,
            segment([w - rho, d], [rho, d])?,
            arc([rho, d - rho], rho, FRAC_PI_2, FRAC_PI_2)?,
            segment([0.0, d - rho], [0.0, rho])?,
            arc([rho, rho], rho, PI, FRAC_PI_2)?,
        ]],
        h,
        t,
    )
}

fn rounded_box_shell(t: &Tolerances) -> Result<Answer, String> {
    let body = rounded_box(10.0, 8.0, 1.2, 6.0, t)?;
    round_shell(&body, &[cap(&body, true)?], 0.5, t)
}

/// The edges round the top of a rounded box, rounded by `r`.
fn rim_round(rho: f64, r: f64, t: &Tolerances) -> Result<Answer, String> {
    let body = rounded_box(9.0, 7.0, rho, 5.0, t)?;
    let loops = body.topo().face_loops(cap(&body, true)?).ok_or("no loop")?;
    let rim: Vec<EdgeId> = loops
        .iter()
        .flat_map(|l| l.uses.iter().map(|use_| use_.edge))
        .collect();
    built(ocad_modeling::fillet(&body, &rim, r, t)).map(Answer::Body)
}

fn rounded_box_rim(t: &Tolerances) -> Result<Answer, String> {
    rim_round(1.6, 0.7, t)
}

fn rounded_box_rim_ball(t: &Tolerances) -> Result<Answer, String> {
    rim_round(0.8, 0.8, t)
}

/// A `w` by `d` box of height `h`, its uprights rounded by `rho` and its top
/// by `r`, at most `rho`: level slices, each the core grown by a disc.
fn rim_round_truth(w: f64, d: f64, h: f64, rho: f64, r: f64) -> Truth {
    let (core, around) = ((w - 2.0 * rho) * (d - 2.0 * rho), 2.0 * (w + d - 4.0 * rho));
    let slice = |q: f64| core + around * q + PI * q * q;
    let run = rho - r;
    let rounded = core
        + around * (run + r * PI / 4.0)
        + PI * (run * run + 2.0 * run * r * PI / 4.0 + r * r * 2.0 / 3.0);
    Truth::Measures {
        volume: slice(rho) * (h - r) + r * rounded,
        area: None,
    }
}

fn cylinder_shell_open(t: &Tolerances) -> Result<Answer, String> {
    let body = built(ocad_build::prim::cylinder_solid(3.0, 5.0))?;
    round_shell(&body, &[cap(&body, true)?], 0.6, t)
}

fn frustum_shell_open(t: &Tolerances) -> Result<Answer, String> {
    let body = built(ocad_build::prim::cone_solid(4.0, 2.5, 5.0))?;
    round_shell(&body, &[cap(&body, true)?], 0.6, t)
}

fn puck_shell_closed(t: &Tolerances) -> Result<Answer, String> {
    let (rad, h, round) = (5.0, 4.0, 0.9);
    let body = turned(
        vec![
            segment([0.0, 0.0], [rad - round, 0.0])?,
            arc([rad - round, round], round, -FRAC_PI_2, FRAC_PI_2)?,
            segment([rad, round], [rad, h - round])?,
            arc([rad - round, h - round], round, 0.0, FRAC_PI_2)?,
            segment([rad - round, h], [0.0, h])?,
            segment([0.0, h], [0.0, 0.0])?,
        ],
        t,
    )?;
    round_shell(&body, &[], 1.4, t)
}

fn box_shell_closed(t: &Tolerances) -> Result<Answer, String> {
    let body = block([0.0; 3], [3.0, 2.0, 2.5])?;
    round_shell(&body, &[], 0.25, t)
}

fn round_offset(body: &Body, distance: f64, t: &Tolerances) -> Result<Answer, String> {
    let options = OffsetOptions {
        join: OffsetJoin::Round,
        certify: false,
    };
    built(ocad_modeling::offset_solid(body, distance, &options, t)).map(Answer::Body)
}

fn drilled_plate_offset(t: &Tolerances) -> Result<Answer, String> {
    let outline = vec![
        segment([0.0, 0.0], [6.0, 0.0])?,
        segment([6.0, 0.0], [6.0, 5.0])?,
        segment([6.0, 5.0], [0.0, 5.0])?,
        segment([0.0, 5.0], [0.0, 0.0])?,
    ];
    let hole = vec![Curve2::Circle(built(Circle2::try_new(
        Point2::new(3.0, 2.5),
        Vector2::x(),
        None,
        1.2,
    ))?)];
    let body = extruded(vec![outline, hole], 4.0, t)?;
    round_offset(&body, 0.5, t)
}

fn boss_offset(t: &Tolerances) -> Result<Answer, String> {
    let (rad, h, foot, tall, round) = (6.0, 2.0, 2.5, 3.0, 0.8);
    let body = turned(
        vec![
            segment([0.0, 0.0], [rad, 0.0])?,
            segment([rad, 0.0], [rad, h])?,
            segment([rad, h], [foot + round, h])?,
            arc([foot + round, h + round], round, -FRAC_PI_2, -FRAC_PI_2)?,
            segment([foot, h + round], [foot, h + tall])?,
            segment([foot, h + tall], [0.0, h + tall])?,
            segment([0.0, h + tall], [0.0, 0.0])?,
        ],
        t,
    )?;
    round_offset(&body, 0.5, t)
}

fn cone_offset(t: &Tolerances) -> Result<Answer, String> {
    let body = built(ocad_build::prim::cone_solid(3.0, 0.0, 4.0))?;
    round_offset(&body, 0.6, t)
}

fn box_offset(t: &Tolerances) -> Result<Answer, String> {
    round_offset(&block([0.0; 3], [4.0, 3.0, 2.0])?, 0.5, t)
}

/// A plate whose upright rounds have just the radius it shrinks by.
fn rounds_offset_past_closing(t: &Tolerances) -> Result<Answer, String> {
    let body = rounded_box(9.0, 7.0, 1.0, 5.0, t)?;
    let moves = (0..body.topo().len_faces() as u32)
        .map(|face| (FaceId(face), -1.0))
        .collect();
    let options = OffsetOptions {
        join: OffsetJoin::Sharp,
        certify: false,
    };
    built(ocad_modeling::offset_per_face(&body, &moves, &options, t)).map(Answer::Body)
}

fn shell_through_step(t: &Tolerances) -> Result<Answer, String> {
    let body = rounded_box(9.0, 7.0, 1.0, 5.0, t)?;
    let Answer::Body(shelled) = round_shell(&body, &[cap(&body, true)?], 0.6, t)? else {
        return Err("no body".into());
    };
    let text = built(ocad_step::write_step(
        &[&shelled],
        &ocad_step::StepWriteOptions::default(),
    ))?;
    let mut driver = ocad_step::Driver::new();
    let mut mapper = ocad_step::GeometryMapper::new();
    built(driver.feed(text.as_bytes(), &mut mapper))?;
    built(driver.finish(&mut mapper))?;
    let file = built(mapper.finalize())?;
    let mut bodies = built(file.instantiated_bodies(t))?;
    if bodies.is_empty() {
        return Err("no body read back".into());
    }
    Ok(Answer::Body(bodies.remove(0)))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_case_name_is_unique() {
        for (i, a) in CORPUS.iter().enumerate() {
            assert!(CORPUS[..i].iter().all(|b| b.name != a.name), "{}", a.name);
        }
    }

    /// The quick corpus under the registry's states and under every fast
    /// path agrees with the general algorithm (or with the closed form
    /// where the general algorithm is wrong, or refuses).
    #[test]
    fn the_quick_corpus_holds_the_fast_paths_to_the_general_algorithm() {
        let t = tols();
        let mut failures = Vec::new();
        for case in CORPUS.iter().filter(|case| case.quick) {
            let general = run_case(case, Policy::GENERAL, 1, &t);
            for policy in [Policy::REGISTRY, Policy::ALL] {
                let ours = run_case(case, policy, 1, &t);
                let truth = case.truth.map(|truth| truth());
                let v = verdict(&ours, &general, truth.as_ref());
                if v.failed() {
                    failures.push(format!("{} under `{policy}`: {}", case.name, v.word()));
                }
            }
        }
        assert!(failures.is_empty(), "{failures:#?}");
    }
}
