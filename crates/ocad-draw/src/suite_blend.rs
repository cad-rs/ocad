//! The Rust-native fillet/chamfer grid (O-401/O-402/O-406): the DRAW
//! `blend`, `chamf`, `fillet2d` and `chamfer2d` command paths plus the
//! `tolblend`/`continuityblend` state machine, closed by exact volumes,
//! surface lengths, analytic-face preservation and the typed placeholder
//! errors of the unfinished command families.
//!
//! Usage: `ocad-draw fillet [--filter NAME]` and
//! `ocad-draw chamfer [--filter NAME]`.

use ocad_topo::SolidId;

use crate::blend::{
    BlendContinuity, BlendState, FilletShape, bcutblend, bfuseblend, blend, buildevol,
    continuityblend, mkevol, tolblend, updatevol,
};
use crate::chamfer::{chamf, execute_chamfer, parse_chamfer_requests};
use crate::commands::box_cmd;
use crate::curves::line;
use crate::fillet2d::{chamfer2d, fillet2d};
use crate::session::Session;
use crate::shapes::{explode, mkedge};

fn call(
    session: &mut Session,
    handler: fn(&mut Session, &[String]) -> Result<String, String>,
    args: &[&str],
) -> Result<(), String> {
    let owned: Vec<String> = args.iter().map(|arg| (*arg).to_string()).collect();
    handler(session, &owned).map(|_| ())
}

fn find_edge_named(session: &Session, prefix: &str) -> Option<String> {
    for index in 1..=64u32 {
        let name = format!("{prefix}_{index}");
        let body = session.shape(&name)?;
        if body.topo().len_edges() == 1
            && body.topo().len_faces() == 0
            && body.topo().len_solids() == 0
        {
            return Some(name);
        }
    }
    None
}

fn find_edge_by_segment(
    session: &Session,
    prefix: &str,
    a: [f64; 3],
    b: [f64; 3],
) -> Option<String> {
    let pa = nalgebra::Point3::new(a[0], a[1], a[2]);
    let pb = nalgebra::Point3::new(b[0], b[1], b[2]);
    for index in 1..=64u32 {
        let name = format!("{prefix}_{index}");
        let Some(body) = session.shape(&name) else {
            continue;
        };
        if body.topo().len_edges() != 1 || body.topo().len_faces() != 0 {
            continue;
        }
        let edge = ocad_topo::EdgeId(0);
        let (Some(start), Some(end)) = (body.topo().edge_start(edge), body.topo().edge_end(edge))
        else {
            continue;
        };
        let (Ok(p0), Ok(p1)) = (body.point(start), body.point(end)) else {
            continue;
        };
        if ((p0 - pa).norm() < 1.0e-8 && (p1 - pb).norm() < 1.0e-8)
            || ((p0 - pb).norm() < 1.0e-8 && (p1 - pa).norm() < 1.0e-8)
        {
            return Some(name);
        }
    }
    None
}

fn add_line(session: &mut Session, curve: &str, edge: &str, values: &[&str]) -> Result<(), String> {
    let mut line_args = vec![curve.to_string()];
    line_args.extend(values.iter().map(|value| (*value).to_string()));
    line(session, &line_args)?;
    // Call mkedge with the real edge/curve names.
    let mk_args = vec![
        edge.to_string(),
        curve.to_string(),
        "0".into(),
        "100".into(),
    ];
    mkedge(session, &mk_args).map(|_| ())
}

fn box_edge_fillet() -> Result<(Session, &'static str), String> {
    let mut session = Session::new();
    call(&mut session, box_cmd, &["s", "10", "10", "10"])?;
    call(&mut session, explode, &["s", "E"])?;
    let edge = find_edge_named(&session, "s").ok_or("no box edge found")?;
    call(&mut session, blend, &["result", "s", "1", &edge])?;
    Ok((session, "result"))
}

fn box_sequential_fillet() -> Result<(Session, &'static str), String> {
    let mut session = Session::new();
    call(&mut session, box_cmd, &["b", "5", "5", "5"])?;
    call(&mut session, explode, &["b", "E"])?;
    call(&mut session, blend, &["s", "b", "2", "b_6"])?;
    call(&mut session, explode, &["s", "E"])?;
    call(&mut session, blend, &["result", "s", "2", "s_10"])?;
    Ok((session, "result"))
}

fn fillet2d_corner() -> Result<(Session, &'static str), String> {
    let mut session = Session::new();
    add_line(&mut session, "l1", "e1", &["0", "0", "0", "1", "0", "0"])?;
    add_line(&mut session, "l2", "e2", &["0", "0", "0", "0", "1", "0"])?;
    call(&mut session, fillet2d, &["r", "e1", "e2", "10"])?;
    Ok((session, "r"))
}

fn box_symmetric_chamfer() -> Result<(Session, &'static str), String> {
    let mut session = Session::new();
    call(
        &mut session,
        box_cmd,
        &["s", "0", "0", "0", "10", "10", "10"],
    )?;
    call(&mut session, explode, &["s", "E"])?;
    let edge = find_edge_named(&session, "s").ok_or("no box edge found")?;
    call(&mut session, chamf, &["result", "s", &edge, "1"])?;
    Ok((session, "result"))
}

fn box_two_distance_chamfer() -> Result<(Session, &'static str), String> {
    let mut session = Session::new();
    call(
        &mut session,
        box_cmd,
        &["b", "0", "0", "0", "10", "10", "10"],
    )?;
    let target = session.shape("b").ok_or("box body missing")?;
    session.set_shape("edges", target);
    call(&mut session, explode, &["edges", "E"])?;
    call(&mut session, explode, &["b", "F"])?;
    let edge = find_edge_by_segment(&session, "edges", [0.0, 0.0, 0.0], [0.0, 0.0, 10.0])
        .ok_or("reference edge not found")?;
    call(
        &mut session,
        chamf,
        &["result", "b", &edge, "b_1", "1", "2"],
    )?;
    Ok((session, "result"))
}

fn box_distance_angle_chamfer() -> Result<(Session, &'static str), String> {
    let mut session = Session::new();
    call(
        &mut session,
        box_cmd,
        &["b", "0", "0", "0", "10", "10", "10"],
    )?;
    let target = session.shape("b").ok_or("box body missing")?;
    session.set_shape("edges", target);
    call(&mut session, explode, &["edges", "E"])?;
    call(&mut session, explode, &["b", "F"])?;
    let edge = find_edge_by_segment(&session, "edges", [0.0, 0.0, 0.0], [0.0, 0.0, 10.0])
        .ok_or("reference edge not found")?;
    call(
        &mut session,
        chamf,
        &["result", "b", &edge, "b_1", "A", "1", "45"],
    )?;
    Ok((session, "result"))
}

fn chamfer2d_corner() -> Result<(Session, &'static str), String> {
    let mut session = Session::new();
    add_line(&mut session, "l1", "e1", &["0", "0", "0", "1", "0", "0"])?;
    add_line(&mut session, "l2", "e2", &["0", "0", "0", "0", "1", "0"])?;
    call(&mut session, chamfer2d, &["r", "e1", "e2", "10", "20"])?;
    Ok((session, "r"))
}

#[derive(Clone, Copy)]
enum Metric {
    Volume(f64),
    Area(f64),
    Length(f64),
}

impl Metric {
    fn expected(self) -> f64 {
        match self {
            Self::Volume(value) | Self::Area(value) | Self::Length(value) => value,
        }
    }

    fn label(self) -> &'static str {
        match self {
            Self::Volume(_) => "volume",
            Self::Area(_) => "area",
            Self::Length(_) => "length",
        }
    }

    fn measure(self, session: &Session, name: &str) -> Result<f64, String> {
        let body = session
            .shape(name)
            .ok_or_else(|| format!("missing result shape {name}"))?;
        let tolerance = crate::bodies::t();
        match self {
            Self::Volume(_) => ocad_topoalgo::solid_volume(&body, SolidId(0), &tolerance)
                .map_err(|error| error.to_string()),
            Self::Area(_) => {
                if body.topo().len_solids() > 0 {
                    ocad_topoalgo::solid_area(&body, SolidId(0), &tolerance)
                        .map_err(|error| error.to_string())
                } else {
                    crate::props::length_of(&body)
                }
            }
            Self::Length(_) => crate::props::length_of(&body),
        }
    }
}

struct Case {
    name: &'static str,
    metric: Metric,
    tolerance: f64,
    require_analytic: bool,
    run: fn() -> Result<(Session, &'static str), String>,
}

fn fillet_cases() -> Vec<Case> {
    vec![
        Case {
            name: "box_edge_fillet",
            metric: Metric::Volume(1000.0 - 10.0 * (1.0 - std::f64::consts::PI / 4.0)),
            tolerance: 1.0e-6,
            require_analytic: true,
            run: box_edge_fillet,
        },
        Case {
            name: "box_sequential_fillet",
            metric: Metric::Area(133.982),
            tolerance: 0.01,
            require_analytic: false,
            run: box_sequential_fillet,
        },
        Case {
            name: "fillet2d_corner",
            metric: Metric::Length(10.0 * std::f64::consts::FRAC_PI_2),
            tolerance: 1.0e-9,
            require_analytic: true,
            run: fillet2d_corner,
        },
    ]
}

fn chamfer_cases() -> Vec<Case> {
    vec![
        Case {
            name: "box_symmetric_chamfer",
            metric: Metric::Volume(995.0),
            tolerance: 1.0e-6,
            require_analytic: true,
            run: box_symmetric_chamfer,
        },
        Case {
            name: "box_two_distance_chamfer",
            metric: Metric::Volume(990.0),
            tolerance: 1.0e-6,
            require_analytic: true,
            run: box_two_distance_chamfer,
        },
        Case {
            name: "box_distance_angle_chamfer",
            metric: Metric::Volume(995.0),
            tolerance: 1.0e-6,
            require_analytic: true,
            run: box_distance_angle_chamfer,
        },
        Case {
            name: "chamfer2d_corner",
            metric: Metric::Length(500.0_f64.sqrt()),
            tolerance: 1.0e-9,
            require_analytic: true,
            run: chamfer2d_corner,
        },
    ]
}

fn run_cases(cases: Vec<Case>, filter: Option<&str>) -> Result<(usize, usize), String> {
    let filter = filter.map(str::to_string);
    let mut pass = 0usize;
    let mut failed = 0usize;
    println!(
        "{:<26} {:>10} {:>14} {:>14} {:>10}  status",
        "case", "metric", "expected", "actual", "err"
    );
    for case in cases {
        if let Some(filter) = &filter {
            if !case.name.contains(filter.as_str()) {
                continue;
            }
        }
        let outcome = (case.run)().and_then(|(session, name)| {
            case.metric
                .measure(&session, name)
                .map(|actual| (session, name, actual))
        });
        match outcome {
            Ok((session, name, actual)) => {
                let expected = case.metric.expected();
                let err = (actual - expected).abs() / expected.abs().max(1.0);
                let mut kinds = Vec::new();
                let analytic = session.shape(name).is_some_and(|body| {
                    (0..body.topo().len_faces()).all(|index| {
                        let kind = match body
                            .face(ocad_topo::FaceId(index as u32))
                            .expect("face")
                            .surface
                        {
                            ocad_brep::Surface::Plane(_) => "plane",
                            ocad_brep::Surface::Cylinder(_) => "cylinder",
                            ocad_brep::Surface::Cone(_) => "cone",
                            ocad_brep::Surface::Sphere(_) => "sphere",
                            ocad_brep::Surface::Torus(_) => "torus",
                            ocad_brep::Surface::Extrusion(_) => "extrusion",
                            ocad_brep::Surface::Spline(_) => "spline",
                            ocad_brep::Surface::Revolution(_) => "revolution",
                            ocad_brep::Surface::Offset(_) => "offset",
                        };
                        kinds.push(kind);
                        matches!(kind, "plane" | "cylinder" | "cone" | "sphere" | "torus")
                    })
                });
                let ok = (actual - expected).abs() <= case.tolerance
                    && (!case.require_analytic || analytic);
                if ok {
                    pass += 1;
                } else {
                    failed += 1;
                }
                println!(
                    "{:<26} {:>10} {:>14.6} {:>14.6} {:>10.2e}  {}{}",
                    case.name,
                    case.metric.label(),
                    expected,
                    actual,
                    err,
                    if ok { "PASS" } else { "FAIL" },
                    if analytic || !case.require_analytic {
                        String::new()
                    } else {
                        format!(" (non-analytic face: {kinds:?})")
                    }
                );
            }
            Err(error) => {
                failed += 1;
                println!(
                    "{:<26} {:>10} {:>14.6} {:>14} {:>10}  FAIL ({error})",
                    case.name,
                    case.metric.label(),
                    case.metric.expected(),
                    "-",
                    "-"
                );
            }
        }
    }
    Ok((pass, failed))
}

fn fillet_error_paths() -> Result<(), String> {
    let mut session = Session::new();
    let state = BlendState::default();
    if state.shape() != FilletShape::Rational || state.continuity() != BlendContinuity::C1 {
        return Err("unexpected default blend state".to_string());
    }
    if !tolblend(&mut session, &[])?.contains("tolblend") {
        return Err("tolblend report missing".to_string());
    }
    continuityblend(&mut session, &["C2".into()])?;
    if session.blend.continuity() != BlendContinuity::C2 {
        return Err("continuity state not applied".to_string());
    }
    if !bfuseblend(&mut session, &[])
        .unwrap_err()
        .contains("not implemented")
    {
        return Err("bfuseblend stub text missing".to_string());
    }
    for stub in [bcutblend, mkevol, updatevol, buildevol] {
        if !stub(&mut session, &[])
            .unwrap_err()
            .contains("not implemented")
        {
            return Err("blend stub text missing".to_string());
        }
    }
    Ok(())
}

fn chamfer_error_paths() -> Result<(), String> {
    let mut session = Session::new();
    if !chamf(&mut session, &[])?.contains("Construction by equal distances") {
        return Err("chamf help missing".to_string());
    }
    call(
        &mut session,
        box_cmd,
        &["b", "0", "0", "0", "10", "10", "10"],
    )?;
    call(&mut session, explode, &["b", "E"])?;
    let target = session.shape("b").ok_or("box body missing")?;
    let requests = parse_chamfer_requests(&mut session, &target, &["missing".into(), "1".into()])
        .err()
        .ok_or("unknown edge must be rejected")?;
    let _ = requests;
    let empty = execute_chamfer(&target, &[], &crate::bodies::t());
    if empty.is_ok() {
        return Err("empty chamfer request list must fail".to_string());
    }
    Ok(())
}

pub fn run_fillet(filter: Option<&str>) -> Result<(), String> {
    crate::runner::install_trace_sink();
    let (pass, failed) = run_cases(fillet_cases(), filter)?;
    let run_errors = filter.is_none_or(|value| "fillet_error_paths".contains(value));
    let mut pass = pass;
    let mut failed = failed;
    if run_errors {
        match fillet_error_paths() {
            Ok(()) => {
                pass += 1;
                println!(
                    "{:<26} {:>10} {:>14} {:>14} {:>10}  PASS",
                    "fillet_error_paths", "-", "-", "-", "-"
                );
            }
            Err(error) => {
                failed += 1;
                println!(
                    "{:<26} {:>10} {:>14} {:>14} {:>10}  FAIL ({error})",
                    "fillet_error_paths", "-", "-", "-", "-"
                );
            }
        }
    }
    println!("{pass} passed, {failed} failed");
    if failed == 0 {
        Ok(())
    } else {
        Err(format!("{failed} fillet cases failed"))
    }
}

pub fn run_chamfer(filter: Option<&str>) -> Result<(), String> {
    crate::runner::install_trace_sink();
    let (pass, failed) = run_cases(chamfer_cases(), filter)?;
    let run_errors = filter.is_none_or(|value| "chamfer_error_paths".contains(value));
    let mut pass = pass;
    let mut failed = failed;
    if run_errors {
        match chamfer_error_paths() {
            Ok(()) => {
                pass += 1;
                println!(
                    "{:<26} {:>10} {:>14} {:>14} {:>10}  PASS",
                    "chamfer_error_paths", "-", "-", "-", "-"
                );
            }
            Err(error) => {
                failed += 1;
                println!(
                    "{:<26} {:>10} {:>14} {:>14} {:>10}  FAIL ({error})",
                    "chamfer_error_paths", "-", "-", "-", "-"
                );
            }
        }
    }
    println!("{pass} passed, {failed} failed");
    if failed == 0 {
        Ok(())
    } else {
        Err(format!("{failed} chamfer cases failed"))
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn fillet_and_chamfer_suites_are_green() {
        super::run_fillet(None).expect("fillet suite cases failed");
        super::run_chamfer(None).expect("chamfer suite cases failed");
    }
}
