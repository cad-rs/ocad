//! The Rust-native offset grid (O-501..O-504): the DRAW offset command
//! state machine and wrappers over the modeling offset operations, closed
//! by exact closed-form volumes, analytic surface preservation and the
//! command-level error paths.
//!
//! Usage: `ocad-draw offset [--filter NAME]`. Exits non-zero when any case
//! fails, so the grid is CI-able.

use ocad_brep::Body;
use ocad_topo::SolidId;

use crate::commands::box_cmd;
use crate::offset::{
    OffsetJoinMode, OffsetMode, mkoffsetshape, offsetcompshape, offsetload, offsetonface,
    offsetparameter, offsetperform, offsetshape, offsetshapesimple, thickshell,
};
use crate::primitives::{pcone, pcylinder};
use crate::props::vprops;
use crate::session::Session;
use crate::shapes::{explode, psphere};

fn call(
    session: &mut Session,
    handler: fn(&mut Session, &[String]) -> Result<String, String>,
    args: &[&str],
) -> Result<(), String> {
    let owned: Vec<String> = args.iter().map(|arg| (*arg).to_string()).collect();
    handler(session, &owned).map(|_| ())
}

fn cylinder_sharp_out() -> Result<(Session, &'static str), String> {
    let mut session = Session::new();
    call(&mut session, pcylinder, &["s", "5", "15"])?;
    call(&mut session, offsetparameter, &["1e-7", "c", "i"])?;
    call(&mut session, offsetload, &["s", "1"])?;
    call(&mut session, offsetperform, &["result"])?;
    Ok((session, "result"))
}

fn cylinder_sharp_in() -> Result<(Session, &'static str), String> {
    let mut session = Session::new();
    call(&mut session, pcylinder, &["s", "5", "15"])?;
    call(&mut session, offsetparameter, &["1e-7", "c", "i"])?;
    call(&mut session, offsetload, &["s", "-1"])?;
    call(&mut session, offsetperform, &["result"])?;
    Ok((session, "result"))
}

fn box_sharp_out() -> Result<(Session, &'static str), String> {
    let mut session = Session::new();
    call(&mut session, box_cmd, &["s", "10", "10", "10"])?;
    call(&mut session, offsetparameter, &["1e-7", "c", "i"])?;
    call(&mut session, offsetload, &["s", "1"])?;
    call(&mut session, offsetperform, &["result"])?;
    Ok((session, "result"))
}

fn box_sharp_in() -> Result<(Session, &'static str), String> {
    let mut session = Session::new();
    call(&mut session, box_cmd, &["s", "10", "10", "10"])?;
    call(&mut session, offsetparameter, &["1e-7", "c", "i"])?;
    call(&mut session, offsetload, &["s", "-1"])?;
    call(&mut session, offsetperform, &["result"])?;
    Ok((session, "result"))
}

fn sphere_round_out() -> Result<(Session, &'static str), String> {
    let mut session = Session::new();
    call(&mut session, psphere, &["s", "15"])?;
    call(&mut session, offsetparameter, &["1e-7", "c", "a"])?;
    call(&mut session, offsetload, &["s", "1"])?;
    call(&mut session, offsetperform, &["result"])?;
    Ok((session, "result"))
}

fn sphere_round_in() -> Result<(Session, &'static str), String> {
    let mut session = Session::new();
    call(&mut session, psphere, &["s", "15"])?;
    call(&mut session, offsetparameter, &["1e-7", "c", "a"])?;
    call(&mut session, offsetload, &["s", "-1"])?;
    call(&mut session, offsetperform, &["result"])?;
    Ok((session, "result"))
}

fn cylinder_open_shell() -> Result<(Session, &'static str), String> {
    let mut session = Session::new();
    call(&mut session, pcylinder, &["s", "5", "15"])?;
    call(&mut session, explode, &["s", "f"])?;
    call(&mut session, offsetparameter, &["1e-7", "c", "i"])?;
    call(&mut session, offsetload, &["s", "1", "s_2"])?;
    call(&mut session, offsetperform, &["result"])?;
    Ok((session, "result"))
}

fn box_open_shell() -> Result<(Session, &'static str), String> {
    let mut session = Session::new();
    call(&mut session, box_cmd, &["s", "100", "100", "100"])?;
    call(&mut session, explode, &["s", "f"])?;
    call(&mut session, offsetshape, &["result", "s", "-10", "s_1"])?;
    Ok((session, "result"))
}

fn thickshell_cone_in() -> Result<(Session, &'static str), String> {
    let mut session = Session::new();
    call(&mut session, pcone, &["s", "10", "5", "20"])?;
    call(&mut session, thickshell, &["result", "s", "-1", "i"])?;
    Ok((session, "result"))
}

fn mkoffsetshape_full_cone() -> Result<(Session, &'static str), String> {
    let mut session = Session::new();
    call(&mut session, pcone, &["s", "10", "5", "20"])?;
    call(
        &mut session,
        mkoffsetshape,
        &["result", "s", "1", "1e-7", "1", "0", "i", "1"],
    )?;
    Ok((session, "result"))
}

fn offsetshapesimple_cone_in() -> Result<(Session, &'static str), String> {
    let mut session = Session::new();
    call(&mut session, pcone, &["s", "10", "5", "20"])?;
    call(&mut session, offsetshapesimple, &["result", "s", "-1"])?;
    Ok((session, "result"))
}

fn box_compshape_open_shell() -> Result<(Session, &'static str), String> {
    let mut session = Session::new();
    call(&mut session, box_cmd, &["s", "100", "100", "100"])?;
    call(&mut session, explode, &["s", "f"])?;
    call(
        &mut session,
        offsetcompshape,
        &["result", "s", "-10", "s_1"],
    )?;
    Ok((session, "result"))
}

struct Case {
    name: &'static str,
    expected_volume: f64,
    abs_tolerance: f64,
    expected_faces: Option<usize>,
    run: fn() -> Result<(Session, &'static str), String>,
}

fn cases() -> Vec<Case> {
    let pi = std::f64::consts::PI;
    vec![
        Case {
            name: "cylinder_sharp_out",
            expected_volume: pi * 36.0 * 17.0,
            abs_tolerance: 1.0e-3,
            expected_faces: Some(3),
            run: cylinder_sharp_out,
        },
        Case {
            name: "cylinder_sharp_in",
            expected_volume: pi * 16.0 * 13.0,
            abs_tolerance: 1.0e-3,
            expected_faces: Some(3),
            run: cylinder_sharp_in,
        },
        Case {
            name: "box_sharp_out",
            expected_volume: 1728.0,
            abs_tolerance: 1.0e-6,
            expected_faces: Some(6),
            run: box_sharp_out,
        },
        Case {
            name: "box_sharp_in",
            expected_volume: 512.0,
            abs_tolerance: 1.0e-6,
            expected_faces: Some(6),
            run: box_sharp_in,
        },
        Case {
            name: "sphere_round_out",
            expected_volume: 4.0 / 3.0 * pi * 16.0_f64.powi(3),
            abs_tolerance: 1.0e-2,
            expected_faces: Some(1),
            run: sphere_round_out,
        },
        Case {
            name: "sphere_round_in",
            expected_volume: 4.0 / 3.0 * pi * 14.0_f64.powi(3),
            abs_tolerance: 1.0e-2,
            expected_faces: Some(1),
            run: sphere_round_in,
        },
        Case {
            name: "cylinder_open_shell",
            expected_volume: 631.46,
            abs_tolerance: 0.02,
            expected_faces: None,
            run: cylinder_open_shell,
        },
        Case {
            name: "box_open_shell",
            expected_volume: 424000.0,
            abs_tolerance: 1.0,
            expected_faces: None,
            run: box_open_shell,
        },
        Case {
            name: "thickshell_cone_in",
            expected_volume: 2462.04,
            abs_tolerance: 1.0,
            expected_faces: None,
            run: thickshell_cone_in,
        },
        Case {
            name: "mkoffsetshape_full_cone",
            expected_volume: 5204.02,
            abs_tolerance: 1.0,
            expected_faces: None,
            run: mkoffsetshape_full_cone,
        },
        Case {
            name: "offsetshapesimple_cone_in",
            expected_volume: 2462.04,
            abs_tolerance: 1.0,
            expected_faces: None,
            run: offsetshapesimple_cone_in,
        },
        Case {
            name: "box_compshape_open_shell",
            expected_volume: 424000.0,
            abs_tolerance: 1.0,
            expected_faces: None,
            run: box_compshape_open_shell,
        },
    ]
}

fn analytic_faces(body: &Body) -> bool {
    (0..body.topo().len_faces()).all(|index| {
        matches!(
            body.face(ocad_topo::FaceId(index as u32))
                .expect("face")
                .surface,
            ocad_brep::Surface::Plane(_)
                | ocad_brep::Surface::Cylinder(_)
                | ocad_brep::Surface::Cone(_)
                | ocad_brep::Surface::Sphere(_)
                | ocad_brep::Surface::Torus(_)
        )
    })
}

fn error_paths() -> Result<(), String> {
    let mut session = Session::new();
    call(&mut session, pcylinder, &["s", "5", "15"])?;
    call(&mut session, offsetparameter, &["1e-7", "c", "t"])?;
    if session.offset.kernel_options().is_ok() {
        return Err("tangent join must be rejected".to_string());
    }
    call(&mut session, offsetload, &["s", "1"])?;
    if offsetperform(&mut session, &["result".into()]).is_ok() {
        return Err("tangent join execution must fail".to_string());
    }
    let text = offsetshapesimple(&mut session, &["z".into(), "s".into(), "0".into()])?;
    if text != "Null offset value" || session.shape("z").is_some() {
        return Err("zero simple offset must report Null offset value".to_string());
    }
    if !matches!(session.offset.mode(), OffsetMode::Complete)
        || session.offset.join_mode() != OffsetJoinMode::Tangent
    {
        return Err("state machine did not retain the configured values".to_string());
    }
    Ok(())
}

fn per_face_path() -> Result<(), String> {
    let mut session = Session::new();
    call(&mut session, pcylinder, &["s", "5", "15"])?;
    call(&mut session, explode, &["s", "f"])?;
    call(&mut session, offsetparameter, &["1e-7", "c", "i"])?;
    call(&mut session, offsetload, &["s", "0"])?;
    call(&mut session, offsetonface, &["s_2", "1"])?;
    call(&mut session, offsetperform, &["result"])?;
    let body = session
        .shape("result")
        .ok_or_else(|| "per-face offset produced no shape".to_string())?;
    let volume = ocad_topoalgo::solid_volume(&body, SolidId(0), &crate::bodies::t())
        .map_err(|error| format!("per-face volume: {error}"))?;
    if !volume.is_finite() || volume <= 0.0 {
        return Err(format!("per-face offset volume is invalid: {volume}"));
    }
    let text = vprops(&mut session, &["result".into()])?;
    if !text.contains("Mass :") {
        return Err("vprops did not report the per-face result".to_string());
    }
    Ok(())
}

pub fn run(filter: Option<&str>) -> Result<(), String> {
    crate::runner::install_trace_sink();
    let filter = filter.map(str::to_string);
    let tolerance = crate::bodies::t();
    let mut pass = 0usize;
    let mut failed = 0usize;
    println!(
        "{:<24} {:>14} {:>14} {:>10} {:>6}  status",
        "case", "expected", "actual", "err", "faces"
    );
    for case in cases() {
        if let Some(filter) = &filter {
            if !case.name.contains(filter.as_str()) {
                continue;
            }
        }
        let outcome = (case.run)();
        match outcome {
            Ok((session, name)) => {
                let Some(body) = session.shape(name) else {
                    failed += 1;
                    println!(
                        "{:<24} {:>14.6} {:>14} {:>10} {:>6}  FAIL (missing result)",
                        case.name, case.expected_volume, "-", "-", "-"
                    );
                    continue;
                };
                let actual = if body.topo().len_solids() > 0 {
                    ocad_topoalgo::solid_volume(&body, SolidId(0), &tolerance).unwrap_or(f64::NAN)
                } else {
                    crate::props::length_of(&body).unwrap_or(f64::NAN)
                };
                let err =
                    (actual - case.expected_volume).abs() / case.expected_volume.abs().max(1.0);
                let faces = body.topo().len_faces();
                let face_ok = case.expected_faces.is_none_or(|expected| expected == faces);
                let analytic = analytic_faces(&body);
                let ok = (actual - case.expected_volume).abs() <= case.abs_tolerance
                    && face_ok
                    && analytic;
                if ok {
                    pass += 1;
                } else {
                    failed += 1;
                }
                let mut notes = Vec::new();
                if !face_ok {
                    notes.push(format!("faces {faces} vs {:?}", case.expected_faces));
                }
                if !analytic {
                    notes.push("non-analytic face".to_string());
                }
                println!(
                    "{:<24} {:>14.6} {:>14.6} {:>10.2e} {:>6}  {}{}",
                    case.name,
                    case.expected_volume,
                    actual,
                    err,
                    faces,
                    if ok { "PASS" } else { "FAIL" },
                    if notes.is_empty() {
                        String::new()
                    } else {
                        format!(" ({})", notes.join("; "))
                    }
                );
            }
            Err(error) => {
                failed += 1;
                println!(
                    "{:<24} {:>14.6} {:>14} {:>10} {:>6}  FAIL ({error})",
                    case.name, case.expected_volume, "-", "-", "-"
                );
            }
        }
    }
    if filter.is_none()
        || filter
            .as_deref()
            .is_some_and(|value| "per_face_path".contains(value))
    {
        if let Err(error) = per_face_path() {
            failed += 1;
            println!(
                "{:<24} {:>14} {:>14} {:>10} {:>6}  FAIL ({error})",
                "per_face_path", "-", "-", "-", "-"
            );
        } else {
            pass += 1;
            println!(
                "{:<24} {:>14} {:>14} {:>10} {:>6}  PASS",
                "per_face_path", "-", "-", "-", "-"
            );
        }
    }
    if filter.is_none()
        || filter
            .as_deref()
            .is_some_and(|value| "error_paths".contains(value))
    {
        if let Err(error) = error_paths() {
            failed += 1;
            println!(
                "{:<24} {:>14} {:>14} {:>10} {:>6}  FAIL ({error})",
                "error_paths", "-", "-", "-", "-"
            );
        } else {
            pass += 1;
            println!(
                "{:<24} {:>14} {:>14} {:>10} {:>6}  PASS",
                "error_paths", "-", "-", "-", "-"
            );
        }
    }
    println!("{pass} passed, {failed} failed");
    if failed == 0 {
        Ok(())
    } else {
        Err(format!("{failed} offset cases failed"))
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn offset_suite_grid_is_green() {
        super::run(None).expect("offset suite cases failed");
    }
}
