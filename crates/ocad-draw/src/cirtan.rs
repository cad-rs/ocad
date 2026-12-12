//! The 2D tangency commands (`GeometryTest_CurveTanCommands.cxx`):
//! `qcircle`/`qline` (the qualified-carrier constructor `qcurve`) and
//! `circ2d3Tan` with its `solutions` reporter. The solutions text is the
//! command RESULT in Tcl (`set log [circ2d3Tan ...]` captures it), which the
//! no-solution corpus cases read for emptiness.

use nalgebra::{Point2, Vector2};
use ocad_geom::{Circle2, Curve2, Line2};
use ocad_geomalgo::{
    GccPosition, QualifiedCirc, QualifiedLin, circle_line_line, circle_line_point,
    circle_point_point, line_point_point, three_circles, three_lines, three_points,
    two_circles_line, two_circles_point, two_lines_point,
};

use crate::session::{Session, Var, real};

/// `qcurve` (`GeometryTest_CurveTanCommands.cxx` L41-L95): the handler behind
/// both `qcircle` and `qline`. The stored drawable is the qualified curve.
pub fn qcurve(session: &mut Session, args: &[String], command: &str) -> Result<String, String> {
    if args.len() < 4 {
        return Err("Error: wrong number of argument".to_string());
    }
    let name = args[0].clone();
    let mut position_text = String::new();
    let curve: Curve2 = match command {
        "qcircle" if args.len() == 4 || args.len() == 5 => {
            if args.len() == 5 {
                position_text = args[4].clone();
            }
            let x = real(session, &args[1])?;
            let y = real(session, &args[2])?;
            let radius = real(session, &args[3])?;
            Curve2::Circle(
                Circle2::try_new(Point2::new(x, y), Vector2::new(1.0, 0.0), None, radius)
                    .map_err(|_| "Error: wrong circle definition".to_string())?,
            )
        }
        "qcircle" if args.len() == 7 || args.len() == 8 => {
            if args.len() == 8 {
                position_text = args[7].clone();
            }
            let x = real(session, &args[1])?;
            let y = real(session, &args[2])?;
            let ux = real(session, &args[3])?;
            let uy = real(session, &args[4])?;
            let radius = real(session, &args[5])?;
            Curve2::Circle(
                Circle2::try_new(Point2::new(x, y), Vector2::new(ux, uy), None, radius)
                    .map_err(|_| "Error: wrong circle definition".to_string())?,
            )
        }
        "qline" if args.len() >= 5 => {
            if args.len() == 6 {
                position_text = args[5].clone();
            }
            let x = real(session, &args[1])?;
            let y = real(session, &args[2])?;
            let dx = real(session, &args[3])?;
            let dy = real(session, &args[4])?;
            Curve2::Line(
                Line2::try_new(Point2::new(x, y), Vector2::new(dx, dy))
                    .map_err(|_| "Error: wrong line definition".to_string())?,
            )
        }
        _ => return Err("Error: wrong number of argument".to_string()),
    };

    // GccEnt::PositionFromString: an unrecognized qualifier leaves the
    // default UNQUALIFIED (OCCT L76-L84).
    let position = GccPosition::from_occt_string(position_text.trim_start_matches('-'))
        .unwrap_or(GccPosition::Unqualified);

    session.set_qualified_curve2(&name, curve, position);
    Ok(String::new())
}

/// One DRAW argument triple resolved the way the OCCT handler does
/// (`Draw::Get` downcast + `DrawTrSurf::GetPoint2d`).
enum ArgCurve {
    Qualified(Curve2, GccPosition),
    Point(Point2<f64>),
    Missing,
}

fn resolve_arg(session: &Session, name: &str) -> ArgCurve {
    if let Some((curve, position)) = session.qualified_curve2(name) {
        return ArgCurve::Qualified(curve, position);
    }
    if let Some(point) = session.point2d(name) {
        return ArgCurve::Point(point);
    }
    ArgCurve::Missing
}

/// The `solutions` reporter (`GeometryTest_CurveTanCommands.cxx` L96-L160):
/// the text is the command RESULT, so `$log` captures it.
fn solutions(
    session: &mut Session,
    builder: ocad_geomalgo::Circ2d3Tan,
    name: &str,
) -> Result<String, String> {
    if !builder.is_done() {
        // OCCT sends "GccAna_Circ2d3Tan is not done" through the FAIL
        // channel, which DRAWEXE -f does not print: the Tcl result stays
        // empty and the script continues. The ocad runtime mirrors that —
        // out-channel note, empty result.
        session.out.push_str("GccAna_Circ2d3Tan is not done\n");
        return Ok(String::new());
    }
    let mut text = String::new();
    let nb = builder.nb_solutions();
    for (index, solution) in (0..nb).map(|i| (i, builder.solution(i))) {
        let sol_name = format!("{name}_{}", index + 1);
        // DrawTrSurf::Set(aSolIdName, Geom2d_Circle): the solution circle
        // becomes a plain 2D curve carrier under its own name.
        session.set_curve2d(&sol_name, Curve2::Circle(solution.circle.clone()));
        text.push_str(&format!(
            "circle: {}, qualifiers: {}, {}, {}\n",
            sol_name,
            solution.qualifier1.as_occt_string(),
            solution.qualifier2.as_occt_string(),
            solution.qualifier3.as_occt_string(),
        ));
        text.push_str("  tangent points: point (parameter on solution, parameter on argument)\n");
        for (slot, the_same, tangency) in [
            (1, solution.the_same1, &solution.tangency1),
            (2, solution.the_same2, &solution.tangency2),
            (3, solution.the_same3, &solution.tangency3),
        ] {
            let tp_name = format!("{sol_name}_tp_{slot}");
            if the_same {
                text.push_str(&format!(
                    "    = the solution number {} is equal to the {slot} argument\n",
                    index + 1
                ));
                let _ = tp_name;
            } else if let Some(tangency) = tangency {
                session.set_point2d(&tp_name, tangency.point);
                text.push_str(&format!(
                    "    {tp_name} ({}, {})\n",
                    crate::props::occt_double_17(tangency.par_sol),
                    crate::props::occt_double_17(tangency.par_arg),
                ));
            }
        }
        if index + 1 != nb {
            text.push('\n');
        }
    }
    Ok(text)
}

/// The `circ2d3Tan` dispatch (`GeometryTest_CurveTanCommands.cxx` L185-L417):
/// point/curve kinds resolve the ten constructor combinations.
pub fn circ2d3_tan(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() < 4 {
        return Err("Error: wrong number of arguments".to_string());
    }
    let name = args[0].clone();
    let arg1 = resolve_arg(session, &args[1]);
    let arg2 = resolve_arg(session, &args[2]);
    let arg3 = resolve_arg(session, &args[3]);
    let tolerance = if args.len() > 4 {
        real(session, &args[4])?
    } else {
        1.0e-7 // Precision::Confusion
    };

    let qualifier_of = |curve: &Curve2, _position: GccPosition| curve.clone();

    match (&arg1, &arg2, &arg3) {
        (ArgCurve::Point(p1), ArgCurve::Point(p2), ArgCurve::Point(p3)) => {
            solutions(session, three_points(*p1, *p2, *p3, tolerance), &name)
        }
        (ArgCurve::Qualified(curve1, position1), ArgCurve::Point(p2), ArgCurve::Point(p3)) => {
            let _ = qualifier_of(curve1, *position1);
            match circle_arg(curve1, *position1) {
                Some(Left(circle)) => solutions(
                    session,
                    circle_point_point(&circle, *p2, *p3, tolerance),
                    &name,
                ),
                Some(Right(line)) => {
                    solutions(session, line_point_point(&line, *p2, *p3, tolerance), &name)
                }
                None => Err("Error: wrong curve type".to_string()),
            }
        }
        (
            ArgCurve::Qualified(curve1, position1),
            ArgCurve::Qualified(curve2, position2),
            ArgCurve::Point(p3),
        ) => {
            let _ = qualifier_of(curve1, *position1);
            match (
                circle_arg(curve1, *position1),
                circle_arg(curve2, *position2),
            ) {
                (Some(Left(c1)), Some(Left(c2))) => {
                    solutions(session, two_circles_point(&c1, &c2, *p3, tolerance), &name)
                }
                (Some(Left(c1)), Some(Right(l2))) => {
                    solutions(session, circle_line_point(&c1, &l2, *p3, tolerance), &name)
                }
                (Some(Right(l1)), Some(Right(l2))) => {
                    solutions(session, two_lines_point(&l1, &l2, *p3, tolerance), &name)
                }
                _ => Err("Error: wrong curve type".to_string()),
            }
        }
        (
            ArgCurve::Qualified(curve1, position1),
            ArgCurve::Qualified(curve2, position2),
            ArgCurve::Qualified(curve3, position3),
        ) => {
            let _ = qualifier_of(curve1, *position1);
            match (
                circle_arg(curve1, *position1),
                circle_arg(curve2, *position2),
                circle_arg(curve3, *position3),
            ) {
                (Some(Left(c1)), Some(Left(c2)), Some(Left(c3))) => {
                    solutions(session, three_circles(&c1, &c2, &c3, tolerance), &name)
                }
                (Some(Left(c1)), Some(Left(c2)), Some(Right(l3))) => {
                    solutions(session, two_circles_line(&c1, &c2, &l3, tolerance), &name)
                }
                (Some(Left(c1)), Some(Right(l2)), Some(Right(l3))) => {
                    solutions(session, circle_line_line(&c1, &l2, &l3, tolerance), &name)
                }
                (Some(Right(l1)), Some(Right(l2)), Some(Right(l3))) => {
                    solutions(session, three_lines(&l1, &l2, &l3), &name)
                }
                _ => Err("Error: wrong curve type".to_string()),
            }
        }
        (ArgCurve::Missing, _, _) | (_, ArgCurve::Missing, _) | (_, _, ArgCurve::Missing) => {
            Err("Error: wrong points definition".to_string())
        }
        _ => Err("Error: wrong points definition".to_string()),
    }
}

use Either::{Left, Right};

/// A qualified argument as circle or line (the OCCT `GeomAbs_Circle` /
/// `GeomAbs_Line` adaptor switch).
fn circle_arg(
    curve: &Curve2,
    position: GccPosition,
) -> Option<Either<QualifiedCirc, QualifiedLin>> {
    match curve {
        Curve2::Circle(circle) => Some(Left(QualifiedCirc {
            circle: circle.clone(),
            qualifier: position,
        })),
        Curve2::Line(line) => Some(Right(QualifiedLin {
            line: line.clone(),
            qualifier: position,
        })),
        _ => None,
    }
}

enum Either<A, B> {
    Left(A),
    Right(B),
}

/// Anchor-friendly wrapper so the corpus tests can call the two command
/// handlers with their OCCT command word.
pub fn qcircle(session: &mut Session, args: &[String]) -> Result<String, String> {
    qcurve(session, args, "qcircle")
}

/// `qline` dispatch.
pub fn qline(session: &mut Session, args: &[String]) -> Result<String, String> {
    qcurve(session, args, "qline")
}

/// The solution circles a corpus `checklength` reads back.
pub fn solution_circles(session: &Session, name: &str) -> Vec<f64> {
    let mut out = Vec::new();
    for index in 1..=32 {
        let key = format!("{name}_{index}");
        if let Some(Var::Curve2(Curve2::Circle(circle))) = session.vars.get(&key) {
            out.push(circle.radius());
        }
    }
    out
}
