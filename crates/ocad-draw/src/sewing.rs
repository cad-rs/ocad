//! DRAW `sewing` command: stitch faces/shells into one sewn body.

use ocad_healing::{HealingOptions, sew};
use ocad_kernel::precision::LINEAR;

use crate::session::{Session, real};

const USAGE: &str = concat!(
    "Use: sewing result [tolerance] shape1 shape2 ... [min tolerance] [max tolerance] [switches]\n",
    "To set user's value of min/max tolerances the following syntax is used: +<parameter> <value>\n",
    "- parameters are identified by letters:\n",
    "  mint - min tolerance\n",
    "  maxt - max tolerance\n",
    "Switches allow to tune other parameters of Sewing\n",
    "The following syntax is used: <symbol><parameter>\n",
    "- symbol may be - to set parameter off, + to set on\n",
    "- parameters are identified by letters:\n",
    "  s - mode for creating sewed shape\n",
    "  a - mode for analysis of input shapes\n",
    "  c - mode for cutting of free edges\n",
    "  n - mode for non manifold processing\n",
    "  p - mode for same parameter processing for edges\n",
    "  e - mode for sewing floating edges\n",
    "  f - mode for sewing faces\n",
);

pub fn sewing(session: &mut Session, args: &[String]) -> Result<String, String> {
    let Some(name) = args.first() else {
        return Err(USAGE.to_string());
    };

    let mut tol = 1.0e-6;
    let mut min_tol = 0.0;
    let mut set_min_tol = false;
    let mut max_tol = f64::INFINITY;
    let mut shapes = Vec::new();
    let mut sewing_mode = true;
    let mut analysis_mode = true;
    let mut cutting_mode = true;
    let mut non_manifold_mode = false;
    let mut same_parameter_mode = true;
    let mut floating_edges_mode = false;
    let mut face_mode = true;

    let mut i = 1usize;
    while i < args.len() {
        let token = &args[i];
        let bytes = token.as_bytes();
        match bytes.first().copied() {
            Some(b'-') | Some(b'+') => {
                let on = bytes[0] == b'+';
                match bytes.get(1).copied().map(|c| c.to_ascii_lowercase()) {
                    Some(b'm') => {
                        let is_min =
                            bytes.get(2).copied().map(|c| c.to_ascii_lowercase()) == Some(b'i');
                        let is_max =
                            bytes.get(2).copied().map(|c| c.to_ascii_lowercase()) == Some(b'a');
                        if (is_min || is_max) && i + 1 < args.len() {
                            if let Ok(value) = real(session, &args[i + 1]) {
                                if value != 0.0 {
                                    if is_min {
                                        min_tol = value;
                                        set_min_tol = true;
                                    } else {
                                        max_tol = value;
                                    }
                                    i += 1;
                                } else {
                                    let which = if is_min { "min" } else { "max" };
                                    return Err(format!(
                                        "Error! {which} tolerance can't possess the null value\n"
                                    ));
                                }
                            }
                        }
                    }
                    Some(b's') => sewing_mode = on,
                    Some(b'a') => analysis_mode = on,
                    Some(b'c') => cutting_mode = on,
                    Some(b'n') => non_manifold_mode = on,
                    Some(b'p') => same_parameter_mode = on,
                    Some(b'e') => floating_edges_mode = on,
                    Some(b'f') => face_mode = on,
                    _ => {}
                }
            }
            _ => {
                if let Some(shape) = session.shape(token) {
                    shapes.push(shape);
                } else if let Ok(value) = real(session, token)
                    && value != 0.0
                {
                    tol = value;
                }
            }
        }
        i += 1;
    }

    if shapes.is_empty() {
        return Err(USAGE.to_string());
    }
    let _ = (
        sewing_mode,
        analysis_mode,
        cutting_mode,
        non_manifold_mode,
        same_parameter_mode,
        floating_edges_mode,
        face_mode,
    );

    if !set_min_tol {
        min_tol = tol * 1.0e-4;
    }
    if tol < LINEAR {
        tol = LINEAR;
    }
    if min_tol < LINEAR {
        min_tol = LINEAR;
    }
    if min_tol > tol {
        return Err("Error! min tolerance can't exceed working tolerance\n".to_string());
    }
    if max_tol < tol {
        return Err("Error! max tolerance can't be less than working tolerance\n".to_string());
    }

    let refs: Vec<&ocad_brep::Body> = shapes.iter().collect();
    let mut options = HealingOptions::new(crate::bodies::t());
    options.sew_tolerance = tol;
    let result = sew(&refs, &options).map_err(|e| format!("sewing: {e}"))?;
    session.set_shape(name, result.body);
    Ok(String::new())
}
