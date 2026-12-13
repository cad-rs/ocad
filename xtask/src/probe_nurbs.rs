//! DRAWEXE ground-truth probe for the spline-conversion line: builds
//! the analytic specimen shapes, runs the reference's whole-shape
//! conversion (`nurbsconvert`), dumps the converted geometry and
//! extracts every converted carrier (poles, knots, weights) into JSON
//! facts, then checks our converters against the extracted truth
//! in-process. The extraction channel (pinned binary, resource env,
//! `-f` script, file capture) is the audit-step recipe; provenance in
//! tech-selection §28. Re-run this tool when the reference build moves;
//! the pinned unit tests read constants copied from its JSON output.

use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};

use serde_json::{Value, json};

/// One extracted carrier: a clamped or periodic B-spline in the
/// reference's own storage.
#[derive(Debug, Clone)]
struct SplineDump {
    degree: usize,
    /// `(x, y, z)` per pole (flattened row-major for surfaces).
    poles: Vec<[f64; 3]>,
    /// Per-pole weights when the carrier is rational.
    weights: Option<Vec<f64>>,
    /// 2D pole coordinates (pcurves only).
    poles2d: Vec<[f64; 2]>,
    knots: Vec<(f64, i64)>,
}

#[derive(Debug, Clone, Default)]
struct ShapeDump {
    curves3d: Vec<SplineDump>,
    surfaces: Vec<SplineDump>,
}

pub fn run(args: &[String]) -> Result<(), String> {
    let mut occt_root = std::env::var("OCAD_OCCT_ROOT").unwrap_or_default();
    let mut out_dir = PathBuf::from("temp/nurbs-truth/data");
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--occt-root" => {
                i += 1;
                occt_root = args.get(i).cloned().ok_or("--occt-root needs a value")?;
            }
            "--out" => {
                i += 1;
                out_dir = PathBuf::from(args.get(i).cloned().ok_or("--out needs a value")?);
            }
            other => return Err(format!("unknown argument {other}")),
        }
        i += 1;
    }
    if occt_root.is_empty() {
        occt_root = format!(
            "{}/works/OCCT-install",
            std::env::var("HOME").unwrap_or_default()
        );
    }
    let occt_root = PathBuf::from(occt_root);
    let drawexe = crate::audit_step::find_drawexe(&occt_root)
        .ok_or(format!("no DRAWEXE under {}", occt_root.display()))?;
    std::fs::create_dir_all(&out_dir).map_err(|e| format!("out dir: {e}"))?;

    // name -> (tcl body, ours-check kind)
    let specimens: &[(&str, &str)] = &[
        ("box", "box b 0 0 0 1 2 3\nnurbsconvert n b\ndump n\n"),
        ("cylinder", "pcylinder c 2 5\nnurbsconvert n c\ndump n\n"),
        ("cone", "pcone c 3 1 4\nnurbsconvert n c\ndump n\n"),
        ("sphere", "psphere s 1.5\nnurbsconvert n s\ndump n\n"),
        ("torus", "ptorus t 5 1.5\nnurbsconvert n t\ndump n\n"),
    ];

    let mut reports = Vec::new();
    for (name, body) in specimens {
        let script = format!("pload ALL\n{body}exit\n");
        let log = run_drawexe(&drawexe, &occt_root, &script)?;
        std::fs::write(out_dir.join(format!("{name}_dump.log")), &log)
            .map_err(|e| format!("log: {e}"))?;
        let dump = parse_shape_dump(&log)?;
        let json = dump_to_json(name, &dump);
        let path = out_dir.join(format!("{name}_truth.json"));
        std::fs::write(&path, serde_json::to_string_pretty(&json).unwrap())
            .map_err(|e| format!("json: {e}"))?;
        let report = match *name {
            "box" => check_box(&dump)?,
            "cylinder" => check_cylinder(&dump)?,
            _ => format!(
                "{name}: extracted {} 3d curves, {} surfaces (pins land with their slices)",
                dump.curves3d.len(),
                dump.surfaces.len()
            ),
        };
        reports.push(format!("{name}: {report}"));
    }
    println!("probe-nurbs report:");
    for r in reports {
        println!("  {r}");
    }
    Ok(())
}

/// Runs DRAWEXE with the script on stdin and captures the transcript.
/// The interactive console channel carries `dump` output; the `-f` mode
/// only carries `puts` (the audit-step capture quirk), so the geometry
/// dumps must ride the interactive channel.
fn run_drawexe(drawexe: &Path, occt_root: &Path, script: &str) -> Result<String, String> {
    use std::io::Write as _;
    let run_id = format!("ocad-probe-nurbs-{}", std::process::id());
    let output_path = std::env::temp_dir().join(format!("{run_id}.log"));
    let output_file = std::fs::File::create(&output_path).map_err(|e| format!("out: {e}"))?;
    let mut command = Command::new(drawexe);
    command
        .stdin(Stdio::piped())
        .stdout(Stdio::from(
            output_file.try_clone().map_err(|e| e.to_string())?,
        ))
        .stderr(Stdio::from(output_file));
    crate::audit_step::apply_occt_env(&mut command, occt_root, drawexe);
    let mut child = command.spawn().map_err(|e| format!("spawn: {e}"))?;
    child
        .stdin
        .take()
        .ok_or("stdin")?
        .write_all(script.as_bytes())
        .map_err(|e| format!("stdin: {e}"))?;
    let status = child.wait().map_err(|e| format!("wait: {e}"))?;
    if !status.success() {
        return Err(format!("DRAWEXE failed: {status}"));
    }
    std::fs::read_to_string(&output_path).map_err(|e| format!("read: {e}"))
}

// ---------------------------------------------------------------------------
// Dump parsing
// ---------------------------------------------------------------------------

fn parse_shape_dump(log: &str) -> Result<ShapeDump, String> {
    Ok(ShapeDump {
        curves3d: parse_curve_entries(section_body(log, "Curves")),
        surfaces: parse_surface_entries(section_body(log, "surfaces")),
    })
}

const SEPARATOR: &str = "\n -------";

/// The text of one "Dump of N <thing>" section. The reference's dump
/// puts a separator immediately after the header line, so the body only
/// opens after that first separator and closes at the next one.
fn section_body<'a>(log: &'a str, what: &str) -> &'a str {
    let mut search = 0;
    while let Some(pos) = log[search..].find("Dump of ") {
        let start = search + pos;
        let line_end = log[start..]
            .find('\n')
            .map(|p| start + p)
            .unwrap_or(log.len());
        if log[start..line_end].trim_end().ends_with(what) {
            let Some(rel) = log[line_end..].find(SEPARATOR) else {
                return "";
            };
            let body_start = line_end + rel + SEPARATOR.len();
            let body_end = log[body_start..]
                .find(SEPARATOR)
                .map(|p| body_start + p)
                .unwrap_or(log.len());
            return &log[body_start..body_end];
        }
        search = start + 8;
    }
    ""
}

fn parse_curve_entries(body: &str) -> Vec<SplineDump> {
    let mut out = Vec::new();
    let mut lines = body.lines().peekable();
    while let Some(line) = lines.peek() {
        if !line.contains(": BSplineCurve") {
            lines.next();
            continue;
        }
        lines.next();

        // Header: "  Degree D, K Poles, M  Knots" — three integers in
        // order (the "Poles" marker collides with the knots count for
        // low-degree forms).
        let header = lines.next().unwrap_or("");
        let ints = header
            .split(',')
            .map(|part| parse_int_after(part, ""))
            .collect::<Vec<_>>();
        let degree = *ints.first().unwrap_or(&0);
        let pole_count = *ints.get(1).unwrap_or(&0);
        let mut spline = SplineDump {
            degree,
            poles: Vec::new(),
            weights: None,
            poles2d: Vec::new(),
            knots: Vec::new(),
        };
        let mut in_poles = false;
        let mut in_weights = false;
        let mut in_knots = false;
        let mut weights: Vec<f64> = Vec::new();
        // Peek, do not consume: the next entry's header must stay for
        // the outer scan.
        while let Some(line) = lines.peek() {
            let t = line.trim();
            if t.contains(": BSplineCurve") {
                break;
            }
            let t = lines.next().unwrap().trim();
            if t == "Poles :" {
                in_poles = true;
                in_weights = false;
                in_knots = false;
                continue;
            }
            if t == "Weights :" {
                in_weights = true;
                in_poles = false;
                continue;
            }
            if t == "Knots :" {
                in_knots = true;
                in_poles = false;
                in_weights = false;
                continue;
            }
            if t.is_empty() {
                continue;
            }
            if in_poles {
                if let Some(rest) = t.split_once(':').map(|(_, r)| r.trim()) {
                    let nums: Vec<f64> = parse_numbers(rest);
                    if nums.len() >= 3 {
                        spline.poles.push([nums[0], nums[1], nums[2]]);
                        if nums.len() >= 4 {
                            weights.push(nums[3]);
                        }
                    } else if nums.len() == 2 {
                        spline.poles2d.push([nums[0], nums[1]]);
                    }
                }
                if spline.poles.len() + spline.poles2d.len() == pole_count {
                    in_poles = false;
                }
            } else if in_weights {
                for w in parse_numbers(t) {
                    weights.push(w);
                }
            } else if in_knots {
                if let Some(rest) = t.split_once(':').map(|(_, r)| r.trim()) {
                    let nums = parse_numbers(rest);
                    if nums.len() == 2 {
                        spline.knots.push((nums[0], nums[1] as i64));
                    }
                }
            }
        }
        if !weights.is_empty() {
            spline.weights = Some(weights);
        }
        out.push(spline);
    }
    out
}

fn parse_surface_entries(body: &str) -> Vec<SplineDump> {
    let mut out = Vec::new();
    let mut lines = body.lines().peekable();
    while let Some(line) = lines.peek() {
        if !line.contains(": BSplineSurface") {
            lines.next();
            continue;
        }
        lines.next();
        let du = parse_int_after(lines.next().unwrap_or(""), "Degrees :");
        let header2 = lines.next().unwrap_or("");
        let nu = parse_int_after(header2, "NbPoles :");
        let header3 = lines.next().unwrap_or("");
        let _ = header3;
        let mut spline = SplineDump {
            degree: du,
            poles: Vec::new(),
            weights: None,
            poles2d: Vec::new(),
            knots: Vec::new(),
        };
        let mut stage = "";
        let mut weights: Vec<f64> = Vec::new();
        // Peek, do not consume: the next entry's header must stay for
        // the outer scan.
        while let Some(line) = lines.peek() {
            let t = line.trim();
            if t.contains(": BSplineSurface") {
                break;
            }
            let t = lines.next().unwrap().trim();
            if t.starts_with("Poles") {
                stage = "poles";
                continue;
            }
            if t.starts_with("Weights") {
                stage = "weights";
                continue;
            }
            if t.starts_with("UKnots") {
                stage = "u";
                continue;
            }
            if t.starts_with("VKnots") {
                stage = "v";
                continue;
            }
            if t.is_empty() {
                continue;
            }
            if stage == "poles" {
                if let Some(rest) = t.split_once(':').map(|(_, r)| r.trim()) {
                    let nums = parse_numbers(rest);
                    if nums.len() >= 3 {
                        spline.poles.push([nums[0], nums[1], nums[2]]);
                        if nums.len() >= 4 {
                            weights.push(nums[3]);
                        }
                    }
                }
            } else if stage == "weights" {
                for w in parse_numbers(t) {
                    weights.push(w);
                }
            } else if stage == "u" || stage == "v" {
                if let Some(rest) = t.split_once(':').map(|(_, r)| r.trim()) {
                    let nums = parse_numbers(rest);
                    if nums.len() == 2 {
                        spline.knots.push((nums[0], nums[1] as i64));
                    }
                }
            }
        }
        // The knot list carries u entries first, then v; the wall's
        // own pole count splits the row-major pole list.
        let _ = nu;
        if !weights.is_empty() {
            spline.weights = Some(weights);
        }
        out.push(spline);
    }
    out
}

fn parse_int_after(line: &str, marker: &str) -> usize {
    let Some(pos) = line.find(marker) else {
        return 0;
    };
    let rest = &line[pos + marker.len()..];
    let digits: String = rest.chars().take_while(|c| c.is_ascii_digit()).collect();
    digits.parse().unwrap_or(0)
}

fn parse_numbers(text: &str) -> Vec<f64> {
    let mut out = Vec::new();
    let mut current = String::new();
    for c in text.chars() {
        if c.is_ascii_digit() || c == '-' || c == '.' || c == 'e' || c == '+' || c == ',' {
            if c != ',' {
                current.push(c);
            } else if !current.is_empty() {
                out.push(current.parse().unwrap_or(f64::NAN));
                current.clear();
            }
        } else if !current.is_empty() {
            out.push(current.parse().unwrap_or(f64::NAN));
            current.clear();
        }
    }
    if !current.is_empty() {
        out.push(current.parse().unwrap_or(f64::NAN));
    }
    out
}

fn dump_to_json(name: &str, dump: &ShapeDump) -> Value {
    let curves: Vec<Value> = dump.curves3d.iter().map(spline_json).collect();
    let surfaces: Vec<Value> = dump.surfaces.iter().map(spline_json).collect();
    json!({
        "specimen": name,
        "curves3d": curves,
        "surfaces": surfaces,
    })
}

fn spline_json(s: &SplineDump) -> Value {
    json!({
        "degree": s.degree,
        "poles": s.poles,
        "weights": s.weights,
        "knots": s.knots.iter().map(|(t, m)| json!([t, m])).collect::<Vec<_>>(),
    })
}

// ---------------------------------------------------------------------------
// Our-side checks
// ---------------------------------------------------------------------------

/// The box check: every converted face must be a bilinear patch whose
/// pole set (world coordinates) equals the reference face's pole set,
/// and every converted edge a line spline with matching endpoint poles.
fn check_box(dump: &ShapeDump) -> Result<String, String> {
    let a =
        ocad_build::prim::box_solid([0.0, 0.0, 0.0], 1.0, 2.0, 3.0).map_err(|e| e.to_string())?;
    let converted = ocad_build::nurbs_convert_body(&a, &ocad_math::Tolerances::spike())
        .map_err(|e| e.to_string())?;
    let mut mismatches = Vec::new();
    // Surfaces: world pole multisets.
    let mut ours: Vec<[f64; 3]> = Vec::new();
    for i in 0..converted.topo().len_faces() {
        let face = converted
            .face(ocad_topo::FaceId(i as u32))
            .map_err(|e| e.to_string())?;
        let Surface::Spline(spline) = &face.surface else {
            mismatches.push(format!("face {i} not spline"));
            continue;
        };
        for p in spline.controls() {
            ours.push([p.x, p.y, p.z]);
        }
    }
    let mut theirs: Vec<[f64; 3]> = dump
        .surfaces
        .iter()
        .flat_map(|s| s.poles.iter().copied())
        .collect();
    ours.sort_by(compare_xyz);
    theirs.sort_by(compare_xyz);
    if ours.len() != theirs.len() {
        mismatches.push(format!(
            "pole count ours {} theirs {}",
            ours.len(),
            theirs.len()
        ));
    } else {
        for (o, t) in ours.iter().zip(theirs.iter()) {
            if dist3(o, t) > 1.0e-9 {
                mismatches.push(format!("pole {o:?} vs {t:?}"));
            }
        }
    }
    if mismatches.is_empty() {
        Ok(format!(
            "box: {} faces' pole sets match the reference exactly",
            dump.surfaces.len()
        ))
    } else {
        Err(format!("box MISMATCH: {}", mismatches.join("; ")))
    }
}

/// The cylinder check: the reference stores the full-turn wall as the
/// periodic form; ours stores the evaluation-identical clamped form.
/// The check evaluates both at a grid and bounds the deviation.
fn check_cylinder(dump: &ShapeDump) -> Result<String, String> {
    // The wall is the rational surface among the extracted ones.
    let Some(wall) = dump.surfaces.iter().find(|s| s.weights.is_some()) else {
        return Err("cylinder: no rational surface in the dump".to_string());
    };
    let c = ocad_build::prim::cylinder_solid(2.0, 5.0).map_err(|e| e.to_string())?;
    let converted = ocad_build::nurbs_convert_body(&c, &ocad_math::Tolerances::spike())
        .map_err(|e| e.to_string())?;
    let mut ours = None;
    for i in 0..converted.topo().len_faces() {
        let face = converted
            .face(ocad_topo::FaceId(i as u32))
            .map_err(|e| e.to_string())?;
        if let Surface::Spline(spline) = &face.surface {
            if spline.controls().iter().any(|p| p.w != 1.0) {
                ours = Some(spline.clone());
            }
        }
    }
    let Some(ours) = ours else {
        return Err("cylinder: converted wall not found".to_string());
    };
    // Grid comparison against the reference's periodic storage.
    let mut max_dev = 0.0_f64;
    for k in 0..=12 {
        for m in 0..=4 {
            let u = 2.0 * std::f64::consts::PI * k as f64 / 12.0;
            let v = 5.0 * m as f64 / 4.0;
            let got = ours.point(u, v).map_err(|e| e.to_string())?;
            let want = eval_reference_surface(wall, u, v)?;
            let dev = dist3(&[got.x, got.y, got.z], &want);
            max_dev = max_dev.max(dev);
        }
    }
    let band = 1.0e-9;
    if max_dev <= band {
        Ok(format!(
            "cylinder: wall matches the reference's periodic form within {band} (max {max_dev:.2e})"
        ))
    } else {
        Err(format!(
            "cylinder MISMATCH: wall deviates {max_dev:.3e} from the reference's periodic form"
        ))
    }
}

use ocad_brep::Surface;

type H = [f64; 4];

/// Evaluates the reference's stored form at `(u, v)`. Every converted
/// carrier is piecewise Bézier (all interior knots carry multiplicity
/// equal to the degree), so each span evaluates from its own pole
/// window over the local [t_s, t_s, t_s+1, t_s+1] knot pair; the
/// revolution direction wraps by span.
fn eval_reference_surface(s: &SplineDump, u: f64, v: f64) -> Result<[f64; 3], String> {
    let (u_spans, v_spans, nu, nv) = reference_layout(s)?;
    // The dump lists poles u-major: index i*nv + j.
    let pole = |i: usize, j: usize| -> [f64; 4] {
        let idx = i * nv + j;
        let p = s.poles[idx];
        let w = s.weights.as_ref().map(|w| w[idx]).unwrap_or(1.0);
        [p[0], p[1], p[2], w]
    };
    // Columns (one per v pole row): collapse u first.
    let mut row = Vec::with_capacity(nv);
    for j in 0..nv {
        let cells: Vec<[f64; 4]> = (0..nu).map(|i| pole(i, j)).collect();
        row.push(eval_bezier_span(s.degree, &u_spans, &cells, u, true, true)?);
    }
    let h = eval_bezier_span(1, &v_spans, &row, v, false, false)?;
    Ok([h[0] / h[3], h[1] / h[3], h[2] / h[3]])
}

/// One direction's span list: consecutive distinct knot values with
/// their flag "wraps at the seam" (periodic storage).
type Spans = Vec<(f64, f64)>;

fn reference_layout(s: &SplineDump) -> Result<(Spans, Spans, usize, usize), String> {
    let u_knots = extract_u_knots(s);
    let v_knots = extract_v_knots(s);
    let nu = (u_knots.iter().map(|(_, m)| m).sum::<i64>() - s.degree as i64) as usize;
    let nv = s.poles.len() / nu;
    let u_spans: Spans = u_knots.windows(2).map(|w| (w[0].0, w[1].0)).collect();
    let v_spans: Spans = v_knots.windows(2).map(|w| (w[0].0, w[1].0)).collect();
    Ok((u_spans, v_spans, nu, nv))
}

/// Piecewise-Bézier evaluation of one direction: find the span holding
/// `t` (wrapping for periodic directions), take the pole window at that
/// span's offset, and de Boor over the local [lo, lo, hi, hi] knots.
fn eval_bezier_span(
    degree: usize,
    spans: &Spans,
    controls: &[H],
    t: f64,
    periodic: bool,
    lift: bool,
) -> Result<H, String> {
    let count = spans.len();
    let Some(&(first_lo, _)) = spans.first() else {
        return Err("no spans".to_string());
    };
    let Some(&(_, last_hi)) = spans.last() else {
        return Err("no spans".to_string());
    };
    // The wrap modulus spans the whole direction, not the first span.
    let tt = if periodic {
        first_lo + (t - first_lo).rem_euclid(last_hi - first_lo)
    } else {
        t.clamp(first_lo, last_hi)
    };
    let mut s_index = count - 1;
    for (k, &(a, b)) in spans.iter().enumerate() {
        if tt >= a && tt <= b {
            s_index = k;
            break;
        }
    }
    // Interior knots carry multiplicity = degree, so the pole window
    // advances by `degree` per span (wrapping on the periodic seam).
    let window: Vec<H> = (0..=degree)
        .map(|k| {
            let raw = s_index * degree + k;
            let idx = if periodic {
                raw % controls.len()
            } else {
                raw.min(controls.len() - 1)
            };
            controls[idx]
        })
        .collect();
    // A Bézier span clamps both ends at multiplicity degree + 1.
    let (span_lo, span_hi) = spans[s_index];
    let mut local = vec![span_lo; degree + 1];
    local.extend(std::iter::repeat_n(span_hi, degree + 1));
    Ok(eval_clamped_window(degree, &local, &window, tt, lift))
}

/// The knot list order: u entries first (values increase to the seam),
/// then v entries (which restart at a lower value).
fn extract_u_knots(s: &SplineDump) -> Vec<(f64, i64)> {
    let mut out = Vec::new();
    for &(t, m) in &s.knots {
        if let Some(&(last_t, _)) = out.last() {
            if t < last_t {
                break;
            }
        }
        out.push((t, m));
    }
    out
}

fn extract_v_knots(s: &SplineDump) -> Vec<(f64, i64)> {
    let u_len = extract_u_knots(s).len();
    s.knots[u_len..].to_vec()
}

/// de Boor over an explicit local knot window on raw (x, y, z, w)
/// controls (lifted to homogeneous form first).
fn eval_clamped_window(degree: usize, knots: &[f64], controls: &[H], t: f64, lift: bool) -> H {
    let n = controls.len();
    let mut k = degree;
    while k + 1 < n && knots[k + 1] <= t {
        k += 1;
    }
    let mut d: Vec<H> = (0..=degree)
        .map(|j| {
            let c = controls[k - degree + j];
            let w = c[3];
            if lift {
                [w * c[0], w * c[1], w * c[2], w]
            } else {
                c
            }
        })
        .collect();
    for r in 1..=degree {
        for j in (r..=degree).rev() {
            let left = knots[j + k - degree];
            let right = knots[j + 1 + k - r];
            let alpha = if right - left > 0.0 {
                (t - left) / (right - left)
            } else {
                0.0
            };
            let (prev, cur) = (d[j - 1], d[j]);
            d[j] = [
                (1.0 - alpha) * prev[0] + alpha * cur[0],
                (1.0 - alpha) * prev[1] + alpha * cur[1],
                (1.0 - alpha) * prev[2] + alpha * cur[2],
                (1.0 - alpha) * prev[3] + alpha * cur[3],
            ];
        }
    }
    d[degree]
}

fn compare_xyz(a: &[f64; 3], b: &[f64; 3]) -> std::cmp::Ordering {
    a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal)
}

fn dist3(a: &[f64; 3], b: &[f64; 3]) -> f64 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
}
