//! cadperf adapter over scx.

use std::collections::BTreeMap;
use std::process::ExitCode;
use std::time::Instant;

use cadperf_adapter_sdk::{AdapterError, Backend, HandleTable, TimedResult, serve};
use cadperf_protocol::{Hello, PROTOCOL_VERSION, VerifyMetrics};
use scx_blend::{BlendAsk, Chamfer, Size, blend};
use scx_boolean::{BooleanOp, boolean};
use scx_brep::op::{Cx, NoTrace, Scratch, Settings};
use scx_brep::{Brep, Document, EdgeShape};
use scx_check::{Class, Scope};
use scx_make::{block, cone, cylinder, sphere, torus};
use scx_mass::{MassSpec, RelAccuracy, mass};
use scx_num::budget::{Budget, Stop};
use scx_num::frame::Frame;
use scx_num::units::Length;
use scx_num::vector3d::{Point3, Vec3};
use scx_step::write::{Body as StepBody, WriteOptions, write_bodies};
use scx_step::{ReadOptions, import};
use scx_surface::blend::Section;
use serde_json::{Value, json};

const OPS: &[&str] = &[
    "box",
    "cylinder",
    "sphere",
    "cone",
    "torus",
    "union",
    "difference",
    "intersection",
    "fillet",
    "chamfer",
    "load_file",
    "step_read",
    "step_write",
];

enum ScxEntity {
    Bodies(Vec<Brep>),
    Bytes(Vec<u8>),
}

struct ScxBackend;

impl Backend for ScxBackend {
    type Entity = ScxEntity;

    fn hello(&self) -> Hello {
        Hello {
            name: "scx".to_string(),
            version: "0.1.0".to_string(),
            protocol: PROTOCOL_VERSION,
            ops: OPS.iter().map(|op| (*op).to_string()).collect(),
            config: json!({
                "backend": "scx-make + scx-blend + scx-boolean + scx-step",
                "resolution": "Document::default (system zone tolerance)",
                "threads": "single-threaded kernel baseline"
            }),
        }
    }

    fn build(
        &mut self,
        op: &str,
        args: &Value,
        _handles: &mut HandleTable<Self::Entity>,
    ) -> Result<Self::Entity, AdapterError> {
        match op {
            "box" => build_box(args).map(|(body, _)| ScxEntity::Bodies(vec![body])),
            "cylinder" => build_cylinder(args).map(|(body, _)| ScxEntity::Bodies(vec![body])),
            "sphere" => build_sphere(args).map(|(body, _)| ScxEntity::Bodies(vec![body])),
            "cone" => build_cone(args).map(|(body, _)| ScxEntity::Bodies(vec![body])),
            "torus" => build_torus(args).map(|(body, _)| ScxEntity::Bodies(vec![body])),
            "load_file" => load_file(args).map(ScxEntity::Bytes),
            other => Err(AdapterError::unsupported(format!(
                "scx adapter does not implement {other}"
            ))),
        }
    }

    fn invoke(
        &mut self,
        op: &str,
        args: &Value,
        handles: &mut HandleTable<Self::Entity>,
    ) -> Result<TimedResult<Self::Entity>, AdapterError> {
        match op {
            "box" => {
                let (body, duration_ns) = build_box(args)?;
                Ok(TimedResult {
                    value: ScxEntity::Bodies(vec![body]),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "cylinder" => {
                let (body, duration_ns) = build_cylinder(args)?;
                Ok(TimedResult {
                    value: ScxEntity::Bodies(vec![body]),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "sphere" => {
                let (body, duration_ns) = build_sphere(args)?;
                Ok(TimedResult {
                    value: ScxEntity::Bodies(vec![body]),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "cone" => {
                let (body, duration_ns) = build_cone(args)?;
                Ok(TimedResult {
                    value: ScxEntity::Bodies(vec![body]),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "torus" => {
                let (body, duration_ns) = build_torus(args)?;
                Ok(TimedResult {
                    value: ScxEntity::Bodies(vec![body]),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "union" | "difference" | "intersection" => {
                let (body, duration_ns) = run_boolean(op, args, handles)?;
                Ok(TimedResult {
                    value: ScxEntity::Bodies(vec![body]),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "fillet" | "chamfer" => {
                let (body, duration_ns) = run_blend(op, args, handles)?;
                Ok(TimedResult {
                    value: ScxEntity::Bodies(vec![body]),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "step_read" => {
                let bytes = match handles.get(handle(args, "file")?)? {
                    ScxEntity::Bytes(bytes) => bytes.as_slice(),
                    ScxEntity::Bodies(_) => {
                        return Err(AdapterError::invalid("step_read expects a file handle"));
                    }
                };
                let start = Instant::now();
                let result = read_step(bytes);
                let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
                let bodies = result.map_err(AdapterError::failed)?;
                Ok(TimedResult {
                    value: ScxEntity::Bodies(bodies),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "step_write" => {
                let bodies = match handles.get(handle(args, "body")?)? {
                    ScxEntity::Bodies(bodies) => bodies,
                    ScxEntity::Bytes(_) => {
                        return Err(AdapterError::invalid("step_write expects a body handle"));
                    }
                };
                let Some(body) = bodies.first() else {
                    return Err(AdapterError::failed("step_write body is empty"));
                };
                let options = WriteOptions::default();
                let start = Instant::now();
                let result = operation(|cx| {
                    write_bodies("part", &[StepBody::new("body", body)], &options, cx)
                });
                let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
                let written = result.map_err(|err| AdapterError::failed(err.to_string()))?;
                let bytes = written.into_parts().0.text.into_bytes();
                Ok(TimedResult {
                    value: ScxEntity::Bytes(bytes),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            other => Err(AdapterError::unsupported(format!(
                "scx adapter does not implement {other}"
            ))),
        }
    }

    fn verify(&mut self, entity: &Self::Entity) -> Result<VerifyMetrics, AdapterError> {
        match entity {
            ScxEntity::Bodies(bodies) => metrics_for(bodies),
            ScxEntity::Bytes(bytes) => {
                let text = match std::str::from_utf8(bytes) {
                    Ok(text) => text,
                    Err(err) => {
                        let mut extra = BTreeMap::new();
                        extra.insert("step_bytes".to_string(), json!(bytes.len()));
                        extra.insert("parse_error".to_string(), json!(err.to_string()));
                        return Ok(VerifyMetrics {
                            valid: false,
                            closed: false,
                            extra,
                            ..VerifyMetrics::default()
                        });
                    }
                };
                let bodies = match read_step(text.as_bytes()) {
                    Ok(bodies) => bodies,
                    Err(err) => {
                        let mut extra = BTreeMap::new();
                        extra.insert("step_bytes".to_string(), json!(bytes.len()));
                        extra.insert("parse_error".to_string(), json!(err));
                        return Ok(VerifyMetrics {
                            valid: false,
                            closed: false,
                            extra,
                            ..VerifyMetrics::default()
                        });
                    }
                };
                let mut metrics = metrics_for(&bodies)?;
                metrics
                    .extra
                    .insert("step_bytes".to_string(), json!(bytes.len()));
                metrics
                    .extra
                    .insert("verified_from_step".to_string(), json!(true));
                Ok(metrics)
            }
        }
    }
}

fn operation<R>(f: impl FnOnce(&mut Cx<'_>) -> R) -> R {
    let doc = Document::default();
    let (settings, mut scratch, stop) = (Settings::new(), Scratch::new(), Stop::new());
    let mut cx = Cx::new(&doc, &settings, &mut scratch, &stop, &NoTrace);
    f(&mut cx)
}

fn metrics_for(bodies: &[Brep]) -> Result<VerifyMetrics, AdapterError> {
    let doc = Document::default();
    let (settings, mut scratch, stop) = (Settings::new(), Scratch::new(), Stop::new());
    let mut cx = Cx::new(&doc, &settings, &mut scratch, &stop, &NoTrace);
    let accuracy = RelAccuracy::new(1e-8).map_err(|err| AdapterError::failed(err.to_string()))?;
    let spec = MassSpec::new(accuracy);
    let mut valid = !bodies.is_empty();
    let mut closed = valid;
    let mut issues = Vec::new();
    let mut volume = 0.0;
    let mut area = 0.0;
    let mut faces = 0usize;
    let mut edges = 0usize;
    let mut vertices = 0usize;
    for body in bodies {
        let findings = scx_check::check(body, &mut cx, Scope::Full)
            .map_err(|err| AdapterError::failed(err.to_string()))?;
        let clean = findings.is_clean();
        let solid = findings.class == Class::Solid;
        if !clean {
            valid = false;
            closed = false;
            issues.extend(findings.list.iter().map(|finding| format!("{finding:?}")));
            issues.extend(findings.undecided.iter().map(|item| format!("{item:?}")));
        }
        if !solid {
            closed = false;
            issues.push(format!("class {:?}", findings.class));
        }
        let measured = mass(
            body,
            &spec,
            &mut Scratch::new(),
            &mut Budget::unlimited(),
            &Stop::new(),
        )
        .map_err(|err| AdapterError::failed(err.to_string()))?;
        volume += measured.volume;
        area += measured.area;
        faces += body.faces().len();
        edges += body.edges().len();
        vertices += body.vertices().len();
    }
    let mut extra = BTreeMap::new();
    extra.insert("bodies".to_string(), json!(bodies.len()));
    extra.insert("check_issues".to_string(), json!(issues));
    Ok(VerifyMetrics {
        valid,
        closed,
        volume: Some(volume),
        area: Some(area),
        faces: Some(faces),
        edges: Some(edges),
        vertices: Some(vertices),
        extra,
    })
}

fn read_step(bytes: &[u8]) -> Result<Vec<Brep>, String> {
    let text = std::str::from_utf8(bytes).map_err(|err| err.to_string())?;
    let parsed = scx_p21::parse(text).map_err(|err| err.to_string())?;
    let imported = operation(|cx| import(&parsed.exchange, &ReadOptions::default(), cx))
        .map_err(|err| err.to_string())?;
    if imported.built.is_empty() {
        let unbuilt: Vec<String> = imported
            .unbuilt
            .iter()
            .map(|item| format!("{:?}", item.why))
            .collect();
        return Err(format!(
            "STEP file has no built bodies (unbuilt: {unbuilt:?})"
        ));
    }
    Ok(imported.built.into_iter().map(|built| built.body).collect())
}

fn load_file(args: &Value) -> Result<Vec<u8>, AdapterError> {
    let path = args
        .get("path")
        .and_then(Value::as_str)
        .ok_or_else(|| AdapterError::invalid("load_file needs a string path"))?;
    std::fs::read(path).map_err(|err| AdapterError::failed(format!("read {path}: {err}")))
}

fn array3(args: &Value, key: &str, default: Option<[f64; 3]>) -> Result<[f64; 3], AdapterError> {
    let Some(value) = args.get(key) else {
        return default.ok_or_else(|| AdapterError::invalid(format!("missing argument {key}")));
    };
    let array = value
        .as_array()
        .ok_or_else(|| AdapterError::invalid(format!("{key} must be an array of three numbers")))?;
    if array.len() != 3 {
        return Err(AdapterError::invalid(format!(
            "{key} must have three elements"
        )));
    }
    let mut out = [0.0; 3];
    for (slot, item) in out.iter_mut().zip(array) {
        *slot = item
            .as_f64()
            .ok_or_else(|| AdapterError::invalid(format!("{key} must contain numbers")))?;
    }
    if !out.iter().all(|v| v.is_finite()) {
        return Err(AdapterError::invalid(format!("{key} must be finite")));
    }
    Ok(out)
}

fn number(args: &Value, key: &str) -> Result<f64, AdapterError> {
    let value = args
        .get(key)
        .and_then(Value::as_f64)
        .ok_or_else(|| AdapterError::invalid(format!("missing numeric argument {key}")))?;
    if !value.is_finite() {
        return Err(AdapterError::invalid(format!("{key} must be finite")));
    }
    Ok(value)
}

fn handle(args: &Value, key: &str) -> Result<u64, AdapterError> {
    args.get(key)
        .and_then(Value::as_u64)
        .ok_or_else(|| AdapterError::invalid(format!("missing handle argument {key}")))
}

fn frame_at(origin: [f64; 3]) -> Result<Frame, AdapterError> {
    Frame::new(
        Point3::new(origin[0], origin[1], origin[2]),
        Vec3::Z,
        Vec3::X,
    )
    .ok_or_else(|| AdapterError::invalid("invalid frame origin"))
}

fn build_box(args: &Value) -> Result<(Brep, u64), AdapterError> {
    let origin = array3(args, "origin", Some([0.0, 0.0, 0.0]))?;
    let size = array3(args, "size", None)?;
    if !size.iter().all(|&value| value > 0.0) {
        return Err(AdapterError::invalid("box size must be positive"));
    }
    let frame = frame_at(origin)?;
    let lengths = size.map(Length::from_mm);
    let start = Instant::now();
    let result = operation(|cx| block(&frame, lengths, cx));
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    let body = result
        .map_err(|err| AdapterError::failed(err.to_string()))?
        .body;
    Ok((body, duration_ns))
}

fn build_cylinder(args: &Value) -> Result<(Brep, u64), AdapterError> {
    let origin = array3(args, "origin", Some([0.0, 0.0, 0.0]))?;
    let radius = number(args, "radius")?;
    let height = number(args, "height")?;
    if radius <= 0.0 || height <= 0.0 {
        return Err(AdapterError::invalid(
            "cylinder radius and height must be positive",
        ));
    }
    let frame = frame_at(origin)?;
    let (radius, height) = (Length::from_mm(radius), Length::from_mm(height));
    let start = Instant::now();
    let result = operation(|cx| cylinder(&frame, radius, height, cx));
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    let body = result
        .map_err(|err| AdapterError::failed(err.to_string()))?
        .body;
    Ok((body, duration_ns))
}

fn build_sphere(args: &Value) -> Result<(Brep, u64), AdapterError> {
    let center = array3(args, "center", Some([0.0, 0.0, 0.0]))?;
    let radius = number(args, "radius")?;
    if radius <= 0.0 {
        return Err(AdapterError::invalid("sphere radius must be positive"));
    }
    let frame = frame_at(center)?;
    let radius = Length::from_mm(radius);
    let start = Instant::now();
    let result = operation(|cx| sphere(&frame, radius, cx));
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    let body = result
        .map_err(|err| AdapterError::failed(err.to_string()))?
        .body;
    Ok((body, duration_ns))
}

fn build_cone(args: &Value) -> Result<(Brep, u64), AdapterError> {
    let origin = array3(args, "origin", Some([0.0, 0.0, 0.0]))?;
    let base = number(args, "base_radius")?;
    let top = number(args, "top_radius")?;
    let height = number(args, "height")?;
    if base < 0.0 || top < 0.0 || base + top <= 0.0 || height <= 0.0 || base == top {
        return Err(AdapterError::invalid("cone radii/height out of range"));
    }
    let frame = frame_at(origin)?;
    let radii = [Length::from_mm(base), Length::from_mm(top)];
    let height = Length::from_mm(height);
    let start = Instant::now();
    let result = operation(|cx| cone(&frame, radii, height, cx));
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    let body = result
        .map_err(|err| AdapterError::failed(err.to_string()))?
        .body;
    Ok((body, duration_ns))
}

fn build_torus(args: &Value) -> Result<(Brep, u64), AdapterError> {
    let center = array3(args, "center", Some([0.0, 0.0, 0.0]))?;
    let major = number(args, "major_radius")?;
    let minor = number(args, "minor_radius")?;
    if minor <= 0.0 || minor >= major {
        return Err(AdapterError::invalid("torus needs 0 < minor < major"));
    }
    let frame = frame_at(center)?;
    let (major, minor) = (Length::from_mm(major), Length::from_mm(minor));
    let start = Instant::now();
    let result = operation(|cx| torus(&frame, major, minor, cx));
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    let body = result
        .map_err(|err| AdapterError::failed(err.to_string()))?
        .body;
    Ok((body, duration_ns))
}

fn body_handle(handles: &HandleTable<ScxEntity>, id: u64) -> Result<&Brep, AdapterError> {
    match handles.get(id)? {
        ScxEntity::Bodies(bodies) => bodies
            .first()
            .ok_or_else(|| AdapterError::failed("body handle is empty")),
        ScxEntity::Bytes(_) => Err(AdapterError::invalid(format!("handle {id} is not a body"))),
    }
}

fn run_boolean(
    op: &str,
    args: &Value,
    handles: &HandleTable<ScxEntity>,
) -> Result<(Brep, u64), AdapterError> {
    let a = body_handle(handles, handle(args, "a")?)?;
    let b = body_handle(handles, handle(args, "b")?)?;
    let kind = match op {
        "union" => BooleanOp::Union,
        "difference" => BooleanOp::Subtract,
        "intersection" => BooleanOp::Intersect,
        other => {
            return Err(AdapterError::unsupported(format!(
                "unknown boolean {other}"
            )));
        }
    };
    let start = Instant::now();
    let result = operation(|cx| boolean(a, b, kind, cx));
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    let body = result
        .map_err(|err| AdapterError::failed(err.to_string()))?
        .body;
    Ok((body, duration_ns))
}

fn edge_through(body: &Brep, through: [f64; 3]) -> Result<scx_brep::EdgeId, AdapterError> {
    let target = Point3::new(through[0], through[1], through[2]);
    let mut best: Option<(f64, scx_brep::EdgeId)> = None;
    for edge in body.edges() {
        let EdgeShape::Curve { curve, interval } = edge.shape() else {
            continue;
        };
        let point = curve.point(interval.mid());
        let distance = (point - target).length();
        if best.is_none_or(|(current, _)| distance < current) {
            best = Some((distance, edge.id()));
        }
    }
    match best {
        Some((distance, edge)) if distance <= 1e-4 => Ok(edge),
        Some((distance, _)) => Err(AdapterError::failed(format!(
            "no edge through the given point (closest edge is {distance} mm away)"
        ))),
        None => Err(AdapterError::failed("body has no edges")),
    }
}

fn run_blend(
    op: &str,
    args: &Value,
    handles: &HandleTable<ScxEntity>,
) -> Result<(Brep, u64), AdapterError> {
    let body = body_handle(handles, handle(args, "body")?)?;
    let through = array3(args, "through", None)?;
    let size_key = if op == "fillet" { "radius" } else { "distance" };
    let size = number(args, size_key)?;
    if size <= 0.0 {
        return Err(AdapterError::invalid("blend size must be positive"));
    }
    let edge = edge_through(body, through)?;
    let size = Length::from_mm(size);
    let ask = if op == "fillet" {
        BlendAsk {
            edges: vec![edge],
            size: Size::Radius(size),
            section: Section::Circle,
        }
    } else {
        BlendAsk {
            edges: vec![edge],
            size: Size::Chamfer(Chamfer::Equal(size)),
            section: Section::Chord,
        }
    };
    let start = Instant::now();
    let result = operation(|cx| blend(body, &[ask], cx));
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    let blended = result.map_err(|err| AdapterError::failed(err.to_string()))?;
    Ok((blended.done.body, duration_ns))
}

fn main() -> ExitCode {
    match serve(ScxBackend) {
        Ok(()) => ExitCode::SUCCESS,
        Err(err) => {
            eprintln!("scx adapter: {err}");
            ExitCode::FAILURE
        }
    }
}
