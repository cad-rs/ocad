//! cadperf adapter over springrep.

use std::collections::BTreeMap;
use std::process::ExitCode;
use std::time::Instant;

use cadperf_adapter_sdk::{AdapterError, Backend, HandleTable, TimedResult, serve};
use cadperf_protocol::{Hello, PROTOCOL_VERSION, VerifyMetrics};
use serde_json::{Value, json};
use springrep::blend::{chamfer_edges, fillet_edges};
use springrep::boolean::{difference, intersection, union};
use springrep::math::{Frame, Vec2, Vec3};
use springrep::measure;
use springrep::primitive;
use springrep::profile::Profile;
use springrep::sweep::extrude;
use springrep::topo::Brep;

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

enum SpringrepEntity {
    Body(Box<Brep>),
    Bytes(Vec<u8>),
}

struct SpringrepBackend;

impl Backend for SpringrepBackend {
    type Entity = SpringrepEntity;

    fn hello(&self) -> Hello {
        Hello {
            name: "springrep".to_string(),
            version: springrep::VERSION.to_string(),
            protocol: PROTOCOL_VERSION,
            ops: OPS.iter().map(|op| (*op).to_string()).collect(),
            config: json!({
                "backend": "springrep::sweep::extrude + springrep::boolean + springrep::step",
                "tolerance": "springrep defaults (global linear 1e-7 mm, angular 1e-10 rad)",
                "threads": "internal threads not configurable; driver sets RAYON_NUM_THREADS=1 and records it"
            }),
        }
    }

    fn build(
        &mut self,
        op: &str,
        args: &Value,
        handles: &mut HandleTable<Self::Entity>,
    ) -> Result<Self::Entity, AdapterError> {
        match op {
            "box" => build_box(args).map(|(body, _)| SpringrepEntity::Body(Box::new(body))),
            "cylinder" => {
                build_cylinder(args).map(|(body, _)| SpringrepEntity::Body(Box::new(body)))
            }
            "sphere" => build_sphere(args).map(|(body, _)| SpringrepEntity::Body(Box::new(body))),
            "cone" => build_cone(args).map(|(body, _)| SpringrepEntity::Body(Box::new(body))),
            "torus" => build_torus(args).map(|(body, _)| SpringrepEntity::Body(Box::new(body))),
            "union" | "difference" | "intersection" => run_boolean(op, args, handles)
                .map(|(body, _)| SpringrepEntity::Body(Box::new(body))),
            "fillet" | "chamfer" => {
                run_blend(op, args, handles).map(|(body, _)| SpringrepEntity::Body(Box::new(body)))
            }
            "load_file" => load_file(args).map(SpringrepEntity::Bytes),
            other => Err(AdapterError::unsupported(format!(
                "springrep adapter does not implement {other}"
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
                    value: SpringrepEntity::Body(Box::new(body)),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "cylinder" => {
                let (body, duration_ns) = build_cylinder(args)?;
                Ok(TimedResult {
                    value: SpringrepEntity::Body(Box::new(body)),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "sphere" => {
                let (body, duration_ns) = build_sphere(args)?;
                Ok(TimedResult {
                    value: SpringrepEntity::Body(Box::new(body)),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "cone" => {
                let (body, duration_ns) = build_cone(args)?;
                Ok(TimedResult {
                    value: SpringrepEntity::Body(Box::new(body)),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "torus" => {
                let (body, duration_ns) = build_torus(args)?;
                Ok(TimedResult {
                    value: SpringrepEntity::Body(Box::new(body)),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "union" | "difference" | "intersection" => {
                let (body, duration_ns) = run_boolean(op, args, handles)?;
                Ok(TimedResult {
                    value: SpringrepEntity::Body(Box::new(body)),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "fillet" | "chamfer" => {
                let (body, duration_ns) = run_blend(op, args, handles)?;
                Ok(TimedResult {
                    value: SpringrepEntity::Body(Box::new(body)),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "step_read" => {
                let bytes = match handles.get(handle(args, "file")?)? {
                    SpringrepEntity::Bytes(bytes) => bytes.as_slice(),
                    SpringrepEntity::Body(_) => {
                        return Err(AdapterError::invalid("step_read expects a file handle"));
                    }
                };
                let start = Instant::now();
                let result = springrep::step::read_part(bytes, "part");
                let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
                let body = result.map_err(|err| AdapterError::failed(err.to_string()))?;
                Ok(TimedResult {
                    value: SpringrepEntity::Body(Box::new(body)),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "step_write" => {
                let body = match handles.get(handle(args, "body")?)? {
                    SpringrepEntity::Body(body) => body.as_ref(),
                    SpringrepEntity::Bytes(_) => {
                        return Err(AdapterError::invalid("step_write expects a body handle"));
                    }
                };
                let start = Instant::now();
                let result = springrep::step::write(body, "part");
                let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
                let text = result.map_err(|err| AdapterError::failed(err.to_string()))?;
                Ok(TimedResult {
                    value: SpringrepEntity::Bytes(text.into_bytes()),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            other => Err(AdapterError::unsupported(format!(
                "springrep adapter does not implement {other}"
            ))),
        }
    }

    fn verify(&mut self, entity: &Self::Entity) -> Result<VerifyMetrics, AdapterError> {
        match entity {
            SpringrepEntity::Body(body) => Ok(metrics_for(body.as_ref())),
            SpringrepEntity::Bytes(bytes) => {
                let mut metrics = match springrep::step::read_part(bytes, "verify") {
                    Ok(body) => metrics_for(&body),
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

fn metrics_for(body: &Brep) -> VerifyMetrics {
    let issues = springrep::check::check(body);
    let valid = issues.is_empty();
    let solids = body.solid_ids().count();
    let mut extra = BTreeMap::new();
    extra.insert("solids".to_string(), json!(solids));
    extra.insert(
        "check_issues".to_string(),
        json!(issues.iter().map(|i| i.message.clone()).collect::<Vec<_>>()),
    );
    VerifyMetrics {
        valid,
        closed: valid && solids > 0,
        volume: Some(measure::volume(body)),
        area: Some(measure::area(body)),
        faces: Some(body.face_count()),
        edges: Some(body.edge_ids().count()),
        vertices: Some(body.vertex_ids().count()),
        extra,
    }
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

fn origin(args: &Value) -> Result<[f64; 3], AdapterError> {
    array3(args, "origin", Some([0.0, 0.0, 0.0]))
}

fn handle(args: &Value, key: &str) -> Result<u64, AdapterError> {
    args.get(key)
        .and_then(Value::as_u64)
        .ok_or_else(|| AdapterError::invalid(format!("missing handle argument {key}")))
}

fn build_box(args: &Value) -> Result<(Brep, u64), AdapterError> {
    let origin = origin(args)?;
    let size = array3(args, "size", None)?;
    if !size.iter().all(|&value| value > 0.0) {
        return Err(AdapterError::invalid("box size must be positive"));
    }
    let frame = Frame::new(Vec3::from_array(origin), Vec3::Z, Vec3::X)
        .map_err(|err| AdapterError::failed(err.to_string()))?;
    let profile = Profile::rect(Vec2::new(size[0] / 2.0, size[1] / 2.0), size[0], size[1]);
    let start = Instant::now();
    let body = extrude(&profile, &frame, size[2], "box")
        .map_err(|err| AdapterError::failed(err.to_string()))?;
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    Ok((body, duration_ns))
}

fn build_cylinder(args: &Value) -> Result<(Brep, u64), AdapterError> {
    let origin = origin(args)?;
    let radius = number(args, "radius")?;
    let height = number(args, "height")?;
    if radius <= 0.0 || height <= 0.0 {
        return Err(AdapterError::invalid(
            "cylinder radius and height must be positive",
        ));
    }
    let frame = Frame::new(Vec3::from_array(origin), Vec3::Z, Vec3::X)
        .map_err(|err| AdapterError::failed(err.to_string()))?;
    let profile = Profile::circle(Vec2::ZERO, 2.0 * radius);
    let start = Instant::now();
    let body = extrude(&profile, &frame, height, "cylinder")
        .map_err(|err| AdapterError::failed(err.to_string()))?;
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    Ok((body, duration_ns))
}

fn build_sphere(args: &Value) -> Result<(Brep, u64), AdapterError> {
    let center = array3(args, "center", Some([0.0, 0.0, 0.0]))?;
    let radius = number(args, "radius")?;
    if radius <= 0.0 {
        return Err(AdapterError::invalid("sphere radius must be positive"));
    }
    let frame = Frame::new(Vec3::from_array(center), Vec3::Z, Vec3::X)
        .map_err(|err| AdapterError::failed(err.to_string()))?;
    let start = Instant::now();
    let body = primitive::sphere(&frame, radius, "sphere")
        .map_err(|err| AdapterError::failed(err.to_string()))?;
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    Ok((body, duration_ns))
}

fn build_cone(args: &Value) -> Result<(Brep, u64), AdapterError> {
    let origin = origin(args)?;
    let base = number(args, "base_radius")?;
    let top = number(args, "top_radius")?;
    let height = number(args, "height")?;
    if base < 0.0 || top < 0.0 || base + top <= 0.0 || height <= 0.0 {
        return Err(AdapterError::invalid("cone radii/height out of range"));
    }
    let frame = Frame::new(Vec3::from_array(origin), Vec3::Z, Vec3::X)
        .map_err(|err| AdapterError::failed(err.to_string()))?;
    let start = Instant::now();
    let body = primitive::cone(&frame, base, top, height, "cone")
        .map_err(|err| AdapterError::failed(err.to_string()))?;
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    Ok((body, duration_ns))
}

fn build_torus(args: &Value) -> Result<(Brep, u64), AdapterError> {
    let center = array3(args, "center", Some([0.0, 0.0, 0.0]))?;
    let major = number(args, "major_radius")?;
    let minor = number(args, "minor_radius")?;
    if minor <= 0.0 || minor >= major {
        return Err(AdapterError::invalid("torus needs 0 < minor < major"));
    }
    let frame = Frame::new(Vec3::from_array(center), Vec3::Z, Vec3::X)
        .map_err(|err| AdapterError::failed(err.to_string()))?;
    let start = Instant::now();
    let body = primitive::torus(&frame, major, minor, "torus")
        .map_err(|err| AdapterError::failed(err.to_string()))?;
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    Ok((body, duration_ns))
}

fn run_blend(
    op: &str,
    args: &Value,
    handles: &HandleTable<SpringrepEntity>,
) -> Result<(Brep, u64), AdapterError> {
    let body = body_handle(handles, handle(args, "body")?)?;
    let through = array3(args, "through", None)?;
    let size_key = if op == "fillet" { "radius" } else { "distance" };
    let size = number(args, size_key)?;
    if size <= 0.0 {
        return Err(AdapterError::invalid("blend size must be positive"));
    }
    let Some((edge, _)) = measure::edge_at(body, Vec3::from_array(through)) else {
        return Err(AdapterError::failed("no edge through the given point"));
    };
    let start = Instant::now();
    let result = if op == "fillet" {
        fillet_edges(body, &[edge], size, "fillet")
    } else {
        chamfer_edges(body, &[edge], size, "chamfer")
    };
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    let body = result.map_err(|err| AdapterError::failed(err.to_string()))?;
    Ok((body, duration_ns))
}

fn run_boolean(
    op: &str,
    args: &Value,
    handles: &HandleTable<SpringrepEntity>,
) -> Result<(Brep, u64), AdapterError> {
    let a = body_handle(handles, handle(args, "a")?)?;
    let b = body_handle(handles, handle(args, "b")?)?;
    let start = Instant::now();
    let result = match op {
        "union" => union(a, b),
        "difference" => difference(a, b),
        "intersection" => intersection(a, b),
        other => {
            return Err(AdapterError::unsupported(format!(
                "unknown boolean {other}"
            )));
        }
    };
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    let body = result.map_err(|err| AdapterError::failed(err.to_string()))?;
    Ok((body, duration_ns))
}

fn body_handle(handles: &HandleTable<SpringrepEntity>, id: u64) -> Result<&Brep, AdapterError> {
    match handles.get(id)? {
        SpringrepEntity::Body(body) => Ok(body.as_ref()),
        SpringrepEntity::Bytes(_) => {
            Err(AdapterError::invalid(format!("handle {id} is not a body")))
        }
    }
}

fn main() -> ExitCode {
    match serve(SpringrepBackend) {
        Ok(()) => ExitCode::SUCCESS,
        Err(err) => {
            eprintln!("springrep adapter: {err}");
            ExitCode::FAILURE
        }
    }
}
