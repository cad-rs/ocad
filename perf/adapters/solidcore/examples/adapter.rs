//! cadperf adapter over solidcore (via its modelling operations and STEP crates).

use std::collections::BTreeMap;
use std::process::ExitCode;
use std::time::Instant;

use cadperf_adapter_sdk::{AdapterError, Backend, HandleTable, TimedResult, serve};
use cadperf_protocol::{Hello, PROTOCOL_VERSION, VerifyMetrics};
use serde_json::{Value, json};
use solidcore_ops::{
    Blend, Body, BooleanOp, Corners, blend, boolean::boolean, make_box, make_cone, make_cylinder,
    make_sphere, make_torus,
};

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

enum SolidcoreEntity {
    Body(Box<Body>),
    Bytes(Vec<u8>),
}

struct SolidcoreBackend;

impl Backend for SolidcoreBackend {
    type Entity = SolidcoreEntity;

    fn hello(&self) -> Hello {
        Hello {
            name: "solidcore".to_string(),
            version: "1.0.1".to_string(),
            protocol: PROTOCOL_VERSION,
            ops: OPS.iter().map(|op| (*op).to_string()).collect(),
            config: json!({
                "backend": "solidcore-ops primitives + boolean + solidcore-step",
                "volume_accuracy": 1e-8,
                "area_accuracy": 1e-8,
                "threads": "driver sets RAYON_NUM_THREADS=1; solidcore session kernels are per call"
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
            "box" => build_box(args).map(|(body, _)| SolidcoreEntity::Body(Box::new(body))),
            "cylinder" => {
                build_cylinder(args).map(|(body, _)| SolidcoreEntity::Body(Box::new(body)))
            }
            "sphere" => build_sphere(args).map(|(body, _)| SolidcoreEntity::Body(Box::new(body))),
            "cone" => build_cone(args).map(|(body, _)| SolidcoreEntity::Body(Box::new(body))),
            "torus" => build_torus(args).map(|(body, _)| SolidcoreEntity::Body(Box::new(body))),
            "union" | "difference" | "intersection" => run_boolean(op, args, handles)
                .map(|(body, _, _)| SolidcoreEntity::Body(Box::new(body))),
            "fillet" | "chamfer" => run_blend(op, args, handles)
                .map(|(body, _, _)| SolidcoreEntity::Body(Box::new(body))),
            "load_file" => load_file(args).map(SolidcoreEntity::Bytes),
            other => Err(AdapterError::unsupported(format!(
                "solidcore adapter does not implement {other}"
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
                    value: SolidcoreEntity::Body(Box::new(body)),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "cylinder" => {
                let (body, duration_ns) = build_cylinder(args)?;
                Ok(TimedResult {
                    value: SolidcoreEntity::Body(Box::new(body)),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "sphere" => {
                let (body, duration_ns) = build_sphere(args)?;
                Ok(TimedResult {
                    value: SolidcoreEntity::Body(Box::new(body)),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "cone" => {
                let (body, duration_ns) = build_cone(args)?;
                Ok(TimedResult {
                    value: SolidcoreEntity::Body(Box::new(body)),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "torus" => {
                let (body, duration_ns) = build_torus(args)?;
                Ok(TimedResult {
                    value: SolidcoreEntity::Body(Box::new(body)),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "union" | "difference" | "intersection" => {
                let (body, duration_ns, precopy_ns) = run_boolean(op, args, handles)?;
                Ok(TimedResult {
                    value: SolidcoreEntity::Body(Box::new(body)),
                    duration_ns,
                    precopy_ns: Some(precopy_ns),
                })
            }
            "fillet" | "chamfer" => {
                let (body, duration_ns, precopy_ns) = run_blend(op, args, handles)?;
                Ok(TimedResult {
                    value: SolidcoreEntity::Body(Box::new(body)),
                    duration_ns,
                    precopy_ns: Some(precopy_ns),
                })
            }
            "step_read" => {
                let bytes = match handles.get(handle(args, "file")?)? {
                    SolidcoreEntity::Bytes(bytes) => bytes.as_slice(),
                    SolidcoreEntity::Body(_) => {
                        return Err(AdapterError::invalid("step_read expects a file handle"));
                    }
                };
                let start = Instant::now();
                let result = import_step(bytes);
                let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
                let body = result.map_err(AdapterError::failed)?;
                Ok(TimedResult {
                    value: SolidcoreEntity::Body(Box::new(body)),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "step_write" => {
                let body = match handles.get(handle(args, "body")?)? {
                    SolidcoreEntity::Body(body) => body.as_ref(),
                    SolidcoreEntity::Bytes(_) => {
                        return Err(AdapterError::invalid("step_write expects a body handle"));
                    }
                };
                let start = Instant::now();
                let header = solidcore_step::write::product::Header::default();
                let result =
                    solidcore_step::write::product::solidcore_bodies(&[("part", body)], &header);
                let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
                let text = result.map_err(|err| AdapterError::failed(err.to_string()))?;
                Ok(TimedResult {
                    value: SolidcoreEntity::Bytes(text.into_bytes()),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            other => Err(AdapterError::unsupported(format!(
                "solidcore adapter does not implement {other}"
            ))),
        }
    }

    fn verify(&mut self, entity: &Self::Entity) -> Result<VerifyMetrics, AdapterError> {
        match entity {
            SolidcoreEntity::Body(body) => Ok(metrics_for(body.as_ref())),
            SolidcoreEntity::Bytes(bytes) => {
                let mut metrics = match import_step(bytes) {
                    Ok(body) => metrics_for(&body),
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

fn import_step(bytes: &[u8]) -> Result<Body, String> {
    let text = std::str::from_utf8(bytes).map_err(|err| format!("utf8: {err}"))?;
    let exchange = solidcore_step::p21::parse(text).map_err(|err| err.to_string())?;
    let solids = solidcore_step::topology::read_solids(&exchange);
    if let Some(failure) = solids.failures.first() {
        return Err(format!("read failure: {}", failure.message));
    }
    let solid = solids
        .solids
        .into_iter()
        .next()
        .ok_or_else(|| "STEP file has no solid".to_string())?;
    let (body, _order) = Body::from_record(&solid.brep, true).map_err(|err| err.to_string())?;
    Ok(body)
}

fn metrics_for(body: &Body) -> VerifyMetrics {
    let check = body.check_solid();
    let valid = check.is_ok();
    let closed = body.is_manifold_solid().unwrap_or(false);
    let counts = body.counts().ok();
    let mut extra = BTreeMap::new();
    if let Err(err) = &check {
        extra.insert("check_error".to_string(), json!(err.to_string()));
    }
    VerifyMetrics {
        valid,
        closed,
        volume: body.volume(1e-8).ok(),
        area: body.area(1e-8).ok(),
        faces: counts.map(|c| c[0]),
        edges: counts.map(|c| c[1]),
        vertices: counts.map(|c| c[2]),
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

fn build_box(args: &Value) -> Result<(Body, u64), AdapterError> {
    let origin = origin(args)?;
    let size = array3(args, "size", None)?;
    if !size.iter().all(|&value| value > 0.0) {
        return Err(AdapterError::invalid("box size must be positive"));
    }
    let start = Instant::now();
    let body = make_box(origin, size);
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    let body = body.map_err(|err| AdapterError::failed(err.to_string()))?;
    Ok((body, duration_ns))
}

fn build_cylinder(args: &Value) -> Result<(Body, u64), AdapterError> {
    let origin = origin(args)?;
    let radius = number(args, "radius")?;
    let height = number(args, "height")?;
    if radius <= 0.0 || height <= 0.0 {
        return Err(AdapterError::invalid(
            "cylinder radius and height must be positive",
        ));
    }
    let start = Instant::now();
    let body = make_cylinder(origin, radius, height);
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    let body = body.map_err(|err| AdapterError::failed(err.to_string()))?;
    Ok((body, duration_ns))
}

fn build_sphere(args: &Value) -> Result<(Body, u64), AdapterError> {
    let center = array3(args, "center", Some([0.0, 0.0, 0.0]))?;
    let radius = number(args, "radius")?;
    if radius <= 0.0 {
        return Err(AdapterError::invalid("sphere radius must be positive"));
    }
    let start = Instant::now();
    let body = make_sphere(center, radius);
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    let body = body.map_err(|err| AdapterError::failed(err.to_string()))?;
    Ok((body, duration_ns))
}

fn build_cone(args: &Value) -> Result<(Body, u64), AdapterError> {
    let origin = origin(args)?;
    let base = number(args, "base_radius")?;
    let top = number(args, "top_radius")?;
    let height = number(args, "height")?;
    if base < 0.0 || top < 0.0 || base + top <= 0.0 || height <= 0.0 || base == top {
        return Err(AdapterError::invalid("cone radii/height out of range"));
    }
    let start = Instant::now();
    let body = make_cone(origin, base, top, height);
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    let body = body.map_err(|err| AdapterError::failed(err.to_string()))?;
    Ok((body, duration_ns))
}

fn build_torus(args: &Value) -> Result<(Body, u64), AdapterError> {
    let center = array3(args, "center", Some([0.0, 0.0, 0.0]))?;
    let major = number(args, "major_radius")?;
    let minor = number(args, "minor_radius")?;
    if minor <= 0.0 || minor >= major {
        return Err(AdapterError::invalid("torus needs 0 < minor < major"));
    }
    let start = Instant::now();
    let body = make_torus(center, major, minor);
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    let body = body.map_err(|err| AdapterError::failed(err.to_string()))?;
    Ok((body, duration_ns))
}

fn run_blend(
    op: &str,
    args: &Value,
    handles: &HandleTable<SolidcoreEntity>,
) -> Result<(Body, u64, u64), AdapterError> {
    let input = body_handle(handles, handle(args, "body")?)?;
    let through = array3(args, "through", None)?;
    let size_key = if op == "fillet" { "radius" } else { "distance" };
    let size = number(args, size_key)?;
    if size <= 0.0 {
        return Err(AdapterError::invalid("blend size must be positive"));
    }
    let copy_start = Instant::now();
    let body = input
        .copy()
        .map_err(|err| AdapterError::failed(err.to_string()))?;
    let precopy_ns = u64::try_from(copy_start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    let picked = solidcore_ops::pick::edges(&body, &[through], 1e-4)
        .map_err(|err| AdapterError::failed(err.to_string()))?;
    let edges =
        picked.map_err(|_| AdapterError::failed("no unique edge through the given point"))?;
    let kind = if op == "fillet" {
        Blend::Round
    } else {
        Blend::Chamfer
    };
    let start = Instant::now();
    let result = blend(&body, kind, &edges, &[size], &[], Corners::Filled).map(|_| ());
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    result.map_err(|err| AdapterError::failed(err.to_string()))?;
    Ok((body, duration_ns, precopy_ns))
}

fn run_boolean(
    op: &str,
    args: &Value,
    handles: &HandleTable<SolidcoreEntity>,
) -> Result<(Body, u64, u64), AdapterError> {
    let a_handle = handle(args, "a")?;
    let b_handle = handle(args, "b")?;
    let copy_start = Instant::now();
    let a = body_handle(handles, a_handle)?
        .copy()
        .map_err(|err| AdapterError::failed(err.to_string()))?;
    let b = body_handle(handles, b_handle)?
        .copy()
        .map_err(|err| AdapterError::failed(err.to_string()))?;
    let precopy_ns = u64::try_from(copy_start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    let op = match op {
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
    let result = boolean(a, b, op);
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    let result = result.map_err(|err| AdapterError::failed(err.to_string()))?;
    let body = result.ok_or_else(|| AdapterError::failed("boolean returned an empty result"))?;
    Ok((body, duration_ns, precopy_ns))
}

fn body_handle(handles: &HandleTable<SolidcoreEntity>, id: u64) -> Result<&Body, AdapterError> {
    match handles.get(id)? {
        SolidcoreEntity::Body(body) => Ok(body.as_ref()),
        SolidcoreEntity::Bytes(_) => {
            Err(AdapterError::invalid(format!("handle {id} is not a body")))
        }
    }
}

fn main() -> ExitCode {
    match serve(SolidcoreBackend) {
        Ok(()) => ExitCode::SUCCESS,
        Err(err) => {
            eprintln!("solidcore adapter: {err}");
            ExitCode::FAILURE
        }
    }
}
