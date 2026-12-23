//! cadperf adapter over solidcore (via its modelling operations crate).

use std::process::ExitCode;
use std::time::Instant;

use cadperf_adapter_sdk::{AdapterError, Backend, HandleTable, TimedResult, serve};
use cadperf_protocol::{Hello, PROTOCOL_VERSION, VerifyMetrics};
use serde_json::{Value, json};
use solidcore_ops::{
    BooleanOp, Body, boolean::boolean, make_box, make_cylinder,
};

const OPS: &[&str] = &["box", "cylinder", "union", "difference", "intersection"];

struct SolidcoreBackend;

impl Backend for SolidcoreBackend {
    type Entity = Body;

    fn hello(&self) -> Hello {
        Hello {
            name: "solidcore".to_string(),
            version: "1.0.1".to_string(),
            protocol: PROTOCOL_VERSION,
            ops: OPS.iter().map(|op| (*op).to_string()).collect(),
            config: json!({
                "backend": "solidcore-ops primitives + boolean",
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
            "box" => build_box(args).map(|(body, _)| body),
            "cylinder" => build_cylinder(args).map(|(body, _)| body),
            "union" | "difference" | "intersection" => {
                run_boolean(op, args, handles).map(|(body, _, _)| body)
            }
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
                    value: body,
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "cylinder" => {
                let (body, duration_ns) = build_cylinder(args)?;
                Ok(TimedResult {
                    value: body,
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "union" | "difference" | "intersection" => {
                let (body, duration_ns, precopy_ns) = run_boolean(op, args, handles)?;
                Ok(TimedResult {
                    value: body,
                    duration_ns,
                    precopy_ns: Some(precopy_ns),
                })
            }
            other => Err(AdapterError::unsupported(format!(
                "solidcore adapter does not implement {other}"
            ))),
        }
    }

    fn verify(&mut self, entity: &Self::Entity) -> Result<VerifyMetrics, AdapterError> {
        let check = entity.check_solid();
        let valid = check.is_ok();
        let closed = entity.is_manifold_solid().unwrap_or(false);
        let counts = entity.counts().ok();
        Ok(VerifyMetrics {
            valid,
            closed,
            volume: entity.volume(1e-8).ok(),
            area: entity.area(1e-8).ok(),
            faces: counts.map(|c| c[0]),
            edges: counts.map(|c| c[1]),
            vertices: counts.map(|c| c[2]),
            extra: Default::default(),
        })
    }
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

fn run_boolean(
    op: &str,
    args: &Value,
    handles: &HandleTable<Body>,
) -> Result<(Body, u64, u64), AdapterError> {
    let a_handle = handle(args, "a")?;
    let b_handle = handle(args, "b")?;
    let copy_start = Instant::now();
    let a = handles
        .get(a_handle)?
        .copy()
        .map_err(|err| AdapterError::failed(err.to_string()))?;
    let b = handles
        .get(b_handle)?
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

fn main() -> ExitCode {
    match serve(SolidcoreBackend) {
        Ok(()) => ExitCode::SUCCESS,
        Err(err) => {
            eprintln!("solidcore adapter: {err}");
            ExitCode::FAILURE
        }
    }
}
