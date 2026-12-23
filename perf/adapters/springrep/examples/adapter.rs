//! cadperf adapter over springrep.

use std::collections::BTreeMap;
use std::process::ExitCode;
use std::time::Instant;

use cadperf_adapter_sdk::{
    AdapterError, Backend, HandleTable, TimedResult, serve,
};
use cadperf_protocol::{Hello, PROTOCOL_VERSION, VerifyMetrics};
use serde_json::{Value, json};
use springrep::boolean::{difference, intersection, union};
use springrep::math::{Frame, Vec2, Vec3};
use springrep::measure;
use springrep::profile::Profile;
use springrep::sweep::extrude;
use springrep::topo::Brep;

const OPS: &[&str] = &["box", "cylinder", "union", "difference", "intersection"];

struct SpringrepBackend;

impl Backend for SpringrepBackend {
    type Entity = Brep;

    fn hello(&self) -> Hello {
        Hello {
            name: "springrep".to_string(),
            version: springrep::VERSION.to_string(),
            protocol: PROTOCOL_VERSION,
            ops: OPS.iter().map(|op| (*op).to_string()).collect(),
            config: json!({
                "backend": "springrep::sweep::extrude + springrep::boolean",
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
            "box" => build_box(args).map(|(body, _)| body),
            "cylinder" => build_cylinder(args).map(|(body, _)| body),
            "union" | "difference" | "intersection" => {
                run_boolean(op, args, handles).map(|(body, _)| body)
            }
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
                let (body, duration_ns) = run_boolean(op, args, handles)?;
                Ok(TimedResult {
                    value: body,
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
        let issues = springrep::check::check(entity);
        let valid = issues.is_empty();
        let solids = entity.solid_ids().count();
        let mut extra = BTreeMap::new();
        extra.insert("solids".to_string(), json!(solids));
        extra.insert(
            "check_issues".to_string(),
            json!(issues.iter().map(|i| i.message.clone()).collect::<Vec<_>>()),
        );
        Ok(VerifyMetrics {
            valid,
            closed: valid && solids > 0,
            volume: Some(measure::volume(entity)),
            area: Some(measure::area(entity)),
            faces: Some(entity.face_count()),
            edges: Some(entity.edge_ids().count()),
            vertices: Some(entity.vertex_ids().count()),
            extra,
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

fn run_boolean(
    op: &str,
    args: &Value,
    handles: &HandleTable<Brep>,
) -> Result<(Brep, u64), AdapterError> {
    let a = handles.get(handle(args, "a")?)?;
    let b = handles.get(handle(args, "b")?)?;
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

fn main() -> ExitCode {
    match serve(SpringrepBackend) {
        Ok(()) => ExitCode::SUCCESS,
        Err(err) => {
            eprintln!("springrep adapter: {err}");
            ExitCode::FAILURE
        }
    }
}
