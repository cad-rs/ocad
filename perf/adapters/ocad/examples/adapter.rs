//! cadperf adapter over the ocad kernel: booleans, primitives and STEP I/O.

use std::collections::BTreeMap;
use std::process::ExitCode;
use std::time::Instant;

use cadperf_adapter_sdk::{AdapterError, Backend, HandleTable, TimedResult, serve};
use cadperf_protocol::{Hello, PROTOCOL_VERSION, VerifyMetrics};
use nalgebra::{Matrix3, Vector3};
use ocad_brep::{Body, Pcurve};
use ocad_math::{Rigid3, Tolerances};
use ocad_step::{Driver, GeometryMapper, MappedFile};
use ocad_topo::{EdgeId, EdgeUse, FaceId, FaceUse, Loop, ShellId, SolidId, VertexId};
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
    "load_file",
    "step_read",
    "step_write",
];

enum OcadEntity {
    Body(Box<Body>),
    Bytes(Vec<u8>),
}

struct OcadBackend {
    tolerances: Tolerances,
}

impl OcadBackend {
    fn new() -> Self {
        Self {
            tolerances: Tolerances::spike(),
        }
    }
}

impl Backend for OcadBackend {
    type Entity = OcadEntity;

    fn hello(&self) -> Hello {
        Hello {
            name: "ocad".to_string(),
            version: "0.1.0".to_string(),
            protocol: PROTOCOL_VERSION,
            ops: OPS.iter().map(|op| (*op).to_string()).collect(),
            config: json!({
                "backend": "ocad-build primitives + ocad-modeling boolean + ocad-step",
                "tolerance": "Tolerances::spike (linear 1e-9 mm, angular 1e-12 rad)",
                "step_write": "StepWriteOptions::default (AP214, mm)",
                "threads": "single-threaded kernel"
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
            "box" => build_box(args).map(|(body, _)| OcadEntity::Body(Box::new(body))),
            "cylinder" => build_cylinder(args).map(|(body, _)| OcadEntity::Body(Box::new(body))),
            "sphere" => build_sphere(args).map(|(body, _)| OcadEntity::Body(Box::new(body))),
            "cone" => build_cone(args).map(|(body, _)| OcadEntity::Body(Box::new(body))),
            "torus" => build_torus(args).map(|(body, _)| OcadEntity::Body(Box::new(body))),
            "union" | "difference" | "intersection" => {
                run_boolean(op, args, handles, &self.tolerances)
                    .map(|(body, _)| OcadEntity::Body(Box::new(body)))
            }
            "load_file" => load_file(args).map(OcadEntity::Bytes),
            other => Err(AdapterError::unsupported(format!(
                "ocad adapter does not implement {other}"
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
                    value: OcadEntity::Body(Box::new(body)),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "cylinder" => {
                let (body, duration_ns) = build_cylinder(args)?;
                Ok(TimedResult {
                    value: OcadEntity::Body(Box::new(body)),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "sphere" => {
                let (body, duration_ns) = build_sphere(args)?;
                Ok(TimedResult {
                    value: OcadEntity::Body(Box::new(body)),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "cone" => {
                let (body, duration_ns) = build_cone(args)?;
                Ok(TimedResult {
                    value: OcadEntity::Body(Box::new(body)),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "torus" => {
                let (body, duration_ns) = build_torus(args)?;
                Ok(TimedResult {
                    value: OcadEntity::Body(Box::new(body)),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "union" | "difference" | "intersection" => {
                let (body, duration_ns) = run_boolean(op, args, handles, &self.tolerances)?;
                Ok(TimedResult {
                    value: OcadEntity::Body(Box::new(body)),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "step_read" => {
                let bytes = match handles.get(handle(args, "file")?)? {
                    OcadEntity::Bytes(bytes) => bytes.as_slice(),
                    OcadEntity::Body(_) => {
                        return Err(AdapterError::invalid("step_read expects a file handle"));
                    }
                };
                let start = Instant::now();
                let result = import_step(bytes, &self.tolerances);
                let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
                let body = result.map_err(AdapterError::failed)?;
                Ok(TimedResult {
                    value: OcadEntity::Body(Box::new(body)),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "step_write" => {
                let body = match handles.get(handle(args, "body")?)? {
                    OcadEntity::Body(body) => body.as_ref(),
                    OcadEntity::Bytes(_) => {
                        return Err(AdapterError::invalid("step_write expects a body handle"));
                    }
                };
                let start = Instant::now();
                let options = ocad_step::StepWriteOptions::default();
                let result = ocad_step::write_step(&[body], &options);
                let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
                let text = result.map_err(|err| AdapterError::failed(err.to_string()))?;
                Ok(TimedResult {
                    value: OcadEntity::Bytes(text.into_bytes()),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            other => Err(AdapterError::unsupported(format!(
                "ocad adapter does not implement {other}"
            ))),
        }
    }

    fn verify(&mut self, entity: &Self::Entity) -> Result<VerifyMetrics, AdapterError> {
        match entity {
            OcadEntity::Body(body) => metrics_for(body, &self.tolerances),
            OcadEntity::Bytes(bytes) => {
                let mut metrics = match import_step(bytes, &self.tolerances) {
                    Ok(body) => metrics_for(&body, &self.tolerances)?,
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

fn metrics_for(body: &Body, tolerances: &Tolerances) -> Result<VerifyMetrics, AdapterError> {
    let options = ocad_healing::HealingOptions::new(*tolerances);
    let analysis = ocad_healing::analyze(body, &options);
    let issues: Vec<String> = analysis
        .defects
        .iter()
        .filter(|defect| defect.is_validity_failure())
        .map(|defect| format!("{defect:?}"))
        .collect();
    let valid = issues.is_empty();
    let solids = body.topo().len_solids();
    let volume = body_volume(body, tolerances).map_err(AdapterError::failed)?;
    let area = body_area(body, tolerances).map_err(AdapterError::failed)?;
    let mut extra = BTreeMap::new();
    extra.insert("solids".to_string(), json!(solids));
    extra.insert("check_issues".to_string(), json!(issues));
    Ok(VerifyMetrics {
        valid,
        closed: valid && solids > 0,
        volume: Some(volume),
        area: Some(area),
        faces: Some(body.topo().len_faces()),
        edges: Some(body.topo().len_edges()),
        vertices: Some(body.topo().len_vertices()),
        extra,
    })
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

fn translate(body: Body, offset: [f64; 3]) -> Body {
    if offset == [0.0, 0.0, 0.0] {
        return body;
    }
    let rigid = Rigid3::new(
        Matrix3::identity(),
        Vector3::new(offset[0], offset[1], offset[2]),
    );
    ocad_build::transformed_body(&body, &rigid)
}

fn build_box(args: &Value) -> Result<(Body, u64), AdapterError> {
    let origin = array3(args, "origin", Some([0.0, 0.0, 0.0]))?;
    let size = array3(args, "size", None)?;
    if !size.iter().all(|&value| value > 0.0) {
        return Err(AdapterError::invalid("box size must be positive"));
    }
    let start = Instant::now();
    let result = ocad_build::prim::box_solid(origin, size[0], size[1], size[2]);
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    let body = result.map_err(|err| AdapterError::failed(err.to_string()))?;
    Ok((body, duration_ns))
}

fn build_cylinder(args: &Value) -> Result<(Body, u64), AdapterError> {
    let origin = array3(args, "origin", Some([0.0, 0.0, 0.0]))?;
    let radius = number(args, "radius")?;
    let height = number(args, "height")?;
    if radius <= 0.0 || height <= 0.0 {
        return Err(AdapterError::invalid(
            "cylinder radius and height must be positive",
        ));
    }
    let start = Instant::now();
    let result = ocad_build::prim::cylinder_solid(radius, height)
        .map(|body| translate(body, origin))
        .map_err(|err| AdapterError::failed(err.to_string()));
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    Ok((result?, duration_ns))
}

fn build_sphere(args: &Value) -> Result<(Body, u64), AdapterError> {
    let center = array3(args, "center", Some([0.0, 0.0, 0.0]))?;
    let radius = number(args, "radius")?;
    if radius <= 0.0 {
        return Err(AdapterError::invalid("sphere radius must be positive"));
    }
    let start = Instant::now();
    let result = ocad_build::prim::sphere_solid(radius)
        .map(|body| translate(body, center))
        .map_err(|err| AdapterError::failed(err.to_string()));
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    Ok((result?, duration_ns))
}

fn build_cone(args: &Value) -> Result<(Body, u64), AdapterError> {
    let origin = array3(args, "origin", Some([0.0, 0.0, 0.0]))?;
    let base = number(args, "base_radius")?;
    let top = number(args, "top_radius")?;
    let height = number(args, "height")?;
    if base < 0.0 || top < 0.0 || base + top <= 0.0 || height <= 0.0 || base == top {
        return Err(AdapterError::invalid("cone radii/height out of range"));
    }
    let start = Instant::now();
    let result = ocad_build::prim::cone_solid(base, top, height)
        .map(|body| translate(body, origin))
        .map_err(|err| AdapterError::failed(err.to_string()));
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    Ok((result?, duration_ns))
}

fn build_torus(args: &Value) -> Result<(Body, u64), AdapterError> {
    let center = array3(args, "center", Some([0.0, 0.0, 0.0]))?;
    let major = number(args, "major_radius")?;
    let minor = number(args, "minor_radius")?;
    if minor <= 0.0 || minor >= major {
        return Err(AdapterError::invalid("torus needs 0 < minor < major"));
    }
    let start = Instant::now();
    let result = ocad_build::prim::torus_solid(major, minor)
        .map(|body| translate(body, center))
        .map_err(|err| AdapterError::failed(err.to_string()));
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    Ok((result?, duration_ns))
}

fn body_handle(handles: &HandleTable<OcadEntity>, id: u64) -> Result<&Body, AdapterError> {
    match handles.get(id)? {
        OcadEntity::Body(body) => Ok(body.as_ref()),
        OcadEntity::Bytes(_) => Err(AdapterError::invalid(format!("handle {id} is not a body"))),
    }
}

fn run_boolean(
    op: &str,
    args: &Value,
    handles: &HandleTable<OcadEntity>,
    tolerances: &Tolerances,
) -> Result<(Body, u64), AdapterError> {
    let a = body_handle(handles, handle(args, "a")?)?;
    let b = body_handle(handles, handle(args, "b")?)?;
    let boolean_op = match op {
        "union" => ocad_modeling::BoolOp::Fuse,
        "difference" => ocad_modeling::BoolOp::Cut,
        "intersection" => ocad_modeling::BoolOp::Common,
        other => {
            return Err(AdapterError::unsupported(format!(
                "unknown boolean {other}"
            )));
        }
    };
    let start = Instant::now();
    let result = ocad_modeling::boolean_with_builder(boolean_op, a, b, tolerances);
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    let body = result.map_err(|err| match err {
        ocad_modeling::BoolError::UnsupportedGeometry(message) => {
            AdapterError::unsupported(message)
        }
        other => AdapterError::failed(other.to_string()),
    })?;
    Ok((body, duration_ns))
}

fn parse_mapped(bytes: &[u8]) -> Result<MappedFile, String> {
    let mut driver = Driver::new();
    let mut mapper = GeometryMapper::new();
    for chunk in bytes.chunks(64 * 1024) {
        driver
            .feed(chunk, &mut mapper)
            .map_err(|error| format!("parse: {error}"))?;
    }
    driver
        .finish(&mut mapper)
        .map_err(|error| format!("parse: {error}"))?;
    mapper.finalize().map_err(|error| format!("map: {error}"))
}

fn import_step(bytes: &[u8], tolerances: &Tolerances) -> Result<Body, String> {
    let file = parse_mapped(bytes)?;
    let bodies = file
        .instantiated_bodies(tolerances)
        .map_err(|error| format!("instantiate: {error}"))?;
    let mut iter = bodies.into_iter();
    let Some(first) = iter.next() else {
        return Err("no bodies in file".to_string());
    };
    if iter.len() == 0 {
        return Ok(first);
    }
    let mut combined = Body::new();
    append_body(&mut combined, &first)?;
    for body in iter {
        append_body(&mut combined, &body)?;
    }
    Ok(combined)
}

fn append_body(dst: &mut Body, src: &Body) -> Result<(), String> {
    let topo = src.topo();
    let vertex_base = dst.topo().len_vertices() as u32;
    let edge_base = dst.topo().len_edges() as u32;
    let face_base = dst.topo().len_faces() as u32;
    let shell_base = dst.topo().len_shells() as u32;
    for index in 0..topo.len_vertices() {
        let vertex = VertexId(index as u32);
        let point = src
            .point(vertex)
            .map_err(|error| format!("STEP body: {error}"))?;
        let tolerance = src.vertex_tolerance(vertex).unwrap_or(1.0e-7);
        dst.add_vertex_with_tolerance(point, tolerance);
    }
    let vertex_map = |vertex: VertexId| VertexId(vertex_base + vertex.0);
    let edge_map = |edge: EdgeId| EdgeId(edge_base + edge.0);
    let face_map = |face: FaceId| FaceId(face_base + face.0);
    let shell_map = |shell: ShellId| ShellId(shell_base + shell.0);
    let map_loop = |loop_: &Loop| Loop {
        uses: loop_
            .uses
            .iter()
            .map(|use_| EdgeUse {
                edge: edge_map(use_.edge),
                sense: use_.sense,
            })
            .collect(),
    };
    for index in 0..topo.len_edges() {
        let edge = EdgeId(index as u32);
        let geometry = src
            .edge(edge)
            .map_err(|error| format!("STEP body: {error}"))?;
        let start = topo
            .edge_start(edge)
            .ok_or_else(|| "STEP body: edge has no start".to_string())?;
        let end = topo
            .edge_end(edge)
            .ok_or_else(|| "STEP body: edge has no end".to_string())?;
        let added = if geometry.degenerated {
            dst.add_degenerated_edge(vertex_map(start), geometry.tolerance)
        } else {
            dst.add_edge(
                vertex_map(start),
                vertex_map(end),
                geometry.curve.clone(),
                geometry.range,
                geometry.tolerance,
            )
        };
        if added.is_none() {
            return Err("STEP body: cannot copy edge".to_string());
        }
    }
    for index in 0..topo.len_faces() {
        let face = FaceId(index as u32);
        let geometry = src
            .face(face)
            .map_err(|error| format!("STEP body: {error}"))?;
        let loops = topo
            .face_loops(face)
            .unwrap_or(&[])
            .iter()
            .map(&map_loop)
            .collect();
        let new_face = dst.add_face(
            loops,
            geometry.surface.clone(),
            geometry.sense,
            geometry.tolerance,
        );
        if let Some(internal) = topo.face_internal_loops(face) {
            for loop_ in internal {
                dst.add_internal_loop(new_face, map_loop(loop_))
                    .map_err(|error| format!("STEP body: {error}"))?;
            }
        }
        dst.set_face_window(new_face, geometry.window)
            .map_err(|error| format!("STEP body: {error}"))?;
        dst.set_face_outer(new_face, geometry.outer.clone())
            .map_err(|error| format!("STEP body: {error}"))?;
        for pcurve in &geometry.pcurves {
            let mapped = Pcurve {
                edge: edge_map(pcurve.edge),
                curve: pcurve.curve.clone(),
                range: pcurve.range,
                sense: pcurve.sense,
            };
            dst.add_face_pcurve(new_face, mapped)
                .map_err(|error| format!("STEP body: {error}"))?;
        }
    }
    for index in 0..topo.len_shells() {
        let shell = ShellId(index as u32);
        let faces = topo
            .shell_faces(shell)
            .unwrap_or(&[])
            .iter()
            .map(|use_| FaceUse {
                face: face_map(use_.face),
                sense: use_.sense,
            })
            .collect();
        let tolerance = src.shell_tolerance(shell).unwrap_or(1.0e-7);
        dst.add_shell(faces, tolerance);
    }
    for index in 0..topo.len_solids() {
        let solid = SolidId(index as u32);
        let shell = topo
            .solid_shell(solid)
            .ok_or_else(|| "STEP body: solid has no shell".to_string())?;
        let voids = topo
            .solid_voids(solid)
            .unwrap_or(&[])
            .iter()
            .map(|void| shell_map(*void))
            .collect();
        dst.add_solid_with_voids(shell_map(shell), voids)
            .ok_or_else(|| "STEP body: cannot copy solid".to_string())?;
    }
    Ok(())
}

fn body_volume(body: &Body, tolerances: &Tolerances) -> Result<f64, String> {
    let mut total = 0.0;
    for index in 0..body.topo().len_solids() {
        let value = ocad_topoalgo::solid_volume(body, SolidId(index as u32), tolerances)
            .map_err(|error| format!("volume: {error}"))?;
        total += value;
    }
    Ok(total)
}

fn body_area(body: &Body, tolerances: &Tolerances) -> Result<f64, String> {
    let mut total = 0.0;
    if body.topo().len_solids() > 0 {
        for index in 0..body.topo().len_solids() {
            let value = ocad_topoalgo::solid_area(body, SolidId(index as u32), tolerances)
                .map_err(|error| format!("area: {error}"))?;
            total += value;
        }
    } else {
        for index in 0..body.topo().len_faces() {
            let face = FaceId(index as u32);
            let use_ = FaceUse {
                face,
                sense: ocad_topo::Sense::Forward,
            };
            let value = ocad_topoalgo::face_area(body, &use_, tolerances)
                .map_err(|error| format!("area: {error}"))?;
            total += value;
        }
    }
    Ok(total)
}

fn main() -> ExitCode {
    match serve(OcadBackend::new()) {
        Ok(()) => ExitCode::SUCCESS,
        Err(err) => {
            eprintln!("ocad adapter: {err}");
            ExitCode::FAILURE
        }
    }
}
