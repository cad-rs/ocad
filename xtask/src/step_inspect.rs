//! Inspects one STEP file: parser summary, mapped geometry/topology counts,
//! and optional round-trip volume and per-face diagnostics.

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;
use std::fs;

use ocad_brep::{Body, Curve3, Surface};
use ocad_math::Tolerances;
use ocad_step::{
    CountingSink, Driver, GeometryMapper, MappedCurve, MappedFile, MappedSurface, StepPart,
    StepWriteOptions, write_parts,
};
use ocad_topo::SolidId;
use ocad_topoalgo::domain::planar_loop_area_along;
use ocad_topoalgo::measure::{face_volume, solid_volume};

pub fn run(args: &[String]) -> Result<(), String> {
    let mut path: Option<String> = None;
    let mut geometry = false;
    let mut volume = false;
    for arg in args {
        match arg.as_str() {
            "--geometry" => geometry = true,
            "--volume" => volume = true,
            other if other.starts_with("--") => {
                return Err(format!("unknown step-inspect argument {other}"));
            }
            other => {
                if path.is_some() {
                    return Err("step-inspect takes one file path".into());
                }
                path = Some(other.to_string());
            }
        }
    }
    let path = path.ok_or_else(|| {
        "usage: cargo xtask step-inspect <FILE> [--geometry] [--volume]".to_string()
    })?;
    let bytes = fs::read(&path).map_err(|error| format!("cannot read {path}: {error}"))?;

    let mut driver = Driver::new();
    let mut sink = CountingSink::new();
    for chunk in bytes.chunks(64 * 1024) {
        driver
            .feed(chunk, &mut sink)
            .map_err(|error| format!("parse: {error}"))?;
    }
    driver
        .finish(&mut sink)
        .map_err(|error| format!("parse: {error}"))?;
    println!("file: {:?}", sink.file_name());
    println!("schemas: {:?}", sink.schemas());
    println!("total entities: {}", sink.total());
    println!("assembly instances: {}", sink.assembly_instances());
    let mut top: Vec<_> = sink.counts().iter().collect();
    top.sort_by(|left, right| right.1.cmp(left.1).then(left.0.cmp(right.0)));
    for (keyword, count) in top.into_iter().take(15) {
        println!("{count:>7}  {keyword}");
    }

    if !geometry && !volume {
        return Ok(());
    }
    let file = map_file(&bytes)?;
    if geometry {
        print_geometry(&file);
    }
    if volume {
        print_volumes(&file)?;
    }
    Ok(())
}

fn map_file(bytes: &[u8]) -> Result<MappedFile, String> {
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

fn print_geometry(file: &MappedFile) {
    let (points, directions, vectors, frames, curves, surfaces) = file.model.sizes();
    let (frames2d, curves2d) = file.model.sizes2d();
    println!("total entities: {}", file.total());
    println!(
        "geometry: {points} points, {directions} directions, {vectors} vectors, {frames} frames, \
{curves} curves, {surfaces} surfaces; 2D: {frames2d} frames, {curves2d} curves"
    );
    println!(
        "topology: {} faces, {} shells, {} solids, {} edge_curves, {} oriented_edges, \
{} vertex_points, {} surface_curves, {} pcurves, {} bounds, {} loops",
        file.faces.len(),
        file.shells.len(),
        file.solids.len(),
        file.edge_curves.len(),
        file.oriented_edges.len(),
        file.vertex_points.len(),
        file.surface_curves.len(),
        file.pcurves.len(),
        file.bounds.len(),
        file.loops.len(),
    );
    let (mut planes, mut splines_surface) = (0usize, 0usize);
    for (_, surface) in file.model.iter_surfaces() {
        match surface {
            MappedSurface::Plane(_) => planes += 1,
            MappedSurface::Spline(_) => splines_surface += 1,
            _ => {}
        }
    }
    println!("surface kinds: {planes} planes, {splines_surface} spline surfaces");
    let (mut lines, mut circles, mut splines_curve) = (0usize, 0usize, 0usize);
    for (_, curve) in file.model.iter_curves() {
        match curve {
            MappedCurve::Line(_, _) => lines += 1,
            MappedCurve::Circle(_) => circles += 1,
            MappedCurve::Spline(_) => splines_curve += 1,
            _ => {}
        }
    }
    println!("curve kinds: {lines} lines, {circles} circles, {splines_curve} spline curves");
    println!("unsupported: {:?}", file.unsupported);
    println!("skip reasons: {:?}", file.skip_reasons);
    println!("products: {}", file.assembly().products.len());
    println!("occurrences: {}", file.assembly().occurrences.len());
}

fn print_volumes(file: &MappedFile) -> Result<(), String> {
    let t = Tolerances::spike();
    let bodies = file
        .instantiated_bodies(&t)
        .map_err(|error| format!("instantiate: {error}"))?;
    println!("{}", volume_report(&bodies, &t)?);
    let parts: Vec<StepPart> = bodies
        .iter()
        .map(|body| StepPart {
            body: body.clone(),
            name: String::new(),
            colour: None,
            transparency: None,
            labels: Default::default(),
            groups: Default::default(),
            source: None,
            face_colours: BTreeMap::new(),
            hidden_faces: BTreeSet::new(),
            edge_colours: BTreeMap::new(),
            hidden_edges: BTreeSet::new(),
            hidden: false,
        })
        .collect();
    let text = write_parts(&parts, &StepWriteOptions::default())
        .map_err(|error| format!("write: {error}"))?;
    let back = map_file(text.as_bytes())?;
    let bodies_back = back
        .instantiated_bodies(&t)
        .map_err(|error| format!("re-instantiate: {error}"))?;
    println!("--- round-trip ---");
    println!("{}", volume_report(&bodies_back, &t)?);
    Ok(())
}

fn volume_report(bodies: &[Body], t: &Tolerances) -> Result<String, String> {
    let mut out = String::new();
    for (index, body) in bodies.iter().enumerate() {
        for solid_index in 0..body.topo().len_solids() {
            let solid = SolidId(solid_index as u32);
            match solid_volume(body, solid, t) {
                Ok(volume) => {
                    let _ = writeln!(out, "body {index} solid {solid_index}: {volume:.12e}");
                }
                Err(error) => {
                    let _ = writeln!(out, "body {index} solid {solid_index}: err {error:?}");
                }
            }
        }
        let faces = match body.solid_faces(SolidId(0)) {
            Ok(faces) => faces,
            Err(_) => continue,
        };
        for (face_index, use_) in faces.iter().enumerate() {
            let surface = body.face(use_.face).ok().map(|geometry| &geometry.surface);
            let kind = match surface {
                Some(Surface::Torus(torus)) => {
                    format!(
                        "torus R={} r={}",
                        torus.major_radius(),
                        torus.minor_radius()
                    )
                }
                Some(Surface::Cylinder(_)) => "cylinder".to_string(),
                Some(Surface::Sphere(_)) => "sphere".to_string(),
                Some(Surface::Cone(_)) => "cone".to_string(),
                Some(Surface::Plane(plane)) => {
                    format!("plane o={:?} n={:?}", plane.origin(), plane.normal())
                }
                Some(_) => "other".to_string(),
                None => "?".to_string(),
            };
            let loops = body
                .topo()
                .face_loops(use_.face)
                .map(|loops| loops.len())
                .unwrap_or(0);
            let uses: usize = body
                .topo()
                .face_loops(use_.face)
                .map(|loops| loops.iter().map(|lp| lp.uses.len()).sum())
                .unwrap_or(0);
            let mut edge_texts = Vec::new();
            if let Some(loops) = body.topo().face_loops(use_.face) {
                for lp in loops {
                    for edge_use in &lp.uses {
                        if let Ok(geometry) = body.edge(edge_use.edge) {
                            let text = match &geometry.curve {
                                Curve3::Circle(circle) => format!(
                                    "circle c={:?} r={:.6}",
                                    circle.center(),
                                    circle.radius()
                                ),
                                Curve3::Line(line) => format!("line o={:?}", line.origin()),
                                other => format!("{other:?}"),
                            };
                            edge_texts.push(text);
                        }
                    }
                }
            }
            let _ = writeln!(
                out,
                "  body {index} face {face_index} {kind} loops={loops} uses={uses} edges={edge_texts:?}"
            );
            if let Some(Surface::Plane(plane)) = surface {
                let normal = body.face_outward_normal(use_.face, plane.normal());
                if let Some(loops) = body.topo().face_loops(use_.face) {
                    for (loop_index, lp) in loops.iter().enumerate() {
                        let area = planar_loop_area_along(body, use_.face, loop_index, normal);
                        let mut details = Vec::new();
                        for edge_use in &lp.uses {
                            if let Ok(geometry) = body.edge(edge_use.edge) {
                                let normal = match &geometry.curve {
                                    Curve3::Circle(circle) => format!(" n={:?}", circle.normal()),
                                    _ => String::new(),
                                };
                                details.push(format!(
                                    "range=({:.6},{:.6}) sense={:?} fwd={}{}",
                                    geometry.range.0,
                                    geometry.range.1,
                                    edge_use.sense,
                                    edge_use.sense.is_forward(),
                                    normal
                                ));
                            }
                        }
                        let _ = writeln!(
                            out,
                            "    body {index} face {face_index} loop {loop_index} n_out={normal:?} area={area:?} {details:?}"
                        );
                    }
                }
            }
            match face_volume(body, use_, t) {
                Ok(volume) => {
                    let _ = writeln!(
                        out,
                        "  body {index} face {face_index} {kind} loops={loops} uses={uses}: {volume:.6e}"
                    );
                }
                Err(error) => {
                    let _ = writeln!(
                        out,
                        "  body {index} face {face_index} {kind} loops={loops} uses={uses}: err {error:?}"
                    );
                }
            }
        }
    }
    Ok(out)
}
