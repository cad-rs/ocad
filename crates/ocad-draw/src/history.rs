//! DRAW operation-history commands: `setfillhistory`, `savehistory`,
//! `modified`, `generated` and `isdeleted`.
//!
//! The DRAW history surface mirrors the reference's `BRepTools_History`
//! contract: input subshapes map to the result subshapes they generated or
//! modified, and `isdeleted` reports shapes that vanished without a
//! replacement. The kernel's offset operations expose their provenance
//! records (`OffsetSheetRecord`), which this module translates into the
//! reference's face/edge/vertex relations.

use std::collections::{BTreeMap, BTreeSet};

use ocad_brep::Body;
use ocad_modeling::{OffsetSheetRecord, SheetRole};
use ocad_topo::{EdgeId, FaceId, SolidId, VertexId};

use crate::session::{Session, real};
use crate::shapes::{edge_body, face_body};
use crate::topology::merge_bodies;

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum SourceEntity {
    Vertex(VertexId),
    Edge(EdgeId),
    Face(FaceId),
    Solid(SolidId),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum ResultEntity {
    Edge(EdgeId),
    Face(FaceId),
}

/// One operation's provenance: the input shape snapshot, the output shape
/// snapshot, and the generated/modified/removed maps between their local
/// entity ids.
#[derive(Clone)]
pub(crate) struct OperationHistory {
    source: Body,
    result: Body,
    generated: BTreeMap<SourceEntity, Vec<ResultEntity>>,
    modified: BTreeMap<SourceEntity, Vec<ResultEntity>>,
    removed: BTreeSet<SourceEntity>,
}

fn push_unique<T: Ord>(values: &mut Vec<T>, value: T) {
    if !values.contains(&value) {
        values.push(value);
    }
}

impl OperationHistory {
    /// Builds the history of one offset operation from the kernel's
    /// `OffsetSheetRecord` provenance.
    pub(crate) fn from_offset(source: &Body, result: &Body, records: &[OffsetSheetRecord]) -> Self {
        let mut generated: BTreeMap<SourceEntity, Vec<ResultEntity>> = BTreeMap::new();
        let mut face_displacement: BTreeMap<FaceId, f64> = BTreeMap::new();
        for record in records {
            match record.role {
                SheetRole::OffsetFace {
                    source: source_face,
                    displacement,
                    ..
                } => {
                    face_displacement.insert(source_face, displacement);
                    push_unique(
                        generated
                            .entry(SourceEntity::Face(source_face))
                            .or_default(),
                        ResultEntity::Face(record.output_face),
                    );
                }
                SheetRole::StepWall { edge } | SheetRole::RoundEdge { edge } => {
                    push_unique(
                        generated.entry(SourceEntity::Edge(edge)).or_default(),
                        ResultEntity::Face(record.output_face),
                    );
                }
                SheetRole::ApexCap { vertex } | SheetRole::RoundVertex { vertex } => {
                    let source_face = record.source_face;
                    if let Some(&displacement) = face_displacement.get(&source_face)
                        && displacement.abs() > 1.0e-12
                    {
                        push_unique(
                            generated
                                .entry(SourceEntity::Face(source_face))
                                .or_default(),
                            ResultEntity::Face(record.output_face),
                        );
                    }
                    let _ = vertex;
                }
            }
        }

        // Edges whose adjacent faces share the offset on both sides have no
        // wall of their own; the reference still relates such an edge to the
        // offset faces incident to it. Restrict the fallback to faces that
        // actually moved, so a source edge on a fixed face does not invent a
        // history image from the unchanged geometry.
        let mut face_records: BTreeMap<FaceId, Vec<ResultEntity>> = BTreeMap::new();
        for record in records {
            if let SheetRole::OffsetFace {
                source: source_face,
                displacement,
                ..
            } = record.role
                && displacement.abs() > 1.0e-12
            {
                push_unique(
                    face_records.entry(source_face).or_default(),
                    ResultEntity::Face(record.output_face),
                );
            }
        }
        for edge_index in 0..source.topo().len_edges() as u32 {
            let edge = EdgeId(edge_index);
            if !generated
                .get(&SourceEntity::Edge(edge))
                .is_some_and(|list| !list.is_empty())
            {
                let mut outputs = Vec::new();
                for face_index in 0..source.topo().len_faces() as u32 {
                    let face = FaceId(face_index);
                    let mut incident = false;
                    for loop_ in source.topo().face_loops(face).unwrap_or(&[]).iter().chain(
                        source
                            .topo()
                            .face_internal_loops(face)
                            .unwrap_or(&[])
                            .iter(),
                    ) {
                        if loop_.uses.iter().any(|use_| use_.edge == edge) {
                            incident = true;
                            break;
                        }
                    }
                    if incident && let Some(results) = face_records.get(&face) {
                        for &result in results {
                            push_unique(&mut outputs, result);
                        }
                    }
                }
                if !outputs.is_empty() {
                    generated.insert(SourceEntity::Edge(edge), outputs);
                }
            }
        }

        // A source vertex generates the edge where the new walls meet. Build
        // that relation from the generated faces of the incident edges/faces
        // and anchor it at the nearest result edge to the source vertex.
        for vertex_index in 0..source.topo().len_vertices() as u32 {
            let vertex = VertexId(vertex_index);
            let Ok(point) = source.point(vertex) else {
                continue;
            };
            let mut incident = false;
            let mut candidate_faces: BTreeSet<FaceId> = BTreeSet::new();
            for edge_index in 0..source.topo().len_edges() as u32 {
                let edge = EdgeId(edge_index);
                let touches = source.topo().edge_start(edge) == Some(vertex)
                    || source.topo().edge_end(edge) == Some(vertex);
                if !touches {
                    continue;
                }
                incident = true;
                if let Some(results) = generated.get(&SourceEntity::Edge(edge)) {
                    for result in results {
                        if let ResultEntity::Face(face) = result {
                            candidate_faces.insert(*face);
                        }
                    }
                }
            }
            for face_index in 0..source.topo().len_faces() as u32 {
                let face = FaceId(face_index);
                let mut touches = false;
                for loop_ in source.topo().face_loops(face).unwrap_or(&[]) {
                    for use_ in &loop_.uses {
                        if source.topo().edge_start(use_.edge) == Some(vertex)
                            || source.topo().edge_end(use_.edge) == Some(vertex)
                        {
                            touches = true;
                            break;
                        }
                    }
                }
                if touches {
                    incident = true;
                    if let Some(results) = generated.get(&SourceEntity::Face(face)) {
                        for result in results {
                            if let ResultEntity::Face(output) = result {
                                candidate_faces.insert(*output);
                            }
                        }
                    }
                }
            }
            if !incident {
                continue;
            }
            let mut candidate_edges: BTreeSet<EdgeId> = BTreeSet::new();
            for face in candidate_faces {
                for loop_ in result.topo().face_loops(face).unwrap_or(&[]) {
                    for use_ in &loop_.uses {
                        candidate_edges.insert(use_.edge);
                    }
                }
                for loop_ in result.topo().face_internal_loops(face).unwrap_or(&[]) {
                    for use_ in &loop_.uses {
                        candidate_edges.insert(use_.edge);
                    }
                }
            }
            let mut best: Option<(f64, EdgeId)> = None;
            for edge in candidate_edges {
                let Ok(geometry) = result.edge(edge) else {
                    continue;
                };
                if geometry.degenerated {
                    continue;
                }
                let (start, end) = geometry.range;
                let mut distance = f64::INFINITY;
                for k in 0..=8 {
                    let t = start + (end - start) * (k as f64 / 8.0);
                    if let Ok(sample) = geometry.curve.point(t) {
                        distance = distance.min((sample - point).norm_squared());
                    }
                }
                if best.is_none_or(|(current, _)| distance < current) {
                    best = Some((distance, edge));
                }
            }
            if let Some((_, edge)) = best {
                generated
                    .entry(SourceEntity::Vertex(vertex))
                    .or_default()
                    .push(ResultEntity::Edge(edge));
            }
        }

        Self {
            source: source.clone(),
            result: result.clone(),
            generated,
            modified: BTreeMap::new(),
            removed: BTreeSet::new(),
        }
    }

    fn match_source(&self, shape: &Body) -> Result<SourceEntity, String> {
        let topo = shape.topo();
        // A solid body carries its shell/solid wrapper; a face extraction has
        // a face record without a shell; an edge/vertex extraction has no
        // faces at all.
        if topo.len_solids() > 0 {
            if topo.len_solids() == 1 && self.source.topo().len_solids() > 0 {
                let source_topo = self.source.topo();
                if topo.len_vertices() == source_topo.len_vertices() {
                    let mut same = true;
                    for index in 0..topo.len_vertices() as u32 {
                        let vertex = VertexId(index);
                        let (Ok(a), Ok(b)) = (shape.point(vertex), self.source.point(vertex))
                        else {
                            same = false;
                            break;
                        };
                        if (a - b).norm() > 1.0e-5 {
                            same = false;
                            break;
                        }
                    }
                    if same {
                        return Ok(SourceEntity::Solid(SolidId(0)));
                    }
                }
            }
            return Err("History is not supported for this kind of shape.".to_string());
        }
        if topo.len_faces() == 1 && topo.len_shells() == 0 {
            let face = crate::offset::find_face(&self.source, shape)
                .ok_or_else(|| "History is not supported for this kind of shape.".to_string())?;
            return Ok(SourceEntity::Face(face));
        }
        if topo.len_faces() == 0 && topo.len_edges() == 1 && topo.len_shells() == 0 {
            let find_edge = |body: &Body| -> Option<EdgeId> {
                let query = shape.edge(EdgeId(0)).ok()?;
                if query.degenerated {
                    return None;
                }
                let sample =
                    |body: &Body, edge: EdgeId, fractions: &[f64]| -> Vec<nalgebra::Point3<f64>> {
                        let Ok(geometry) = body.edge(edge) else {
                            return Vec::new();
                        };
                        if geometry.degenerated {
                            return Vec::new();
                        }
                        let (start, end) = geometry.range;
                        fractions
                            .iter()
                            .filter_map(|&f| geometry.curve.point(start + (end - start) * f).ok())
                            .collect()
                    };
                let fractions = [0.0, 0.25, 0.5, 0.75, 1.0];
                let query_points = sample(shape, EdgeId(0), &fractions);
                for index in 0..body.topo().len_edges() as u32 {
                    let edge = EdgeId(index);
                    let forward = sample(body, edge, &fractions);
                    let reverse = sample(body, edge, &[1.0, 0.75, 0.5, 0.25, 0.0]);
                    let close = |points: &[nalgebra::Point3<f64>]| -> bool {
                        points.len() == query_points.len()
                            && points
                                .iter()
                                .zip(&query_points)
                                .all(|(a, b)| (*a - *b).norm() <= 1.0e-5)
                    };
                    if close(&forward) || close(&reverse) {
                        return Some(edge);
                    }
                }
                None
            };
            if let Some(edge) = find_edge(&self.source) {
                return Ok(SourceEntity::Edge(edge));
            }
            return Err("History is not supported for this kind of shape.".to_string());
        }
        if topo.len_faces() == 0
            && topo.len_edges() == 0
            && topo.len_shells() == 0
            && topo.len_vertices() == 1
        {
            let point = shape
                .point(VertexId(0))
                .map_err(|_| "History is not supported for this kind of shape.".to_string())?;
            for index in 0..self.source.topo().len_vertices() as u32 {
                let vertex = VertexId(index);
                if let Ok(candidate) = self.source.point(vertex)
                    && (candidate - point).norm() <= 1.0e-5
                {
                    return Ok(SourceEntity::Vertex(vertex));
                }
            }
            return Err("History is not supported for this kind of shape.".to_string());
        }
        Err("History is not supported for this kind of shape.".to_string())
    }

    fn body_for_entities(&self, entities: &[ResultEntity]) -> Result<Option<Body>, String> {
        let mut parts = Vec::with_capacity(entities.len());
        for entity in entities {
            let part = match entity {
                ResultEntity::Face(face) => face_body(&self.result, *face)?,
                ResultEntity::Edge(edge) => edge_body(&self.result, *edge)?,
            };
            parts.push(part);
        }
        if parts.is_empty() {
            return Ok(None);
        }
        if parts.len() == 1 {
            return Ok(parts.into_iter().next());
        }
        Ok(Some(merge_bodies(&parts)))
    }

    fn query_generated(&self, shape: &Body) -> Result<Option<Body>, String> {
        let key = self.match_source(shape)?;
        match self.generated.get(&key) {
            Some(entities) => self.body_for_entities(entities),
            None => Ok(None),
        }
    }

    fn query_modified(&self, shape: &Body) -> Result<Option<Body>, String> {
        let key = self.match_source(shape)?;
        match self.modified.get(&key) {
            Some(entities) => self.body_for_entities(entities),
            None => Ok(None),
        }
    }

    fn query_removed(&self, shape: &Body) -> Result<bool, String> {
        let key = self.match_source(shape)?;
        Ok(self.removed.contains(&key))
    }
}

/// `setfillhistory [flag]`: queries or toggles history collection.
pub fn setfillhistory(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() > 1 {
        return Err(String::new());
    }
    if args.is_empty() {
        return Ok(format!(
            "Filling of the history is {}.",
            if session.history_needed {
                "enabled"
            } else {
                "disabled"
            }
        ));
    }
    let value = real(session, &args[0])? as i32;
    session.history_needed = value != 0;
    Ok(String::new())
}

/// `savehistory name`: stores the prepared history under a DRAW name.
pub fn savehistory(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() != 1 {
        return Err(String::new());
    }
    let Some(history) = session.history.clone() else {
        return Err("No history has been prepared yet.".to_string());
    };
    session.histories.insert(args[0].clone(), history);
    Ok(String::new())
}

fn get_history<'a>(session: &'a Session, name: &str) -> Result<&'a OperationHistory, String> {
    session
        .histories
        .get(name)
        .ok_or_else(|| format!("History with the name {name} does not exist."))
}

fn get_shape(session: &Session, name: &str) -> Result<Body, String> {
    session
        .shape(name)
        .ok_or_else(|| format!("{name} is a null shape."))
}

/// `modified result history shape`.
pub fn modified(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() != 3 {
        return Err(String::new());
    }
    let body = {
        let history = get_history(session, &args[1])?;
        let shape = get_shape(session, &args[2])?;
        history.query_modified(&shape)?
    };
    match body {
        Some(body) => {
            session.set_shape(&args[0], body);
            Ok(String::new())
        }
        None => Ok("The shape has not been modified.".to_string()),
    }
}

/// `generated result history shape`.
pub fn generated(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() != 3 {
        return Err(String::new());
    }
    let body = {
        let history = get_history(session, &args[1])?;
        let shape = get_shape(session, &args[2])?;
        history.query_generated(&shape)?
    };
    match body {
        Some(body) => {
            session.set_shape(&args[0], body);
            Ok(String::new())
        }
        None => Ok("No shapes were generated from the shape.".to_string()),
    }
}

/// `isdeleted history shape`.
pub fn isdeleted(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() != 2 {
        return Err(String::new());
    }
    let history = get_history(session, &args[0])?;
    let shape = get_shape(session, &args[1])?;
    Ok(if history.query_removed(&shape)? {
        "Deleted.".to_string()
    } else {
        "Not deleted.".to_string()
    })
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::offset::{offsetload, offsetonface, offsetparameter, offsetperform};
    use crate::props::sprops;
    use crate::shapes::explode;
    use ocad_topo::{FaceUse, Sense};

    #[test]
    fn offset_history_maps_faces_edges_and_vertices() {
        let mut session = Session::new();
        crate::commands::box_cmd(
            &mut session,
            &["b".into(), "10".into(), "10".into(), "10".into()],
        )
        .unwrap();
        let faces = explode(&mut session, &["b".into(), "f".into()]).unwrap();
        let face = faces.split_whitespace().next().unwrap().to_string();
        let edges = explode(&mut session, &[face.clone(), "e".into()]).unwrap();
        offsetparameter(&mut session, &["1e-7".into(), "c".into(), "i".into()]).unwrap();
        offsetload(&mut session, &["b".into(), "0".into()]).unwrap();
        offsetonface(&mut session, &[face.clone(), "1".into()]).unwrap();
        offsetperform(&mut session, &["result".into()]).unwrap();
        savehistory(&mut session, &["h".into()]).unwrap();

        generated(&mut session, &["gf".into(), "h".into(), face.clone()]).unwrap();
        let mapped = session.shape("gf").unwrap();
        assert_eq!(mapped.topo().len_faces(), 1);
        let source = session.shape(&face).unwrap();
        let area = |body: &Body| {
            ocad_topoalgo::face_area(
                body,
                &FaceUse {
                    face: FaceId(0),
                    sense: Sense::Forward,
                },
                &crate::bodies::t(),
            )
            .unwrap()
        };
        assert!((area(&mapped) - area(&source)).abs() < 1.0e-6);
        let mapped_props = sprops(&mut session, &["gf".into()]).unwrap();
        let source_props = sprops(&mut session, std::slice::from_ref(&face)).unwrap();
        // sprops carries the center of gravity, which legitimately moves
        // with the offset; congruence is the mass line.
        let mass = |props: &str| {
            props
                .lines()
                .find(|line| line.contains("Mass"))
                .expect("sprops prints a mass line")
                .to_string()
        };
        assert_eq!(mass(&mapped_props), mass(&source_props));

        for (index, edge_name) in edges.split_whitespace().enumerate() {
            let output = format!("ge{index}");
            generated(
                &mut session,
                &[output.clone(), "h".into(), edge_name.into()],
            )
            .unwrap();
            let body = session.shape(&output).unwrap();
            assert_eq!(body.topo().len_faces(), 1, "{edge_name}");
        }
        let vertices = explode(&mut session, &[face.clone(), "v".into()]).unwrap();
        for (index, vertex_name) in vertices.split_whitespace().enumerate() {
            let output = format!("gv{index}");
            generated(
                &mut session,
                &[output.clone(), "h".into(), vertex_name.into()],
            )
            .unwrap();
            let body = session.shape(&output).unwrap();
            assert_eq!(body.topo().len_edges(), 1, "{vertex_name}");
        }
        let deleted = isdeleted(&mut session, &["h".into(), face.clone()]).unwrap();
        assert_eq!(deleted, "Not deleted.");
        let query = setfillhistory(&mut session, &[]).unwrap();
        assert_eq!(query, "Filling of the history is enabled.");
        setfillhistory(&mut session, &["0".into()]).unwrap();
        let query = setfillhistory(&mut session, &[]).unwrap();
        assert_eq!(query, "Filling of the history is disabled.");
        let missing =
            generated(&mut session, &["g".into(), "nosuch".into(), face.clone()]).unwrap_err();
        assert_eq!(missing, "History with the name nosuch does not exist.");
    }
}
