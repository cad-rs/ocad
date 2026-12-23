//! ISO 10303-21 writer for tessellated shape records.
//!
//! The writer keeps every coordinates-list, tessellated-face, tessellated-edge
//! and tessellated-solid/shell entity id from the mapped file. Linear faces
//! are written as `TRIANGULATED_FACE`, cubic Bezier faces as
//! `CUBIC_BEZIER_TRIANGULATED_FACE`, and all four tessellated-edge subtypes
//! are emitted with one-based point indices. References outside these records
//! are emitted as inert placeholders unless the caller supplies their entity
//! text through [`write_tessellated_step_with_external`].

use std::collections::{BTreeMap, BTreeSet};

use crate::entity_writer::{
    EntityTable, ReferenceRole, ReferenceRoles, domain_entities, standalone_text, validate_external,
};
use crate::geom::MappedFile;
use crate::write::{StepWriteOptions, WriteError, real, validate_write_options};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum RefRole {
    Context,
    Item,
}

impl ReferenceRole for RefRole {
    fn priority(self) -> u8 {
        match self {
            Self::Context => 2,
            Self::Item => 1,
        }
    }
}

struct TessellatedWriter<'a> {
    table: EntityTable<'a>,
    refs: ReferenceRoles<RefRole>,
    file: &'a MappedFile,
}

/// Writes the tessellated shape records of a mapped file as a deterministic
/// standalone STEP file.
pub fn write_tessellated_step(
    file: &MappedFile,
    options: &StepWriteOptions,
) -> Result<String, WriteError> {
    write_tessellated_step_with_external(file, options, &BTreeMap::new())
}

/// Writes the tessellated shape records of a mapped file as a deterministic
/// standalone STEP file. `external` maps source entity ids to complete Part 21
/// bodies (`KEYWORD(...)`, without `#id=` and `;`) for referenced entities
/// outside the tessellated records, such as linked faces, surfaces and edges.
pub fn write_tessellated_step_with_external(
    file: &MappedFile,
    options: &StepWriteOptions,
    external: &BTreeMap<u64, String>,
) -> Result<String, WriteError> {
    let (_, rows) = tessellated_rows_with_external(file, options, external)?;
    Ok(standalone_text(&rows, options, "ocad tessellated export"))
}

fn tessellated_rows_with_external(
    file: &MappedFile,
    options: &StepWriteOptions,
    external: &BTreeMap<u64, String>,
) -> Result<(BTreeSet<u64>, BTreeMap<u64, String>), WriteError> {
    if tessellated_model_is_empty(file) {
        return Err(WriteError::Invalid("empty tessellated model"));
    }
    validate_write_options(options)?;
    validate_external(external)?;
    validate_model(file)?;
    let base = model_max_id(file).max(external.keys().copied().max().unwrap_or(0));
    let mut writer = TessellatedWriter {
        table: EntityTable::new(options, external, base + 1),
        refs: ReferenceRoles::default(),
        file,
    };
    writer.emit_records()?;
    let defined = writer.table.rows.keys().copied().collect();
    let rows = writer.finish_rows()?;
    Ok((defined, rows))
}

pub(crate) fn tessellated_entities_with_external(
    file: &MappedFile,
    options: &StepWriteOptions,
    external: &BTreeMap<u64, String>,
) -> Result<BTreeMap<u64, String>, WriteError> {
    let (defined, rows) = tessellated_rows_with_external(file, options, external)?;
    Ok(domain_entities(&defined, rows, external))
}

pub(crate) fn tessellated_model_is_empty(file: &MappedFile) -> bool {
    file.coordinates_lists.is_empty()
        && file.tessellated_faces.is_empty()
        && file.tessellated_edges.is_empty()
        && file.tessellated_vertices.is_empty()
        && file.tessellated_wires.is_empty()
        && file.tessellated_point_sets.is_empty()
        && file.triangulated_surface_sets.is_empty()
        && file.tessellated_accuracy_representations.is_empty()
        && file.tessellated_shapes.is_empty()
}

fn validate_model(file: &MappedFile) -> Result<(), WriteError> {
    let mut ids = BTreeSet::new();
    for list in &file.coordinates_lists {
        if list.id == 0 {
            return Err(WriteError::Invalid("tessellated entity id must be nonzero"));
        }
        if !ids.insert(list.id) {
            return Err(WriteError::Invalid("duplicate tessellated entity id"));
        }
    }
    for face in &file.tessellated_faces {
        if face.id == 0 || face.coordinates == 0 {
            return Err(WriteError::Invalid("tessellated entity id must be nonzero"));
        }
        if !ids.insert(face.id) {
            return Err(WriteError::Invalid("duplicate tessellated entity id"));
        }
        if !face.triangles.is_empty() && !face.cubic_triangles.is_empty() {
            return Err(WriteError::Invalid(
                "tessellated face mixes linear and cubic triangles",
            ));
        }
        if face.cubic_triangles.is_empty() {
            let coordinate_count = file
                .coordinates_lists
                .iter()
                .find(|list| list.id == face.coordinates)
                .map_or(0, |list| list.points.len());
            let node_count = if face.point_index.is_empty() {
                coordinate_count
            } else {
                face.point_index.len()
            };
            if face
                .point_index
                .iter()
                .any(|&index| index as usize >= coordinate_count)
            {
                return Err(WriteError::Invalid("tessellated point index out of range"));
            }
            if face.point_index.is_empty() && !face.node_triangles.is_empty() {
                return Err(WriteError::Invalid(
                    "tessellated node triangles without a point index",
                ));
            }
            if face.node_triangles.len() != face.triangles.len() && !face.point_index.is_empty() {
                return Err(WriteError::Invalid(
                    "tessellated node triangle count mismatch",
                ));
            }
            if face.node_triangles.iter().flatten().any(|&index| {
                face.point_index.is_empty() || index as usize >= face.point_index.len()
            }) || face
                .triangles
                .iter()
                .flatten()
                .any(|&index| index as usize >= coordinate_count)
            {
                return Err(WriteError::Invalid(
                    "tessellated triangle index out of range",
                ));
            }
            if face
                .strips
                .iter()
                .chain(face.fans.iter())
                .flatten()
                .any(|&index| index as usize >= node_count)
            {
                return Err(WriteError::Invalid(
                    "tessellated primitive index out of range",
                ));
            }
            if !face.normals.is_empty()
                && face.normals.len() != 1
                && face.normals.len() != node_count
            {
                return Err(WriteError::Invalid("tessellated normal count mismatch"));
            }
            if face
                .normals
                .iter()
                .flatten()
                .any(|value| !value.is_finite())
            {
                return Err(WriteError::NonFinite("tessellated normal"));
            }
        }
    }
    for edge in &file.tessellated_edges {
        if edge.id == 0 || edge.coordinates == 0 {
            return Err(WriteError::Invalid("tessellated entity id must be nonzero"));
        }
        if !ids.insert(edge.id) {
            return Err(WriteError::Invalid("duplicate tessellated entity id"));
        }
    }
    let coordinate_count = |id: u64| {
        file.coordinates_lists
            .iter()
            .find(|list| list.id == id)
            .map(|list| list.points.len())
    };
    for vertex in &file.tessellated_vertices {
        if vertex.id == 0 || vertex.coordinates == 0 {
            return Err(WriteError::Invalid("tessellated entity id must be nonzero"));
        }
        if !ids.insert(vertex.id) {
            return Err(WriteError::Invalid("duplicate tessellated entity id"));
        }
        if let Some(count) = coordinate_count(vertex.coordinates)
            && vertex.point_index as usize >= count
        {
            return Err(WriteError::Invalid("tessellated vertex index out of range"));
        }
    }
    for wire in &file.tessellated_wires {
        if wire.id == 0 {
            return Err(WriteError::Invalid("tessellated entity id must be nonzero"));
        }
        if !ids.insert(wire.id) {
            return Err(WriteError::Invalid("duplicate tessellated entity id"));
        }
    }
    for points in &file.tessellated_point_sets {
        if points.id == 0 || points.coordinates == 0 {
            return Err(WriteError::Invalid("tessellated entity id must be nonzero"));
        }
        if !ids.insert(points.id) {
            return Err(WriteError::Invalid("duplicate tessellated entity id"));
        }
        if let Some(count) = coordinate_count(points.coordinates)
            && points
                .point_list
                .iter()
                .any(|&index| index as usize >= count)
        {
            return Err(WriteError::Invalid("tessellated point index out of range"));
        }
    }
    for surface in &file.triangulated_surface_sets {
        if surface.id == 0 || surface.coordinates == 0 {
            return Err(WriteError::Invalid("tessellated entity id must be nonzero"));
        }
        if !ids.insert(surface.id) {
            return Err(WriteError::Invalid("duplicate tessellated entity id"));
        }
        if !surface.triangles.is_empty() && (!surface.strips.is_empty() || !surface.fans.is_empty())
        {
            return Err(WriteError::Invalid(
                "triangulated surface set mixes triangle forms",
            ));
        }
        if surface
            .normals
            .iter()
            .flatten()
            .any(|value| !value.is_finite())
        {
            return Err(WriteError::NonFinite("tessellated normal"));
        }
        if let Some(count) = coordinate_count(surface.coordinates) {
            if surface.pnindex.iter().any(|&index| index as usize >= count) {
                return Err(WriteError::Invalid("tessellated point index out of range"));
            }
            if surface
                .triangles
                .iter()
                .flatten()
                .any(|&index| index as usize >= count)
                || surface
                    .strips
                    .iter()
                    .chain(surface.fans.iter())
                    .flatten()
                    .any(|&index| index as usize >= count)
            {
                return Err(WriteError::Invalid(
                    "tessellated triangle index out of range",
                ));
            }
        }
    }
    for representation in &file.tessellated_accuracy_representations {
        if representation.id == 0 {
            return Err(WriteError::Invalid("tessellated entity id must be nonzero"));
        }
        if !ids.insert(representation.id) {
            return Err(WriteError::Invalid("duplicate tessellated entity id"));
        }
        if representation
            .parameters
            .iter()
            .any(|value| !value.is_finite())
        {
            return Err(WriteError::NonFinite("tessellated accuracy parameter"));
        }
    }
    for shape in &file.tessellated_shapes {
        if shape.id == 0 {
            return Err(WriteError::Invalid("tessellated entity id must be nonzero"));
        }
        if !ids.insert(shape.id) {
            return Err(WriteError::Invalid("duplicate tessellated entity id"));
        }
    }
    Ok(())
}

fn model_max_id(file: &MappedFile) -> u64 {
    let mut max = 0u64;
    for list in &file.coordinates_lists {
        max = max.max(list.id);
    }
    for face in &file.tessellated_faces {
        max = max.max(face.id).max(face.coordinates);
        if let Some(link) = face.geometric_link {
            max = max.max(link);
        }
    }
    for edge in &file.tessellated_edges {
        max = max.max(edge.id).max(edge.coordinates);
        if let Some(link) = edge.geometric_link {
            max = max.max(link);
        }
        if let Some(face) = edge.face1 {
            max = max.max(face);
        }
        if let Some(face) = edge.face2 {
            max = max.max(face);
        }
    }
    for vertex in &file.tessellated_vertices {
        max = max.max(vertex.id).max(vertex.coordinates);
        if let Some(link) = vertex.topological_link {
            max = max.max(link);
        }
    }
    for wire in &file.tessellated_wires {
        max = max.max(wire.id);
        if let Some(link) = wire.geometric_model_link {
            max = max.max(link);
        }
        for &item in &wire.items {
            max = max.max(item);
        }
    }
    for points in &file.tessellated_point_sets {
        max = max.max(points.id).max(points.coordinates);
    }
    for surface in &file.triangulated_surface_sets {
        max = max.max(surface.id).max(surface.coordinates);
    }
    for representation in &file.tessellated_accuracy_representations {
        max = max.max(representation.id);
        for &item in &representation.items {
            max = max.max(item);
        }
        if let Some(context) = representation.context {
            max = max.max(context);
        }
    }
    for shape in &file.tessellated_shapes {
        max = max.max(shape.id);
        for &item in &shape.items {
            max = max.max(item);
        }
        if let Some(link) = shape.geometric_link {
            max = max.max(link);
        }
    }
    max
}

impl TessellatedWriter<'_> {
    fn emit_records(&mut self) -> Result<(), WriteError> {
        let scale = self.table.options.mm_per_unit();
        for list in &self.file.coordinates_lists {
            let mut rows = Vec::with_capacity(list.points.len());
            for point in &list.points {
                let x = real(point.x / scale)?;
                let y = real(point.y / scale)?;
                let z = real(point.z / scale)?;
                rows.push(format!("({x},{y},{z})"));
            }
            let name = self
                .table
                .string_opt(Some(list.name.as_deref().unwrap_or("")));
            let body = format!(
                "COORDINATES_LIST({name},{},({}))",
                list.points.len(),
                rows.join(",")
            );
            self.add_record(list.id, body)?;
        }
        let coordinates_len = |id: u64| {
            self.file
                .coordinates_lists
                .iter()
                .find(|list| list.id == id)
                .map_or(0, |list| list.points.len())
        };
        for face in &self.file.tessellated_faces {
            let count = coordinates_len(face.coordinates);
            let declared_pnmax = face.pnmax.map(|value| value as usize);
            let link = self.optional_ref(face.geometric_link);
            let coordinates = self.reference(face.coordinates);
            let face_name = self
                .table
                .string_opt(Some(face.name.as_deref().unwrap_or("")));
            let body = if !face.cubic_triangles.is_empty() {
                let rows: Vec<String> = face
                    .cubic_triangles
                    .iter()
                    .map(|triangle| {
                        format!(
                            "({})",
                            triangle
                                .iter()
                                .map(|index| (u64::from(*index) + 1).to_string())
                                .collect::<Vec<_>>()
                                .join(",")
                        )
                    })
                    .collect();
                format!(
                    "CUBIC_BEZIER_TRIANGULATED_FACE({face_name},{coordinates},{},(),{link},({}))",
                    declared_pnmax.unwrap_or(count),
                    rows.join(",")
                )
            } else {
                let normals = normal_rows(&face.normals)?;
                let normals_text = if normals.is_empty() {
                    "()".to_string()
                } else {
                    format!("({normals})")
                };
                let computed_pnmax = if face.point_index.is_empty() {
                    count
                } else {
                    face.point_index.len()
                };
                let pnmax = declared_pnmax.unwrap_or(computed_pnmax);
                let pnindex = if face.point_index.is_empty() {
                    "()".to_string()
                } else {
                    format!("({})", index_list(&face.point_index))
                };
                let complex = !face.strips.is_empty() || !face.fans.is_empty();
                if complex {
                    let rows = |primitives: &[Vec<u32>]| -> String {
                        primitives
                            .iter()
                            .map(|row| format!("({})", index_list(row)))
                            .collect::<Vec<_>>()
                            .join(",")
                    };
                    format!(
                        "COMPLEX_TRIANGULATED_FACE({face_name},{coordinates},{pnmax},{normals_text},{link},{pnindex},({}),({}))",
                        rows(&face.strips),
                        rows(&face.fans)
                    )
                } else {
                    let source: &[[u32; 3]] = if face.point_index.is_empty() {
                        &face.triangles
                    } else {
                        &face.node_triangles
                    };
                    let rows: Vec<String> = source
                        .iter()
                        .map(|triangle| {
                            format!(
                                "({},{},{})",
                                u64::from(triangle[0]) + 1,
                                u64::from(triangle[1]) + 1,
                                u64::from(triangle[2]) + 1
                            )
                        })
                        .collect();
                    format!(
                        "TRIANGULATED_FACE({face_name},{coordinates},{pnmax},{normals_text},{link},{pnindex},({}))",
                        rows.join(",")
                    )
                }
            };
            self.add_record(face.id, body)?;
        }
        for edge in &self.file.tessellated_edges {
            let coordinates = self.reference(edge.coordinates);
            let link = self.optional_ref(edge.geometric_link);
            let strip = index_list(&edge.line_strip);
            let connecting = edge.smooth.is_some()
                || edge.face1.is_some()
                || edge.face2.is_some()
                || !edge.line_strip_face1.is_empty()
                || !edge.line_strip_face2.is_empty();
            let edge_name = self
                .table
                .string_opt(Some(edge.name.as_deref().unwrap_or("")));
            let body = if connecting {
                let smooth = match edge.smooth {
                    Some(true) => ".T.",
                    Some(false) => ".F.",
                    None => "$",
                };
                let face1 = self.optional_ref(edge.face1);
                let face2 = self.optional_ref(edge.face2);
                let keyword = if edge.cubic {
                    "CUBIC_TESSELLATED_CONNECTING_EDGE"
                } else {
                    "TESSELLATED_CONNECTING_EDGE"
                };
                format!(
                    "{keyword}({edge_name},{coordinates},{link},({strip}),{smooth},{face1},{face2},({}),({}))",
                    index_list(&edge.line_strip_face1),
                    index_list(&edge.line_strip_face2)
                )
            } else if edge.cubic {
                format!("CUBIC_BEZIER_TESSELLATED_EDGE({edge_name},{coordinates},{link},({strip}))")
            } else {
                format!("TESSELLATED_EDGE({edge_name},{coordinates},{link},({strip}))")
            };
            self.add_record(edge.id, body)?;
        }
        for vertex in &self.file.tessellated_vertices {
            let coordinates = self.reference(vertex.coordinates);
            let link = self.optional_ref(vertex.topological_link);
            let vertex_name = self
                .table
                .string_opt(Some(vertex.name.as_deref().unwrap_or("")));
            let body = format!(
                "TESSELLATED_VERTEX({vertex_name},{coordinates},{link},{})",
                u64::from(vertex.point_index) + 1
            );
            self.add_record(vertex.id, body)?;
        }
        for wire in &self.file.tessellated_wires {
            let items: Vec<String> = wire
                .items
                .iter()
                .map(|&item| self.reference(item))
                .collect();
            let link = self.optional_ref(wire.geometric_model_link);
            let wire_name = self
                .table
                .string_opt(Some(wire.name.as_deref().unwrap_or("")));
            let body = format!("TESSELLATED_WIRE({wire_name},({}),{link})", items.join(","));
            self.add_record(wire.id, body)?;
        }
        for points in &self.file.tessellated_point_sets {
            let coordinates = self.reference(points.coordinates);
            let point_name = self
                .table
                .string_opt(Some(points.name.as_deref().unwrap_or("")));
            let body = format!(
                "TESSELLATED_POINT_SET({point_name},{coordinates},({}))",
                index_list(&points.point_list)
            );
            self.add_record(points.id, body)?;
        }
        for surface in &self.file.triangulated_surface_sets {
            let coordinates = self.reference(surface.coordinates);
            let normals = normal_rows(&surface.normals)?;
            let normals_text = if normals.is_empty() {
                "()".to_string()
            } else {
                format!("({normals})")
            };
            let pnindex = if surface.pnindex.is_empty() {
                "()".to_string()
            } else {
                format!("({})", index_list(&surface.pnindex))
            };
            let complex = surface.complex || !surface.strips.is_empty() || !surface.fans.is_empty();
            let body = if complex {
                let rows = |primitives: &[Vec<u32>]| -> String {
                    primitives
                        .iter()
                        .map(|row| format!("({})", index_list(row)))
                        .collect::<Vec<_>>()
                        .join(",")
                };
                format!(
                    "COMPLEX_TRIANGULATED_SURFACE_SET({},{coordinates},{},{normals_text},{pnindex},({}),({}))",
                    self.table
                        .string_opt(Some(surface.name.as_deref().unwrap_or(""))),
                    surface.pnmax,
                    rows(&surface.strips),
                    rows(&surface.fans)
                )
            } else {
                let rows: Vec<String> = surface
                    .triangles
                    .iter()
                    .map(|triangle| {
                        format!(
                            "({},{},{})",
                            u64::from(triangle[0]) + 1,
                            u64::from(triangle[1]) + 1,
                            u64::from(triangle[2]) + 1
                        )
                    })
                    .collect();
                format!(
                    "TRIANGULATED_SURFACE_SET({},{coordinates},{},{normals_text},{pnindex},({}))",
                    self.table
                        .string_opt(Some(surface.name.as_deref().unwrap_or(""))),
                    surface.pnmax,
                    rows.join(",")
                )
            };
            self.add_record(surface.id, body)?;
        }
        for representation in &self.file.tessellated_accuracy_representations {
            let name = representation
                .name
                .as_deref()
                .map(|value| format!("'{}'", crate::write::escape_text(value)))
                .unwrap_or_else(|| "''".to_string());
            let items: Vec<String> = representation
                .items
                .iter()
                .map(|&item| self.reference(item))
                .collect();
            let context = match representation.context {
                Some(context) => self.refs.remember(context, RefRole::Context),
                None => "$".to_string(),
            };
            let mut parameters = Vec::with_capacity(representation.parameters.len());
            for value in &representation.parameters {
                parameters.push(real(*value)?);
            }
            let body = format!(
                "TESSELLATED_SHAPE_REPRESENTATION_WITH_ACCURACY_PARAMETERS({name},({}),{context},({}))",
                items.join(","),
                parameters.join(",")
            );
            self.add_record(representation.id, body)?;
        }
        for shape in &self.file.tessellated_shapes {
            let items: Vec<String> = shape
                .items
                .iter()
                .map(|&item| self.reference(item))
                .collect();
            let link = self.optional_ref(shape.geometric_link);
            let keyword = if shape.solid {
                "TESSELLATED_SOLID"
            } else {
                "TESSELLATED_SHELL"
            };
            let shape_name = self
                .table
                .string_opt(Some(shape.name.as_deref().unwrap_or("")));
            let body = format!("{keyword}({shape_name},({}),{link})", items.join(","));
            self.add_record(shape.id, body)?;
        }
        Ok(())
    }

    fn reference(&mut self, id: u64) -> String {
        self.refs.remember(id, RefRole::Item)
    }

    fn optional_ref(&mut self, id: Option<u64>) -> String {
        match id {
            Some(id) => self.reference(id),
            None => "$".into(),
        }
    }

    fn add_record(&mut self, id: u64, body: String) -> Result<(), WriteError> {
        self.table.insert_record(
            id,
            body,
            "tessellated entity id must be nonzero",
            "duplicate tessellated entity id",
        )
    }

    fn finish_rows(self) -> Result<BTreeMap<u64, String>, WriteError> {
        let TessellatedWriter {
            mut table, refs, ..
        } = self;
        table.resolve_references(&refs.roles, false, |table, _, role| match role {
            RefRole::Context => table.context_body(),
            RefRole::Item => Ok("REPRESENTATION_ITEM('')".into()),
        })?;
        table.ensure_context()?;
        Ok(table.rows)
    }
}

fn index_list(indices: &[u32]) -> String {
    indices
        .iter()
        .map(|index| (u64::from(*index) + 1).to_string())
        .collect::<Vec<_>>()
        .join(",")
}

fn normal_rows(normals: &[[f64; 3]]) -> Result<String, WriteError> {
    let mut rows = Vec::with_capacity(normals.len());
    for normal in normals {
        rows.push(format!(
            "({},{},{})",
            real(normal[0])?,
            real(normal[1])?,
            real(normal[2])?
        ));
    }
    Ok(rows.join(","))
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::test_support::parse_text;

    const FIXTURE: &str = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#2=( PLANE_ANGLE_UNIT() NAMED_UNIT(*) SI_UNIT($,.RADIAN.) );\n\
#3=( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2)) REPRESENTATION_CONTEXT('C','3D') );\n\
#10=COORDINATES_LIST('',10,((0.,0.,0.),(1.,0.,0.),(0.,1.,0.),(0.6666666666666666,0.,0.),(0.3333333333333333,0.,0.),(0.6666666666666666,0.3333333333333333,0.),(0.3333333333333333,0.6666666666666666,0.),(0.,0.6666666666666666,0.),(0.,0.3333333333333333,0.),(0.3333333333333333,0.3333333333333333,1.)));\n\
#11=COORDINATES_LIST('',4,((0.,0.,0.),(1.,0.,0.),(1.,1.,0.),(0.,1.,0.)));\n\
#20=TRIANGULATED_FACE('',#11,2,(),$,(),((1,2,3),(1,3,4)));\n\
#23=TRIANGULATED_FACE('',#11,3,((0.,0.,1.),(0.,0.,1.),(0.,0.,1.)),$,(2,3,4),((1,2,3),(1,3,2)));\n\
#21=CUBIC_BEZIER_TRIANGULATED_FACE('',#10,10,(),$,((1,2,3,4,5,6,7,8,9,10)));\n\
#22=COMPLEX_TRIANGULATED_FACE('',#11,4,(),$,(),((1,2,3,4)),((1,2,3)));\n\
#30=TESSELLATED_EDGE('line',#11,$,(1,2));\n\
#31=CUBIC_BEZIER_TESSELLATED_EDGE('curve',#11,$,(1,2,3,4));\n\
#32=TESSELLATED_CONNECTING_EDGE('conn',#11,$,(1,4),.T.,#20,#21,(1,2),(3,4));\n\
#33=CUBIC_TESSELLATED_CONNECTING_EDGE('cconn',#11,$,(1,2,3,4),.F.,#20,#21,(1,2,3,4),(1,2,3,4));\n\
#40=TESSELLATED_SOLID('',(#20,#21),#60);\n\
#41=TESSELLATED_SHELL('',(#20),$);\n\
#60=TESSELLATED_SHELL('',(),$);\n\
ENDSEC;\nEND-ISO-10303-21;\n";

    fn assert_models_close(original: &MappedFile, converted: &MappedFile) {
        assert_eq!(
            original.coordinates_lists.len(),
            converted.coordinates_lists.len()
        );
        for (a, b) in original
            .coordinates_lists
            .iter()
            .zip(&converted.coordinates_lists)
        {
            assert_eq!(a.id, b.id);
            assert_eq!(a.points.len(), b.points.len());
            for (pa, pb) in a.points.iter().zip(&b.points) {
                assert!((pa - pb).norm() <= 1e-6, "{pa:?} vs {pb:?}");
            }
        }
        assert_eq!(original.tessellated_faces, converted.tessellated_faces);
        assert_eq!(original.tessellated_edges, converted.tessellated_edges);
        assert_eq!(
            original.tessellated_vertices,
            converted.tessellated_vertices
        );
        assert_eq!(original.tessellated_wires, converted.tessellated_wires);
        assert_eq!(
            original.tessellated_point_sets,
            converted.tessellated_point_sets
        );
        assert_eq!(
            original.triangulated_surface_sets,
            converted.triangulated_surface_sets
        );
        assert_eq!(
            original.tessellated_accuracy_representations,
            converted.tessellated_accuracy_representations
        );
        assert_eq!(original.tessellated_shapes, converted.tessellated_shapes);
    }

    #[test]
    fn tessellated_round_trip_preserves_cubic_faces_edges_and_units() {
        let file = parse_text(FIXTURE);
        let normal_face = file
            .tessellated_faces
            .iter()
            .find(|face| face.id == 23)
            .unwrap();
        assert_eq!(normal_face.normals, vec![[0.0, 0.0, 1.0]; 3]);
        assert_eq!(normal_face.point_index, vec![1, 2, 3]);
        assert_eq!(normal_face.node_triangles, vec![[0, 1, 2], [0, 2, 1]]);
        let written = write_tessellated_step(&file, &StepWriteOptions::default()).unwrap();
        assert!(written.contains("TRIANGULATED_FACE('',#11,2,(),$,(),((1,2,3),(1,3,4)))"));
        assert!(
            written.contains("COMPLEX_TRIANGULATED_FACE('',#11,4,(),$,(),((1,2,3,4)),((1,2,3)))")
        );
        assert!(written.contains("CUBIC_BEZIER_TRIANGULATED_FACE"));
        assert!(written.contains("CUBIC_BEZIER_TESSELLATED_EDGE"));
        assert!(written.contains("TESSELLATED_CONNECTING_EDGE"));
        assert!(written.contains("CUBIC_TESSELLATED_CONNECTING_EDGE"));
        let back = parse_text(&written);
        assert_models_close(&file, &back);

        let options = StepWriteOptions {
            length_unit: crate::write::StepLengthUnit::Inch,
            ..StepWriteOptions::default()
        };
        let written = write_tessellated_step(&file, &options).unwrap();
        assert!(written.contains("CONVERSION_BASED_UNIT('INCH'"));
        let back = parse_text(&written);
        assert_models_close(&file, &back);
    }

    #[test]
    fn tessellated_writer_injects_external_references_and_rejects_empty_models() {
        let file = parse_text(FIXTURE);
        let mut model = file.clone();
        model.tessellated_faces[0].geometric_link = Some(70);
        model.tessellated_shapes[0].geometric_link = Some(71);
        let mut external = BTreeMap::new();
        external.insert(70, "REPRESENTATION_ITEM('face-link')".to_string());
        external.insert(71, "REPRESENTATION_ITEM('shape-link')".to_string());
        let written =
            write_tessellated_step_with_external(&model, &StepWriteOptions::default(), &external)
                .unwrap();
        assert!(written.contains("#70=REPRESENTATION_ITEM('face-link');"));
        assert!(written.contains("#71=REPRESENTATION_ITEM('shape-link');"));
        let back = parse_text(&written);
        assert_models_close(&model, &back);

        let empty = MappedFile::default();
        assert!(matches!(
            write_tessellated_step(&empty, &StepWriteOptions::default()),
            Err(WriteError::Invalid(_))
        ));
    }
    #[test]
    fn tessellated_extended_records_round_trip() {
        let file = parse_text(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('AP242'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#2=( PLANE_ANGLE_UNIT() NAMED_UNIT(*) SI_UNIT($,.RADIAN.) );\n\
#3=( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2)) REPRESENTATION_CONTEXT('C','3D') );\n\
#10=COORDINATES_LIST('',4,((0.,0.,0.),(1.,0.,0.),(1.,1.,0.),(0.,1.,0.)));\n\
#11=TESSELLATED_VERTEX('v',#10,$,2);\n\
#12=TESSELLATED_EDGE('e',#10,$,(1,2));\n\
#13=TESSELLATED_WIRE('w',(#11,#12),$);\n\
#14=TESSELLATED_POINT_SET('p',#10,(1,2,4));\n\
#15=TRIANGULATED_SURFACE_SET('s',#10,4,((0.,0.,1.)),(1,2,3,4),((1,2,3)));\n\
#16=COMPLEX_TRIANGULATED_SURFACE_SET('c',#10,4,((0.,0.,1.)),(1,2,3,4),((1,2,3,4)),((4,3,2)));\n\
#17=TESSELLATED_SHAPE_REPRESENTATION_WITH_ACCURACY_PARAMETERS('acc',(#11,#13,#14,#15,#16),#3,(0.1,0.5));\n\
ENDSEC;\nEND-ISO-10303-21;\n",
        );
        let written = write_tessellated_step(&file, &StepWriteOptions::default()).unwrap();
        assert!(written.contains("TESSELLATED_VERTEX('v',#10,$,2);"));
        assert!(written.contains("TESSELLATED_WIRE('w',(#11,#12),$);"));
        assert!(written.contains("TESSELLATED_POINT_SET('p',#10,(1,2,4));"));
        assert!(
            written
                .contains("TRIANGULATED_SURFACE_SET('s',#10,4,((0.,0.,1.0)),(1,2,3,4),((1,2,3)));")
        );
        assert!(written.contains(
            "COMPLEX_TRIANGULATED_SURFACE_SET('c',#10,4,((0.,0.,1.0)),(1,2,3,4),((1,2,3,4)),((4,3,2)));"
        ));
        assert!(written.contains(
            "TESSELLATED_SHAPE_REPRESENTATION_WITH_ACCURACY_PARAMETERS('acc',(#11,#13,#14,#15,#16),#3,(0.1,0.5));"
        ));
        let back = parse_text(&written);
        assert_models_close(&file, &back);
    }

    #[test]
    fn tessellated_document_domain_rewrite_preserves_records_and_names() {
        let file = parse_text(FIXTURE);
        let written = crate::document::write_document_with_domain(
            &file,
            crate::document::DocumentDomain::Tessellated,
            &StepWriteOptions::default(),
        )
        .unwrap();
        let back = parse_text(&written);
        assert_models_close(&file, &back);
        assert_eq!(back.tessellated_edges[0].name.as_deref(), Some("line"));
    }
}
