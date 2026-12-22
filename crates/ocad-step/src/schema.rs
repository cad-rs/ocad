//! EXPRESS schema tables for the AP214 and AP242 longform schemas.
//!
//! The tables carry entity attribute layouts, supertype chains, select and
//! enumeration definitions; the read path uses them for subtype checks when
//! extracting group metadata. WHERE rule texts are kept as metadata only;
//! they are not evaluated.

#[path = "schema_data.rs"]
mod schema_data;

use crate::geom::MappedFile;
use crate::parser::Param;

/// One EXPRESS schema: entities sorted by name plus a flat type table.
#[derive(Debug)]
pub struct Schema {
    /// Schema name as written in the EXPRESS file.
    pub name: &'static str,
    /// Entities sorted by name for binary search.
    pub entities: &'static [SchemaEntity],
    /// Flat type table referenced by attribute type indices.
    pub types: &'static [SchemaType],
}

/// One EXPRESS WHERE rule kept as source text.
#[derive(Debug)]
pub struct SchemaWhereRule {
    /// Rule label (`wr1`, `ur1`, ...).
    pub label: &'static str,
    /// Rule expression as written in the EXPRESS schema.
    pub expression: &'static str,
}

/// One EXPRESS entity definition.
#[derive(Debug)]
pub struct SchemaEntity {
    /// Lowercase entity name.
    pub name: &'static str,
    /// Whether the entity is declared `ABSTRACT SUPERTYPE`.
    pub is_abstract: bool,
    /// WHERE rules declared on the entity.
    pub where_rules: &'static [SchemaWhereRule],
    /// Attributes in Part 21 serialization order, including inherited
    /// explicit attributes and derived redeclarations.
    pub attributes: &'static [SchemaAttribute],
    /// Attributes declared by this entity itself, used for complex-entity
    /// groups (inherited and redeclared attributes belong to other groups).
    pub own_attributes: &'static [SchemaAttribute],
    /// Direct supertype indices into [`Schema::entities`].
    pub supertypes: &'static [u16],
    /// Transitive supertype indices, sorted ascending.
    pub ancestors: &'static [u16],
}

/// One attribute of an entity.
#[derive(Debug)]
pub struct SchemaAttribute {
    /// Lowercase attribute name.
    pub name: &'static str,
    /// Index into [`Schema::types`].
    pub ty: u32,
    /// Whether the attribute is declared `OPTIONAL`.
    pub optional: bool,
    /// Whether the attribute is derived (serialized as `*` when present).
    pub derived: bool,
}

/// One alternative of an EXPRESS `SELECT`.
#[derive(Debug)]
pub struct SchemaSelectAlternative {
    /// Alternative name as written in the SELECT.
    pub name: &'static str,
    /// Index into [`Schema::types`].
    pub ty: u32,
}

/// A resolved EXPRESS type.
#[derive(Debug)]
pub enum SchemaType {
    /// Reference to an entity.
    Entity(&'static str),
    /// A `SELECT` with named alternatives.
    Select {
        /// Type name, when the select is a named type.
        name: Option<&'static str>,
        /// Alternatives as written in the SELECT.
        alternatives: &'static [SchemaSelectAlternative],
    },
    /// An `ENUMERATION` with its allowed values.
    Enumeration {
        /// Type name, when the enumeration is a named type.
        name: Option<&'static str>,
        /// Allowed lowercase values.
        values: &'static [&'static str],
    },
    /// A primitive EXPRESS type.
    Simple(SimpleType),
    /// An aggregate (`SET`, `LIST`, `BAG` or `ARRAY`).
    Aggregate {
        /// Type name, when the aggregate is a named type.
        name: Option<&'static str>,
        /// Element type index.
        element: u32,
        /// Minimum size, if bounded.
        min: Option<u32>,
        /// Maximum size, if bounded.
        max: Option<u32>,
        /// Whether the aggregate is declared `UNIQUE`.
        unique: bool,
    },
    /// A type name the generator could not resolve.
    Unknown(&'static str),
}

/// A primitive EXPRESS type.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SimpleType {
    /// `STRING` with an optional width.
    String(Option<u32>),
    /// `INTEGER`.
    Integer,
    /// `REAL`.
    Real,
    /// `NUMBER`.
    Number,
    /// `BOOLEAN`.
    Boolean,
    /// `LOGICAL`.
    Logical,
    /// `BINARY` with an optional width.
    Binary(Option<u32>),
    /// `GENERIC`.
    Generic,
    /// `GENERIC_ENTITY`.
    GenericEntity,
}

impl Schema {
    /// Looks up an entity by lowercase name.
    pub fn entity(&self, name: &str) -> Option<&SchemaEntity> {
        self.entities
            .binary_search_by(|entity| entity.name.cmp(name))
            .ok()
            .map(|index| &self.entities[index])
    }

    /// Returns the type at `index`, if the index is valid.
    pub fn type_at(&self, index: u32) -> Option<&SchemaType> {
        self.types.get(index as usize)
    }

    /// Allowed values of a named enumeration type.
    pub fn enumeration_values(&self, name: &str) -> Option<&'static [&'static str]> {
        self.types.iter().find_map(|kind| match kind {
            SchemaType::Enumeration {
                name: type_name,
                values,
            } if *type_name == Some(name) => Some(*values),
            _ => None,
        })
    }

    /// Whether `entity` is `ancestor` or derives from it.
    pub fn is_subtype(&self, entity: &SchemaEntity, ancestor: &SchemaEntity) -> bool {
        if entity.name == ancestor.name {
            return true;
        }
        entity
            .ancestors
            .binary_search_by(|index| self.entities[*index as usize].name.cmp(ancestor.name))
            .is_ok()
    }
}

/// Resolves an attribute by name against the schema declaration.
///
/// Works for simple and complex instances: complex groups concatenate
/// their own parameters, so the walk advances by each group's own
/// attribute count and looks the name up in the declaring group. A
/// simple instance serializes either every attribute or omits the
/// derived ones; the layout matching the parameter count wins.
pub fn named_param<'a>(
    schema: &Schema,
    keyword: &str,
    params: &'a [Param],
    name: &str,
) -> Option<&'a Param> {
    if !keyword.contains('&') {
        let schema_entity = schema.entity(keyword)?;
        let index = match params.len() == schema_entity.attributes.len() {
            true => schema_entity
                .attributes
                .iter()
                .position(|attr| attr.name == name)?,
            false => schema_entity
                .attributes
                .iter()
                .enumerate()
                .filter(|(_, attr)| !attr.derived)
                .position(|(_, attr)| attr.name == name)?,
        };
        return params.get(index);
    }
    let mut offset = 0usize;
    for group in keyword.split('&') {
        let schema_entity = schema.entity(group)?;
        let own = schema_entity.own_attributes;
        let end = offset.checked_add(own.len())?;
        let slice = params.get(offset..end)?;
        if let Some(index) = own.iter().position(|attr| attr.name == name) {
            return slice.get(index);
        }
        offset = end;
    }
    None
}

pub fn ap214() -> &'static Schema {
    &schema_data::AUTOMOTIVE_DESIGN
}

/// The AP242 schema table.
pub fn ap242() -> &'static Schema {
    &schema_data::AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF
}

/// Selects the schema from the document's `FILE_SCHEMA` header.
///
/// AP242 schema names contain `242`; every other document (AP203, AP214 and
/// documents without a header) uses the AP214 table.
pub fn schema_for_file(file: &MappedFile) -> &'static Schema {
    let mut text = String::new();
    for (keyword, params) in &file.header {
        if keyword == "file_schema" {
            collect_strings(params, &mut text);
        }
    }
    if text.contains("242") {
        ap242()
    } else {
        ap214()
    }
}

fn collect_strings(params: &[Param], out: &mut String) {
    for param in params {
        match param {
            Param::Str(value) => {
                out.push_str(value);
                out.push(' ');
            }
            Param::List(items) => collect_strings(items, out),
            Param::Typed(_, inner) => collect_strings(std::slice::from_ref(inner), out),
            _ => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::parser::Param;

    #[test]
    fn named_param_resolves_through_complex_groups_in_any_order() {
        let schema = ap214();
        // (REPRESENTATION_RELATIONSHIP(name,desc,rep_1,rep_2)
        //  REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(transform_1))
        let params = vec![
            Param::Str(String::new()),
            Param::Str(String::new()),
            Param::Reference(10),
            Param::Reference(11),
            Param::Reference(12),
        ];
        let keyword = "representation_relationship&representation_relationship_with_transformation";
        assert_eq!(
            named_param(&schema, keyword, &params, "rep_1"),
            Some(&Param::Reference(10))
        );
        assert_eq!(
            named_param(&schema, keyword, &params, "transformation_operator"),
            Some(&Param::Reference(12))
        );
        // The same groups written in the reverse order: named access keeps
        // resolving while positional access would read the wrong slots.
        let reversed = vec![
            Param::Reference(12),
            Param::Str(String::new()),
            Param::Str(String::new()),
            Param::Reference(10),
            Param::Reference(11),
        ];
        let reversed_keyword =
            "representation_relationship_with_transformation&representation_relationship";
        assert_eq!(
            named_param(&schema, reversed_keyword, &reversed, "rep_1"),
            Some(&Param::Reference(10))
        );
        assert_eq!(
            named_param(
                &schema,
                reversed_keyword,
                &reversed,
                "transformation_operator"
            ),
            Some(&Param::Reference(12))
        );
        // A name outside the groups stays unresolved.
        assert_eq!(named_param(&schema, keyword, &params, "items"), None);
    }
}
