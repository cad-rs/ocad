//! Attribute accessors shared by the schema extractors.
//!
//! STEP entity parameters are positional; these helpers centralize the
//! simple conversions and list walks so each schema module only carries its
//! record layout.

use std::collections::BTreeMap;

use crate::parser::{Entity, Param};

/// Whether the entity's simple keyword equals `keyword`.
pub(crate) fn simple_keyword(entity: &Entity, keyword: &str) -> bool {
    entity.keyword == keyword
}

/// Entities in id order whose keyword satisfies `predicate`; schema
/// extractors scan only these candidates instead of every geometry record.
pub(crate) fn entities_matching(
    instances: &BTreeMap<u64, Entity>,
    predicate: impl Fn(&str) -> bool,
) -> Vec<&Entity> {
    instances
        .values()
        .filter(|entity| predicate(entity.keyword.as_ref()))
        .collect()
}

/// Whether `keyword` is a plain geometry leaf record that carries no item
/// name, style link or group semantics consumed by metadata extraction.
pub(crate) fn is_plain_geometry_keyword(keyword: &str) -> bool {
    matches!(
        keyword,
        "cartesian_point"
            | "direction"
            | "vector"
            | "line"
            | "circle"
            | "ellipse"
            | "parabola"
            | "hyperbola"
            | "b_spline_curve"
            | "b_spline_curve_with_knots"
            | "rational_b_spline_curve"
            | "uniform_curve"
            | "quasi_uniform_curve"
            | "bezier_curve"
            | "b_spline_surface"
            | "b_spline_surface_with_knots"
            | "rational_b_spline_surface"
            | "uniform_surface"
            | "quasi_uniform_surface"
            | "bezier_surface"
            | "plane"
            | "cylindrical_surface"
            | "conical_surface"
            | "spherical_surface"
            | "toroidal_surface"
            | "degenerate_toroidal_surface"
            | "surface_of_linear_extrusion"
            | "surface_of_revolution"
            | "offset_surface"
            | "swept_surface"
            | "rectangular_trimmed_surface"
            | "oriented_surface"
            | "trimmed_curve"
            | "axis1_placement"
            | "axis2_placement_3d"
            | "axis2_placement_2d"
            | "cartesian_transformation_operator"
            | "cartesian_transformation_operator_2d"
            | "cartesian_transformation_operator_3d"
    )
}

/// Whether `keyword` (simple or `&`-joined complex groups) contains `group`.
pub(crate) fn keyword_has_group(keyword: &str, group: &str) -> bool {
    if keyword == group {
        return true;
    }
    if !keyword.contains('&') {
        return false;
    }
    keyword.split('&').any(|item| item == group)
}

/// Whether the entity's keyword contains `group`.
pub(crate) fn has_group(entity: &Entity, group: &str) -> bool {
    keyword_has_group(&entity.keyword, group)
}

/// Whether `name` is a concrete shape-representation entity keyword.
pub(crate) fn is_shape_representation_name(name: &str) -> bool {
    name.ends_with("shape_representation")
        || name == "tessellated_shape_representation_with_accuracy_parameters"
}

/// Whether an entity keyword (simple or complex) carries a shape
/// representation and is not a representation context.
pub(crate) fn is_shape_representation_keyword(keyword: &str) -> bool {
    if keyword.len() < "shape_representation".len() {
        return false;
    }
    if !keyword.contains('&') {
        return is_shape_representation_name(keyword)
            && !keyword.ends_with("representation_context");
    }
    keyword.split('&').any(is_shape_representation_name)
        && !keyword
            .split('&')
            .any(|group| group.ends_with("representation_context"))
}

/// Numeric value of a real, integer or typed parameter.
pub(crate) fn number_of(param: &Param) -> Option<f64> {
    match param {
        Param::Real(value) => Some(*value),
        Param::Int(value) => Some(*value as f64),
        Param::Typed(_, inner) => number_of(inner),
        _ => None,
    }
}

/// Numeric value at `index`.
pub(crate) fn number_at(params: &[Param], index: usize) -> Option<f64> {
    number_of(params.get(index)?)
}

/// Numeric value of an optional parameter.
pub(crate) fn number_param(param: Option<&Param>) -> Option<f64> {
    param.and_then(number_of)
}

/// Integer value at `index`, accepting integral reals within 1e-9.
pub(crate) fn integer_at(params: &[Param], index: usize) -> Option<i64> {
    match params.get(index) {
        Some(Param::Int(value)) => Some(*value),
        Some(Param::Real(value)) if value.is_finite() && (value - value.trunc()).abs() <= 1e-9 => {
            Some(*value as i64)
        }
        _ => None,
    }
}

/// Reference id of a reference parameter.
pub(crate) fn reference_of(param: &Param) -> Option<u64> {
    match param {
        Param::Reference(id) => Some(*id),
        _ => None,
    }
}

/// Reference id at `index`.
pub(crate) fn reference_at(params: &[Param], index: usize) -> Option<u64> {
    reference_of(params.get(index)?)
}

/// Reference id of an optional parameter.
pub(crate) fn reference_param(param: Option<&Param>) -> Option<u64> {
    param.and_then(reference_of)
}

/// Boolean value of `.T.` / `.F.`.
pub(crate) fn boolean_of(param: &Param) -> Option<bool> {
    match param {
        Param::Enumeration(token) if &**token == "t" => Some(true),
        Param::Enumeration(token) if &**token == "f" => Some(false),
        _ => None,
    }
}

/// Boolean value at `index`.
pub(crate) fn boolean_at(params: &[Param], index: usize) -> Option<bool> {
    params.get(index).and_then(boolean_of)
}

/// Boolean flag with `.F.` as the default.
pub(crate) fn boolean_param(param: Option<&Param>) -> bool {
    matches!(param, Some(Param::Enumeration(token)) if &**token == "t")
}

/// Uppercase enumeration token at `index`.
pub(crate) fn enum_at(params: &[Param], index: usize) -> Option<String> {
    match params.get(index) {
        Some(Param::Enumeration(token)) => Some(token.to_ascii_uppercase()),
        _ => None,
    }
}

/// Uppercase enumeration token of an optional parameter.
pub(crate) fn enumeration_param(param: Option<&Param>) -> Option<String> {
    match param {
        Some(Param::Enumeration(token)) => Some(token.to_ascii_uppercase()),
        _ => None,
    }
}

/// Raw string of an optional parameter.
pub(crate) fn raw_string_param(param: Option<&Param>) -> Option<String> {
    match param {
        Some(Param::Str(value)) => Some(value.to_string()),
        _ => None,
    }
}

/// Raw string of an optional parameter, or an empty string.
pub(crate) fn text_or_empty(param: Option<&Param>) -> String {
    raw_string_param(param).unwrap_or_default()
}

/// Non-blank string of an optional parameter.
pub(crate) fn string_param(param: Option<&Param>) -> Option<String> {
    match param {
        Some(Param::Str(value)) if !value.trim().is_empty() => Some(value.to_string()),
        _ => None,
    }
}

/// Non-blank string at `index`.
pub(crate) fn string_at(params: &[Param], index: usize) -> Option<String> {
    string_param(params.get(index))
}

/// First non-blank string parameter, trimmed.
pub(crate) fn first_string(params: &[Param]) -> Option<String> {
    params.iter().find_map(|param| match param {
        Param::Str(value) if !value.trim().is_empty() => Some(value.trim().to_string()),
        _ => None,
    })
}

/// Appends every reference nested in `param` (lists and typed wrappers).
pub(crate) fn collect_references(param: &Param, out: &mut Vec<u64>) {
    match param {
        Param::Reference(id) => out.push(*id),
        Param::List(items) => {
            for item in items {
                collect_references(item, out);
            }
        }
        Param::Typed(_, inner) => collect_references(inner, out),
        _ => {}
    }
}

/// Every reference nested in `param`.
pub(crate) fn references_of(param: &Param) -> Vec<u64> {
    let mut out = Vec::new();
    collect_references(param, &mut out);
    out
}

/// References nested in the parameter at `index`.
pub(crate) fn references_at(params: &[Param], index: usize) -> Vec<u64> {
    let Some(param) = params.get(index) else {
        return Vec::new();
    };
    references_of(param)
}

/// Direct top-level reference parameters.
pub(crate) fn top_level_references(params: &[Param]) -> Vec<u64> {
    params.iter().filter_map(reference_of).collect()
}

/// Direct references of a list parameter (empty for other parameter kinds).
pub(crate) fn list_references(param: Option<&Param>) -> Vec<u64> {
    match param {
        Some(Param::List(items)) => items.iter().filter_map(reference_of).collect(),
        _ => Vec::new(),
    }
}

/// References nested anywhere in a list parameter (lists and typed wrappers).
pub(crate) fn deep_list_references(param: Option<&Param>) -> Vec<u64> {
    match param {
        Some(Param::List(items)) => items.iter().flat_map(references_of).collect(),
        _ => Vec::new(),
    }
}

/// Appends every enumeration token nested in `param`, uppercased.
pub(crate) fn collect_enumerations(param: &Param, out: &mut Vec<String>) {
    match param {
        Param::Enumeration(token) => out.push(token.to_ascii_uppercase()),
        Param::List(items) => {
            for item in items {
                collect_enumerations(item, out);
            }
        }
        Param::Typed(_, inner) => collect_enumerations(inner, out),
        _ => {}
    }
}

/// Parameter slice of `wanted` in a simple or complex-instance entity.
///
/// `arity` gives each complex group's parameter count; an unknown group
/// stops the walk so no group is sliced at the wrong offset.
pub(crate) fn group_params_with<'a>(
    keyword: &str,
    params: &'a [Param],
    wanted: &str,
    arity: impl Fn(&str) -> Option<usize>,
) -> Option<&'a [Param]> {
    if keyword == wanted {
        return Some(params);
    }
    if keyword.len() < wanted.len() || !keyword.contains('&') {
        return None;
    }
    let mut offset = 0usize;
    for group in keyword.split('&') {
        let end = offset.checked_add(arity(group)?)?;
        let slice = params.get(offset..end)?;
        if group == wanted {
            return Some(slice);
        }
        offset = end;
    }
    None
}
