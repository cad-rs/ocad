//! STEP entity-coverage ledger over a corpus: counts every entity keyword
//! across the corpus files (parser only, no geometry mapping), classifies
//! each against this crate's read/write support table, and emits a tracking
//! report. The classification tables below ARE the maturity ledger — extend
//! them as slices land, and the unknown catch-all keeps the ledger honest.

use std::collections::{BTreeMap, BTreeSet};
use std::fs;
use std::path::PathBuf;

use ocad_step::{CountingSink, Driver};

/// Read support: the reader turns the entity into geometry, topology,
/// assembly, unit or style state (or consumes it structurally).
const READ: &[&str] = &[
    // Geometry.
    "cartesian_point",
    "cylindrical_point",
    "spherical_point",
    "polar_point",
    "point_replica",
    "point_on_curve",
    "point_on_surface",
    "degenerate_pcurve",
    "evaluated_degenerate_pcurve",
    "direction",
    "vector",
    "axis1_placement",
    "axis2_placement_2d",
    "axis2_placement_3d",
    "cartesian_transformation_operator_2d",
    "cartesian_transformation_operator_3d",
    "line",
    "circle",
    "ellipse",
    "parabola",
    "hyperbola",
    "trimmed_curve",
    "pcurve",
    "definitional_representation",
    "surface_curve",
    "seam_curve",
    "intersection_curve",
    "bounded_surface_curve",
    "b_spline_curve_with_knots",
    "rational_b_spline_curve",
    "uniform_curve",
    "quasi_uniform_curve",
    "bezier_curve",
    "b_spline_surface_with_knots",
    "rational_b_spline_surface",
    "uniform_surface",
    "quasi_uniform_surface",
    "bezier_surface",
    "plane",
    "cylindrical_surface",
    "conical_surface",
    "spherical_surface",
    "toroidal_surface",
    "degenerate_toroidal_surface",
    "rectangular_trimmed_surface",
    "surface_of_revolution",
    "surface_of_linear_extrusion",
    "offset_surface",
    "oriented_surface",
    "polyline",
    "composite_curve",
    "composite_curve_segment",
    "reparametrised_composite_curve_segment",
    "composite_curve_on_surface",
    "curve_bounded_surface",
    "surface_patch",
    "rectangular_composite_surface",
    "boundary_curve",
    "outer_boundary_curve",
    "inner_boundary_curve",
    "geometric_set",
    "geometric_curve_set",
    "geometric_set_replica",
    "right_circular_cylinder",
    "right_circular_cone",
    "sphere",
    "block",
    "right_angular_wedge",
    "rectangular_pyramid",
    "tetrahedron",
    "convex_hexahedron",
    "ellipsoid",
    "eccentric_cone",
    "torus",
    "half_space_solid",
    "boxed_half_space",
    "box_domain",
    "boolean_result",
    "circular_closed_profile",
    "connected_edge_set",
    "geometrically_bounded_2d_wireframe_representation",
    "coordinates_list",
    "triangulated_face",
    "complex_triangulated_face",
    "cubic_bezier_triangulated_face",
    "tessellated_edge",
    "cubic_bezier_tessellated_edge",
    "tessellated_connecting_edge",
    "cubic_tessellated_connecting_edge",
    "tessellated_solid",
    "tessellated_shell",
    "tessellated_shape_representation",
    "complex_triangulated_surface_set",
    "tessellated_curve_set",
    "tessellated_geometric_set",
    "repositioned_tessellated_item",
    // Topology.
    "advanced_face",
    "face_surface",
    "face_bound",
    "face_outer_bound",
    "edge_loop",
    "vertex_loop",
    "oriented_edge",
    "edge_curve",
    "vertex_point",
    "manifold_solid_brep",
    "brep_with_voids",
    "solid_replica",
    "closed_shell",
    "open_shell",
    "oriented_closed_shell",
    "oriented_open_shell",
    "shell_based_surface_model",
    "connected_face_set",
    "connected_face_sub_set",
    "face_based_surface_model",
    "extruded_area_solid",
    "extruded_face_solid",
    "revolved_area_solid",
    "revolved_face_solid",
    "surface_curve_swept_area_solid",
    "surface_curve_swept_face_solid",
    "swept_disk_solid",
    "edge_based_wireframe_model",
    "wire_shell",
    "vertex_shell",
    "shell_based_wireframe_model",
    "shape_representation",
    // Structure: representations and their links.
    "representation",
    "property_definition_representation",
    "advanced_brep_shape_representation",
    "manifold_surface_shape_representation",
    // Assembly chain (both CCD subtypes included).
    "product",
    "product_definition",
    "product_definition_with_associated_documents",
    "product_definition_formation",
    "product_definition_formation_with_specified_source",
    "product_definition_shape",
    "shape_definition_representation",
    "next_assembly_usage_occurrence",
    "context_dependent_shape_representation",
    "item_defined_transformation",
    "representation_relationship",
    "representation_relationship_with_transformation",
    "shape_representation_relationship",
    // Units and contexts.
    "si_unit",
    "conversion_based_unit",
    "length_measure_with_unit",
    "plane_angle_measure_with_unit",
    "uncertainty_measure_with_unit",
    "dimensional_exponents",
    "geometric_representation_context",
    "parametric_representation_context",
    "global_unit_assigned_context",
    "global_uncertainty_assigned_context",
    "representation_context",
    // Styles and layers.
    "styled_item",
    "over_riding_styled_item",
    "presentation_layer_assignment",
    "colour_rgb",
    "presentation_style_assignment",
    "surface_style_usage",
    "surface_side_style",
    "surface_style_fill_area",
    "fill_area_style",
    "fill_area_style_colour",
    "draughting_pre_defined_colour",
    "presentation_style_by_context",
    "curve_style",
    "surface_style_rendering",
    "surface_style_rendering_with_properties",
    "surface_style_transparent",
    "curve_style_font",
    "curve_style_font_pattern",
    "externally_defined_text_font",
    "point_style",
    "surface_style_boundary",
    "surface_style_parameter_line",
    "surface_texture_representation",
    "presented_item_representation",
    "applied_presented_item",
    "presentation_view",
    "invisibility",
    "context_dependent_invisibility",
    "text_style",
    "text_style_for_defined_font",
    "text_style_with_box_characteristics",
    // PMI / GD&T (dimensions, tolerances, datums, annotation-plane links).
    "geometric_tolerance",
    "geometric_tolerance_with_datum_reference",
    "geometric_tolerance_with_modifiers",
    "geometric_tolerance_with_maximum_tolerance",
    "geometric_tolerance_with_defined_unit",
    "geometric_tolerance_with_defined_area_unit",
    "modified_geometric_tolerance",
    "unequally_disposed_geometric_tolerance",
    "angularity_tolerance",
    "circular_runout_tolerance",
    "roundness_tolerance",
    "coaxiality_tolerance",
    "concentricity_tolerance",
    "cylindricity_tolerance",
    "flatness_tolerance",
    "parallelism_tolerance",
    "perpendicularity_tolerance",
    "position_tolerance",
    "line_profile_tolerance",
    "surface_profile_tolerance",
    "straightness_tolerance",
    "symmetry_tolerance",
    "total_runout_tolerance",
    "dimensional_size",
    "dimensional_size_with_path",
    "dimensional_size_with_datum_feature",
    "dimensional_location",
    "dimensional_location_with_path",
    "directed_dimensional_location",
    "dimensional_characteristic_representation",
    "shape_dimension_representation",
    "plus_minus_tolerance",
    "tolerance_value",
    "measure_with_unit",
    "geometric_item_specific_usage",
    "shape_aspect",
    "shape_aspect_relationship",
    "shape_aspect_deriving_relationship",
    "composite_shape_aspect",
    "composite_group_shape_aspect",
    "all_around_shape_aspect",
    "angular_size",
    "angular_location",
    "limits_and_fits",
    "measure_qualification",
    "value_range",
    "geometric_tolerance_relationship",
    "characterized_item_within_representation",
    "item_identified_representation_usage",
    "datum",
    "datum_feature",
    "datum_reference",
    "datum_reference_compartment",
    "datum_reference_element",
    "datum_system",
    "datum_target",
    "placed_datum_target_feature",
    "feature_for_datum_target_relationship",
    "tolerance_zone",
    "tolerance_zone_form",
    "projected_zone_definition",
    "runout_zone_definition",
    "runout_zone_orientation",
    "annotation_plane",
    "draughting_model_item_association",
    "draughting_model_item_association_with_placeholder",
    "mapped_item",
    "representation_map",
    "camera_usage",
    "camera_image_3d_with_scale",
    "camera_image_2d_with_scale",
    "shape_representation_with_parameters",
    "drawing_definition",
    "drawing_revision",
    "drawing_sheet_revision",
    "drawing_sheet_revision_usage",
    "draughting_title",
    // Annotation presentation chain (callouts, occurrences, text, symbols,
    // leaders, views and fonts).
    "draughting_model",
    "model_geometric_view",
    "default_model_geometric_view",
    "camera_model_d3",
    "view_volume",
    "planar_box",
    "planar_extent",
    "draughting_callout",
    "draughting_callout_relationship",
    "dimension_callout_relationship",
    "leader_directed_callout",
    "structured_dimension_callout",
    "dimension_curve_directed_callout",
    "linear_dimension",
    "angular_dimension",
    "draughting_elements",
    "annotation_occurrence",
    "annotation_text_occurrence",
    "annotation_curve_occurrence",
    "annotation_symbol_occurrence",
    "annotation_placeholder_occurrence",
    "annotation_placeholder_occurrence_with_leader_line",
    "tessellated_annotation_occurrence",
    "draughting_annotation_occurrence",
    "dimension_curve_terminator",
    "leader_terminator",
    "terminator_symbol",
    "dimension_curve",
    "projection_curve",
    "leader_curve",
    "text_literal",
    "text_literal_with_extent",
    "composite_text",
    "composite_text_with_extent",
    "defined_symbol",
    "pre_defined_symbol",
    "pre_defined_marker",
    "pre_defined_point_marker_symbol",
    "pre_defined_dimension_symbol",
    "pre_defined_terminator_symbol",
    "symbol_target",
    "symbol_style",
    "symbol_colour",
    "annotation_to_model_leader_line",
    "auxiliary_leader_line",
    "annotation_occurrence_associativity",
    "dimension_text_associativity",
    "draughting_pre_defined_curve_font",
    "draughting_pre_defined_text_font",
    // AP242 feature/history records.
    "constructive_geometry_representation",
    "constructive_geometry_representation_relationship",
    "feature_component_definition",
    "feature_component_relationship",
    "shape_defining_relationship",
    "shape_aspect_associativity",
    "path_feature_component",
    "parametric_extruded_face_solid",
    "operation_sequence",
    "imported_reference_element",
    "hole_bottom",
    "functional_parametric_history_model",
    "edge_blend_fillet_fixed_radius",
    "make_from_usage_option",
    "product_definition_formation_relationship",
    "centre_of_symmetry",
    "apll_point",
    "apll_point_with_surface",
    // AP242 finite-element analysis records.
    "analysis_item_within_representation",
    "arbitrary_volume_3d_element_coordinate_system",
    "calculated_state",
    "control",
    "control_linear_static_analysis_step",
    "control_linear_static_load_increment_process",
    "control_result_relationship",
    "data_environment",
    "dummy_node",
    "element_geometric_relationship",
    "element_group",
    "element_material",
    "fea_axis2_placement_3d",
    "fea_linear_elasticity",
    "fea_mass_density",
    "fea_material_property_representation",
    "fea_model_3d",
    "fea_model_definition",
    "fea_parametric_point",
    "fea_tangential_coefficient_of_linear_thermal_expansion",
    "freedom_and_coefficient",
    "freedoms_list",
    "mass_measure_with_unit",
    "nodal_freedom_action_definition",
    "nodal_freedom_values",
    "node",
    "node_group",
    "node_set",
    "output_request_state",
    "result",
    "result_linear_static_analysis_sub_step",
    "single_point_constraint_element",
    "single_point_constraint_element_values",
    "specified_state",
    "state",
    "state_relationship",
    "structural_response_property",
    "structural_response_property_definition_representation",
    "volume_3d_element_boundary_constant_specified_variable_value",
    "volume_3d_element_descriptor",
    "volume_3d_element_group",
    "volume_3d_element_location_point_variable_values",
    "volume_3d_element_representation",
    "volume_3d_element_value_and_location",
    "volume_element_location",
    // Kinematics schema records.
    "kinematic_link",
    "kinematic_joint",
    "oriented_joint",
    "kinematic_link_representation",
    "rigid_link_representation",
    "linear_flexible_link_representation",
    "kinematic_link_representation_association",
    "context_dependent_kinematic_link_representation",
    "mechanism_representation",
    "mechanism_state_representation",
    "kinematic_topology_structure",
    "kinematic_topology_directed_structure",
    "kinematic_topology_network_structure",
    "product_definition_kinematics",
    "product_definition_relationship_kinematics",
    "kinematic_property_definition_representation",
    "kinematic_property_mechanism_representation",
    "pair_representation_relationship",
    "rotation_about_direction",
    "low_order_kinematic_pair",
    "revolute_pair",
    "prismatic_pair",
    "cylindrical_pair",
    "spherical_pair",
    "planar_pair",
    "universal_pair",
    "fully_constrained_pair",
    "unconstrained_pair",
    "homokinetic_pair",
    "actuated_kinematic_pair",
    "spherical_pair_with_pin",
    "revolute_pair_with_range",
    "prismatic_pair_with_range",
    "cylindrical_pair_with_range",
    "planar_pair_with_range",
    "universal_pair_with_range",
    "spherical_pair_with_range",
    "spherical_pair_with_pin_and_range",
    "low_order_kinematic_pair_with_range",
    "screw_pair",
    "screw_pair_with_range",
    "gear_pair",
    "gear_pair_with_range",
    "rack_and_pinion_pair",
    "rack_and_pinion_pair_with_range",
    "linear_flexible_and_pinion_pair",
    "linear_flexible_and_planar_curve_pair",
    "planar_curve_pair",
    "planar_curve_pair_range",
    "point_on_planar_curve_pair",
    "point_on_planar_curve_pair_with_range",
    "point_on_surface_pair",
    "point_on_surface_pair_with_range",
    "surface_pair",
    "surface_pair_with_range",
    "rolling_curve_pair",
    "rolling_surface_pair",
    "rolling_surface_pair_with_range",
    "sliding_curve_pair",
    "sliding_surface_pair",
    "sliding_surface_pair_with_range",
    "actuated_kin_pair_and_order_kin_pair",
    "revolute_pair_value",
    "prismatic_pair_value",
    "cylindrical_pair_value",
    "planar_pair_value",
    "universal_pair_value",
    "low_order_kinematic_pair_value",
    "gear_pair_value",
    "rack_and_pinion_pair_value",
    "point_on_planar_curve_pair_value",
    "point_on_surface_pair_value",
    "rolling_curve_pair_value",
    "rolling_surface_pair_value",
    "sliding_curve_pair_value",
    "sliding_surface_pair_value",
    "screw_pair_value",
    "spherical_pair_value",
    "unconstrained_pair_value",
    "mechanical_design_geometric_presentation_representation",
    "mechanical_design_and_draughting_relationship",
    "offset_curve_3d",
    "offset_curve_2d",
    "oriented_face",
    "poly_loop",
    "faceted_brep",
    "curve_replica",
    "surface_replica",
];

/// Known gaps: geometry or structure is lost when these are present.
const GAP: &[&str] = &[
    "swept_surface",
    "b_spline_curve",
    "b_spline_surface",
    // Drawing view structure and leaders.
];

/// Management/context data skipped by design (non-geometric).
const IGNORE: &[&str] = &[
    "person",
    "organization",
    "person_and_organization",
    "person_and_organization_role",
    "applied_person_and_organization_assignment",
    "applied_date_and_time_assignment",
    "applied_external_identification_assignment",
    "applied_group_assignment",
    "applied_approval_assignment",
    "applied_security_classification_assignment",
    "approval",
    "approval_status",
    "approval_role",
    "approval_date_time",
    "approval_person_organization",
    "cc_design_approval",
    "cc_design_date_and_time_assignment",
    "cc_design_person_and_organization_assignment",
    "cc_design_security_classification",
    "cc_design_specification_reference",
    "security_classification",
    "security_classification_level",
    "date_and_time",
    "date_time_role",
    "local_time",
    "coordinated_universal_time_offset",
    "calendar_date",
    "document",
    "document_type",
    "digital_document_reference",
    "product_category",
    "product_category_relationship",
    "product_related_product_category",
    "product_definition_context",
    "product_definition_context_role",
    "product_definition_context_shape",
    "product_definition_substitute",
    "design_context",
    "mechanical_context",
    "application_context",
    "application_protocol_definition",
    "measure_representation_item",
    "value_representation_item",
    "descriptive_representation_item",
    "derived_unit",
    "derived_unit_element",
    "property_definition",
    "general_property",
    "general_property_association",
    "product_context",
    "product_type",
    "personal_address",
    "external_source",
    "id_attribute",
    "name_attribute",
    "object_role",
    "role_association",
    "identification_role",
    "organization_role",
    "date_role",
    "group",
    "group_member_assignment",
    "applied_organization_assignment",
    "applied_date_assignment",
    "approval_assignment",
    "document_file",
    "applied_document_reference",
    "document_product_equivalence",
    "document_representation_type",
    "characterized_object",
    "integer_representation_item",
    "real_representation_item",
    "boolean_representation_item",
    "point_representation",
    "auto_design_group_assignment",
    "auto_design_drawing_revision",
    "auto_design_presented_item",
    // Abstract unit subtypes (the concrete units carry the factors).
    "named_unit",
    "length_unit",
    "area_unit",
    "plane_angle_unit",
    "ratio_unit",
    "volume_unit",
    // Visual presentation metadata skipped by design.
    "colour",
    "value_format_type_qualifier",
    "product_definition_context_association",
    "material_property",
    "compound_representation_item",
    "type_qualifier",
    "description_attribute",
];

/// Entities our writer emits verbatim (lowercase keywords).
const WRITE: &[&str] = &[
    "cartesian_point",
    "direction",
    "vector",
    "axis1_placement",
    "axis2_placement_2d",
    "axis2_placement_3d",
    "cartesian_transformation_operator_2d",
    "line",
    "circle",
    "ellipse",
    "parabola",
    "hyperbola",
    "trimmed_curve",
    "pcurve",
    "definitional_representation",
    "surface_curve",
    "seam_curve",
    "b_spline_curve_with_knots",
    "rational_b_spline_curve",
    "b_spline_surface_with_knots",
    "rational_b_spline_surface",
    "plane",
    "cylindrical_surface",
    "conical_surface",
    "spherical_surface",
    "toroidal_surface",
    "degenerate_toroidal_surface",
    "surface_of_revolution",
    "surface_of_linear_extrusion",
    "offset_surface",
    "rectangular_trimmed_surface",
    "composite_curve_segment",
    "curve_bounded_surface",
    "boundary_curve",
    "outer_boundary_curve",
    "geometric_set",
    "geometric_curve_set",
    "advanced_face",
    "face_bound",
    "face_outer_bound",
    "edge_loop",
    "vertex_loop",
    "oriented_edge",
    "edge_curve",
    "vertex_point",
    "manifold_solid_brep",
    "brep_with_voids",
    "closed_shell",
    "open_shell",
    "oriented_closed_shell",
    "oriented_open_shell",
    "shell_based_surface_model",
    "advanced_brep_shape_representation",
    "manifold_surface_shape_representation",
    "shape_representation",
    "shape_definition_representation",
    "product",
    "product_definition",
    "product_definition_formation",
    "product_definition_shape",
    "product_context",
    "product_definition_context",
    "product_related_product_category",
    "application_context",
    "application_protocol_definition",
    "next_assembly_usage_occurrence",
    "context_dependent_shape_representation",
    "item_defined_transformation",
    "representation_relationship",
    "representation_relationship_with_transformation",
    "shape_representation_relationship",
    "si_unit",
    "conversion_based_unit",
    "length_measure_with_unit",
    "plane_angle_measure_with_unit",
    "uncertainty_measure_with_unit",
    "dimensional_exponents",
    "geometric_representation_context",
    "styled_item",
    "over_riding_styled_item",
    "colour_rgb",
    "draughting_pre_defined_colour",
    "pre_defined_point_marker_symbol",
    "draughting_pre_defined_curve_font",
    "presentation_style_assignment",
    "presentation_style_by_context",
    "surface_style_usage",
    "surface_side_style",
    "surface_style_fill_area",
    "fill_area_style",
    "fill_area_style_colour",
    "surface_style_rendering",
    "surface_style_rendering_with_properties",
    "surface_style_transparent",
    "surface_style_boundary",
    "surface_style_parameter_line",
    "curve_style",
    "curve_style_font",
    "curve_style_font_pattern",
    "point_style",
    "text_style",
    "text_style_for_defined_font",
    "text_style_with_box_characteristics",
    "externally_defined_text_font",
    "presented_item_representation",
    "applied_presented_item",
    "presentation_view",
    "surface_texture_representation",
    "presentation_layer_assignment",
    "invisibility",
    "mechanical_design_geometric_presentation_representation",
    "mechanical_design_and_draughting_relationship",
    "offset_curve_3d",
    "offset_curve_2d",
];

/// The tracked status of one entity.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum Status {
    /// Read support exists.
    Read,
    /// Known gap: geometry or structure is lost when present.
    Gap,
    /// Management/context data skipped by design.
    Ignore,
    /// Not in the ledger yet — must be triaged.
    Unknown,
}

/// Prefix rules covering whole schema families (annotation, PMI,
/// tessellated, kinematics, FEA) so the ledger stays short while still
/// classifying their many class spellings.
const PREFIX_RULES: &[(&str, Status, &str)] = &[
    ("tessellated", Status::Gap, "tessellated"),
    ("triangulated", Status::Gap, "tessellated"),
    ("complex_triangulated", Status::Gap, "tessellated"),
    ("coordinates_list", Status::Gap, "tessellated"),
    ("geometric_tolerance", Status::Gap, "pmi"),
    ("shape_dimension_", Status::Gap, "pmi"),
    ("dimensional_characteristic", Status::Gap, "pmi"),
    ("dimensional_size", Status::Gap, "pmi"),
    ("dimensional_location", Status::Gap, "pmi"),
    ("datum", Status::Gap, "pmi"),
    ("plus_minus_", Status::Gap, "pmi"),
    ("tolerance_zone", Status::Gap, "pmi"),
    ("annotation_", Status::Gap, "annotation"),
    ("draughting_", Status::Gap, "annotation"),
    ("drawing_", Status::Gap, "annotation"),
    ("leader_", Status::Gap, "annotation"),
    ("projection_curve", Status::Gap, "annotation"),
    ("dimension_", Status::Gap, "annotation"),
    ("terminator", Status::Gap, "annotation"),
    ("symbol", Status::Gap, "annotation"),
    ("defined_symbol", Status::Gap, "annotation"),
    ("composite_text", Status::Gap, "annotation"),
    ("text_style", Status::Ignore, "style"),
    ("text_", Status::Gap, "annotation"),
    ("pre_defined_", Status::Gap, "annotation"),
    ("camera_", Status::Ignore, "visual"),
    ("kinematic", Status::Gap, "kinematics"),
    ("fea_", Status::Gap, "fea"),
    ("feature_", Status::Gap, "feature"),
    ("parametric_", Status::Gap, "feature"),
    ("edge_blend_", Status::Gap, "feature"),
    ("control_linear_static", Status::Gap, "fea"),
    ("nodal_freedom_", Status::Gap, "fea"),
    ("structural_response_", Status::Gap, "fea"),
    ("single_point_constraint_", Status::Gap, "fea"),
    ("volume_3d_element", Status::Gap, "fea"),
    ("volume_element_location", Status::Gap, "fea"),
    ("arbitrary_volume_3d_element", Status::Gap, "fea"),
    ("element_", Status::Gap, "fea"),
    ("styled_", Status::Ignore, "style"),
    ("over_riding_", Status::Ignore, "style"),
    ("presentation_", Status::Ignore, "style"),
];

/// Classifies one lowercase keyword (a simple entity name) into
/// `(status, family)`.
fn classify_simple(keyword: &str) -> (Status, &'static str) {
    if READ.contains(&keyword) {
        return (Status::Read, family_of(keyword));
    }
    if GAP.contains(&keyword) {
        return (Status::Gap, family_of(keyword));
    }
    if IGNORE.contains(&keyword) {
        let family = family_of(keyword);
        return (
            Status::Ignore,
            if family == "other" {
                "management"
            } else {
                family
            },
        );
    }
    for (prefix, status, family) in PREFIX_RULES {
        if keyword.starts_with(prefix) {
            return (*status, family);
        }
    }
    // The reader collects every representation whose keyword ends with
    // the shape-representation suffix as the product's shape.
    if keyword.ends_with("shape_representation") {
        return (Status::Read, "assembly");
    }
    // GD&T tolerance subtypes end with the suffix rather than sharing a
    // prefix (flatness_tolerance, perpendicularity_tolerance, ...).
    if keyword.ends_with("_tolerance") {
        return (Status::Gap, "pmi");
    }
    (Status::Unknown, "other")
}

/// Family bucket for report grouping; `other` falls out for management
/// data and anything not bucketed.
fn family_of(keyword: &str) -> &'static str {
    const GEOMETRY: &[&str] = &[
        "cartesian_point",
        "cylindrical_point",
        "spherical_point",
        "polar_point",
        "point_replica",
        "point_on_curve",
        "point_on_surface",
        "degenerate_pcurve",
        "evaluated_degenerate_pcurve",
        "direction",
        "vector",
        "axis1_placement",
        "axis2_placement_2d",
        "axis2_placement_3d",
        "line",
        "circle",
        "ellipse",
        "parabola",
        "hyperbola",
        "trimmed_curve",
        "pcurve",
        "definitional_representation",
        "surface_curve",
        "seam_curve",
        "intersection_curve",
        "bounded_surface_curve",
        "b_spline_curve_with_knots",
        "rational_b_spline_curve",
        "uniform_curve",
        "quasi_uniform_curve",
        "bezier_curve",
        "b_spline_surface_with_knots",
        "rational_b_spline_surface",
        "uniform_surface",
        "quasi_uniform_surface",
        "bezier_surface",
        "b_spline_curve",
        "b_spline_surface",
        "plane",
        "cylindrical_surface",
        "conical_surface",
        "spherical_surface",
        "toroidal_surface",
        "degenerate_toroidal_surface",
        "rectangular_trimmed_surface",
        "surface_of_revolution",
        "surface_of_linear_extrusion",
        "offset_surface",
        "oriented_surface",
        "swept_surface",
        "offset_curve_3d",
        "offset_curve_2d",
        "curve_replica",
        "surface_replica",
        "degenerate_pcurve",
        "composite_curve",
        "composite_curve_segment",
        "reparametrised_composite_curve_segment",
        "composite_curve_on_surface",
        "curve_bounded_surface",
        "surface_patch",
        "rectangular_composite_surface",
        "polyline",
        "geometric_curve_set",
        "geometric_set",
        "geometric_set_replica",
        "outer_boundary_curve",
        "inner_boundary_curve",
        "boundary_curve",
        "boolean_result",
        "circular_closed_profile",
        "right_circular_cone",
        "right_circular_cylinder",
        "sphere",
        "block",
        "right_angular_wedge",
        "rectangular_pyramid",
        "tetrahedron",
        "convex_hexahedron",
        "ellipsoid",
        "eccentric_cone",
        "torus",
        "half_space_solid",
        "boxed_half_space",
        "box_domain",
        "connected_edge_set",
        "geometrically_bounded_2d_wireframe_representation",
    ];
    const TOPOLOGY: &[&str] = &[
        "advanced_face",
        "face_surface",
        "oriented_face",
        "face_bound",
        "face_outer_bound",
        "edge_loop",
        "vertex_loop",
        "poly_loop",
        "oriented_edge",
        "edge_curve",
        "vertex_point",
        "manifold_solid_brep",
        "brep_with_voids",
        "faceted_brep",
        "solid_replica",
        "closed_shell",
        "open_shell",
        "oriented_closed_shell",
        "oriented_open_shell",
        "shell_based_surface_model",
        "connected_face_set",
        "connected_face_sub_set",
        "face_based_surface_model",
        "extruded_area_solid",
        "extruded_face_solid",
        "revolved_area_solid",
        "revolved_face_solid",
        "surface_curve_swept_area_solid",
        "surface_curve_swept_face_solid",
        "swept_disk_solid",
        "edge_based_wireframe_model",
        "wire_shell",
        "vertex_shell",
        "shell_based_wireframe_model",
    ];
    const TESSELLATED: &[&str] = &[
        "coordinates_list",
        "triangulated_face",
        "complex_triangulated_face",
        "cubic_bezier_triangulated_face",
        "tessellated_edge",
        "cubic_bezier_tessellated_edge",
        "tessellated_connecting_edge",
        "cubic_tessellated_connecting_edge",
        "tessellated_solid",
        "tessellated_shell",
        "tessellated_face",
        "tessellated_surface_set",
        "complex_triangulated_surface_set",
        "tessellated_geometric_set",
        "tessellated_curve_set",
        "tessellated_annotation_occurrence",
        "repositioned_tessellated_item",
        "tessellated_shape_representation",
    ];
    const ASSEMBLY: &[&str] = &[
        "product",
        "product_definition",
        "product_definition_with_associated_documents",
        "product_definition_formation",
        "product_definition_formation_with_specified_source",
        "product_definition_shape",
        "shape_definition_representation",
        "shape_representation",
        "shape_representation_with_parameters",
        "construction_history_shape_representation",
        "direction_shape_representation",
        "geometrically_bounded_surface_shape_representation",
        "geometrically_bounded_wireframe_shape_representation",
        "geometrically_bounded_2d_wireframe_representation",
        "edge_based_wireframe_shape_representation",
        "shell_based_wireframe_shape_representation",
        "advanced_brep_shape_representation",
        "manifold_surface_shape_representation",
        "next_assembly_usage_occurrence",
        "context_dependent_shape_representation",
        "item_defined_transformation",
        "cartesian_transformation_operator_2d",
        "cartesian_transformation_operator_3d",
        "representation_relationship",
        "representation_relationship_with_transformation",
        "shape_representation_relationship",
        "mapped_item",
        "representation_map",
        "camera_usage",
        "camera_image_3d_with_scale",
        "camera_image_2d_with_scale",
    ];
    const UNITS: &[&str] = &[
        "si_unit",
        "conversion_based_unit",
        "length_measure_with_unit",
        "plane_angle_measure_with_unit",
        "uncertainty_measure_with_unit",
        "dimensional_exponents",
        "derived_unit",
        "derived_unit_element",
        "named_unit",
        "length_unit",
        "area_unit",
        "plane_angle_unit",
        "ratio_unit",
        "volume_unit",
    ];
    const PMI: &[&str] = &[
        "composite_shape_aspect",
        "all_around_shape_aspect",
        "projected_zone_definition",
        "runout_zone_definition",
        "runout_zone_orientation",
        "placed_datum_target_feature",
        "limits_and_fits",
        "angular_location",
        "angular_size",
        "directed_dimensional_location",
        "measure_with_unit",
        "tolerance_value",
        "geometric_item_specific_usage",
        "characterized_item_within_representation",
        "item_identified_representation_usage",
        "plus_minus_tolerance",
        "dimensional_location",
        "dimensional_location_with_path",
        "dimensional_size",
        "dimensional_size_with_path",
        "dimensional_size_with_datum_feature",
        "dimensional_characteristic_representation",
        "shape_dimension_representation",
        "flatness_tolerance",
        "perpendicularity_tolerance",
        "position_tolerance",
        "surface_profile_tolerance",
        "line_profile_tolerance",
        "angularity_tolerance",
        "circular_runout_tolerance",
        "total_runout_tolerance",
        "roundness_tolerance",
        "coaxiality_tolerance",
        "concentricity_tolerance",
        "cylindricity_tolerance",
        "parallelism_tolerance",
        "straightness_tolerance",
        "symmetry_tolerance",
        "geometric_tolerance",
        "geometric_tolerance_with_datum_reference",
        "geometric_tolerance_with_modifiers",
        "geometric_tolerance_with_maximum_tolerance",
        "geometric_tolerance_with_defined_unit",
        "geometric_tolerance_with_defined_area_unit",
        "modified_geometric_tolerance",
        "unequally_disposed_geometric_tolerance",
        "tolerance_zone",
        "tolerance_zone_form",
        "datum",
        "datum_feature",
        "datum_reference",
        "datum_reference_compartment",
        "datum_reference_element",
        "datum_system",
        "datum_target",
        "feature_for_datum_target_relationship",
        "shape_aspect",
        "shape_aspect_relationship",
        "geometric_tolerance_relationship",
        "measure_qualification",
        "value_range",
    ];
    const FEATURE: &[&str] = &[
        "feature_component_definition",
        "feature_component_relationship",
        "path_feature_component",
        "parametric_extruded_face_solid",
        "edge_blend_fillet_fixed_radius",
        "functional_parametric_history_model",
        "hole_bottom",
        "operation_sequence",
        "make_from_usage_option",
        "imported_reference_element",
        "shape_defining_relationship",
        "shape_aspect_associativity",
        "shape_aspect_deriving_relationship",
        "composite_group_shape_aspect",
        "product_definition_formation_relationship",
        "constructive_geometry_representation",
        "constructive_geometry_representation_relationship",
        "centre_of_symmetry",
        "shape_representation_with_parameters",
        "apll_point",
        "apll_point_with_surface",
    ];
    const ANNOTATION: &[&str] = &[
        "drawing_definition",
        "drawing_revision",
        "drawing_sheet_revision",
        "drawing_sheet_revision_usage",
        "draughting_title",
        "model_geometric_view",
        "default_model_geometric_view",
        "auxiliary_leader_line",
        "annotation_plane",
        "draughting_model_item_association",
        "draughting_model_item_association_with_placeholder",
        "draughting_model",
        "model_geometric_view",
        "default_model_geometric_view",
        "camera_model_d3",
        "view_volume",
        "planar_box",
        "planar_extent",
        "draughting_callout",
        "draughting_callout_relationship",
        "dimension_callout_relationship",
        "leader_directed_callout",
        "structured_dimension_callout",
        "dimension_curve_directed_callout",
        "linear_dimension",
        "angular_dimension",
        "draughting_elements",
        "annotation_occurrence",
        "annotation_text_occurrence",
        "annotation_curve_occurrence",
        "annotation_symbol_occurrence",
        "annotation_placeholder_occurrence",
        "annotation_placeholder_occurrence_with_leader_line",
        "draughting_annotation_occurrence",
        "dimension_curve_terminator",
        "leader_terminator",
        "terminator_symbol",
        "dimension_curve",
        "projection_curve",
        "leader_curve",
        "text_literal",
        "text_literal_with_extent",
        "composite_text",
        "composite_text_with_extent",
        "defined_symbol",
        "pre_defined_symbol",
        "pre_defined_marker",
        "pre_defined_point_marker_symbol",
        "pre_defined_dimension_symbol",
        "pre_defined_terminator_symbol",
        "symbol_target",
        "symbol_style",
        "symbol_colour",
        "annotation_to_model_leader_line",
        "auxiliary_leader_line",
        "annotation_occurrence_associativity",
        "dimension_text_associativity",
        "draughting_pre_defined_curve_font",
        "draughting_pre_defined_text_font",
    ];
    const FEA: &[&str] = &[
        "node",
        "node_set",
        "node_group",
        "freedoms_list",
        "freedom_and_coefficient",
        "result",
        "state",
        "state_relationship",
        "calculated_state",
        "specified_state",
        "output_request_state",
        "control",
        "control_result_relationship",
        "dummy_node",
        "analysis_item_within_representation",
        "mass_measure_with_unit",
        "result_linear_static_analysis_sub_step",
        "data_environment",
        "analysis_item_within_representation",
        "arbitrary_volume_3d_element_coordinate_system",
        "calculated_state",
        "control",
        "control_linear_static_analysis_step",
        "control_linear_static_load_increment_process",
        "control_result_relationship",
        "dummy_node",
        "element_geometric_relationship",
        "element_group",
        "element_material",
        "fea_axis2_placement_3d",
        "fea_linear_elasticity",
        "fea_mass_density",
        "fea_material_property_representation",
        "fea_model_3d",
        "fea_model_definition",
        "fea_parametric_point",
        "fea_tangential_coefficient_of_linear_thermal_expansion",
        "freedom_and_coefficient",
        "freedoms_list",
        "mass_measure_with_unit",
        "nodal_freedom_action_definition",
        "nodal_freedom_values",
        "node",
        "node_group",
        "node_set",
        "output_request_state",
        "result",
        "single_point_constraint_element",
        "single_point_constraint_element_values",
        "specified_state",
        "state",
        "state_relationship",
        "structural_response_property",
        "structural_response_property_definition_representation",
        "volume_3d_element_boundary_constant_specified_variable_value",
        "volume_3d_element_descriptor",
        "volume_3d_element_group",
        "volume_3d_element_location_point_variable_values",
        "volume_3d_element_representation",
        "volume_3d_element_value_and_location",
        "volume_element_location",
    ];
    const KINEMATICS: &[&str] = &[
        "kinematic_link",
        "kinematic_joint",
        "oriented_joint",
        "kinematic_link_representation",
        "rigid_link_representation",
        "linear_flexible_link_representation",
        "kinematic_link_representation_association",
        "context_dependent_kinematic_link_representation",
        "mechanism_representation",
        "mechanism_state_representation",
        "kinematic_topology_structure",
        "kinematic_topology_directed_structure",
        "kinematic_topology_network_structure",
        "product_definition_kinematics",
        "product_definition_relationship_kinematics",
        "kinematic_property_definition_representation",
        "kinematic_property_mechanism_representation",
        "pair_representation_relationship",
        "rotation_about_direction",
        "low_order_kinematic_pair",
        "revolute_pair",
        "prismatic_pair",
        "cylindrical_pair",
        "spherical_pair",
        "planar_pair",
        "universal_pair",
        "fully_constrained_pair",
        "unconstrained_pair",
        "homokinetic_pair",
        "actuated_kinematic_pair",
        "spherical_pair_with_pin",
        "revolute_pair_with_range",
        "prismatic_pair_with_range",
        "cylindrical_pair_with_range",
        "planar_pair_with_range",
        "universal_pair_with_range",
        "spherical_pair_with_range",
        "spherical_pair_with_pin_and_range",
        "low_order_kinematic_pair_with_range",
        "screw_pair",
        "screw_pair_with_range",
        "gear_pair",
        "gear_pair_with_range",
        "rack_and_pinion_pair",
        "rack_and_pinion_pair_with_range",
        "linear_flexible_and_pinion_pair",
        "linear_flexible_and_planar_curve_pair",
        "planar_curve_pair",
        "planar_curve_pair_range",
        "point_on_planar_curve_pair",
        "point_on_planar_curve_pair_with_range",
        "point_on_surface_pair",
        "point_on_surface_pair_with_range",
        "surface_pair",
        "surface_pair_with_range",
        "rolling_curve_pair",
        "rolling_surface_pair",
        "rolling_surface_pair_with_range",
        "sliding_curve_pair",
        "sliding_surface_pair",
        "sliding_surface_pair_with_range",
        "actuated_kin_pair_and_order_kin_pair",
        "revolute_pair_value",
        "prismatic_pair_value",
        "cylindrical_pair_value",
        "planar_pair_value",
        "universal_pair_value",
        "low_order_kinematic_pair_value",
        "gear_pair_value",
        "rack_and_pinion_pair_value",
        "point_on_planar_curve_pair_value",
        "point_on_surface_pair_value",
        "rolling_curve_pair_value",
        "rolling_surface_pair_value",
        "sliding_curve_pair_value",
        "sliding_surface_pair_value",
        "screw_pair_value",
        "spherical_pair_value",
        "unconstrained_pair_value",
    ];
    const STYLE: &[&str] = &[
        "styled_item",
        "over_riding_styled_item",
        "presentation_layer_assignment",
        "colour_rgb",
        "presentation_style_assignment",
        "presentation_style_by_context",
        "surface_style_usage",
        "surface_side_style",
        "surface_style_fill_area",
        "fill_area_style",
        "fill_area_style_colour",
        "colour",
        "curve_style",
        "curve_style_font",
        "curve_style_font_pattern",
        "externally_defined_text_font",
        "point_style",
        "surface_style_boundary",
        "surface_style_parameter_line",
        "surface_style_rendering",
        "surface_style_rendering_with_properties",
        "surface_style_transparent",
        "text_style",
        "text_style_for_defined_font",
        "text_style_with_box_characteristics",
        "draughting_pre_defined_colour",
        "presented_item_representation",
        "applied_presented_item",
        "presentation_view",
        "invisibility",
        "context_dependent_invisibility",
        "surface_texture_representation",
        "mechanical_design_geometric_presentation_representation",
        "mechanical_design_and_draughting_relationship",
    ];
    for (name, table) in [
        ("geometry", &GEOMETRY),
        ("topology", &TOPOLOGY),
        ("tessellated", &TESSELLATED),
        ("assembly", &ASSEMBLY),
        ("units", &UNITS),
        ("pmi", &PMI),
        ("feature", &FEATURE),
        ("annotation", &ANNOTATION),
        ("fea", &FEA),
        ("kinematics", &KINEMATICS),
        ("style", &STYLE),
    ] {
        if table.contains(&keyword) {
            return name;
        }
    }
    "other"
}

/// Classifies a keyword, reducing complex instances (`a&b&c`) by the
/// strongest group: a read group carries the semantics, a gap group
/// marks the loss, ignore groups ride along.
fn classify(keyword: &str) -> (Status, &'static str) {
    if !keyword.contains('&') {
        return classify_simple(keyword);
    }
    let mut best = (Status::Unknown, "other");
    for group in keyword.split('&') {
        let (status, family) = classify_simple(group);
        if status < best.0 {
            best = (status, family);
        }
    }
    best
}

/// Per-keyword aggregate over the corpus.
struct Coverage {
    rows: BTreeMap<String, (u64, BTreeSet<String>)>,
}

impl Coverage {
    fn new() -> Self {
        Self {
            rows: BTreeMap::new(),
        }
    }

    fn add(&mut self, keyword: &str, file: &str) {
        let entry = self.rows.entry(keyword.to_string()).or_default();
        entry.0 += 1;
        entry.1.insert(file.to_string());
    }

    fn write_tsv(&self, path: &std::path::Path) -> Result<(), String> {
        let mut out = String::from("keyword\tcount\tfiles\tread\twrite\tstatus\tfamily\n");
        for (keyword, (count, files)) in &self.rows {
            let (status, family) = classify(keyword);
            let write = if WRITE.contains(&keyword.as_str()) {
                "yes"
            } else {
                "no"
            };
            let read = match status {
                Status::Read => "yes",
                Status::Gap | Status::Ignore | Status::Unknown => "no",
            };
            out.push_str(&format!(
                "{keyword}\t{count}\t{}\t{read}\t{write}\t{status:?}\t{family}\n",
                files.len()
            ));
        }
        if let Some(parent) = path.parent() {
            fs::create_dir_all(parent).map_err(|e| format!("cannot create {parent:?}: {e}"))?;
        }
        fs::write(path, out).map_err(|e| format!("cannot write {}: {e}", path.display()))
    }
}

pub fn run(args: &[String]) -> Result<(), String> {
    let mut dir = repo_root().join("temp").join("corpus").join("step");
    let mut out: Option<PathBuf> = None;
    let mut with_occt = false;
    let mut with_nist = false;
    let mut occt_dir: Option<PathBuf> = None;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--dir" => dir = PathBuf::from(take_value(args, &mut i, "--dir")?),
            "--out" => out = Some(PathBuf::from(take_value(args, &mut i, "--out")?)),
            "--occt" => with_occt = true,
            "--nist" => with_nist = true,
            "--occt-dir" => occt_dir = Some(PathBuf::from(take_value(args, &mut i, "--occt-dir")?)),
            other => return Err(format!("unknown step-corpus coverage argument {other}")),
        }
        i += 1;
    }
    let source = crate::step_corpus::corpus_source(with_nist, with_occt, occt_dir)?;
    let parts = crate::step_corpus::corpus_parts(&dir, &source)?;
    let source_tag = match source {
        crate::step_corpus::CorpusSource::Occt(_) => "occt",
        crate::step_corpus::CorpusSource::Nist => "nist",
        _ => "repo",
    };
    let out_path = out.unwrap_or_else(|| {
        dir.join("report")
            .join(format!("step_coverage_{source_tag}.tsv"))
    });

    let mut coverage = Coverage::new();
    let mut parsed = 0usize;
    for part in &parts {
        let Ok(bytes) = fs::read(&part.path) else {
            continue;
        };
        let mut sink = CountingSink::new();
        let mut driver = Driver::new();
        let fed = (0..)
            .map(|step| {
                let start = step * 64 * 1024;
                if start >= bytes.len() {
                    None
                } else {
                    let end = (start + 64 * 1024).min(bytes.len());
                    Some(&bytes[start..end])
                }
            })
            .take_while(Option::is_some);
        let mut error = false;
        for chunk in fed.flatten() {
            if driver.feed(chunk, &mut sink).is_err() {
                error = true;
                break;
            }
        }
        if error || driver.finish(&mut sink).is_err() {
            continue;
        }
        parsed += 1;
        for keyword in sink.counts().keys() {
            coverage.add(keyword, &part.rel);
        }
    }

    coverage.write_tsv(&out_path)?;

    let mut per_status: BTreeMap<&'static str, (u64, usize)> = BTreeMap::new();
    let mut gaps: Vec<(String, u64, usize, &'static str)> = Vec::new();
    let mut unknown: Vec<(String, u64, usize)> = Vec::new();
    for (keyword, (count, files)) in &coverage.rows {
        let (status, family) = classify(keyword);
        let bucket = match status {
            Status::Read => "read",
            Status::Gap => "gap",
            Status::Ignore => "ignore",
            Status::Unknown => "unknown",
        };
        let entry = per_status.entry(bucket).or_default();
        entry.0 += count;
        entry.1 += 1;
        match status {
            Status::Gap => gaps.push((keyword.clone(), *count, files.len(), family)),
            Status::Unknown => unknown.push((keyword.clone(), *count, files.len())),
            _ => {}
        }
    }
    println!(
        "step-corpus coverage: parts={} parsed={} entities={} distinct={}",
        parts.len(),
        parsed,
        coverage.rows.values().map(|(c, _)| c).sum::<u64>(),
        coverage.rows.len(),
    );
    for (bucket, (count, kinds)) in &per_status {
        println!("  {bucket}: {count} instances / {kinds} keywords");
    }
    gaps.sort_by(|a, b| b.2.cmp(&a.2).then(b.1.cmp(&a.1)));
    println!("gap ledger (by file hits):");
    for (keyword, count, files, family) in &gaps {
        println!("  {keyword} [{family}]: {count} in {files} files");
    }
    if !unknown.is_empty() {
        unknown.sort_by_key(|row| std::cmp::Reverse(row.2));
        println!("UNCLASSIFIED (extend the ledger):");
        for (keyword, count, files) in &unknown {
            println!("  {keyword}: {count} in {files} files");
        }
    }
    println!("wrote {}", out_path.display());
    Ok(())
}

fn repo_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .expect("xtask lives in the workspace root")
        .to_path_buf()
}

fn take_value(args: &[String], i: &mut usize, name: &str) -> Result<String, String> {
    *i += 1;
    args.get(*i)
        .cloned()
        .ok_or_else(|| format!("{name} needs a value"))
}

/// Abstract supertypes: OCCT keeps a reader for internal dispatch but
/// files always carry a concrete subtype.
#[allow(dead_code)]
const OCCT_ABSTRACT_SUPERTYPES: &[&str] = &[
    "conic",
    "curve",
    "surface",
    "edge",
    "face",
    "loop",
    "path",
    "vertex",
    "point",
    "solid_model",
    "elementary_surface",
    "swept_surface",
    "connected_face_set",
    "connected_edge_set",
    "placement",
    "topological_representation_item",
    "geometric_representation_item",
    "bounded_curve",
    "bounded_surface",
    "representation",
    "representation_item",
    "pcursor",
    "colour",
    "camera_model",
    "cartesian_transformation_operator",
];

/// OCCT data-only records: OCCT reads them as model data but never
/// translates them to shapes; the reader ignores them the same way.
#[allow(dead_code)]
const OCCT_DATA_ONLY: &[&str] = &[
    "subedge",
    "subface",
    "seam_edge",
    "oriented_path",
    "csg_solid",
    "boolean_result",
    "block",
    "half_space_solid",
    "boxed_half_space",
    "solid_replica",
    "right_angular_wedge",
    "su_parameters",
    "precision_qualifier",
    "tangent",
    "extension",
    "template",
    "template_instance",
    "euler_angles",
];

#[test]
fn every_occt_reader_class_is_accounted_for() {
    let snapshot = include_str!("occt_reader_classes.txt");
    let ledger: std::collections::BTreeSet<String> = ocad_step::read_ledger::all_keywords()
        .map(|k| k.replace('_', ""))
        .collect();
    let _canon = |s: &str| s.replace('_', "").to_string();
    let mut unaccounted = Vec::new();
    for line in snapshot.lines() {
        if line.starts_with("//") || line.trim().is_empty() {
            continue;
        }
        let (name, _domain) = line.split_once('\t').unwrap_or((line, ""));
        if name.is_empty() {
            continue;
        }
        if OCCT_ABSTRACT_SUPERTYPES.contains(&name) || OCCT_DATA_ONLY.contains(&name) {
            continue;
        }
        let bare = name.replace('_', "");
        let status = classify(name).0;
        let by_prefix = ocad_step::read_ledger::prefix_status(name);
        let accounted = status != Status::Unknown
            || ledger.contains(&bare)
            || by_prefix.is_some()
            || bare.ends_with("shaperepresentation")
            || bare.ends_with("tolerance");
        if !accounted {
            unaccounted.push(name);
        }
    }
    assert!(
        unaccounted.is_empty(),
        "OCCT reader classes missing from the ledger: {unaccounted:?}"
    );
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used)]
mod tests {
    use super::*;

    #[test]
    fn simple_classifications_follow_the_ledger() {
        assert_eq!(classify("cartesian_point"), (Status::Read, "geometry"));
        assert_eq!(classify("toroidal_surface"), (Status::Read, "geometry"));
        assert_eq!(
            classify("degenerate_toroidal_surface"),
            (Status::Read, "geometry")
        );
        assert_eq!(classify("composite_curve"), (Status::Read, "geometry"));
        assert_eq!(
            classify("composite_curve_on_surface"),
            (Status::Read, "geometry")
        );
        assert_eq!(
            classify("reparametrised_composite_curve_segment"),
            (Status::Read, "geometry")
        );
        assert_eq!(
            classify("bounded_surface_curve"),
            (Status::Read, "geometry")
        );
        assert_eq!(classify("boolean_result"), (Status::Read, "geometry"));
        assert_eq!(
            classify("constructive_geometry_representation"),
            (Status::Read, "feature")
        );
        assert_eq!(classify("apll_point"), (Status::Read, "feature"));
        assert_eq!(classify("fea_model_3d"), (Status::Read, "fea"));
        assert_eq!(
            classify("volume_3d_element_representation"),
            (Status::Read, "fea")
        );
        assert_eq!(
            classify("edge_based_wireframe_model"),
            (Status::Read, "topology")
        );
        assert_eq!(classify("wire_shell"), (Status::Read, "topology"));
        assert_eq!(classify("vertex_shell"), (Status::Read, "topology"));
        assert_eq!(
            classify("shell_based_wireframe_model"),
            (Status::Read, "topology")
        );
        assert_eq!(
            classify("shell_based_wireframe_shape_representation"),
            (Status::Read, "assembly")
        );
        assert_eq!(classify("mapped_item"), (Status::Read, "assembly"));
        assert_eq!(
            classify("cartesian_transformation_operator_2d"),
            (Status::Read, "assembly")
        );
        assert_eq!(
            classify("cartesian_transformation_operator_3d"),
            (Status::Read, "assembly")
        );
        assert_eq!(classify("swept_surface"), (Status::Gap, "geometry"));
        assert_eq!(classify("degenerate_pcurve"), (Status::Read, "geometry"));
        assert_eq!(classify("point_replica"), (Status::Read, "geometry"));
        assert_eq!(classify("offset_curve_2d"), (Status::Read, "geometry"));
        assert_eq!(classify("oriented_surface"), (Status::Read, "geometry"));
        assert_eq!(classify("surface_patch"), (Status::Read, "geometry"));
        assert_eq!(classify("rectangular_pyramid"), (Status::Read, "geometry"));
        assert_eq!(classify("tetrahedron"), (Status::Read, "geometry"));
        assert_eq!(classify("convex_hexahedron"), (Status::Read, "geometry"));
        assert_eq!(classify("ellipsoid"), (Status::Read, "geometry"));
        assert_eq!(classify("eccentric_cone"), (Status::Read, "geometry"));
        assert_eq!(
            classify("rectangular_composite_surface"),
            (Status::Read, "geometry")
        );
        assert_eq!(classify("connected_face_set"), (Status::Read, "topology"));
        assert_eq!(classify("solid_replica"), (Status::Read, "topology"));
        assert_eq!(
            classify("geometric_set_replica"),
            (Status::Read, "geometry")
        );
        assert_eq!(
            classify("face_based_surface_model"),
            (Status::Read, "topology")
        );
        assert_eq!(classify("extruded_area_solid"), (Status::Read, "topology"));
        assert_eq!(classify("extruded_face_solid"), (Status::Read, "topology"));
        assert_eq!(classify("revolved_area_solid"), (Status::Read, "topology"));
        assert_eq!(classify("revolved_face_solid"), (Status::Read, "topology"));
        assert_eq!(
            classify("surface_curve_swept_area_solid"),
            (Status::Read, "topology")
        );
        assert_eq!(
            classify("surface_curve_swept_face_solid"),
            (Status::Read, "topology")
        );
        assert_eq!(classify("swept_disk_solid"), (Status::Read, "topology"));
        assert_eq!(classify("approval"), (Status::Ignore, "management"));
        assert_eq!(
            classify("advanced_brep_shape_representation"),
            (Status::Read, "assembly")
        );
        assert_eq!(
            classify("draughting_pre_defined_colour"),
            (Status::Read, "style")
        );
        assert_eq!(classify("curve_style"), (Status::Read, "style"));
        assert_eq!(
            classify("surface_style_rendering_with_properties"),
            (Status::Read, "style")
        );
        assert_eq!(
            classify("surface_style_transparent"),
            (Status::Read, "style")
        );
        assert_eq!(
            classify("presentation_style_by_context"),
            (Status::Read, "style")
        );
        for keyword in [
            "curve_style_font",
            "curve_style_font_pattern",
            "externally_defined_text_font",
            "point_style",
            "surface_style_boundary",
            "surface_style_parameter_line",
            "surface_texture_representation",
            "presented_item_representation",
            "applied_presented_item",
            "presentation_view",
            "invisibility",
            "context_dependent_invisibility",
            "text_style",
            "text_style_for_defined_font",
            "text_style_with_box_characteristics",
        ] {
            assert_eq!(classify(keyword), (Status::Read, "style"), "{keyword}");
        }
    }

    #[test]
    fn complex_instances_reduce_to_the_strongest_group() {
        // Rational with-knots complex: one read group wins.
        let (status, _) = classify(
            "b_spline_curve_with_knots&bounded_curve&b_spline_curve&curve&geometric_\
representation_item&rational_b_spline_curve&representation_item",
        );
        assert_eq!(status, Status::Read);
        // Tessellated complex: a gap group beats the structural riders.
        let (status, family) =
            classify("tessellated_face&tessellated_geometry_representation&tessellated_item");
        assert_eq!(status, Status::Gap);
        assert_eq!(family, "tessellated");
        // Repositioned tessellated presentation set: the read groups win.
        assert_eq!(
            classify(
                "geometric_representation_item&repositioned_tessellated_item&representation_item&tessellated_geometric_set&tessellated_item"
            ),
            (Status::Read, "tessellated")
        );
    }

    #[test]
    fn prefix_rules_cover_whole_families() {
        assert_eq!(
            classify(
                "geometric_tolerance&geometric_tolerance_with_datum_reference&position_tolerance"
            ),
            (Status::Read, "pmi")
        );
        assert_eq!(
            classify("dimensional_characteristic_representation"),
            (Status::Read, "pmi")
        );
        assert_eq!(
            classify("tessellated_shape_representation"),
            (Status::Read, "tessellated")
        );
        assert_eq!(classify("kinematic_pair"), (Status::Gap, "kinematics"));
        assert_eq!(classify("kinematic_link"), (Status::Read, "kinematics"));
        assert_eq!(classify("oriented_joint"), (Status::Read, "kinematics"));
        assert_eq!(classify("surface_pair"), (Status::Read, "kinematics"));
        assert_eq!(classify("revolute_pair"), (Status::Read, "kinematics"));
        assert_eq!(
            classify("kinematic_pair_value"),
            (Status::Gap, "kinematics")
        );
        assert_eq!(classify("annotation_plane"), (Status::Read, "annotation"));
        assert_eq!(classify("draughting_callout"), (Status::Read, "annotation"));
        assert_eq!(
            classify(
                "dimension_curve_directed_callout&draughting_callout&draughting_elements&geometric_representation_item&linear_dimension&representation_item"
            ),
            (Status::Read, "annotation")
        );
        assert_eq!(
            classify("drawing_unknown_record"),
            (Status::Gap, "annotation")
        );
        assert_eq!(classify("all_around_shape_aspect"), (Status::Read, "pmi"));
        assert_eq!(classify("value_range"), (Status::Read, "pmi"));
        assert_eq!(classify("measure_qualification"), (Status::Read, "pmi"));
        assert_eq!(
            classify("shape_aspect_deriving_relationship"),
            (Status::Read, "feature")
        );
        assert_eq!(
            classify("cubic_bezier_triangulated_face"),
            (Status::Read, "tessellated")
        );
        assert_eq!(
            classify("cubic_bezier_tessellated_edge"),
            (Status::Read, "tessellated")
        );
    }

    #[test]
    fn unknown_catch_all_reports_for_triage() {
        assert_eq!(classify("mystery_widget_9000"), (Status::Unknown, "other"));
    }

    #[test]
    fn write_list_stays_inside_the_read_ledger() {
        // The writer only emits entities the reader accepts back; its
        // context/product-chain records are management data the reader
        // deliberately skips, so Ignore is allowed next to Read.
        for keyword in WRITE {
            let (status, _) = classify(keyword);
            assert!(
                matches!(status, Status::Read | Status::Ignore),
                "write keyword {keyword} classified {status:?}"
            );
        }
    }
}
