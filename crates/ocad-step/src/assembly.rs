//! Assembly structure reading (L-04 foundation, L-06 data): products,
//! occurrence hierarchy, and per-instance rigid transforms.
//!
//! Each `NEXT_ASSEMBLY_USAGE_OCCURRENCE` (linked through a
//! `PRODUCT_DEFINITION_SHAPE` to a `CONTEXT_DEPENDENT_SHAPE_REPRESENTATION`)
//! is one component placement. `ITEM_DEFINED_TRANSFORMATION(item1, item2)`
//! maps the child's coordinate frame (`item1`) into the parent's (`item2`),
//! `origin2 + R2 * R1^T * (p - origin1)`, and transforms compose along the
//! tree.
//!
//! Structure is recorded flat (same policy as the topology records in
//! [`crate::geom`]): products, occurrences, and per-occurrence placements;
//! the B-rep assembly model belongs to ocad-brep/ocad-assembly. The tree
//! walker and the conservative instantiated bounding box
//! ([`MappedFile::instantiated_bounds`]) are the numeric verification
//! instrument for this slice (WP0.4, numerical verification instead of
//! rendering).

use std::collections::{BTreeMap, BTreeSet};

use nalgebra::{Matrix3, Point3, Vector2, Vector3};
use ocad_brep::Curve3;

use crate::entity_table::EntityLookup;
use crate::error::StepError;
use crate::geom::{
    AxisFrame, BooleanOperator, CsgPrimitivePlacement, CsgPrimitiveRecord, CsgPrimitiveShape,
    MappedCurve, MappedDirection, MappedFile, MappedPoint, MappedSurface, ref_id,
};
use crate::parser::{Entity, Param};

/// One product (part or assembly): `PRODUCT` through its definition chain.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ProductRecord {
    /// `PRODUCT` entity id.
    pub id: u64,
    /// Definition (`PRODUCT_DEFINITION`) carrying the shape.
    pub definition: u64,
    /// Product identifier (first attribute).
    pub identifier: String,
    /// Product name (second attribute, falling back to the identifier when
    /// empty).
    pub name: String,
    /// Product description (third attribute).
    pub description: String,
    /// Shape representation referenced through
    /// `SHAPE_DEFINITION_REPRESENTATION`, if any.
    pub shape_rep: Option<u64>,
}

/// One `NEXT_ASSEMBLY_USAGE_OCCURRENCE`: a child definition used inside a
/// parent definition, with its placement if the file carries one.
#[derive(Debug, Clone, PartialEq)]
pub struct OccurrenceRecord {
    /// `NAUO` entity id.
    pub id: u64,
    /// Occurrence name: the description when present, else the name, else
    /// the identifier.
    pub name: String,
    /// Parent `PRODUCT_DEFINITION`.
    pub parent_definition: u64,
    /// Child `PRODUCT_DEFINITION` (shared definitions are legal: one `nut`
    /// definition, three occurrences).
    pub child_definition: u64,
    /// Placement from the linked `CONTEXT_DEPENDENT_SHAPE_REPRESENTATION`.
    pub placement: Option<InstancePlacement>,
}

/// One `ASSEMBLY_COMPONENT_USAGE` subtype record other than a plain
/// `NEXT_ASSEMBLY_USAGE_OCCURRENCE`: quantified usage, higher usage and the
/// bare base class.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ComponentUsageRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Lowercase source keyword.
    pub keyword: String,
    /// Product-definition relationship identifier.
    pub identifier: Option<String>,
    /// Relationship name.
    pub name: Option<String>,
    /// Relationship description.
    pub description: Option<String>,
    /// Relating product-definition reference.
    pub relating_definition: Option<u64>,
    /// Related product-definition reference.
    pub related_definition: Option<u64>,
    /// Reference designator when present.
    pub reference_designator: Option<String>,
    /// Quantified-usage quantity reference or numeric value kind.
    pub quantity: Option<u64>,
    /// Quantified-usage quantity type keyword when present.
    pub quantity_kind: Option<String>,
    /// Specified-higher-usage upper usage reference.
    pub upper_usage: Option<u64>,
    /// Specified-higher-usage next usage reference.
    pub next_usage: Option<u64>,
}

/// One `ASSEMBLY_COMPONENT_USAGE_SUBSTITUTE` record.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ComponentUsageSubstituteRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Substitute name.
    pub name: Option<String>,
    /// Substitute definition text.
    pub definition: Option<String>,
    /// Base component-usage reference.
    pub base: Option<u64>,
    /// Substitute component-usage reference.
    pub substitute: Option<u64>,
}

/// Where and how an occurrence sits inside the parent's representation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct InstancePlacement {
    /// Child shape representation.
    pub child_rep: u64,
    /// Parent shape representation the child is placed into.
    pub parent_rep: u64,
    /// `ITEM_DEFINED_TRANSFORMATION` item 1 (the child-local frame).
    /// Unused (zero) when `operator` is set.
    pub item1: u64,
    /// `ITEM_DEFINED_TRANSFORMATION` item 2 (the frame in the parent rep).
    /// Unused (zero) when `operator` is set.
    pub item2: u64,
    /// The transformation operator as a cartesian transformation operator
    /// (origin plus orthonormal axes and a positive uniform scale), resolved
    /// at extraction. `None` keeps the item-defined frame pair.
    pub operator: Option<Similarity3>,
}

/// A rigid transform mapping child-local coordinates to parent coordinates:
/// `p_parent = translation + rotation * p_child`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Rigid3 {
    /// Rotation `R2 * R1^T`.
    pub rotation: Matrix3<f64>,
    /// `origin2 - rotation * origin1`.
    pub translation: Vector3<f64>,
}

impl Rigid3 {
    /// The identity transform.
    pub fn identity() -> Self {
        Self {
            rotation: Matrix3::identity(),
            translation: Vector3::zeros(),
        }
    }

    /// The transform from the `item1` frame to the `item2` frame: `item2`
    /// is the target frame and `item1` the origin frame.
    pub fn from_placements(item1: &AxisFrame, item2: &AxisFrame) -> Self {
        let r1 = Matrix3::from_columns(&[item1.x, item1.y, item1.z]);
        let r2 = Matrix3::from_columns(&[item2.x, item2.y, item2.z]);
        let rotation = r2 * r1.transpose();
        let translation = item2.origin.coords - rotation * item1.origin.coords;
        Self {
            rotation,
            translation,
        }
    }

    /// The transform from the identity frame into `frame` (axes as columns
    /// and the frame origin as translation).
    pub fn from_frame(frame: &AxisFrame) -> Self {
        Self {
            rotation: Matrix3::from_columns(&[frame.x, frame.y, frame.z]),
            translation: frame.origin.coords,
        }
    }

    /// Applies to a point.
    pub fn apply(&self, p: Point3<f64>) -> Point3<f64> {
        Point3::from(self.translation + self.rotation * p.coords)
    }

    /// The same transform in the ocad-math value type, ready for
    /// [`ocad_build::transformed_body`].
    pub fn to_math(&self) -> ocad_math::Rigid3 {
        ocad_math::Rigid3::new(self.rotation, self.translation)
    }

    /// Conservative axis-aligned bounds of a transformed box.
    pub fn transform_bounds(
        &self,
        min: &Point3<f64>,
        max: &Point3<f64>,
    ) -> (Point3<f64>, Point3<f64>) {
        self.transform_scaled_bounds(min, max, 1.0)
    }

    /// Conservative axis-aligned bounds of a box scaled by a positive factor
    /// about the origin and then mapped by this rigid transform.
    pub fn transform_scaled_bounds(
        &self,
        min: &Point3<f64>,
        max: &Point3<f64>,
        scale: f64,
    ) -> (Point3<f64>, Point3<f64>) {
        let mut new_min = Point3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
        let mut new_max = Point3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
        for cx in [min.x, max.x] {
            for cy in [min.y, max.y] {
                for cz in [min.z, max.z] {
                    let corner = self.apply(Point3::new(cx * scale, cy * scale, cz * scale));
                    new_min = new_min.inf(&corner);
                    new_max = new_max.sup(&corner);
                }
            }
        }
        (new_min, new_max)
    }
}

fn include(bounds: &mut Option<(Point3<f64>, Point3<f64>)>, p: Point3<f64>) {
    *bounds = Some(match bounds {
        Some((min, max)) => (min.inf(&p), max.sup(&p)),
        None => (p, p),
    });
}

fn include_box(
    bounds: &mut Option<(Point3<f64>, Point3<f64>)>,
    min: Point3<f64>,
    max: Point3<f64>,
) {
    *bounds = Some(match bounds {
        Some((lo, hi)) => (lo.inf(&min), hi.sup(&max)),
        None => (min, max),
    });
}

fn include_disk_bounds(
    bounds: &mut Option<(Point3<f64>, Point3<f64>)>,
    center: Point3<f64>,
    radius: f64,
    direction: &Vector3<f64>,
) {
    if !radius.is_finite() || radius < 0.0 {
        return;
    }
    let center_values = [center.x, center.y, center.z];
    let direction_values = [direction.x, direction.y, direction.z];
    let mut min = [f64::INFINITY; 3];
    let mut max = [f64::NEG_INFINITY; 3];
    for axis in 0..3 {
        let component = direction_values[axis];
        let extent = radius * (1.0 - component * component).max(0.0).sqrt();
        min[axis] = center_values[axis] - extent;
        max[axis] = center_values[axis] + extent;
    }
    if min.iter().all(|value| value.is_finite()) && max.iter().all(|value| value.is_finite()) {
        include(bounds, Point3::new(min[0], min[1], min[2]));
        include(bounds, Point3::new(max[0], max[1], max[2]));
    }
}

/// The assembly facts extracted from one file.
#[derive(Debug, Default, Clone)]
pub struct AssemblyModel {
    /// Product definitions in entity-id order, one record per definition;
    /// definitions sharing a product repeat its metadata.
    pub products: Vec<ProductRecord>,
    /// Occurrences in entity-id order.
    pub occurrences: Vec<OccurrenceRecord>,
    /// Non-NAUO assembly component usage records in entity-id order.
    pub component_usages: Vec<ComponentUsageRecord>,
    /// Component usage substitute records in entity-id order.
    pub component_usage_substitutes: Vec<ComponentUsageSubstituteRecord>,
    /// Shape-representation items (`SHAPE_REPRESENTATION` and subtypes),
    /// keyed by representation id — the geometry anchors for the walkers.
    pub rep_items: BTreeMap<u64, Vec<u64>>,
    /// Simple shape-representation relationships joining two representations
    /// (the product representation to the representation holding the solid).
    pub rep_links: Vec<(u64, u64)>,
    /// Product-definition-shape entity id -> definition entity id.
    pub product_definition_shapes: BTreeMap<u64, u64>,
    /// Every `PRODUCT_DEFINITION` entity id in the file.
    pub product_definitions: BTreeSet<u64>,
    /// Every `PRODUCT_DEFINITION_FORMATION` entity id in the file.
    pub product_definition_formations: BTreeSet<u64>,
    /// Occurrences whose placement transform exists in the file but cannot
    /// be represented as a rigid transform (a scaled or non-orthonormal
    /// cartesian transformation operator), keyed by occurrence id with the
    /// reason. The occurrence walkers refuse these subtrees instead of
    /// silently placing them at identity; the conservative bounds walker
    /// skips them (no error channel there, the body paths carry the
    /// refusal).
    pub rejected_occurrences: BTreeMap<u64, &'static str>,
}

impl MappedFile {
    /// The assembly facts for this file (empty when the file has none).
    pub fn assembly(&self) -> &AssemblyModel {
        &self.assembly
    }

    /// The definition that is never a child (the assembly root); `None` when
    /// there is no assembly or no unique root.
    pub fn assembly_root(&self) -> Option<u64> {
        let children: BTreeSet<u64> = self
            .assembly
            .occurrences
            .iter()
            .map(|o| o.child_definition)
            .collect();
        let mut roots: Vec<u64> = self
            .assembly
            .occurrences
            .iter()
            .map(|o| o.parent_definition)
            .filter(|d| !children.contains(d))
            .collect();
        roots.sort();
        roots.dedup();
        match roots[..] {
            [root] => Some(root),
            _ => None,
        }
    }

    /// The product record behind a definition, if any.
    pub fn product_of_definition(&self, definition: u64) -> Option<&ProductRecord> {
        self.assembly
            .products
            .iter()
            .find(|p| p.definition == definition)
    }

    /// Occurrences directly inside `parent_definition`, entity-id order.
    pub fn occurrences_of(&self, parent_definition: u64) -> Vec<&OccurrenceRecord> {
        self.assembly
            .occurrences
            .iter()
            .filter(|o| o.parent_definition == parent_definition)
            .collect()
    }

    /// The instance transform of an occurrence, resolved through the mapped
    /// frames; identity is only implied when the file carries no placement.
    pub fn occurrence_transform(&self, occurrence: &OccurrenceRecord) -> Option<Similarity3> {
        occurrence
            .placement
            .as_ref()
            .and_then(|p| placement_similarity(p, self))
    }

    /// Items of the shape representation attached to a definition, if any.
    pub fn definition_shape_items(&self, definition: u64) -> Option<&[u64]> {
        let rep = self.product_of_definition(definition)?.shape_rep?;
        self.assembly.rep_items.get(&rep).map(Vec::as_slice)
    }

    pub(crate) fn connected_definition_items(&self, definition: u64) -> Vec<u64> {
        let Some(rep) = self
            .product_of_definition(definition)
            .and_then(|p| p.shape_rep)
        else {
            return Vec::new();
        };
        self.connected_representation_items(rep)
    }

    pub(crate) fn connected_representation_items(&self, rep: u64) -> Vec<u64> {
        let mut queue = vec![rep];
        let mut seen = Vec::new();
        let mut items = Vec::new();
        while let Some(id) = queue.pop() {
            if seen.contains(&id) {
                continue;
            }
            seen.push(id);
            if let Some(list) = self.assembly.rep_items.get(&id) {
                for &item in list {
                    if !items.contains(&item) {
                        items.push(item);
                    }
                }
            }
            for &(a, b) in &self.assembly.rep_links {
                if a == id && !seen.contains(&b) {
                    queue.push(b);
                } else if b == id && !seen.contains(&a) {
                    queue.push(a);
                }
            }
        }
        items
    }

    /// Solid entity ids directly carried by a definition's shape
    /// representation, in item order.
    pub fn definition_solids(&self, definition: u64) -> Vec<u64> {
        self.connected_definition_items(definition)
            .into_iter()
            .filter(|item| self.solids.iter().any(|solid| solid.id == *item))
            .collect()
    }

    /// Shell-model entity ids directly carried by a definition's shape
    /// representation, in item order.
    pub fn definition_shell_models(&self, definition: u64) -> Vec<u64> {
        self.connected_definition_items(definition)
            .into_iter()
            .filter(|item| self.shell_models.iter().any(|model| model.id == *item))
            .collect()
    }

    /// Solid-replica ids directly carried by a definition's shape
    /// representation, in item order.
    pub fn definition_solid_replicas(&self, definition: u64) -> Vec<u64> {
        self.connected_definition_items(definition)
            .into_iter()
            .filter(|item| {
                self.solid_replicas
                    .iter()
                    .any(|replica| replica.id == *item)
            })
            .collect()
    }

    /// Face-based surface model ids directly carried by a definition's
    /// shape representation, in item order.
    pub fn definition_face_based_surface_models(&self, definition: u64) -> Vec<u64> {
        self.connected_definition_items(definition)
            .into_iter()
            .filter(|item| {
                self.face_based_surface_models
                    .iter()
                    .any(|model| model.id == *item)
            })
            .collect()
    }

    /// Conservative axis-aligned bounds of one definition's geometry in its
    /// own coordinate system, walked through the recorded structure: shape
    /// representation items -> solids -> shells -> faces -> surfaces
    /// (analytic anchors or spline control points) and faces -> bounds ->
    /// loops -> oriented edges -> edge curves -> vertex points -> points.
    /// Mapped item representations contribute their items' bounds transformed
    /// by the resolved mapping placement. Definitions with occurrences
    /// recursively include their children's bounds, transformed by each
    /// occurrence's placement. Solids and shell models whose records reference
    /// missing entities are skipped, matching body construction.
    pub fn definition_bounds(&self, definition: u64) -> Option<(Point3<f64>, Point3<f64>)> {
        self.definition_bounds_guarded(definition, &mut BTreeSet::new())
    }

    /// Bounds of one definition's own shape representation, without folding
    /// in occurrences of child definitions. `None` when the definition has no
    /// shape representation or no bounded items.
    pub fn definition_own_bounds(&self, definition: u64) -> Option<(Point3<f64>, Point3<f64>)> {
        let product = self.product_of_definition(definition)?;
        product.shape_rep?;
        let mut bounds: Option<(Point3<f64>, Point3<f64>)> = None;
        let mut stack = BTreeSet::new();
        for item in self.connected_definition_items(definition) {
            self.accumulate_item_bounds_guarded(item, &mut stack, &mut bounds);
        }
        bounds
    }

    /// Full instantiated bounds of the assembly: the root definition's
    /// bounds with the whole occurrence tree folded in.
    pub fn instantiated_bounds(&self) -> Option<(Point3<f64>, Point3<f64>)> {
        self.definition_bounds(self.assembly_root()?)
    }

    fn definition_bounds_guarded(
        &self,
        definition: u64,
        stack: &mut BTreeSet<u64>,
    ) -> Option<(Point3<f64>, Point3<f64>)> {
        if !stack.insert(definition) {
            // Cyclic hierarchy: treat the repeated side as empty rather than
            // recursing forever; the audit counts surface this via the tree.
            return None;
        }
        let mut bounds: Option<(Point3<f64>, Point3<f64>)> = None;
        if let Some(product) = self.product_of_definition(definition) {
            if product.shape_rep.is_some() {
                for item in self.connected_definition_items(definition) {
                    self.accumulate_item_bounds_guarded(item, stack, &mut bounds);
                }
            }
        }
        for occurrence in self.occurrences_of(definition) {
            // A rejected placement leaves no conservative box here (no
            // error channel); the body walkers refuse the subtree instead.
            if self
                .assembly
                .rejected_occurrences
                .contains_key(&occurrence.id)
            {
                continue;
            }
            let child = self.definition_bounds_guarded(occurrence.child_definition, stack);
            let (cmin, cmax) = match child {
                Some(b) => b,
                None => continue,
            };
            let transform = self
                .occurrence_transform(occurrence)
                .unwrap_or_else(Similarity3::identity);
            let rigid = Rigid3 {
                rotation: transform.rotation,
                translation: transform.translation,
            };
            let (tmin, tmax) = rigid.transform_scaled_bounds(&cmin, &cmax, transform.scale);
            include(&mut bounds, tmin);
            include(&mut bounds, tmax);
        }
        stack.remove(&definition);
        bounds
    }

    fn accumulate_item_bounds_guarded(
        &self,
        item: u64,
        stack: &mut BTreeSet<u64>,
        bounds: &mut Option<(Point3<f64>, Point3<f64>)>,
    ) {
        if let Some(replica) = self.solid_replicas.iter().find(|r| r.id == item) {
            if !stack.insert(item) {
                return;
            }
            let mut local: Option<(Point3<f64>, Point3<f64>)> = None;
            self.accumulate_item_bounds_guarded(replica.parent_solid, stack, &mut local);
            stack.remove(&item);
            let Some((min, max)) = local else {
                return;
            };
            let (tmin, tmax) = replica
                .transform
                .transform_scaled_bounds(&min, &max, replica.scale);
            include(bounds, tmin);
            include(bounds, tmax);
            return;
        }
        if let Some(replica) = self.geometric_set_replicas.iter().find(|r| r.id == item) {
            if !stack.insert(item) {
                return;
            }
            let mut local: Option<(Point3<f64>, Point3<f64>)> = None;
            self.accumulate_item_bounds_guarded(replica.parent_set, stack, &mut local);
            stack.remove(&item);
            let Some((min, max)) = local else {
                return;
            };
            let (tmin, tmax) = replica
                .transform
                .transform_scaled_bounds(&min, &max, replica.scale);
            include(bounds, tmin);
            include(bounds, tmax);
            return;
        }
        let Some(mapped) = self
            .mappings
            .mapped_items
            .iter()
            .find(|mapped| mapped.entity_id == item)
        else {
            self.accumulate_item_bounds(item, bounds);
            return;
        };
        let Some(rep) = mapped.mapped_representation else {
            return;
        };
        if !stack.insert(rep) {
            return;
        }
        let mut local: Option<(Point3<f64>, Point3<f64>)> = None;
        for item in self.connected_representation_items(rep) {
            self.accumulate_item_bounds_guarded(item, stack, &mut local);
        }
        stack.remove(&rep);
        let Some((min, max)) = local else {
            return;
        };
        let Some(crate::mapping::MappingTransform::ThreeD(transform)) = mapped.transform else {
            return;
        };
        let rigid = Rigid3 {
            rotation: transform.rotation,
            translation: transform.translation,
        };
        let (tmin, tmax) = rigid.transform_scaled_bounds(&min, &max, transform.scale);
        include(bounds, tmin);
        include(bounds, tmax);
    }

    fn accumulate_item_bounds(&self, item: u64, bounds: &mut Option<(Point3<f64>, Point3<f64>)>) {
        // Coordinate frames (AXIS2_PLACEMENT_3D items) carry no geometry:
        // placement normalization on write moves their origins, and the
        // reference bounds measure only the geometry itself.
        if let Some(MappedPoint::P3(p)) = self.model.point(item) {
            include(bounds, *p);
        }
        if self.geometric_sets.iter().any(|set| set.id == item) {
            self.accumulate_geometric_set_bounds(item, &mut BTreeSet::new(), bounds, 0);
        }
        if let Some(solid) = self.solids.iter().find(|s| s.id == item) {
            let boundaries = std::iter::once(solid.shell).chain(solid.voids.iter().copied());
            if boundaries
                .clone()
                .all(|boundary| crate::brep::shell_records_resolve(self, boundary))
                && let Some(shell) = self.shells.iter().find(|s| s.id == solid.shell)
            {
                for face in &shell.faces {
                    self.accumulate_face_bounds(*face, bounds);
                }
            }
        }
        if let Some(shape) = self.tessellated_shapes.iter().find(|s| s.id == item) {
            for &face in &shape.items {
                self.accumulate_tessellated_face_bounds(face, bounds);
            }
        } else if self.tessellated_faces.iter().any(|f| f.id == item) {
            self.accumulate_tessellated_face_bounds(item, bounds);
        }
        if let Some(record) = self.extruded_face_solids.iter().find(|r| r.id == item) {
            let mut points = Vec::new();
            self.collect_face_boundary_points(record.swept_face, &mut points);
            let shift = record.direction * record.depth_mm;
            for point in points {
                include(bounds, point);
                include(bounds, point + shift);
            }
        }
        if let Some(record) = self.extruded_area_solids.iter().find(|r| r.id == item) {
            let mut local: Option<(Point3<f64>, Point3<f64>)> = None;
            if let Some(profile) = self
                .curve_bounded_surfaces
                .iter()
                .find(|profile| profile.id == record.swept_area)
            {
                self.accumulate_surface_bounds(profile.basis_surface, &mut local, 8);
                for &boundary in &profile.boundaries {
                    let mut segments = Vec::new();
                    crate::brep::collect_loose_boundary_segments(self, boundary, &mut segments);
                    for (parent, _) in segments {
                        let Some(curve) = self.model.curve(parent) else {
                            continue;
                        };
                        match curve {
                            MappedCurve::Circle(circle) => {
                                for angle in [
                                    0.0,
                                    std::f64::consts::FRAC_PI_2,
                                    std::f64::consts::PI,
                                    1.5 * std::f64::consts::PI,
                                ] {
                                    include(&mut local, circle.point(angle));
                                }
                            }
                            MappedCurve::Ellipse(ellipse) => {
                                for angle in [
                                    0.0,
                                    std::f64::consts::FRAC_PI_2,
                                    std::f64::consts::PI,
                                    1.5 * std::f64::consts::PI,
                                ] {
                                    include(&mut local, ellipse.point(angle));
                                }
                            }
                            _ => {
                                for point in mapped_curve_samples(curve) {
                                    include(&mut local, point);
                                }
                            }
                        }
                    }
                }
            }
            if let Some((min, max)) = local {
                let shift = record.direction * record.depth_mm;
                include(bounds, min);
                include(bounds, max);
                include(bounds, min + shift);
                include(bounds, max + shift);
            }
        }
        if let Some(record) = self.revolved_face_solids.iter().find(|r| r.id == item) {
            let mut points = Vec::new();
            self.collect_face_boundary_points(record.swept_face, &mut points);
            include_revolved_points(
                &points,
                record.axis.origin,
                record.axis.dir,
                record.angle_rad,
                bounds,
            );
        }
        if let Some(record) = self.revolved_area_solids.iter().find(|r| r.id == item) {
            let mut points = Vec::new();
            if let Some(profile) = self
                .curve_bounded_surfaces
                .iter()
                .find(|profile| profile.id == record.swept_area)
            {
                self.collect_area_boundary_points(profile.id, &mut points);
            }
            include_revolved_points(
                &points,
                record.axis.origin,
                record.axis.dir,
                record.angle_rad,
                bounds,
            );
        }
        if let Some(record) = self
            .surface_curve_swept_face_solids
            .iter()
            .find(|r| r.id == item)
        {
            let mut points = Vec::new();
            self.collect_face_boundary_points(record.swept_face, &mut points);
            let profile_surface = self
                .faces
                .iter()
                .find(|face| face.id == record.swept_face)
                .map(|face| face.surface)
                .unwrap_or(0);
            self.accumulate_surface_curve_swept_bounds(
                &points,
                profile_surface,
                record.directrix,
                record.start_param,
                record.end_param,
                record.reference_surface,
                bounds,
            );
        }
        if let Some(record) = self
            .surface_curve_swept_area_solids
            .iter()
            .find(|r| r.id == item)
        {
            let mut points = Vec::new();
            let profile_surface = self
                .curve_bounded_surfaces
                .iter()
                .find(|profile| profile.id == record.swept_area)
                .map(|profile| {
                    self.collect_area_boundary_points(profile.id, &mut points);
                    profile.basis_surface
                })
                .unwrap_or(0);
            self.accumulate_surface_curve_swept_bounds(
                &points,
                profile_surface,
                record.directrix,
                record.start_param,
                record.end_param,
                record.reference_surface,
                bounds,
            );
        }
        if let Some(record) = self.swept_disk_solids.iter().find(|r| r.id == item) {
            self.accumulate_swept_disk_bounds(record, bounds);
        }
        if let Some(model) = self.shell_models.iter().find(|m| m.id == item) {
            if !model
                .boundaries
                .iter()
                .all(|boundary| crate::brep::shell_records_resolve(self, *boundary))
            {
                return;
            }
            for boundary in &model.boundaries {
                let shell = self.shells.iter().find(|s| s.id == *boundary).or_else(|| {
                    self.oriented_shells
                        .iter()
                        .find(|s| s.id == *boundary)
                        .and_then(|oriented| self.shells.iter().find(|s| s.id == oriented.element))
                });
                if let Some(shell) = shell {
                    for face in &shell.faces {
                        self.accumulate_face_bounds(*face, bounds);
                    }
                }
            }
        }
        if let Some(model) = self.face_based_surface_models.iter().find(|m| m.id == item) {
            if !model
                .face_sets
                .iter()
                .all(|set_id| crate::brep::face_set_records_resolve(self, *set_id))
            {
                return;
            }
            for set_id in &model.face_sets {
                if let Some(set) = self.connected_face_sets.iter().find(|s| s.id == *set_id) {
                    for face in &set.faces {
                        self.accumulate_face_bounds(*face, bounds);
                    }
                }
            }
        }
        if let Some(model) = self
            .edge_based_wireframe_models
            .iter()
            .find(|m| m.id == item)
        {
            for &set_id in &model.boundaries {
                let Some(set) = self.connected_edge_sets.iter().find(|set| set.id == set_id) else {
                    continue;
                };
                for &edge_id in &set.edges {
                    self.accumulate_edge_curve_bounds(edge_id, bounds);
                }
            }
        }
        if let Some(model) = self
            .shell_based_wireframe_models
            .iter()
            .find(|m| m.id == item)
        {
            for &boundary in &model.boundaries {
                if let Some(shell) = self.wire_shells.iter().find(|s| s.id == boundary) {
                    for &loop_id in &shell.loops {
                        if let Some(loop_record) = self.loops.iter().find(|l| l.id == loop_id) {
                            for &edge_id in &loop_record.edges {
                                self.accumulate_edge_curve_bounds(edge_id, bounds);
                            }
                        } else if let Some(vertex_loop) =
                            self.vertex_loops.iter().find(|l| l.id == loop_id)
                        {
                            self.accumulate_vertex_bounds(vertex_loop.vertex, bounds);
                        }
                    }
                } else if let Some(shell) = self.vertex_shells.iter().find(|s| s.id == boundary)
                    && let Some(vertex_loop) =
                        self.vertex_loops.iter().find(|l| l.id == shell.vertex_loop)
                {
                    self.accumulate_vertex_bounds(vertex_loop.vertex, bounds);
                }
            }
        }
        self.accumulate_csg_bounds(item, bounds, &mut BTreeSet::new(), 0);
    }

    fn accumulate_geometric_set_bounds(
        &self,
        set_id: u64,
        stack: &mut BTreeSet<u64>,
        bounds: &mut Option<(Point3<f64>, Point3<f64>)>,
        depth: usize,
    ) {
        if depth > 8 || !stack.insert(set_id) {
            return;
        }
        if let Some(set) = self.geometric_sets.iter().find(|set| set.id == set_id) {
            for &element in &set.elements {
                self.accumulate_loose_element_bounds(element, stack, bounds, depth + 1);
            }
        }
        stack.remove(&set_id);
    }

    fn accumulate_loose_element_bounds(
        &self,
        element: u64,
        stack: &mut BTreeSet<u64>,
        bounds: &mut Option<(Point3<f64>, Point3<f64>)>,
        depth: usize,
    ) {
        if depth > 8 {
            return;
        }
        if self.geometric_sets.iter().any(|set| set.id == element) {
            self.accumulate_geometric_set_bounds(element, stack, bounds, depth);
            return;
        }
        if let Some(polyline) = self
            .polylines
            .iter()
            .find(|polyline| polyline.id == element)
        {
            for &point_id in &polyline.points {
                if let Some(MappedPoint::P3(point)) = self.model.point(point_id) {
                    include(bounds, *point);
                }
            }
            return;
        }
        if let Some(profile) = self
            .curve_bounded_surfaces
            .iter()
            .find(|profile| profile.id == element)
        {
            self.accumulate_surface_bounds(profile.basis_surface, bounds, 8);
            for &boundary in &profile.boundaries {
                let mut segments = Vec::new();
                crate::brep::collect_loose_boundary_segments(self, boundary, &mut segments);
                for (parent, _) in segments {
                    if let Some(curve) = self.model.curve(parent)
                        && crate::brep::loose_curve_geometry(curve).is_some()
                    {
                        self.accumulate_loose_curve_bounds(curve, bounds, 0);
                    }
                }
            }
            return;
        }
        if let Some(composite) = self
            .rectangular_composite_surfaces
            .iter()
            .find(|composite| composite.id == element)
        {
            for row in &composite.segments {
                for &patch_id in row {
                    if let Some(patch) = self
                        .surface_patches
                        .iter()
                        .find(|patch| patch.id == patch_id)
                    {
                        self.accumulate_surface_bounds(patch.parent_surface, bounds, 8);
                    }
                }
            }
            return;
        }
        if self
            .composite_curves
            .iter()
            .any(|curve| curve.id == element)
        {
            let mut segments = Vec::new();
            crate::brep::collect_loose_boundary_segments(self, element, &mut segments);
            for (parent, _) in segments {
                if let Some(curve) = self.model.curve(parent)
                    && crate::brep::loose_curve_geometry(curve).is_some()
                {
                    self.accumulate_loose_curve_bounds(curve, bounds, 0);
                }
            }
            return;
        }
        if let Some(curve) = self.model.curve(element) {
            if crate::brep::loose_curve_geometry(curve).is_some() {
                self.accumulate_loose_curve_bounds(curve, bounds, 0);
            }
            return;
        }
        if let Some(MappedSurface::Spline(spline)) = self.model.surface(element) {
            if let Some(window) = self.model.surface_window(element) {
                self.accumulate_windowed_surface_bounds(element, window, bounds, 0);
            } else {
                for control in spline.controls() {
                    include(bounds, Point3::new(control.x, control.y, control.z));
                }
            }
            return;
        }
        if self.model.surface(element).is_some() {
            // Only a spline or a rectangular window becomes a loose face;
            // an unbounded bare surface has no finite body to bound.
            if let Some(window) = self.model.surface_window(element) {
                self.accumulate_windowed_surface_bounds(element, window, bounds, 0);
            }
            return;
        }
        if let Some(MappedPoint::P3(point)) = self.model.point(element) {
            include(bounds, *point);
        }
    }

    fn accumulate_loose_curve_bounds(
        &self,
        curve: &MappedCurve,
        bounds: &mut Option<(Point3<f64>, Point3<f64>)>,
        depth: usize,
    ) {
        if depth > 8 {
            return;
        }
        match curve {
            MappedCurve::Circle(circle) => {
                let radius = circle.radius().abs();
                let center = circle.center();
                let x = circle.x_dir();
                let y = circle.y_dir();
                let extent = Vector3::new(
                    (x.x * x.x + y.x * y.x).sqrt() * radius,
                    (x.y * x.y + y.y * y.y).sqrt() * radius,
                    (x.z * x.z + y.z * y.z).sqrt() * radius,
                );
                include_box(bounds, center - extent, center + extent);
            }
            MappedCurve::Ellipse(ellipse) => {
                let center = ellipse.center();
                let ax = ellipse.x_dir() * ellipse.major_radius();
                let ay = ellipse.y_dir() * ellipse.minor_radius();
                let extent = Vector3::new(
                    (ax.x * ax.x + ay.x * ay.x).sqrt(),
                    (ax.y * ax.y + ay.y * ay.y).sqrt(),
                    (ax.z * ax.z + ay.z * ay.z).sqrt(),
                );
                include_box(bounds, center - extent, center + extent);
            }
            MappedCurve::Spline(spline) => {
                for control in spline.controls() {
                    include(bounds, Point3::new(control.x, control.y, control.z));
                }
            }
            MappedCurve::Trimmed { basis, u1, u2, .. } => match basis.as_ref() {
                MappedCurve::Line(line, _) => {
                    include(bounds, line.point(*u1));
                    include(bounds, line.point(*u2));
                }
                MappedCurve::Parabola(parabola) => {
                    let mid = 0.5 * (u1 + u2);
                    for t in [*u1, mid, *u2] {
                        include(bounds, parabola.point(t));
                    }
                    if (u1.min(*u2)..=u1.max(*u2)).contains(&0.0) {
                        include(bounds, parabola.vertex());
                    }
                }
                MappedCurve::Hyperbola(hyperbola) => {
                    let mid = 0.5 * (u1 + u2);
                    for t in [*u1, mid, *u2] {
                        include(bounds, hyperbola.point(t));
                    }
                    if (u1.min(*u2)..=u1.max(*u2)).contains(&0.0) {
                        include(bounds, hyperbola.point(0.0));
                    }
                }
                _ => self.accumulate_loose_curve_bounds(basis, bounds, depth + 1),
            },
            MappedCurve::Offset {
                basis, distance, ..
            } => {
                let mut local = None;
                self.accumulate_loose_curve_bounds(basis, &mut local, depth + 1);
                if let Some((min, max)) = local {
                    let grow = distance.abs();
                    include_box(
                        bounds,
                        min - Vector3::repeat(grow),
                        max + Vector3::repeat(grow),
                    );
                }
            }
            MappedCurve::Line(_, _) | MappedCurve::Parabola(_) | MappedCurve::Hyperbola(_) => {}
        }
    }

    fn accumulate_edge_curve_bounds(
        &self,
        edge_id: u64,
        bounds: &mut Option<(Point3<f64>, Point3<f64>)>,
    ) {
        let record_id = if self.edge_curves.iter().any(|edge| edge.id == edge_id) {
            edge_id
        } else if let Some(oriented) = self
            .oriented_edges
            .iter()
            .find(|oriented| oriented.id == edge_id)
        {
            oriented.element
        } else {
            return;
        };
        let Some(edge) = self.edge_curves.iter().find(|edge| edge.id == record_id) else {
            return;
        };
        if let Some(curve) = self.model.curve(edge.curve) {
            for point in mapped_curve_samples(curve) {
                include(bounds, point);
            }
        } else if let Some(polyline) = self.polylines.iter().find(|p| p.id == edge.curve) {
            for &point_id in &polyline.points {
                if let Some(MappedPoint::P3(point)) = self.model.point(point_id) {
                    include(bounds, *point);
                }
            }
        }
        for vertex_id in [edge.start, edge.end] {
            self.accumulate_vertex_bounds(vertex_id, bounds);
        }
    }

    fn accumulate_vertex_bounds(
        &self,
        vertex_id: u64,
        bounds: &mut Option<(Point3<f64>, Point3<f64>)>,
    ) {
        let Some(vertex) = self
            .vertex_points
            .iter()
            .find(|vertex| vertex.id == vertex_id)
        else {
            return;
        };
        if let Some(MappedPoint::P3(point)) = self.model.point(vertex.point) {
            include(bounds, *point);
        }
    }

    fn accumulate_csg_bounds(
        &self,
        item: u64,
        bounds: &mut Option<(Point3<f64>, Point3<f64>)>,
        stack: &mut BTreeSet<u64>,
        depth: usize,
    ) {
        if depth > 64 || !stack.insert(item) {
            return;
        }
        if let Some(primitive) = self
            .csg_primitives
            .iter()
            .find(|primitive| primitive.id == item)
        {
            self.accumulate_csg_primitive_bounds(primitive, bounds);
        } else if let Some(result) = self.boolean_results.iter().find(|result| result.id == item) {
            match result.operator {
                BooleanOperator::Union => {
                    self.accumulate_csg_bounds(result.first_operand, bounds, stack, depth + 1);
                    self.accumulate_csg_bounds(result.second_operand, bounds, stack, depth + 1);
                }
                BooleanOperator::Difference => {
                    self.accumulate_csg_bounds(result.first_operand, bounds, stack, depth + 1);
                }
                BooleanOperator::Intersection => {
                    let mut first = None;
                    let mut second = None;
                    self.accumulate_csg_bounds(result.first_operand, &mut first, stack, depth + 1);
                    self.accumulate_csg_bounds(
                        result.second_operand,
                        &mut second,
                        stack,
                        depth + 1,
                    );
                    if let (Some((amin, amax)), Some((bmin, bmax))) = (first, second) {
                        let min = amin.sup(&bmin);
                        let max = amax.inf(&bmax);
                        if min.x <= max.x && min.y <= max.y && min.z <= max.z {
                            include(bounds, min);
                            include(bounds, max);
                        }
                    }
                }
            }
        }
        stack.remove(&item);
    }

    fn accumulate_csg_primitive_bounds(
        &self,
        primitive: &CsgPrimitiveRecord,
        bounds: &mut Option<(Point3<f64>, Point3<f64>)>,
    ) {
        let axis1 = |position: u64| {
            let frame = self.model.axis1(position)?;
            let direction = frame.dir;
            if !direction.iter().all(|value| value.is_finite()) || direction.norm() < 0.5 {
                return None;
            }
            Some((frame.origin, direction.normalize()))
        };
        match (&primitive.placement, &primitive.shape) {
            (
                CsgPrimitivePlacement::Axis1(position),
                CsgPrimitiveShape::RightCircularCylinder {
                    height_mm,
                    radius_mm,
                },
            ) => {
                let Some((origin, direction)) = axis1(*position) else {
                    return;
                };
                if !height_mm.is_finite()
                    || *height_mm < 0.0
                    || !radius_mm.is_finite()
                    || *radius_mm < 0.0
                {
                    return;
                }
                include_disk_bounds(bounds, origin, *radius_mm, &direction);
                include_disk_bounds(
                    bounds,
                    origin + direction * *height_mm,
                    *radius_mm,
                    &direction,
                );
            }
            (
                CsgPrimitivePlacement::Axis1(position),
                CsgPrimitiveShape::RightCircularCone {
                    height_mm,
                    radius_mm,
                    semi_angle_rad,
                },
            ) => {
                let Some((origin, direction)) = axis1(*position) else {
                    return;
                };
                if !semi_angle_rad.is_finite()
                    || *semi_angle_rad <= 0.0
                    || *semi_angle_rad >= std::f64::consts::FRAC_PI_2
                    || *radius_mm < 0.0
                    || *height_mm <= 0.0
                {
                    return;
                }
                let base_radius = radius_mm + height_mm * semi_angle_rad.tan();
                if !base_radius.is_finite() || base_radius < 0.0 {
                    return;
                }
                include_disk_bounds(bounds, origin, *radius_mm, &direction);
                include_disk_bounds(
                    bounds,
                    origin - direction * *height_mm,
                    base_radius,
                    &direction,
                );
            }
            (
                CsgPrimitivePlacement::Axis1(position),
                CsgPrimitiveShape::Torus {
                    major_radius_mm,
                    minor_radius_mm,
                },
            ) => {
                let Some((origin, direction)) = axis1(*position) else {
                    return;
                };
                if !major_radius_mm.is_finite()
                    || *major_radius_mm <= 0.0
                    || !minor_radius_mm.is_finite()
                    || *minor_radius_mm <= 0.0
                {
                    return;
                }
                let direction_values = [direction.x, direction.y, direction.z];
                let center_values = [origin.x, origin.y, origin.z];
                let mut min = [f64::INFINITY; 3];
                let mut max = [f64::NEG_INFINITY; 3];
                for axis in 0..3 {
                    let component = direction_values[axis];
                    let extent = major_radius_mm * (1.0 - component * component).max(0.0).sqrt()
                        + minor_radius_mm;
                    min[axis] = center_values[axis] - extent;
                    max[axis] = center_values[axis] + extent;
                }
                if min.iter().all(|value| value.is_finite())
                    && max.iter().all(|value| value.is_finite())
                {
                    include(bounds, Point3::new(min[0], min[1], min[2]));
                    include(bounds, Point3::new(max[0], max[1], max[2]));
                }
            }
            (CsgPrimitivePlacement::Point(center), CsgPrimitiveShape::Sphere { radius_mm }) => {
                let Some(MappedPoint::P3(center)) = self.model.point(*center) else {
                    return;
                };
                if !radius_mm.is_finite() || *radius_mm <= 0.0 {
                    return;
                }
                include(
                    bounds,
                    Point3::new(
                        center.x - radius_mm,
                        center.y - radius_mm,
                        center.z - radius_mm,
                    ),
                );
                include(
                    bounds,
                    Point3::new(
                        center.x + radius_mm,
                        center.y + radius_mm,
                        center.z + radius_mm,
                    ),
                );
            }
            (
                CsgPrimitivePlacement::Axis2(position),
                CsgPrimitiveShape::Block { x_mm, y_mm, z_mm },
            ) => {
                let Some(frame) = self.model.frame(*position) else {
                    return;
                };
                if !(x_mm.is_finite()
                    && y_mm.is_finite()
                    && z_mm.is_finite()
                    && *x_mm > 0.0
                    && *y_mm > 0.0
                    && *z_mm > 0.0)
                {
                    return;
                }
                for px in [0.0, *x_mm] {
                    for py in [0.0, *y_mm] {
                        for pz in [0.0, *z_mm] {
                            include(
                                bounds,
                                frame.origin + frame.x * px + frame.y * py + frame.z * pz,
                            );
                        }
                    }
                }
            }
            (
                CsgPrimitivePlacement::Axis2(position),
                CsgPrimitiveShape::RightAngularWedge {
                    x_mm,
                    y_mm,
                    z_mm,
                    ltx_mm,
                },
            ) => {
                let Some(frame) = self.model.frame(*position) else {
                    return;
                };
                if !(x_mm.is_finite()
                    && y_mm.is_finite()
                    && z_mm.is_finite()
                    && ltx_mm.is_finite()
                    && *x_mm > 0.0
                    && *y_mm > 0.0
                    && *z_mm > 0.0
                    && *ltx_mm >= 0.0
                    && *ltx_mm < *x_mm)
                {
                    return;
                }
                for (px, py, pz) in [
                    (0.0, 0.0, 0.0),
                    (0.0, 0.0, *z_mm),
                    (*ltx_mm, *y_mm, 0.0),
                    (*ltx_mm, *y_mm, *z_mm),
                    (*x_mm, 0.0, 0.0),
                    (*x_mm, 0.0, *z_mm),
                ] {
                    include(
                        bounds,
                        frame.origin + frame.x * px + frame.y * py + frame.z * pz,
                    );
                }
            }
            (
                CsgPrimitivePlacement::Axis2(position),
                CsgPrimitiveShape::RectangularPyramid {
                    x_mm,
                    y_mm,
                    height_mm,
                },
            ) => {
                let Some(frame) = self.model.frame(*position) else {
                    return;
                };
                if !(x_mm.is_finite()
                    && y_mm.is_finite()
                    && height_mm.is_finite()
                    && *x_mm > 0.0
                    && *y_mm > 0.0
                    && *height_mm > 0.0)
                {
                    return;
                }
                for (px, py, pz) in [
                    (0.0, 0.0, 0.0),
                    (*x_mm, 0.0, 0.0),
                    (*x_mm, *y_mm, 0.0),
                    (0.0, *y_mm, 0.0),
                    (0.5 * *x_mm, 0.5 * *y_mm, *height_mm),
                ] {
                    include(
                        bounds,
                        frame.origin + frame.x * px + frame.y * py + frame.z * pz,
                    );
                }
            }
            (
                CsgPrimitivePlacement::Axis2(position),
                CsgPrimitiveShape::Ellipsoid {
                    semi_axis_1_mm,
                    semi_axis_2_mm,
                    semi_axis_3_mm,
                },
            ) => {
                let Some(frame) = self.model.frame(*position) else {
                    return;
                };
                if !(semi_axis_1_mm.is_finite()
                    && semi_axis_2_mm.is_finite()
                    && semi_axis_3_mm.is_finite()
                    && *semi_axis_1_mm > 0.0
                    && *semi_axis_2_mm > 0.0
                    && *semi_axis_3_mm > 0.0)
                {
                    return;
                }
                let dx = frame.x * *semi_axis_1_mm;
                let dy = frame.y * *semi_axis_2_mm;
                let dz = frame.z * *semi_axis_3_mm;
                let half = Vector3::new(
                    (dx.x * dx.x + dy.x * dy.x + dz.x * dz.x).sqrt(),
                    (dx.y * dx.y + dy.y * dy.y + dz.y * dz.y).sqrt(),
                    (dx.z * dx.z + dy.z * dy.z + dz.z * dz.z).sqrt(),
                );
                include(bounds, frame.origin - half);
                include(bounds, frame.origin + half);
            }
            (
                CsgPrimitivePlacement::Axis2(position),
                CsgPrimitiveShape::EccentricCone {
                    semi_axis_1_mm,
                    semi_axis_2_mm,
                    height_mm,
                    x_offset_mm,
                    y_offset_mm,
                    ratio,
                },
            ) => {
                let Some(frame) = self.model.frame(*position) else {
                    return;
                };
                if !(semi_axis_1_mm.is_finite()
                    && semi_axis_2_mm.is_finite()
                    && height_mm.is_finite()
                    && x_offset_mm.is_finite()
                    && y_offset_mm.is_finite()
                    && ratio.is_finite()
                    && *semi_axis_1_mm > 0.0
                    && *semi_axis_2_mm > 0.0
                    && *height_mm > 0.0
                    && *ratio >= 0.0)
                {
                    return;
                }
                let dx = frame.x * *semi_axis_1_mm;
                let dy = frame.y * *semi_axis_2_mm;
                let base_half = Vector3::new(
                    (dx.x * dx.x + dy.x * dy.x).sqrt(),
                    (dx.y * dx.y + dy.y * dy.y).sqrt(),
                    (dx.z * dx.z + dy.z * dy.z).sqrt(),
                );
                let top_center = frame.origin
                    + frame.x * *x_offset_mm
                    + frame.y * *y_offset_mm
                    + frame.z * *height_mm;
                let top_half = base_half * *ratio;
                include(bounds, frame.origin - base_half);
                include(bounds, frame.origin + base_half);
                include(bounds, top_center - top_half);
                include(bounds, top_center + top_half);
            }
            (
                CsgPrimitivePlacement::World,
                CsgPrimitiveShape::Tetrahedron { points_mm }
                | CsgPrimitiveShape::ConvexHexahedron { points_mm },
            ) => {
                for point in points_mm {
                    include(bounds, *point);
                }
            }
            (
                CsgPrimitivePlacement::Surface(_),
                CsgPrimitiveShape::HalfSpace {
                    enclosure: Some(enclosure),
                    ..
                },
            ) => {
                let Some(MappedPoint::P3(corner)) = self.model.point(enclosure.corner) else {
                    return;
                };
                if !(enclosure.x_mm.is_finite()
                    && enclosure.y_mm.is_finite()
                    && enclosure.z_mm.is_finite()
                    && enclosure.x_mm > 0.0
                    && enclosure.y_mm > 0.0
                    && enclosure.z_mm > 0.0)
                {
                    return;
                }
                include(
                    bounds,
                    Point3::new(
                        corner.x + enclosure.x_mm,
                        corner.y + enclosure.y_mm,
                        corner.z + enclosure.z_mm,
                    ),
                );
                include(bounds, *corner);
            }
            _ => {}
        }
    }

    fn accumulate_tessellated_face_bounds(
        &self,
        face_id: u64,
        bounds: &mut Option<(Point3<f64>, Point3<f64>)>,
    ) {
        let Some(face) = self.tessellated_faces.iter().find(|f| f.id == face_id) else {
            return;
        };
        let Some(coords) = self
            .coordinates_lists
            .iter()
            .find(|c| c.id == face.coordinates)
        else {
            return;
        };
        for triangle in &face.triangles {
            for &index in triangle {
                if let Some(&point) = coords.points.get(index as usize) {
                    include(bounds, point);
                }
            }
        }
    }

    fn accumulate_swept_disk_bounds(
        &self,
        record: &crate::geom::SweptDiskSolidRecord,
        bounds: &mut Option<(Point3<f64>, Point3<f64>)>,
    ) {
        let Some(mapped) = self.model.curve(record.directrix) else {
            return;
        };
        let Some(curve) = crate::brep::mapped_curve_to_curve3(mapped) else {
            return;
        };
        let radii: Vec<f64> = std::iter::once(record.radius_mm)
            .chain(record.inner_radius_mm)
            .collect();
        let mut local = Vec::new();
        for radius in radii {
            local.extend_from_slice(&[
                (radius, 0.0),
                (-radius, 0.0),
                (0.0, radius),
                (0.0, -radius),
            ]);
        }
        match &curve {
            Curve3::Line(line) => {
                let Some(tangent) = line.derivative().try_normalize(1e-12) else {
                    return;
                };
                let (Ok(start), Ok(end)) = (
                    curve.point(record.start_param),
                    curve.point(record.end_param),
                ) else {
                    return;
                };
                let seed =
                    if tangent.x.abs() <= tangent.y.abs() && tangent.x.abs() <= tangent.z.abs() {
                        Vector3::x()
                    } else if tangent.y.abs() <= tangent.z.abs() {
                        Vector3::y()
                    } else {
                        Vector3::z()
                    };
                let Some(normal) = (seed - tangent * seed.dot(&tangent)).try_normalize(1e-12)
                else {
                    return;
                };
                let Some(y_axis) = tangent.cross(&normal).try_normalize(1e-12) else {
                    return;
                };
                let sweep = end - start;
                for &(a, b) in &local {
                    let point = start + normal * a + y_axis * b;
                    include(bounds, point);
                    include(bounds, point + sweep);
                }
            }
            Curve3::Circle(circle) => {
                let normal = circle.normal();
                let Ok(raw_tangent) = curve.derivative(record.start_param) else {
                    return;
                };
                let Some(tangent) = raw_tangent.try_normalize(1e-12) else {
                    return;
                };
                let Ok(start) = curve.point(record.start_param) else {
                    return;
                };
                let Some(y_axis) = tangent.cross(&normal).try_normalize(1e-12) else {
                    return;
                };
                let world: Vec<Point3<f64>> = local
                    .iter()
                    .map(|&(a, b)| start + normal * a + y_axis * b)
                    .collect();
                let delta = record.end_param - record.start_param;
                include_revolved_points(&world, circle.center(), normal, delta, bounds);
            }
            _ => {}
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn accumulate_surface_curve_swept_bounds(
        &self,
        profile_points: &[Point3<f64>],
        profile_surface: u64,
        directrix: u64,
        start_param: f64,
        end_param: f64,
        reference_surface: u64,
        bounds: &mut Option<(Point3<f64>, Point3<f64>)>,
    ) {
        let Some(MappedSurface::Plane(profile_plane)) = self.model.surface(profile_surface) else {
            return;
        };
        let Some(MappedSurface::Plane(reference_plane)) = self.model.surface(reference_surface)
        else {
            return;
        };
        let Some(mapped) = self.model.curve(directrix) else {
            return;
        };
        let Some(curve) = crate::brep::mapped_curve_to_curve3(mapped) else {
            return;
        };
        let normal = reference_plane.normal();
        let local: Vec<(f64, f64)> = profile_points
            .iter()
            .map(|point| {
                let offset = point - profile_plane.origin();
                (
                    offset.dot(&profile_plane.u_dir()),
                    offset.dot(&profile_plane.v_dir()),
                )
            })
            .collect();
        match &curve {
            Curve3::Line(_) => {
                let Ok(start) = curve.point(start_param) else {
                    return;
                };
                let Ok(end) = curve.point(end_param) else {
                    return;
                };
                let Ok(tangent) = curve.derivative(start_param) else {
                    return;
                };
                let Some(tangent) = tangent.try_normalize(1e-12) else {
                    return;
                };
                let Some(y_axis) = tangent.cross(&normal).try_normalize(1e-12) else {
                    return;
                };
                let sweep = end - start;
                for &(a, b) in &local {
                    let point = start + normal * a + y_axis * b;
                    include(bounds, point);
                    include(bounds, point + sweep);
                }
            }
            Curve3::Circle(circle) => {
                let Ok(start) = curve.point(start_param) else {
                    return;
                };
                let Ok(tangent) = curve.derivative(start_param) else {
                    return;
                };
                let Some(tangent) = tangent.try_normalize(1e-12) else {
                    return;
                };
                let Some(y_axis) = tangent.cross(&normal).try_normalize(1e-12) else {
                    return;
                };
                let world: Vec<Point3<f64>> = local
                    .iter()
                    .map(|&(a, b)| start + normal * a + y_axis * b)
                    .collect();
                let sign = if circle.normal().dot(&normal) >= 0.0 {
                    1.0
                } else {
                    -1.0
                };
                let angle = (end_param - start_param) * sign;
                include_revolved_points(&world, circle.center(), normal, angle, bounds);
            }
            _ => {}
        }
    }

    fn collect_face_boundary_points(&self, face: u64, points: &mut Vec<Point3<f64>>) {
        let Some(record) = self.faces.iter().find(|f| f.id == face) else {
            return;
        };
        for bound in &record.bounds {
            let Some(bound_record) = self.bounds.iter().find(|b| b.id == *bound) else {
                continue;
            };
            let Some(loop_record) = self.loops.iter().find(|l| l.id == bound_record.bound) else {
                continue;
            };
            for edge in &loop_record.edges {
                let Some(oriented) = self.oriented_edges.iter().find(|o| o.id == *edge) else {
                    continue;
                };
                let Some(edge_record) = self.edge_curves.iter().find(|e| e.id == oriented.element)
                else {
                    continue;
                };
                for vertex in [edge_record.start, edge_record.end] {
                    if let Some(vertex_record) = self.vertex_points.iter().find(|v| v.id == vertex)
                        && let Some(MappedPoint::P3(point)) = self.model.point(vertex_record.point)
                    {
                        points.push(*point);
                    }
                }
                if let Some(curve) = self.model.curve(edge_record.curve) {
                    push_mapped_curve_points(curve, points);
                }
            }
        }
    }

    fn collect_area_boundary_points(&self, profile_id: u64, points: &mut Vec<Point3<f64>>) {
        let Some(profile) = self
            .curve_bounded_surfaces
            .iter()
            .find(|profile| profile.id == profile_id)
        else {
            return;
        };
        for &boundary in &profile.boundaries {
            let mut segments = Vec::new();
            crate::brep::collect_loose_boundary_segments(self, boundary, &mut segments);
            for (parent, _) in segments {
                if let Some(curve) = self.model.curve(parent) {
                    push_mapped_curve_points(curve, points);
                }
            }
        }
    }

    fn accumulate_face_bounds(&self, face: u64, bounds: &mut Option<(Point3<f64>, Point3<f64>)>) {
        let Some(record) = self.faces.iter().find(|f| f.id == face) else {
            return;
        };
        self.accumulate_surface_bounds(record.surface, bounds, 8);
        for bound in &record.bounds {
            let Some(bound_record) = self.bounds.iter().find(|b| b.id == *bound) else {
                continue;
            };
            let Some(loop_record) = self.loops.iter().find(|l| l.id == bound_record.bound) else {
                continue;
            };
            for edge in &loop_record.edges {
                let Some(oriented) = self.oriented_edges.iter().find(|o| o.id == *edge) else {
                    continue;
                };
                let Some(edge_record) = self.edge_curves.iter().find(|e| e.id == oriented.element)
                else {
                    continue;
                };
                for vertex in [edge_record.start, edge_record.end] {
                    if let Some(vertex_record) = self.vertex_points.iter().find(|v| v.id == vertex)
                    {
                        if let Some(MappedPoint::P3(p)) = self.model.point(vertex_record.point) {
                            include(bounds, *p);
                        }
                    }
                }
                if let Some(MappedCurve::Line(l, _)) = self.model.curve(edge_record.curve) {
                    include(bounds, l.point(0.0));
                }
            }
        }
    }

    /// Bounds of a rectangular window on a loose surface. The kernel surface
    /// is sampled on a 9x9 parameter grid, which covers the window corners
    /// and the interior extrema of the analytic carriers; offset carriers
    /// are evaluated through their kernel point, so no separate growth is
    /// needed.
    fn accumulate_windowed_surface_bounds(
        &self,
        surface_id: u64,
        window: (f64, f64, f64, f64),
        bounds: &mut Option<(Point3<f64>, Point3<f64>)>,
        depth: usize,
    ) {
        if depth > 8 {
            return;
        }
        let (a, b, c, d) = window;
        if ![a, b, c, d].iter().all(|value| value.is_finite()) {
            return;
        }
        let (u_lo, u_hi) = if a <= b { (a, b) } else { (b, a) };
        let (v_lo, v_hi) = if c <= d { (c, d) } else { (d, c) };
        if u_hi <= u_lo || v_hi <= v_lo {
            return;
        }
        let Ok(surface) = crate::brep::kernel_surface(self, surface_id, &mut Vec::new()) else {
            return;
        };
        const SAMPLES: usize = 8;
        for i in 0..=SAMPLES {
            let u = u_lo + (u_hi - u_lo) * (i as f64) / (SAMPLES as f64);
            for j in 0..=SAMPLES {
                let v = v_lo + (v_hi - v_lo) * (j as f64) / (SAMPLES as f64);
                if let Ok(point) = surface.point(u, v) {
                    include(bounds, point);
                }
            }
        }
    }

    /// Conservative samples of one surface entity, recursing through offset
    /// carriers: an offset moves every sample by at most `|distance|`
    /// along a unit normal, so the basis's box grows by that much.
    fn accumulate_surface_bounds(
        &self,
        surface_id: u64,
        bounds: &mut Option<(Point3<f64>, Point3<f64>)>,
        depth: usize,
    ) {
        let Some(surface) = self.model.surface(surface_id) else {
            return;
        };
        match surface {
            MappedSurface::Plane(p) => include(bounds, p.point(0.0, 0.0)),
            MappedSurface::Cylinder(c) => {
                include(bounds, c.point(0.0, 0.0));
                include(bounds, c.point(std::f64::consts::PI, 0.0));
            }
            MappedSurface::Cone(c) => {
                include(bounds, c.point(0.0, 0.0));
                include(bounds, c.point(std::f64::consts::PI, 0.0));
            }
            MappedSurface::Sphere(s) => {
                include(bounds, s.point(0.0, 0.0));
                include(bounds, s.point(0.0, std::f64::consts::FRAC_PI_2));
            }
            MappedSurface::Torus(t) => {
                include(bounds, t.point(0.0, 0.0));
                include(bounds, t.point(std::f64::consts::PI, 0.0));
            }
            MappedSurface::Spline(s) => {
                for control in s.controls() {
                    include(bounds, Point3::new(control.x, control.y, control.z));
                }
            }
            MappedSurface::Revolution { basis, axis } => {
                include(bounds, axis.origin);
                if let Some(curve) = self.model.curve(*basis) {
                    for p in mapped_curve_samples(curve) {
                        for angle in [0.0, std::f64::consts::FRAC_PI_2] {
                            include(bounds, rotate_about_axis(p, axis.origin, axis.dir, angle));
                        }
                    }
                }
            }
            MappedSurface::Extrusion {
                basis, direction, ..
            } => {
                if let Some(curve) = self.model.curve(*basis) {
                    for p in mapped_curve_samples(curve) {
                        include(bounds, p);
                        include(bounds, p + *direction);
                    }
                }
            }
            MappedSurface::Offset { basis, distance } if depth > 0 => {
                let grow = distance.abs();
                if let Some((min, max)) = *bounds {
                    *bounds = Some((min - Vector3::repeat(grow), max + Vector3::repeat(grow)));
                }
                self.accumulate_surface_bounds(*basis, bounds, depth - 1);
            }
            MappedSurface::Offset { .. } => {}
        }
    }
}

/// Extracts assembly facts from the buffered instances into `file`. Called
/// once from [`crate::geom::GeometryMapper::finalize`] so the walkers see
/// the complete record set.
#[derive(Debug)]
pub(crate) struct AssemblyFacts {
    schema: &'static crate::schema::Schema,
    product_info: BTreeMap<u64, ProductRecord>,
    formation_product: BTreeMap<u64, u64>,
    definition_formation: BTreeMap<u64, u64>,
    product_definition_formations: BTreeSet<u64>,
    product_definitions: BTreeSet<u64>,
    pds_definition: BTreeMap<u64, u64>,
    sdr_pairs: Vec<(u64, u64)>,
    shape_sdr_pairs: Vec<(u64, u64)>,
    transformation_items: BTreeMap<u64, (u64, u64)>,
    relationship_operators: BTreeMap<u64, (u64, u64, u64)>,
    cdsr_relationship: BTreeMap<u64, u64>,
    cdsr_pds: BTreeMap<u64, u64>,
    occurrences: Vec<OccurrenceRecord>,
    component_usages: Vec<ComponentUsageRecord>,
    component_usage_substitutes: Vec<ComponentUsageSubstituteRecord>,
    rep_links: Vec<(u64, u64, u64)>,
    style_context_needed: bool,
}

impl Default for AssemblyFacts {
    // The relationship classes named access touches keep their attribute
    // layouts across schema editions, so the default schema serves the
    // streaming path; the non-streaming path overrides it with the file's
    // own schema in `extract_assembly`.
    fn default() -> Self {
        Self {
            schema: crate::schema::ap214(),
            product_info: BTreeMap::new(),
            formation_product: BTreeMap::new(),
            definition_formation: BTreeMap::new(),
            product_definition_formations: BTreeSet::new(),
            product_definitions: BTreeSet::new(),
            pds_definition: BTreeMap::new(),
            sdr_pairs: Vec::new(),
            shape_sdr_pairs: Vec::new(),
            transformation_items: BTreeMap::new(),
            relationship_operators: BTreeMap::new(),
            cdsr_relationship: BTreeMap::new(),
            cdsr_pds: BTreeMap::new(),
            occurrences: Vec::new(),
            component_usages: Vec::new(),
            component_usage_substitutes: Vec::new(),
            rep_links: Vec::new(),
            style_context_needed: false,
        }
    }
}

fn text_at(params: &[Param], at: usize) -> String {
    match params.get(at) {
        Some(Param::Str(value)) => value.to_string(),
        _ => String::new(),
    }
}

/// The first non-empty value, or an empty string when every value is empty.
fn first_non_empty(values: impl IntoIterator<Item = String>) -> String {
    values
        .into_iter()
        .find(|value| !value.is_empty())
        .unwrap_or_default()
}

impl AssemblyFacts {
    pub(crate) fn frame_pair_ids(&self) -> impl Iterator<Item = (u64, u64)> + '_ {
        self.transformation_items.values().copied()
    }

    /// Parses one entity into the compact assembly facts, returning whether
    /// the entity was consumed (so streaming passes do not retain it).
    pub(crate) fn ingest(&mut self, entity: &Entity) -> bool {
        let params = &entity.params;
        let keyword = entity.keyword;
        let simple = !keyword.contains('&');
        if keyword.contains("styled_item") || keyword.contains("context_dependent_invisibility") {
            self.style_context_needed = true;
        }
        if simple && entity.keyword == "product" {
            let identifier = text_at(params, 0);
            let name = first_non_empty([text_at(params, 1), identifier.clone()]);
            self.product_info.insert(
                entity.id,
                ProductRecord {
                    id: entity.id,
                    definition: 0,
                    identifier,
                    name,
                    description: text_at(params, 2),
                    shape_rep: None,
                },
            );
            return true;
        }
        if simple
            && (entity.keyword == "product_definition_formation"
                || entity.keyword == "product_definition_formation_with_specified_source")
        {
            self.product_definition_formations.insert(entity.id);
            if let Ok(product) = ref_id(params.get(2)) {
                self.formation_product.insert(entity.id, product);
            }
            return true;
        }
        if simple
            && (entity.keyword == "product_definition"
                || entity.keyword == "product_definition_with_associated_documents")
        {
            self.product_definitions.insert(entity.id);
            if let Ok(formation) = ref_id(params.get(2)) {
                self.definition_formation.insert(entity.id, formation);
            }
            return true;
        }
        if simple && entity.keyword == "product_definition_shape" {
            if let Ok(definition) = ref_id(params.get(2)) {
                self.pds_definition.insert(entity.id, definition);
            }
            return true;
        }
        if simple
            && (entity.keyword == "shape_definition_representation"
                || entity.keyword == "property_definition_representation")
        {
            if let (Ok(pds), Ok(rep)) = (ref_id(params.first()), ref_id(params.get(1))) {
                self.sdr_pairs.push((pds, rep));
                if entity.keyword == "shape_definition_representation" {
                    self.shape_sdr_pairs.push((pds, rep));
                }
            }
            return true;
        }
        if simple
            && (entity.keyword == "shape_representation_relationship"
                || entity.keyword == "representation_relationship")
        {
            // Named access: rep_1/rep_2 resolve through the schema so an
            // edition adding or reordering attributes cannot shift them.
            let named =
                |name| crate::schema::named_param(self.schema, entity.keyword, params, name);
            if let (Ok(rep1), Ok(rep2)) = (ref_id(named("rep_1")), ref_id(named("rep_2"))) {
                self.rep_links.push((entity.id, rep1, rep2));
            }
            return true;
        }
        if simple
            && (entity.keyword == "representation_relationship_with_transformation"
                || entity.keyword == "shape_representation_relationship_with_transformation")
        {
            // AP203 writers emit the leaf spelling; its serialization
            // matches the with-transformation layout (the leaf adds no
            // attributes), and the tables carry only the latter.
            let layout = match entity.keyword {
                "shape_representation_relationship_with_transformation" => {
                    "representation_relationship_with_transformation"
                }
                other => other,
            };
            let named = |name| crate::schema::named_param(self.schema, layout, params, name);
            if let (Ok(rep1), Ok(rep2), Ok(operator)) = (
                ref_id(named("rep_1")),
                ref_id(named("rep_2")),
                ref_id(named("transformation_operator")),
            ) {
                self.relationship_operators
                    .insert(entity.id, (rep1, rep2, operator));
            }
            return true;
        }
        if simple && entity.keyword == "next_assembly_usage_occurrence" {
            let name =
                first_non_empty([text_at(params, 2), text_at(params, 1), text_at(params, 0)]);
            self.occurrences.push(OccurrenceRecord {
                id: entity.id,
                name,
                parent_definition: ref_id(params.get(3)).unwrap_or(0),
                child_definition: ref_id(params.get(4)).unwrap_or(0),
                placement: None,
            });
            return true;
        }
        if simple
            && (entity.keyword == "assembly_component_usage"
                || entity.keyword == "quantified_assembly_component_usage"
                || entity.keyword == "specified_higher_usage_occurrence")
        {
            let text = |index: usize| {
                params.get(index).and_then(|param| match param {
                    Param::Str(value) if !value.is_empty() => Some(value.to_string()),
                    _ => None,
                })
            };
            let quantity_param = if entity.keyword == "quantified_assembly_component_usage" {
                params.get(6)
            } else {
                None
            };
            let (quantity, quantity_kind) = match quantity_param {
                Some(Param::Reference(id)) => (Some(*id), None),
                Some(Param::Int(value)) => (None, Some(format!("INTEGER={value}"))),
                Some(Param::Real(value)) => (None, Some(format!("REAL={value}"))),
                Some(Param::Enumeration(token)) => (None, Some(token.to_ascii_uppercase())),
                Some(Param::Typed(name, inner)) => {
                    let inner = match inner.as_ref() {
                        Param::Reference(id) => format!("#{id}"),
                        Param::Int(value) => value.to_string(),
                        Param::Real(value) => value.to_string(),
                        Param::Str(value) => format!("'{value}'"),
                        Param::Enumeration(token) => format!(".{}.", token.to_ascii_uppercase()),
                        _ => "$".to_string(),
                    };
                    (
                        None,
                        Some(format!("{}({inner})", name.to_ascii_uppercase())),
                    )
                }
                _ => (None, None),
            };
            let (upper_usage, next_usage) = if entity.keyword == "specified_higher_usage_occurrence"
            {
                (ref_id(params.get(6)).ok(), ref_id(params.get(7)).ok())
            } else {
                (None, None)
            };
            self.component_usages.push(ComponentUsageRecord {
                entity_id: entity.id,
                keyword: entity.keyword.to_string(),
                identifier: text(0),
                name: text(1),
                description: text(2),
                relating_definition: ref_id(params.get(3)).ok(),
                related_definition: ref_id(params.get(4)).ok(),
                reference_designator: text(5),
                quantity,
                quantity_kind,
                upper_usage,
                next_usage,
            });
            return true;
        }
        if simple && entity.keyword == "assembly_component_usage_substitute" {
            let text = |index: usize| {
                params.get(index).and_then(|param| match param {
                    Param::Str(value) if !value.is_empty() => Some(value.to_string()),
                    _ => None,
                })
            };
            self.component_usage_substitutes
                .push(ComponentUsageSubstituteRecord {
                    entity_id: entity.id,
                    name: text(0),
                    definition: text(1),
                    base: ref_id(params.get(2)).ok(),
                    substitute: ref_id(params.get(3)).ok(),
                });
            return true;
        }
        if simple && entity.keyword == "item_defined_transformation" {
            if let (Ok(item1), Ok(item2)) = (ref_id(params.get(2)), ref_id(params.get(3))) {
                self.transformation_items.insert(entity.id, (item1, item2));
            }
            return true;
        }
        if !simple
            && crate::access::keyword_has_group(keyword, "representation_relationship")
            && (crate::access::keyword_has_group(
                keyword,
                "representation_relationship_with_transformation",
            ) || crate::access::keyword_has_group(
                keyword,
                "shape_representation_relationship_with_transformation",
            ))
        {
            // Complex groups concatenate their own parameters, so named
            // access walks the groups instead of trusting fixed offsets.
            let named =
                |name| crate::schema::named_param(self.schema, entity.keyword, params, name);
            if let (Ok(rep1), Ok(rep2), Ok(operator)) = (
                ref_id(named("rep_1")),
                ref_id(named("rep_2")),
                ref_id(named("transformation_operator")),
            ) {
                self.relationship_operators
                    .insert(entity.id, (rep1, rep2, operator));
            }
            return true;
        }
        if simple && entity.keyword == "context_dependent_shape_representation" {
            if let (Ok(relationship), Ok(pds)) = (ref_id(params.first()), ref_id(params.get(1))) {
                self.cdsr_relationship.insert(entity.id, relationship);
                self.cdsr_pds.insert(entity.id, pds);
            }
            return true;
        }
        false
    }

    pub(crate) fn finalize(
        mut self,
        instances: &impl EntityLookup,
        file: &mut MappedFile,
    ) -> Result<crate::metadata::StyleContextData, StepError> {
        let mut assembly = AssemblyModel {
            component_usages: std::mem::take(&mut self.component_usages),
            component_usage_substitutes: std::mem::take(&mut self.component_usage_substitutes),
            ..AssemblyModel::default()
        };
        assembly
            .component_usages
            .sort_by_key(|record| record.entity_id);
        assembly
            .component_usage_substitutes
            .sort_by_key(|record| record.entity_id);
        self.occurrences.sort_by_key(|occurrence| occurrence.id);
        for occurrence in &mut self.occurrences {
            if let Some(&definition) = self.pds_definition.get(&occurrence.parent_definition) {
                occurrence.parent_definition = definition;
            }
            if let Some(&definition) = self.pds_definition.get(&occurrence.child_definition) {
                occurrence.child_definition = definition;
            }
        }

        let mut definition_rep: BTreeMap<u64, u64> = BTreeMap::new();
        for &(pds, rep) in &self.sdr_pairs {
            if let Some(&definition) = self.pds_definition.get(&pds) {
                definition_rep.entry(definition).or_insert(rep);
            }
        }

        let mut relationship_placements: BTreeMap<u64, InstancePlacement> = BTreeMap::new();
        let mut rejected_operators: BTreeMap<u64, &'static str> = BTreeMap::new();
        for (&relationship, &(rep1, rep2, operator)) in &self.relationship_operators {
            if let Some(&(item1, item2)) = self.transformation_items.get(&operator) {
                relationship_placements.insert(
                    relationship,
                    InstancePlacement {
                        child_rep: rep1,
                        parent_rep: rep2,
                        item1,
                        item2,
                        operator: None,
                    },
                );
                continue;
            }
            let Some(operator_entity) = instances.get(&operator) else {
                continue;
            };
            let groups: Vec<&str> = operator_entity.keyword.split('&').collect();
            if !groups
                .iter()
                .any(|g| g.eq_ignore_ascii_case("cartesian_transformation_operator_3d"))
            {
                continue;
            }
            match parse_similarity_operator(operator_entity, file) {
                Ok(transform) => {
                    relationship_placements.insert(
                        relationship,
                        InstancePlacement {
                            child_rep: rep1,
                            parent_rep: rep2,
                            item1: 0,
                            item2: 0,
                            operator: Some(transform),
                        },
                    );
                }
                Err(reason) => {
                    rejected_operators.insert(relationship, reason);
                }
            }
        }

        for (&pds, &relationship) in &self.cdsr_relationship {
            let Some(&pds_id) = self.cdsr_pds.get(&pds) else {
                continue;
            };
            let Some(&definition) = self.pds_definition.get(&pds_id) else {
                continue;
            };
            let Ok(index) = self.occurrences.binary_search_by_key(&definition, |o| o.id) else {
                continue;
            };
            if let Some(&reason) = rejected_operators.get(&relationship) {
                assembly.rejected_occurrences.insert(definition, reason);
                continue;
            }
            let Some(placement) = relationship_placements.get(&relationship) else {
                continue;
            };
            self.occurrences[index].placement = Some(*placement);
        }
        assembly.occurrences = self.occurrences;

        let mut products = Vec::new();
        for (&definition, &formation) in &self.definition_formation {
            let Some(&product_id) = self.formation_product.get(&formation) else {
                continue;
            };
            let Some(base) = self.product_info.get(&product_id) else {
                continue;
            };
            let mut product = base.clone();
            product.definition = definition;
            product.shape_rep = definition_rep.get(&definition).copied();
            products.push(product);
        }
        assembly.products = products;

        for (&id, entity) in instances.iter() {
            if !crate::access::is_shape_representation_keyword(entity.keyword) {
                continue;
            }
            if let Some(Param::List(items)) = entity.params.get(1) {
                let item_ids: Vec<u64> = items
                    .iter()
                    .filter_map(|p| match p {
                        Param::Reference(r) => Some(*r),
                        _ => None,
                    })
                    .collect();
                assembly.rep_items.insert(id, item_ids);
            }
        }
        self.rep_links.sort_by_key(|&(id, _, _)| id);
        assembly
            .rep_links
            .extend(self.rep_links.into_iter().map(|(_, a, b)| (a, b)));

        assembly.product_definition_shapes = self.pds_definition;
        assembly.product_definitions = self.product_definitions;
        assembly.product_definition_formations = self.product_definition_formations;
        file.assembly = assembly;
        let mut pds_by_relationship = BTreeMap::new();
        for (&pds, &relationship) in &self.cdsr_relationship {
            if let Some(&pds_id) = self.cdsr_pds.get(&pds) {
                pds_by_relationship.insert(relationship, pds_id);
            }
        }
        let mut pds_by_representation = BTreeMap::new();
        for &(pds, representation) in &self.shape_sdr_pairs {
            pds_by_representation.insert(representation, pds);
        }
        let mut context = crate::metadata::StyleContextData::new(
            self.cdsr_pds,
            pds_by_relationship,
            pds_by_representation,
        );
        if self.style_context_needed {
            context.populate_links(instances, &file.complex_groups);
        }
        Ok(context)
    }
}

pub(crate) fn extract_assembly(
    instances: &impl EntityLookup,
    file: &mut MappedFile,
) -> Result<crate::metadata::StyleContextData, StepError> {
    let mut facts = AssemblyFacts {
        schema: crate::schema::schema_for_file(file),
        product_info: BTreeMap::new(),
        formation_product: BTreeMap::new(),
        definition_formation: BTreeMap::new(),
        product_definition_formations: BTreeSet::new(),
        product_definitions: BTreeSet::new(),
        pds_definition: BTreeMap::new(),
        sdr_pairs: Vec::new(),
        shape_sdr_pairs: Vec::new(),
        transformation_items: BTreeMap::new(),
        relationship_operators: BTreeMap::new(),
        cdsr_relationship: BTreeMap::new(),
        cdsr_pds: BTreeMap::new(),
        occurrences: Vec::new(),
        component_usages: Vec::new(),
        component_usage_substitutes: Vec::new(),
        rep_links: Vec::new(),
        style_context_needed: false,
    };
    for entity in instances.values() {
        facts.ingest(entity);
    }
    facts.finalize(instances, file)
}

/// Returns the `field_count` attributes of a cartesian transformation
/// operator after its inherited name labels.
///
/// Files spell the inherited labels in three forms: one name, a name plus a
/// description, or three labels (representation-item name plus the
/// transformation name and description). A reference in the second slot or
/// an unset second slot on the short parameter count identifies the
/// single-label form; the long form with a non-reference third slot carries
/// all three labels.
pub(crate) fn operator_fields(entity: &Entity, field_count: usize) -> Option<&[Param]> {
    let with_description = field_count + 2;
    let params = &entity.params;
    let labels = match params.get(1) {
        Some(Param::Reference(_)) => 1,
        Some(Param::Unset) | Some(Param::Derived) | None
            if params.len() + 1 == with_description =>
        {
            1
        }
        _ if params.len() == with_description + 1
            && !matches!(params.get(2), Some(Param::Reference(_))) =>
        {
            3
        }
        _ => 2,
    };
    let fields = params.get(labels..)?;
    (fields.len() == field_count).then_some(fields)
}

/// The five transformation-operator attribute slots, whether the file
/// writes a simple instance or splits them across the complex components
/// (`CARTESIAN_TRANSFORMATION_OPERATOR` holds axis1, axis2, local_origin and
/// scale; the 3D subtype group holds axis3).
pub(crate) struct OperatorAttributes {
    pub(crate) axis1: Option<Param>,
    pub(crate) axis2: Option<Param>,
    pub(crate) origin: Option<Param>,
    pub(crate) scale: Option<Param>,
    pub(crate) axis3: Option<Param>,
}

/// Reads the four or five operator attributes for a 2D or 3D operator.
/// Complex instances split the inherited `axis1`, `axis2`, `local_origin`
/// and `scale` into their base component and keep `axis3` in the 3D
/// component (the 2D component adds no attributes); simple instances carry
/// all of them in one attribute list after the inherited name labels.
pub(crate) fn operator_attributes(
    entity: &Entity,
    file: &MappedFile,
    dim: usize,
) -> Option<OperatorAttributes> {
    if let Some(groups) = file.complex_groups.get(&entity.id) {
        let base = groups
            .iter()
            .find(|(name, _)| name.eq_ignore_ascii_case("cartesian_transformation_operator"))?
            .1
            .as_slice();
        let subtype_name = match dim {
            2 => "cartesian_transformation_operator_2d",
            3 => "cartesian_transformation_operator_3d",
            _ => return None,
        };
        let subtype = groups
            .iter()
            .find(|(name, _)| name.eq_ignore_ascii_case(subtype_name))?
            .1
            .as_slice();
        if base.len() < 4 {
            return None;
        }
        let base = &base[base.len() - 4..];
        return Some(OperatorAttributes {
            axis1: Some(base[0].clone()),
            axis2: Some(base[1].clone()),
            origin: Some(base[2].clone()),
            scale: Some(base[3].clone()),
            axis3: (dim == 3).then(|| subtype.last().cloned()).flatten(),
        });
    }
    let fields = operator_fields(entity, if dim == 3 { 5 } else { 4 })?;
    Some(OperatorAttributes {
        axis1: fields.first().cloned(),
        axis2: fields.get(1).cloned(),
        origin: fields.get(2).cloned(),
        scale: fields.get(3).cloned(),
        axis3: fields.get(4).cloned(),
    })
}

pub use ocad_math::Similarity3;

/// Resolves an occurrence placement into its similarity transform.
fn placement_similarity(placement: &InstancePlacement, file: &MappedFile) -> Option<Similarity3> {
    if let Some(transform) = placement.operator {
        return Some(transform);
    }
    let item1 = file.model.frame(placement.item1)?;
    let item2 = file.model.frame(placement.item2)?;
    let rigid = Rigid3::from_placements(item1, item2);
    Some(Similarity3::new(rigid.rotation, rigid.translation, 1.0))
}

/// The unit `[X, Y, Z]` axes of a `CARTESIAN_TRANSFORMATION_OPERATOR_3D`,
/// derived as ISO 10303-42 `base_axis` does: Z from `axis3` (default +Z), X
/// from `axis1` projected normal to Z (default +X, or +Y when Z runs along
/// X), and Y from `axis2` projected normal to Z and then X (falling back to
/// Z x X when that leaves nothing). The Y axis may have the opposite sign of
/// Z x X, which makes the frame a mirror; callers that require a proper
/// rotation reject that determinant.
pub(crate) fn operator_axes_3d(
    axis1: Option<Vector3<f64>>,
    axis2: Option<Vector3<f64>>,
    axis3: Option<Vector3<f64>>,
) -> Result<[Vector3<f64>; 3], &'static str> {
    const UNIT: f64 = 1e-12;
    let normalize = |v: Vector3<f64>, error: &'static str| -> Result<Vector3<f64>, &'static str> {
        let norm = v.norm();
        if norm.is_finite() && norm > UNIT {
            Ok(v / norm)
        } else {
            Err(error)
        }
    };
    let z = normalize(
        axis3.unwrap_or_else(|| Vector3::new(0.0, 0.0, 1.0)),
        "zero placement operator third axis",
    )?;
    let default_x = if Vector3::new(1.0, 0.0, 0.0).cross(&z).norm() <= UNIT {
        Vector3::new(0.0, 1.0, 0.0)
    } else {
        Vector3::new(1.0, 0.0, 0.0)
    };
    let x_hint = axis1.unwrap_or(default_x);
    let x_projection = x_hint - z * x_hint.dot(&z);
    let x = normalize(
        x_projection,
        "first placement operator axis is parallel to the third",
    )?;
    let y_hint = axis2.unwrap_or_else(|| Vector3::new(0.0, 1.0, 0.0));
    let y_normal = y_hint - z * y_hint.dot(&z);
    let y_projection = y_normal - x * y_normal.dot(&x);
    let y = normalize(y_projection, "placement operator second axis is degenerate")
        .unwrap_or_else(|_| z.cross(&x));
    Ok([x, y, z])
}

/// The unit `[X, Y]` axes of a `CARTESIAN_TRANSFORMATION_OPERATOR_2D`,
/// derived as ISO 10303-42 `base_axis` does: X from `axis1` (default +X),
/// Y its counter-clockwise orthogonal complement unless `axis2` points to the
/// negative side; with no `axis1`, Y follows `axis2` (default +Y) and X is
/// the clockwise complement.
pub(crate) fn operator_axes_2d(
    axis1: Option<Vector2<f64>>,
    axis2: Option<Vector2<f64>>,
) -> Result<[Vector2<f64>; 2], &'static str> {
    const UNIT: f64 = 1e-12;
    let normalize = |v: Vector2<f64>, error: &'static str| -> Result<Vector2<f64>, &'static str> {
        let norm = v.norm();
        if norm.is_finite() && norm > UNIT {
            Ok(v / norm)
        } else {
            Err(error)
        }
    };
    match (axis1, axis2) {
        (Some(axis1), axis2) => {
            let x = normalize(axis1, "zero placement operator first axis")?;
            let mut y = Vector2::new(-x.y, x.x);
            if let Some(axis2) = axis2 {
                let axis2 = normalize(axis2, "zero placement operator second axis")?;
                if axis2.dot(&y) < 0.0 {
                    y = -y;
                }
            }
            Ok([x, y])
        }
        (None, Some(axis2)) => {
            let y = normalize(axis2, "zero placement operator second axis")?;
            Ok([Vector2::new(y.y, -y.x), y])
        }
        (None, None) => Ok([Vector2::new(1.0, 0.0), Vector2::new(0.0, 1.0)]),
    }
}

/// Parses a `CARTESIAN_TRANSFORMATION_OPERATOR_3D` allowing a positive
/// uniform scale.
pub(crate) fn parse_similarity_operator(
    entity: &Entity,
    file: &MappedFile,
) -> Result<Similarity3, &'static str> {
    const UNIT: f64 = 1e-9;
    if !entity
        .keyword
        .split('&')
        .any(|group| group.eq_ignore_ascii_case("cartesian_transformation_operator_3d"))
    {
        return Err("not a placement operator");
    }
    let attrs =
        operator_attributes(entity, file, 3).ok_or("invalid placement operator attributes")?;
    let axis1 = operator_axis(attrs.axis1.as_ref(), file)?;
    let axis2 = operator_axis(attrs.axis2.as_ref(), file)?;
    let axis3 = operator_axis(attrs.axis3.as_ref(), file)?;
    let origin = match attrs.origin.as_ref().and_then(|p| ref_id(Some(p)).ok()) {
        Some(id) => match file.model.point(id) {
            Some(MappedPoint::P3(p)) => *p,
            _ => return Err("unresolved placement operator origin"),
        },
        None => return Err("unresolved placement operator origin"),
    };
    let scale = match attrs.scale.as_ref() {
        Some(Param::Real(value)) => *value,
        Some(Param::Int(value)) => *value as f64,
        _ => 1.0,
    };
    if !scale.is_finite() || scale <= 0.0 {
        return Err("invalid placement operator scale");
    }
    let axes = operator_axes_3d(axis1, axis2, axis3)?;
    let rotation = Matrix3::from_columns(&axes);
    if (rotation.determinant() - 1.0).abs() > UNIT {
        return Err("left-handed placement operator");
    }
    Ok(Similarity3 {
        rotation,
        scale,
        translation: origin.coords,
    })
}

/// The direction an operator axis slot references, when present.
fn operator_axis(
    slot: Option<&Param>,
    file: &MappedFile,
) -> Result<Option<Vector3<f64>>, &'static str> {
    match slot {
        None | Some(Param::Unset) | Some(Param::Derived) => Ok(None),
        Some(Param::Reference(id)) => match file.model.direction(*id) {
            Some(MappedDirection::D3(d)) => Ok(Some(*d)),
            _ => Err("unresolved placement operator axis"),
        },
        _ => Err("invalid placement operator axis"),
    }
}

fn push_mapped_curve_points(curve: &MappedCurve, points: &mut Vec<Point3<f64>>) {
    match curve {
        MappedCurve::Circle(circle) => {
            for angle in [
                0.0,
                std::f64::consts::FRAC_PI_2,
                std::f64::consts::PI,
                1.5 * std::f64::consts::PI,
            ] {
                points.push(circle.point(angle));
            }
        }
        MappedCurve::Ellipse(ellipse) => {
            for angle in [
                0.0,
                std::f64::consts::FRAC_PI_2,
                std::f64::consts::PI,
                1.5 * std::f64::consts::PI,
            ] {
                points.push(ellipse.point(angle));
            }
        }
        _ => points.extend(mapped_curve_samples(curve)),
    }
}

fn normalized_revolution(axis: Vector3<f64>, angle: f64) -> Option<(Vector3<f64>, f64)> {
    let norm = axis.norm();
    if !norm.is_finite() || norm <= 1e-12 || !angle.is_finite() {
        return None;
    }
    let mut axis = axis / norm;
    let mut angle = angle;
    if angle < 0.0 {
        angle = -angle;
        axis = -axis;
    }
    while angle > std::f64::consts::TAU + 1e-9 {
        angle -= std::f64::consts::TAU;
    }
    if angle <= 1e-12 {
        return None;
    }
    if angle >= std::f64::consts::TAU - 1e-9 {
        angle = std::f64::consts::TAU;
    }
    Some((axis, angle))
}

fn include_revolved_points(
    points: &[Point3<f64>],
    origin: Point3<f64>,
    axis: Vector3<f64>,
    angle: f64,
    bounds: &mut Option<(Point3<f64>, Point3<f64>)>,
) {
    let Some((axis, angle)) = normalized_revolution(axis, angle) else {
        return;
    };
    let evaluate = |point: Point3<f64>, u: f64| -> Point3<f64> {
        let rel = point - origin;
        let axial = axis * rel.dot(&axis);
        let x = rel - axial;
        let y = axis.cross(&x);
        let c = ocad_math::deterministic::cos(u);
        let s = ocad_math::deterministic::sin(u);
        origin + axial + x * c + y * s
    };
    for &point in points {
        include(bounds, evaluate(point, 0.0));
        include(bounds, evaluate(point, angle));
        let rel = point - origin;
        let axial = axis * rel.dot(&axis);
        let x = rel - axial;
        let y = axis.cross(&x);
        for k in 0..3 {
            if x[k].hypot(y[k]) <= 1e-15 {
                continue;
            }
            let phi = ocad_math::deterministic::atan2(y[k], x[k]);
            for m in -2..=3 {
                let u = phi + m as f64 * std::f64::consts::PI;
                if u > 0.0 && u < angle {
                    include(bounds, evaluate(point, u));
                }
            }
        }
    }
}

fn mapped_curve_samples(curve: &MappedCurve) -> Vec<Point3<f64>> {
    match curve {
        MappedCurve::Line(line, _) => vec![line.point(0.0)],
        MappedCurve::Circle(circle) => vec![circle.point(0.0), circle.point(std::f64::consts::PI)],
        MappedCurve::Ellipse(ellipse) => {
            vec![ellipse.point(0.0), ellipse.point(std::f64::consts::PI)]
        }
        // Unbounded conics: coarse samples (the walker stays conservative
        // through the face's own vertex points).
        MappedCurve::Parabola(parabola) => {
            vec![
                parabola.point(-1.0),
                parabola.point(0.0),
                parabola.point(1.0),
            ]
        }
        MappedCurve::Hyperbola(hyperbola) => {
            vec![
                hyperbola.point(-2.0),
                hyperbola.point(0.0),
                hyperbola.point(2.0),
            ]
        }
        MappedCurve::Spline(spline) => {
            let (t0, t1) = spline.domain();
            [t0, (t0 + t1) / 2.0, t1]
                .into_iter()
                .filter_map(|t| spline.point(t).ok())
                .collect()
        }
        MappedCurve::Trimmed {
            basis,
            u1,
            u2,
            sense,
        } => {
            let mid = 0.5 * (u1 + u2);
            let mut pts: Vec<Point3<f64>> = [*u1, mid, *u2]
                .into_iter()
                .filter_map(|t| crate::geom::mapped_curve_point(basis, t))
                .collect();
            if !*sense {
                pts.reverse();
            }
            pts
        }
        MappedCurve::Offset { basis, .. } => {
            let mut params = mapped_curve_parameters(basis);
            if let MappedCurve::Trimmed { sense: false, .. } = basis.as_ref() {
                params.reverse();
            }
            params
                .into_iter()
                .filter_map(|t| crate::geom::mapped_curve_point(curve, t))
                .collect()
        }
    }
}

fn mapped_curve_parameters(curve: &MappedCurve) -> Vec<f64> {
    match curve {
        MappedCurve::Line(_, _) => vec![0.0],
        MappedCurve::Circle(_) | MappedCurve::Ellipse(_) => {
            vec![0.0, std::f64::consts::PI]
        }
        MappedCurve::Parabola(_) => vec![-1.0, 0.0, 1.0],
        MappedCurve::Hyperbola(_) => vec![-2.0, 0.0, 2.0],
        MappedCurve::Spline(spline) => {
            let (t0, t1) = spline.domain();
            vec![t0, (t0 + t1) / 2.0, t1]
        }
        MappedCurve::Trimmed { u1, u2, .. } => vec![*u1, 0.5 * (u1 + u2), *u2],
        MappedCurve::Offset { basis, .. } => mapped_curve_parameters(basis),
    }
}

fn rotate_about_axis(
    p: Point3<f64>,
    origin: Point3<f64>,
    dir: Vector3<f64>,
    angle: f64,
) -> Point3<f64> {
    let rel = p - origin;
    let c = ocad_math::deterministic::cos(angle);
    let s = ocad_math::deterministic::sin(angle);
    origin + rel * c + dir.cross(&rel) * s + dir * (dir.dot(&rel) * (1.0 - c))
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::geom::GeometryMapper;
    use crate::parser::{EntitySink, Param};
    use crate::test_support::{dir, placement, pt};

    fn parse(entities: &[Entity]) -> MappedFile {
        let mut mapper = GeometryMapper::new();
        for e in entities {
            mapper.entity(e.clone()).unwrap();
        }
        mapper.finalize().unwrap()
    }

    /// The as1-style placement convention: item2's axis points the child's
    /// z axis along parent +x, so a child point (0,0,d) lands at
    /// origin2 + d on the parent x axis. This pins the
    /// placement-transform contract (direction, transpose, sign) that every
    /// instance placement depends on.
    #[test]
    fn rigid_maps_child_z_to_world_x() {
        let item1 = AxisFrame {
            origin: Point3::new(0.0, 0.0, 0.0),
            x: Vector3::new(1.0, 0.0, 0.0),
            y: Vector3::new(0.0, 1.0, 0.0),
            z: Vector3::new(0.0, 0.0, 1.0),
        };
        let item2 = AxisFrame {
            origin: Point3::new(7.0, 0.0, 0.0),
            x: Vector3::new(0.0, 0.0, -1.0),
            y: Vector3::new(0.0, 1.0, 0.0),
            z: Vector3::new(1.0, 0.0, 0.0),
        };
        let t = Rigid3::from_placements(&item1, &item2);
        assert!((t.rotation.determinant() - 1.0).abs() < 1e-12);
        let p = t.apply(Point3::new(0.0, 0.0, 5.0));
        assert!((p - Point3::new(12.0, 0.0, 0.0)).norm() < 1e-12, "{p:?}");
        // Conservative bounds of a 1x1x2 child box under the same rotation:
        // world x is driven by child z only, world z by -child x.
        let (min, max) =
            t.transform_bounds(&Point3::new(-0.5, -0.5, 0.0), &Point3::new(0.5, 0.5, 2.0));
        assert!((min.x - 7.0).abs() < 1e-12 && (max.x - 9.0).abs() < 1e-12);
        assert!((min.z - -0.5).abs() < 1e-12 && (max.z - 0.5).abs() < 1e-12);
    }

    /// End-to-end extraction through the exact linking paths that failed on
    /// real files: the CDSR complex instance arrives before the IDT it uses,
    /// the NAUO before its PDS, and both SDRs before their PDS. The child
    /// definition is shared by nothing here, but the occurrence placement
    /// must still resolve to a shifted bounds box.
    #[test]
    fn two_level_assembly_links_forward_references() {
        let entities = vec![
            // Reverse-order assembly entities first. Exact attribute
            // layouts: the CDSR and the SDR carry NO name attribute.
            Entity {
                id: 91,
                keyword: "representation_relationship&representation_relationship_with_\
transformation&shape_representation_relationship",
                params: vec![
                    Param::Str("".into()),
                    Param::Str("".into()),
                    Param::Reference(70),
                    Param::Reference(71),
                    Param::Reference(92),
                ]
                .into(),
            },
            Entity {
                id: 90,
                keyword: "context_dependent_shape_representation",
                params: vec![Param::Reference(91), Param::Reference(94)].into(),
            },
            Entity {
                id: 92,
                keyword: "item_defined_transformation",
                params: vec![
                    Param::Str("".into()),
                    Param::Str("".into()),
                    Param::Reference(104),
                    Param::Reference(55),
                ]
                .into(),
            },
            Entity {
                id: 93,
                keyword: "next_assembly_usage_occurrence",
                params: vec![
                    Param::Str("n1".into()),
                    Param::Str("".into()),
                    Param::Str("".into()),
                    Param::Reference(62),
                    Param::Reference(82),
                    Param::Unset,
                ]
                .into(),
            },
            Entity {
                id: 94,
                keyword: "product_definition_shape",
                params: vec![
                    Param::Str("".into()),
                    Param::Str("".into()),
                    Param::Reference(93),
                ]
                .into(),
            },
            // Parent and child product chains.
            Entity {
                id: 60,
                keyword: "product",
                params: vec![
                    Param::Str("parent".into()),
                    Param::Str("".into()),
                    Param::List(vec![].into()),
                ]
                .into(),
            },
            Entity {
                id: 61,
                keyword: "product_definition_formation",
                params: vec![
                    Param::Str("".into()),
                    Param::Str("".into()),
                    Param::Reference(60),
                ]
                .into(),
            },
            Entity {
                id: 62,
                keyword: "product_definition",
                params: vec![
                    Param::Str("".into()),
                    Param::Str("".into()),
                    Param::Reference(61),
                    Param::Unset,
                ]
                .into(),
            },
            Entity {
                id: 63,
                keyword: "product_definition_shape",
                params: vec![
                    Param::Str("".into()),
                    Param::Str("".into()),
                    Param::Reference(62),
                ]
                .into(),
            },
            Entity {
                id: 64,
                keyword: "shape_definition_representation",
                params: vec![Param::Reference(63), Param::Reference(71)].into(),
            },
            Entity {
                id: 80,
                keyword: "product",
                params: vec![
                    Param::Str("child".into()),
                    Param::Str("".into()),
                    Param::List(vec![].into()),
                ]
                .into(),
            },
            Entity {
                id: 81,
                keyword: "product_definition_formation",
                params: vec![
                    Param::Str("".into()),
                    Param::Str("".into()),
                    Param::Reference(80),
                ]
                .into(),
            },
            Entity {
                id: 82,
                keyword: "product_definition",
                params: vec![
                    Param::Str("".into()),
                    Param::Str("".into()),
                    Param::Reference(81),
                    Param::Unset,
                ]
                .into(),
            },
            Entity {
                id: 83,
                keyword: "product_definition_shape",
                params: vec![
                    Param::Str("".into()),
                    Param::Str("".into()),
                    Param::Reference(82),
                ]
                .into(),
            },
            Entity {
                id: 84,
                keyword: "shape_definition_representation",
                params: vec![Param::Reference(83), Param::Reference(70)].into(),
            },
            // Geometry: child frame + one point; parent frames.
            pt(100, 0.0, 0.0, 0.0),
            pt(101, 1.0, 1.0, 1.0),
            dir(102, 0.0, 0.0, 1.0),
            dir(103, 1.0, 0.0, 0.0),
            placement(104, 100, 102, 103),
            pt(50, 10.0, 0.0, 0.0),
            pt(51, 0.0, 0.0, 0.0),
            dir(52, 0.0, 0.0, 1.0),
            dir(53, 1.0, 0.0, 0.0),
            placement(54, 51, 52, 53),
            placement(55, 50, 52, 53),
            // Shape representations: child items include a point plus a
            // solid and a shell model; parent items are the two placements.
            Entity {
                id: 70,
                keyword: "shape_representation",
                params: vec![
                    Param::Str("".into()),
                    Param::List(
                        vec![
                            Param::Reference(104),
                            Param::Reference(101),
                            Param::Reference(100),
                            Param::Reference(110),
                            Param::Reference(112),
                        ]
                        .into(),
                    ),
                    Param::Unset,
                ]
                .into(),
            },
            Entity {
                id: 110,
                keyword: "manifold_solid_brep",
                params: vec![Param::Str("".into()), Param::Reference(111)].into(),
            },
            Entity {
                id: 111,
                keyword: "closed_shell",
                params: vec![Param::Str("".into()), Param::List(vec![].into())].into(),
            },
            Entity {
                id: 112,
                keyword: "shell_based_surface_model",
                params: vec![
                    Param::Str("".into()),
                    Param::List(vec![Param::Reference(111)].into()),
                ]
                .into(),
            },
            Entity {
                id: 71,
                keyword: "shape_representation",
                params: vec![
                    Param::Str("".into()),
                    Param::List(vec![Param::Reference(54), Param::Reference(55)].into()),
                    Param::Unset,
                ]
                .into(),
            },
        ];
        let file = parse(&entities);

        assert_eq!(file.assembly().occurrences.len(), 1);
        let occurrence = &file.assembly().occurrences[0];
        assert_eq!(
            (occurrence.parent_definition, occurrence.child_definition),
            (62, 82)
        );
        let placement = occurrence
            .placement
            .expect("CDSR linked despite forward references");
        assert_eq!((placement.child_rep, placement.parent_rep), (70, 71));
        assert_eq!((placement.item1, placement.item2), (104, 55));

        assert_eq!(file.assembly_root(), Some(62));
        // Product chains resolved through the formations.
        let child = file.product_of_definition(82).expect("child product");
        assert_eq!((child.name.as_str(), child.shape_rep), ("child", Some(70)));
        assert_eq!(
            (child.identifier.as_str(), child.description.as_str()),
            ("child", "")
        );
        assert_eq!(
            file.definition_shape_items(82).unwrap(),
            &[104, 101, 100, 110, 112]
        );
        assert_eq!(file.definition_solids(82), vec![110]);
        assert_eq!(file.definition_shell_models(82), vec![112]);

        // Child bounds [0,1]^3 placed at (10,0,0): root bounds shifted +x.
        let transform = file.occurrence_transform(occurrence).expect("frames exist");
        assert!((transform.scale - 1.0).abs() < 1e-12);
        assert!(
            (transform.apply_point(Point3::new(1.0, 1.0, 1.0)) - Point3::new(11.0, 1.0, 1.0))
                .norm()
                < 1e-12
        );
        let (wmin, wmax) = file.instantiated_bounds().expect("root bounds");
        assert!(
            (wmin - Point3::new(10.0, 0.0, 0.0)).norm() < 1e-9,
            "{wmin:?}"
        );
        assert!(
            (wmax - Point3::new(11.0, 1.0, 1.0)).norm() < 1e-9,
            "{wmax:?}"
        );
    }

    #[test]
    fn simple_transformed_relationship_subtypes_place_occurrences() {
        let base = vec![
            Entity {
                id: 91,
                keyword: "representation_relationship_with_transformation",
                params: vec![
                    Param::Str("".into()),
                    Param::Str("".into()),
                    Param::Reference(70),
                    Param::Reference(71),
                    Param::Reference(92),
                ]
                .into(),
            },
            Entity {
                id: 90,
                keyword: "context_dependent_shape_representation",
                params: vec![Param::Reference(91), Param::Reference(94)].into(),
            },
            Entity {
                id: 92,
                keyword: "item_defined_transformation",
                params: vec![
                    Param::Str("".into()),
                    Param::Str("".into()),
                    Param::Reference(104),
                    Param::Reference(55),
                ]
                .into(),
            },
            Entity {
                id: 93,
                keyword: "next_assembly_usage_occurrence",
                params: vec![
                    Param::Str("n1".into()),
                    Param::Str("".into()),
                    Param::Str("".into()),
                    Param::Reference(62),
                    Param::Reference(82),
                    Param::Unset,
                ]
                .into(),
            },
            Entity {
                id: 94,
                keyword: "product_definition_shape",
                params: vec![
                    Param::Str("".into()),
                    Param::Str("".into()),
                    Param::Reference(93),
                ]
                .into(),
            },
            pt(100, 0.0, 0.0, 0.0),
            dir(102, 0.0, 0.0, 1.0),
            dir(103, 1.0, 0.0, 0.0),
            placement(104, 100, 102, 103),
            pt(50, 10.0, 0.0, 0.0),
            placement(55, 50, 102, 103),
        ];
        for keyword in [
            "representation_relationship_with_transformation",
            "shape_representation_relationship_with_transformation",
            "representation_relationship&representation_relationship_with_transformation",
        ] {
            let mut entities = base.clone();
            entities[0].keyword = keyword;
            let file = parse(&entities);
            assert_eq!(file.assembly().occurrences.len(), 1, "{keyword}");
            let occurrence = &file.assembly().occurrences[0];
            let placement = occurrence
                .placement
                .unwrap_or_else(|| panic!("transformed relationship linked for {keyword}"));
            assert_eq!(
                (placement.child_rep, placement.parent_rep),
                (70, 71),
                "{keyword}"
            );
            assert_eq!((placement.item1, placement.item2), (104, 55), "{keyword}");
            let transform = file
                .occurrence_transform(occurrence)
                .expect("frames resolve");
            assert!((transform.scale - 1.0).abs() < 1e-12, "{keyword}");
            assert!(
                (transform.apply_point(Point3::new(0.0, 0.0, 0.0)) - Point3::new(10.0, 0.0, 0.0))
                    .norm()
                    < 1e-12,
                "{keyword}"
            );
        }
    }

    fn operator_srr(id: u64, operator: u64) -> Entity {
        Entity {
            id,
            keyword: "representation_relationship&representation_relationship_with_\
transformation&shape_representation_relationship",
            params: vec![
                Param::Str("".into()),
                Param::Str("".into()),
                Param::Reference(70),
                Param::Reference(71),
                Param::Reference(operator),
            ]
            .into(),
        }
    }

    fn operator_entity(
        id: u64,
        axis1: Option<u64>,
        axis2: Option<u64>,
        scale: Option<f64>,
    ) -> Entity {
        let slot = |r: Option<u64>| match r {
            Some(id) => Param::Reference(id),
            None => Param::Unset,
        };
        let scale_slot = match scale {
            Some(value) => Param::Real(value),
            None => Param::Unset,
        };
        Entity {
            id,
            keyword: "cartesian_transformation_operator_3d",
            params: vec![
                Param::Str("".into()),
                slot(axis1),
                slot(axis2),
                Param::Reference(50),
                scale_slot,
                Param::Unset,
            ]
            .into(),
        }
    }

    fn operator_assembly(operators: &[Entity]) -> Vec<Entity> {
        // Reverse-order link records first (the layouts that failed on real
        // files), then the product chains and geometry. Two occurrences of
        // one child definition; the parent rep carries a stray axis item.
        let mut entities = vec![
            Entity {
                id: 90,
                keyword: "context_dependent_shape_representation",
                params: vec![Param::Reference(91), Param::Reference(94)].into(),
            },
            Entity {
                id: 93,
                keyword: "next_assembly_usage_occurrence",
                params: vec![
                    Param::Str("n1".into()),
                    Param::Str("".into()),
                    Param::Str("".into()),
                    Param::Reference(62),
                    Param::Reference(82),
                    Param::Unset,
                ]
                .into(),
            },
            Entity {
                id: 94,
                keyword: "product_definition_shape",
                params: vec![
                    Param::Str("".into()),
                    Param::Str("".into()),
                    Param::Reference(93),
                ]
                .into(),
            },
            Entity {
                id: 96,
                keyword: "next_assembly_usage_occurrence",
                params: vec![
                    Param::Str("n2".into()),
                    Param::Str("".into()),
                    Param::Str("".into()),
                    Param::Reference(62),
                    Param::Reference(82),
                    Param::Unset,
                ]
                .into(),
            },
            Entity {
                id: 97,
                keyword: "product_definition_shape",
                params: vec![
                    Param::Str("".into()),
                    Param::Str("".into()),
                    Param::Reference(96),
                ]
                .into(),
            },
            Entity {
                id: 105,
                keyword: "context_dependent_shape_representation",
                params: vec![Param::Reference(98), Param::Reference(97)].into(),
            },
        ];
        // The second relationship reuses the first operator's id slot with
        // an offset so callers can give two operators.
        entities.push(operator_srr(91, 92));
        entities.push(operator_srr(98, 99));
        entities.extend(operators.iter().cloned());
        entities.extend([
            Entity {
                id: 60,
                keyword: "product",
                params: vec![
                    Param::Str("parent".into()),
                    Param::Str("".into()),
                    Param::List(vec![].into()),
                ]
                .into(),
            },
            Entity {
                id: 61,
                keyword: "product_definition_formation",
                params: vec![
                    Param::Str("".into()),
                    Param::Str("".into()),
                    Param::Reference(60),
                ]
                .into(),
            },
            Entity {
                id: 62,
                keyword: "product_definition",
                params: vec![
                    Param::Str("".into()),
                    Param::Str("".into()),
                    Param::Reference(61),
                    Param::Unset,
                ]
                .into(),
            },
            Entity {
                id: 63,
                keyword: "product_definition_shape",
                params: vec![
                    Param::Str("".into()),
                    Param::Str("".into()),
                    Param::Reference(62),
                ]
                .into(),
            },
            Entity {
                id: 64,
                keyword: "shape_definition_representation",
                params: vec![Param::Reference(63), Param::Reference(71)].into(),
            },
            Entity {
                id: 80,
                keyword: "product",
                params: vec![
                    Param::Str("child".into()),
                    Param::Str("".into()),
                    Param::List(vec![].into()),
                ]
                .into(),
            },
            Entity {
                id: 81,
                keyword: "product_definition_formation",
                params: vec![
                    Param::Str("".into()),
                    Param::Str("".into()),
                    Param::Reference(80),
                ]
                .into(),
            },
            Entity {
                id: 82,
                keyword: "product_definition",
                params: vec![
                    Param::Str("".into()),
                    Param::Str("".into()),
                    Param::Reference(81),
                    Param::Unset,
                ]
                .into(),
            },
            Entity {
                id: 83,
                keyword: "product_definition_shape",
                params: vec![
                    Param::Str("".into()),
                    Param::Str("".into()),
                    Param::Reference(82),
                ]
                .into(),
            },
            Entity {
                id: 84,
                keyword: "shape_definition_representation",
                params: vec![Param::Reference(83), Param::Reference(70)].into(),
            },
            pt(100, 0.0, 0.0, 0.0),
            pt(101, 1.0, 1.0, 1.0),
            pt(102, 0.0, 0.0, 0.0),
            pt(50, 10.0, 0.0, 0.0),
            dir(52, 0.0, 0.0, 1.0),
            dir(53, 1.0, 0.0, 0.0),
            placement(54, 100, 52, 53),
            Entity {
                id: 70,
                keyword: "shape_representation",
                params: vec![
                    Param::Str("".into()),
                    Param::List(
                        vec![
                            Param::Reference(101),
                            Param::Reference(102),
                            Param::Reference(110),
                            Param::Reference(112),
                        ]
                        .into(),
                    ),
                    Param::Unset,
                ]
                .into(),
            },
            Entity {
                id: 110,
                keyword: "manifold_solid_brep",
                params: vec![Param::Str("".into()), Param::Reference(111)].into(),
            },
            Entity {
                id: 111,
                keyword: "closed_shell",
                params: vec![Param::Str("".into()), Param::List(vec![].into())].into(),
            },
            Entity {
                id: 112,
                keyword: "shell_based_surface_model",
                params: vec![
                    Param::Str("".into()),
                    Param::List(vec![Param::Reference(111)].into()),
                ]
                .into(),
            },
            Entity {
                id: 71,
                keyword: "shape_representation",
                params: vec![
                    Param::Str("".into()),
                    Param::List(vec![].into()),
                    Param::Unset,
                ]
                .into(),
            },
        ]);
        entities
    }

    #[test]
    fn operator_axes_follow_iso_base_axis_projection() {
        let x = Vector3::new(1.0, 0.0, 0.0);
        let y = Vector3::new(0.0, 1.0, 0.0);
        let z = Vector3::new(0.0, 0.0, 1.0);
        let close = |a: Vector3<f64>, b: Vector3<f64>| (a - b).norm() < 1e-12;
        let check = |a1: Option<Vector3<f64>>,
                     a2: Option<Vector3<f64>>,
                     a3: Option<Vector3<f64>>,
                     want: [Vector3<f64>; 3]| {
            let got = operator_axes_3d(a1, a2, a3).expect("axes");
            for axis in 0..3 {
                assert!(
                    close(got[axis], want[axis]),
                    "{a1:?} {a2:?} {a3:?}: {got:?}"
                );
            }
        };
        check(None, None, None, [x, y, z]);
        check(Some(y), None, None, [y, -x, z]);
        check(Some(x), Some(y), None, [x, y, z]);
        // Z first; X defaults to +Y when Z runs along X.
        check(None, None, Some(x), [y, z, x]);
        check(Some(y), None, Some(x), [y, z, x]);
        // second_proj_axis uses the given or default Y to set the sign.
        check(None, Some(-y), Some(-z), [x, -y, -z]);
        // Skew inputs are projected normal to the earlier axes.
        let s = std::f64::consts::FRAC_1_SQRT_2;
        check(
            Some(Vector3::new(1.0, 0.0, 1.0)),
            Some(Vector3::new(0.0, 1.0, 5.0)),
            Some(z),
            [x, y, z],
        );
        check(
            Some(Vector3::new(1.0, 1.0, 0.0)),
            Some(Vector3::new(0.0, 1.0, 5.0)),
            Some(z),
            [Vector3::new(s, s, 0.0), Vector3::new(-s, s, 0.0), z],
        );
        // Nothing left of Y falls back to Z x X.
        check(Some(y), Some(y), Some(z), [y, -x, z]);
        // A negative-projection Y leaves a mirror frame, which the stable
        // callers detect from its determinant.
        let mirror = operator_axes_3d(None, None, Some(-z)).expect("axes");
        assert!(Matrix3::from_columns(&mirror).determinant() < 0.0);
        // X parallel to Z cannot define a frame.
        assert!(operator_axes_3d(Some(x), None, Some(x)).is_err());
    }

    #[test]
    fn operator_axes_follow_iso_base_axis_for_two_dimensions() {
        let x = Vector2::new(1.0, 0.0);
        let y = Vector2::new(0.0, 1.0);
        let neg_x = Vector2::new(-1.0, 0.0);
        assert_eq!(
            operator_axes_2d(None, None).unwrap(),
            [x, y],
            "default frame"
        );
        assert_eq!(
            operator_axes_2d(Some(y), None).unwrap(),
            [y, Vector2::new(-1.0, 0.0)],
            "axis1 only"
        );
        assert_eq!(
            operator_axes_2d(Some(y), Some(x)).unwrap(),
            [y, x],
            "axis2 flips the complement"
        );
        assert_eq!(
            operator_axes_2d(Some(y), Some(neg_x)).unwrap(),
            [y, Vector2::new(-1.0, 0.0)],
            "axis2 keeps the negative side"
        );
        assert_eq!(
            operator_axes_2d(Some(x), Some(Vector2::new(1.0, -2.0))).unwrap(),
            [x, Vector2::new(0.0, -1.0)],
            "axis2 projection only chooses the sign"
        );
        assert_eq!(
            operator_axes_2d(None, Some(x)).unwrap(),
            [Vector2::new(0.0, -1.0), x],
            "axis2 only"
        );
        assert_eq!(
            operator_axes_2d(None, Some(y)).unwrap(),
            [x, y],
            "default axis1 with axis2"
        );
        assert!(operator_axes_2d(Some(Vector2::zeros()), None).is_err());
        assert!(operator_axes_2d(Some(x), Some(Vector2::zeros())).is_err());
        assert!(operator_axes_2d(None, Some(Vector2::zeros())).is_err());
    }

    /// A cartesian transformation operator carries the occurrence placement:
    /// unset axes default to x/y/z (translation only), explicit axes give a
    /// rotation, and both occurrences of the shared child resolve.
    #[test]
    fn operators_carry_occurrence_placements() {
        // n1: origin (10,0,0), default axes; n2: same origin, x axis (0,1,0),
        // y axis (-1,0,0) (right-handed with z).
        let mut entities = operator_assembly(&[]);
        entities.push(dir(103, 0.0, 1.0, 0.0));
        entities.push(dir(104, -1.0, 0.0, 0.0));
        entities.push(operator_entity(92, None, None, None));
        entities.push(operator_entity(99, Some(103), Some(104), None));
        let file = parse(&entities);

        assert!(file.assembly().rejected_occurrences.is_empty());
        let transforms: Vec<_> = file
            .assembly()
            .occurrences
            .iter()
            .map(|o| file.occurrence_transform(o).expect("operator placement"))
            .collect();
        // n1: translation only.
        assert!(
            (transforms[0].rotation - Matrix3::identity()).norm() < 1e-12,
            "default axes are identity"
        );
        assert!((transforms[0].translation - Vector3::new(10.0, 0.0, 0.0)).norm() < 1e-12);
        // n2: child x maps to parent y (columns are the operator axes).
        let rotated = transforms[1].rotation * Vector3::new(1.0, 0.0, 0.0);
        assert!(
            (rotated - Vector3::new(0.0, 1.0, 0.0)).norm() < 1e-12,
            "rot2 maps x to {rotated}"
        );
        // Conservative bounds of both placed boxes: (9,0,0)..(11,1,1).
        let (wmin, wmax) = file.instantiated_bounds().expect("bounds");
        assert!(
            (wmin - Point3::new(9.0, 0.0, 0.0)).norm() < 1e-9,
            "{wmin:?}"
        );
        assert!(
            (wmax - Point3::new(11.0, 1.0, 1.0)).norm() < 1e-9,
            "{wmax:?}"
        );
        // Both occurrences instantiate the shared child (its solid body and
        // its sheet body).
        let bodies = file
            .instantiated_bodies(&ocad_math::Tolerances::spike())
            .unwrap();
        assert_eq!(bodies.len(), 4);
    }

    #[test]
    fn occurrence_operator_axes_are_projected_per_base_axis() {
        let mut entities = operator_assembly(&[]);
        entities.push(dir(103, 0.0, 1.0, 0.0));
        entities.push(operator_entity(92, Some(103), None, None));
        entities.push(operator_entity(99, None, None, None));
        let file = parse(&entities);
        assert!(file.assembly().rejected_occurrences.is_empty());
        let occurrence = &file.assembly().occurrences[0];
        let transform = file.occurrence_transform(occurrence).expect("placement");
        let rotated = transform.rotation * Vector3::new(1.0, 0.0, 0.0);
        assert!(
            (rotated - Vector3::new(0.0, 1.0, 0.0)).norm() < 1e-12,
            "projected x axis maps x to {rotated}"
        );
        let second = transform.rotation * Vector3::new(0.0, 1.0, 0.0);
        assert!(
            (second - Vector3::new(-1.0, 0.0, 0.0)).norm() < 1e-12,
            "derived y axis maps y to {second}"
        );
    }

    #[test]
    fn mirrored_operator_frame_is_rejected() {
        let mut entities = operator_assembly(&[]);
        entities.push(dir(103, 0.0, 0.0, -1.0));
        entities.push(operator_entity(92, None, None, None));
        // Replace #92 with an operator whose omitted second axis makes the
        // frame [X, Y, -Z], a mirror.
        let mut mirror = operator_entity(92, None, None, None);
        if let Some(Param::Unset) = mirror.params.last() {
            *mirror.params.last_mut().unwrap() = Param::Reference(103);
        }
        for entity in &mut entities {
            if entity.id == 92 {
                *entity = mirror.clone();
            }
        }
        let file = parse(&entities);
        let occurrence = &file.assembly().occurrences[0];
        assert!(occurrence.placement.is_none());
        assert_eq!(
            file.assembly().rejected_occurrences.get(&occurrence.id),
            Some(&"left-handed placement operator")
        );
    }

    #[test]
    fn operator_label_prefixes_resolve_to_the_same_placement() {
        fn prefixed_operator(id: u64, labels: usize) -> Entity {
            let mut params = vec![Param::Str("".into()); labels];
            params.extend([
                Param::Unset,
                Param::Unset,
                Param::Reference(50),
                Param::Unset,
                Param::Unset,
            ]);
            Entity {
                id,
                keyword: "cartesian_transformation_operator_3d",
                params: params.into(),
            }
        }
        let entities = operator_assembly(&[prefixed_operator(92, 3), prefixed_operator(99, 2)]);
        let file = parse(&entities);
        assert!(file.assembly().rejected_occurrences.is_empty());
        let transforms: Vec<_> = file
            .assembly()
            .occurrences
            .iter()
            .map(|o| file.occurrence_transform(o).expect("operator placement"))
            .collect();
        assert_eq!(transforms.len(), 2);
        for transform in transforms {
            assert!((transform.rotation - Matrix3::identity()).norm() < 1e-12);
            assert!((transform.translation - Vector3::new(10.0, 0.0, 0.0)).norm() < 1e-12);
        }
    }

    /// A scaled operator carries the occurrence similarity: the child frame
    /// is scaled about the origin before the rigid rotation/translation,
    /// matching `p' = translation + scale * R * p`.
    #[test]
    fn scaled_operators_carry_similarity_placements() {
        let operators = vec![
            operator_entity(92, None, None, Some(2.0)),
            operator_entity(99, None, None, Some(1.0)),
        ];
        let entities = operator_assembly(&operators);
        let file = parse(&entities);
        assert!(file.assembly().rejected_occurrences.is_empty());
        let occurrence = &file.assembly().occurrences[0];
        assert!(occurrence.placement.is_some(), "scaled operator resolved");
        let transform = file.occurrence_transform(occurrence).expect("placement");
        assert!((transform.scale - 2.0).abs() < 1e-12);
        assert!((transform.rotation - Matrix3::identity()).norm() < 1e-12);
        assert!((transform.translation - Vector3::new(10.0, 0.0, 0.0)).norm() < 1e-12);
        assert!(
            (transform.apply_point(Point3::new(1.0, 0.0, 0.0)) - Point3::new(12.0, 0.0, 0.0))
                .norm()
                < 1e-12
        );
        let (wmin, wmax) = file.instantiated_bounds().expect("bounds");
        assert!(
            (wmin - Point3::new(10.0, 0.0, 0.0)).norm() < 1e-9,
            "{wmin:?}"
        );
        assert!(
            (wmax - Point3::new(12.0, 2.0, 2.0)).norm() < 1e-9,
            "{wmax:?}"
        );
        let bodies = file
            .instantiated_bodies(&ocad_math::Tolerances::spike())
            .unwrap();
        assert_eq!(bodies.len(), 4);
        assert!(
            crate::assembly_tree::assembly_product_tree(&file, &ocad_math::Tolerances::spike())
                .is_ok()
        );
    }

    /// AP203 CC-design files write the product chain through its
    /// subtypes: `PRODUCT_DEFINITION_FORMATION_WITH_SPECIFIED_SOURCE`
    /// and `PRODUCT_DEFINITION_WITH_ASSOCIATED_DOCUMENTS` (which appends
    /// its document set after the four shared attributes). A full
    /// parent-child assembly spelled that way must resolve the chains,
    /// place the occurrence, and instantiate exactly like the plain
    /// spellings (the corpus's as1-id files).
    #[test]
    fn cc_design_product_subtypes_resolve_the_chain() {
        let entities = vec![
            // Occurrence links (parent 62 -> child 82) with their CDSR.
            Entity {
                id: 90,
                keyword: "context_dependent_shape_representation",
                params: vec![Param::Reference(91), Param::Reference(94)].into(),
            },
            Entity {
                id: 91,
                keyword: "representation_relationship&representation_relationship_with_\
transformation&shape_representation_relationship",
                params: vec![
                    Param::Str("".into()),
                    Param::Str("".into()),
                    Param::Reference(70),
                    Param::Reference(71),
                    Param::Reference(92),
                ]
                .into(),
            },
            Entity {
                id: 92,
                keyword: "item_defined_transformation",
                params: vec![
                    Param::Str("".into()),
                    Param::Str("".into()),
                    Param::Reference(104),
                    Param::Reference(55),
                ]
                .into(),
            },
            Entity {
                id: 93,
                keyword: "next_assembly_usage_occurrence",
                params: vec![
                    Param::Str("n1".into()),
                    Param::Str("".into()),
                    Param::Str("".into()),
                    Param::Reference(62),
                    Param::Reference(82),
                    Param::Unset,
                ]
                .into(),
            },
            Entity {
                id: 94,
                keyword: "product_definition_shape",
                params: vec![
                    Param::Str("".into()),
                    Param::Str("".into()),
                    Param::Reference(93),
                ]
                .into(),
            },
            // Parent chain, CC-design spellings.
            Entity {
                id: 60,
                keyword: "product",
                params: vec![
                    Param::Str("parent".into()),
                    Param::Str("".into()),
                    Param::List(vec![].into()),
                ]
                .into(),
            },
            Entity {
                id: 61,
                keyword: "product_definition_formation_with_specified_source",
                params: vec![
                    Param::Str("".into()),
                    Param::Str("".into()),
                    Param::Reference(60),
                    Param::Enumeration("made"),
                ]
                .into(),
            },
            Entity {
                id: 62,
                keyword: "product_definition_with_associated_documents",
                params: vec![
                    Param::Str("".into()),
                    Param::Str("".into()),
                    Param::Reference(61),
                    Param::Unset,
                    Param::List(vec![Param::Reference(49)].into()),
                ]
                .into(),
            },
            Entity {
                id: 63,
                keyword: "product_definition_shape",
                params: vec![
                    Param::Str("".into()),
                    Param::Str("".into()),
                    Param::Reference(62),
                ]
                .into(),
            },
            Entity {
                id: 64,
                keyword: "shape_definition_representation",
                params: vec![Param::Reference(63), Param::Reference(71)].into(),
            },
            // Child chain, CC-design spellings.
            Entity {
                id: 80,
                keyword: "product",
                params: vec![
                    Param::Str("child".into()),
                    Param::Str("".into()),
                    Param::List(vec![].into()),
                ]
                .into(),
            },
            Entity {
                id: 81,
                keyword: "product_definition_formation_with_specified_source",
                params: vec![
                    Param::Str("".into()),
                    Param::Str("".into()),
                    Param::Reference(80),
                    Param::Enumeration("made"),
                ]
                .into(),
            },
            Entity {
                id: 82,
                keyword: "product_definition_with_associated_documents",
                params: vec![
                    Param::Str("".into()),
                    Param::Str("".into()),
                    Param::Reference(81),
                    Param::Unset,
                    Param::List(vec![Param::Reference(49)].into()),
                ]
                .into(),
            },
            Entity {
                id: 83,
                keyword: "product_definition_shape",
                params: vec![
                    Param::Str("".into()),
                    Param::Str("".into()),
                    Param::Reference(82),
                ]
                .into(),
            },
            Entity {
                id: 84,
                keyword: "shape_definition_representation",
                params: vec![Param::Reference(83), Param::Reference(70)].into(),
            },
            Entity {
                id: 49,
                keyword: "document",
                params: vec![
                    Param::Str("drawing".into()),
                    Param::Str("".into()),
                    Param::Unset,
                ]
                .into(),
            },
            // Geometry: child frame + one point; parent frames.
            pt(100, 0.0, 0.0, 0.0),
            pt(101, 1.0, 1.0, 1.0),
            dir(102, 0.0, 0.0, 1.0),
            dir(103, 1.0, 0.0, 0.0),
            placement(104, 100, 102, 103),
            pt(50, 10.0, 0.0, 0.0),
            pt(51, 0.0, 0.0, 0.0),
            dir(54, 0.0, 0.0, 1.0),
            dir(55, 1.0, 0.0, 0.0),
            placement(56, 51, 54, 55),
            placement(57, 50, 54, 55),
            // Shape representations: child items include a point and a
            // solid; parent items are the two placements.
            Entity {
                id: 70,
                keyword: "shape_representation",
                params: vec![
                    Param::Str("".into()),
                    Param::List(
                        vec![
                            Param::Reference(104),
                            Param::Reference(101),
                            Param::Reference(110),
                        ]
                        .into(),
                    ),
                    Param::Unset,
                ]
                .into(),
            },
            Entity {
                id: 110,
                keyword: "manifold_solid_brep",
                params: vec![Param::Str("".into()), Param::Reference(111)].into(),
            },
            Entity {
                id: 111,
                keyword: "closed_shell",
                params: vec![Param::Str("".into()), Param::List(vec![].into())].into(),
            },
            Entity {
                id: 71,
                keyword: "shape_representation",
                params: vec![
                    Param::Str("".into()),
                    Param::List(vec![Param::Reference(56), Param::Reference(57)].into()),
                    Param::Unset,
                ]
                .into(),
            },
        ];
        let file = parse(&entities);

        assert_eq!(file.assembly().occurrences.len(), 1);
        assert_eq!(file.assembly_root(), Some(62));
        let child = file.product_of_definition(82).expect("child chain");
        assert_eq!(child.name.as_str(), "child");
        assert_eq!(file.definition_solids(82), vec![110]);
        let bodies = file
            .instantiated_bodies(&ocad_math::Tolerances::spike())
            .expect("instantiate");
        assert_eq!(bodies.len(), 1);
    }

    /// Some writers point an occurrence's relating side at the
    /// PRODUCT_DEFINITION_SHAPE wrapper instead of the definition itself;
    /// resolution goes through the shape record, and so does the occurrence
    /// tree (the corpus's bug25167).
    #[test]
    fn occurrence_pointing_at_a_shape_record_resolves_its_definition() {
        let product = |id, name: &str| Entity {
            id,
            keyword: "product",
            params: vec![
                Param::Str(name.into()),
                Param::Str("".into()),
                Param::List(vec![].into()),
            ]
            .into(),
        };
        let formation = |id, product| Entity {
            id,
            keyword: "product_definition_formation",
            params: vec![
                Param::Str("".into()),
                Param::Str("".into()),
                Param::Reference(product),
            ]
            .into(),
        };
        let definition = |id, formation| Entity {
            id,
            keyword: "product_definition",
            params: vec![
                Param::Str("".into()),
                Param::Str("".into()),
                Param::Reference(formation),
                Param::Unset,
            ]
            .into(),
        };
        let shape = |id, definition| Entity {
            id,
            keyword: "product_definition_shape",
            params: vec![
                Param::Str("".into()),
                Param::Str("".into()),
                Param::Reference(definition),
            ]
            .into(),
        };
        let entities = vec![
            product(60, "parent"),
            formation(61, 60),
            definition(62, 61),
            shape(63, 62),
            product(80, "child"),
            formation(81, 80),
            definition(82, 81),
            shape(83, 82),
            Entity {
                id: 90,
                keyword: "next_assembly_usage_occurrence",
                params: vec![
                    Param::Str("n1".into()),
                    Param::Str("".into()),
                    Param::Str("".into()),
                    Param::Reference(63),
                    Param::Reference(82),
                    Param::Unset,
                ]
                .into(),
            },
        ];
        let file = parse(&entities);
        assert_eq!(file.assembly().occurrences.len(), 1);
        let occurrence = &file.assembly().occurrences[0];
        assert_eq!(occurrence.parent_definition, 62);
        assert_eq!(occurrence.child_definition, 82);
        assert_eq!(file.assembly_root(), Some(62));
    }

    /// Two product definitions can share one formation and product; the
    /// second definition keeps its own shape representation instead of
    /// overwriting the first, and a product without any definition is
    /// ignored.
    #[test]
    fn shared_formation_definitions_and_dangling_products() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=PRODUCT('','shared','',());\n\
#2=PRODUCT_DEFINITION_FORMATION('','',#1);\n\
#3=PRODUCT_DEFINITION('child','',#2,$);\n\
#4=PRODUCT_DEFINITION('root','',#2,$);\n\
#5=PRODUCT('','dangling','',());\n\
#6=PRODUCT_DEFINITION_SHAPE('','',#3);\n\
#7=PRODUCT_DEFINITION_SHAPE('','',#4);\n\
#8=CARTESIAN_POINT('',(0.,0.,0.));\n\
#9=DIRECTION('',(0.,0.,1.));\n\
#10=DIRECTION('',(1.,0.,0.));\n\
#11=AXIS2_PLACEMENT_3D('',#8,#9,#10);\n\
#12=PLANE('',#11);\n\
#13=ADVANCED_FACE('',(),#12,.T.);\n\
#14=OPEN_SHELL('',(#13));\n\
#15=SHELL_BASED_SURFACE_MODEL('',(#14));\n\
#16=SHAPE_REPRESENTATION('child',(#15),$);\n\
#17=SHAPE_REPRESENTATION('root',(#11),$);\n\
#18=SHAPE_DEFINITION_REPRESENTATION(#6,#16);\n\
#19=SHAPE_DEFINITION_REPRESENTATION(#7,#17);\n\
#20=NEXT_ASSEMBLY_USAGE_OCCURRENCE('1','turbine_1','',#4,#3,$);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let mut driver = crate::parser::Driver::new();
        let mut mapper = GeometryMapper::new();
        driver.feed(text.as_bytes(), &mut mapper).unwrap();
        driver.finish(&mut mapper).unwrap();
        let file = mapper.finalize().unwrap();

        assert_eq!(file.assembly_root(), Some(4));
        assert_eq!(file.assembly().products.len(), 2);
        let child = file.product_of_definition(3).expect("child definition");
        assert_eq!((child.name.as_str(), child.shape_rep), ("shared", Some(16)));
        let root = file.product_of_definition(4).expect("root definition");
        assert_eq!((root.name.as_str(), root.shape_rep), ("shared", Some(17)));
        let tolerances = ocad_math::Tolerances::spike();
        assert_eq!(file.definition_bodies(3, &tolerances).unwrap().len(), 1);
        assert!(file.definition_bodies(4, &tolerances).unwrap().is_empty());
        assert_eq!(file.instantiated_bodies(&tolerances).unwrap().len(), 1);
        let tree = crate::assembly_tree::assembly_product_tree(&file, &tolerances)
            .unwrap()
            .expect("assembly tree");
        assert_eq!(tree.name, "shared");
        assert_eq!(tree.children.len(), 1);
        assert_eq!(tree.children[0].child.name, "shared");
        assert_eq!(tree.children[0].child.parts.len(), 1);
    }
    #[test]
    fn transformed_bounds_exclude_the_local_origin() {
        let identity = Rigid3::identity();
        let (lo, hi) =
            identity.transform_bounds(&Point3::new(1.0, 2.0, 3.0), &Point3::new(2.0, 4.0, 5.0));
        assert!((lo - Point3::new(1.0, 2.0, 3.0)).norm() < 1e-12);
        assert!((hi - Point3::new(2.0, 4.0, 5.0)).norm() < 1e-12);
        let moved = Rigid3 {
            rotation: identity.rotation,
            translation: Vector3::new(10.0, -1.0, 2.0),
        };
        let (lo, hi) =
            moved.transform_bounds(&Point3::new(1.0, 2.0, 3.0), &Point3::new(2.0, 4.0, 5.0));
        assert!((lo - Point3::new(11.0, 1.0, 5.0)).norm() < 1e-12);
        assert!((hi - Point3::new(12.0, 3.0, 7.0)).norm() < 1e-12);
    }
    #[test]
    fn assembly_component_usage_records_extract() {
        let file = crate::test_support::parse_text(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('AUTOMOTIVE_DESIGN'));ENDSEC;\nDATA;\n\
#1=PRODUCT_DEFINITION('p','',#2,#3);\n\
#2=PRODUCT_DEFINITION_FORMATION('','',#4);\n\
#4=PRODUCT('p','p','',(#3));\n\
#3=APPLICATION_CONTEXT('x');\n\
#5=PRODUCT_DEFINITION('c','',#6,#3);\n\
#6=PRODUCT_DEFINITION_FORMATION('','',#7);\n\
#7=PRODUCT('c','c','',(#3));\n\
#10=ASSEMBLY_COMPONENT_USAGE('id','name','desc',#1,#5,'designator');\n\
#11=QUANTIFIED_ASSEMBLY_COMPONENT_USAGE('qid','qname','qdesc',#1,#5,'qref',#15);\n\
#15=MEASURE_WITH_UNIT(2.,#9);\n\
#12=SPECIFIED_HIGHER_USAGE_OCCURRENCE('hid','hname','hdesc',#1,#5,'href',#10,#13);\n\
#13=NEXT_ASSEMBLY_USAGE_OCCURRENCE('nid','nname','ndesc',#1,#5,'nref');\n\
#14=ASSEMBLY_COMPONENT_USAGE_SUBSTITUTE('sub','def',#10,#12);\n\
#9=PLANE_ANGLE_UNIT();\n\
ENDSEC;\nEND-ISO-10303-21;\n",
        );
        let assembly = file.assembly();
        assert_eq!(assembly.component_usages.len(), 3);
        let usage = &assembly.component_usages[0];
        assert_eq!(usage.keyword, "assembly_component_usage");
        assert_eq!(usage.identifier.as_deref(), Some("id"));
        assert_eq!(usage.name.as_deref(), Some("name"));
        assert_eq!(usage.description.as_deref(), Some("desc"));
        assert_eq!(usage.relating_definition, Some(1));
        assert_eq!(usage.related_definition, Some(5));
        assert_eq!(usage.reference_designator.as_deref(), Some("designator"));
        let quantified = &assembly.component_usages[1];
        assert_eq!(quantified.keyword, "quantified_assembly_component_usage");
        assert_eq!(quantified.quantity, Some(15));
        assert_eq!(quantified.quantity_kind, None);
        let higher = &assembly.component_usages[2];
        assert_eq!(higher.keyword, "specified_higher_usage_occurrence");
        assert_eq!(higher.upper_usage, Some(10));
        assert_eq!(higher.next_usage, Some(13));
        assert_eq!(assembly.component_usage_substitutes.len(), 1);
        let substitute = &assembly.component_usage_substitutes[0];
        assert_eq!(substitute.name.as_deref(), Some("sub"));
        assert_eq!(substitute.definition.as_deref(), Some("def"));
        assert_eq!(substitute.base, Some(10));
        assert_eq!(substitute.substitute, Some(12));
    }
}
