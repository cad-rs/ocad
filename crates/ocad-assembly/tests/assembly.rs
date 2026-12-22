//! Integration tests for the assembly structure and its traversal queries.
#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use nalgebra::{Matrix3, Point3, Vector3};
use ocad_assembly::{Assembly, AssemblyError, Bounds, DefinitionId, InstanceId, Metadata, Parent};
use ocad_build::prim::box_solid;
use ocad_math::Similarity3;

fn translation(x: f64, y: f64, z: f64) -> Similarity3 {
    Similarity3::new(Matrix3::identity(), Vector3::new(x, y, z), 1.0)
}

fn rotation_z(angle: f64) -> Matrix3<f64> {
    let (s, c) = (angle.sin(), angle.cos());
    Matrix3::new(c, -s, 0.0, s, c, 0.0, 0.0, 0.0, 1.0)
}

fn unit_box() -> ocad_brep::Body {
    box_solid([0.0, 0.0, 0.0], 1.0, 1.0, 1.0).unwrap()
}

fn unit_bounds() -> Bounds {
    Bounds::new(Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 1.0, 1.0))
}

#[test]
fn shared_prototype_instances_do_not_copy_geometry() {
    let mut assembly = Assembly::new("bearing");
    let ball = assembly
        .add_part(Metadata::named("ball").with_number("B-01"))
        .unwrap();
    assembly.set_part_geometry(ball, unit_box()).unwrap();
    assembly.set_part_bounds(ball, unit_bounds()).unwrap();

    let first = assembly
        .place(Parent::Root, ball, translation(1.0, 0.0, 0.0))
        .unwrap();
    let second = assembly
        .place(Parent::Root, ball, translation(0.0, 2.0, 0.0))
        .unwrap();
    assert_ne!(first, second);

    let placed = assembly.placed_parts().unwrap();
    assert_eq!(placed.len(), 2);
    assert_eq!(placed[0].definition, ball);
    assert_eq!(placed[1].definition, ball);
    let first_body = assembly.definition(ball).unwrap().geometry().unwrap();
    let second_body = assembly
        .definition(placed[1].definition)
        .unwrap()
        .geometry()
        .unwrap();
    assert!(std::ptr::eq(first_body, second_body));
    assert_eq!(
        assembly.instance(first).unwrap().transform().translation.x,
        1.0
    );
    assert_eq!(
        assembly.instance(second).unwrap().transform().translation.y,
        2.0
    );
}

#[test]
fn nested_subassembly_composes_transforms_iteratively() {
    let mut assembly = Assembly::new("nested");
    let part = assembly.add_part(Metadata::named("bolt")).unwrap();
    assembly.set_part_bounds(part, unit_bounds()).unwrap();
    let sub = assembly.add_subassembly(Metadata::named("stage")).unwrap();
    let child_transform = Similarity3::new(
        rotation_z(std::f64::consts::FRAC_PI_2),
        Vector3::new(1.0, 0.0, 0.0),
        1.0,
    );
    let child = assembly
        .place(Parent::Definition(sub), part, child_transform)
        .unwrap();
    let root_transform = translation(10.0, 0.0, 0.0);
    let sub_instance = assembly.place(Parent::Root, sub, root_transform).unwrap();

    let world = assembly.world_transform(&[sub_instance, child]).unwrap();
    let p = world.apply_point(Point3::new(1.0, 0.0, 0.0));
    assert!((p - Point3::new(11.0, 1.0, 0.0)).norm() < 1e-12);

    let placed = assembly.placed_parts().unwrap();
    assert_eq!(placed.len(), 1);
    assert_eq!(placed[0].path, vec![sub_instance, child]);
    assert_eq!(placed[0].definition, part);
    let origin = placed[0].world.apply_point(Point3::origin());
    assert!((origin - Point3::new(11.0, 0.0, 0.0)).norm() < 1e-12);

    let bounds = assembly.world_bounds().unwrap().expect("bounds");
    assert!((bounds.min - Point3::new(10.0, 0.0, 0.0)).norm() < 1e-12);
    assert!((bounds.max - Point3::new(11.0, 1.0, 1.0)).norm() < 1e-12);
}

#[test]
fn shared_subassembly_expands_per_occurrence_without_extra_rows() {
    let mut assembly = Assembly::new("two-stages");
    let part = assembly.add_part(Metadata::named("pin")).unwrap();
    let sub = assembly.add_subassembly(Metadata::named("stage")).unwrap();
    let child = assembly
        .place(Parent::Definition(sub), part, Similarity3::identity())
        .unwrap();
    let first = assembly
        .place(Parent::Root, sub, translation(2.0, 0.0, 0.0))
        .unwrap();
    let second = assembly
        .place(Parent::Root, sub, translation(5.0, 0.0, 0.0))
        .unwrap();

    assert_eq!(assembly.definition_count(), 2);
    assert_eq!(assembly.instance_count(), 3);
    let placed = assembly.placed_parts().unwrap();
    assert_eq!(placed.len(), 2);
    assert_eq!(placed[0].path, vec![first, child]);
    assert_eq!(placed[1].path, vec![second, child]);
    assert_eq!(placed[0].world.translation.x, 2.0);
    assert_eq!(placed[1].world.translation.x, 5.0);
}

#[test]
fn visit_placed_is_preorder_and_siblings_keep_insertion_order() {
    let mut assembly = Assembly::new("order");
    let leaf = assembly.add_part(Metadata::named("leaf")).unwrap();
    let inner = assembly.add_subassembly(Metadata::named("inner")).unwrap();
    let outer = assembly.add_subassembly(Metadata::named("outer")).unwrap();
    let leaf_inner_a = assembly
        .place(Parent::Definition(inner), leaf, Similarity3::identity())
        .unwrap();
    let leaf_inner_b = assembly
        .place(Parent::Definition(inner), leaf, Similarity3::identity())
        .unwrap();
    let inner_in_outer = assembly
        .place(Parent::Definition(outer), inner, Similarity3::identity())
        .unwrap();
    let outer_root = assembly
        .place(Parent::Root, outer, Similarity3::identity())
        .unwrap();
    let leaf_root = assembly
        .place(Parent::Root, leaf, Similarity3::identity())
        .unwrap();

    let mut seen = Vec::new();
    assembly
        .visit_placed(|placed| seen.push((placed.id, placed.path.to_vec())))
        .unwrap();
    assert_eq!(
        seen,
        vec![
            (outer_root, vec![outer_root]),
            (inner_in_outer, vec![outer_root, inner_in_outer]),
            (leaf_inner_a, vec![outer_root, inner_in_outer, leaf_inner_a]),
            (leaf_inner_b, vec![outer_root, inner_in_outer, leaf_inner_b]),
            (leaf_root, vec![leaf_root]),
        ]
    );
}

#[test]
fn cycles_and_invalid_parents_are_refused_before_mutation() {
    let mut assembly = Assembly::new("cycles");
    let part = assembly.add_part(Metadata::named("part")).unwrap();
    let a = assembly.add_subassembly(Metadata::named("a")).unwrap();
    let b = assembly.add_subassembly(Metadata::named("b")).unwrap();
    let c = assembly.add_subassembly(Metadata::named("c")).unwrap();

    assert_eq!(
        assembly.place(Parent::Definition(a), a, Similarity3::identity()),
        Err(AssemblyError::Cycle {
            container: a,
            definition: a
        })
    );
    let a_in_b = assembly
        .place(Parent::Definition(b), a, Similarity3::identity())
        .unwrap();
    let _ = a_in_b;
    assert_eq!(
        assembly.place(Parent::Definition(a), b, Similarity3::identity()),
        Err(AssemblyError::Cycle {
            container: a,
            definition: b
        })
    );
    let c_in_a = assembly
        .place(Parent::Definition(a), c, Similarity3::identity())
        .unwrap();
    assert_eq!(
        assembly.place(Parent::Definition(c), b, Similarity3::identity()),
        Err(AssemblyError::Cycle {
            container: c,
            definition: b
        })
    );
    let instances_before = assembly.instance_count();
    assert_eq!(
        assembly.place(Parent::Definition(part), part, Similarity3::identity()),
        Err(AssemblyError::NotSubassembly(part))
    );
    assert_eq!(assembly.instance_count(), instances_before);
    assert_eq!(c_in_a, InstanceId(1));
    assert_eq!(
        assembly.place(Parent::Root, DefinitionId(999), Similarity3::identity()),
        Err(AssemblyError::UnknownDefinition(DefinitionId(999)))
    );
}

#[test]
fn metadata_and_visibility_live_on_definitions_and_occurrences() {
    let mut assembly = Assembly::new("metadata");
    let metadata = Metadata::named("housing")
        .with_number("P-42")
        .with_description("cast housing")
        .with_colour([0.25, 0.5, 0.75]);
    let part = assembly.add_part(metadata.clone()).unwrap();
    let occurrence = assembly
        .place_with_metadata(
            Parent::Root,
            part,
            Similarity3::identity(),
            Metadata::named("housing_1").with_number("I-1"),
        )
        .unwrap();
    assert_eq!(assembly.definition(part).unwrap().metadata(), &metadata);
    let instance_metadata = assembly.instance(occurrence).unwrap().metadata().unwrap();
    assert_eq!(instance_metadata.name, "housing_1");
    assert_eq!(instance_metadata.number.as_deref(), Some("I-1"));
    assert!(assembly.instance(occurrence).unwrap().visible());
    assembly.set_instance_visible(occurrence, false).unwrap();
    assert!(!assembly.instance(occurrence).unwrap().visible());
    assembly.set_instance_metadata(occurrence, None).unwrap();
    assert!(assembly.instance(occurrence).unwrap().metadata().is_none());
}

#[test]
fn geometry_and_bounds_are_loaded_on_demand_per_part() {
    let mut assembly = Assembly::new("lazy");
    let part = assembly.add_part(Metadata::named("part")).unwrap();
    assert!(assembly.part_geometry(part).unwrap().is_none());
    assert!(assembly.part_bounds(part).unwrap().is_none());
    assembly.set_part_geometry(part, unit_box()).unwrap();
    assert!(assembly.part_geometry(part).unwrap().is_some());
    assert_eq!(
        assembly.set_part_bounds(
            part,
            Bounds::new(Point3::new(1.0, 0.0, 0.0), Point3::new(0.0, 1.0, 0.0))
        ),
        Err(AssemblyError::InvalidBounds)
    );
    assembly.set_part_bounds(part, unit_bounds()).unwrap();
    assert_eq!(assembly.part_bounds(part).unwrap(), Some(unit_bounds()));

    let sub = assembly.add_subassembly(Metadata::named("sub")).unwrap();
    assert_eq!(
        assembly.part_geometry(sub).err(),
        Some(AssemblyError::NotPart(sub))
    );
    assert_eq!(
        assembly.set_part_bounds(sub, unit_bounds()),
        Err(AssemblyError::NotPart(sub))
    );
}

#[test]
fn world_bounds_are_conservative_under_rotation() {
    let mut assembly = Assembly::new("bounds");
    let part = assembly.add_part(Metadata::named("bar")).unwrap();
    assembly
        .set_part_bounds(
            part,
            Bounds::new(Point3::new(0.0, 0.0, 0.0), Point3::new(2.0, 1.0, 0.5)),
        )
        .unwrap();
    let rotated = Similarity3::new(
        rotation_z(std::f64::consts::FRAC_PI_2),
        Vector3::zeros(),
        1.0,
    );
    assembly.place(Parent::Root, part, rotated).unwrap();
    let bounds = assembly.world_bounds().unwrap().expect("bounds");
    assert!((bounds.min - Point3::new(-1.0, 0.0, 0.0)).norm() < 1e-12);
    assert!((bounds.max - Point3::new(0.0, 2.0, 0.5)).norm() < 1e-12);
}

#[test]
fn world_transform_rejects_inconsistent_paths() {
    let mut assembly = Assembly::new("paths");
    let part = assembly.add_part(Metadata::named("part")).unwrap();
    let sub_a = assembly.add_subassembly(Metadata::named("a")).unwrap();
    let sub_b = assembly.add_subassembly(Metadata::named("b")).unwrap();
    let child = assembly
        .place(Parent::Definition(sub_a), part, Similarity3::identity())
        .unwrap();
    let sub_b_instance = assembly
        .place(Parent::Root, sub_b, Similarity3::identity())
        .unwrap();

    assert_eq!(
        assembly.world_transform(&[]),
        Err(AssemblyError::InvalidPath)
    );
    assert_eq!(
        assembly.world_transform(&[child]),
        Err(AssemblyError::InvalidPath)
    );
    assert_eq!(
        assembly.world_transform(&[sub_b_instance, child]),
        Err(AssemblyError::InvalidPath)
    );
    assert_eq!(
        assembly.world_transform(&[InstanceId(99)]),
        Err(AssemblyError::UnknownInstance(InstanceId(99)))
    );
    assert_eq!(assembly.placed_parts().unwrap().len(), 0);
}

#[test]
fn deep_nesting_is_iterative_and_cycle_check_handles_long_chains() {
    const DEPTH: usize = 2000;
    let mut assembly = Assembly::new("deep");
    let leaf = assembly.add_part(Metadata::named("leaf")).unwrap();
    let mut chain = Vec::new();
    for index in 0..DEPTH {
        chain.push(
            assembly
                .add_subassembly(Metadata::named(format!("level_{index}")))
                .unwrap(),
        );
    }
    for index in 0..DEPTH - 1 {
        assembly
            .place(
                Parent::Definition(chain[index]),
                chain[index + 1],
                translation(1.0, 0.0, 0.0),
            )
            .unwrap();
    }
    let leaf_instance = assembly
        .place(
            Parent::Definition(chain[DEPTH - 1]),
            leaf,
            translation(2.0, 0.0, 0.0),
        )
        .unwrap();
    let root = assembly
        .place(Parent::Root, chain[0], Similarity3::identity())
        .unwrap();
    let placed = assembly.placed_parts().unwrap();
    assert_eq!(placed.len(), 1);
    assert_eq!(placed[0].path.len(), DEPTH + 1);
    assert_eq!(placed[0].path.first(), Some(&root));
    assert_eq!(placed[0].path.last(), Some(&leaf_instance));
    assert!((placed[0].world.translation.x - (DEPTH as f64 + 1.0)).abs() < 1e-12);
    let via_path = assembly.world_transform(&placed[0].path).unwrap();
    assert!((via_path.translation.x - placed[0].world.translation.x).abs() < 1e-12);

    assert_eq!(
        assembly.place(
            Parent::Definition(chain[DEPTH - 1]),
            chain[0],
            Similarity3::identity()
        ),
        Err(AssemblyError::Cycle {
            container: chain[DEPTH - 1],
            definition: chain[0]
        })
    );
}

#[test]
fn empty_assembly_has_no_placed_instances_or_bounds() {
    let mut assembly = Assembly::new("empty");
    assert_eq!(assembly.definition_count(), 0);
    assert_eq!(assembly.instance_count(), 0);
    let mut visits = 0usize;
    assembly
        .visit_placed(|_| {
            visits += 1;
        })
        .unwrap();
    assert_eq!(visits, 0);
    assert_eq!(assembly.placed_parts().unwrap(), Vec::new());
    assert_eq!(assembly.world_bounds().unwrap(), None);
    let part = assembly.add_part(Metadata::named("unused")).unwrap();
    assert!(assembly.part_geometry(part).unwrap().is_none());
    assert_eq!(assembly.world_bounds().unwrap(), None);
}

#[test]
fn set_instance_transform_updates_world_queries() {
    let mut assembly = Assembly::new("edit");
    let part = assembly.add_part(Metadata::named("part")).unwrap();
    let instance = assembly
        .place(Parent::Root, part, Similarity3::identity())
        .unwrap();
    assert_eq!(
        assembly.world_transform(&[instance]).unwrap().translation,
        Vector3::zeros()
    );
    assembly
        .set_instance_transform(instance, translation(3.0, 4.0, 5.0))
        .unwrap();
    assert_eq!(
        assembly.world_transform(&[instance]).unwrap().translation,
        Vector3::new(3.0, 4.0, 5.0)
    );
}

#[test]
fn scaled_placement_scales_points_and_bounds() {
    let mut assembly = Assembly::new("scaled");
    let part = assembly.add_part(Metadata::named("part")).unwrap();
    assembly.set_part_bounds(part, unit_bounds()).unwrap();
    let transform = Similarity3::new(
        rotation_z(std::f64::consts::FRAC_PI_2),
        Vector3::new(5.0, 0.0, 0.0),
        2.0,
    );
    let instance = assembly.place(Parent::Root, part, transform).unwrap();
    let world = assembly.world_transform(&[instance]).unwrap();
    let p = world.apply_point(Point3::new(1.0, 0.0, 0.0));
    assert!((p - Point3::new(5.0, 2.0, 0.0)).norm() < 1e-12);
    let bounds = assembly.world_bounds().unwrap().expect("bounds");
    assert!((bounds.min - Point3::new(3.0, 0.0, 0.0)).norm() < 1e-12);
    assert!((bounds.max - Point3::new(5.0, 2.0, 2.0)).norm() < 1e-12);
}

#[test]
fn nested_scaled_transforms_compose() {
    let mut assembly = Assembly::new("nested-scale");
    let part = assembly.add_part(Metadata::named("part")).unwrap();
    let sub = assembly.add_subassembly(Metadata::named("stage")).unwrap();
    let child = assembly
        .place(
            Parent::Definition(sub),
            part,
            Similarity3::new(Matrix3::identity(), Vector3::new(1.0, 0.0, 0.0), 2.0),
        )
        .unwrap();
    let root = assembly
        .place(
            Parent::Root,
            sub,
            Similarity3::new(Matrix3::identity(), Vector3::new(0.0, 0.0, 0.0), 3.0),
        )
        .unwrap();
    let world = assembly.world_transform(&[root, child]).unwrap();
    assert!((world.scale - 6.0).abs() < 1e-12);
    let p = world.apply_point(Point3::new(1.0, 0.0, 0.0));
    assert!((p - Point3::new(9.0, 0.0, 0.0)).norm() < 1e-12);
}
