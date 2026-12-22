//! Integration tests for stable-id editing and removal in an assembly.

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use nalgebra::{Matrix3, Point3, Vector3};
use ocad_assembly::{
    Assembly, AssemblyError, Bounds, DefinitionId, IndexUpdate, InstanceId, Metadata, Parent,
    SpatialIndex,
};
use ocad_math::Similarity3;

fn translation(x: f64, y: f64, z: f64) -> Similarity3 {
    Similarity3::new(Matrix3::identity(), Vector3::new(x, y, z), 1.0)
}

fn unit_box_bounds() -> Bounds {
    Bounds::new(Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 1.0, 1.0))
}

#[test]
fn removed_instance_id_is_retired_and_sibling_order_is_preserved() {
    let mut assembly = Assembly::new("remove-instance");
    let part = assembly.add_part(Metadata::named("part")).unwrap();
    let first = assembly
        .place(Parent::Root, part, translation(0.0, 0.0, 0.0))
        .unwrap();
    let middle = assembly
        .place(Parent::Root, part, translation(1.0, 0.0, 0.0))
        .unwrap();
    let last = assembly
        .place(Parent::Root, part, translation(2.0, 0.0, 0.0))
        .unwrap();

    assembly.remove_instance(middle).unwrap();
    assert_eq!(assembly.instance_count(), 2);
    assert_eq!(assembly.root_instances(), &[first, last]);
    assert_eq!(
        assembly.instance(middle).err(),
        Some(AssemblyError::UnknownInstance(middle))
    );
    assert_eq!(
        assembly.remove_instance(middle),
        Err(AssemblyError::UnknownInstance(middle))
    );
    assert_eq!(
        assembly.world_transform(&[middle]),
        Err(AssemblyError::UnknownInstance(middle))
    );
    assert_eq!(
        assembly.world_transform(&[last]).unwrap().translation.x,
        2.0
    );

    let next = assembly
        .place(Parent::Root, part, translation(3.0, 0.0, 0.0))
        .unwrap();
    assert_eq!(next, InstanceId(3), "removed ids are never reused");
    assert_eq!(assembly.root_instances(), &[first, last, next]);
    let visited: Vec<InstanceId> = assembly
        .placed_parts()
        .unwrap()
        .into_iter()
        .map(|placed| placed.path[0])
        .collect();
    assert_eq!(visited, vec![first, last, next]);
}

#[test]
fn removing_shared_subassembly_occurrence_keeps_definition_and_siblings() {
    let mut assembly = Assembly::new("shared-remove");
    let part = assembly.add_part(Metadata::named("pin")).unwrap();
    assembly.set_part_bounds(part, unit_box_bounds()).unwrap();
    let sub = assembly.add_subassembly(Metadata::named("stage")).unwrap();
    let child = assembly
        .place(Parent::Definition(sub), part, Similarity3::identity())
        .unwrap();
    let first = assembly
        .place(Parent::Root, sub, translation(5.0, 0.0, 0.0))
        .unwrap();
    let second = assembly
        .place(Parent::Root, sub, translation(10.0, 0.0, 0.0))
        .unwrap();

    assembly.remove_instance(first).unwrap();
    assert_eq!(assembly.definition_count(), 2);
    assert!(assembly.definition(sub).is_ok());
    assert_eq!(assembly.children(sub).unwrap(), &[child]);
    let placed = assembly.placed_parts().unwrap();
    assert_eq!(placed.len(), 1);
    assert_eq!(placed[0].path, vec![second, child]);
    assert_eq!(placed[0].world.translation.x, 10.0);
}

#[test]
fn remove_definition_requires_no_live_references_and_cleans_owned_children() {
    let mut assembly = Assembly::new("remove-definition");
    let part = assembly.add_part(Metadata::named("part")).unwrap();
    let sub = assembly.add_subassembly(Metadata::named("sub")).unwrap();
    let child = assembly
        .place(Parent::Definition(sub), part, Similarity3::identity())
        .unwrap();
    let root_sub = assembly
        .place(Parent::Root, sub, Similarity3::identity())
        .unwrap();
    assert_eq!(
        assembly.remove_definition(part),
        Err(AssemblyError::DefinitionInUse(part))
    );
    assert_eq!(
        assembly.remove_definition(sub),
        Err(AssemblyError::DefinitionInUse(sub))
    );

    assembly.remove_instance(root_sub).unwrap();
    assert_eq!(assembly.instance_count(), 1);
    assembly.remove_definition(sub).unwrap();
    assert_eq!(
        assembly.definition(sub).err(),
        Some(AssemblyError::UnknownDefinition(sub))
    );
    assert_eq!(
        assembly.instance(child).err(),
        Some(AssemblyError::UnknownInstance(child))
    );
    assert_eq!(assembly.instance_count(), 0);
    assert_eq!(assembly.definition_count(), 1);
    assert!(assembly.definition(part).is_ok());

    let next_definition = assembly.add_part(Metadata::named("next")).unwrap();
    assert_eq!(next_definition, DefinitionId(2), "ids are never reused");
    assert_eq!(assembly.remove_definition(next_definition).unwrap(), ());
    assert_eq!(assembly.definition_count(), 1);
}

#[test]
fn removal_of_an_owned_child_only_drops_that_occurrence() {
    let mut assembly = Assembly::new("child-remove");
    let part = assembly.add_part(Metadata::named("part")).unwrap();
    let sub = assembly.add_subassembly(Metadata::named("sub")).unwrap();
    let child = assembly
        .place(Parent::Definition(sub), part, Similarity3::identity())
        .unwrap();
    assembly.remove_instance(child).unwrap();
    assert_eq!(assembly.children(sub).unwrap(), &[]);
    assert_eq!(
        assembly.instance(child).err(),
        Some(AssemblyError::UnknownInstance(child))
    );
    assert_eq!(assembly.definition_count(), 2);
    assert!(assembly.definition(part).is_ok());
}

#[test]
fn metadata_editing_and_body_clearing_work_on_live_definitions() {
    let mut assembly = Assembly::new("metadata-edit");
    let part = assembly.add_part(Metadata::named("old")).unwrap();
    assembly.set_part_bodies(part, Vec::new()).unwrap();
    assembly
        .set_definition_metadata(
            part,
            Metadata::named("new")
                .with_number("P-7")
                .with_colour([0.1, 0.2, 0.3]),
        )
        .unwrap();
    let metadata = assembly.definition(part).unwrap().metadata();
    assert_eq!(metadata.name, "new");
    assert_eq!(metadata.number.as_deref(), Some("P-7"));
    assert_eq!(metadata.colour, Some([0.1, 0.2, 0.3]));
    assembly.clear_part_bodies(part).unwrap();
    assert!(assembly.part_bodies(part).unwrap().is_none());
    let sub = assembly.add_subassembly(Metadata::named("sub")).unwrap();
    assert_eq!(
        assembly.clear_part_bodies(sub),
        Err(AssemblyError::NotPart(sub))
    );
}

#[test]
fn spatial_index_update_rebuilds_after_instance_removal() {
    let mut assembly = Assembly::new("remove-index");
    let part = assembly.add_part(Metadata::named("box")).unwrap();
    assembly.set_part_bounds(part, unit_box_bounds()).unwrap();
    let a = assembly
        .place(Parent::Root, part, translation(0.0, 0.0, 0.0))
        .unwrap();
    let b = assembly
        .place(Parent::Root, part, translation(5.0, 0.0, 0.0))
        .unwrap();
    let c = assembly
        .place(Parent::Root, part, translation(10.0, 0.0, 0.0))
        .unwrap();
    let mut index = SpatialIndex::build(&assembly).unwrap();
    assert_eq!(index.len(), 3);
    assert_eq!(index.update(&assembly).unwrap(), IndexUpdate::UpToDate);

    assembly.remove_instance(b).unwrap();
    assert_eq!(index.update(&assembly).unwrap(), IndexUpdate::Rebuilt);
    assert_eq!(index.len(), 2);
    assert_eq!(index.instance(0).unwrap().path, &[a]);
    assert_eq!(index.instance(1).unwrap().path, &[c]);
    let old_probe = Bounds::new(Point3::new(4.5, 0.0, 0.0), Point3::new(5.5, 1.0, 1.0));
    assert!(index.query_bounds(&old_probe).is_empty());
    let fresh = SpatialIndex::build(&assembly).unwrap();
    assert_eq!(index.bounds(), fresh.bounds());
    let probe = Bounds::new(Point3::new(9.5, 0.0, 0.0), Point3::new(10.5, 1.0, 1.0));
    assert_eq!(index.query_bounds(&probe), fresh.query_bounds(&probe));
    assert_eq!(index.query_bounds(&probe), vec![1]);
}

#[test]
fn reorder_and_reparent_preserve_ids_and_update_paths() {
    let mut assembly = Assembly::new("reorder");
    let part = assembly.add_part(Metadata::named("part")).unwrap();
    assembly.set_part_bounds(part, unit_box_bounds()).unwrap();
    let sub = assembly.add_subassembly(Metadata::named("sub")).unwrap();
    let child = assembly
        .place(Parent::Definition(sub), part, Similarity3::identity())
        .unwrap();
    let a = assembly
        .place(Parent::Root, part, translation(0.0, 0.0, 0.0))
        .unwrap();
    let b = assembly
        .place(Parent::Root, sub, translation(5.0, 0.0, 0.0))
        .unwrap();
    let c = assembly
        .place(Parent::Root, part, translation(10.0, 0.0, 0.0))
        .unwrap();
    let mut index = SpatialIndex::build(&assembly).unwrap();

    assembly.reorder_instance(c, 0).unwrap();
    assert_eq!(assembly.root_instances(), &[c, a, b]);
    assert_eq!(assembly.instance(c).unwrap().parent(), Parent::Root);

    assembly
        .reparent_instance(a, Parent::Definition(sub))
        .unwrap();
    assert_eq!(assembly.root_instances(), &[c, b]);
    assert_eq!(assembly.children(sub).unwrap(), &[child, a]);
    assert_eq!(
        assembly.instance(a).unwrap().parent(),
        Parent::Definition(sub)
    );
    let placed = assembly.placed_parts().unwrap();
    assert_eq!(placed.len(), 3);
    assert_eq!(placed[0].path, vec![c]);
    assert_eq!(placed[1].path, vec![b, child]);
    assert_eq!(placed[2].path, vec![b, a]);
    assert_eq!(
        assembly.world_transform(&[b, a]).unwrap().translation.x,
        5.0
    );
    assert_eq!(index.update(&assembly).unwrap(), IndexUpdate::Rebuilt);
    let fresh = SpatialIndex::build(&assembly).unwrap();
    assert_eq!(index.bounds(), fresh.bounds());

    assert_eq!(
        assembly
            .move_instance(a, Parent::Definition(sub), 0)
            .unwrap(),
        ()
    );
    assert_eq!(assembly.children(sub).unwrap(), &[a, child]);
    assert_eq!(
        assembly.reparent_instance(child, Parent::Definition(part)),
        Err(AssemblyError::NotSubassembly(part))
    );

    let mut cycle = Assembly::new("cycle-move");
    let inner = cycle.add_subassembly(Metadata::named("inner")).unwrap();
    let outer = cycle.add_subassembly(Metadata::named("outer")).unwrap();
    let occurrence = cycle
        .place(Parent::Definition(outer), inner, Similarity3::identity())
        .unwrap();
    assert_eq!(
        cycle.reparent_instance(occurrence, Parent::Definition(inner)),
        Err(AssemblyError::Cycle {
            container: inner,
            definition: inner
        })
    );
    assert_eq!(
        cycle.instance(occurrence).unwrap().parent(),
        Parent::Definition(outer)
    );
    assert_eq!(cycle.children(outer).unwrap(), &[occurrence]);
}

#[test]
fn compaction_reassigns_dense_ids_and_rewrites_every_link() {
    let mut assembly = Assembly::new("compact");
    let first = assembly.add_part(Metadata::named("first")).unwrap();
    assembly.set_part_bounds(first, unit_box_bounds()).unwrap();
    let unused = assembly.add_part(Metadata::named("unused")).unwrap();
    let second = assembly.add_part(Metadata::named("second")).unwrap();
    assembly.set_part_bounds(second, unit_box_bounds()).unwrap();
    let sub = assembly.add_subassembly(Metadata::named("sub")).unwrap();
    let root_a = assembly
        .place(Parent::Root, second, translation(0.0, 0.0, 0.0))
        .unwrap();
    let removed_instance = assembly
        .place(Parent::Root, first, translation(20.0, 0.0, 0.0))
        .unwrap();
    let child = assembly
        .place(Parent::Definition(sub), first, Similarity3::identity())
        .unwrap();
    let root_b = assembly
        .place(Parent::Root, sub, translation(5.0, 0.0, 0.0))
        .unwrap();
    assembly.remove_instance(removed_instance).unwrap();
    assembly.remove_definition(unused).unwrap();
    let mut index = SpatialIndex::build(&assembly).unwrap();

    let map = assembly.compact();
    assert!(!map.is_identity());
    assert_eq!(map.instance(removed_instance), None);
    assert_eq!(map.definition(unused), None);
    let new_first = map.definition(first).unwrap();
    let new_second = map.definition(second).unwrap();
    let new_sub = map.definition(sub).unwrap();
    let new_child = map.instance(child).unwrap();
    let new_root_a = map.instance(root_a).unwrap();
    let new_root_b = map.instance(root_b).unwrap();
    assert_eq!(assembly.definition_count(), 3);
    assert_eq!(assembly.instance_count(), 3);
    assert_eq!(new_first, DefinitionId(0));
    assert_eq!(new_second, DefinitionId(1));
    assert_eq!(new_sub, DefinitionId(2));
    assert_eq!(new_root_a, InstanceId(0));
    assert_eq!(new_child, InstanceId(1));
    assert_eq!(new_root_b, InstanceId(2));
    assert_eq!(
        assembly.instance(new_root_b).unwrap().parent(),
        Parent::Root
    );
    assert_eq!(
        assembly.instance(new_child).unwrap().parent(),
        Parent::Definition(new_sub)
    );
    assert_eq!(assembly.children(new_sub).unwrap(), &[new_child]);
    assert_eq!(assembly.root_instances(), &[new_root_a, new_root_b]);
    let placed = assembly.placed_parts().unwrap();
    assert_eq!(placed.len(), 2);
    assert_eq!(placed[0].definition, new_second);
    assert_eq!(placed[1].path, vec![new_root_b, new_child]);
    assert_eq!(placed[1].definition, new_first);
    assert_eq!(
        assembly
            .world_transform(&[new_root_b, new_child])
            .unwrap()
            .translation
            .x,
        5.0
    );
    assert_eq!(
        assembly.definition(new_second).unwrap().metadata().name,
        "second"
    );
    assert_eq!(assembly.definition(new_sub).unwrap().metadata().name, "sub");
    assert_eq!(index.update(&assembly).unwrap(), IndexUpdate::Rebuilt);
    let fresh = SpatialIndex::build(&assembly).unwrap();
    assert_eq!(index.bounds(), fresh.bounds());
    let probe = Bounds::new(Point3::new(5.2, 0.2, 0.2), Point3::new(5.8, 0.8, 0.8));
    assert_eq!(index.query_bounds(&probe), fresh.query_bounds(&probe));

    let next_def = assembly.add_part(Metadata::named("next")).unwrap();
    assert_eq!(next_def, DefinitionId(3));
    let next_inst = assembly
        .place(Parent::Root, next_def, translation(0.0, 0.0, 0.0))
        .unwrap();
    assert_eq!(next_inst, InstanceId(3));
    assert!(assembly.compact().is_identity());
}
