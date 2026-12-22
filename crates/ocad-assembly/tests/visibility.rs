//! Effective visibility, metadata resolution, and hidden-aware spatial index.

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use nalgebra::{Matrix3, Point3, Vector3};
use ocad_assembly::{
    Assembly, AssemblyError, Bounds, Frustum, FrustumPlane, IndexUpdate, Metadata, Parent,
    SpatialIndex,
};
use ocad_math::Similarity3;

fn translation(x: f64, y: f64, z: f64) -> Similarity3 {
    Similarity3::new(Matrix3::identity(), Vector3::new(x, y, z), 1.0)
}

fn unit_bounds() -> Bounds {
    Bounds::new(Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 1.0, 1.0))
}

#[test]
fn effective_visibility_ands_ancestors_and_keeps_local_flags() {
    let mut assembly = Assembly::new("visible");
    let part = assembly.add_part(Metadata::named("part")).unwrap();
    let sub = assembly.add_subassembly(Metadata::named("sub")).unwrap();
    let inner = assembly.add_subassembly(Metadata::named("inner")).unwrap();
    let inner_child = assembly
        .place(Parent::Definition(inner), part, Similarity3::identity())
        .unwrap();
    let inner_in_sub = assembly
        .place(Parent::Definition(sub), inner, Similarity3::identity())
        .unwrap();
    let sub_root = assembly
        .place(Parent::Root, sub, translation(2.0, 0.0, 0.0))
        .unwrap();
    let loose = assembly
        .place(Parent::Root, part, translation(10.0, 0.0, 0.0))
        .unwrap();

    let seen = |assembly: &Assembly| {
        let mut rows = Vec::new();
        assembly
            .visit_placed(|placed| rows.push((placed.id, placed.visible)))
            .unwrap();
        rows
    };
    assert_eq!(
        seen(&assembly),
        vec![
            (sub_root, true),
            (inner_in_sub, true),
            (inner_child, true),
            (loose, true)
        ]
    );

    assembly.set_instance_visible(sub_root, false).unwrap();
    assert_eq!(
        seen(&assembly),
        vec![
            (sub_root, false),
            (inner_in_sub, false),
            (inner_child, false),
            (loose, true)
        ]
    );
    assert!(assembly.instance(inner_in_sub).unwrap().visible());
    assert!(assembly.instance(inner_child).unwrap().visible());

    let placed = assembly.placed_parts().unwrap();
    assert_eq!(placed.len(), 2);
    assert!(!placed[0].visible);
    assert!(placed[1].visible);
    let visible = assembly.visible_parts().unwrap();
    assert_eq!(visible.len(), 1);
    assert_eq!(visible[0].path, vec![loose]);

    assembly.set_instance_visible(sub_root, true).unwrap();
    assembly.set_instance_visible(inner_in_sub, false).unwrap();
    assert_eq!(
        seen(&assembly),
        vec![
            (sub_root, true),
            (inner_in_sub, false),
            (inner_child, false),
            (loose, true)
        ]
    );
    assembly.set_instance_visible(inner_in_sub, true).unwrap();
    assembly.set_instance_visible(inner_child, false).unwrap();
    assert_eq!(
        seen(&assembly),
        vec![
            (sub_root, true),
            (inner_in_sub, true),
            (inner_child, false),
            (loose, true)
        ]
    );
}

#[test]
fn shared_subassembly_visibility_is_per_occurrence() {
    let mut assembly = Assembly::new("shared-visible");
    let part = assembly.add_part(Metadata::named("pin")).unwrap();
    let sub = assembly.add_subassembly(Metadata::named("stage")).unwrap();
    let child = assembly
        .place(Parent::Definition(sub), part, Similarity3::identity())
        .unwrap();
    let first = assembly
        .place(Parent::Root, sub, translation(0.0, 0.0, 0.0))
        .unwrap();
    let second = assembly
        .place(Parent::Root, sub, translation(5.0, 0.0, 0.0))
        .unwrap();

    assembly.set_instance_visible(first, false).unwrap();
    let visible = assembly.visible_parts().unwrap();
    assert_eq!(visible.len(), 1);
    assert_eq!(visible[0].path, vec![second, child]);
    assert_eq!(visible[0].world.translation.x, 5.0);
}

#[test]
fn effective_metadata_layers_occurrence_over_definition() {
    let mut assembly = Assembly::new("meta");
    let base = Metadata::named("housing")
        .with_number("P-1")
        .with_description("cast housing")
        .with_colour([0.2, 0.3, 0.4]);
    let part = assembly.add_part(base.clone()).unwrap();
    let occurrence = assembly
        .place_with_metadata(
            Parent::Root,
            part,
            Similarity3::identity(),
            Metadata::named("housing_1").with_colour([0.8, 0.1, 0.1]),
        )
        .unwrap();

    let effective = assembly.effective_metadata(&[occurrence]).unwrap();
    assert_eq!(effective.name, "housing_1");
    assert_eq!(effective.number.as_deref(), Some("P-1"));
    assert_eq!(effective.description, "cast housing");
    assert_eq!(effective.colour, Some([0.8, 0.1, 0.1]));

    let mut rows = Vec::new();
    assembly
        .visit_placed(|placed| rows.push(placed.effective_metadata()))
        .unwrap();
    assert_eq!(rows, vec![effective]);

    let blank = Metadata::default().with_number("I-9");
    assert_eq!(
        blank.overlay(&base),
        Metadata::named("housing")
            .with_number("I-9")
            .with_description("cast housing")
            .with_colour([0.2, 0.3, 0.4])
    );

    assert_eq!(
        assembly.effective_metadata(&[]),
        Err(AssemblyError::InvalidPath)
    );
    assert_eq!(
        assembly.effective_metadata(&[occurrence, occurrence]),
        Err(AssemblyError::InvalidPath)
    );
    assert_eq!(
        assembly.effective_metadata(&[ocad_assembly::InstanceId(99)]),
        Err(AssemblyError::UnknownInstance(ocad_assembly::InstanceId(
            99
        )))
    );
}

#[test]
fn ancestor_occurrence_colour_propagates_outermost_first() {
    let mut assembly = Assembly::new("inherit");
    let base = Metadata::named("housing")
        .with_number("P-1")
        .with_description("cast housing")
        .with_colour([0.2, 0.3, 0.4]);
    let part = assembly.add_part(base).unwrap();
    let sub = assembly.add_subassembly(Metadata::named("stage")).unwrap();
    let child = assembly
        .place_with_metadata(
            Parent::Definition(sub),
            part,
            Similarity3::identity(),
            Metadata::named("housing_1").with_colour([0.9, 0.8, 0.1]),
        )
        .unwrap();
    let root = assembly
        .place_with_metadata(
            Parent::Root,
            sub,
            Similarity3::identity(),
            Metadata::named("stage_1").with_colour([0.8, 0.1, 0.1]),
        )
        .unwrap();

    let effective = assembly.effective_metadata(&[root, child]).unwrap();
    assert_eq!(effective.name, "housing_1");
    assert_eq!(effective.number.as_deref(), Some("P-1"));
    assert_eq!(effective.description, "cast housing");
    assert_eq!(effective.colour, Some([0.8, 0.1, 0.1]));

    let mut rows = Vec::new();
    assembly
        .visit_placed(|placed| rows.push((placed.id, placed.effective_metadata())))
        .unwrap();
    assert_eq!(rows.len(), 2);
    assert_eq!(rows[0].0, root);
    assert_eq!(rows[0].1.name, "stage_1");
    assert_eq!(rows[0].1.colour, Some([0.8, 0.1, 0.1]));
    assert_eq!(rows[1].0, child);
    assert_eq!(rows[1].1, effective);

    assembly
        .set_instance_metadata(root, Some(Metadata::named("stage_1")))
        .unwrap();
    let effective = assembly.effective_metadata(&[root, child]).unwrap();
    assert_eq!(effective.colour, Some([0.9, 0.8, 0.1]));

    assembly
        .set_instance_metadata(child, Some(Metadata::named("housing_1")))
        .unwrap();
    let effective = assembly.effective_metadata(&[root, child]).unwrap();
    assert_eq!(effective.colour, Some([0.2, 0.3, 0.4]));

    assembly
        .set_definition_metadata(sub, Metadata::named("stage").with_colour([0.5, 0.5, 0.5]))
        .unwrap();
    let effective = assembly.effective_metadata(&[root, child]).unwrap();
    assert_eq!(effective.colour, Some([0.2, 0.3, 0.4]));
}

#[test]
fn ancestor_definition_default_colour_fills_only_missing_leaf_colour() {
    let mut assembly = Assembly::new("inherit-definition");
    let part = assembly.add_part(Metadata::named("housing")).unwrap();
    let inner = assembly
        .add_subassembly(Metadata::named("inner").with_colour([0.0, 0.8, 0.0]))
        .unwrap();
    let outer = assembly
        .add_subassembly(Metadata::named("outer").with_colour([0.0, 0.0, 0.8]))
        .unwrap();
    let child = assembly
        .place(Parent::Definition(inner), part, Similarity3::identity())
        .unwrap();
    let inner_occ = assembly
        .place(Parent::Definition(outer), inner, Similarity3::identity())
        .unwrap();
    let root = assembly
        .place(Parent::Root, outer, Similarity3::identity())
        .unwrap();
    let path = [root, inner_occ, child];

    let effective = assembly.effective_metadata(&path).unwrap();
    assert_eq!(effective.colour, Some([0.0, 0.8, 0.0]));
    let mut rows = Vec::new();
    assembly
        .visit_placed(|placed| {
            if placed.id == child {
                rows.push(placed.effective_metadata());
            }
        })
        .unwrap();
    assert_eq!(rows, vec![effective]);

    assembly
        .set_definition_metadata(
            part,
            Metadata::named("housing").with_colour([0.8, 0.0, 0.0]),
        )
        .unwrap();
    assert_eq!(
        assembly.effective_metadata(&path).unwrap().colour,
        Some([0.8, 0.0, 0.0])
    );

    assembly
        .set_instance_metadata(
            child,
            Some(Metadata::named("housing_1").with_colour([0.8, 0.8, 0.0])),
        )
        .unwrap();
    assert_eq!(
        assembly.effective_metadata(&path).unwrap().colour,
        Some([0.8, 0.8, 0.0])
    );

    assembly
        .set_instance_metadata(
            root,
            Some(Metadata::named("outer_1").with_colour([0.5, 0.0, 0.5])),
        )
        .unwrap();
    assert_eq!(
        assembly.effective_metadata(&path).unwrap().colour,
        Some([0.5, 0.0, 0.5])
    );

    assembly.set_instance_metadata(root, None).unwrap();
    assembly.set_instance_metadata(child, None).unwrap();
    assembly
        .set_definition_metadata(part, Metadata::named("housing"))
        .unwrap();
    assembly
        .set_definition_metadata(inner, Metadata::named("inner"))
        .unwrap();
    assert_eq!(
        assembly.effective_metadata(&path).unwrap().colour,
        Some([0.0, 0.0, 0.8])
    );
}

#[test]
fn visible_world_bounds_skips_hidden_parts() {
    let mut assembly = Assembly::new("visible-bounds");
    let part = assembly.add_part(Metadata::named("box")).unwrap();
    assembly.set_part_bounds(part, unit_bounds()).unwrap();
    let a = assembly
        .place(Parent::Root, part, translation(0.0, 0.0, 0.0))
        .unwrap();
    let b = assembly
        .place(Parent::Root, part, translation(5.0, 0.0, 0.0))
        .unwrap();
    let c = assembly
        .place(Parent::Root, part, translation(10.0, 0.0, 0.0))
        .unwrap();
    let full = Bounds::new(Point3::new(0.0, 0.0, 0.0), Point3::new(11.0, 1.0, 1.0));
    assert_eq!(assembly.world_bounds().unwrap(), Some(full));
    assert_eq!(assembly.visible_world_bounds().unwrap(), Some(full));

    assembly.set_instance_visible(c, false).unwrap();
    assert_eq!(
        assembly.visible_world_bounds().unwrap(),
        Some(Bounds::new(
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(6.0, 1.0, 1.0)
        ))
    );
    assert_eq!(assembly.world_bounds().unwrap(), Some(full));

    assembly.set_instance_visible(a, false).unwrap();
    assert_eq!(
        assembly.visible_world_bounds().unwrap(),
        Some(Bounds::new(
            Point3::new(5.0, 0.0, 0.0),
            Point3::new(6.0, 1.0, 1.0)
        ))
    );

    assembly.set_instance_visible(b, false).unwrap();
    assert_eq!(assembly.visible_world_bounds().unwrap(), None);
    assert_eq!(assembly.world_bounds().unwrap(), Some(full));
}

#[test]
fn spatial_index_filters_hidden_instances_and_updates_in_place() {
    let mut assembly = Assembly::new("hidden-index");
    let part = assembly.add_part(Metadata::named("box")).unwrap();
    assembly.set_part_bounds(part, unit_bounds()).unwrap();
    let sub = assembly.add_subassembly(Metadata::named("stage")).unwrap();
    let child = assembly
        .place(Parent::Definition(sub), part, Similarity3::identity())
        .unwrap();
    let a = assembly
        .place(Parent::Root, part, translation(0.0, 0.0, 0.0))
        .unwrap();
    let b = assembly
        .place(Parent::Root, part, translation(5.0, 0.0, 0.0))
        .unwrap();
    let stage = assembly
        .place(Parent::Root, sub, translation(10.0, 0.0, 0.0))
        .unwrap();

    let mut index = SpatialIndex::build(&assembly).unwrap();
    assert_eq!(index.len(), 3);
    assert_eq!(index.update(&assembly).unwrap(), IndexUpdate::UpToDate);

    let probe = Bounds::new(Point3::new(4.5, 0.0, 0.0), Point3::new(5.5, 1.0, 1.0));
    let around_b = Frustum::new([
        FrustumPlane::new(Vector3::new(1.0, 0.0, 0.0), -4.5),
        FrustumPlane::new(Vector3::new(-1.0, 0.0, 0.0), 5.5),
        FrustumPlane::new(Vector3::new(0.0, 1.0, 0.0), 0.0),
        FrustumPlane::new(Vector3::new(0.0, -1.0, 0.0), 1.0),
        FrustumPlane::new(Vector3::new(0.0, 0.0, 1.0), 0.0),
        FrustumPlane::new(Vector3::new(0.0, 0.0, -1.0), 1.0),
    ]);
    assembly.set_instance_visible(b, false).unwrap();
    assert_eq!(index.update(&assembly).unwrap(), IndexUpdate::Refitted);
    assert_eq!(index.len(), 3);
    assert_eq!(index.visible_len(), 2);
    assert!(index.query_bounds(&probe).is_empty());
    assert!(index.query_frustum(&around_b).is_empty());
    let hidden = index.instance(1).unwrap();
    assert_eq!(hidden.path, &[b]);
    assert!(!hidden.visible);
    let visible_paths: Vec<Vec<_>> = index
        .query_bounds(&bounds_all())
        .into_iter()
        .map(|entry| index.instance(entry).unwrap().path.to_vec())
        .collect();
    assert_eq!(visible_paths, vec![vec![a], vec![stage, child]]);
    assert_eq!(
        index.visible_bounds(),
        Some(Bounds::new(
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(11.0, 1.0, 1.0)
        ))
    );

    assembly.set_instance_visible(stage, false).unwrap();
    assert_eq!(index.update(&assembly).unwrap(), IndexUpdate::Refitted);
    assert_eq!(index.len(), 3);
    assert_eq!(index.visible_len(), 1);
    assert_eq!(index.instance(0).unwrap().path, &[a]);
    assert!(index.instance(0).unwrap().visible);
    let far_probe = Bounds::new(Point3::new(9.5, 0.0, 0.0), Point3::new(11.5, 1.0, 1.0));
    assert!(index.query_bounds(&far_probe).is_empty());
    let fresh = SpatialIndex::build(&assembly).unwrap();
    assert_eq!(index.bounds(), fresh.bounds());
    assert_eq!(index.visible_bounds(), fresh.visible_bounds());
    assert_eq!(index.visible_bounds(), Some(unit_bounds()));
    assert_eq!(
        index.query_bounds(&far_probe),
        fresh.query_bounds(&far_probe)
    );

    assembly.set_instance_visible(stage, true).unwrap();
    assembly.set_instance_visible(b, true).unwrap();
    assert_eq!(index.update(&assembly).unwrap(), IndexUpdate::Refitted);
    assert_eq!(index.visible_len(), 3);
    assert_eq!(
        index.query_bounds(&bounds_all()),
        vec![0, 1, 2],
        "restored entries sort by pre-order index"
    );
    assert_eq!(index.query_frustum(&around_b), vec![1]);

    for id in [a, b, stage] {
        assembly.set_instance_visible(id, false).unwrap();
    }
    assert_eq!(index.update(&assembly).unwrap(), IndexUpdate::Refitted);
    assert_eq!(index.len(), 3);
    assert_eq!(index.visible_len(), 0);
    assert!(index.bounds().is_some());
    assert_eq!(index.visible_bounds(), None);
    assert!(
        index
            .query_ray(Point3::new(-1.0, 0.5, 0.5), Vector3::new(1.0, 0.0, 0.0))
            .is_empty()
    );
}

fn bounds_all() -> Bounds {
    Bounds::new(Point3::new(-1.0, -1.0, -1.0), Point3::new(20.0, 2.0, 2.0))
}
