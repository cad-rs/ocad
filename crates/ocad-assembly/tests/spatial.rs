//! Integration tests for the assembly bounding-volume hierarchy.

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use nalgebra::{Matrix3, Point3, Vector3};
use ocad_assembly::{
    Assembly, Bounds, Frustum, FrustumPlane, IndexUpdate, Metadata, Parent, SpatialIndex,
};
use ocad_math::Similarity3;

fn translation(x: f64, y: f64, z: f64) -> Similarity3 {
    Similarity3::new(Matrix3::identity(), Vector3::new(x, y, z), 1.0)
}

fn unit_box_bounds() -> Bounds {
    Bounds::new(Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 1.0, 1.0))
}

fn three_boxes() -> (Assembly, Vec<ocad_assembly::InstanceId>) {
    let mut assembly = Assembly::new("three");
    let prototype = assembly.add_part(Metadata::named("box")).unwrap();
    assembly
        .set_part_bounds(prototype, unit_box_bounds())
        .unwrap();
    let a = assembly
        .place(Parent::Root, prototype, translation(0.0, 0.0, 0.0))
        .unwrap();
    let b = assembly
        .place(Parent::Root, prototype, translation(5.0, 0.0, 0.0))
        .unwrap();
    let c = assembly
        .place(Parent::Root, prototype, translation(0.0, 5.0, 0.0))
        .unwrap();
    (assembly, vec![a, b, c])
}

#[test]
fn index_records_placed_parts_with_bounds_and_paths() {
    let (assembly, roots) = three_boxes();
    let index = SpatialIndex::build(&assembly).unwrap();
    assert_eq!(index.len(), 3);
    assert!(!index.is_empty());
    let bounds = index.bounds().unwrap();
    assert!((bounds.min - Point3::new(0.0, 0.0, 0.0)).norm() < 1e-12);
    assert!((bounds.max - Point3::new(6.0, 6.0, 1.0)).norm() < 1e-12);
    for (entry, root) in roots.iter().enumerate() {
        let instance = index.instance(entry).unwrap();
        assert_eq!(instance.path, &[*root]);
        assert!(instance.bounds.is_valid());
    }
    assert!(index.instance(3).is_none());
}

#[test]
fn box_query_returns_only_overlapping_entries() {
    let (assembly, _roots) = three_boxes();
    let index = SpatialIndex::build(&assembly).unwrap();
    let around_b = Bounds::new(Point3::new(4.5, 0.0, 0.0), Point3::new(5.5, 1.0, 1.0));
    assert_eq!(index.query_bounds(&around_b), vec![1]);
    let all = Bounds::new(Point3::new(-1.0, -1.0, -1.0), Point3::new(10.0, 10.0, 10.0));
    assert_eq!(index.query_bounds(&all), vec![0, 1, 2]);
    let none = Bounds::new(Point3::new(20.0, 20.0, 20.0), Point3::new(21.0, 21.0, 21.0));
    assert!(index.query_bounds(&none).is_empty());

    let mut buffer = vec![99usize];
    index.query_bounds_into(&around_b, &mut buffer);
    assert_eq!(buffer, vec![1]);
}

#[test]
fn ray_query_returns_entries_sorted_by_entry_distance() {
    let (assembly, _roots) = three_boxes();
    let index = SpatialIndex::build(&assembly).unwrap();
    let hits = index.query_ray(Point3::new(-1.0, 0.5, 0.5), Vector3::new(1.0, 0.0, 0.0));
    assert_eq!(hits.len(), 2);
    assert_eq!(hits[0].index, 0);
    assert!((hits[0].t_enter - 1.0).abs() < 1e-12);
    assert_eq!(hits[1].index, 1);
    assert!((hits[1].t_enter - 6.0).abs() < 1e-12);

    let inside = index.query_ray(Point3::new(0.5, 0.5, 0.5), Vector3::new(1.0, 0.0, 0.0));
    assert_eq!(inside[0].index, 0);
    assert_eq!(inside[0].t_enter, 0.0);
    assert_eq!(inside[1].index, 1);
    assert!((inside[1].t_enter - 4.5).abs() < 1e-12);

    assert!(
        index
            .query_ray(Point3::origin(), Vector3::zeros())
            .is_empty()
    );
    assert!(
        index
            .query_ray(Point3::new(f64::NAN, 0.0, 0.0), Vector3::new(1.0, 0.0, 0.0))
            .is_empty()
    );
    assert!(
        index
            .query_ray(Point3::new(2.0, 2.0, 2.0), Vector3::new(0.0, -1.0, 0.0))
            .is_empty()
    );

    let mut buffer = Vec::new();
    index.query_ray_into(
        Point3::new(-1.0, 0.5, 0.5),
        Vector3::new(1.0, 0.0, 0.0),
        &mut buffer,
    );
    assert_eq!(buffer.len(), 2);
    assert_eq!(buffer[0].index, 0);
    index.query_ray_into(Point3::origin(), Vector3::zeros(), &mut buffer);
    assert!(buffer.is_empty());
}

#[test]
fn part_tight_bounds_are_cached_and_cleared_with_bodies() {
    let mut assembly = Assembly::new("tight-cache");
    let part = assembly.add_part(Metadata::named("box")).unwrap();
    assert_eq!(assembly.part_tight_bounds(part).unwrap(), None);
    assert_eq!(
        assembly.set_part_tight_bounds_from_bodies(part),
        Err(ocad_assembly::AssemblyError::BoundsUnavailable(part))
    );
    let body = ocad_build::prim::box_solid([1.0, 2.0, 3.0], 2.0, 4.0, 6.0).unwrap();
    assembly.set_part_bodies(part, vec![body]).unwrap();
    assert_eq!(assembly.part_tight_bounds(part).unwrap(), None);
    let bounds = assembly.set_part_tight_bounds_from_bodies(part).unwrap();
    assert_eq!(
        bounds,
        Bounds::new(Point3::new(1.0, 2.0, 3.0), Point3::new(3.0, 6.0, 9.0))
    );
    assert_eq!(assembly.part_tight_bounds(part).unwrap(), Some(bounds));
    assembly.clear_part_bodies(part).unwrap();
    assert_eq!(assembly.part_tight_bounds(part).unwrap(), None);
}

#[test]
fn spatial_revision_skips_unchanged_updates_and_tracks_spatial_edits() {
    let mut assembly = Assembly::new("revision");
    let part = assembly.add_part(Metadata::named("box")).unwrap();
    assembly.set_part_bounds(part, unit_box_bounds()).unwrap();
    let root = assembly
        .place(Parent::Root, part, translation(0.0, 0.0, 0.0))
        .unwrap();
    let mut index = SpatialIndex::build(&assembly).unwrap();
    let revision = assembly.spatial_revision();

    assembly
        .set_instance_metadata(root, Some(Metadata::named("renamed")))
        .unwrap();
    assert_eq!(assembly.spatial_revision(), revision);
    assert_eq!(index.update(&assembly).unwrap(), IndexUpdate::UpToDate);

    assembly
        .set_instance_transform(root, translation(5.0, 0.0, 0.0))
        .unwrap();
    assert_ne!(assembly.spatial_revision(), revision);
    assert_eq!(index.update(&assembly).unwrap(), IndexUpdate::Refitted);
    let after_transform = assembly.spatial_revision();
    assert_eq!(index.update(&assembly).unwrap(), IndexUpdate::UpToDate);
    assert_eq!(assembly.spatial_revision(), after_transform);

    assembly.set_instance_visible(root, false).unwrap();
    assert_ne!(assembly.spatial_revision(), after_transform);
    assert_eq!(index.update(&assembly).unwrap(), IndexUpdate::Refitted);
    assert_eq!(index.visible_len(), 0);
}

#[test]
fn frustum_query_rejects_boxes_outside_any_inward_plane() {
    let (assembly, _roots) = three_boxes();
    let index = SpatialIndex::build(&assembly).unwrap();
    let frustum = Frustum::new([
        FrustumPlane::new(Vector3::new(1.0, 0.0, 0.0), -4.0),
        FrustumPlane::new(Vector3::new(-1.0, 0.0, 0.0), 7.0),
        FrustumPlane::new(Vector3::new(0.0, 1.0, 0.0), 1.0),
        FrustumPlane::new(Vector3::new(0.0, -1.0, 0.0), 2.0),
        FrustumPlane::new(Vector3::new(0.0, 0.0, 1.0), 1.0),
        FrustumPlane::new(Vector3::new(0.0, 0.0, -1.0), 2.0),
    ]);
    assert_eq!(index.query_frustum(&frustum), vec![1]);

    let mut buffer = vec![99usize];
    index.query_frustum_into(&frustum, &mut buffer);
    assert_eq!(buffer, vec![1]);

    let empty = Frustum::new([
        FrustumPlane::new(Vector3::new(1.0, 0.0, 0.0), -100.0),
        FrustumPlane::new(Vector3::new(-1.0, 0.0, 0.0), -100.0),
        FrustumPlane::new(Vector3::new(0.0, 1.0, 0.0), -100.0),
        FrustumPlane::new(Vector3::new(0.0, -1.0, 0.0), -100.0),
        FrustumPlane::new(Vector3::new(0.0, 0.0, 1.0), -100.0),
        FrustumPlane::new(Vector3::new(0.0, 0.0, -1.0), -100.0),
    ]);
    assert!(index.query_frustum(&empty).is_empty());
}

#[test]
fn shared_subassembly_expands_into_one_entry_per_leaf_occurrence() {
    let mut assembly = Assembly::new("shared");
    let part = assembly.add_part(Metadata::named("pin")).unwrap();
    assembly.set_part_bounds(part, unit_box_bounds()).unwrap();
    let sub = assembly.add_subassembly(Metadata::named("stage")).unwrap();
    let child = assembly
        .place(Parent::Definition(sub), part, Similarity3::identity())
        .unwrap();
    let first = assembly
        .place(Parent::Root, sub, translation(10.0, 0.0, 0.0))
        .unwrap();
    let second = assembly
        .place(Parent::Root, sub, translation(20.0, 0.0, 0.0))
        .unwrap();

    let index = SpatialIndex::build(&assembly).unwrap();
    assert_eq!(index.len(), 2);
    assert_eq!(index.instance(0).unwrap().path, &[first, child]);
    assert_eq!(index.instance(1).unwrap().path, &[second, child]);
    let query = Bounds::new(Point3::new(19.5, 0.0, 0.0), Point3::new(20.5, 1.0, 1.0));
    assert_eq!(index.query_bounds(&query), vec![1]);
}

#[test]
fn parts_without_bounds_are_skipped_and_empty_assembly_is_handled() {
    let mut assembly = Assembly::new("partial");
    let no_bounds = assembly.add_part(Metadata::named("plain")).unwrap();
    let with_bounds = assembly.add_part(Metadata::named("bounded")).unwrap();
    assembly
        .set_part_bounds(with_bounds, unit_box_bounds())
        .unwrap();
    let _ = assembly
        .place(Parent::Root, no_bounds, Similarity3::identity())
        .unwrap();
    let _ = assembly
        .place(Parent::Root, with_bounds, Similarity3::identity())
        .unwrap();
    let index = SpatialIndex::build(&assembly).unwrap();
    assert_eq!(index.len(), 1);

    let empty = SpatialIndex::build(&Assembly::new("empty")).unwrap();
    assert!(empty.is_empty());
    assert_eq!(empty.bounds(), None);
    assert!(
        empty
            .query_ray(Point3::origin(), Vector3::new(1.0, 0.0, 0.0))
            .is_empty()
    );
    assert!(empty.query_bounds(&unit_box_bounds()).is_empty());
}

#[test]
fn repeated_builds_and_queries_are_deterministic() {
    let (assembly, _roots) = three_boxes();
    let first = SpatialIndex::build(&assembly).unwrap();
    let second = SpatialIndex::build(&assembly).unwrap();
    let query = Bounds::new(Point3::new(-1.0, -1.0, -1.0), Point3::new(10.0, 10.0, 10.0));
    assert_eq!(first.query_bounds(&query), second.query_bounds(&query));
    let ray_a = first.query_ray(Point3::new(-1.0, 0.5, 0.5), Vector3::new(1.0, 0.0, 0.0));
    let ray_b = second.query_ray(Point3::new(-1.0, 0.5, 0.5), Vector3::new(1.0, 0.0, 0.0));
    assert_eq!(ray_a, ray_b);
    assert_eq!(first.bounds(), second.bounds());
}

#[test]
fn update_refits_transform_edits_and_matches_a_fresh_build() {
    let (mut assembly, roots) = three_boxes();
    let mut index = SpatialIndex::build(&assembly).unwrap();
    assert_eq!(index.update(&assembly).unwrap(), IndexUpdate::UpToDate);

    assembly
        .set_instance_transform(roots[1], translation(20.0, 0.0, 0.0))
        .unwrap();
    assert_eq!(index.update(&assembly).unwrap(), IndexUpdate::Refitted);
    let old_spot = Bounds::new(Point3::new(4.5, 0.0, 0.0), Point3::new(5.5, 1.0, 1.0));
    assert!(index.query_bounds(&old_spot).is_empty());
    let new_spot = Bounds::new(Point3::new(19.5, 0.0, 0.0), Point3::new(20.5, 1.0, 1.0));
    assert_eq!(index.query_bounds(&new_spot), vec![1]);
    let hits = index.query_ray(Point3::new(-1.0, 0.5, 0.5), Vector3::new(1.0, 0.0, 0.0));
    assert_eq!(hits.len(), 2);
    assert_eq!(hits[0].index, 0);
    assert!((hits[0].t_enter - 1.0).abs() < 1e-12);
    assert_eq!(hits[1].index, 1);
    assert!((hits[1].t_enter - 21.0).abs() < 1e-12);

    let fresh = SpatialIndex::build(&assembly).unwrap();
    assert_eq!(index.bounds(), fresh.bounds());
    assert_eq!(index.query_bounds(&new_spot), fresh.query_bounds(&new_spot));
    assert_eq!(
        index.query_ray(Point3::new(-1.0, 0.5, 0.5), Vector3::new(1.0, 0.0, 0.0)),
        fresh.query_ray(Point3::new(-1.0, 0.5, 0.5), Vector3::new(1.0, 0.0, 0.0))
    );
}

#[test]
fn update_refits_local_bounds_changes() {
    let mut assembly = Assembly::new("bounds-update");
    let part = assembly.add_part(Metadata::named("bar")).unwrap();
    assembly.set_part_bounds(part, unit_box_bounds()).unwrap();
    let _ = assembly
        .place(Parent::Root, part, Similarity3::identity())
        .unwrap();
    let mut index = SpatialIndex::build(&assembly).unwrap();
    assert_eq!(index.update(&assembly).unwrap(), IndexUpdate::UpToDate);
    assembly
        .set_part_bounds(
            part,
            Bounds::new(Point3::new(0.0, 0.0, 0.0), Point3::new(5.0, 1.0, 1.0)),
        )
        .unwrap();
    assert_eq!(index.update(&assembly).unwrap(), IndexUpdate::Refitted);
    let probe = Bounds::new(Point3::new(4.0, 0.2, 0.2), Point3::new(4.5, 0.8, 0.8));
    assert_eq!(index.query_bounds(&probe), vec![0]);
    let bounds = index.bounds().unwrap();
    assert!((bounds.max.x - 5.0).abs() < 1e-12);
}

#[test]
fn incremental_refit_tracks_subassembly_visibility_and_visible_bounds() {
    let mut assembly = Assembly::new("incremental-visible");
    let part = assembly.add_part(Metadata::named("pin")).unwrap();
    assembly.set_part_bounds(part, unit_box_bounds()).unwrap();
    let sub = assembly.add_subassembly(Metadata::named("stage")).unwrap();
    let child = assembly
        .place(Parent::Definition(sub), part, Similarity3::identity())
        .unwrap();
    let first = assembly
        .place(Parent::Root, sub, translation(10.0, 0.0, 0.0))
        .unwrap();
    let second = assembly
        .place(Parent::Root, sub, translation(20.0, 0.0, 0.0))
        .unwrap();
    let mut index = SpatialIndex::build(&assembly).unwrap();

    assembly.set_instance_visible(first, false).unwrap();
    assert_eq!(index.update(&assembly).unwrap(), IndexUpdate::Refitted);
    assert_eq!(index.visible_len(), 1);
    assert_eq!(
        index.visible_bounds().unwrap(),
        Bounds::new(Point3::new(20.0, 0.0, 0.0), Point3::new(21.0, 1.0, 1.0))
    );
    let hidden_probe = Bounds::new(Point3::new(10.2, 0.2, 0.2), Point3::new(10.8, 0.8, 0.8));
    assert!(index.query_bounds(&hidden_probe).is_empty());
    let visible_probe = Bounds::new(Point3::new(20.2, 0.2, 0.2), Point3::new(20.8, 0.8, 0.8));
    assert_eq!(index.query_bounds(&visible_probe), vec![1]);

    assembly.set_instance_visible(first, true).unwrap();
    assert_eq!(index.update(&assembly).unwrap(), IndexUpdate::Refitted);
    assert_eq!(index.visible_len(), 2);
    assert_eq!(index.query_bounds(&hidden_probe), vec![0]);

    assembly
        .set_part_bounds(
            part,
            Bounds::new(Point3::new(0.0, 0.0, 0.0), Point3::new(0.0, 0.0, 0.0)),
        )
        .unwrap();
    assert_eq!(index.update(&assembly).unwrap(), IndexUpdate::Refitted);
    assert_eq!(
        index.visible_bounds().unwrap(),
        Bounds::new(Point3::new(10.0, 0.0, 0.0), Point3::new(20.0, 0.0, 0.0))
    );
    let fresh = SpatialIndex::build(&assembly).unwrap();
    assert_eq!(index.bounds(), fresh.bounds());
    assert_eq!(index.visible_bounds(), fresh.visible_bounds());
    assert!(index.query_bounds(&hidden_probe).is_empty());
    let _ = (child, second);
}

#[test]
fn update_rebuilds_when_indexed_entries_change() {
    let mut assembly = Assembly::new("structure-update");
    let first = assembly.add_part(Metadata::named("first")).unwrap();
    assembly.set_part_bounds(first, unit_box_bounds()).unwrap();
    let second = assembly.add_part(Metadata::named("second")).unwrap();
    let _a = assembly
        .place(Parent::Root, first, Similarity3::identity())
        .unwrap();
    let _b = assembly
        .place(Parent::Root, second, translation(10.0, 0.0, 0.0))
        .unwrap();
    let mut index = SpatialIndex::build(&assembly).unwrap();
    assert_eq!(index.len(), 1);

    assembly
        .set_part_bounds(
            second,
            Bounds::new(Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 1.0, 1.0)),
        )
        .unwrap();
    assert_eq!(index.update(&assembly).unwrap(), IndexUpdate::Rebuilt);
    assert_eq!(index.len(), 2);
    let probe = Bounds::new(Point3::new(10.2, 0.2, 0.2), Point3::new(10.8, 0.8, 0.8));
    assert_eq!(index.query_bounds(&probe), vec![1]);

    let _c = assembly
        .place(Parent::Root, first, translation(30.0, 0.0, 0.0))
        .unwrap();
    assert_eq!(index.update(&assembly).unwrap(), IndexUpdate::Rebuilt);
    assert_eq!(index.len(), 3);
    let probe = Bounds::new(Point3::new(30.2, 0.2, 0.2), Point3::new(30.8, 0.8, 0.8));
    assert_eq!(index.query_bounds(&probe), vec![2]);
}

#[test]
fn refit_handles_nested_subassembly_edits() {
    let mut assembly = Assembly::new("nested-update");
    let part = assembly.add_part(Metadata::named("pin")).unwrap();
    assembly.set_part_bounds(part, unit_box_bounds()).unwrap();
    let sub = assembly.add_subassembly(Metadata::named("stage")).unwrap();
    let child = assembly
        .place(Parent::Definition(sub), part, Similarity3::identity())
        .unwrap();
    let first = assembly
        .place(Parent::Root, sub, translation(10.0, 0.0, 0.0))
        .unwrap();
    let second = assembly
        .place(Parent::Root, sub, translation(20.0, 0.0, 0.0))
        .unwrap();
    let mut index = SpatialIndex::build(&assembly).unwrap();
    assert_eq!(index.update(&assembly).unwrap(), IndexUpdate::UpToDate);

    assembly
        .set_instance_transform(child, translation(0.0, 5.0, 0.0))
        .unwrap();
    assert_eq!(index.update(&assembly).unwrap(), IndexUpdate::Refitted);
    let probe = Bounds::new(Point3::new(19.5, 5.2, 0.2), Point3::new(20.5, 5.8, 0.8));
    assert_eq!(index.query_bounds(&probe), vec![1]);
    let old_probe = Bounds::new(Point3::new(10.2, 0.2, 0.2), Point3::new(10.8, 0.8, 0.8));
    assert!(index.query_bounds(&old_probe).is_empty());

    let fresh = SpatialIndex::build(&assembly).unwrap();
    assert_eq!(index.bounds(), fresh.bounds());
    for probe in [probe, old_probe] {
        assert_eq!(index.query_bounds(&probe), fresh.query_bounds(&probe));
    }
    assert_eq!(index.instance(0).unwrap().path, &[first, child]);
    assert_eq!(index.instance(1).unwrap().path, &[second, child]);
}

#[test]
fn part_bounds_can_be_computed_from_loaded_bodies() {
    use ocad_build::prim::box_solid;

    let mut assembly = Assembly::new("auto-bounds");
    let part = assembly.add_part(Metadata::named("block")).unwrap();
    assert_eq!(
        assembly.set_part_bounds_from_bodies(part).err(),
        Some(ocad_assembly::AssemblyError::BoundsUnavailable(part))
    );
    assembly
        .set_part_geometry(part, box_solid([1.0, 2.0, 3.0], 2.0, 3.0, 4.0).unwrap())
        .unwrap();
    let bounds = assembly.set_part_bounds_from_bodies(part).unwrap();
    assert_eq!(
        bounds,
        Bounds::new(Point3::new(1.0, 2.0, 3.0), Point3::new(3.0, 5.0, 7.0))
    );
    let _ = assembly
        .place(Parent::Root, part, Similarity3::identity())
        .unwrap();
    let index = SpatialIndex::build(&assembly).unwrap();
    assert_eq!(index.len(), 1);
    let probe = Bounds::new(Point3::new(2.5, 4.5, 6.5), Point3::new(2.8, 4.8, 6.8));
    assert_eq!(index.query_bounds(&probe), vec![0]);
    let sub = assembly.add_subassembly(Metadata::named("sub")).unwrap();
    assert_eq!(
        assembly.set_part_bounds_from_bodies(sub).err(),
        Some(ocad_assembly::AssemblyError::NotPart(sub))
    );
}
