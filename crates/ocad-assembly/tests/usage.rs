//! Expanded definition usage statistics computed without expanding the tree.

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use nalgebra::{Matrix3, Vector3};
use ocad_assembly::{Assembly, AssemblyError, Metadata, Parent};
use ocad_math::Similarity3;

fn translation(x: f64) -> Similarity3 {
    Similarity3::new(Matrix3::identity(), Vector3::new(x, 0.0, 0.0), 1.0)
}

#[test]
fn usage_counts_shared_subassemblies_with_effective_visibility() {
    let mut assembly = Assembly::new("usage");
    let part = assembly.add_part(Metadata::named("bolt")).unwrap();
    let unused = assembly.add_part(Metadata::named("unused")).unwrap();
    let sub = assembly.add_subassembly(Metadata::named("stage")).unwrap();
    assembly
        .place(Parent::Definition(sub), part, Similarity3::identity())
        .unwrap();
    let p_hidden = assembly
        .place(Parent::Definition(sub), part, Similarity3::identity())
        .unwrap();
    assembly.set_instance_visible(p_hidden, false).unwrap();
    assembly.place(Parent::Root, sub, translation(0.0)).unwrap();
    let sub_hidden = assembly.place(Parent::Root, sub, translation(5.0)).unwrap();
    assembly.set_instance_visible(sub_hidden, false).unwrap();
    let loose = assembly
        .place(Parent::Root, part, translation(10.0))
        .unwrap();

    let usage = assembly.definition_usage().unwrap();
    assert_eq!(
        usage
            .iter()
            .map(|entry| entry.definition)
            .collect::<Vec<_>>(),
        vec![sub, part],
        "definitions follow first expanded pre-order appearance"
    );
    let sub_usage = usage.iter().find(|entry| entry.definition == sub).unwrap();
    assert_eq!(sub_usage.occurrences, 2);
    assert_eq!(sub_usage.visible_occurrences, 1);
    let part_usage = usage.iter().find(|entry| entry.definition == part).unwrap();
    // Visible sub has one visible and one hidden bolt; hidden sub's two bolts
    // are hidden; the loose bolt is visible.
    assert_eq!(part_usage.occurrences, 5);
    assert_eq!(part_usage.visible_occurrences, 2);
    assert!(usage.iter().all(|entry| entry.definition != unused));

    let visible_parts = assembly.visible_parts().unwrap();
    assert_eq!(visible_parts.len(), 2);
    assert_eq!(
        visible_parts
            .iter()
            .map(|placed| placed.path[0])
            .collect::<Vec<_>>()
            .iter()
            .filter(|&&id| id == loose)
            .count(),
        1
    );
    assert_eq!(
        usage
            .iter()
            .filter(|entry| assembly.definition(entry.definition).unwrap().is_part())
            .map(|entry| entry.visible_occurrences)
            .sum::<u64>(),
        visible_parts.len() as u64
    );
}

#[test]
fn usage_merges_multiple_parents_and_repeated_occurrences() {
    let mut assembly = Assembly::new("parents");
    let part = assembly.add_part(Metadata::named("leaf")).unwrap();
    let a = assembly.add_subassembly(Metadata::named("a")).unwrap();
    let b = assembly.add_subassembly(Metadata::named("b")).unwrap();
    for _ in 0..2 {
        assembly
            .place(Parent::Definition(a), part, Similarity3::identity())
            .unwrap();
    }
    for _ in 0..3 {
        assembly
            .place(Parent::Definition(b), part, Similarity3::identity())
            .unwrap();
    }
    assembly.place(Parent::Root, a, translation(0.0)).unwrap();
    assembly.place(Parent::Root, b, translation(5.0)).unwrap();
    assembly
        .place(Parent::Root, part, translation(10.0))
        .unwrap();

    let usage = assembly.definition_usage().unwrap();
    assert_eq!(
        usage
            .iter()
            .map(|entry| entry.definition)
            .collect::<Vec<_>>(),
        vec![a, part, b]
    );
    let leaf = usage.iter().find(|entry| entry.definition == part).unwrap();
    assert_eq!(leaf.occurrences, 6);
    assert_eq!(leaf.visible_occurrences, 6);
    assert_eq!(
        usage
            .iter()
            .find(|entry| entry.definition == a)
            .unwrap()
            .occurrences,
        1
    );
    assert_eq!(
        usage
            .iter()
            .find(|entry| entry.definition == b)
            .unwrap()
            .occurrences,
        1
    );
}

#[test]
fn usage_handles_deep_shared_chains_without_expanding() {
    let mut assembly = Assembly::new("deep-shared");
    let leaf = assembly.add_part(Metadata::named("leaf")).unwrap();
    let mut previous = leaf;
    let mut subs = Vec::new();
    for level in 0..12 {
        let sub = assembly
            .add_subassembly(Metadata::named(format!("level_{level}")))
            .unwrap();
        for _ in 0..10 {
            assembly
                .place(Parent::Definition(sub), previous, Similarity3::identity())
                .unwrap();
        }
        previous = sub;
        subs.push(sub);
    }
    let top_root = assembly
        .place(Parent::Root, previous, translation(0.0))
        .unwrap();

    let usage = assembly.definition_usage().unwrap();
    let leaf_usage = usage.iter().find(|entry| entry.definition == leaf).unwrap();
    assert_eq!(leaf_usage.occurrences, 1_000_000_000_000);
    assert_eq!(leaf_usage.visible_occurrences, 1_000_000_000_000);
    let top_usage = usage
        .iter()
        .find(|entry| entry.definition == previous)
        .unwrap();
    assert_eq!(top_usage.occurrences, 1);
    let first_sub = usage
        .iter()
        .find(|entry| entry.definition == subs[0])
        .unwrap();
    assert_eq!(first_sub.occurrences, 100_000_000_000);
    assert_eq!(
        usage.first().unwrap().definition,
        previous,
        "first appearance is the top subassembly"
    );
    assert_eq!(usage.last().unwrap().definition, leaf);

    assembly.set_instance_visible(top_root, false).unwrap();
    let hidden_usage = assembly.definition_usage().unwrap();
    assert!(
        hidden_usage
            .iter()
            .all(|entry| entry.visible_occurrences == 0)
    );
    assert_eq!(
        hidden_usage
            .iter()
            .find(|entry| entry.definition == leaf)
            .unwrap()
            .occurrences,
        1_000_000_000_000
    );
}

#[test]
fn usage_reports_count_overflow_instead_of_wrapping() {
    let mut assembly = Assembly::new("overflow");
    let leaf = assembly.add_part(Metadata::named("leaf")).unwrap();
    let mut previous = leaf;
    for level in 0..64 {
        let sub = assembly
            .add_subassembly(Metadata::named(format!("level_{level}")))
            .unwrap();
        for _ in 0..2 {
            assembly
                .place(Parent::Definition(sub), previous, Similarity3::identity())
                .unwrap();
        }
        previous = sub;
    }
    assembly
        .place(Parent::Root, previous, Similarity3::identity())
        .unwrap();
    assert_eq!(
        assembly.definition_usage(),
        Err(AssemblyError::CountOverflow)
    );
}
