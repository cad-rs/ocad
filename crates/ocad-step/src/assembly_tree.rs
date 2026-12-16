//! Rebuilds an exportable product tree from the assembly records.
//!
//! The reader records products, occurrences and per-instance placements as
//! flat facts; this module folds them back into the
//! [`StepProduct`](crate::write::StepProduct) shape the writer consumes,
//! with one node per definition and one child edge per occurrence. Every
//! node carries its definition id as the share key, so the writer emits a
//! shared definition's product chain and geometry once and lets each
//! occurrence place it — the reuse contract of the reference writer.
//!
//! Definitions are local-frame geometry only: occurrence placements are not
//! baked into bodies, they stay on [`StepOccurrence::transform`]. Cyclic
//! hierarchies are cut at the repeated definition (the same conservative
//! policy the reader's bounds walker uses) instead of recursing forever.

use std::collections::BTreeSet;

use ocad_math::Tolerances;

use crate::brep::BrepError;
use crate::geom::MappedFile;
use crate::write::{StepOccurrence, StepPart, StepProduct};

/// Builds the product tree behind the file's assembly structure, rooted at
/// the unique assembly root. `None` when the file has no occurrences or no
/// unique root (a flat file writes through [`crate::write::write_parts`]).
///
/// Local bodies come from the definition's own shape representation;
/// definitions whose representation carries only placement axes become
/// pure assembly nodes (empty `parts`). A definition without a product
/// record falls back to the placing occurrence's label.
pub fn assembly_product_tree(
    file: &MappedFile,
    t: &Tolerances,
) -> Result<Option<StepProduct>, BrepError> {
    if file.assembly().occurrences.is_empty() {
        return Ok(None);
    }
    let Some(root) = file.assembly_root() else {
        return Ok(None);
    };
    let mut stack = BTreeSet::new();
    let label = file
        .product_of_definition(root)
        .map(|p| p.name.clone())
        .unwrap_or_default();
    build_definition(file, root, &label, t, &mut stack).map(Some)
}

fn build_definition(
    file: &MappedFile,
    definition: u64,
    fallback_label: &str,
    t: &Tolerances,
    stack: &mut BTreeSet<u64>,
) -> Result<StepProduct, BrepError> {
    let name = file
        .product_of_definition(definition)
        .map(|p| p.name.clone())
        .unwrap_or_else(|| fallback_label.to_string());
    let parts: Vec<StepPart> = file
        .definition_bodies(definition, t)?
        .into_iter()
        .map(|body| StepPart {
            body,
            name: String::new(),
            colour: None,
        })
        .collect();
    let mut children = Vec::new();
    if stack.insert(definition) {
        for occurrence in file.occurrences_of(definition) {
            // A rejected placement cannot write a trustworthy tree: refuse
            // instead of emitting a wrong identity placement.
            if let Some(&reason) = file.assembly().rejected_occurrences.get(&occurrence.id) {
                return Err(BrepError::Rejected {
                    entity: "assembly placement",
                    reason: reason.to_string(),
                });
            }
            if !stack.insert(occurrence.child_definition) {
                continue;
            }
            let label = if occurrence.name.is_empty() {
                &name
            } else {
                &occurrence.name
            };
            let child = build_definition(file, occurrence.child_definition, label, t, stack)?;
            stack.remove(&occurrence.child_definition);
            let transform = file
                .occurrence_transform(occurrence)
                .map(|r| r.to_math())
                .unwrap_or_else(ocad_math::Rigid3::identity);
            children.push(StepOccurrence { child, transform });
        }
        stack.remove(&definition);
    }
    Ok(StepProduct {
        name,
        share_key: Some(definition),
        parts,
        children,
    })
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::geom::GeometryMapper;
    use crate::parser::Driver;

    fn parse_text(text: &str) -> MappedFile {
        let mut driver = Driver::new();
        let mut mapper = GeometryMapper::new();
        driver.feed(text.as_bytes(), &mut mapper).unwrap();
        driver.finish(&mut mapper).unwrap();
        mapper.finalize().unwrap()
    }

    /// One child definition placed twice with different placements — the
    /// shared-definition corpus shape. The tree must expose one child node
    /// shape per occurrence with equal share keys and the recorded
    /// transforms; local geometry stays on the child only.
    #[test]
    fn builds_a_tree_with_shared_children_and_transforms() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#8=APPLICATION_CONTEXT('core data for automotive mechanical design processes');\n\
#9=APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,#8);\n\
#10=PRODUCT('twice assembly','twice assembly','',(#8));\n\
#11=PRODUCT_DEFINITION_FORMATION('','',#10);\n\
#12=PRODUCT_DEFINITION('design','',#11,#9);\n\
#13=PRODUCT_DEFINITION_SHAPE('','',#12);\n\
#14=SHAPE_DEFINITION_REPRESENTATION(#13,#30);\n\
#16=PRODUCT('bolt','bolt','',(#8));\n\
#17=PRODUCT_DEFINITION_FORMATION('','',#16);\n\
#20=PRODUCT_DEFINITION('design','',#17,#9);\n\
#21=PRODUCT_DEFINITION_SHAPE('','',#20);\n\
#22=SHAPE_DEFINITION_REPRESENTATION(#21,#40);\n\
#25=AXIS2_PLACEMENT_3D('',#50,#51,#52);\n\
#83=AXIS2_PLACEMENT_3D('',#50,#51,#52);\n\
#87=AXIS2_PLACEMENT_3D('',#60,#51,#52);\n\
#30=SHAPE_REPRESENTATION('',(#83,#87),#9);\n\
#40=SHAPE_REPRESENTATION('',(#25,#70,#71),#9);\n\
#50=CARTESIAN_POINT('',(0.,0.,0.));\n\
#60=CARTESIAN_POINT('',(10.,0.,0.));\n\
#51=DIRECTION('',(0.,0.,1.));\n\
#52=DIRECTION('',(1.,0.,0.));\n\
#70=CARTESIAN_POINT('',(1.,1.,1.));\n\
#71=MANIFOLD_SOLID_BREP('',#72);\n\
#72=CLOSED_SHELL('',());\n\
#90=NEXT_ASSEMBLY_USAGE_OCCURRENCE('1','bolt','',#12,#20,$);\n\
#91=PRODUCT_DEFINITION_SHAPE('Placement','',#90);\n\
#92=ITEM_DEFINED_TRANSFORMATION('','',#25,#83);\n\
#93=( REPRESENTATION_RELATIONSHIP('','',#40,#30) REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#92) SHAPE_REPRESENTATION_RELATIONSHIP() );\n\
#94=CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#93,#91);\n\
#95=NEXT_ASSEMBLY_USAGE_OCCURRENCE('2','bolt','',#12,#20,$);\n\
#96=PRODUCT_DEFINITION_SHAPE('Placement','',#95);\n\
#97=ITEM_DEFINED_TRANSFORMATION('','',#25,#87);\n\
#98=( REPRESENTATION_RELATIONSHIP('','',#40,#30) REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#97) SHAPE_REPRESENTATION_RELATIONSHIP() );\n\
#99=CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#98,#96);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        let tree = assembly_product_tree(&file, &Tolerances::spike())
            .unwrap()
            .expect("assembly tree");
        assert_eq!(tree.name, "twice assembly");
        assert_eq!(tree.share_key, file.assembly_root());
        assert_eq!(tree.children.len(), 2, "two occurrences of one child");
        for occurrence in &tree.children {
            assert_eq!(occurrence.child.name, "bolt");
            assert_eq!(occurrence.child.share_key, Some(20));
            assert_eq!(occurrence.child.children.len(), 0);
            assert_eq!(occurrence.child.parts.len(), 1, "child local body");
        }
        let x0 = tree.children[0].transform.translation.x;
        let x1 = tree.children[1].transform.translation.x;
        assert!((x1 - x0 - 10.0).abs() < 1e-12, "placements {x0} {x1}");
        let dr = tree.children[0].transform.rotation - tree.children[1].transform.rotation;
        assert!(dr.norm() < 1e-12, "rotations differ");
        // The written file keeps one geometry chain for both occurrences.
        let text_out =
            crate::write::write_assembly(&tree, &crate::write::StepWriteOptions::default())
                .unwrap();
        assert_eq!(text_out.matches("MANIFOLD_SOLID_BREP(").count(), 1);
        assert_eq!(
            text_out.matches("NEXT_ASSEMBLY_USAGE_OCCURRENCE(").count(),
            2
        );
    }

    /// A file without occurrences is not a tree.
    #[test]
    fn returns_none_for_flat_files() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        assert!(
            assembly_product_tree(&file, &Tolerances::spike())
                .unwrap()
                .is_none()
        );
    }
}
