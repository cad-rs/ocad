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
    let face_styles = crate::assembly_build::FaceStyleTables::from_file(file);
    build_definition(file, root, &label, t, &mut stack, &face_styles).map(Some)
}

fn build_definition(
    file: &MappedFile,
    definition: u64,
    fallback_label: &str,
    t: &Tolerances,
    stack: &mut BTreeSet<u64>,
    face_styles: &crate::assembly_build::FaceStyleTables,
) -> Result<StepProduct, BrepError> {
    let name = file
        .product_of_definition(definition)
        .map(|p| p.name.clone())
        .unwrap_or_else(|| fallback_label.to_string());
    let colour = crate::assembly_build::definition_colour(file, definition);
    let parts: Vec<StepPart> = file
        .definition_bodies_with_sources(definition, t)?
        .into_iter()
        .map(|mapped| {
            let (face_colours, hidden_faces) =
                crate::assembly_build::source_face_metadata(file, &mapped.source);
            let (edge_colours, hidden_edges) =
                crate::assembly_build::source_edge_metadata(file, &mapped.source);
            StepPart {
                labels: file.body_labels(&mapped.source),
                groups: file.body_groups(&mapped.source),
                source: Some(mapped.source),
                body: mapped.body,
                name: String::new(),
                colour,
                transparency: None,
                face_colours,
                hidden_faces,
                edge_colours,
                hidden_edges,
                hidden: !crate::assembly_build::definition_visible(file, definition),
            }
        })
        .collect();
    let mut children = Vec::new();
    if !stack.insert(definition) {
        // A definition already being built higher up (cyclic hierarchy):
        // keep its local geometry but do not recurse again.
        return Ok(StepProduct {
            name,
            share_key: Some(definition),
            parts,
            children,
        });
    }
    for occurrence in file.occurrences_of(definition) {
        // A rejected placement cannot write a trustworthy tree: refuse
        // instead of emitting a wrong identity placement.
        if let Some(&reason) = file.assembly().rejected_occurrences.get(&occurrence.id) {
            return Err(BrepError::Rejected {
                entity: "assembly placement",
                reason: reason.to_string(),
            });
        }
        if stack.contains(&occurrence.child_definition) {
            continue;
        }
        let label = if occurrence.name.is_empty() {
            &name
        } else {
            &occurrence.name
        };
        let child = build_definition(
            file,
            occurrence.child_definition,
            label,
            t,
            stack,
            face_styles,
        )?;
        let maps = face_styles.occurrence_face_maps(
            occurrence.id,
            child.parts.iter().filter_map(|part| part.source.as_ref()),
        );
        let edge_maps = face_styles.occurrence_edge_maps(
            occurrence.id,
            child.parts.iter().filter_map(|part| part.source.as_ref()),
        );
        let similarity = file
            .occurrence_transform(occurrence)
            .unwrap_or_else(crate::assembly::Similarity3::identity);
        children.push(StepOccurrence {
            child,
            transform: ocad_math::Rigid3::new(similarity.rotation, similarity.translation),
            scale: similarity.scale,
            name: occurrence.name.clone(),
            source_id: Some(occurrence.id),
            colour: file
                .colour_of(occurrence.id)
                .map(|colour| [colour.red, colour.green, colour.blue]),
            face_colours: maps.colours,
            hidden_faces: maps.hidden,
            edge_colours: edge_maps.colours,
            hidden_edges: edge_maps.hidden,
            hidden: !crate::assembly_build::occurrence_visible(file, occurrence),
        });
    }
    stack.remove(&definition);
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
    use crate::test_support::parse_text;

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

    /// A nested hierarchy (top -> mid -> leaf) keeps every level: the
    /// recursion guard must not treat the child definition it is about to
    /// build as a cycle and drop the grandchildren. Occurrence labels ride
    /// on the occurrences and through the NAUO name round trip.
    #[test]
    fn builds_nested_levels_and_keeps_occurrence_labels() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#8=APPLICATION_CONTEXT('core data for automotive mechanical design processes');\n\
#9=APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,#8);\n\
#10=PRODUCT('top','top','',(#8));\n\
#11=PRODUCT_DEFINITION_FORMATION('','',#10);\n\
#12=PRODUCT_DEFINITION('design','',#11,#9);\n\
#13=PRODUCT_DEFINITION_SHAPE('','',#12);\n\
#14=SHAPE_DEFINITION_REPRESENTATION(#13,#30);\n\
#16=PRODUCT('mid','mid','',(#8));\n\
#17=PRODUCT_DEFINITION_FORMATION('','',#16);\n\
#18=PRODUCT_DEFINITION('design','',#17,#9);\n\
#19=PRODUCT_DEFINITION_SHAPE('','',#18);\n\
#20=SHAPE_DEFINITION_REPRESENTATION(#19,#40);\n\
#21=PRODUCT('leaf','leaf','',(#8));\n\
#22=PRODUCT_DEFINITION_FORMATION('','',#21);\n\
#23=PRODUCT_DEFINITION('design','',#22,#9);\n\
#24=PRODUCT_DEFINITION_SHAPE('','',#23);\n\
#25=SHAPE_DEFINITION_REPRESENTATION(#24,#50);\n\
#60=CARTESIAN_POINT('',(0.,0.,0.));\n\
#61=CARTESIAN_POINT('',(10.,0.,0.));\n\
#62=CARTESIAN_POINT('',(0.,5.,0.));\n\
#63=DIRECTION('',(0.,0.,1.));\n\
#64=DIRECTION('',(1.,0.,0.));\n\
#80=AXIS2_PLACEMENT_3D('',#60,#63,#64);\n\
#81=AXIS2_PLACEMENT_3D('',#61,#63,#64);\n\
#82=AXIS2_PLACEMENT_3D('',#60,#63,#64);\n\
#83=AXIS2_PLACEMENT_3D('',#62,#63,#64);\n\
#30=SHAPE_REPRESENTATION('',(#80),#9);\n\
#40=SHAPE_REPRESENTATION('',(#82,#81),#9);\n\
#50=SHAPE_REPRESENTATION('',(#83,#71),#9);\n\
#71=MANIFOLD_SOLID_BREP('',#72);\n\
#72=CLOSED_SHELL('',());\n\
#90=NEXT_ASSEMBLY_USAGE_OCCURRENCE('1','mid_occ','',#12,#18,$);\n\
#91=PRODUCT_DEFINITION_SHAPE('Placement','',#90);\n\
#92=ITEM_DEFINED_TRANSFORMATION('','',#82,#80);\n\
#93=( REPRESENTATION_RELATIONSHIP('','',#40,#30) REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#92) SHAPE_REPRESENTATION_RELATIONSHIP() );\n\
#94=CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#93,#91);\n\
#95=NEXT_ASSEMBLY_USAGE_OCCURRENCE('2','leaf_occ','',#18,#23,$);\n\
#96=PRODUCT_DEFINITION_SHAPE('Placement','',#95);\n\
#97=ITEM_DEFINED_TRANSFORMATION('','',#83,#81);\n\
#98=( REPRESENTATION_RELATIONSHIP('','',#50,#40) REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#97) SHAPE_REPRESENTATION_RELATIONSHIP() );\n\
#99=CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#98,#96);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        let tree = assembly_product_tree(&file, &Tolerances::spike())
            .unwrap()
            .expect("assembly tree");
        assert_eq!(tree.name, "top");
        assert_eq!(tree.children.len(), 1);
        let mid = &tree.children[0];
        assert_eq!(mid.name, "mid_occ");
        assert_eq!(mid.child.name, "mid");
        assert_eq!(mid.child.children.len(), 1, "nested occurrence survives");
        let leaf = &mid.child.children[0];
        assert_eq!(leaf.name, "leaf_occ");
        assert_eq!(leaf.child.name, "leaf");
        assert_eq!(leaf.child.parts.len(), 1, "leaf local body");
        // The labels ride through the NAUO names and the nested levels
        // survive a write-then-read cycle.
        let text_out =
            crate::write::write_assembly(&tree, &crate::write::StepWriteOptions::default())
                .unwrap();
        assert!(
            text_out.contains("'mid_occ'"),
            "missing mid label:\n{text_out}"
        );
        assert!(text_out.contains("'leaf_occ'"), "missing leaf label");
        assert_eq!(
            text_out.matches("NEXT_ASSEMBLY_USAGE_OCCURRENCE(").count(),
            2
        );
        let back = parse_text(&text_out);
        assert_eq!(back.assembly().occurrences.len(), 2);
        let back_tree = assembly_product_tree(&back, &Tolerances::spike())
            .unwrap()
            .expect("back tree");
        assert_eq!(back_tree.children.len(), 1);
        assert_eq!(back_tree.children[0].name, "mid_occ");
        assert_eq!(back_tree.children[0].child.children.len(), 1);
        assert_eq!(back_tree.children[0].child.children[0].name, "leaf_occ");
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
