//! Whole-scene kinematics instantiation.
//!
//! Resolves a mechanism state's pair values into link-frame world poses by
//! traversing the joint graph from each component's base link (or its
//! smallest link id when no base link is declared). For a joint between
//! first link A and second link B with pair-frame placements F1 and F2 and
//! pair motion M, the relative transformation is `F1 * M * F2^-1`; the
//! associated link geometry representations are built as bodies and placed
//! with each link's world pose.

use std::collections::{BTreeMap, BTreeSet, VecDeque};

use nalgebra::Matrix3;
use ocad_brep::Body;
use ocad_build::transformed_body;
use ocad_math::{Rigid3, Tolerances};

use crate::brep::BrepError;
use crate::geom::MappedFile;
use crate::kinematics::{
    KinematicLinkRepresentationRecord, KinematicPairRecord, KinematicPairValueRecord,
    KinematicsModel,
};

/// One link instantiated in a kinematic scene.
#[derive(Debug, Clone)]
pub struct KinematicSceneLink {
    /// `KINEMATIC_LINK` entity id.
    pub link: u64,
    /// Resolved kinematic link representation id, when present.
    pub link_representation: Option<u64>,
    /// Associated geometric representation id, when present.
    pub geometry_representation: Option<u64>,
    /// World pose of the link frame.
    pub placement: Rigid3,
    /// Associated link geometry bodies in world coordinates.
    pub bodies: Vec<Body>,
}

/// Whole-scene result of kinematic link instantiation.
#[derive(Debug, Clone, Default)]
pub struct KinematicScene {
    /// Mechanism representation id of the selected state, when present.
    pub mechanism: Option<u64>,
    /// Selected mechanism state representation id, when requested.
    pub state: Option<u64>,
    /// Root link ids (one per connected component), in entity-id order.
    pub roots: Vec<u64>,
    /// Links in entity-id order.
    pub links: Vec<KinematicSceneLink>,
    /// Joints skipped while building scene edges, in entity-id order.
    pub unresolved_joints: Vec<u64>,
    /// Pairs skipped while resolving scene edges, in entity-id order.
    pub unresolved_pairs: Vec<u64>,
}

impl MappedFile {
    /// Instantiates every kinematic link as a placed scene node.
    ///
    /// `state_id` selects a `MECHANISM_STATE_REPRESENTATION` whose
    /// `pair_value` items supply the joint motions; `None` uses the first
    /// pair value per pair from the file. Pairs without a selected value use
    /// identity motion. Each link's world pose is accumulated from its
    /// component's base link (from
    /// `KINEMATIC_PROPERTY_MECHANISM_REPRESENTATION.base`) or its smallest
    /// link id when no base is declared. Link geometry comes from the shape
    /// representation related by `KINEMATIC_LINK_REPRESENTATION_ASSOCIATION`
    /// and is transformed into world coordinates with the link pose.
    /// Unresolved joints and pairs are listed in the returned scene.
    pub fn kinematic_scene(
        &self,
        state_id: Option<u64>,
        t: &Tolerances,
    ) -> Result<KinematicScene, BrepError> {
        let kinematics = &self.kinematics;
        let (state, mechanism, state_items) = match state_id {
            Some(id) => {
                let record = kinematics
                    .mechanism_states
                    .iter()
                    .find(|record| record.entity_id == id)
                    .ok_or(BrepError::Missing("mechanism state"))?;
                (
                    Some(id),
                    record.represented_mechanism,
                    Some(record.items.clone()),
                )
            }
            None => (None, None, None),
        };
        let mut values_by_pair: BTreeMap<u64, &KinematicPairValueRecord> = BTreeMap::new();
        if let Some(items) = &state_items {
            for item in items {
                if let Some(value) = kinematics
                    .pair_values
                    .iter()
                    .find(|value| value.entity_id == *item)
                    && let Some(pair) = value.applies_to_pair
                {
                    values_by_pair.entry(pair).or_insert(value);
                }
            }
        } else {
            for value in &kinematics.pair_values {
                if let Some(pair) = value.applies_to_pair {
                    values_by_pair.entry(pair).or_insert(value);
                }
            }
        }

        let link_ids: BTreeSet<u64> = kinematics.links.iter().map(|link| link.entity_id).collect();
        let mut unresolved_joints = BTreeSet::new();
        let mut unresolved_pairs = BTreeSet::new();
        let mut pairs_by_joint: BTreeMap<u64, Vec<&KinematicPairRecord>> = BTreeMap::new();
        for pair in &kinematics.pairs {
            if let Some(joint) = pair.joint {
                pairs_by_joint.entry(joint).or_default().push(pair);
            } else {
                unresolved_pairs.insert(pair.entity_id);
            }
        }
        let mut edges: Vec<(u64, u64, Rigid3)> = Vec::new();
        for joint in &kinematics.joints {
            let (Some(start), Some(end)) = (joint.edge_start, joint.edge_end) else {
                unresolved_joints.insert(joint.entity_id);
                continue;
            };
            if !link_ids.contains(&start) || !link_ids.contains(&end) {
                unresolved_joints.insert(joint.entity_id);
                continue;
            }
            let Some(pair) = pairs_by_joint
                .get(&joint.entity_id)
                .and_then(|pairs| pairs.first())
                .copied()
            else {
                unresolved_joints.insert(joint.entity_id);
                continue;
            };
            let (Some(item1), Some(item2)) = (pair.transform_item1, pair.transform_item2) else {
                unresolved_joints.insert(joint.entity_id);
                unresolved_pairs.insert(pair.entity_id);
                continue;
            };
            let (Some(first_frame), Some(second_frame)) = (
                self.resolve_rigid_placement(item1),
                self.resolve_rigid_placement(item2),
            ) else {
                unresolved_joints.insert(joint.entity_id);
                unresolved_pairs.insert(pair.entity_id);
                continue;
            };
            let motion = match values_by_pair.get(&pair.entity_id) {
                Some(value) => match self.evaluate_kinematic_pair_motion(value) {
                    Some(motion) => motion,
                    None => {
                        unresolved_joints.insert(joint.entity_id);
                        unresolved_pairs.insert(pair.entity_id);
                        continue;
                    }
                },
                None => Rigid3::identity(),
            };
            let relative = compose(compose(first_frame, motion), inverse(second_frame));
            edges.push((start, end, relative));
        }
        for pair in &kinematics.pairs {
            let Some(joint) = pair.joint else {
                continue;
            };
            if !kinematics
                .joints
                .iter()
                .any(|record| record.entity_id == joint)
                || unresolved_joints.contains(&joint)
            {
                unresolved_pairs.insert(pair.entity_id);
            }
        }

        let mut adjacency: BTreeMap<u64, Vec<(u64, Rigid3)>> =
            link_ids.iter().map(|link| (*link, Vec::new())).collect();
        for (start, end, relative) in edges {
            if start == end {
                continue;
            }
            adjacency.entry(start).or_default().push((end, relative));
            adjacency
                .entry(end)
                .or_default()
                .push((start, inverse(relative)));
        }

        let link_representations: BTreeMap<u64, &KinematicLinkRepresentationRecord> = kinematics
            .link_representations
            .iter()
            .map(|rep| (rep.entity_id, rep))
            .collect();
        let mut base_links = BTreeSet::new();
        for mechanism_rep in &kinematics.property_mechanisms {
            if let (Some(selected), Some(used)) = (mechanism, mechanism_rep.used_representation)
                && used != selected
            {
                continue;
            }
            if let Some(base) = mechanism_rep.base {
                let link = link_representations
                    .get(&base)
                    .and_then(|rep| rep.represented_link)
                    .or_else(|| link_ids.contains(&base).then_some(base));
                if let Some(link) = link
                    && link_ids.contains(&link)
                {
                    base_links.insert(link);
                }
            }
        }

        let mut placements: BTreeMap<u64, Rigid3> = BTreeMap::new();
        let mut roots = Vec::new();
        let mut remaining = link_ids.clone();
        while let Some(seed) = remaining.iter().next().copied() {
            let mut component = Vec::new();
            let mut stack = vec![seed];
            let mut seen = BTreeSet::new();
            while let Some(node) = stack.pop() {
                if !seen.insert(node) {
                    continue;
                }
                component.push(node);
                if let Some(neighbors) = adjacency.get(&node) {
                    for (next, _) in neighbors {
                        if !seen.contains(next) {
                            stack.push(*next);
                        }
                    }
                }
            }
            component.sort_unstable();
            let root = component
                .iter()
                .copied()
                .find(|link| base_links.contains(link))
                .unwrap_or(component[0]);
            roots.push(root);
            let mut queue = VecDeque::new();
            placements.insert(root, Rigid3::identity());
            queue.push_back(root);
            while let Some(node) = queue.pop_front() {
                let current = placements[&node];
                if let Some(neighbors) = adjacency.get(&node) {
                    for (next, relative) in neighbors {
                        if !placements.contains_key(next) {
                            placements.insert(*next, compose(current, *relative));
                            queue.push_back(*next);
                        }
                    }
                }
            }
            for link in component {
                remaining.remove(&link);
            }
        }
        roots.sort_unstable();

        let mut link_reps_by_link: BTreeMap<u64, &KinematicLinkRepresentationRecord> =
            BTreeMap::new();
        for rep in &kinematics.link_representations {
            if let Some(link) = rep.represented_link
                && link_ids.contains(&link)
            {
                link_reps_by_link.entry(link).or_insert(rep);
            }
        }
        let mut links = Vec::with_capacity(kinematics.links.len());
        for link in &kinematics.links {
            let link_id = link.entity_id;
            let link_rep = link_reps_by_link.get(&link_id).copied();
            let geometry_representation = link_rep
                .map(|rep| rep.entity_id)
                .and_then(|rep_id| associated_geometry_representation(kinematics, rep_id));
            let local_bodies = match geometry_representation {
                Some(rep) => self.representation_bodies(rep, t)?,
                None => Vec::new(),
            };
            let placement = placements
                .get(&link_id)
                .copied()
                .unwrap_or_else(Rigid3::identity);
            let bodies = if placement == Rigid3::identity() {
                local_bodies
            } else {
                local_bodies
                    .iter()
                    .map(|body| transformed_body(body, &placement))
                    .collect()
            };
            links.push(KinematicSceneLink {
                link: link_id,
                link_representation: link_rep.map(|rep| rep.entity_id),
                geometry_representation,
                placement,
                bodies,
            });
        }
        Ok(KinematicScene {
            mechanism,
            state,
            roots,
            links,
            unresolved_joints: unresolved_joints.into_iter().collect(),
            unresolved_pairs: unresolved_pairs.into_iter().collect(),
        })
    }
}

fn associated_geometry_representation(
    kinematics: &KinematicsModel,
    relation_id: u64,
) -> Option<u64> {
    for association in &kinematics.link_associations {
        let other = if association.relating == Some(relation_id) {
            association.related
        } else if association.related == Some(relation_id) {
            association.relating
        } else {
            continue;
        };
        let Some(other) = other else {
            continue;
        };
        if !kinematics
            .link_representations
            .iter()
            .any(|rep| rep.entity_id == other)
        {
            return Some(other);
        }
    }
    for association in &kinematics.link_associations {
        if association.relating == Some(relation_id) {
            if let Some(other) = association.related {
                return Some(other);
            }
        }
        if association.related == Some(relation_id) {
            if let Some(other) = association.relating {
                return Some(other);
            }
        }
    }
    None
}

fn compose(first: Rigid3, second: Rigid3) -> Rigid3 {
    Rigid3::new(
        first.rotation * second.rotation,
        first.translation + first.rotation * second.translation,
    )
}

fn inverse(transform: Rigid3) -> Rigid3 {
    let rotation: Matrix3<f64> = transform.rotation.transpose();
    Rigid3::new(rotation, -(rotation * transform.translation))
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::test_support::parse_text;
    use nalgebra::{Point3, Vector3};

    fn body_bounds(body: &Body) -> (Point3<f64>, Point3<f64>) {
        let topo = body.topo();
        let mut min = Point3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
        let mut max = Point3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
        for index in 0..topo.len_vertices() {
            let point = body.point(ocad_topo::VertexId(index as u32)).unwrap();
            min = min.inf(&point);
            max = max.sup(&point);
        }
        (min, max)
    }

    const FIXTURE: &str = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#2=( PLANE_ANGLE_UNIT() NAMED_UNIT(*) SI_UNIT($,.RADIAN.) );\n\
#3=( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2)) REPRESENTATION_CONTEXT('C','3D') );\n\
#10=KINEMATIC_LINK('base');\n\
#11=KINEMATIC_LINK('rod');\n\
#12=KINEMATIC_JOINT('joint',#10,#11);\n\
#20=CARTESIAN_POINT('',(1.,0.,0.));\n\
#21=DIRECTION('',(0.,0.,1.));\n\
#22=DIRECTION('',(1.,0.,0.));\n\
#23=AXIS2_PLACEMENT_3D('',#20,#21,#22);\n\
#24=CARTESIAN_POINT('',(2.,0.,0.));\n\
#25=AXIS2_PLACEMENT_3D('',#24,#21,#22);\n\
#30=CARTESIAN_POINT('',(0.,0.,0.));\n\
#31=AXIS2_PLACEMENT_3D('',#30,#21,#22);\n\
#32=BLOCK('b1',#31,1.,1.,1.);\n\
#33=BLOCK('b2',#31,1.,1.,1.);\n\
#13=RIGID_LINK_REPRESENTATION('base_rep',(#23),#3,#10);\n\
#14=RIGID_LINK_REPRESENTATION('rod_rep',(#25),#3,#11);\n\
#15=REVOLUTE_PAIR('rev','t','',#23,#25,#12,.F.,.F.,.F.,.F.,.F.,.T.);\n\
#16=PAIR_REPRESENTATION_RELATIONSHIP('pair_rel','pair','',#13,#14,#15);\n\
#17=KINEMATIC_TOPOLOGY_STRUCTURE('top',(#10,#11,#12),#3);\n\
#18=MECHANISM_REPRESENTATION('mech',(#16),#3,#17);\n\
#19=PRODUCT_DEFINITION_KINEMATICS('pd','',#13);\n\
#40=KINEMATIC_PROPERTY_MECHANISM_REPRESENTATION(#19,#18,#13);\n\
#41=SHAPE_REPRESENTATION('geom1',(#32),#3);\n\
#42=SHAPE_REPRESENTATION('geom2',(#33),#3);\n\
#43=KINEMATIC_LINK_REPRESENTATION_ASSOCIATION('assoc1','',#13,#41);\n\
#44=KINEMATIC_LINK_REPRESENTATION_ASSOCIATION('assoc2','',#14,#42);\n\
#45=MECHANISM_STATE_REPRESENTATION('turn',(#46),#3,#18);\n\
#46=REVOLUTE_PAIR_VALUE('rv',#15,1.5707963267948966);\n\
#47=MECHANISM_STATE_REPRESENTATION('zero',(),#3,#18);\n\
ENDSEC;\nEND-ISO-10303-21;\n";

    #[test]
    fn kinematic_scene_instantiates_links_with_pair_frames_and_geometry() {
        let file = parse_text(FIXTURE);
        assert!(file.kinematics().validate().is_empty());
        let t = Tolerances::spike();

        let scene = file.kinematic_scene(Some(45), &t).unwrap();
        assert_eq!(scene.state, Some(45));
        assert_eq!(scene.mechanism, Some(18));
        assert_eq!(scene.roots, vec![10]);
        assert_eq!(scene.links.len(), 2);
        assert!(scene.unresolved_joints.is_empty());
        assert!(scene.unresolved_pairs.is_empty());

        let base = &scene.links[0];
        assert_eq!(base.link, 10);
        assert_eq!(base.link_representation, Some(13));
        assert_eq!(base.geometry_representation, Some(41));
        assert_eq!(base.placement, Rigid3::identity());
        assert_eq!(base.bodies.len(), 1);
        let (min, max) = body_bounds(&base.bodies[0]);
        assert!((min - Point3::new(0.0, 0.0, 0.0)).norm() < 1e-9, "{min:?}");
        assert!((max - Point3::new(1.0, 1.0, 1.0)).norm() < 1e-9, "{max:?}");

        let rod = &scene.links[1];
        assert_eq!(rod.link, 11);
        assert_eq!(rod.link_representation, Some(14));
        assert_eq!(rod.geometry_representation, Some(42));
        let point = rod.placement.apply_point(Point3::new(1.0, 0.0, 0.0));
        assert!(
            (point - Point3::new(1.0, -1.0, 0.0)).norm() < 1e-9,
            "{point:?}"
        );
        assert!((rod.placement.translation - Vector3::new(1.0, -2.0, 0.0)).norm() < 1e-9);
        assert_eq!(rod.bodies.len(), 1);
        let (min, max) = body_bounds(&rod.bodies[0]);
        assert!((min - Point3::new(0.0, -2.0, 0.0)).norm() < 1e-9, "{min:?}");
        assert!((max - Point3::new(1.0, -1.0, 1.0)).norm() < 1e-9, "{max:?}");

        let zero = file.kinematic_scene(Some(47), &t).unwrap();
        assert_eq!(zero.roots, vec![10]);
        let rod_zero = &zero.links[1];
        assert_eq!(rod_zero.placement.rotation, Matrix3::identity());
        assert!((rod_zero.placement.translation - Vector3::new(-1.0, 0.0, 0.0)).norm() < 1e-9);
        let (min, max) = body_bounds(&rod_zero.bodies[0]);
        assert!((min - Point3::new(-1.0, 0.0, 0.0)).norm() < 1e-9, "{min:?}");
        assert!((max - Point3::new(0.0, 1.0, 1.0)).norm() < 1e-9, "{max:?}");

        let unselected = file.kinematic_scene(None, &t).unwrap();
        assert_eq!(unselected.state, None);
        assert_eq!(unselected.mechanism, None);
        assert_eq!(unselected.links[1].placement, rod.placement);

        assert!(matches!(
            file.kinematic_scene(Some(999), &t),
            Err(BrepError::Missing("mechanism state"))
        ));
    }

    #[test]
    fn kinematic_scene_reports_unresolved_joint_and_pair() {
        let mut file = parse_text(FIXTURE);
        file.kinematics.pairs[0].transform_item1 = Some(999);
        let t = Tolerances::spike();
        let scene = file.kinematic_scene(Some(45), &t).unwrap();
        assert_eq!(scene.unresolved_joints, vec![12]);
        assert_eq!(scene.unresolved_pairs, vec![15]);
        assert_eq!(scene.roots, vec![10, 11]);
        assert_eq!(scene.links.len(), 2);
        assert!(scene.links.iter().all(|link| link.bodies.len() == 1));
    }
}
