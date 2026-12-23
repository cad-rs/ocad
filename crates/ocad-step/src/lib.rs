//! STEP reader and writer (TS-24): an incremental ISO 10303-21 lexer, a
//! streaming parser that hands entities to an [`EntitySink`], a geometry
//! mapper that resolves them into [`ocad_geom`] values, unit/uncertainty
//! factors, assembly structure, presentation metadata, the topology-to-B-rep
//! body bridge, and the deterministic body writer (`write`).
//!
//! Kernel crate: pure computation (chapter 6, rule 4) — the caller feeds byte
//! chunks and pulls entities; there is no file I/O here. The generated
//! [`schema`] tables provide AP214/AP242 entity definitions for instance
//! validation; WHERE rules are counted but not evaluated.
//!
//! See docs/requirements.md for the responsibilities of this crate.

mod access;
pub mod annotation;
pub mod annotation_write;
pub mod assembly;
pub mod assembly_build;
pub mod assembly_stream;
pub mod assembly_tree;
pub mod brep;
pub mod csg_write;
pub mod document;
mod entity_table;
mod entity_writer;
pub mod error;
pub mod fea;
pub mod fea_mesh;
pub mod fea_result;
pub mod fea_write;
pub mod feature;
pub mod feature_history;
pub mod feature_write;
pub mod geom;
pub mod groups_write;
pub mod kinematics;
pub mod kinematics_scene;
pub mod kinematics_write;
pub mod lexer;
pub mod mapping;
pub mod mapping_write;
pub mod metadata;
mod ordered_table;
pub mod parser;
pub mod pmi;
pub mod pmi_write;
pub mod read_ledger;
pub mod schema;
pub mod source;
pub mod stats;
pub mod style_write;
pub mod tessellated_write;
#[cfg(test)]
mod test_support;
pub mod units;
pub mod validation;
pub mod validation_write;
pub mod wireframe2d;
pub mod write;

pub use annotation::{
    AnnotationAssociationRecord, AnnotationFillAreaOccurrenceRecord, AnnotationFillAreaRecord,
    AnnotationFontRecord, AnnotationGeometry, AnnotationModel, AnnotationOccurrenceRecord,
    AnnotationPlacement, AnnotationSymbolGeometry, AnnotationSymbolRecord, AnnotationTextGeometry,
    AnnotationTextRecord, AssociationKind, CalloutKind, CalloutRecord, CalloutRelationshipRecord,
    CameraModelRecord, ComplexTriangulatedSurfaceSetRecord, CompositeTextRecord,
    DraughtingModelRecord, DraughtingTitleRecord, DrawingDefinitionRecord, DrawingRevisionRecord,
    DrawingSheetRevisionRecord, DrawingSheetRevisionUsageRecord, LeaderKind, LeaderLineRecord,
    ModelViewRecord, OccurrenceKind, PlanarBoxRecord, SymbolColourRecord, SymbolKind,
    SymbolStyleRecord, SymbolTargetRecord, TessellatedCurveSetRecord,
    TessellatedGeometricSetRecord, ViewVolumeRecord,
};
pub use annotation_write::{write_annotation_step, write_annotation_step_with_external};
pub use assembly::{
    AssemblyModel, ComponentUsageRecord, ComponentUsageSubstituteRecord, InstancePlacement,
    OccurrenceRecord, ProductRecord, Rigid3, Similarity3,
};
pub use assembly_build::{AssemblyBuildOptions, StepAssembly, build_step_assembly};
pub use assembly_stream::{
    StepAssemblyStreamError, StepChunkSource, StepGeometryIndex, read_step_assembly_stream,
};
pub use assembly_tree::assembly_product_tree;
pub use brep::{
    BrepError, csg_body, extruded_area_solid_body, extruded_face_solid_body,
    face_based_surface_model_body, face_based_surface_model_body_with_source,
    revolved_area_solid_body, revolved_face_solid_body, shell_based_wireframe_model_body,
    shell_body, shell_body_with_source, shell_model_body, shell_model_body_with_source, solid_body,
    solid_body_with_source, solid_replica_body, surface_curve_swept_area_solid_body,
    surface_curve_swept_face_solid_body, swept_disk_solid_body,
};
pub use csg_write::{write_csg_step, write_csg_step_with_external};
pub use document::{
    DocumentDomain, raw_entity_bodies, raw_entity_body, stream_document, write_document,
    write_document_with_domain, write_document_with_domains, write_document_with_entities,
};
pub use entity_table::EntityTable;
pub use error::StepError;
pub use fea::{
    FeaAnalysisItemRecord, FeaArbitraryCoordinateSystemRecord, FeaAuxRecord,
    FeaBoundaryVariableValueRecord, FeaConstraintValuesRecord, FeaControlRecord,
    FeaControlResultRelationshipRecord, FeaControlStepRecord, FeaCoordinateSystemRecord,
    FeaCurveElementEndOffsetRecord, FeaCurveElementEndReleaseRecord, FeaCurveElementIntervalRecord,
    FeaCurveElementLocationRecord, FeaCurveElementPropertyRecord, FeaDataEnvironmentRecord,
    FeaElementCoordinateSystemRecord, FeaElementDescriptorRecord,
    FeaElementGeometricRelationshipRecord, FeaElementGroupRecord, FeaElementMaterialRecord,
    FeaElementRecord, FeaFieldValueRecord, FeaFieldVariableKind, FeaFieldVariableValueRecord,
    FeaFreedomCoefficientRecord, FeaFreedomsListRecord, FeaGroupRecord, FeaLoadProcessRecord,
    FeaMassMeasureRecord, FeaMaterialPropertyKind, FeaMaterialPropertyRecord,
    FeaMaterialPropertyRepresentationRecord, FeaModel, FeaModelDefinitionRecord, FeaModelRecord,
    FeaNodalFreedomActionRecord, FeaNodalFreedomValuesRecord, FeaNodeDefinitionRecord,
    FeaNodeGroupRecord, FeaNodeRecord, FeaNodeSetRecord, FeaOutputRequestRecord,
    FeaParametricPointRecord, FeaResultRecord, FeaResultSubStepRecord,
    FeaSectionRelationshipRecord, FeaSinglePointConstraintRecord, FeaStateKind, FeaStateRecord,
    FeaStateRelationshipRecord, FeaStructuralResponsePropertyRecord,
    FeaStructuralResponseRepresentationRecord, FeaValue, FeaVolumeElementLocationRecord,
    FeaVolumeValueAndLocationRecord, FeaVolumeVariableValuesRecord,
};
pub use fea_mesh::{
    FeaElementOrder, FeaElementShape, FeaMesh, FeaMeshElement, FeaMeshIssue, FeaMeshIssueKind,
    FeaMeshNode,
};
pub use fea_result::{
    FeaBoundaryValue, FeaConstraintValue, FeaFieldValue, FeaFieldVariableValue,
    FeaFieldVariableValues, FeaNodalActionValue, FeaNodalValue, FeaResultEvaluation,
    FeaResultIssue, FeaResultIssueKind, FeaVolumeField, FeaVolumePointValue,
};
pub use fea_write::{write_fea_step, write_fea_step_with_external};
pub use feature::{
    ApllPointRecord, ConstructiveGeometryRelationshipRecord,
    ConstructiveGeometryRepresentationRecord, EdgeBlendFilletFixedRadiusRecord,
    FeatureComponentDefinitionRecord, FeatureModel, FeatureRelationKind, FeatureRelationRecord,
    FeatureShapeAspectKind, FeatureShapeAspectRecord, FunctionalParametricHistoryModelRecord,
    ImportedReferenceElementRecord, MakeFromUsageOptionRecord, OperationSequenceRecord,
    ParametricExtrudedFaceSolidRecord, ProductDefinitionFormationRelationshipRecord,
};
pub use feature_history::{
    FeatureHistoryEvaluation, FeatureIssue, FeatureIssueKind, FeatureOperation,
    FeatureOperationKind,
};
pub use feature_write::{write_feature_step, write_feature_step_with_external};
pub use geom::{
    Axis1Frame, AxisFrame, AxisFrame2, BooleanOperator, BooleanResultRecord, BoundRecord,
    CircularClosedProfileRecord, ConnectedEdgeSetRecord, ConnectedFaceSetRecord, CsgBoxDomain,
    CsgPrimitiveKind, CsgPrimitivePlacement, CsgPrimitiveRecord, CsgPrimitiveShape,
    DefinitionalRepresentationRecord, DegeneratePcurveRecord, EdgeBasedWireframeModelRecord,
    EdgeCurveRecord, ExtrudedAreaSolidRecord, ExtrudedFaceSolidRecord, FaceBasedSurfaceModelRecord,
    FaceRecord, GeometricSetReplicaRecord, GeometryMapper, LoopRecord, MappedCurve,
    MappedDirection, MappedFile, MappedModel, MappedPoint, MappedSurface, MappedVector,
    OrientedEdgeRecord, OrientedFaceRecord, OrientedShellRecord, PcurveRecord, PolyLoopRecord,
    RectangularCompositeSurfaceRecord, RevolvedAreaSolidRecord, RevolvedFaceSolidRecord,
    ShellBasedWireframeModelRecord, ShellModelRecord, ShellRecord, SolidRecord, SolidReplicaRecord,
    SurfaceCurveKind, SurfaceCurveRecord, SurfaceCurveSweptAreaSolidRecord,
    SurfaceCurveSweptFaceSolidRecord, SurfacePatchRecord, TransitionCode, VertexLoopRecord,
    VertexPointRecord, VertexShellRecord, WireShellRecord, WireframeRepresentationKind,
    WireframeRepresentationRecord,
};
pub use groups_write::{write_groups_step, write_groups_step_with_external};
pub use kinematics::{
    ContextDependentKinematicLinkRecord, KinematicActuation, KinematicAnalysis, KinematicComponent,
    KinematicJointRecord, KinematicLinkAssociationRecord, KinematicLinkRecord,
    KinematicLinkRepresentationRecord, KinematicMobility, KinematicOrientation,
    KinematicPairRecord, KinematicPairValueRecord, KinematicPropertyMechanismRecord,
    KinematicPropertyRecord, KinematicPropertyRepresentationRecord, KinematicRangeLimit,
    KinematicTopologyKind, KinematicTopologyStructureRecord, KinematicsIssue, KinematicsIssueKind,
    KinematicsModel, MechanismRepresentationRecord, MechanismStateRepresentationRecord,
    OrientedJointRecord, PairRepresentationRelationshipRecord, RotationAboutDirectionRecord,
};
pub use kinematics_scene::{KinematicScene, KinematicSceneLink};
pub use kinematics_write::{write_kinematics_step, write_kinematics_step_with_external};
pub use lexer::{Lexer, Token};
pub use mapping::{
    MappedItemRecord, MappingModel, MappingTransform, MappingTransform2D, MappingTransform3D,
    RepresentationMapRecord,
};
pub use mapping_write::{write_mapping_step, write_mapping_step_with_external};
pub use metadata::{
    AppliedGroupAssignmentRecord, AppliedPresentedItemRecord, AreaInSetRecord, ColourRgb,
    ContextDependentInvisibilityRecord, CurveStyleFontPatternRecord, CurveStyleFontRecord,
    CurveStyleRecord, ExternallyDefinedTextFontRecord, GroupRecord, LayerRecord, MetadataModel,
    PointStyleRecord, PreDefinedItemRecord, PresentationRelationshipRecord,
    PresentationRepresentationRecord, PresentationStyleAssignmentRecord, PresentationViewRecord,
    PresentedItemRepresentationRecord, StyleColour, StyledItemRecord, SurfaceSide,
    SurfaceStyleRecord, SurfaceTextureRepresentationRecord, TextStyleRecord,
    pre_defined_colour_rgb,
};
pub use parser::{Driver, Entity, EntitySink, Param};
pub use pmi::{
    AngularSelection, MaterialRequirement, PmiAnnotationPlane, PmiAttachment, PmiAttachmentAnchor,
    PmiAttachmentTarget, PmiCharacterizedItem, PmiDatum, PmiDatumModifier, PmiDatumReference,
    PmiDatumTarget, PmiDimension, PmiFrame, PmiGeometricTolerance,
    PmiGeometricToleranceRelationship, PmiGeometryAnchor, PmiItemUsage, PmiLimitsAndFits,
    PmiMeasureQualification, PmiModel, PmiQualifier, PmiShapeAspect, PmiShapeAspectRelationship,
    PmiValueFormat, PmiValueRange, ShapeAspectKind, ToleranceKind, ZoneDefinition, ZoneShape,
};
pub use pmi_write::{write_pmi_step, write_pmi_step_with_external, write_pmi_step_with_file};
pub use read_ledger::{Status, WRITE, classify, classify_simple};
pub use schema::{
    Schema, SchemaAttribute, SchemaEntity, SchemaSelectAlternative, SchemaType, SimpleType, ap214,
    ap242, schema_for_file,
};
pub use source::{BodyGroup, BodyLabels, BodySource, MappedBody, SourceTopology};
pub use stats::CountingSink;
pub use style_write::{write_style_step, write_style_step_with_external};
pub use tessellated_write::{write_tessellated_step, write_tessellated_step_with_external};
pub use units::FileUnits;
pub use validation::{
    VALIDATION_RELATIVE_TOLERANCE, ValidationCheck, ValidationCheckStatus, ValidationItemRecord,
    ValidationModel, ValidationPropertyRecord, ValidationQuantity, ValidationTarget,
};
pub use validation_write::{write_validation_step, write_validation_step_with_external};
pub use wireframe2d::Wireframe2DGeometry;
pub use write::{
    StepOccurrence, StepPart, StepProduct, StepSchema, StepWriteOptions, WriteError, WrittenStep,
    WrittenTopology, write_assembly, write_assembly_with_topology, write_mapped_document_step,
    write_mapped_pmi_step, write_parts, write_parts_with_pmi, write_parts_with_topology,
    write_step, write_step_with_topology,
};
