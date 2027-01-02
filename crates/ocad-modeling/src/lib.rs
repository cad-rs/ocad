//! High-level modeling: boolean operations on solid bodies through the
//! reference five-stage pipeline — intersect, split, classify, rebuild,
//! validate — per docs/tech-selection.md TS-20, and the first exact edge
//! blends (O-401/O-402: constant-radius fillets, chamfers and vertex
//! cuts on planar straight-edged solids, circular rims of coaxial
//! cylinder, cone-frustum and apex-cone solids, and circular plane-revolved
//! coaxial wall-pair, sphere-revolved, torus-revolved, plane-sphere,
//! plane-torus, sphere-sphere and torus-sphere rims on general solids)
//! in [`blend`].
//!
//! Kernel crate: pure computation (chapter 6, rule 4). Operations are
//! non-destructive: inputs are immutable, the result is a new [`Body`]
//! (rule 13). Surfaces are shared by value into the result, which is what
//! keeps analytic types analytic (G-01).

mod ball_frame;
pub mod blend;
pub(crate) mod blend_fit;
pub mod boolean;
pub mod builder;
pub(crate) mod chamfer_stripe;
mod delete;
mod delete_conics;
pub(crate) mod extrude;
pub(crate) mod lower_dim;
pub mod offset;
pub mod operations;
pub mod pcurve;
mod pinch;
pub mod port;
mod push;
mod reshape;
pub(crate) mod revolve;
mod same_solid;
pub mod section;
mod settle;
pub(crate) mod skin;
pub mod slice;
mod solids;
pub mod trace;

pub use blend::{
    BlendError, ChamferRequest, ChamferSpec, chamfer, chamfer_edges, fillet, fillet_conic,
    fillet_faces, fillet_g2, fillet_radii, fillet_setback, fillet_setback_g2, fillet_variable,
    full_round, vertex_chamfer,
};
pub use boolean::{BoolError, BoolOp, boolean, fuse_disjoint};
pub use builder::{
    Builder, STAGE_ORDER, StageSnapshot, boolean_with_builder, section_with_builder,
    section_with_builder_ff,
};
pub use offset::{
    EntityRef, NothingHollowed, OffsetError, OffsetJoin, OffsetKind, OffsetOptions,
    OffsetSheetRecord, OffsetSpec, SafeOffset, SheetClass, SheetRole, ShellOptions, ThickenSide,
    max_safe_offset, offset_by_spec, offset_face, offset_face_with_records, offset_per_face,
    offset_per_face_with_records, offset_sheet, offset_sheet_with_records, offset_solid,
    offset_solid_with_records, shell, thicken,
};
pub use operations::{
    ExtrudeOptions, LoftOptions, OperationError, Profile, SweepOptions, delete_faces, draft,
    extrude, height_field_block, loft, move_faces, revolve, screw, sweep,
};
pub use section::{PlaneSection, plane_section};
pub use slice::{Keep, SliceError, SliceResult, SliceTool, slice};
pub use solids::solids_of;
