//! The DRAW test-session runtime over the ocad kernel (ported from
//! rcad-draw, whose architecture runs OCCT's original Tcl corpus
//! unchanged).
//!
//! ```text
//! case script --(tclsh, real Tcl)--> the reference check procs (sourced Tcl resources)
//!                                       |
//!                              DRAW command frames (protocol.rs)
//!                                       v
//!                              ocad kernel / modeling
//! ```
//!
//! The library side is everything the tests and the binary share: the frame
//! codec (protocol), the Tcl prelude generator, the tclsh runner, the
//! session name table, the command registry, and the two Rust-native
//! suites (`geometry` / `boolean`). The binary (`main.rs`) is a thin CLI
//! over `list-commands` / `run` / `geometry` / `boolean`.

pub mod anchors;
pub mod bin_reader;
pub mod blend;
pub mod bodies;
pub mod booleans;
pub mod boptest;
pub mod bounds;
pub mod brep_reader;
pub mod brep_writer;
pub mod chamfer;
pub mod checks;
pub mod cirtan;
mod color_names;
pub mod commands;
pub mod convert;
pub mod corpus;
pub mod curves;
pub mod expr;
pub mod extrema;
mod face_split_counts;
pub mod fillet2d;
pub mod harness;
pub mod history;
pub mod intersect;
pub mod law;
pub mod loft;
pub mod offset;
pub mod orientation;
pub mod pipe;
pub mod polecurves;
pub mod poly;
pub mod prelude;
pub mod primitives;
pub mod profile;
pub mod project;
pub mod props;
pub mod protocol;
pub mod registry;
pub mod restore;
pub mod revol;
mod revolved_body;
pub mod runner;
pub mod server;
pub mod session;
pub mod sewing;
pub mod shape_analysis;
pub mod shapes;
mod step_doc;
pub mod suite;
pub mod suite_blend;
pub mod suite_boolean;
pub mod suite_geometry;
pub mod suite_offset;
pub mod surfaces;
pub mod topology;
pub mod topology_ref;
pub mod transform;

pub use registry::Registry;
pub use runner::{RunOptions, RunReport, find_resources, run, run_captured};
