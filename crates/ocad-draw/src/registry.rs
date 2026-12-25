//! The DRAW command table.
//!
//! One entry per reference command registration the ocad kernel can back
//! today; `bind` mirrors the shape store the reference handler performs,
//! so the prelude can reproduce the Tcl variable side effect that every
//! downstream command and every `check*` proc relies on (the reference
//! check procs link each lookup variable to itself with `upvar`). Later
//! command families append here per the corpus slice that needs them.

use crate::blend;
use crate::booleans;
use crate::boptest;
use crate::bounds;
use crate::chamfer;
use crate::checks;
use crate::cirtan;
use crate::commands;
use crate::convert;
use crate::curves;
use crate::extrema;
use crate::fillet2d;
use crate::harness;
use crate::history;
use crate::intersect;
use crate::law;
use crate::loft;
use crate::offset;
use crate::orientation;
use crate::pipe;
use crate::polecurves;
use crate::poly;
use crate::primitives;
use crate::profile;
use crate::project;
use crate::props;
use crate::restore;
use crate::revol;
use crate::session::Session;
use crate::sewing;
use crate::shape_analysis;
use crate::shapes;
use crate::surfaces;
use crate::topology;
use crate::topology_ref;
use crate::transform;

/// The reference Tcl-variable side effect a command's handler performs,
/// which the prelude reproduces (the store lands as
/// `Tcl_SetVar(name, name, 0)`, every DRAW variable being a same-named
/// Tcl global).
#[derive(Debug, Clone, Copy)]
pub enum Bind {
    /// The single-carrier form (the result stored under the first
    /// argument's name — the reference's `a[1]` IS ocad's `args[0]`, the
    /// command word excluded).
    Arg,
    /// The `copy`/`renamevar` handler: storing null unsets the source Tcl
    /// variable and storing the moved drawable mints the destination one.
    /// The handler has already moved the drawable server-side by the time
    /// the prelude runs, so the source names must be captured BEFORE the
    /// RPC.
    Rename,
    /// The solutions-mint form (`intersect`): every result word that
    /// answers `isdraw` becomes a same-named Tcl variable.
    ResultWords,
    /// Trailing numeric output arguments (`bounds c t1 t2`, `bounds s u1
    /// u2 v1 v2`): each numeric variable mirrors into Tcl under its own
    /// name.
    TailNums,
    /// The variable removal (`unset`): the handler erased the server-side
    /// entries; the prelude follows through the renamed Tcl builtin.
    UnsetWords,
}

pub struct Command {
    pub name: &'static str,
    /// The OCCT Tcl-variable side effect the prelude must mirror.
    pub bind: Option<Bind>,
    pub handler: fn(&mut Session, &[String]) -> Result<String, String>,
}

pub struct Registry {
    commands: Vec<Command>,
}

/// Visualization / environment command names accepted as no-ops (the
/// rcad-draw batch whitelist): the corpus `checkview` legs reach these
/// through the reference's own view procs, which the runner sources.
/// Every word only drives the viewer; none has its RESULT captured in the
/// corpus slices so far, so a no-op never invents a verdict.
const NOOP_COMMANDS: &[&str] = &[
    "smallview",
    "delete",
    "view",
    "don",
    "normals",
    "fitview",
    "disp",
    "vdrawtext",
    "pload",
    "vselect",
    "color",
    "hcolor",
    "pr",
    "pl",
    "pd",
    "pu",
    "md",
    "mu",
    "top",
    "2dpl",
    "2dpd",
    "2dpr",
    "2dpu",
    "2dmu",
    "2dmd",
    "fu",
    "fd",
    "grid",
    "focal",
    "dtext",
    "dptv",
    "ptv",
    "dflush",
    "dfont",
    "repaint",
    "dmode",
    // The display/dump halves of `checkview -display ... -path ...`: real
    // viewer commands in OCCT, display-only for the ocad runtime.
    "display",
    "xwd",
    "vdump",
    "vinit",
    "vclear",
    "vdisplay",
    "vfit",
    "fit",
    "2dfit",
    "zoom",
    "2dzoom",
    "erase",
    "clear",
    "2dclear",
    "donly",
    "dall",
    "isos",
];

impl Registry {
    /// The command surface of the first corpus slice (construction, census,
    /// props, rigid transforms, direct booleans). Batch 0 delivered `box` +
    /// `nbshapes`; the boolean families landed with the two-box pins.
    pub fn batch0() -> Self {
        let mut registry = Registry {
            commands: vec![
                Command {
                    name: "box",
                    bind: Some(Bind::Arg),
                    handler: commands::box_cmd,
                },
                Command {
                    name: "nbshapes",
                    bind: None,
                    handler: commands::nbshapes,
                },
                Command {
                    name: "directory",
                    bind: None,
                    handler: commands::directory,
                },
                Command {
                    name: "unset",
                    bind: Some(Bind::UnsetWords),
                    handler: commands::unset,
                },
                Command {
                    name: "isdraw",
                    bind: None,
                    handler: commands::isdraw,
                },
                Command {
                    name: "dset",
                    bind: Some(Bind::Arg),
                    handler: commands::dset,
                },
                Command {
                    name: "dval",
                    bind: None,
                    handler: commands::dval,
                },
                Command {
                    name: "protect",
                    bind: None,
                    handler: commands::protect,
                },
                Command {
                    name: "isprot",
                    bind: None,
                    handler: commands::isprot,
                },
                Command {
                    name: "whatis",
                    bind: None,
                    handler: props::whatis,
                },
                Command {
                    name: "vprops",
                    bind: None,
                    handler: props::vprops,
                },
                Command {
                    name: "sprops",
                    bind: None,
                    handler: props::sprops,
                },
                Command {
                    name: "lprops",
                    bind: None,
                    handler: props::lprops,
                },
                // The harness command the corpus `<group>/begin` scripts
                // arm in the reference's basic command library.
                // `dchrono`/`dlog`/`decho`/`meminfo` follow with the corpus
                // slices that reference them.
                Command {
                    name: "cpulimit",
                    bind: None,
                    handler: harness::cpulimit,
                },
                Command {
                    name: "ttranslate",
                    bind: None,
                    handler: transform::ttranslate,
                },
                Command {
                    name: "trotate",
                    bind: None,
                    handler: transform::trotate,
                },
                Command {
                    name: "tscale",
                    bind: None,
                    handler: transform::tscale,
                },
                // The curve-carrier slice of the reference's curve command
                // library. Every constructor stores under a[1] -> bind = Arg.
                Command {
                    name: "point",
                    bind: Some(Bind::Arg),
                    handler: curves::point,
                },
                Command {
                    name: "line",
                    bind: Some(Bind::Arg),
                    handler: curves::line,
                },
                Command {
                    name: "circle",
                    bind: Some(Bind::Arg),
                    handler: curves::circle,
                },
                Command {
                    name: "length",
                    bind: None,
                    handler: curves::length,
                },
                Command {
                    name: "coord",
                    bind: None,
                    handler: curves::coord,
                },
                Command {
                    name: "cvalue",
                    bind: None,
                    handler: curves::cvalue,
                },
                Command {
                    name: "2dcvalue",
                    bind: None,
                    handler: curves::value2d,
                },
                Command {
                    name: "translate",
                    bind: None,
                    handler: curves::translate,
                },
                Command {
                    name: "rotate",
                    bind: None,
                    handler: curves::rotate,
                },
                Command {
                    name: "pmirror",
                    bind: None,
                    handler: curves::pmirror,
                },
                Command {
                    name: "lmirror",
                    bind: None,
                    handler: curves::lmirror,
                },
                Command {
                    name: "smirror",
                    bind: None,
                    handler: curves::smirror,
                },
                Command {
                    name: "pscale",
                    bind: None,
                    handler: curves::pscale,
                },
                Command {
                    name: "trim",
                    bind: None,
                    handler: curves::trim,
                },
                Command {
                    name: "dump",
                    bind: None,
                    handler: curves::dump,
                },
                Command {
                    name: "countshapes",
                    bind: None,
                    handler: commands::countshapes,
                },
                Command {
                    name: "distmini",
                    bind: None,
                    handler: extrema::distmini,
                },
                Command {
                    name: "bounding",
                    bind: None,
                    handler: bounds::bounding,
                },
                Command {
                    name: "reverse",
                    bind: None,
                    handler: curves::reverse,
                },
                Command {
                    name: "convert",
                    bind: Some(Bind::Arg),
                    handler: convert::convert,
                },
                Command {
                    name: "nurbsconvert",
                    bind: Some(Bind::Arg),
                    handler: convert::nurbsconvert,
                },
                Command {
                    name: "ellipse",
                    bind: Some(Bind::Arg),
                    handler: curves::ellipse,
                },
                Command {
                    name: "parabola",
                    bind: Some(Bind::Arg),
                    handler: curves::parabola,
                },
                Command {
                    name: "hyperbola",
                    bind: Some(Bind::Arg),
                    handler: curves::hyperbola,
                },
                Command {
                    name: "2dtranslate",
                    bind: None,
                    handler: curves::translate2d,
                },
                Command {
                    name: "2drotate",
                    bind: None,
                    handler: curves::rotate2d,
                },
                Command {
                    name: "2dpmirror",
                    bind: None,
                    handler: curves::pmirror2d,
                },
                Command {
                    name: "2dlmirror",
                    bind: None,
                    handler: curves::lmirror2d,
                },
                Command {
                    name: "2dpscale",
                    bind: None,
                    handler: curves::pscale2d,
                },
                Command {
                    name: "offset",
                    bind: Some(Bind::Arg),
                    handler: curves::offset,
                },
                // The pole-curve constructors (the reference's
                // `polecurve`/`polecurve2d` commands). Every constructor
                // stores under a[1] -> bind = Arg.
                Command {
                    name: "bsplinecurve",
                    bind: Some(Bind::Arg),
                    handler: polecurves::bsplinecurve,
                },
                Command {
                    name: "beziercurve",
                    bind: Some(Bind::Arg),
                    handler: polecurves::beziercurve,
                },
                Command {
                    name: "2dbsplinecurve",
                    bind: Some(Bind::Arg),
                    handler: polecurves::bsplinecurve2d,
                },
                Command {
                    name: "2dbeziercurve",
                    bind: Some(Bind::Arg),
                    handler: polecurves::beziercurve2d,
                },
                // The in-place pole-curve edits: they mutate the stored
                // carrier, so no rebind rides along.
                Command {
                    name: "incdeg",
                    bind: None,
                    handler: polecurves::incdeg,
                },
                Command {
                    name: "insertknot",
                    bind: None,
                    handler: polecurves::insertknot,
                },
                Command {
                    name: "remknot",
                    bind: None,
                    handler: polecurves::remknot,
                },
                Command {
                    name: "cmovepoint",
                    bind: None,
                    handler: polecurves::cmovepoint,
                },
                Command {
                    name: "cmovetangent",
                    bind: None,
                    handler: polecurves::cmovetangent,
                },
                Command {
                    name: "insertpole",
                    bind: None,
                    handler: polecurves::insertpole,
                },
                // The 2D tangency slice (the reference's curve-tangency
                // command library): the qualified carriers store under
                // a[1] -> bind = Arg. `circ2d3Tan` stores the solution
                // circles name_1..N server-side only (the reference handler
                // stores those Tcl variables; the corpus reads them back
                // through checklength alone).
                Command {
                    name: "qcircle",
                    bind: Some(Bind::Arg),
                    handler: cirtan::qcircle,
                },
                Command {
                    name: "qline",
                    bind: Some(Bind::Arg),
                    handler: cirtan::qline,
                },
                Command {
                    name: "circ2d3Tan",
                    bind: None,
                    handler: cirtan::circ2d3_tan,
                },
                // `checkview` without a viewer: the reference binary run
                // headless errors with its own "View 1 doesn't exists!" at
                // the screenshot arm — our runtime carries no viewer either,
                // so the same error keeps viewer-dependent cases honestly
                // environment-skipped.
                Command {
                    name: "checkview",
                    bind: None,
                    handler: commands::checkview_headless,
                },
                Command {
                    name: "copy",
                    bind: Some(Bind::Rename),
                    handler: commands::copy,
                },
                Command {
                    name: "renamevar",
                    bind: Some(Bind::Rename),
                    handler: commands::renamevar,
                },
                // The restore/project slice: the reference-format RLE
                // reader (restore.rs), the pcurve projection (project.rs)
                // and the surface carriers (surfaces.rs). Every constructor
                // stores under a[1] -> bind = Arg (restore echoes its own
                // name argument, so the prelude rebind matches the
                // reference's store-under-own-name side effect).
                Command {
                    name: "restore",
                    bind: Some(Bind::Arg),
                    handler: restore::restore,
                },
                // The shape-file legs of the same family: the reference
                // registers `binrestore` as a plain alias of `readbrep`,
                // one handler probing the file head for the ASCII marker
                // (the binary leg is the BinTools container reader).
                Command {
                    name: "readbrep",
                    bind: Some(Bind::Arg),
                    handler: restore::readbrep,
                },
                Command {
                    name: "binrestore",
                    bind: Some(Bind::Arg),
                    handler: restore::readbrep,
                },
                // The write legs of the same family: one handler, the
                // reference registers `binsave` as the binary-forced
                // alias of `writebrep`.
                Command {
                    name: "writebrep",
                    bind: Some(Bind::Arg),
                    handler: restore::writebrep,
                },
                Command {
                    name: "binsave",
                    bind: Some(Bind::Arg),
                    handler: restore::binsave,
                },
                Command {
                    name: "project",
                    bind: Some(Bind::Arg),
                    handler: project::project,
                },
                Command {
                    name: "revsurf",
                    bind: Some(Bind::Arg),
                    handler: surfaces::revsurf,
                },
                Command {
                    name: "svalue",
                    bind: None,
                    handler: surfaces::svalue,
                },
                Command {
                    name: "mkface",
                    bind: Some(Bind::Arg),
                    handler: surfaces::mkface,
                },
                // The iso-grid slice (the reference's surface command library):
                // plane under a[1] -> Arg; the degree/pole edits mutate the
                // stored carrier in place; nbiso is viewer state; the iso
                // extracts store under a[1] -> Arg.
                Command {
                    name: "plane",
                    bind: Some(Bind::Arg),
                    handler: surfaces::plane,
                },
                Command {
                    name: "incudeg",
                    bind: None,
                    handler: surfaces::incudeg,
                },
                Command {
                    name: "incvdeg",
                    bind: None,
                    handler: surfaces::incvdeg,
                },
                Command {
                    name: "movep",
                    bind: None,
                    handler: surfaces::movep,
                },
                Command {
                    name: "nbiso",
                    bind: None,
                    handler: surfaces::nbiso,
                },
                Command {
                    name: "uiso",
                    bind: Some(Bind::Arg),
                    handler: surfaces::uiso,
                },
                Command {
                    name: "viso",
                    bind: Some(Bind::Arg),
                    handler: surfaces::viso,
                },
                // The law/polygon/2dproj slice: the law grid 1D spline
                // (law under a[1] -> Arg), the in-place movelaw edit, the
                // 2D point projection (ext_N stored server-side, echo on
                // the result channel), and the 2D polygon commands.
                Command {
                    name: "law",
                    bind: Some(Bind::Arg),
                    handler: law::law,
                },
                Command {
                    name: "movelaw",
                    bind: None,
                    handler: law::movelaw,
                },
                Command {
                    name: "2dproj",
                    bind: None,
                    handler: law::proj2d,
                },
                Command {
                    name: "polygon2d",
                    bind: Some(Bind::Arg),
                    handler: poly::polygon2d,
                },
                Command {
                    name: "addpolygonnode",
                    bind: None,
                    handler: poly::addpolygonnode,
                },
                Command {
                    name: "polygonprops",
                    bind: None,
                    handler: poly::polygonprops,
                },
                // The BOPTest object/tool lists (the reference's BOPTest
                // object command library).
                Command {
                    name: "baddobjects",
                    bind: None,
                    handler: boptest::baddobjects,
                },
                Command {
                    name: "baddtools",
                    bind: None,
                    handler: boptest::baddtools,
                },
                Command {
                    name: "baddcompound",
                    bind: None,
                    handler: boptest::baddcompound,
                },
                Command {
                    name: "baddctools",
                    bind: None,
                    handler: boptest::baddctools,
                },
                Command {
                    name: "bclearobjects",
                    bind: None,
                    handler: boptest::bclearobjects,
                },
                Command {
                    name: "bcleartools",
                    bind: None,
                    handler: boptest::bcleartools,
                },
                Command {
                    name: "bclear",
                    bind: None,
                    handler: boptest::bclear,
                },
                // The BOPTest option state commands.
                Command {
                    name: "boptions",
                    bind: None,
                    handler: boptest::boptions,
                },
                Command {
                    name: "bfuzzyvalue",
                    bind: None,
                    handler: boptest::bfuzzyvalue,
                },
                Command {
                    name: "brunparallel",
                    bind: None,
                    handler: boptest::brunparallel,
                },
                Command {
                    name: "bnondestructive",
                    bind: None,
                    handler: boptest::bnondestructive,
                },
                Command {
                    name: "bglue",
                    bind: None,
                    handler: boptest::bglue,
                },
                Command {
                    name: "bdrawwarnshapes",
                    bind: None,
                    handler: boptest::bdrawwarnshapes,
                },
                Command {
                    name: "bcheckinverted",
                    bind: None,
                    handler: boptest::bcheckinverted,
                },
                Command {
                    name: "buseobb",
                    bind: None,
                    handler: boptest::buseobb,
                },
                Command {
                    name: "bsimplify",
                    bind: None,
                    handler: boptest::bsimplify,
                },
                // The BOPTest consumers over the object/tool lists.
                Command {
                    name: "bbop",
                    bind: Some(Bind::Arg),
                    handler: boptest::bbop,
                },
                Command {
                    name: "buildbop",
                    bind: Some(Bind::Arg),
                    handler: boptest::buildbop,
                },
                Command {
                    name: "bapibop",
                    bind: Some(Bind::Arg),
                    handler: boptest::bapibop,
                },
                Command {
                    name: "invert",
                    bind: None,
                    handler: commands::noop,
                },
                // The partition pair (the reference's BOPTest partition
                // command library): the edge partition prepared by the
                // filler and built into the named result shape.
                Command {
                    name: "bfillds",
                    bind: None,
                    handler: boptest::bfillds,
                },
                Command {
                    name: "bbuild",
                    bind: Some(Bind::Arg),
                    handler: boptest::bbuild,
                },
                // The bare face-face section probe (the reference's
                // BOPTest boolean command library).
                Command {
                    name: "bopcurves",
                    bind: None,
                    handler: boptest::bopcurves,
                },
                // The wire rebuild (the reference's basic topology
                // commands).
                Command {
                    name: "wire",
                    bind: None,
                    handler: boptest::wire,
                },
                // The shape-orientation family (the reference shape
                // commands' shared handler).
                Command {
                    name: "orientation",
                    bind: None,
                    handler: orientation::orientation,
                },
                Command {
                    name: "treverse",
                    bind: None,
                    handler: orientation::treverse,
                },
                Command {
                    name: "complement",
                    bind: None,
                    handler: orientation::complement,
                },
                // The topology builders (the reference's topology command
                // library).
                Command {
                    name: "mkplane",
                    bind: Some(Bind::Arg),
                    handler: topology::mkplane,
                },
                Command {
                    name: "add",
                    bind: None,
                    handler: topology::add,
                },
                Command {
                    name: "prism",
                    bind: Some(Bind::Arg),
                    handler: topology::prism,
                },
                Command {
                    name: "revol",
                    bind: Some(Bind::Arg),
                    handler: revol::revol,
                },
                Command {
                    name: "profile",
                    bind: Some(Bind::Arg),
                    handler: profile::profile,
                },
                Command {
                    name: "vertex",
                    bind: Some(Bind::Arg),
                    handler: topology::vertex,
                },
                Command {
                    name: "edge",
                    bind: Some(Bind::Arg),
                    handler: topology::edge,
                },
                Command {
                    name: "polyline",
                    bind: Some(Bind::Arg),
                    handler: topology::polyline,
                },
                Command {
                    name: "compound",
                    bind: None,
                    handler: topology::compound,
                },
                Command {
                    name: "shape",
                    bind: None,
                    handler: topology::shape,
                },
                Command {
                    name: "emptycopy",
                    bind: None,
                    handler: topology::emptycopy,
                },
                Command {
                    name: "bopaddpcs",
                    bind: Some(Bind::Arg),
                    handler: topology::bopaddpcs,
                },
                Command {
                    name: "btolx",
                    bind: Some(Bind::Arg),
                    handler: topology::btolx,
                },
                Command {
                    name: "breducetolerance",
                    bind: Some(Bind::Arg),
                    handler: topology::breducetolerance,
                },
                Command {
                    name: "halfspace",
                    bind: Some(Bind::Arg),
                    handler: topology::halfspace,
                },
                Command {
                    name: "compare",
                    bind: None,
                    handler: topology::compare,
                },
                Command {
                    name: "mkvolume",
                    bind: Some(Bind::Arg),
                    handler: topology::mkvolume,
                },
                Command {
                    name: "fsameparameter",
                    bind: None,
                    handler: topology::tolerance_noop,
                },
                Command {
                    name: "updatetolerance",
                    bind: None,
                    handler: topology::tolerance_noop,
                },
                // The section operation (the reference's BOP command
                // library): the intersection curves as an edge body.
                Command {
                    name: "bsection",
                    bind: Some(Bind::Arg),
                    handler: booleans::bsection,
                },
                Command {
                    name: "bopsection",
                    bind: Some(Bind::Arg),
                    handler: booleans::bopsection,
                },
                // The transform mirror (the reference's transform command
                // family, improper half).
                Command {
                    name: "tmirror",
                    bind: Some(Bind::Arg),
                    handler: transform::tmirror,
                },
                // The shape-tolerance report (the reference's shape
                // analysis command library).
                Command {
                    name: "tolerance",
                    bind: None,
                    handler: shape_analysis::tolerance,
                },
                Command {
                    name: "maxtolerance",
                    bind: None,
                    handler: shape_analysis::maxtolerance,
                },
                // The edge-overlap check (SWDRAW's shape-fix checks).
                Command {
                    name: "checkoverlapedges",
                    bind: None,
                    handler: checks::checkoverlapedges,
                },
                // The deep-copy pairs (the reference basic commands).
                Command {
                    name: "tcopy",
                    bind: None,
                    handler: commands::tcopy,
                },
                // The reference's direct boolean operations: the result
                // shape goes to a[1], hence bind = Arg.
                Command {
                    name: "bcommon",
                    bind: Some(Bind::Arg),
                    handler: booleans::bcommon,
                },
                Command {
                    name: "bfuse",
                    bind: Some(Bind::Arg),
                    handler: booleans::bfuse,
                },
                Command {
                    name: "bcut",
                    bind: Some(Bind::Arg),
                    handler: booleans::bcut,
                },
                // The staged boolean family (`bopsmt`): `bop s1 s2` stores
                // the pair, the builders read it — the result name is a[0]
                // (bind = Arg), like the direct operations above.
                Command {
                    name: "bop",
                    bind: None,
                    handler: booleans::bop,
                },
                Command {
                    name: "bopcommon",
                    bind: Some(Bind::Arg),
                    handler: booleans::bopcommon,
                },
                Command {
                    name: "bopfuse",
                    bind: Some(Bind::Arg),
                    handler: booleans::bopfuse,
                },
                Command {
                    name: "bopcut",
                    bind: Some(Bind::Arg),
                    handler: booleans::bopcut,
                },
                Command {
                    name: "boptuc",
                    bind: Some(Bind::Arg),
                    handler: booleans::boptuc,
                },
                // The validity command (the reference's check command library).
                Command {
                    name: "checkshape",
                    bind: None,
                    handler: checks::checkshape,
                },
                Command {
                    name: "asserttopology",
                    bind: None,
                    handler: topology_ref::asserttopology,
                },
                Command {
                    name: "bopcheck",
                    bind: None,
                    handler: checks::bopcheck,
                },
                Command {
                    name: "QACheckBends",
                    bind: None,
                    handler: checks::qacheckbends,
                },
                // The argument-check stub: the reference's checker has no
                // ocad host yet, so the command stays silent and the
                // corpus case's own checks decide (the rcad-draw shape).
                Command {
                    name: "bopargcheck",
                    bind: None,
                    handler: commands::noop,
                },
                // The shape-count command (the reference's basic shape
                // commands): per-kind entity counts of one shape.
                Command {
                    name: "nbshapes",
                    bind: None,
                    handler: checks::nbshapes,
                },
                // The section-quality check (the reference's BOP test
                // check library): odd-weight vertices of one shape.
                Command {
                    name: "checksection",
                    bind: None,
                    handler: checks::checksection,
                },
                // The primitive builders (the reference's primitive command
                // library): only the `p`-prefixed solid forms; the bare
                // names belong to the analytic-surface family (the
                // reference's `anasurface` handler).
                Command {
                    name: "pcylinder",
                    bind: None,
                    handler: primitives::pcylinder,
                },
                Command {
                    name: "pcone",
                    bind: None,
                    handler: primitives::pcone,
                },
                Command {
                    name: "wedge",
                    bind: None,
                    handler: primitives::wedge,
                },
                Command {
                    name: "cylinder",
                    bind: None,
                    handler: surfaces::cylinder,
                },
                Command {
                    name: "psphere",
                    bind: None,
                    handler: shapes::psphere,
                },
                Command {
                    name: "intersect",
                    bind: Some(Bind::ResultWords),
                    handler: intersect::intersect,
                },
                Command {
                    name: "extrema",
                    bind: None,
                    handler: extrema::extrema,
                },
                // The projection distance check (the reference's projection
                // command library).
                Command {
                    name: "xdistcs",
                    bind: None,
                    handler: extrema::xdistcs,
                },
                Command {
                    name: "proj",
                    bind: None,
                    handler: extrema::proj,
                },
                Command {
                    name: "ptorus",
                    bind: None,
                    handler: shapes::ptorus,
                },
                Command {
                    name: "sphere",
                    bind: None,
                    handler: surfaces::sphere,
                },
                Command {
                    name: "cone",
                    bind: None,
                    handler: surfaces::cone,
                },
                Command {
                    name: "torus",
                    bind: None,
                    handler: surfaces::torus,
                },
                Command {
                    name: "explode",
                    bind: None,
                    handler: shapes::explode,
                },
                Command {
                    name: "encoderegularity",
                    bind: None,
                    handler: shapes::encoderegularity,
                },
                Command {
                    name: "pipe",
                    bind: None,
                    handler: pipe::pipe,
                },
                Command {
                    name: "nexplode",
                    bind: None,
                    handler: shapes::nexplode,
                },
                Command {
                    name: "sewing",
                    bind: None,
                    handler: sewing::sewing,
                },
                Command {
                    name: "blend",
                    bind: None,
                    handler: blend::blend,
                },
                Command {
                    name: "bfuseblend",
                    bind: Some(Bind::Arg),
                    handler: blend::bfuseblend,
                },
                Command {
                    name: "bcutblend",
                    bind: Some(Bind::Arg),
                    handler: blend::bcutblend,
                },
                Command {
                    name: "tolblend",
                    bind: None,
                    handler: blend::tolblend,
                },
                Command {
                    name: "continuityblend",
                    bind: None,
                    handler: blend::continuityblend,
                },
                Command {
                    name: "mkevol",
                    bind: None,
                    handler: blend::mkevol,
                },
                Command {
                    name: "updatevol",
                    bind: None,
                    handler: blend::updatevol,
                },
                Command {
                    name: "buildevol",
                    bind: None,
                    handler: blend::buildevol,
                },
                Command {
                    name: "chamf",
                    bind: Some(Bind::Arg),
                    handler: chamfer::chamf,
                },
                Command {
                    name: "fillet2d",
                    bind: Some(Bind::Arg),
                    handler: fillet2d::fillet2d,
                },
                Command {
                    name: "chamfer2d",
                    bind: Some(Bind::Arg),
                    handler: fillet2d::chamfer2d,
                },
                Command {
                    name: "mksurface",
                    bind: Some(Bind::Arg),
                    handler: shapes::mksurface,
                },
                Command {
                    name: "mkcurve",
                    bind: Some(Bind::Arg),
                    handler: shapes::mkcurve,
                },
                Command {
                    name: "mkedge",
                    bind: None,
                    handler: shapes::mkedge,
                },
                Command {
                    name: "pcurve",
                    bind: None,
                    handler: shapes::pcurve,
                },
                Command {
                    name: "trimu",
                    bind: Some(Bind::Arg),
                    handler: shapes::trimu,
                },
                Command {
                    name: "trimv",
                    bind: Some(Bind::Arg),
                    handler: shapes::trimv,
                },
                Command {
                    name: "bounds",
                    bind: Some(Bind::TailNums),
                    handler: shapes::bounds,
                },
                Command {
                    name: "removeloc",
                    bind: None,
                    handler: shapes::removeloc,
                },
                Command {
                    name: "extsurf",
                    bind: None,
                    handler: shapes::extsurf,
                },
                Command {
                    name: "OCC20766",
                    bind: None,
                    handler: surfaces::occ20766_plane,
                },
                Command {
                    name: "clpoles",
                    bind: None,
                    handler: shapes::noop,
                },
                Command {
                    name: "vsetdispmode",
                    bind: None,
                    handler: shapes::noop,
                },
                Command {
                    name: "dsetsignal",
                    bind: None,
                    handler: shapes::noop,
                },
                Command {
                    name: "dchrono",
                    bind: None,
                    handler: shapes::noop,
                },
                Command {
                    name: "brestore",
                    bind: None,
                    handler: shapes::brestore,
                },
                Command {
                    name: "offsetparameter",
                    bind: None,
                    handler: offset::offsetparameter,
                },
                Command {
                    name: "offsetload",
                    bind: None,
                    handler: offset::offsetload,
                },
                Command {
                    name: "offsetonface",
                    bind: None,
                    handler: offset::offsetonface,
                },
                Command {
                    name: "offsetperform",
                    bind: Some(Bind::Arg),
                    handler: offset::offsetperform,
                },
                Command {
                    name: "offsetshape",
                    bind: Some(Bind::Arg),
                    handler: offset::offsetshape,
                },
                Command {
                    name: "offsetcompshape",
                    bind: Some(Bind::Arg),
                    handler: offset::offsetcompshape,
                },
                Command {
                    name: "thickshell",
                    bind: Some(Bind::Arg),
                    handler: offset::thickshell,
                },
                Command {
                    name: "mkoffsetshape",
                    bind: Some(Bind::Arg),
                    handler: offset::mkoffsetshape,
                },
                Command {
                    name: "offsetshapesimple",
                    bind: Some(Bind::Arg),
                    handler: offset::offsetshapesimple,
                },
                Command {
                    name: "unifysamedom",
                    bind: Some(Bind::Arg),
                    handler: offset::unifysamedom,
                },
                Command {
                    name: "beziersurf",
                    bind: Some(Bind::Arg),
                    handler: surfaces::beziersurf,
                },
                Command {
                    name: "bsplinesurf",
                    bind: Some(Bind::Arg),
                    handler: surfaces::bsplinesurf,
                },
                Command {
                    name: "upbsplinesurf",
                    bind: Some(Bind::Arg),
                    handler: surfaces::upbsplinesurf,
                },
                Command {
                    name: "vpbsplinesurf",
                    bind: Some(Bind::Arg),
                    handler: surfaces::vpbsplinesurf,
                },
                Command {
                    name: "uvpbsplinesurf",
                    bind: Some(Bind::Arg),
                    handler: surfaces::uvpbsplinesurf,
                },
                Command {
                    name: "settolerance",
                    bind: None,
                    handler: shapes::settolerance,
                },
                Command {
                    name: "thrusections",
                    bind: Some(Bind::Arg),
                    handler: loft::thrusections,
                },
                Command {
                    name: "setfillhistory",
                    bind: None,
                    handler: history::setfillhistory,
                },
                Command {
                    name: "savehistory",
                    bind: None,
                    handler: history::savehistory,
                },
                Command {
                    name: "modified",
                    bind: Some(Bind::Arg),
                    handler: history::modified,
                },
                Command {
                    name: "generated",
                    bind: Some(Bind::Arg),
                    handler: history::generated,
                },
                Command {
                    name: "isdeleted",
                    bind: None,
                    handler: history::isdeleted,
                },
            ]
            .into_iter()
            // The visualization / environment whitelist: registered no-ops
            // so a corpus case's display calls do not abort the run.
            .chain(NOOP_COMMANDS.iter().map(|name| Command {
                name,
                bind: None,
                handler: commands::noop,
            }))
            .collect(),
        };
        crate::step_doc::register_commands(&mut registry.commands);
        registry
    }

    pub fn get(&self, name: &str) -> Option<&Command> {
        self.commands.iter().find(|c| c.name == name)
    }

    pub fn names(&self) -> impl Iterator<Item = &'static str> + '_ {
        self.commands.iter().map(|c| c.name)
    }

    pub fn commands(&self) -> &[Command] {
        &self.commands
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn slice_commands_are_registered() {
        let reg = Registry::batch0();
        for name in [
            "box",
            "nbshapes",
            "bfuse",
            "bcut",
            "bcommon",
            "vprops",
            "sprops",
            "lprops",
            "ttranslate",
            "trotate",
            "tscale",
            "dset",
            "dval",
            "isdraw",
            "whatis",
            "protect",
        ] {
            assert!(reg.get(name).is_some(), "{name}");
        }
        // The display whitelist is present as no-ops.
        assert!(reg.get("smallview").is_some());
        assert!(reg.get("xwd").is_some());
        // The argument checker is a silent stub until its host lands.
        let mut s = Session::new();
        let checker = reg.get("bopargcheck").expect("registered");
        assert_eq!(
            (checker.handler)(&mut s, &["result".to_string()]).unwrap(),
            ""
        );
    }
}
