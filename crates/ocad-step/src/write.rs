//! ISO 10303-21 writer for bodies (the WP1.7 STEP export slice).
//!
//! The writer emits AP203, AP214 (default) or AP242 files for [`Body`]
//! values in kernel units (millimetres, radians), with analytic and B-spline
//! surfaces and curves, solids (including void shells) and sheet shell
//! models, a complete product structure and deterministic entity order.
//! Geometry outside the kernel's STEP subset is refused with a typed error
//! instead of being approximated.
//!
//! The entity shapes mirror the reader's accepted layouts: simple and
//! complex B-spline records, `SURFACE_CURVE`-free edge curves, vertex
//! loops for degenerated pole edges, oriented shell wrappers for reversed
//! shells, and the presentation chain for item colours.

use std::collections::BTreeMap;
use std::fmt::Write as _;

use nalgebra::{Point3, Vector3};
use ocad_brep::{Body, Curve3, Surface};
use ocad_topo::{EdgeId, FaceId, ShellId, SolidId, VertexId};

/// The STEP application protocol the writer targets.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum StepSchema {
    /// AP203 (`CONFIG_CONTROL_DESIGN`).
    Ap203,
    /// AP214 (`AUTOMOTIVE_DESIGN`), the default.
    #[default]
    Ap214,
    /// AP242 (`AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF`).
    Ap242,
}

impl StepSchema {
    /// The `FILE_SCHEMA` identifier.
    pub const fn identifier(self) -> &'static str {
        match self {
            Self::Ap203 => "CONFIG_CONTROL_DESIGN",
            Self::Ap214 => "AUTOMOTIVE_DESIGN",
            Self::Ap242 => "AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF",
        }
    }

    /// The `APPLICATION_CONTEXT` description.
    pub const fn application_context(self) -> &'static str {
        match self {
            Self::Ap203 => "configuration controlled 3d designs of mechanical parts and assemblies",
            Self::Ap214 => "core data for automotive mechanical design processes",
            Self::Ap242 => "managed model based 3d engineering",
        }
    }

    /// The `APPLICATION_PROTOCOL_DEFINITION` protocol name.
    pub const fn protocol(self) -> &'static str {
        match self {
            Self::Ap203 => "config_control_design",
            Self::Ap214 => "automotive_design",
            Self::Ap242 => "ap242_managed_model_based_3d_engineering",
        }
    }

    /// The protocol publication year.
    pub const fn protocol_year(self) -> u64 {
        match self {
            Self::Ap203 => 1994,
            Self::Ap214 => 2000,
            Self::Ap242 => 2014,
        }
    }
}

/// Write options for a STEP file.
#[derive(Debug, Clone, PartialEq)]
pub struct StepWriteOptions {
    /// Target application protocol.
    pub schema: StepSchema,
    /// `PRODUCT` name.
    pub product_name: String,
    /// `FILE_NAME` name.
    pub file_name: String,
    /// Fixed `FILE_NAME` timestamp (deterministic output).
    pub timestamp: String,
    /// `FILE_NAME` author.
    pub author: String,
    /// `FILE_NAME` organization.
    pub organization: String,
}

impl Default for StepWriteOptions {
    fn default() -> Self {
        Self {
            schema: StepSchema::Ap214,
            product_name: "part".to_string(),
            file_name: "part.stp".to_string(),
            timestamp: "1970-01-01T00:00:00".to_string(),
            author: String::new(),
            organization: String::new(),
        }
    }
}

/// One body with its export name and optional fill colour.
#[derive(Debug, Clone)]
pub struct StepPart<'a> {
    /// Body to export.
    pub body: &'a Body,
    /// Name written on the body's B-rep item.
    pub name: String,
    /// Optional RGB fill colour (components in `0..=1`).
    pub colour: Option<[f64; 3]>,
}

/// Why a body could not be written as STEP.
#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
pub enum WriteError {
    /// No bodies were supplied.
    #[error("no bodies to export")]
    NoBodies,
    /// Geometry outside the exported subset.
    #[error("unsupported geometry in STEP export: {0}")]
    UnsupportedGeometry(&'static str),
    /// A topology record has no bound geometry.
    #[error("missing geometry in STEP export: {0}")]
    Missing(&'static str),
    /// A coordinate or direction is not finite.
    #[error("non-finite value in STEP export: {0}")]
    NonFinite(&'static str),
    /// An input shape cannot be represented in the emitted subset.
    #[error("invalid topology in STEP export: {0}")]
    Invalid(&'static str),
}

/// Writes bodies as a deterministic STEP exchange file.
///
/// The default options target AP214 in millimetres; all bodies share one
/// product. Use [`write_parts`] to attach per-body names and colours.
pub fn write_step(bodies: &[&Body], options: &StepWriteOptions) -> Result<String, WriteError> {
    if bodies.is_empty() {
        return Err(WriteError::NoBodies);
    }
    let parts: Vec<StepPart<'_>> = bodies
        .iter()
        .map(|&body| StepPart {
            body,
            name: String::new(),
            colour: None,
        })
        .collect();
    write_parts(&parts, options)
}

/// Writes named and coloured bodies as one deterministic STEP file.
pub fn write_parts(
    parts: &[StepPart<'_>],
    options: &StepWriteOptions,
) -> Result<String, WriteError> {
    if parts.is_empty() {
        return Err(WriteError::NoBodies);
    }
    let mut ctx = Context::new(options)?;
    let mut solid_items = Vec::new();
    let mut surface_items = Vec::new();
    for part in parts {
        if let Some(colour) = part.colour {
            if colour
                .iter()
                .any(|c| !c.is_finite() || !(0.0..=1.0).contains(c))
            {
                return Err(WriteError::NonFinite("colour"));
            }
        }
        let items = {
            let mut writer = BodyWriter::new(&mut ctx.builder);
            writer.write_body(part.body, &part.name)?
        };
        let mut part_items = Vec::with_capacity(items.len());
        for (item, is_solid) in items {
            if is_solid {
                solid_items.push(item);
            } else {
                surface_items.push(item);
            }
            part_items.push(item);
        }
        if let Some(colour) = part.colour {
            ctx.style_items(&part_items, colour)?;
        }
    }
    if solid_items.is_empty() && surface_items.is_empty() {
        return Err(WriteError::NoBodies);
    }
    let representation = if !solid_items.is_empty() && surface_items.is_empty() {
        ctx.builder.add(format!(
            "ADVANCED_BREP_SHAPE_REPRESENTATION('',({}),#{})",
            refs(&solid_items),
            ctx.context
        ))
    } else if solid_items.is_empty() && !surface_items.is_empty() {
        ctx.builder.add(format!(
            "MANIFOLD_SURFACE_SHAPE_REPRESENTATION('',({}),#{})",
            refs(&surface_items),
            ctx.context
        ))
    } else {
        let mut all = solid_items;
        all.extend(surface_items);
        ctx.builder.add(format!(
            "SHAPE_REPRESENTATION('',({}),#{})",
            refs(&all),
            ctx.context
        ))
    };
    let shape = ctx.builder.add(format!(
        "PRODUCT_DEFINITION_SHAPE('','',#{})",
        ctx.definition
    ));
    ctx.builder.add(format!(
        "SHAPE_DEFINITION_REPRESENTATION(#{shape},#{representation})"
    ));
    ctx.finish()
}

/// Shared entity table, header and product/unit context.
struct Context {
    builder: Builder,
    options: StepWriteOptions,
    definition: u64,
    context: u64,
}

impl Context {
    fn new(options: &StepWriteOptions) -> Result<Self, WriteError> {
        validate_text(&options.file_name)?;
        validate_text(&options.product_name)?;
        validate_text(&options.timestamp)?;
        validate_text(&options.author)?;
        validate_text(&options.organization)?;
        let mut builder = Builder::default();
        let schema = options.schema;
        let application = builder.add(format!(
            "APPLICATION_CONTEXT('{}')",
            schema.application_context()
        ));
        builder.add(format!(
            "APPLICATION_PROTOCOL_DEFINITION('international standard','{}',{},#{application})",
            schema.protocol(),
            schema.protocol_year()
        ));
        let product_context =
            builder.add(format!("PRODUCT_CONTEXT('',#{application},'mechanical')"));
        let product = builder.add(format!(
            "PRODUCT('{}','{}','',(#{product_context}))",
            escape_text(&options.product_name),
            escape_text(&options.product_name)
        ));
        builder.add(format!(
            "PRODUCT_RELATED_PRODUCT_CATEGORY('part',$,(#{product}))"
        ));
        let formation = builder.add(format!("PRODUCT_DEFINITION_FORMATION('','',#{product})"));
        let definition_context = builder.add(format!(
            "PRODUCT_DEFINITION_CONTEXT('part definition',#{application},'design')"
        ));
        let definition = builder.add(format!(
            "PRODUCT_DEFINITION('design','',#{formation},#{definition_context})"
        ));
        let length_unit =
            builder.add("(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.))".into());
        let angle_unit =
            builder.add("(NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.))".into());
        let solid_angle =
            builder.add("(NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT())".into());
        let uncertainty = builder.add(format!(
            "UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-6),#{length_unit},'distance_accuracy_value','')"
        ));
        let context = builder.add(format!(
            "(GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#{uncertainty})) GLOBAL_UNIT_ASSIGNED_CONTEXT((#{length_unit},#{angle_unit},#{solid_angle})) REPRESENTATION_CONTEXT('',''))"
        ));
        Ok(Self {
            builder,
            options: options.clone(),
            definition,
            context,
        })
    }

    fn style_items(&mut self, items: &[u64], colour: [f64; 3]) -> Result<(), WriteError> {
        if items.is_empty() {
            return Ok(());
        }
        let red = self.builder.real(colour[0])?;
        let green = self.builder.real(colour[1])?;
        let blue = self.builder.real(colour[2])?;
        let rgb = self
            .builder
            .add(format!("COLOUR_RGB('',{red},{green},{blue})"));
        let fill_colour = self
            .builder
            .add(format!("FILL_AREA_STYLE_COLOUR('',#{rgb})"));
        let fill = self
            .builder
            .add(format!("FILL_AREA_STYLE('',(#{fill_colour}))"));
        let surface = self
            .builder
            .add(format!("SURFACE_STYLE_FILL_AREA(#{fill})"));
        let side = self
            .builder
            .add(format!("SURFACE_SIDE_STYLE('',(#{surface}))"));
        let usage = self
            .builder
            .add(format!("SURFACE_STYLE_USAGE(.BOTH.,#{side})"));
        let assignment = self
            .builder
            .add(format!("PRESENTATION_STYLE_ASSIGNMENT((#{usage}))"));
        for item in items {
            self.builder
                .add(format!("STYLED_ITEM('',(#{assignment}),#{item})"));
        }
        Ok(())
    }

    fn finish(self) -> Result<String, WriteError> {
        let options = &self.options;
        let mut out = String::new();
        out.push_str("ISO-10303-21;\nHEADER;\n");
        out.push_str("FILE_DESCRIPTION(('ocad step export'),'2;1');\n");
        let _ = writeln!(
            out,
            "FILE_NAME('{}','{}',('{}'),('{}'),'ocad-step','ocad-step','');",
            escape_text(&options.file_name),
            escape_text(&options.timestamp),
            escape_text(&options.author),
            escape_text(&options.organization)
        );
        let _ = writeln!(out, "FILE_SCHEMA(('{}'));", options.schema.identifier());
        out.push_str("ENDSEC;\nDATA;\n");
        for (index, row) in self.builder.rows.iter().enumerate() {
            if let Some(row) = row {
                let _ = writeln!(out, "#{}={};", index + 1, row);
            }
        }
        out.push_str("ENDSEC;\nEND-ISO-10303-21;\n");
        Ok(out)
    }
}

/// Deterministic entity table: every allocation takes the next id.
#[derive(Default)]
struct Builder {
    rows: Vec<Option<String>>,
    point_ids: BTreeMap<[u64; 3], u64>,
}

impl Builder {
    fn add(&mut self, text: String) -> u64 {
        let id = self.rows.len() as u64 + 1;
        self.rows.push(Some(text));
        id
    }

    fn real(&self, value: f64) -> Result<String, WriteError> {
        real(value)
    }

    fn point(&mut self, point: Point3<f64>) -> Result<u64, WriteError> {
        let key = [
            canonical_bits(point.x),
            canonical_bits(point.y),
            canonical_bits(point.z),
        ];
        if let Some(&id) = self.point_ids.get(&key) {
            return Ok(id);
        }
        let x = real(point.x)?;
        let y = real(point.y)?;
        let z = real(point.z)?;
        let id = self.add(format!("CARTESIAN_POINT('',({x},{y},{z}))"));
        self.point_ids.insert(key, id);
        Ok(id)
    }

    fn direction(&mut self, direction: Vector3<f64>) -> Result<u64, WriteError> {
        let length = direction.norm();
        if !length.is_finite() || length <= 1e-30 {
            return Err(WriteError::NonFinite("direction"));
        }
        let d = direction / length;
        let x = real(d.x)?;
        let y = real(d.y)?;
        let z = real(d.z)?;
        Ok(self.add(format!("DIRECTION('',({x},{y},{z}))")))
    }

    fn vector(&mut self, direction: Vector3<f64>, magnitude: f64) -> Result<u64, WriteError> {
        let dir = self.direction(direction)?;
        let mag = real(magnitude)?;
        Ok(self.add(format!("VECTOR('',#{dir},{mag})")))
    }

    fn axis2(
        &mut self,
        origin: Point3<f64>,
        z: Vector3<f64>,
        x: Vector3<f64>,
    ) -> Result<u64, WriteError> {
        let location = self.point(origin)?;
        let axis = self.direction(z)?;
        let ref_direction = self.direction(x)?;
        Ok(self.add(format!(
            "AXIS2_PLACEMENT_3D('',#{location},#{axis},#{ref_direction})"
        )))
    }

    fn axis1(&mut self, origin: Point3<f64>, axis: Vector3<f64>) -> Result<u64, WriteError> {
        let location = self.point(origin)?;
        let direction = self.direction(axis)?;
        Ok(self.add(format!("AXIS1_PLACEMENT('',#{location},#{direction})")))
    }
}

struct BodyWriter<'a> {
    builder: &'a mut Builder,
    vertex_ids: Vec<u64>,
    edge_ids: Vec<Option<u64>>,
    face_ids: Vec<u64>,
    shell_refs: Vec<Option<ShellEntity>>,
}

struct ShellEntity {
    reference: u64,
}

impl<'a> BodyWriter<'a> {
    fn new(builder: &'a mut Builder) -> Self {
        Self {
            builder,
            vertex_ids: Vec::new(),
            edge_ids: Vec::new(),
            face_ids: Vec::new(),
            shell_refs: Vec::new(),
        }
    }

    fn write_body(&mut self, body: &Body, name: &str) -> Result<Vec<(u64, bool)>, WriteError> {
        let topo = body.topo();
        self.vertex_ids = Vec::with_capacity(topo.len_vertices());
        for index in 0..topo.len_vertices() {
            let point = body
                .point(VertexId(index as u32))
                .map_err(|_| WriteError::Missing("vertex point"))?;
            let location = self.builder.point(point)?;
            let vertex = self.builder.add(format!("VERTEX_POINT('',#{location})"));
            self.vertex_ids.push(vertex);
        }
        self.edge_ids = Vec::with_capacity(topo.len_edges());
        for index in 0..topo.len_edges() {
            let edge_id = EdgeId(index as u32);
            let geometry = body
                .edge(edge_id)
                .map_err(|_| WriteError::Missing("edge geometry"))?;
            if geometry.degenerated {
                self.edge_ids.push(None);
                continue;
            }
            let start = topo
                .edge_start(edge_id)
                .ok_or(WriteError::Missing("edge start"))?;
            let end = topo
                .edge_end(edge_id)
                .ok_or(WriteError::Missing("edge end"))?;
            let curve = self.write_curve(&geometry.curve)?;
            let start_id = self.vertex_ref(start)?;
            let end_id = self.vertex_ref(end)?;
            let same_sense = match (
                geometry.curve.point(geometry.range.0),
                body.point(start),
                body.point(end),
            ) {
                (Ok(q), Ok(ps), Ok(pe)) => (q - ps).norm() <= (q - pe).norm(),
                _ => true,
            };
            let edge = self.builder.add(format!(
                "EDGE_CURVE('',#{start_id},#{end_id},#{curve},{})",
                logical(same_sense)
            ));
            self.edge_ids.push(Some(edge));
        }
        self.face_ids = Vec::with_capacity(topo.len_faces());
        for index in 0..topo.len_faces() {
            let face = self.write_face(body, FaceId(index as u32))?;
            self.face_ids.push(face);
        }
        self.shell_refs.clear();
        self.shell_refs.resize_with(topo.len_shells(), || None);
        for index in 0..topo.len_shells() {
            let shell_id = ShellId(index as u32);
            let entity = self.write_shell(body, shell_id)?;
            self.shell_refs[index] = Some(entity);
        }
        let mut items = Vec::new();
        let mut used_shells = Vec::new();
        for index in 0..topo.len_solids() {
            let solid_id = SolidId(index as u32);
            let solid = body
                .solid(solid_id)
                .map_err(|_| WriteError::Missing("solid"))?;
            let outer = self.shell_reference(solid.shell)?;
            used_shells.push(solid.shell);
            let item = if solid.voids.is_empty() {
                self.builder.add(format!(
                    "MANIFOLD_SOLID_BREP('{}',#{outer})",
                    escape_text(name)
                ))
            } else {
                let mut void_refs = Vec::with_capacity(solid.voids.len());
                for void in &solid.voids {
                    void_refs.push(self.shell_reference(*void)?);
                    used_shells.push(*void);
                }
                self.builder.add(format!(
                    "BREP_WITH_VOIDS('{}',#{outer},({}))",
                    escape_text(name),
                    refs(&void_refs)
                ))
            };
            items.push((item, true));
        }
        let free_shells: Vec<u64> = (0..topo.len_shells())
            .filter_map(|index| {
                let shell = ShellId(index as u32);
                (!used_shells.contains(&shell)).then(|| self.shell_reference(shell))
            })
            .collect::<Result<Vec<_>, _>>()?;
        if !free_shells.is_empty() {
            let item = self.builder.add(format!(
                "SHELL_BASED_SURFACE_MODEL('{}',({}))",
                escape_text(name),
                refs(&free_shells)
            ));
            items.push((item, false));
        }
        if items.is_empty() {
            return Err(WriteError::Invalid("body has no solid or shell"));
        }
        Ok(items)
    }

    fn vertex_ref(&self, vertex: VertexId) -> Result<u64, WriteError> {
        self.vertex_ids
            .get(vertex.0 as usize)
            .copied()
            .ok_or(WriteError::Missing("vertex"))
    }

    fn write_face(&mut self, body: &Body, face_id: FaceId) -> Result<u64, WriteError> {
        let geometry = body
            .face(face_id)
            .map_err(|_| WriteError::Missing("face geometry"))?;
        let loops = body
            .topo()
            .face_loops(face_id)
            .ok_or(WriteError::Missing("face loops"))?;
        let surface = self.write_surface(&geometry.surface)?;
        let face_sense = geometry.sense;
        let mut bounds = Vec::with_capacity(loops.len());
        for (index, lp) in loops.iter().enumerate() {
            let mut regular = Vec::new();
            let mut degenerate_vertices = Vec::new();
            for use_ in &lp.uses {
                let edge_geometry = body
                    .edge(use_.edge)
                    .map_err(|_| WriteError::Missing("edge geometry"))?;
                if edge_geometry.degenerated {
                    let vertex = body
                        .topo()
                        .edge_start(use_.edge)
                        .ok_or(WriteError::Missing("edge start"))?;
                    degenerate_vertices.push(self.vertex_ref(vertex)?);
                } else {
                    regular.push(use_);
                }
            }
            let regular_bound = !regular.is_empty();
            if regular_bound {
                let loop_id = self.edge_loop(&regular)?;
                let keyword = if index == 0 {
                    "FACE_OUTER_BOUND"
                } else {
                    "FACE_BOUND"
                };
                bounds.push(self.builder.add(format!("{keyword}('',#{loop_id},.T.)")));
            }
            for (vertex_index, vertex) in degenerate_vertices.into_iter().enumerate() {
                let vertex_loop = self.builder.add(format!("VERTEX_LOOP('',#{vertex})"));
                let outer = index == 0 && !regular_bound && vertex_index == 0;
                let keyword = if outer {
                    "FACE_OUTER_BOUND"
                } else {
                    "FACE_BOUND"
                };
                bounds.push(
                    self.builder
                        .add(format!("{keyword}('',#{vertex_loop},.T.)")),
                );
            }
        }
        Ok(self.builder.add(format!(
            "ADVANCED_FACE('',({}),#{surface},{})",
            refs(&bounds),
            logical(face_sense)
        )))
    }

    fn edge_loop(&mut self, uses: &[&ocad_topo::EdgeUse]) -> Result<u64, WriteError> {
        let mut oriented = Vec::with_capacity(uses.len());
        for use_ in uses {
            let edge = self
                .edge_ids
                .get(use_.edge.0 as usize)
                .copied()
                .flatten()
                .ok_or(WriteError::Missing("edge curve"))?;
            let oriented_edge = self.builder.add(format!(
                "ORIENTED_EDGE('',*,*,#{edge},{})",
                logical(use_.sense.is_forward())
            ));
            oriented.push(oriented_edge);
        }
        Ok(self
            .builder
            .add(format!("EDGE_LOOP('',({}))", refs(&oriented))))
    }

    fn write_shell(&mut self, body: &Body, shell_id: ShellId) -> Result<ShellEntity, WriteError> {
        let faces = body
            .topo()
            .shell_faces(shell_id)
            .ok_or(WriteError::Missing("shell faces"))?;
        let mut reversed = None;
        let mut face_refs = Vec::with_capacity(faces.len());
        for use_ in faces {
            let face = self
                .face_ids
                .get(use_.face.0 as usize)
                .copied()
                .ok_or(WriteError::Missing("face"))?;
            let is_reversed = !use_.sense.is_forward();
            if let Some(previous) = reversed {
                if previous != is_reversed {
                    return Err(WriteError::Invalid("mixed shell face orientation"));
                }
            } else {
                reversed = Some(is_reversed);
            }
            face_refs.push(face);
        }
        let closed = shell_is_closed(body, faces.iter().map(|f| f.face))?;
        let keyword = if closed { "CLOSED_SHELL" } else { "OPEN_SHELL" };
        let base = self
            .builder
            .add(format!("{keyword}('',({}))", refs(&face_refs)));
        let reference = if reversed.unwrap_or(false) && !faces.is_empty() {
            let oriented_keyword = if closed {
                "ORIENTED_CLOSED_SHELL"
            } else {
                "ORIENTED_OPEN_SHELL"
            };
            self.builder
                .add(format!("{oriented_keyword}('',*,#{base},.F.)"))
        } else {
            base
        };
        Ok(ShellEntity { reference })
    }

    fn shell_reference(&self, shell_id: ShellId) -> Result<u64, WriteError> {
        self.shell_refs
            .get(shell_id.0 as usize)
            .and_then(|s| s.as_ref())
            .map(|s| s.reference)
            .ok_or(WriteError::Missing("shell"))
    }

    fn write_curve(&mut self, curve: &Curve3) -> Result<u64, WriteError> {
        match curve {
            Curve3::Line(line) => {
                let origin = self.builder.point(line.origin())?;
                let vector = self.builder.vector(line.derivative(), 1.0)?;
                Ok(self.builder.add(format!("LINE('',#{origin},#{vector})")))
            }
            Curve3::Circle(circle) => {
                let placement =
                    self.builder
                        .axis2(circle.center(), circle.normal(), circle.x_dir())?;
                let radius = self.builder.real(circle.radius())?;
                Ok(self
                    .builder
                    .add(format!("CIRCLE('',#{placement},{radius})")))
            }
            Curve3::Ellipse(ellipse) => {
                let placement =
                    self.builder
                        .axis2(ellipse.center(), ellipse.normal(), ellipse.x_dir())?;
                let axis1 = self.builder.real(ellipse.major_radius())?;
                let axis2 = self.builder.real(ellipse.minor_radius())?;
                Ok(self
                    .builder
                    .add(format!("ELLIPSE('',#{placement},{axis1},{axis2})")))
            }
            Curve3::Parabola(_) => Err(WriteError::UnsupportedGeometry("parabola")),
            Curve3::Hyperbola(_) => Err(WriteError::UnsupportedGeometry("hyperbola")),
            Curve3::Spline(spline) => self.write_bspline_curve(spline),
            Curve3::Trimmed(trimmed) => {
                let basis = self.write_curve(&trimmed.basis)?;
                let u1 = self.builder.real(trimmed.u1)?;
                let u2 = self.builder.real(trimmed.u2)?;
                Ok(self.builder.add(format!(
                    "TRIMMED_CURVE('',#{basis},(PARAMETER_VALUE({u1})),(PARAMETER_VALUE({u2})),{},.PARAMETER.)",
                    logical(trimmed.sense)
                )))
            }
            Curve3::Offset(_) => Err(WriteError::UnsupportedGeometry("offset curve")),
        }
    }

    fn write_bspline_curve(&mut self, curve: &ocad_geom::BSplineCurve) -> Result<u64, WriteError> {
        let controls = curve.controls();
        let mut point_refs = Vec::with_capacity(controls.len());
        for control in controls {
            let point = self
                .builder
                .point(Point3::new(control.x, control.y, control.z))?;
            point_refs.push(point);
        }
        let controls_text = refs(&point_refs);
        let (distinct, mults) = knot_mults(curve.knots());
        let mults_text = ints(&mults);
        let knots_text = self.reals(&distinct)?;
        let rational = controls.iter().any(|c| c.w != 1.0);
        if rational {
            let weights = self.reals(&controls.iter().map(|c| c.w).collect::<Vec<_>>())?;
            Ok(self.builder.add(format!(
                "(BOUNDED_CURVE() B_SPLINE_CURVE({},({controls_text}),.UNSPECIFIED.,.F.,.F.) B_SPLINE_CURVE_WITH_KNOTS(({mults_text}),({knots_text}),.UNSPECIFIED.) CURVE() GEOMETRIC_REPRESENTATION_ITEM() RATIONAL_B_SPLINE_CURVE(({weights})) REPRESENTATION_ITEM(''))",
                curve.degree()
            )))
        } else {
            Ok(self.builder.add(format!(
                "B_SPLINE_CURVE_WITH_KNOTS('',{},({controls_text}),.UNSPECIFIED.,.F.,.F.,({mults_text}),({knots_text}),.UNSPECIFIED.)",
                curve.degree()
            )))
        }
    }

    fn write_surface(&mut self, surface: &Surface) -> Result<u64, WriteError> {
        match surface {
            Surface::Plane(plane) => {
                let placement =
                    self.builder
                        .axis2(plane.origin(), plane.normal(), plane.u_dir())?;
                Ok(self.builder.add(format!("PLANE('',#{placement})")))
            }
            Surface::Cylinder(cylinder) => {
                let placement =
                    self.builder
                        .axis2(cylinder.origin(), cylinder.axis(), cylinder.x_dir())?;
                let radius = self.builder.real(cylinder.radius())?;
                Ok(self
                    .builder
                    .add(format!("CYLINDRICAL_SURFACE('',#{placement},{radius})")))
            }
            Surface::Cone(cone) => {
                let placement = self.builder.axis2(cone.apex(), cone.axis(), cone.x_dir())?;
                let radius = self.builder.real(0.0)?;
                let angle = self.builder.real(cone.semi_angle())?;
                Ok(self
                    .builder
                    .add(format!("CONICAL_SURFACE('',#{placement},{radius},{angle})")))
            }
            Surface::Sphere(sphere) => {
                let placement =
                    self.builder
                        .axis2(sphere.center(), sphere.z_dir(), sphere.x_dir())?;
                let radius = self.builder.real(sphere.radius())?;
                Ok(self
                    .builder
                    .add(format!("SPHERICAL_SURFACE('',#{placement},{radius})")))
            }
            Surface::Torus(torus) => {
                let placement = self
                    .builder
                    .axis2(torus.center(), torus.z_dir(), torus.x_dir())?;
                let major = self.builder.real(torus.major_radius())?;
                let minor = self.builder.real(torus.minor_radius())?;
                Ok(self
                    .builder
                    .add(format!("TOROIDAL_SURFACE('',#{placement},{major},{minor})")))
            }
            Surface::Spline(spline) => self.write_bspline_surface(spline),
            Surface::Revolution(revolution) => {
                let basis = self.write_curve(&revolution.basis)?;
                let axis = self.builder.axis1(revolution.origin, revolution.dir)?;
                Ok(self
                    .builder
                    .add(format!("SURFACE_OF_REVOLUTION('',#{basis},#{axis})")))
            }
            Surface::Extrusion(extrusion) => {
                let basis = self.write_curve(&extrusion.basis)?;
                let direction = self.builder.vector(extrusion.dir, 1.0)?;
                Ok(self.builder.add(format!(
                    "SURFACE_OF_LINEAR_EXTRUSION('',#{basis},#{direction})"
                )))
            }
            Surface::Offset(_) => Err(WriteError::UnsupportedGeometry("offset surface")),
        }
    }

    fn write_bspline_surface(
        &mut self,
        surface: &ocad_geom::BSplineSurface,
    ) -> Result<u64, WriteError> {
        let controls = surface.controls();
        let (n_u, n_v) = (surface.n_u(), surface.n_v());
        let mut row_refs = Vec::with_capacity(n_u);
        for i in 0..n_u {
            let mut row = Vec::with_capacity(n_v);
            for j in 0..n_v {
                let control = &controls[j * n_u + i];
                let point = self
                    .builder
                    .point(Point3::new(control.x, control.y, control.z))?;
                row.push(point);
            }
            row_refs.push(row);
        }
        let rows_text = row_refs
            .iter()
            .map(|row| format!("({})", refs(row)))
            .collect::<Vec<_>>()
            .join(",");
        let (u_distinct, u_mults) = knot_mults(surface.knots_u());
        let (v_distinct, v_mults) = knot_mults(surface.knots_v());
        let u_mults_text = ints(&u_mults);
        let v_mults_text = ints(&v_mults);
        let u_knots_text = self.reals(&u_distinct)?;
        let v_knots_text = self.reals(&v_distinct)?;
        let rational = controls.iter().any(|c| c.w != 1.0);
        if rational {
            let weights = (0..n_u)
                .map(|i| {
                    let row: Vec<f64> = (0..n_v).map(|j| controls[j * n_u + i].w).collect();
                    Ok(format!("({})", self.reals(&row)?))
                })
                .collect::<Result<Vec<_>, WriteError>>()?
                .join(",");
            Ok(self.builder.add(format!(
                "(BOUNDED_SURFACE() B_SPLINE_SURFACE({},{},({rows_text}),.UNSPECIFIED.,.F.,.F.,.F.) B_SPLINE_SURFACE_WITH_KNOTS(({u_mults_text}),({v_mults_text}),({u_knots_text}),({v_knots_text}),.UNSPECIFIED.) GEOMETRIC_REPRESENTATION_ITEM() RATIONAL_B_SPLINE_SURFACE(({weights})) REPRESENTATION_ITEM('') SURFACE())",
                surface.degree_u(),
                surface.degree_v()
            )))
        } else {
            Ok(self.builder.add(format!(
                "B_SPLINE_SURFACE_WITH_KNOTS('',{},{},({rows_text}),.UNSPECIFIED.,.F.,.F.,.F.,({u_mults_text}),({v_mults_text}),({u_knots_text}),({v_knots_text}),.UNSPECIFIED.)",
                surface.degree_u(),
                surface.degree_v()
            )))
        }
    }

    fn reals(&self, values: &[f64]) -> Result<String, WriteError> {
        values
            .iter()
            .map(|&value| real(value))
            .collect::<Result<Vec<_>, WriteError>>()
            .map(|parts| parts.join(","))
    }
}

/// Whether the carrier's frame is left-handed relative to its axis: the
/// reader reconstructs a right-handed placement frame, so the surface
/// parameterization is mirrored about the axis.
#[cfg(test)]
fn surface_left_handed(surface: &Surface) -> bool {
    match surface {
        Surface::Cylinder(c) => c.x_dir().cross(&c.y_dir()).dot(&c.axis()) < 0.0,
        Surface::Cone(c) => c.x_dir().cross(&c.y_dir()).dot(&c.axis()) < 0.0,
        Surface::Sphere(s) => s.x_dir().cross(&s.y_dir()).dot(&s.z_dir()) < 0.0,
        Surface::Torus(t) => t.x_dir().cross(&t.y_dir()).dot(&t.z_dir()) < 0.0,
        _ => false,
    }
}

fn shell_is_closed(body: &Body, faces: impl Iterator<Item = FaceId>) -> Result<bool, WriteError> {
    let mut counts: BTreeMap<EdgeId, usize> = BTreeMap::new();
    for face in faces {
        for use_ in body.topo().iter_face_edge_uses(face) {
            let geometry = body
                .edge(use_.edge)
                .map_err(|_| WriteError::Missing("edge geometry"))?;
            if geometry.degenerated {
                continue;
            }
            *counts.entry(use_.edge).or_insert(0) += 1;
        }
    }
    Ok(!counts.is_empty() && counts.values().all(|&count| count == 2))
}

fn canonical_bits(value: f64) -> u64 {
    if value == 0.0 { 0 } else { value.to_bits() }
}

fn logical(value: bool) -> &'static str {
    if value { ".T." } else { ".F." }
}

fn refs(ids: &[u64]) -> String {
    ids.iter()
        .map(|id| format!("#{id}"))
        .collect::<Vec<_>>()
        .join(",")
}

fn ints(values: &[usize]) -> String {
    values
        .iter()
        .map(usize::to_string)
        .collect::<Vec<_>>()
        .join(",")
}

fn knot_mults(knots: &[f64]) -> (Vec<f64>, Vec<usize>) {
    let mut distinct = Vec::new();
    let mut mults = Vec::new();
    for &knot in knots {
        if distinct.last() == Some(&knot) {
            if let Some(last) = mults.last_mut() {
                *last += 1;
            }
        } else {
            distinct.push(knot);
            mults.push(1);
        }
    }
    (distinct, mults)
}

fn real(value: f64) -> Result<String, WriteError> {
    if !value.is_finite() {
        return Err(WriteError::NonFinite("number"));
    }
    if value == 0.0 {
        return Ok("0.".to_string());
    }
    let text = format!("{value:?}");
    Ok(match text.split_once(['e', 'E']) {
        Some((mantissa, exponent)) => {
            let mantissa = if mantissa.contains('.') {
                mantissa.to_string()
            } else {
                format!("{mantissa}.")
            };
            format!("{mantissa}E{exponent}")
        }
        None if text.contains('.') => text,
        None => format!("{text}."),
    })
}

fn escape_text(value: &str) -> String {
    let mut out = String::with_capacity(value.len());
    let mut encoded = Vec::new();
    let flush = |out: &mut String, encoded: &mut Vec<u16>| {
        if !encoded.is_empty() {
            out.push_str("\\X2\\");
            for unit in encoded.drain(..) {
                let _ = write!(out, "{unit:04X}");
            }
            out.push_str("\\X0\\");
        }
    };
    for ch in value.chars() {
        match ch {
            '\'' => {
                flush(&mut out, &mut encoded);
                out.push_str("''");
            }
            '\\' => {
                flush(&mut out, &mut encoded);
                out.push_str("\\\\");
            }
            c if (' '..='~').contains(&c) => {
                flush(&mut out, &mut encoded);
                out.push(c);
            }
            _ => {
                let mut buffer = [0u16; 2];
                encoded.extend_from_slice(ch.encode_utf16(&mut buffer));
            }
        }
    }
    flush(&mut out, &mut encoded);
    out
}

fn validate_text(value: &str) -> Result<(), WriteError> {
    if value.contains('\0') {
        return Err(WriteError::Invalid("string contains NUL"));
    }
    Ok(())
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used)]
mod tests {
    use super::*;
    use crate::geom::GeometryMapper;
    use crate::parser::Driver;
    use ocad_build::prim::{box_solid, cone_solid, cylinder_solid, sphere_solid};
    use ocad_math::Tolerances;
    use ocad_topo::{Loop, SolidId};

    fn read_bodies(text: &str) -> Vec<Body> {
        let mut driver = Driver::new();
        let mut mapper = GeometryMapper::new();
        driver.feed(text.as_bytes(), &mut mapper).unwrap();
        driver.finish(&mut mapper).unwrap();
        let file = mapper.finalize().unwrap();
        assert!(
            file.unsupported.is_empty(),
            "unsupported: {:?}; reasons: {:?}",
            file.unsupported,
            file.skip_reasons
        );
        file.instantiated_bodies(&Tolerances::spike()).unwrap()
    }

    fn sorted_points(body: &Body) -> Vec<[f64; 3]> {
        let mut points: Vec<[f64; 3]> = (0..body.topo().len_vertices())
            .map(|index| {
                let p = body.point(VertexId(index as u32)).unwrap();
                [p.x, p.y, p.z]
            })
            .collect();
        points.sort_by(|a, b| a.partial_cmp(b).unwrap());
        points
    }

    fn sorted_edge_samples(body: &Body) -> Vec<[f64; 3]> {
        let mut samples = Vec::new();
        for index in 0..body.topo().len_edges() {
            let edge = EdgeId(index as u32);
            let geometry = body.edge(edge).unwrap();
            if geometry.degenerated {
                continue;
            }
            let (t0, t1) = geometry.range;
            for t in [t0, 0.5 * (t0 + t1), t1] {
                let p = geometry.curve.point(t).unwrap();
                samples.push([p.x, p.y, p.z]);
            }
        }
        samples.sort_by(|a, b| a.partial_cmp(b).unwrap());
        samples
    }

    fn assert_samples_close(left: &[[f64; 3]], right: &[[f64; 3]]) {
        assert_eq!(left.len(), right.len());
        for a in left {
            let best = right
                .iter()
                .map(|b| {
                    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
                })
                .fold(f64::INFINITY, f64::min);
            assert!(
                best < 1e-6,
                "sample drifted: {a:?} nearest {best}\nleft={left:?}\nright={right:?}"
            );
        }
    }

    fn assert_surfaces_close(a: &Surface, b: &Surface) {
        let params = [(0.25, 0.5), (0.5, 0.25), (0.75, 0.75)];
        let mirror = surface_left_handed(a);
        for (u, v) in params {
            let p = a.point(u, v).unwrap();
            let q = b.point(if mirror { -u } else { u }, v).unwrap();
            assert!(
                (p - q).norm() < 1e-7,
                "surface point drifted at ({u},{v}): {p:?} vs {q:?}"
            );
        }
        if !mirror {
            if let (Ok((du_a, dv_a)), Ok((du_b, dv_b))) =
                (a.derivatives(0.5, 0.25), b.derivatives(0.5, 0.25))
            {
                assert!((du_a - du_b).norm() < 1e-6, "du drifted");
                assert!((dv_a - dv_b).norm() < 1e-6, "dv drifted");
            }
        }
    }

    fn assert_bodies_close(original: &Body, back: &Body) {
        let ot = original.topo();
        let bt = back.topo();
        assert_eq!(ot.len_vertices(), bt.len_vertices());
        assert_eq!(ot.len_edges(), bt.len_edges());
        assert_eq!(ot.len_faces(), bt.len_faces());
        assert_eq!(ot.len_shells(), bt.len_shells());
        assert_eq!(ot.len_solids(), bt.len_solids());
        assert_samples_close(&sorted_points(original), &sorted_points(back));
        assert_samples_close(&sorted_edge_samples(original), &sorted_edge_samples(back));
        for index in 0..ot.len_faces() {
            let a = original.face(FaceId(index as u32)).unwrap();
            let b = back.face(FaceId(index as u32)).unwrap();
            assert_surfaces_close(&a.surface, &b.surface);
        }
    }

    #[test]
    fn round_trips_the_primitive_solids() {
        let cases = [
            (
                "box",
                box_solid([1.0, 2.0, 3.0], 2.0, 3.0, 4.0).unwrap(),
                24.0,
            ),
            (
                "cylinder",
                cylinder_solid(2.0, 5.0).unwrap(),
                20.0 * std::f64::consts::PI,
            ),
            (
                "cone",
                cone_solid(3.0, 1.0, 4.0).unwrap(),
                52.0 * std::f64::consts::PI / 3.0,
            ),
            (
                "sphere",
                sphere_solid(2.0).unwrap(),
                32.0 * std::f64::consts::PI / 3.0,
            ),
        ];
        let options = StepWriteOptions::default();
        for (name, body, expected_volume) in cases {
            let text = write_step(&[&body], &options).unwrap();
            let bodies = read_bodies(&text);
            assert_eq!(bodies.len(), 1, "{name}: body count");
            let back = &bodies[0];
            assert_bodies_close(&body, back);
            let original_volume =
                ocad_topoalgo::solid_volume(&body, SolidId(0), &Tolerances::spike()).unwrap();
            let volume =
                ocad_topoalgo::solid_volume(back, SolidId(0), &Tolerances::spike()).unwrap();
            assert!(
                (original_volume - expected_volume).abs() < 1e-7 * expected_volume,
                "{name}: original volume {original_volume} vs {expected_volume}"
            );
            assert!(
                (volume - expected_volume).abs() < 1e-7 * expected_volume,
                "{name}: volume {volume} vs {expected_volume}"
            );
        }
    }

    #[test]
    fn round_trips_a_rational_spline_sheet() {
        let controls = vec![
            nalgebra::Vector4::new(0.0, 0.0, 0.0, 1.0),
            nalgebra::Vector4::new(2.0, 0.0, 1.0, 2.0),
            nalgebra::Vector4::new(0.0, 1.0, 1.0, 3.0),
            nalgebra::Vector4::new(2.0, 1.0, 0.0, 0.5),
        ];
        let surface = ocad_geom::BSplineSurface::try_new(
            1,
            1,
            vec![0.0, 0.0, 1.0, 1.0],
            vec![0.0, 0.0, 1.0, 1.0],
            controls,
        )
        .unwrap();
        let corners = [
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(2.0, 0.0, 1.0),
            Point3::new(2.0, 1.0, 0.0),
            Point3::new(0.0, 1.0, 1.0),
        ];
        let mut builder = ocad_build::BodyBuilder::new();
        let vertices: Vec<_> = corners.iter().map(|&p| builder.add_vertex(p)).collect();
        let mut edges = Vec::new();
        for index in 0..4 {
            let from = corners[index];
            let to = corners[(index + 1) % 4];
            let delta = to - from;
            let length = delta.norm();
            let edge = builder
                .add_edge(
                    Curve3::Line(ocad_geom::Line3::try_new(from, delta / length).unwrap()),
                    (0.0, length),
                    vertices[index],
                    vertices[(index + 1) % 4],
                    &Tolerances::spike(),
                )
                .unwrap();
            edges.push(edge);
        }
        let uses = edges
            .iter()
            .map(|&edge| ocad_topo::EdgeUse {
                edge,
                sense: ocad_topo::Sense::Forward,
            })
            .collect();
        let face = builder
            .add_face(
                Surface::Spline(surface),
                true,
                vec![Loop { uses }],
                &Tolerances::spike(),
            )
            .unwrap();
        let shell = builder
            .add_shell(
                vec![ocad_topo::FaceUse {
                    face,
                    sense: ocad_topo::Sense::Forward,
                }],
                &Tolerances::spike(),
            )
            .unwrap();
        let _ = shell;
        let body = builder.build();
        let text = write_step(&[&body], &StepWriteOptions::default()).unwrap();
        assert!(text.contains("RATIONAL_B_SPLINE_SURFACE"));
        let bodies = read_bodies(&text);
        assert_eq!(bodies.len(), 1);
        assert_bodies_close(&body, &bodies[0]);
        assert_eq!(bodies[0].topo().len_shells(), 1);
        assert_eq!(bodies[0].topo().len_solids(), 0);
    }

    #[test]
    fn writes_schema_variants_and_is_deterministic() {
        let body = box_solid([0.0, 0.0, 0.0], 1.0, 1.0, 1.0).unwrap();
        let schemas = [
            (StepSchema::Ap203, "CONFIG_CONTROL_DESIGN"),
            (StepSchema::Ap214, "AUTOMOTIVE_DESIGN"),
            (
                StepSchema::Ap242,
                "AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF",
            ),
        ];
        for (schema, identifier) in schemas {
            let options = StepWriteOptions {
                schema,
                ..StepWriteOptions::default()
            };
            let first = write_step(&[&body], &options).unwrap();
            let second = write_step(&[&body], &options).unwrap();
            assert_eq!(first, second, "{schema:?} output is not deterministic");
            assert!(
                first.contains(&format!("FILE_SCHEMA(('{identifier}'))")),
                "{schema:?} schema missing"
            );
            assert!(first.contains("SI_UNIT(.MILLI.,.METRE.)"));
            assert!(first.contains("PRODUCT_DEFINITION("));
        }
    }

    #[test]
    fn writes_part_names_and_fill_colours() {
        let body = box_solid([0.0, 0.0, 0.0], 1.0, 1.0, 1.0).unwrap();
        let part = StepPart {
            body: &body,
            name: "plate 'A' Ω".to_string(),
            colour: Some([0.25, 0.5, 0.75]),
        };
        let text = write_parts(&[part], &StepWriteOptions::default()).unwrap();
        let mut driver = Driver::new();
        let mut mapper = GeometryMapper::new();
        driver.feed(text.as_bytes(), &mut mapper).unwrap();
        driver.finish(&mut mapper).unwrap();
        let file = mapper.finalize().unwrap();
        let solid = file.solids[0].id;
        assert_eq!(file.item_name(solid), Some("plate 'A' Ω"));
        let colour = file.colour_of(solid).unwrap();
        assert!((colour.red - 0.25).abs() < 1e-12);
        assert!((colour.green - 0.5).abs() < 1e-12);
        assert!((colour.blue - 0.75).abs() < 1e-12);
        assert!(text.contains("\\X2\\03A9\\X0\\"));
    }

    #[test]
    fn rejects_empty_and_invalid_inputs() {
        assert_eq!(
            write_step(&[], &StepWriteOptions::default()),
            Err(WriteError::NoBodies)
        );
        let body = Body::new();
        assert!(write_step(&[&body], &StepWriteOptions::default()).is_err());
        let body = box_solid([0.0, 0.0, 0.0], 1.0, 1.0, 1.0).unwrap();
        let part = StepPart {
            body: &body,
            name: String::new(),
            colour: Some([1.5, 0.0, 0.0]),
        };
        assert_eq!(
            write_parts(&[part], &StepWriteOptions::default()),
            Err(WriteError::NonFinite("colour"))
        );
    }
}
