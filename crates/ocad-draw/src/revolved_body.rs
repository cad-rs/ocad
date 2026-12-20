//! One-axis revolution primitives (sphere and torus families): full solids,
//! meridian segments, revolution sectors, and their combinations. The
//! topology follows the reference's lazy one-axis registration order so the
//! `explode` edge indices line up with the reference scripts.

use nalgebra::{Point3, Vector3};

use ocad_brep::{Body, Curve3, Surface};
use ocad_build::BodyBuilder;
use ocad_geom::{Circle3, Line3, Plane, Sphere, Torus};
use ocad_math::Tolerances;
use ocad_math::deterministic::{cos, sin};
use ocad_topo::{EdgeId, EdgeUse, FaceId, Loop, Sense, VertexId};

const TAU: f64 = std::f64::consts::TAU;
const CONFUSION: f64 = 1.0e-7;

#[derive(Clone, Copy)]
struct AxisSpec {
    major: f64,
    minor: f64,
    vmin: f64,
    vmax: f64,
    angle: f64,
    spherical: bool,
    x: Vector3<f64>,
    y: Vector3<f64>,
    z: Vector3<f64>,
}

impl AxisSpec {
    fn meridian_x(&self, v: f64) -> f64 {
        self.major + self.minor * cos(v)
    }

    fn meridian_z(&self, v: f64) -> f64 {
        self.minor * sin(v)
    }

    fn on_axis(&self, v: f64) -> bool {
        self.meridian_x(v).abs() <= CONFUSION
    }

    fn meridian_closed(&self) -> bool {
        (self.meridian_x(self.vmin) - self.meridian_x(self.vmax)).abs() <= CONFUSION
            && (self.meridian_z(self.vmin) - self.meridian_z(self.vmax)).abs() <= CONFUSION
    }

    fn has_sides(&self) -> bool {
        TAU - self.angle > 1.0e-12
    }

    fn has_top(&self) -> bool {
        !self.meridian_closed() && !self.on_axis(self.vmax)
    }

    fn has_bottom(&self) -> bool {
        !self.meridian_closed() && !self.on_axis(self.vmin)
    }

    fn heights_equal(&self) -> bool {
        (self.meridian_z(self.vmax) - self.meridian_z(self.vmin)).abs() < CONFUSION
    }

    fn x_dir_at(&self, u: f64) -> Vector3<f64> {
        self.x * cos(u) + self.y * sin(u)
    }

    fn point_polar(&self, r: f64, z: f64, u: f64) -> Point3<f64> {
        Point3::from(self.x * (r * cos(u)) + self.y * (r * sin(u)) + self.z * z)
    }

    fn point_vu(&self, v: f64, u: f64) -> Point3<f64> {
        self.point_polar(self.meridian_x(v), self.meridian_z(v), u)
    }

    fn end_u(&self) -> f64 {
        if self.has_sides() { self.angle } else { 0.0 }
    }
}

struct Builder {
    b: BodyBuilder,
    spec: AxisSpec,
    t: Tolerances,
    axis_top: Option<VertexId>,
    axis_bottom: Option<VertexId>,
    top_start: Option<VertexId>,
    top_end: Option<VertexId>,
    bottom_start: Option<VertexId>,
    bottom_end: Option<VertexId>,
    e_top: Option<EdgeId>,
    e_end: Option<EdgeId>,
    e_bottom: Option<EdgeId>,
    e_start: Option<EdgeId>,
    e_top_start: Option<EdgeId>,
    e_top_end: Option<EdgeId>,
    e_bottom_start: Option<EdgeId>,
    e_bottom_end: Option<EdgeId>,
    e_axis: Option<EdgeId>,
}

impl Builder {
    fn new(spec: AxisSpec) -> Self {
        Self {
            b: BodyBuilder::new(),
            spec,
            t: Tolerances::spike(),
            axis_top: None,
            axis_bottom: None,
            top_start: None,
            top_end: None,
            bottom_start: None,
            bottom_end: None,
            e_top: None,
            e_end: None,
            e_bottom: None,
            e_start: None,
            e_top_start: None,
            e_top_end: None,
            e_bottom_start: None,
            e_bottom_end: None,
            e_axis: None,
        }
    }

    fn axis_top(&mut self) -> VertexId {
        if let Some(v) = self.axis_top {
            return v;
        }
        let v = if self.spec.on_axis(self.spec.vmax) {
            if let Some(v) = self.top_start.or(self.top_end) {
                v
            } else {
                self.b.add_vertex(self.spec.point_polar(
                    0.0,
                    self.spec.meridian_z(self.spec.vmax),
                    0.0,
                ))
            }
        } else if self.spec.heights_equal() {
            if let Some(v) = self.axis_bottom {
                v
            } else {
                self.b.add_vertex(self.spec.point_polar(
                    0.0,
                    self.spec.meridian_z(self.spec.vmax),
                    0.0,
                ))
            }
        } else {
            self.b.add_vertex(
                self.spec
                    .point_polar(0.0, self.spec.meridian_z(self.spec.vmax), 0.0),
            )
        };
        self.axis_top = Some(v);
        v
    }

    fn axis_bottom(&mut self) -> VertexId {
        if let Some(v) = self.axis_bottom {
            return v;
        }
        let v = if self.spec.on_axis(self.spec.vmin) {
            if let Some(v) = self.bottom_start.or(self.bottom_end) {
                v
            } else {
                self.b.add_vertex(self.spec.point_polar(
                    0.0,
                    self.spec.meridian_z(self.spec.vmin),
                    0.0,
                ))
            }
        } else if self.spec.heights_equal() {
            if let Some(v) = self.axis_top {
                v
            } else {
                self.b.add_vertex(self.spec.point_polar(
                    0.0,
                    self.spec.meridian_z(self.spec.vmin),
                    0.0,
                ))
            }
        } else {
            self.b.add_vertex(
                self.spec
                    .point_polar(0.0, self.spec.meridian_z(self.spec.vmin), 0.0),
            )
        };
        self.axis_bottom = Some(v);
        v
    }

    fn fresh_top(&mut self, u: f64) -> VertexId {
        let v = if self.spec.meridian_closed() {
            self.spec.vmin
        } else {
            self.spec.vmax
        };
        self.b.add_vertex(self.spec.point_vu(v, u))
    }

    fn fresh_bottom(&mut self, u: f64) -> VertexId {
        self.b.add_vertex(self.spec.point_vu(self.spec.vmin, u))
    }

    fn top_start(&mut self) -> VertexId {
        if let Some(v) = self.top_start {
            return v;
        }
        let u = 0.0;
        let v = if self.spec.on_axis(self.spec.vmax) {
            self.axis_top()
        } else if !self.spec.has_sides() {
            match self.top_end {
                Some(v) => v,
                None => self.fresh_top(u),
            }
        } else if self.spec.meridian_closed() {
            if let Some(v) = self.bottom_start {
                v
            } else if !self.spec.has_sides() {
                match self.bottom_end {
                    Some(v) => v,
                    None => self.fresh_top(u),
                }
            } else {
                self.fresh_top(u)
            }
        } else {
            self.fresh_top(u)
        };
        self.top_start = Some(v);
        v
    }

    fn top_end(&mut self) -> VertexId {
        if let Some(v) = self.top_end {
            return v;
        }
        let u = self.spec.end_u();
        let v = if self.spec.on_axis(self.spec.vmax) {
            self.axis_top()
        } else if !self.spec.has_sides() {
            match self.top_start {
                Some(v) => v,
                None => self.fresh_top(u),
            }
        } else if self.spec.meridian_closed() {
            if let Some(v) = self.bottom_end {
                v
            } else if !self.spec.has_sides() {
                match self.bottom_start {
                    Some(v) => v,
                    None => self.fresh_top(u),
                }
            } else {
                self.fresh_top(u)
            }
        } else {
            self.fresh_top(u)
        };
        self.top_end = Some(v);
        v
    }

    fn bottom_start(&mut self) -> VertexId {
        if let Some(v) = self.bottom_start {
            return v;
        }
        let u = 0.0;
        let v = if self.spec.on_axis(self.spec.vmin) {
            self.axis_bottom()
        } else if !self.spec.has_sides() {
            match self.bottom_end {
                Some(v) => v,
                None => self.fresh_bottom(u),
            }
        } else if self.spec.meridian_closed() {
            if let Some(v) = self.top_start {
                v
            } else if !self.spec.has_sides() {
                match self.top_end {
                    Some(v) => v,
                    None => self.fresh_bottom(u),
                }
            } else {
                self.fresh_bottom(u)
            }
        } else {
            self.fresh_bottom(u)
        };
        self.bottom_start = Some(v);
        v
    }

    fn bottom_end(&mut self) -> VertexId {
        if let Some(v) = self.bottom_end {
            return v;
        }
        let u = self.spec.end_u();
        let v = if self.spec.on_axis(self.spec.vmin) {
            self.axis_bottom()
        } else if !self.spec.has_sides() {
            match self.bottom_start {
                Some(v) => v,
                None => self.fresh_bottom(u),
            }
        } else if self.spec.meridian_closed() {
            if let Some(v) = self.top_end {
                v
            } else if !self.spec.has_sides() {
                match self.top_start {
                    Some(v) => v,
                    None => self.fresh_bottom(u),
                }
            } else {
                self.fresh_bottom(u)
            }
        } else {
            self.fresh_bottom(u)
        };
        self.bottom_end = Some(v);
        v
    }

    fn top_edge(&mut self) -> Result<EdgeId, String> {
        if let Some(e) = self.e_top {
            return Ok(e);
        }
        let start = self.top_start();
        let end = self.top_end();
        let arc = self.spec.angle;
        let e = if self.spec.on_axis(self.spec.vmax) {
            self.b
                .add_degenerated_edge(start, &self.t)
                .map_err(|err| format!("sphere/torus top edge: {err}"))?
        } else {
            let circle = Circle3::try_new(
                Point3::from(self.spec.z * self.spec.meridian_z(self.spec.vmax)),
                self.spec.x,
                self.spec.y,
                self.spec.meridian_x(self.spec.vmax),
            )
            .map_err(|err| format!("sphere/torus top circle: {err}"))?;
            self.b
                .add_edge(Curve3::Circle(circle), (0.0, arc), start, end, &self.t)
                .map_err(|err| format!("sphere/torus top edge: {err}"))?
        };
        self.e_top = Some(e);
        Ok(e)
    }

    fn bottom_edge(&mut self) -> Result<EdgeId, String> {
        if let Some(e) = self.e_bottom {
            return Ok(e);
        }
        if self.spec.meridian_closed() {
            let e = self.top_edge()?;
            self.e_bottom = Some(e);
            return Ok(e);
        }
        let start = self.bottom_start();
        let end = self.bottom_end();
        let arc = self.spec.angle;
        let e = if self.spec.on_axis(self.spec.vmin) {
            self.b
                .add_degenerated_edge(start, &self.t)
                .map_err(|err| format!("sphere/torus bottom edge: {err}"))?
        } else {
            let circle = Circle3::try_new(
                Point3::from(self.spec.z * self.spec.meridian_z(self.spec.vmin)),
                self.spec.x,
                self.spec.y,
                self.spec.meridian_x(self.spec.vmin),
            )
            .map_err(|err| format!("sphere/torus bottom circle: {err}"))?;
            self.b
                .add_edge(Curve3::Circle(circle), (0.0, arc), start, end, &self.t)
                .map_err(|err| format!("sphere/torus bottom edge: {err}"))?
        };
        self.e_bottom = Some(e);
        Ok(e)
    }

    fn build_meridian_edge(&mut self, is_end: bool) -> Result<EdgeId, String> {
        let u = if is_end { self.spec.end_u() } else { 0.0 };
        let x_u = self.spec.x_dir_at(u);
        let circle = Circle3::try_new(
            Point3::from(x_u * self.spec.major),
            x_u,
            self.spec.z,
            self.spec.minor,
        )
        .map_err(|err| format!("sphere/torus meridian circle: {err}"))?;
        let range = (self.spec.vmin, self.spec.vmax);
        if self.spec.meridian_closed() {
            let vertex = if is_end {
                self.top_end()
            } else {
                self.top_start()
            };
            self.b
                .add_edge(Curve3::Circle(circle), range, vertex, vertex, &self.t)
                .map_err(|err| format!("sphere/torus meridian edge: {err}"))
        } else {
            let start = if is_end {
                self.bottom_end()
            } else {
                self.bottom_start()
            };
            let end = if is_end {
                self.top_end()
            } else {
                self.top_start()
            };
            self.b
                .add_edge(Curve3::Circle(circle), range, start, end, &self.t)
                .map_err(|err| format!("sphere/torus meridian edge: {err}"))
        }
    }

    fn end_edge(&mut self) -> Result<EdgeId, String> {
        if let Some(e) = self.e_end {
            return Ok(e);
        }
        let e = self.build_meridian_edge(true)?;
        self.e_end = Some(e);
        Ok(e)
    }

    fn start_edge(&mut self) -> Result<EdgeId, String> {
        if let Some(e) = self.e_start {
            return Ok(e);
        }
        if !self.spec.has_sides() {
            let e = self.end_edge()?;
            self.e_start = Some(e);
            return Ok(e);
        }
        let e = self.build_meridian_edge(false)?;
        self.e_start = Some(e);
        Ok(e)
    }

    fn radial_edge(
        &mut self,
        v: f64,
        u: f64,
        axis: VertexId,
        outer: VertexId,
    ) -> Result<EdgeId, String> {
        let radius = self.spec.meridian_x(v);
        let height = self.spec.meridian_z(v);
        let direction = self.spec.x_dir_at(u).normalize();
        let line = Line3::try_new(Point3::from(self.spec.z * height), direction)
            .map_err(|err| format!("sphere/torus radial line: {err}"))?;
        self.b
            .add_edge(Curve3::Line(line), (0.0, radius), axis, outer, &self.t)
            .map_err(|err| format!("sphere/torus radial edge: {err}"))
    }

    fn top_start_edge(&mut self) -> Result<EdgeId, String> {
        if let Some(e) = self.e_top_start {
            return Ok(e);
        }
        let axis = self.axis_top();
        let outer = self.top_start();
        let e = self.radial_edge(self.spec.vmax, 0.0, axis, outer)?;
        self.e_top_start = Some(e);
        Ok(e)
    }

    fn top_end_edge(&mut self) -> Result<EdgeId, String> {
        if let Some(e) = self.e_top_end {
            return Ok(e);
        }
        let axis = self.axis_top();
        let outer = self.top_end();
        let e = self.radial_edge(self.spec.vmax, self.spec.angle, axis, outer)?;
        self.e_top_end = Some(e);
        Ok(e)
    }

    fn bottom_start_edge(&mut self) -> Result<EdgeId, String> {
        if let Some(e) = self.e_bottom_start {
            return Ok(e);
        }
        let axis = self.axis_bottom();
        let outer = self.bottom_start();
        let e = self.radial_edge(self.spec.vmin, 0.0, axis, outer)?;
        self.e_bottom_start = Some(e);
        Ok(e)
    }

    fn bottom_end_edge(&mut self) -> Result<EdgeId, String> {
        if let Some(e) = self.e_bottom_end {
            return Ok(e);
        }
        let axis = self.axis_bottom();
        let outer = self.bottom_end();
        let e = self.radial_edge(self.spec.vmin, self.spec.angle, axis, outer)?;
        self.e_bottom_end = Some(e);
        Ok(e)
    }

    fn axis_edge(&mut self) -> Result<EdgeId, String> {
        if let Some(e) = self.e_axis {
            return Ok(e);
        }
        let line = Line3::try_new(Point3::origin(), self.spec.z)
            .map_err(|err| format!("sphere/torus axis line: {err}"))?;
        let zmin = self.spec.meridian_z(self.spec.vmin);
        let zmax = self.spec.meridian_z(self.spec.vmax);
        let e = if zmin <= zmax {
            let bottom = self.axis_bottom();
            let top = self.axis_top();
            self.b
                .add_edge(Curve3::Line(line), (zmin, zmax), bottom, top, &self.t)
                .map_err(|err| format!("sphere/torus axis edge: {err}"))?
        } else {
            let bottom = self.axis_bottom();
            let top = self.axis_top();
            self.b
                .add_edge(Curve3::Line(line), (zmax, zmin), top, bottom, &self.t)
                .map_err(|err| format!("sphere/torus axis edge: {err}"))?
        };
        self.e_axis = Some(e);
        Ok(e)
    }

    fn build(mut self) -> Result<Body, String> {
        // Edge registration order follows face/wire first occurrence.
        let e_top = self.top_edge()?;
        let e_end = self.end_edge()?;
        let e_bottom = self.bottom_edge()?;
        let e_start = self.start_edge()?;
        let has_top_radials = self.spec.has_top() && self.spec.has_sides();
        let has_bottom_radials = self.spec.has_bottom() && self.spec.has_sides();
        let e_top_start = if has_top_radials {
            Some(self.top_start_edge()?)
        } else {
            None
        };
        let e_top_end = if has_top_radials {
            Some(self.top_end_edge()?)
        } else {
            None
        };
        let e_bottom_end = if has_bottom_radials {
            Some(self.bottom_end_edge()?)
        } else {
            None
        };
        let e_bottom_start = if has_bottom_radials {
            Some(self.bottom_start_edge()?)
        } else {
            None
        };
        let has_axis =
            self.spec.has_sides() && !self.spec.meridian_closed() && !self.spec.heights_equal();
        let e_axis = if has_axis {
            Some(self.axis_edge()?)
        } else {
            None
        };

        let use_ = |edge: EdgeId, sense: Sense| EdgeUse { edge, sense };
        let mut faces: Vec<FaceId> = Vec::new();

        let lateral = if self.spec.spherical {
            Surface::Sphere(
                Sphere::try_new(
                    Point3::origin(),
                    self.spec.x,
                    self.spec.y,
                    self.spec.z,
                    self.spec.minor,
                )
                .map_err(|err| format!("sphere surface: {err}"))?,
            )
        } else {
            Surface::Torus(
                Torus::try_new(
                    Point3::origin(),
                    self.spec.x,
                    self.spec.y,
                    self.spec.z,
                    self.spec.major,
                    self.spec.minor,
                )
                .map_err(|err| format!("torus surface: {err}"))?,
            )
        };
        let lateral_loop = Loop {
            uses: vec![
                use_(e_bottom, Sense::Forward),
                use_(e_end, Sense::Forward),
                use_(e_top, Sense::Reversed),
                use_(e_start, Sense::Reversed),
            ],
        };
        faces.push(
            self.b
                .add_face(lateral, true, vec![lateral_loop], &self.t)
                .map_err(|err| format!("sphere/torus lateral face: {err}"))?,
        );

        if self.spec.has_top() {
            let plane = Plane::try_new(
                Point3::from(self.spec.z * self.spec.meridian_z(self.spec.vmax)),
                self.spec.x,
                self.spec.y,
            )
            .map_err(|err| format!("sphere/torus top plane: {err}"))?;
            let uses = if self.spec.has_sides() {
                vec![
                    use_(e_top_start.expect("top radial"), Sense::Forward),
                    use_(e_top, Sense::Forward),
                    use_(e_top_end.expect("top radial"), Sense::Reversed),
                ]
            } else {
                vec![use_(e_top, Sense::Forward)]
            };
            faces.push(
                self.b
                    .add_face(Surface::Plane(plane), true, vec![Loop { uses }], &self.t)
                    .map_err(|err| format!("sphere/torus top face: {err}"))?,
            );
        }

        if self.spec.has_bottom() {
            let plane = Plane::try_new(
                Point3::from(self.spec.z * self.spec.meridian_z(self.spec.vmin)),
                self.spec.x,
                self.spec.y,
            )
            .map_err(|err| format!("sphere/torus bottom plane: {err}"))?;
            let uses = if self.spec.has_sides() {
                vec![
                    use_(e_bottom_end.expect("bottom radial"), Sense::Forward),
                    use_(e_bottom, Sense::Reversed),
                    use_(e_bottom_start.expect("bottom radial"), Sense::Reversed),
                ]
            } else {
                vec![use_(e_bottom, Sense::Reversed)]
            };
            faces.push(
                self.b
                    .add_face(Surface::Plane(plane), false, vec![Loop { uses }], &self.t)
                    .map_err(|err| format!("sphere/torus bottom face: {err}"))?,
            );
        }

        if self.spec.has_sides() {
            let start_plane = Plane::try_new(Point3::origin(), self.spec.x, self.spec.z)
                .map_err(|err| format!("sphere/torus start plane: {err}"))?;
            let uses = if self.spec.meridian_closed() {
                vec![use_(e_start, Sense::Forward)]
            } else {
                let mut uses = Vec::new();
                if self.spec.has_bottom() {
                    uses.push(use_(e_bottom_start.expect("bottom radial"), Sense::Forward));
                }
                uses.push(use_(e_start, Sense::Forward));
                if self.spec.has_top() {
                    uses.push(use_(e_top_start.expect("top radial"), Sense::Reversed));
                }
                if let Some(axis) = e_axis {
                    uses.push(use_(axis, Sense::Reversed));
                }
                uses
            };
            faces.push(
                self.b
                    .add_face(
                        Surface::Plane(start_plane),
                        true,
                        vec![Loop { uses }],
                        &self.t,
                    )
                    .map_err(|err| format!("sphere/torus start face: {err}"))?,
            );

            let x_end = self.spec.x_dir_at(self.spec.angle);
            let end_plane = Plane::try_new(Point3::origin(), self.spec.z, x_end)
                .map_err(|err| format!("sphere/torus end plane: {err}"))?;
            let uses = if self.spec.meridian_closed() {
                vec![use_(e_end, Sense::Reversed)]
            } else {
                let mut uses = Vec::new();
                if let Some(axis) = e_axis {
                    uses.push(use_(axis, Sense::Forward));
                }
                if self.spec.has_top() {
                    uses.push(use_(e_top_end.expect("top radial"), Sense::Forward));
                }
                uses.push(use_(e_end, Sense::Reversed));
                if self.spec.has_bottom() {
                    uses.push(use_(e_bottom_end.expect("bottom radial"), Sense::Reversed));
                }
                uses
            };
            faces.push(
                self.b
                    .add_face(
                        Surface::Plane(end_plane),
                        true,
                        vec![Loop { uses }],
                        &self.t,
                    )
                    .map_err(|err| format!("sphere/torus end face: {err}"))?,
            );
        }

        Ok(crate::bodies::finish(self.b, faces))
    }
}

fn validate_axis_form(
    major: f64,
    minor: f64,
    vmin: f64,
    vmax: f64,
    angle: f64,
) -> Result<f64, String> {
    if !(major.is_finite() && minor.is_finite() && vmin.is_finite() && vmax.is_finite()) {
        return Err("sphere/torus: non-finite parameters".to_string());
    }
    if minor <= 0.0 || major < 0.0 {
        return Err("sphere/torus: radii must be positive".to_string());
    }
    if vmax <= vmin {
        return Err("sphere/torus: meridian range must be increasing".to_string());
    }
    if !(angle.is_finite() && angle > 0.0) {
        return Err("sphere/torus: revolution angle must be positive".to_string());
    }
    Ok(if angle >= TAU - 1.0e-12 { TAU } else { angle })
}

/// Sphere solid for `radius`, meridian latitude range `[vmin, vmax]` and
/// revolution angle `angle` (radians), in the given right-handed frame.
pub(crate) fn sphere_form_body(
    radius: f64,
    vmin: f64,
    vmax: f64,
    angle: f64,
    axes: (Vector3<f64>, Vector3<f64>, Vector3<f64>),
) -> Result<Body, String> {
    let angle = validate_axis_form(0.0, radius, vmin, vmax, angle)?;
    Builder::new(AxisSpec {
        major: 0.0,
        minor: radius,
        vmin,
        vmax,
        angle,
        spherical: true,
        x: axes.0,
        y: axes.1,
        z: axes.2,
    })
    .build()
}

/// Torus solid for `major`/`minor` radii, meridian range `[vmin, vmax]` and
/// revolution angle `angle` (radians), in the given right-handed frame.
pub(crate) fn torus_form_body(
    major: f64,
    minor: f64,
    vmin: f64,
    vmax: f64,
    angle: f64,
    axes: (Vector3<f64>, Vector3<f64>, Vector3<f64>),
) -> Result<Body, String> {
    let angle = validate_axis_form(major, minor, vmin, vmax, angle)?;
    Builder::new(AxisSpec {
        major,
        minor,
        vmin,
        vmax,
        angle,
        spherical: false,
        x: axes.0,
        y: axes.1,
        z: axes.2,
    })
    .build()
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::bodies::t;

    fn deg(d: f64) -> f64 {
        d * std::f64::consts::PI / 180.0
    }

    fn counts(body: &Body) -> (usize, usize, usize) {
        (
            body.topo().len_vertices(),
            body.topo().len_edges(),
            body.topo().len_faces(),
        )
    }

    fn volume(body: &Body) -> f64 {
        ocad_topoalgo::solid_volume(body, ocad_topo::SolidId(0), &t()).unwrap()
    }

    fn area(body: &Body) -> f64 {
        ocad_topoalgo::solid_area(body, ocad_topo::SolidId(0), &t()).unwrap()
    }

    #[test]
    fn sphere_forms_match_reference_counts_and_volumes() {
        let x = Vector3::new(1.0, 0.0, 0.0);
        let y = Vector3::new(0.0, 1.0, 0.0);
        let z = Vector3::new(0.0, 0.0, 1.0);
        let axes = (x, y, z);

        let full = sphere_form_body(
            15.0,
            -std::f64::consts::FRAC_PI_2,
            std::f64::consts::FRAC_PI_2,
            TAU,
            axes,
        )
        .unwrap();
        assert_eq!(counts(&full), (2, 3, 1));
        assert!((volume(&full) - 4.0 / 3.0 * std::f64::consts::PI * 15.0f64.powi(3)).abs() < 1e-2);
        assert!((area(&full) - 4.0 * std::f64::consts::PI * 225.0).abs() < 1e-2);

        let wedge = sphere_form_body(
            15.0,
            -std::f64::consts::FRAC_PI_2,
            std::f64::consts::FRAC_PI_2,
            deg(90.0),
            axes,
        )
        .unwrap();
        assert_eq!(counts(&wedge), (2, 5, 3));
        assert!(
            (volume(&wedge) - 3534.29).abs() < 0.05,
            "{}",
            volume(&wedge)
        );

        let segment = sphere_form_body(15.0, deg(-90.0), deg(60.0), TAU, axes).unwrap();
        assert_eq!(counts(&segment), (2, 3, 2));
        assert!(
            (volume(&segment) - 13955.4).abs() < 0.5,
            "{}",
            volume(&segment)
        );

        let segment_wedge = sphere_form_body(15.0, deg(-90.0), deg(60.0), deg(90.0), axes).unwrap();
        assert_eq!(counts(&segment_wedge), (4, 7, 4));
        assert!(
            (volume(&segment_wedge) - 3488.84).abs() < 0.5,
            "{}",
            volume(&segment_wedge)
        );

        let mid = sphere_form_body(15.0, deg(-60.0), deg(60.0), deg(90.0), axes).unwrap();
        assert_eq!(counts(&mid), (6, 9, 5));
    }

    #[test]
    fn torus_forms_match_reference_counts_and_volumes() {
        let x = Vector3::new(1.0, 0.0, 0.0);
        let y = Vector3::new(0.0, 1.0, 0.0);
        let z = Vector3::new(0.0, 0.0, 1.0);
        let axes = (x, y, z);

        let full = torus_form_body(20.0, 5.0, 0.0, TAU, TAU, axes).unwrap();
        assert_eq!(counts(&full), (1, 2, 1));
        let full_volume = 2.0 * std::f64::consts::PI * std::f64::consts::PI * 20.0 * 25.0;
        assert!(
            (volume(&full) - full_volume).abs() < 0.5,
            "{}",
            volume(&full)
        );

        let wedge = torus_form_body(20.0, 5.0, 0.0, TAU, deg(270.0), axes).unwrap();
        assert_eq!(counts(&wedge), (2, 3, 3));
        assert!((volume(&wedge) - 7402.2).abs() < 0.5, "{}", volume(&wedge));

        let segment = torus_form_body(10.0, 10.0, 0.0, deg(45.0), TAU, axes).unwrap();
        assert_eq!(counts(&segment), (2, 3, 3));
        assert!(
            (volume(&segment) - 8110.84).abs() < 0.5,
            "{}",
            volume(&segment)
        );

        let segment_wedge = torus_form_body(10.0, 10.0, 0.0, deg(45.0), deg(90.0), axes).unwrap();
        assert_eq!(counts(&segment_wedge), (6, 9, 5));
        assert!(
            (volume(&segment_wedge) - 2027.71).abs() < 0.5,
            "{}",
            volume(&segment_wedge)
        );

        let quarter = torus_form_body(20.0, 5.0, 0.0, deg(90.0), TAU, axes).unwrap();
        assert_eq!(counts(&quarter), (2, 3, 3));
    }
}
