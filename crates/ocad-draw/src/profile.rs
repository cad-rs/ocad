//! The `profile` command: the moving-point 2D contour interpreter over the
//! command's plane frame.
//!
//! Ported from rocct-draw's `profile` (the reference curve-command
//! interpreter): a point starts at the plane origin with +u direction, walks
//! the instruction stream and emits one edge per move; a closed contour by
//! default becomes a planar face on the carried plane, while `W`/`WW` keep
//! the bare open/closed wire.

use nalgebra::{Point2, Point3, Vector3};

use ocad_brep::{Curve3, Surface};
use ocad_build::BodyBuilder;
use ocad_geom::{Circle3, Line3, Plane};
use ocad_topo::{EdgeUse, VertexId};

use crate::bodies::t;
use crate::session::{Session, real};
use crate::topology;

const CONFUSION: f64 = 1.0e-9;

const HELP: &str = concat!(
    "profile name [code values] [code values] ...\n",
    "  Build a profile in the XY plane from a moving point and direction\n",
    "  The original point and direction are 0 0 and 1 0\n",
    "  Codes and values describe the point or direction change\n",
    "  When the point change the direction becomes the tangent\n",
    "  All angles are in degree (may be negative)\n",
    "  By default the profile is closed and a face is built\n",
    "\n",
    "  Instruction Parameters         Action\n",
    "  O           X Y Z              Set the origin of the plane\n",
    "  P           DX DY DZ UX UY UZ  Set the normal and X of the plane\n",
    "  S           Face               Set the Plane (Face must be a Face)\n",
    "  F           X Y                Set the first point\n",
    "  X           DX                 Translate point along X\n",
    "  Y           DY                 Translate point along Y\n",
    "  L           DL                 Translate point along direction\n",
    "  XX          X                  Set point X coordinate\n",
    "  YY          Y                  Set point Y coordinate\n",
    "  T           DX DY              Translate point\n",
    "  TT          X Y                Set point\n",
    "  R           Angle              Rotate direction\n",
    "  RR          Angle              Set direction\n",
    "  D           DX DY              Set direction\n",
    "  IX          X                  Intersect with vertical\n",
    "  IY          Y                  Intersect with horizontal\n",
    "  C           Radius Angle       Arc of circle tangent to direction\n",
    "  W                              Make a closed wire\n",
    "  WW                             Make an open wire\n",
    "\n",
);

#[derive(Clone, Copy)]
struct Frame {
    origin: Vector3<f64>,
    u: Vector3<f64>,
    v: Vector3<f64>,
}

impl Frame {
    fn new(origin: Point3<f64>, u: Vector3<f64>, v: Vector3<f64>) -> Self {
        Self {
            origin: origin.coords,
            u,
            v,
        }
    }

    fn default_xy() -> Self {
        Self::new(
            Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
        )
    }

    fn point(&self, x: f64, y: f64) -> Point3<f64> {
        Point3::from(self.origin + self.u * x + self.v * y)
    }

    fn dir(&self, dx: f64, dy: f64) -> Vector3<f64> {
        let d = self.u * dx + self.v * dy;
        let n = d.norm();
        if n > 1.0e-15 { d / n } else { self.u }
    }

    fn plane(&self) -> Plane {
        Plane::try_new(Point3::from(self.origin), self.u, self.v)
            .expect("orthonormal profile frame")
    }
}

#[derive(Copy, Clone, PartialEq, Eq)]
enum Move {
    None,
    Line,
    Circle,
}

fn atof(session: &mut Session, text: &str) -> f64 {
    real(session, text).unwrap_or(0.0)
}

fn vertex_at(
    builder: &mut BodyBuilder,
    vertices: &mut Vec<(Point3<f64>, VertexId)>,
    point: Point3<f64>,
) -> VertexId {
    if let Some(&(_, id)) = vertices.iter().find(|(q, _)| (*q - point).norm() <= 1.0e-7) {
        return id;
    }
    let id = builder.add_vertex(point);
    vertices.push((point, id));
    id
}

fn reverse_uses(uses: &mut [EdgeUse]) {
    uses.reverse();
    for use_ in uses.iter_mut() {
        use_.sense = use_.sense.flipped();
    }
}

fn plane_from_face(session: &mut Session, name: &str) -> Result<Option<Frame>, String> {
    let Some(face) = session.shape(name) else {
        return Err("profile : no face found".to_string());
    };
    if face.topo().len_faces() == 0 {
        return Err("profile : no face found".to_string());
    }
    let geometry = face.face(ocad_topo::FaceId(0)).map_err(|e| e.to_string())?;
    match &geometry.surface {
        Surface::Plane(p) => Ok(Some(Frame::new(p.origin(), p.u_dir(), p.v_dir()))),
        _ => Ok(None),
    }
}

pub fn profile(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.is_empty() {
        return Ok(HELP.to_string());
    }
    let a: Vec<&str> = std::iter::once("profile")
        .chain(args.iter().map(String::as_str))
        .collect();
    let n = a.len();

    let mut i = 2usize;
    let (mut x0, mut y0) = (0.0f64, 0.0f64);
    let (mut x, mut y) = (0.0f64, 0.0f64);
    let (mut dx, mut dy) = (1.0f64, 0.0f64);
    let mut frame = Frame::default_xy();
    let mut face = true;
    let mut close = true;
    let mut isplanar = true;
    let mut builder = BodyBuilder::new();
    let mut vertices: Vec<(Point3<f64>, VertexId)> = Vec::new();
    let mut failure: Option<String> = None;

    'interpret: while i < n {
        let mut length = 0.0f64;
        let mut radius = 0.0f64;
        let mut angle = 0.0f64;
        let mut move_kind = Move::None;

        match a[i].as_bytes().first().copied().unwrap_or(0) {
            b'F' | b'f' => {
                i += 2;
                if i >= n {
                    failure = Some("profile : bad number of arguments".to_string());
                    break 'interpret;
                }
                x0 = atof(session, a[i - 1]);
                x = x0;
                y0 = atof(session, a[i]);
                y = y0;
            }
            b'O' | b'o' => {
                i += 3;
                if i >= n {
                    failure = Some("profile : bad number of arguments".to_string());
                    break 'interpret;
                }
                frame.origin = Vector3::new(
                    atof(session, a[i - 2]),
                    atof(session, a[i - 1]),
                    atof(session, a[i]),
                );
            }
            b'P' | b'p' => {
                i += 6;
                if i >= n {
                    failure = Some("profile : bad number of arguments".to_string());
                    break 'interpret;
                }
                let vn = Vector3::new(
                    atof(session, a[i - 5]),
                    atof(session, a[i - 4]),
                    atof(session, a[i - 3]),
                );
                let vx = Vector3::new(
                    atof(session, a[i - 2]),
                    atof(session, a[i - 1]),
                    atof(session, a[i]),
                );
                if vn.norm() <= CONFUSION || vx.norm() <= CONFUSION {
                    failure = Some("profile : null direction".to_string());
                    break 'interpret;
                }
                let normal = vn.normalize();
                let mut u = vx - normal * vx.dot(&normal);
                if u.norm() <= CONFUSION {
                    failure = Some("profile : null direction".to_string());
                    break 'interpret;
                }
                u = u.normalize();
                let v = normal.cross(&u);
                frame.u = u;
                frame.v = v;
            }
            b'S' | b's' => {
                i += 1;
                if i >= n {
                    failure = Some("profile : bad number of arguments".to_string());
                    break 'interpret;
                }
                match plane_from_face(session, a[i])? {
                    Some(new_frame) => frame = new_frame,
                    None => isplanar = false,
                }
            }
            b'X' | b'x' => {
                i += 1;
                if i >= n {
                    failure = Some("profile : bad number of arguments".to_string());
                    break 'interpret;
                }
                length = atof(session, a[i]);
                let sec = a[i - 1].as_bytes().get(1).copied();
                if sec == Some(b'X') || sec == Some(b'x') {
                    length -= x;
                }
                dx = 1.0;
                dy = 0.0;
                move_kind = Move::Line;
            }
            b'Y' | b'y' => {
                i += 1;
                if i >= n {
                    failure = Some("profile : bad number of arguments".to_string());
                    break 'interpret;
                }
                length = atof(session, a[i]);
                let sec = a[i - 1].as_bytes().get(1).copied();
                if sec == Some(b'Y') || sec == Some(b'y') {
                    length -= y;
                }
                dx = 0.0;
                dy = 1.0;
                move_kind = Move::Line;
            }
            b'L' | b'l' => {
                i += 1;
                if i >= n {
                    failure = Some("profile : bad number of arguments".to_string());
                    break 'interpret;
                }
                length = atof(session, a[i]);
                move_kind = Move::Line;
            }
            b'T' | b't' => {
                i += 2;
                if i >= n {
                    failure = Some("profile : bad number of arguments".to_string());
                    break 'interpret;
                }
                let mut vx = atof(session, a[i - 1]);
                let mut vy = atof(session, a[i]);
                let sec = a[i - 2].as_bytes().get(1).copied();
                if sec == Some(b'T') || sec == Some(b't') {
                    vx -= x;
                    vy -= y;
                }
                length = (vx * vx + vy * vy).sqrt();
                if length > CONFUSION {
                    move_kind = Move::Line;
                    dx = vx / length;
                    dy = vy / length;
                }
            }
            b'R' | b'r' => {
                i += 1;
                if i >= n {
                    failure = Some("profile : bad number of arguments".to_string());
                    break 'interpret;
                }
                angle = atof(session, a[i]) * (std::f64::consts::PI / 180.0);
                let sec = a[i - 1].as_bytes().get(1).copied();
                if sec == Some(b'R') || sec == Some(b'r') {
                    dx = angle.cos();
                    dy = angle.sin();
                } else {
                    let c = angle.cos();
                    let s = angle.sin();
                    let t = c * dx - s * dy;
                    dy = s * dx + c * dy;
                    dx = t;
                }
            }
            b'D' | b'd' => {
                i += 2;
                if i >= n {
                    failure = Some("profile : bad number of arguments".to_string());
                    break 'interpret;
                }
                let vx = atof(session, a[i - 1]);
                let vy = atof(session, a[i]);
                length = (vx * vx + vy * vy).sqrt();
                if length > CONFUSION {
                    dx = vx / length;
                    dy = vy / length;
                }
            }
            b'C' | b'c' => {
                i += 2;
                if i >= n {
                    failure = Some("profile : bad number of arguments".to_string());
                    break 'interpret;
                }
                radius = atof(session, a[i - 1]);
                if radius.abs() > CONFUSION {
                    angle = atof(session, a[i]) * (std::f64::consts::PI / 180.0);
                    move_kind = Move::Circle;
                }
            }
            b'I' | b'i' => {
                i += 1;
                if i >= n {
                    failure = Some("profile : bad number of arguments".to_string());
                    break 'interpret;
                }
                length = atof(session, a[i]);
                let sec = a[i - 1].as_bytes().get(1).copied();
                if sec == Some(b'X') || sec == Some(b'x') {
                    if dx.abs() < CONFUSION {
                        failure = Some(format!("Profile : cannot intersect, arg {}", i - 1));
                        break 'interpret;
                    }
                    length = (length - x) / dx;
                    move_kind = Move::Line;
                } else if sec == Some(b'Y') || sec == Some(b'y') {
                    if dy.abs() < CONFUSION {
                        failure = Some(format!("Profile : cannot intersect, arg {}", i - 1));
                        break 'interpret;
                    }
                    length = (length - y) / dy;
                    move_kind = Move::Line;
                }
            }
            b'W' | b'w' => {
                face = false;
                let sec = a[i].as_bytes().get(1).copied();
                if sec == Some(b'W') || sec == Some(b'w') {
                    close = false;
                }
                i = n - 1;
            }
            _ => {
                failure = Some(format!("profile : unknown code {}", a[i]));
                break 'interpret;
            }
        }

        loop {
            match move_kind {
                Move::Line => {
                    if length < 0.0 {
                        length = -length;
                        dx = -dx;
                        dy = -dy;
                    }
                    if length > 1.0e-12 {
                        let start = frame.point(x, y);
                        let dir = frame.dir(dx, dy);
                        let end = start + dir * length;
                        let v0 = vertex_at(&mut builder, &mut vertices, start);
                        let v1 = vertex_at(&mut builder, &mut vertices, end);
                        let line =
                            Line3::try_new(start, dir).map_err(|e| format!("profile: {e}"))?;
                        builder
                            .add_edge(Curve3::Line(line), (0.0, length), v0, v1, &t())
                            .map_err(|e| format!("profile: {e}"))?;
                    }
                    x += length * dx;
                    y += length * dy;
                }
                Move::Circle => {
                    let mut sense = true;
                    if radius < 0.0 {
                        radius = -radius;
                        sense = !sense;
                        dx = -dx;
                        dy = -dy;
                    }
                    let center_x = x - radius * dy;
                    let center_y = y + radius * dx;
                    let xdir2 = Point2::new(dy, -dx);
                    let mut ydir2 = Point2::new(-xdir2.y, xdir2.x);
                    if angle < 0.0 {
                        angle = -angle;
                        sense = !sense;
                    }
                    if !sense {
                        ydir2 = -ydir2;
                    }
                    let center3 = frame.point(center_x, center_y);
                    let xdir3 = frame.dir(xdir2.x, xdir2.y);
                    let ydir3 = frame.dir(ydir2.x, ydir2.y);
                    let circle = Circle3::try_new(center3, xdir3, ydir3, radius)
                        .map_err(|e| format!("profile: {e}"))?;
                    let start3 = frame.point(x, y);
                    let end3 =
                        center3 + xdir3 * (radius * angle.cos()) + ydir3 * (radius * angle.sin());
                    let v0 = vertex_at(&mut builder, &mut vertices, start3);
                    let v1 = vertex_at(&mut builder, &mut vertices, end3);
                    builder
                        .add_edge(Curve3::Circle(circle), (0.0, angle), v0, v1, &t())
                        .map_err(|e| format!("profile: {e}"))?;
                    x = center_x + radius * (angle.cos() * xdir2.x + angle.sin() * ydir2.x);
                    y = center_y + radius * (angle.cos() * xdir2.y + angle.sin() * ydir2.y);
                    dx = -angle.sin() * xdir2.x + angle.cos() * ydir2.x;
                    dy = -angle.sin() * xdir2.y + angle.cos() * ydir2.y;
                }
                Move::None => {}
            }

            i += 1;
            if i == n && close {
                let cdx = x0 - x;
                let cdy = y0 - y;
                let len = (cdx * cdx + cdy * cdy).sqrt();
                if len > CONFUSION {
                    move_kind = Move::Line;
                    length = len;
                    dx = cdx / len;
                    dy = cdy / len;
                    continue;
                }
            }
            break;
        }
    }

    if let Some(message) = failure {
        return Err(message);
    }

    if face {
        if !isplanar {
            return Err("profile : non-planar face carrier".to_string());
        }
        let plane = frame.plane();
        let normal = plane.normal();
        let mut loop_ = {
            let body = builder.peek();
            topology::sew_loop(body)?
        };
        let area = topology::loop_area_vector(builder.peek(), &loop_);
        if area.dot(&normal) < 0.0 {
            reverse_uses(&mut loop_.uses);
        }
        builder
            .add_face(Surface::Plane(plane), true, vec![loop_], &t())
            .map_err(|e| format!("profile: {e}"))?;
    }
    session.set_shape(&args[0], builder.build());
    Ok(String::new())
}
