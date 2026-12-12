//! The 2D polygon commands (GeometryTest_PolyCommands.cxx):
//!
//!   * `polygon2d name nbnodes x1 y1 ...` — L208-L235, the bare node list.
//!   * `addpolygonnode polygon x y` — the 2D arm of AddNode L242-L270:
//!     append one node.
//!   * `polygonprops polygon [-area var] [-perimeter var]` —
//!     PolygonProps L237-L274 over Poly::PolygonProperties (Poly.hxx
//!     L166-L196): the shoelace area relative to the first node and the
//!     closed perimeter, printed on the result channel and stored into
//!     the named DRAW variables.

use nalgebra::Point2;

use crate::session::Session;

/// `polygon2d name nbnodes x1 y1 ...`.
pub fn polygon2d(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() < 3 {
        return Err("polygon2d: need name, node count and the nodes".to_string());
    }
    let nb_nodes = crate::session::real(session, &args[1])? as usize;
    let mut nodes = Vec::with_capacity(nb_nodes);
    let mut at = 2usize;
    for _ in 0..nb_nodes {
        let x = crate::session::real(session, args.get(at).ok_or("polygon2d: not enough nodes")?)?;
        let y = crate::session::real(
            session,
            args.get(at + 1).ok_or("polygon2d: not enough nodes")?,
        )?;
        nodes.push(Point2::new(x, y));
        at += 2;
    }
    session.set_polygon2(&args[0], nodes);
    Ok(String::new())
}

/// `addpolygonnode polygon x y` (the 2D arm of AddNode).
pub fn addpolygonnode(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() < 3 {
        return Err("addpolygonnode: need polygon, x and y".to_string());
    }
    let mut nodes = session
        .polygon2(&args[0])
        .ok_or_else(|| "addpolygonnode: not a 2d polygon".to_string())?;
    nodes.push(Point2::new(
        crate::session::real(session, &args[1])?,
        crate::session::real(session, &args[2])?,
    ));
    session.set_polygon2(&args[0], nodes);
    Ok(String::new())
}

/// `polygonprops polygon [-area var] [-perimeter var]`.
pub fn polygonprops(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.is_empty() {
        return Err("Use: polygonprops polygon2d [-area val] [-perimeter val]".to_string());
    }
    let nodes = session
        .polygon2(&args[0])
        .ok_or_else(|| "polygonprops: not a 2d polygon".to_string())?;
    let (area, perimeter) = polygon_properties(&nodes);
    let mut out = String::new();
    out.push_str(&format!(
        "Area      = {}\n",
        crate::props::occt_double(area)
    ));
    out.push_str(&format!(
        "Perimeter = {}\n",
        crate::props::occt_double(perimeter)
    ));
    // L251-266: the -area / -perimeter tails store into the named
    // variables; any other word errors (and stops the scan).
    let mut at = 1usize;
    while at < args.len() {
        match args[at].as_str() {
            "-area" => {
                let Some(name) = args.get(at + 1) else {
                    return Err("polygonprops: -area needs a variable name".to_string());
                };
                session.set_num(name, area);
                at += 2;
            }
            "-perimeter" => {
                let Some(name) = args.get(at + 1) else {
                    return Err("polygonprops: -perimeter needs a variable name".to_string());
                };
                session.set_num(name, perimeter);
                at += 2;
            }
            other => {
                return Err(format!("Error: Wrong option: \"{other}\""));
            }
        }
    }
    Ok(out)
}

/// Poly::PolygonProperties (Poly.hxx L166-L196): the area sums the cross
/// products relative to the FIRST node (the shoelace in reference form),
/// the perimeter closes back to that node; fewer than two nodes answers
/// zeros.
fn polygon_properties(nodes: &[Point2<f64>]) -> (f64, f64) {
    if nodes.len() < 2 {
        return (0.0, 0.0);
    }
    let reference = nodes[0];
    let mut previous = nodes[1] - reference;
    let mut area = 0.0f64;
    let mut perimeter = previous.norm();
    for node in &nodes[2..] {
        let current = node - reference;
        area += previous.x * current.y - previous.y * current.x;
        perimeter += (previous - current).norm();
        previous = current;
    }
    perimeter += previous.norm();
    (area * 0.5, perimeter)
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;

    /// The 2dpolygon/A1 anchors: the right triangle answers 0.5 and
    /// 2+sqrt(2); the duplicated node changes nothing (AddNode's own
    /// point of the case).
    #[test]
    fn triangle_area_and_perimeter() {
        let nodes = vec![
            Point2::new(0.0, 0.0),
            Point2::new(1.0, 0.0),
            Point2::new(0.0, 1.0),
        ];
        let (area, perimeter) = polygon_properties(&nodes);
        assert!((area - 0.5).abs() < 1e-14, "area {area}");
        let want = 2.0 + 2.0f64.sqrt();
        assert!((perimeter - want).abs() < 1e-12, "perimeter {perimeter}");
        let mut dup = nodes.clone();
        dup.push(Point2::new(0.0, 0.0));
        let (area2, perimeter2) = polygon_properties(&dup);
        assert!((area2 - 0.5).abs() < 1e-14);
        assert!((perimeter2 - want).abs() < 1e-12);
    }
}
