//! Exact hidden-line strokes of a body seen along a view (E-08).
//!
//! Builds the drawing strokes of a B-rep body — its sharp and smooth edge
//! polylines plus the silhouettes of its curved faces — and hands them to
//! the hidden-line classifier, which splits projected crossings and
//! classifies every piece by exact rays. The view may be parallel or
//! perspective; the silhouette extraction is the same one used by
//! `ocad_tess::silhouette_lines`.

use nalgebra::Point3;
use ocad_brep::{Body, Curve3};
use ocad_math::Rigid3;
use ocad_tess::{
    CancelToken, EdgeClass, EdgeSampler, SilhouetteParams, SilhouetteView, TessError,
    TessellationParams, edge_classes, silhouette_lines,
};
use ocad_topo::EdgeId;
use ocad_topo::FaceId;

use crate::hidden::{
    HlrCurve, HlrError, HlrExactCurve, HlrLineKind, HlrParams, HlrPlacedBody, HlrSource, HlrStats,
    HlrStroke, HlrView, hidden_lines_scene_with_stats, placement_local_dir, placement_local_point,
    validate_placement,
};

/// Hidden-line extraction failures.
#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum HlrLinesError {
    /// Tessellation/silhouette preparation failed.
    #[error(transparent)]
    Tess(#[from] TessError),
    /// Hidden-line classification failed.
    #[error(transparent)]
    Hlr(#[from] HlrError),
}

/// Extracts visible, hidden and uncertain drawing curves of `body` for
/// `view`.
///
/// Edges and curved-face silhouettes are sampled within `params.tolerance`
/// and classified against the body's trimmed faces. Planar faces contribute
/// only their edges; curved faces add their silhouettes. Cancellation is
/// polled between bounded work units.
///
/// # Errors
/// [`HlrLinesError`] for invalid parameters, cancelled runs, or missing
/// geometry.
pub fn hlr_lines(
    body: &Body,
    view: &HlrView,
    params: &HlrParams,
    cancel: &CancelToken,
) -> Result<Vec<HlrCurve>, HlrLinesError> {
    hlr_scene_lines(
        &[HlrPlacedBody {
            body,
            placement: Rigid3::identity(),
        }],
        view,
        params,
        cancel,
    )
}

/// Extracts visible, hidden and uncertain drawing curves of a placed scene.
///
/// Each body is sampled and silhouetted in its local frame and placed into
/// world coordinates by its rigid placement; the hidden-line classifier then
/// tests rays against every placed body. Output curve points are in world
/// coordinates and `body` indexes the input slice.
///
/// # Errors
/// [`HlrLinesError`] for invalid parameters, placements, cancelled runs, or
/// missing geometry.
pub fn hlr_scene_lines(
    bodies: &[HlrPlacedBody<'_>],
    view: &HlrView,
    params: &HlrParams,
    cancel: &CancelToken,
) -> Result<Vec<HlrCurve>, HlrLinesError> {
    hlr_scene_lines_with_stats(bodies, view, params, cancel).map(|(curves, _)| curves)
}

/// Extracts a placed scene's exact hidden lines and returns run counters.
///
/// # Errors
/// [`HlrLinesError`] for invalid parameters, placements, cancelled runs,
/// missing geometry or an exceeded budget.
pub fn hlr_scene_lines_with_stats(
    bodies: &[HlrPlacedBody<'_>],
    view: &HlrView,
    params: &HlrParams,
    cancel: &CancelToken,
) -> Result<(Vec<HlrCurve>, HlrStats), HlrLinesError> {
    for placed in bodies {
        validate_placement(&placed.placement, params).map_err(HlrLinesError::Hlr)?;
    }
    let mut strokes = Vec::new();
    for (index, placed) in bodies.iter().enumerate() {
        strokes.extend(build_strokes(
            placed.body,
            &placed.placement,
            index,
            view,
            params,
            cancel,
        )?);
    }
    Ok(hidden_lines_scene_with_stats(
        bodies, view, &strokes, params,
    )?)
}

fn silhouette_view(view: &HlrView, placement: &Rigid3) -> Option<SilhouetteView> {
    if let Some(direction) = view.parallel_direction() {
        let local = placement_local_dir(placement, direction);
        Some(SilhouetteView::Parallel([local.x, local.y, local.z]))
    } else {
        view.eye().map(|eye| {
            let local = placement_local_point(placement, eye);
            SilhouetteView::Perspective([local.x, local.y, local.z])
        })
    }
}

fn build_strokes(
    body: &Body,
    placement: &Rigid3,
    body_index: usize,
    view: &HlrView,
    params: &HlrParams,
    cancel: &CancelToken,
) -> Result<Vec<HlrStroke>, HlrLinesError> {
    if !params.tolerance.is_finite() || params.tolerance <= 0.0 {
        return Err(HlrLinesError::Tess(TessError::InvalidParameter(
            "hidden-line tolerance",
        )));
    }
    let tess_params = TessellationParams::new(params.tolerance, 0.5);
    let classes = edge_classes(body);
    let sampler = EdgeSampler::new(body, &tess_params).map_err(HlrLinesError::Tess)?;
    let mut strokes = Vec::new();
    for index in 0..body.topo().len_edges() {
        if cancel.is_canceled() {
            return Err(HlrLinesError::Tess(TessError::Canceled));
        }
        let edge_id = EdgeId(index as u32);
        let geometry = body.edge(edge_id).map_err(|_| TessError::Missing)?;
        if geometry.degenerated {
            continue;
        }
        let kind = match classes.get(index).copied().unwrap_or(EdgeClass::Boundary) {
            EdgeClass::Seam => continue,
            EdgeClass::Smooth => HlrLineKind::Smooth,
            EdgeClass::Boundary | EdgeClass::Sharp => HlrLineKind::Sharp,
        };
        let samples = sampler
            .sample(edge_id, cancel)
            .map_err(HlrLinesError::Tess)?;
        let mut points = Vec::with_capacity(samples.len());
        for &t in &samples {
            let point = geometry.curve.point(t).map_err(|_| TessError::Evaluation)?;
            points.push(placement.apply_point(point));
        }
        if points.len() < 2 {
            continue;
        }
        let closed = (points[0] - points[points.len() - 1]).norm() <= params.tolerance;
        strokes.push(HlrStroke {
            body: body_index,
            source: HlrSource::Edge(edge_id),
            kind,
            points,
            closed,
            exact: exact_edge_curve(&geometry.curve.transformed(placement), geometry.range),
        });
    }
    let Some(silhouette_view) = silhouette_view(view, placement) else {
        return Err(HlrLinesError::Hlr(HlrError::InvalidParameter("view")));
    };
    let silhouette_params = SilhouetteParams::new(params.tolerance, 128);
    let curves = silhouette_lines(body, &silhouette_view, &silhouette_params, cancel)?;
    for curve in curves {
        if cancel.is_canceled() {
            return Err(HlrLinesError::Tess(TessError::Canceled));
        }
        let geometry = body.face(curve.face).map_err(|_| TessError::Missing)?;
        if ocad_topoalgo::domain::geometric_plane(&geometry.surface).is_some() {
            continue;
        }
        if curve.points.len() < 2 {
            continue;
        }
        let points: Vec<Point3<f64>> = curve
            .points
            .iter()
            .map(|p| placement.apply_point(Point3::new(p[0], p[1], p[2])))
            .collect();
        if curve.closed
            && curve_lies_on_face_edges(
                body,
                curve.face,
                &points,
                &strokes,
                params.tolerance.max(params.tolerances.linear),
            )
        {
            continue;
        }
        strokes.push(HlrStroke {
            body: body_index,
            source: HlrSource::Face(curve.face),
            kind: HlrLineKind::Outline,
            points,
            closed: curve.closed,
            exact: None,
        });
    }
    Ok(strokes)
}

/// Whether a face's silhouette curve is just its boundary loop seen
/// edge-on (for example a cylinder wall viewed along its axis).
fn curve_lies_on_face_edges(
    body: &Body,
    face: FaceId,
    points: &[Point3<f64>],
    strokes: &[HlrStroke],
    tolerance: f64,
) -> bool {
    if points.is_empty() {
        return false;
    }
    let mut face_edges: Vec<EdgeId> = Vec::new();
    let loops = body
        .topo()
        .face_loops(face)
        .into_iter()
        .flatten()
        .chain(body.topo().face_internal_loops(face).into_iter().flatten());
    for lp in loops {
        for use_ in &lp.uses {
            if !face_edges.contains(&use_.edge) {
                face_edges.push(use_.edge);
            }
        }
    }
    let mut covered = vec![false; points.len()];
    for stroke in strokes {
        let HlrSource::Edge(edge) = stroke.source else {
            continue;
        };
        if !face_edges.contains(&edge) {
            continue;
        }
        for pair in stroke.points.windows(2) {
            for (index, point) in points.iter().enumerate() {
                if !covered[index] && point_segment_distance(*point, pair[0], pair[1]) <= tolerance
                {
                    covered[index] = true;
                }
            }
        }
    }
    covered.into_iter().all(|hit| hit)
}

fn point_segment_distance(p: Point3<f64>, a: Point3<f64>, b: Point3<f64>) -> f64 {
    let ab = b - a;
    let len2 = ab.norm_squared();
    let t = if len2 > 0.0 {
        ((p - a).dot(&ab) / len2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    (p - (a + ab * t)).norm()
}

fn exact_edge_curve(curve: &Curve3, range: (f64, f64)) -> Option<HlrExactCurve> {
    match curve {
        Curve3::Line(_) => Some(HlrExactCurve::Line {
            start: curve.point(range.0).ok()?,
            end: curve.point(range.1).ok()?,
        }),
        Curve3::Circle(circle) => Some(HlrExactCurve::Circle {
            center: circle.center(),
            x_axis: circle.x_dir(),
            y_axis: circle.y_dir(),
            radius: circle.radius(),
            start_angle: range.0,
            sweep_angle: range.1 - range.0,
        }),
        Curve3::Ellipse(ellipse) => Some(HlrExactCurve::Ellipse {
            center: ellipse.center(),
            x_axis: ellipse.x_dir(),
            y_axis: ellipse.y_dir(),
            x_radius: ellipse.major_radius(),
            y_radius: ellipse.minor_radius(),
            start_angle: range.0,
            sweep_angle: range.1 - range.0,
        }),
        _ => None,
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::hidden::HlrVisibility;
    use ocad_build::prim;

    #[test]
    fn box_edges_report_exact_line_shapes() {
        let body = prim::box_solid([0.0, 0.0, 0.0], 1.0, 1.0, 1.0).unwrap();
        let view = HlrView::parallel(
            nalgebra::Vector3::new(-1.0, -1.0, -1.0),
            nalgebra::Vector3::z(),
        )
        .unwrap();
        let curves = hlr_lines(&body, &view, &HlrParams::new(1.0e-4), &CancelToken::new()).unwrap();
        assert!(!curves.is_empty());
        for curve in &curves {
            assert!(
                matches!(curve.shape, crate::HlrCurveShape::Line { .. }),
                "box edge must project as an exact line: {:?}",
                curve.shape
            );
        }
    }

    #[test]
    fn cylinder_axis_view_reports_arc_shapes() {
        let body = prim::cylinder_solid(1.0, 2.0).unwrap();
        let view = HlrView::parallel(
            nalgebra::Vector3::new(0.0, 0.0, -1.0),
            nalgebra::Vector3::y(),
        )
        .unwrap();
        let curves = hlr_lines(&body, &view, &HlrParams::new(1.0e-3), &CancelToken::new()).unwrap();
        let arcs: Vec<_> = curves
            .iter()
            .filter_map(|curve| match curve.shape {
                crate::HlrCurveShape::Arc {
                    center,
                    radius,
                    full,
                    ..
                } => Some((center, radius, full)),
                _ => None,
            })
            .collect();
        assert!(
            !arcs.is_empty(),
            "cylinder cap circle must report an arc: {:?}",
            curves
                .iter()
                .map(|c| (c.kind, c.visibility, c.shape, c.screen.len()))
                .collect::<Vec<_>>()
        );
        assert!(arcs.iter().any(|(center, radius, _)| {
            center[0].abs() < 1.0e-6 && center[1].abs() < 1.0e-6 && (radius - 1.0).abs() < 1.0e-6
        }));
    }

    #[test]
    fn oblique_cylinder_caps_report_ellipse_shapes() {
        let body = prim::cylinder_solid(1.0, 2.0).unwrap();
        let view = HlrView::parallel(
            nalgebra::Vector3::new(1.0, -1.0, -0.5),
            nalgebra::Vector3::z(),
        )
        .unwrap();
        let curves = hlr_lines(&body, &view, &HlrParams::new(1.0e-3), &CancelToken::new()).unwrap();
        let forward = view.parallel_direction().unwrap();
        let minor = forward.z.abs();
        let mut full_ellipses = 0;
        let mut ellipses = 0;
        for curve in &curves {
            let crate::HlrCurveShape::Ellipse {
                center,
                x_axis,
                y_axis,
                sweep_angle,
                full,
                ..
            } = curve.shape
            else {
                continue;
            };
            ellipses += 1;
            if full {
                full_ellipses += 1;
            }
            assert!(
                ((sweep_angle.abs() - std::f64::consts::TAU).abs() < 1.0e-3) == full,
                "full flag must reflect a whole ellipse"
            );
            let det = x_axis[0] * y_axis[1] - x_axis[1] * y_axis[0];
            assert!(det.abs() > 1.0e-6, "projected cap must not be edge-on");
            for point in &curve.screen {
                let d = [point[0] - center[0], point[1] - center[1]];
                let a = (d[0] * y_axis[1] - d[1] * y_axis[0]) / det;
                let b = (x_axis[0] * d[1] - x_axis[1] * d[0]) / det;
                let radius = (a * a + b * b).sqrt();
                assert!(
                    (radius - 1.0).abs() < 1.0e-3,
                    "cap point off the unit-circle preimage: radius {radius}"
                );
            }
            let uu = x_axis[0] * x_axis[0] + x_axis[1] * x_axis[1];
            let vv = y_axis[0] * y_axis[0] + y_axis[1] * y_axis[1];
            let trace = uu + vv;
            let disc = (trace * trace - 4.0 * det * det).max(0.0).sqrt();
            let major = (0.5 * (trace + disc)).sqrt();
            let minor_axis = (0.5 * (trace - disc).max(0.0)).sqrt();
            assert!(
                (major - 1.0).abs() < 1.0e-6,
                "cap major semi-axis must equal the circle radius: {major}"
            );
            assert!(
                (minor_axis - minor).abs() < 1.0e-6,
                "cap minor semi-axis must equal r*|n.f|: {minor_axis} vs {minor}"
            );
        }
        assert!(
            ellipses > 0,
            "oblique cylinder caps must report ellipse shapes: {:?}",
            curves
                .iter()
                .map(|c| (c.kind, c.visibility, c.shape))
                .collect::<Vec<_>>()
        );
        assert!(full_ellipses > 0, "a cap circle must stay a full ellipse");
    }

    #[test]
    fn exact_edge_curve_maps_ellipses() {
        let ellipse = ocad_geom::Ellipse3::try_new(
            Point3::new(1.0, 2.0, 3.0),
            nalgebra::Vector3::x(),
            nalgebra::Vector3::y(),
            2.0,
            0.5,
        )
        .unwrap();
        let curve = Curve3::Ellipse(ellipse);
        let exact = exact_edge_curve(&curve, (0.25, 1.25)).unwrap();
        match exact {
            HlrExactCurve::Ellipse {
                center,
                x_axis,
                y_axis,
                x_radius,
                y_radius,
                start_angle,
                sweep_angle,
            } => {
                assert_eq!(center, Point3::new(1.0, 2.0, 3.0));
                assert_eq!(x_axis, nalgebra::Vector3::x());
                assert_eq!(y_axis, nalgebra::Vector3::y());
                assert_eq!(x_radius, 2.0);
                assert_eq!(y_radius, 0.5);
                assert_eq!(start_angle, 0.25);
                assert_eq!(sweep_angle, 1.0);
            }
            other => panic!("expected an ellipse carrier: {other:?}"),
        }
    }

    #[test]
    fn box_oblique_view_has_nine_visible_and_three_hidden_edges() {
        let body = prim::box_solid([0.0, 0.0, 0.0], 1.0, 1.0, 1.0).unwrap();
        let view = HlrView::parallel(
            nalgebra::Vector3::new(-1.0, -1.0, -1.0),
            nalgebra::Vector3::z(),
        )
        .unwrap();
        let curves = hlr_lines(&body, &view, &HlrParams::new(1.0e-4), &CancelToken::new()).unwrap();
        let visible = curves
            .iter()
            .filter(|c| c.visibility == HlrVisibility::Visible)
            .count();
        let hidden = curves
            .iter()
            .filter(|c| c.visibility == HlrVisibility::Hidden)
            .count();
        let uncertain = curves
            .iter()
            .filter(|c| c.visibility == HlrVisibility::Uncertain)
            .count();
        assert_eq!(
            visible, 9,
            "visible {visible} hidden {hidden} uncertain {uncertain}"
        );
        assert_eq!(
            hidden, 3,
            "visible {visible} hidden {hidden} uncertain {uncertain}"
        );
        assert_eq!(uncertain, 0);
        assert!(
            curves.iter().all(|c| c.kind == HlrLineKind::Sharp),
            "planar faces add no outlines"
        );
    }

    #[test]
    fn cylinder_side_view_keeps_its_silhouette_generators() {
        let body = prim::cylinder_solid(1.0, 2.0).unwrap();
        let view = HlrView::parallel(
            nalgebra::Vector3::new(0.0, -1.0, 0.0),
            nalgebra::Vector3::z(),
        )
        .unwrap();
        let curves = hlr_lines(&body, &view, &HlrParams::new(1.0e-3), &CancelToken::new()).unwrap();
        let outlines: Vec<_> = curves
            .iter()
            .filter(|c| c.kind == HlrLineKind::Outline)
            .collect();
        assert!(!outlines.is_empty(), "cylinder outline missing");
        for curve in &outlines {
            for &[x, _, z] in &curve.points {
                assert!((x.abs() - 1.0).abs() < 1.0e-3, "outline off radius: {x}");
                assert!(
                    (-1.0e-6..=2.0 + 1.0e-6).contains(&z),
                    "outline off height: {z}"
                );
            }
        }
        assert!(
            outlines
                .iter()
                .any(|c| c.visibility == HlrVisibility::Visible)
        );
    }

    #[test]
    fn perspective_sphere_outline_is_drawn() {
        let mut b = ocad_build::BodyBuilder::new();
        let v = b.add_vertex(Point3::new(1.0, 0.0, 0.0));
        let circle = ocad_geom::Circle3::try_new(
            Point3::origin(),
            nalgebra::Vector3::x(),
            nalgebra::Vector3::y(),
            1.0,
        )
        .unwrap();
        let edge = b
            .add_edge(
                ocad_brep::Curve3::Circle(circle),
                (0.0, std::f64::consts::TAU),
                v,
                v,
                &ocad_math::Tolerances::spike(),
            )
            .unwrap();
        let sphere = ocad_geom::Sphere::try_new(
            Point3::origin(),
            nalgebra::Vector3::x(),
            nalgebra::Vector3::y(),
            nalgebra::Vector3::z(),
            1.0,
        )
        .unwrap();
        b.add_face(
            ocad_brep::Surface::Sphere(sphere),
            true,
            vec![ocad_topo::Loop {
                uses: vec![ocad_topo::EdgeUse {
                    edge,
                    sense: ocad_topo::Sense::Forward,
                }],
            }],
            &ocad_math::Tolerances::spike(),
        )
        .unwrap();
        let body = b.build();
        let view = HlrView::perspective(
            Point3::new(4.0, 0.0, 0.0),
            Point3::origin(),
            nalgebra::Vector3::z(),
        )
        .unwrap();
        let curves = hlr_lines(&body, &view, &HlrParams::new(1.0e-3), &CancelToken::new()).unwrap();
        assert!(
            curves
                .iter()
                .any(|c| c.kind == HlrLineKind::Outline && !c.points.is_empty()),
            "sphere outline missing"
        );
    }

    #[test]
    fn placed_scene_rotates_and_translates_strokes() {
        let body = prim::box_solid([-0.5, -0.5, -0.5], 1.0, 1.0, 1.0).unwrap();
        let angle = std::f64::consts::FRAC_PI_2;
        let (s, c) = (angle.sin(), angle.cos());
        let rotation = nalgebra::Matrix3::new(c, -s, 0.0, s, c, 0.0, 0.0, 0.0, 1.0);
        let placement = Rigid3::new(rotation, nalgebra::Vector3::new(10.0, 0.0, 0.0));
        let view = HlrView::parallel(
            nalgebra::Vector3::new(-1.0, -1.0, -1.0),
            nalgebra::Vector3::z(),
        )
        .unwrap();
        let curves = hlr_scene_lines(
            &[HlrPlacedBody {
                body: &body,
                placement,
            }],
            &view,
            &HlrParams::new(1.0e-4),
            &CancelToken::new(),
        )
        .unwrap();
        let visible = curves
            .iter()
            .filter(|c| c.visibility == HlrVisibility::Visible)
            .count();
        let hidden = curves
            .iter()
            .filter(|c| c.visibility == HlrVisibility::Hidden)
            .count();
        assert_eq!(visible, 9);
        assert_eq!(hidden, 3);
        for curve in &curves {
            for p in &curve.points {
                assert!((9.5..=10.5).contains(&p[0]), "x out of placed box: {p:?}");
                assert!((-0.5 - 1.0e-9..=0.5 + 1.0e-9).contains(&p[1]));
                assert!((-0.5 - 1.0e-9..=0.5 + 1.0e-9).contains(&p[2]));
            }
        }
    }

    #[test]
    fn placed_scene_hides_the_rear_body() {
        let front = prim::box_solid([-1.0, -1.0, 2.0], 4.0, 4.0, 1.0).unwrap();
        let rear = prim::box_solid([0.0, 0.0, 0.0], 1.0, 1.0, 1.0).unwrap();
        let view = HlrView::parallel(
            nalgebra::Vector3::new(0.0, 0.0, -1.0),
            nalgebra::Vector3::y(),
        )
        .unwrap();
        let curves = hlr_scene_lines(
            &[
                HlrPlacedBody {
                    body: &front,
                    placement: Rigid3::identity(),
                },
                HlrPlacedBody {
                    body: &rear,
                    placement: Rigid3::identity(),
                },
            ],
            &view,
            &HlrParams::new(1.0e-4),
            &CancelToken::new(),
        )
        .unwrap();
        let rear_curves: Vec<_> = curves.iter().filter(|c| c.body == 1).collect();
        assert!(!rear_curves.is_empty(), "rear body curves missing");
        assert!(
            rear_curves
                .iter()
                .all(|c| c.visibility == HlrVisibility::Hidden),
            "rear body must be hidden by the front body"
        );
        assert!(curves.iter().any(|c| c.body == 0));
    }

    #[test]
    fn invalid_placement_is_rejected() {
        let body = prim::box_solid([0.0, 0.0, 0.0], 1.0, 1.0, 1.0).unwrap();
        let placed = HlrPlacedBody {
            body: &body,
            placement: Rigid3::new(
                nalgebra::Matrix3::identity() * 2.0,
                nalgebra::Vector3::zeros(),
            ),
        };
        let view = HlrView::parallel(
            nalgebra::Vector3::new(0.0, 0.0, -1.0),
            nalgebra::Vector3::y(),
        )
        .unwrap();
        let result = hlr_scene_lines(
            &[placed],
            &view,
            &HlrParams::new(1.0e-4),
            &CancelToken::new(),
        );
        assert!(matches!(result, Err(HlrLinesError::Hlr(_))));
    }
}
