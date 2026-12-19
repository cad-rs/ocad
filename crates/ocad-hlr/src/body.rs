//! Exact hidden-line strokes of a body seen along a view (E-08).
//!
//! Builds the drawing strokes of a B-rep body — its sharp and smooth edge
//! polylines plus the silhouettes of its curved faces — and hands them to
//! the hidden-line classifier, which splits projected crossings and
//! classifies every piece by exact rays. The view may be parallel or
//! perspective; the silhouette extraction is the same one used by
//! `ocad_tess::silhouette_lines`.

use nalgebra::Point3;
use ocad_brep::Body;
use ocad_tess::{
    CancelToken, EdgeClass, EdgeSampler, SilhouetteParams, SilhouetteView, TessError,
    TessellationParams, edge_classes, silhouette_lines,
};
use ocad_topo::EdgeId;

use crate::hidden::{
    HlrCurve, HlrError, HlrLineKind, HlrParams, HlrSource, HlrStroke, HlrView, hidden_lines,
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
    let strokes = build_strokes(body, view, params, cancel)?;
    Ok(hidden_lines(&[body], view, &strokes, params)?)
}

fn silhouette_view(view: &HlrView) -> Option<SilhouetteView> {
    if let Some(direction) = view.parallel_direction() {
        Some(SilhouetteView::Parallel([
            direction.x,
            direction.y,
            direction.z,
        ]))
    } else {
        view.eye()
            .map(|eye| SilhouetteView::Perspective([eye.x, eye.y, eye.z]))
    }
}

fn build_strokes(
    body: &Body,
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
            points.push(geometry.curve.point(t).map_err(|_| TessError::Evaluation)?);
        }
        if points.len() < 2 {
            continue;
        }
        let closed = (points[0] - points[points.len() - 1]).norm() <= params.tolerance;
        strokes.push(HlrStroke {
            body: 0,
            source: HlrSource::Edge(edge_id),
            kind,
            points,
            closed,
        });
    }
    let Some(view) = silhouette_view(view) else {
        return Err(HlrLinesError::Hlr(HlrError::InvalidParameter("view")));
    };
    let silhouette_params = SilhouetteParams::new(params.tolerance, 128);
    let curves = silhouette_lines(body, &view, &silhouette_params, cancel)?;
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
        let points = curve
            .points
            .iter()
            .map(|p| Point3::new(p[0], p[1], p[2]))
            .collect();
        strokes.push(HlrStroke {
            body: 0,
            source: HlrSource::Face(curve.face),
            kind: HlrLineKind::Outline,
            points,
            closed: curve.closed,
        });
    }
    Ok(strokes)
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::hidden::HlrVisibility;
    use ocad_build::prim;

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
}
