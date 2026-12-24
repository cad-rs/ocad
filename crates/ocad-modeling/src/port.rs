//! The pair-walk port over a carried body surface (docs/tech-selection.md
//! §60): the non-analytic kinds the boolean's section dispatch hands to
//! the joint walkers, with the natural window, the revolution seam, and
//! the work-window clipping the ruled axes need. The draw-side carrier
//! port stays separate — its consolidation belongs to the §27 rewrite
//! track's replacement slice, and the two consumers carry different
//! lifetime and window contracts meanwhile.

use nalgebra::Vector3;
use ocad_brep::Surface;
use ocad_geom::GeomError;
use ocad_geomalgo::ParamSurface;

/// One operand face's parametric view for the marching tiers.
pub(crate) struct FacePort<'a> {
    surface: &'a Surface,
    win: ((f64, f64), (f64, f64)),
    caller_window: bool,
    boundary_arcs: Vec<Vec<(f64, f64)>>,
}

impl<'a> FacePort<'a> {
    /// Builds the port. `caller_window` marks a face with boundary loops
    /// (the window then rides the face's own edges); a wireless face keeps
    /// its natural window.
    pub(crate) fn new(
        surface: &'a Surface,
        win: ((f64, f64), (f64, f64)),
        caller_window: bool,
    ) -> Self {
        Self {
            surface,
            win,
            caller_window,
            boundary_arcs: Vec::new(),
        }
    }

    /// The port's carried kind; `None` for the kinds the boolean's
    /// analytic ladder owns (plane and the quadrics go through the exact
    /// dispatch and the implicit walk).
    pub(crate) fn for_surface(surface: &'a Surface) -> Option<Self> {
        let win = match surface {
            Surface::Extrusion(s) => (s.u_domain(), (f64::NEG_INFINITY, f64::INFINITY)),
            Surface::Revolution(s) => ((0.0, std::f64::consts::TAU), s.v_domain()),
            Surface::Spline(s) => s.domain(),
            _ => return None,
        };
        Some(Self::new(surface, win, false))
    }

    /// Narrows the port's window to the face's own uv reach (the loop
    /// edges' sampled uv bounding box) — the face-local window the
    /// walkers seed inside of.
    pub(crate) fn with_uv_window(&mut self, win: ((f64, f64), (f64, f64))) {
        self.win = win;
        self.caller_window = true;
    }

    /// Attaches the face's boundary edges' UV polylines for the boundary
    /// seed search.
    pub(crate) fn with_boundary_arcs(&mut self, arcs: Vec<Vec<(f64, f64)>>) {
        self.boundary_arcs = arcs;
    }
}

impl ParamSurface for FacePort<'_> {
    fn point(&self, u: f64, v: f64) -> Result<nalgebra::Point3<f64>, GeomError> {
        self.surface.point(u, v).map_err(|_| GeomError::OutOfDomain)
    }

    fn derivatives(&self, u: f64, v: f64) -> Result<(Vector3<f64>, Vector3<f64>), GeomError> {
        self.surface
            .derivatives(u, v)
            .map_err(|_| GeomError::OutOfDomain)
    }

    fn window(&self) -> ((f64, f64), (f64, f64)) {
        self.win
    }

    fn u_period(&self) -> Option<f64> {
        match self.surface {
            Surface::Revolution(_) => Some(std::f64::consts::TAU),
            _ => None,
        }
    }

    fn is_spline(&self) -> bool {
        matches!(self.surface, Surface::Spline(_))
    }

    fn has_caller_window(&self) -> bool {
        self.caller_window
    }

    fn is_singular(&self, u: f64, v: f64) -> bool {
        if !matches!(self.surface, Surface::Revolution(_)) {
            return false;
        }
        let Ok((su, sv)) = self.surface.derivatives(u, v) else {
            return false;
        };
        let (a, b) = (su.norm(), sv.norm());
        let hi = a.max(b);
        hi > 1.0e-300 && a.min(b) <= 1.0e-9 * hi
    }

    fn window_near(&self, target: nalgebra::Point3<f64>, scale: f64) -> ((f64, f64), (f64, f64)) {
        // Ruled axes clip against a work window around the target: the
        // point's uv projection centers each unbounded axis.
        let Ok((tu, tv)) = ocad_topoalgo::surface_to_uv(self.surface, target) else {
            return self.win;
        };
        let clip = |axis: (f64, f64), at: f64| -> (f64, f64) {
            if axis.0.is_finite() && axis.1.is_finite() {
                axis
            } else {
                (at - scale, at + scale)
            }
        };
        (clip(self.win.0, tu), clip(self.win.1, tv))
    }

    fn anchor(&self) -> nalgebra::Point3<f64> {
        // A representative finite point: the window's midpoint, falling
        // back to the basis carrier's middle for unbounded axes.
        let mid = |axis: (f64, f64)| -> f64 {
            if axis.0.is_finite() && axis.1.is_finite() {
                0.5 * (axis.0 + axis.1)
            } else {
                0.0
            }
        };
        let (u, v) = (mid(self.win.0), mid(self.win.1));
        self.surface
            .point(u, v)
            .unwrap_or(nalgebra::Point3::origin())
    }

    fn extent_hint(&self) -> f64 {
        // The sampled window's reach around the anchor (a radius-like
        // extent the work-box sizing swallows).
        let anchor = self.anchor();
        let ((u0, u1), (v0, v1)) = self.win;
        let at = |t: f64, lo: f64, hi: f64| {
            if lo.is_finite() && hi.is_finite() {
                lo + (hi - lo) * t
            } else {
                0.0
            }
        };
        let mut reach = 1.0f64;
        for i in 0..=4 {
            for j in 0..=4 {
                if let Ok(p) = self
                    .surface
                    .point(at(i as f64 / 4.0, u0, u1), at(j as f64 / 4.0, v0, v1))
                {
                    reach = reach.max((p - anchor).norm());
                }
            }
        }
        reach
    }

    fn mesh_counts(&self) -> Option<(usize, usize)> {
        match self.surface {
            Surface::Revolution(_) | Surface::Extrusion(_) => Some((15, 15)),
            Surface::Spline(_) => Some((15, 15)),
            _ => None,
        }
    }

    fn seed_sample_counts(&self, window: ((f64, f64), (f64, f64))) -> (usize, usize) {
        self.surface.domain_sample_counts(window)
    }

    fn boundary_arcs(&self) -> Vec<Vec<(f64, f64)>> {
        self.boundary_arcs.clone()
    }
}
