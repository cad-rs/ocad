//! Persistent tessellation definitions and screen-space level selection
//! (T-03, T-09).
//!
//! [`TessellationPlan`] is plain definition data: one prototype and its
//! precision levels, finest first. It survives independently of any mesh
//! cache; the meshes themselves belong to [`TessellationCache`](crate::TessellationCache)
//! and can be discarded and rebuilt.

use crate::TessellationParams;
use crate::cache::PrototypeId;

/// Persistent precision definition for one prototype (T-03, T-09).
///
/// Levels are kept finest first (ascending linear deflection, then angular
/// deflection) and exact duplicates are dropped. The plan holds no mesh data
/// and can be stored or recreated independently of the discardable cache.
#[derive(Debug, Clone, PartialEq)]
pub struct TessellationPlan {
    prototype: PrototypeId,
    levels: Vec<TessellationParams>,
}

impl TessellationPlan {
    /// Builds a plan from a prototype and its precision levels in any order.
    pub fn new(
        prototype: PrototypeId,
        levels: impl IntoIterator<Item = TessellationParams>,
    ) -> Self {
        let mut levels: Vec<TessellationParams> = levels.into_iter().collect();
        levels.sort_by(|a, b| {
            a.linear_deflection
                .total_cmp(&b.linear_deflection)
                .then_with(|| a.angular_deflection.total_cmp(&b.angular_deflection))
        });
        levels.dedup_by(|a, b| {
            a.linear_deflection.to_bits() == b.linear_deflection.to_bits()
                && a.angular_deflection.to_bits() == b.angular_deflection.to_bits()
        });
        Self { prototype, levels }
    }

    /// Builds a single-level plan.
    pub fn single(prototype: PrototypeId, params: TessellationParams) -> Self {
        Self {
            prototype,
            levels: vec![params],
        }
    }

    /// The prototype these levels describe.
    pub fn prototype(&self) -> PrototypeId {
        self.prototype
    }

    /// Precision levels, finest first.
    pub fn levels(&self) -> &[TessellationParams] {
        &self.levels
    }

    /// The level at `index`, if the plan has it.
    pub fn level(&self, index: usize) -> Option<&TessellationParams> {
        self.levels.get(index)
    }

    /// Number of precision levels.
    pub fn len(&self) -> usize {
        self.levels.len()
    }

    /// Whether the plan has no precision levels.
    pub fn is_empty(&self) -> bool {
        self.levels.is_empty()
    }
}

/// Screen-space level selection policy (T-03).
///
/// The selector chooses the coarsest level whose linear deflection projects
/// to at most [`LodSelector::max_error_px`] pixels, with a hysteresis dead
/// band to avoid level popping while the view changes. Deflections are model
/// units; the caller supplies the instance's maximum axis scale and the
/// viewport's pixels per world unit.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LodSelector {
    /// Largest chord error allowed on screen, in pixels.
    pub max_error_px: f64,
    /// Dead band around the threshold as a fraction of it, clamped to
    /// `0..=0.9`; a coarser level is adopted only with this much headroom
    /// and a finer one only when the current error clearly exceeds it.
    pub hysteresis: f64,
}

impl Default for LodSelector {
    fn default() -> Self {
        Self {
            max_error_px: 1.0,
            hysteresis: 0.25,
        }
    }
}

impl LodSelector {
    /// Builds a selector with an explicit error budget and hysteresis band.
    pub const fn new(max_error_px: f64, hysteresis: f64) -> Self {
        Self {
            max_error_px,
            hysteresis,
        }
    }

    /// Chooses a level index for `plan`.
    ///
    /// Returns `0` (the finest level) when the plan has no levels or the
    /// viewport scale is unusable. `current` is clamped to the plan's range
    /// and returned when the hysteresis band keeps it.
    pub fn select(
        &self,
        plan: &TessellationPlan,
        world_scale: f64,
        pixels_per_world_unit: f64,
        current: usize,
    ) -> usize {
        let levels = plan.levels();
        self.select_index(
            levels.len(),
            |index| levels[index].linear_deflection,
            world_scale,
            pixels_per_world_unit,
            current,
        )
    }

    /// Chooses a level index from finest-first linear deflections.
    pub fn select_deflections(
        &self,
        deflections: &[f64],
        world_scale: f64,
        pixels_per_world_unit: f64,
        current: usize,
    ) -> usize {
        self.select_index(
            deflections.len(),
            |index| deflections[index],
            world_scale,
            pixels_per_world_unit,
            current,
        )
    }

    fn select_index(
        &self,
        count: usize,
        deflection: impl Fn(usize) -> f64,
        world_scale: f64,
        pixels_per_world_unit: f64,
        current: usize,
    ) -> usize {
        if count == 0 {
            return 0;
        }
        let last = count - 1;
        let current = current.min(last);
        if !self.max_error_px.is_finite()
            || self.max_error_px <= 0.0
            || !world_scale.is_finite()
            || world_scale <= 0.0
            || !pixels_per_world_unit.is_finite()
            || pixels_per_world_unit <= 0.0
        {
            return 0;
        }
        let error_at =
            |index: usize| -> f64 { deflection(index) * world_scale * pixels_per_world_unit };
        let threshold = self.max_error_px;
        let mut target = 0usize;
        for index in 0..count {
            let error = error_at(index);
            if error.is_finite() && error <= threshold {
                target = index;
            } else {
                break;
            }
        }
        if target == current {
            return current;
        }
        let band = self.hysteresis.clamp(0.0, 0.9);
        if target > current {
            if error_at(target) <= threshold * (1.0 - band) {
                target
            } else {
                current
            }
        } else if error_at(current) > threshold * (1.0 + band) {
            target
        } else {
            current
        }
    }
}
