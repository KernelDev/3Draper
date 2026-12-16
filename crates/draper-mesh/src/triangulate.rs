// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 KernelDev
//! Face triangulation — converts B-Rep faces to triangle meshes.
//!
//! Design principles:
//! 1. Edge curves are sampled at consistent parameter values so shared edges
//!    between adjacent faces produce identical 3D points (triangulation consistency).
//! 2. Planes use minimum number of triangles (ear-clipping, no interior subdivision).
//! 3. Curved surfaces use edge samples as boundary ring vertices.
//! 4. Watertight by construction — shared edges produce bit-identical vertices via the unified edge cache.
//! 5. TriangulationGuard prevents runaway computation on pathological faces.
//
// Note: Several legacy helper functions (older `_with_boundary` variants, UV range
// estimators, projection helpers) are retained as reference implementations and
// for use in diagnostic tools. They are marked `#[allow(dead_code)]` below.
#![allow(dead_code)]

use crate::mesh::TriangleMesh;
use crate::edge_cache::EdgeDiscretizationCache;
use draper_geometry::{
    Point3d, Point2d, Direction3d,
    Surface, Plane, CylinderSurface, SphereSurface, TorusSurface,
    ConeSurface, NurbsSurface,
    ToleranceContext,
};
use draper_topology::{Face, Wire, Edge, Solid, Compound, TopoId};
// WASM-compatible Instant: on native uses std::time::Instant,
// on wasm32 uses web_time::Instant (backed by performance.now()).
#[cfg(not(target_arch = "wasm32"))]
use std::time::Instant;
#[cfg(target_arch = "wasm32")]
use web_time::Instant;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Arc;

/// Guard that prevents individual face triangulation from running too long.
///
/// If a face takes longer than the configured time limit, its triangulation
/// is aborted and an empty mesh is returned. This prevents the entire
/// application from hanging on pathological geometry (e.g., 660 NURBS faces
/// in drill_top.stp).
///
/// # Usage
/// ```ignore
/// let guard = TriangulationGuard::new(std::time::Duration::from_secs(5));
/// if guard.should_abort() {
///     return TriangleMesh::new();
/// }
/// ```
#[derive(Clone, Debug)]
pub struct TriangulationGuard {
    /// Maximum time allowed for triangulation of a single face.
    time_limit: std::time::Duration,
    /// When the guard was created.
    start: Instant,
    /// Whether the guard has been triggered.
    aborted: bool,
}

impl TriangulationGuard {
    /// Create a new guard with a default time limit of 5 seconds per face.
    pub fn new() -> Self {
        Self::with_limit(std::time::Duration::from_secs(5))
    }

    /// Create a new guard with a custom time limit.
    pub fn with_limit(time_limit: std::time::Duration) -> Self {
        Self {
            time_limit,
            start: Instant::now(),
            aborted: false,
        }
    }

    /// Check if the time limit has been exceeded.
    /// Returns `true` if the triangulation should be aborted.
    pub fn should_abort(&mut self) -> bool {
        if self.aborted {
            return true;
        }
        if self.start.elapsed() > self.time_limit {
            self.aborted = true;
            true
        } else {
            false
        }
    }

    /// Check if the guard has been triggered (read-only).
    pub fn is_aborted(&self) -> bool {
        self.aborted
    }

    /// Reset the guard for a new face.
    pub fn reset(&mut self) {
        self.start = Instant::now();
        self.aborted = false;
    }

    /// Get the elapsed time since the guard was created or last reset.
    pub fn elapsed(&self) -> std::time::Duration {
        self.start.elapsed()
    }
}

impl Default for TriangulationGuard {
    fn default() -> Self {
        Self::new()
    }
}
use std::f64::consts::PI;
use std::collections::HashMap;

/// Steiner grid budget profile — controls the maximum grid density
/// per face based on the target platform.
///
/// Profiles were introduced after the regression caused by the global
/// caps `n_u ≤ 64, n_v ≤ 32` (commit `276735c`). Those caps were too
/// aggressive for desktop and produced visibly coarse meshes. The
/// profile system restores desktop quality while keeping mobile fast.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SteinerBudgetProfile {
    /// Desktop profile — high-quality grid.
    /// `n_u ≤ 96`, `n_v ≤ 64` for cylinder/cone.
    /// `n_u/n_v ≤ 64` for plane.
    /// Used when running on native or wide-screen WASM (≥ 1024 px).
    Desktop,
    /// Tablet profile — balanced.
    /// `n_u ≤ 64`, `n_v ≤ 32`.
    /// Used for WASM on medium screens (768–1023 px).
    Tablet,
    /// Mobile profile — coarser grid for slower CPUs.
    /// `n_u ≤ 32`, `n_v ≤ 16`.
    /// Used for WASM on narrow screens (< 768 px).
    Mobile,
}

impl SteinerBudgetProfile {
    /// Maximum number of U subdivisions for cylinder/cone Steiner grid.
    pub fn max_u_cyl(&self) -> usize {
        match self {
            Self::Desktop => 96,
            Self::Tablet => 64,
            Self::Mobile => 32,
        }
    }
    /// Maximum number of V subdivisions for cylinder/cone Steiner grid.
    pub fn max_v_cyl(&self) -> usize {
        match self {
            Self::Desktop => 64,
            Self::Tablet => 32,
            Self::Mobile => 16,
        }
    }
    /// Maximum number of U/V subdivisions for planar Steiner grid.
    pub fn max_uv_plane(&self) -> usize {
        match self {
            Self::Desktop => 64,
            Self::Tablet => 48,
            Self::Mobile => 32,
        }
    }
    /// Budget multiplier — how many candidate points to generate
    /// relative to the requested budget. Higher = more filtering work
    /// but better grid structure preservation.
    pub fn candidate_multiplier(&self) -> f64 {
        match self {
            Self::Desktop => 2.0,
            Self::Tablet => 1.5,
            Self::Mobile => 1.25,
        }
    }

    /// Adaptive per-face-area budget multiplier.
    ///
    /// Computes a multiplier for `max_face_triangles` based on the face's
    /// area relative to the total bounding box area of the part. This allows
    /// large faces to receive more Steiner points (up to 2×) while small
    /// faces use fewer (down to 0.5×), preventing budget overflow on parts
    /// with many tiny faces (e.g. fillets on drill_top.stp).
    ///
    /// # Arguments
    /// * `face_area_fraction` — face area / total bbox surface area, in [0, 1].
    ///   If the caller doesn't know the bbox area, pass 1.0 (no adjustment).
    ///
    /// # Returns
    /// Multiplier in [0.5, 2.0]:
    /// - face < 1% of bbox → 0.5× budget (small face, few triangles needed)
    /// - face 1%–25% of bbox → linear interpolation from 0.5× to 1.0×
    /// - face > 25% of bbox → 2.0× budget (large face needs more detail)
    pub fn face_area_budget_multiplier(&self, face_area_fraction: f64) -> f64 {
        // Clamp to valid range
        let f = face_area_fraction.clamp(0.0, 1.0);

        if f < 0.01 {
            // Face area < 1% of bbox → minimal budget
            0.5
        } else if f < 0.25 {
            // Linear interpolation from 0.5 at 1% to 1.0 at 25%
            // t goes from 0.0 (at 1%) to 1.0 (at 25%)
            let t = (f - 0.01) / (0.25 - 0.01);
            0.5 + t * 0.5
        } else {
            // Face area > 25% of bbox → generous budget
            // But cap at 2.0 to prevent excessive tessellation
            // Scale from 1.0 at 25% to 2.0 at 100%
            let t = ((f - 0.25) / 0.75).min(1.0);
            1.0 + t * 1.0
        }
    }
    /// Minimum floor for n_u (cylinder/cone) — prevents visually
    /// broken grids even at extreme LOD downgrades.
    pub fn min_u_cyl(&self) -> usize {
        match self {
            Self::Desktop => 12,
            Self::Tablet => 10,
            Self::Mobile => 8,
        }
    }

    // ── Sphere-specific profile methods ──────────────────────────────
    //
    // Sphere parameterization: u ∈ [0, 2π] (azimuthal), v ∈ [0, π] (polar).
    // Both directions trace great circles of radius R, so the same
    // chord-error formula `d_max = 2·acos(1 - tol/R)` applies to both.
    //
    // Caps mirror the cylinder values (same u period 2π), but v caps
    // are slightly smaller because v_span = π is half of u_span = 2π
    // (so v needs fewer subdivisions for the same chord error).

    /// Maximum number of U subdivisions for sphere Steiner grid.
    /// Same as cylinder (u period is 2π for both).
    pub fn max_u_sphere(&self) -> usize {
        match self {
            Self::Desktop => 96,
            Self::Tablet => 64,
            Self::Mobile => 32,
        }
    }
    /// Maximum number of V subdivisions for sphere Steiner grid.
    /// Slightly smaller than cylinder because v_span = π (half of u_span = 2π).
    pub fn max_v_sphere(&self) -> usize {
        match self {
            Self::Desktop => 64,
            Self::Tablet => 32,
            Self::Mobile => 16,
        }
    }
    /// Minimum floor for n_u (sphere). Same as cylinder.
    pub fn min_u_sphere(&self) -> usize {
        match self {
            Self::Desktop => 12,
            Self::Tablet => 10,
            Self::Mobile => 8,
        }
    }
    /// Minimum floor for n_v (sphere). Smaller than min_u because v_span
    /// is half of u_span — a sphere face needs at least a few polar rows
    /// to look smooth, but not as many as azimuthal.
    pub fn min_v_sphere(&self) -> usize {
        match self {
            Self::Desktop => 8,
            Self::Tablet => 6,
            Self::Mobile => 4,
        }
    }

    // ── Torus-specific profile methods ───────────────────────────────
    //
    // Torus parameterization: u ∈ [0, 2π] (around main ring, radius R),
    // v ∈ [0, 2π] (around tube, radius r). Both directions are periodic.
    //
    // Chord error in u uses radius (R + r) (worst case = outer equator).
    // Chord error in v uses radius r (the tube).
    //
    // The minimum floor for n_u/n_v is 24 on desktop — below this,
    // fillets look "faceted" instead of smooth (per UNIVERSAL_STEP_PLAN
    // task 2.3.2). Mobile/Tablet use lower floors to stay responsive.

    /// Maximum number of U subdivisions for torus Steiner grid.
    /// Same as cylinder/sphere (u period is 2π for all).
    pub fn max_u_torus(&self) -> usize {
        match self {
            Self::Desktop => 96,
            Self::Tablet => 64,
            Self::Mobile => 32,
        }
    }
    /// Maximum number of V subdivisions for torus Steiner grid.
    /// Same as max_v_cyl / max_v_sphere.
    pub fn max_v_torus(&self) -> usize {
        match self {
            Self::Desktop => 64,
            Self::Tablet => 32,
            Self::Mobile => 16,
        }
    }
    /// Minimum floor for n_u (torus). 24 on desktop per plan task 2.3.2
    /// ("min(24, n) — иначе fillet выглядит гранёным").
    pub fn min_u_torus(&self) -> usize {
        match self {
            Self::Desktop => 24,
            Self::Tablet => 20,
            Self::Mobile => 16,
        }
    }
    /// Minimum floor for n_v (torus). Same as min_u_torus — both
    /// directions need at least 24 samples to look smooth.
    pub fn min_v_torus(&self) -> usize {
        self.min_u_torus()
    }

    // ── Revolution-specific profile methods ────────────────────────────
    //
    // RevolutionSurface parameterization: u ∈ [0, 2π] (revolution angle),
    // v ∈ [v_min, v_max] (profile curve parameter). Only u is periodic.
    //
    // n_u uses the maximum revolution radius (max distance from profile
    // to axis) — the same chord-error formula as cylinder.
    // n_v depends on the profile curve type:
    //   - Line → uniform, few subdivisions (2–8)
    //   - Circle/Arc → chord-error with the circle radius
    //   - NURBS/general → adaptive sampling of profile curvature
    //
    // The minimum floor for n_u is 12 on desktop (same as cylinder) to
    // avoid faceted revolution surfaces. n_v minimum is lower (4) since
    // linear profiles need few v-samples.

    /// Maximum number of U subdivisions for revolution Steiner grid.
    /// Same as cylinder (u period is 2π).
    pub fn max_u_revolution(&self) -> usize {
        match self {
            Self::Desktop => 96,
            Self::Tablet => 64,
            Self::Mobile => 32,
        }
    }
    /// Maximum number of V subdivisions for revolution Steiner grid.
    pub fn max_v_revolution(&self) -> usize {
        match self {
            Self::Desktop => 64,
            Self::Tablet => 32,
            Self::Mobile => 16,
        }
    }
    /// Minimum floor for n_u (revolution). 12 on desktop, same as cylinder.
    pub fn min_u_revolution(&self) -> usize {
        match self {
            Self::Desktop => 12,
            Self::Tablet => 10,
            Self::Mobile => 8,
        }
    }
    /// Minimum floor for n_v (revolution). 4 on desktop — linear profiles
    /// need few v-samples, but curved profiles need more. The adaptive
    /// profile sampling will push n_v higher for curved profiles.
    pub fn min_v_revolution(&self) -> usize {
        match self {
            Self::Desktop => 4,
            Self::Tablet => 3,
            Self::Mobile => 2,
        }
    }

    // ── Extrusion-specific profile methods ─────────────────────────────
    //
    // ExtrusionSurface parameterization: u ∈ [u_min, u_max] (profile curve
    // parameter), v ∈ [v_min, v_max] (extrusion distance along direction).
    // Neither direction is periodic.
    //
    // n_u depends on the profile curve type (same logic as revolution):
    //   - Line → uniform, few subdivisions (2–8)
    //   - Circle/Arc → chord-error with the circle radius
    //   - NURBS/general → adaptive sampling of profile curvature
    //
    // n_v is almost always small (2–8) because the extrusion direction
    // is STRAIGHT (dS/dv = D = constant). The surface has zero curvature
    // in v — only the profile contributes curvature.

    /// Maximum number of U subdivisions for extrusion Steiner grid.
    /// Same as revolution (profile-dependent, not angular).
    pub fn max_u_extrusion(&self) -> usize {
        match self {
            Self::Desktop => 64,
            Self::Tablet => 48,
            Self::Mobile => 32,
        }
    }
    /// Maximum number of V subdivisions for extrusion Steiner grid.
    /// Lower than other surfaces — extrusion direction is always straight.
    pub fn max_v_extrusion(&self) -> usize {
        match self {
            Self::Desktop => 16,
            Self::Tablet => 10,
            Self::Mobile => 8,
        }
    }
    /// Minimum floor for n_u (extrusion). 6 on desktop — lower than
    /// revolution because extrusion profiles tend to be simpler.
    pub fn min_u_extrusion(&self) -> usize {
        match self {
            Self::Desktop => 6,
            Self::Tablet => 5,
            Self::Mobile => 4,
        }
    }
    /// Minimum floor for n_v (extrusion). 2 on desktop — extrusion
    /// direction is always straight, so very few v-samples needed.
    pub fn min_v_extrusion(&self) -> usize {
        match self {
            Self::Desktop => 2,
            Self::Tablet => 2,
            Self::Mobile => 2,
        }
    }

    // ── NURBS Steiner budget ──────────────────────────────────
    // NURBS surfaces are the most general case. Unlike analytic
    // surfaces (sphere, torus, cylinder), NURBS have no fixed
    // curvature formula — the grid density depends on degree,
    // control point layout, and knot vector. The budget here is
    // a per-axis CAP: the actual n_u/n_v are derived from
    // `parameter_division_2d` chord-error subdivision, then
    // densified if below the 8×8 minimum for faces with holes.

    /// Maximum number of u-subdivisions for NURBS Steiner grids.
    pub fn max_u_nurbs(&self) -> usize {
        match self {
            Self::Desktop => 96,
            Self::Tablet => 64,
            Self::Mobile => 32,
        }
    }

    /// Maximum number of v-subdivisions for NURBS Steiner grids.
    pub fn max_v_nurbs(&self) -> usize {
        match self {
            Self::Desktop => 96,
            Self::Tablet => 64,
            Self::Mobile => 32,
        }
    }

    /// Minimum number of u-subdivisions for NURBS Steiner grids.
    /// This is only used for the 8×8 densify floor (faces with holes);
    /// bilinear NURBS (deg 1×1) skip the grid entirely.
    pub fn min_u_nurbs(&self) -> usize {
        match self {
            Self::Desktop => 8,
            Self::Tablet => 6,
            Self::Mobile => 4,
        }
    }

    /// Minimum number of v-subdivisions for NURBS Steiner grids.
    pub fn min_v_nurbs(&self) -> usize {
        match self {
            Self::Desktop => 8,
            Self::Tablet => 6,
            Self::Mobile => 4,
        }
    }
}

impl Default for SteinerBudgetProfile {
    fn default() -> Self {
        // Default to Desktop — native builds and tests use this.
        // The WASM viewer overrides via `TriangulationParams::steiner_profile`.
        Self::Desktop
    }
}

/// Triangulation parameters.
#[derive(Clone)]
pub struct TriangulationParams {
    /// Maximum edge length in the triangulation.
    pub max_edge_length: f64,
    /// Maximum deviation from the true surface.
    pub max_deviation: f64,
    /// Number of angular samples for cylindrical/spherical surfaces.
    pub angular_samples: usize,
    /// Number of height samples for cylindrical surfaces.
    pub height_samples: usize,
    /// Maximum angular deviation in radians between adjacent face normals.
    pub max_angular_deviation: f64,
    /// LOD detail level (1.0 = normal, 0.5 = coarser, 2.0 = finer).
    pub detail_level: f64,
    /// Whether to use adaptive sampling based on curvature.
    pub adaptive: bool,
    /// Whether to use parallel triangulation (multi-threaded via rayon).
    /// When `false` (default), uses the existing single-threaded path.
    /// When `true`, uses `rayon::par_iter()` to triangulate faces in parallel.
    pub parallel: bool,
    /// Optional progress callback invoked periodically during triangulation.
    /// Called with `(faces_completed, total_faces)`.
    /// Only used when `parallel` is `true`.
    pub progress_callback: Option<Arc<dyn Fn(usize, usize) + Send + Sync>>,
    /// Maximum number of triangles per face. If a face's grid would produce
    /// more triangles than this budget, the resolution is reduced.
    /// This prevents a single face from generating millions of triangles
    /// that freeze the browser on WASM. Default: 2000.
    pub max_face_triangles: usize,
    /// Steiner grid budget profile — controls max grid density per face.
    /// Defaults to `Desktop`. The WASM viewer sets this to `Mobile` or
    /// `Tablet` based on screen width to keep mobile devices responsive.
    pub steiner_profile: SteinerBudgetProfile,
    /// Whether curved faces insert interior Steiner points through the
    /// proper CDT (earcutr boundary + Bowyer-Watson insertion,
    /// `custom_cdt::triangulate_polygon_cdt`) instead of appending them
    /// to the earcutr ring (spike-chain).
    ///
    /// The CDT path produces provably hole-free PER-FACE triangulations
    /// (regression: `test_steiner_insertion_no_interior_gaps_vs_legacy_earcutr`),
    /// but is **default-off**: faces sharing one NURBS surface receive the
    /// same shared Steiner points yet build DIFFERENT CDT connectivity per
    /// face, so the merged mesh gains cross-face boundary edges on dirty
    /// files (HOUSING #47598: 6035 → 14292). Turning this on requires the
    /// surface-level canonical triangulation (triangulate the shared grid
    /// once per NURBS surface, then extract per-face sub-triangulations).
    pub use_cdt_steiner: bool,
    /// Whether NURBS faces sharing one surface are triangulated through a
    /// SURFACE-LEVEL CANONICAL CDT (one `CanonicalSurfaceCdt` per shared
    /// NURBS, per-face sub-triangulation extraction) instead of per-face
    /// CDT/earcutr runs.
    ///
    /// This is the safe way to enable interior Steiner coverage: all
    /// faces' rim loops become constraint edges of ONE triangulation, so
    /// Steiner-to-rim connectivity is shared by construction and cannot
    /// add cross-face boundary edges (the failure mode that keeps
    /// `use_cdt_steiner` default-off — HOUSING 6035 → 14292). Interior
    /// holes the legacy earcutr spike-chain leaks get filled by the
    /// canonical Steiner grid instead.
    ///
    /// Requires the converter pre-pass
    /// (`StepConverter::pre_compute_canonical_surface_cdts`) — without it
    /// the flag is inert and every face takes the legacy path (default
    /// off; never-worsen fallbacks at every stage).
    pub use_surface_canonical_cdt: bool,
    /// Target fraction of triangles to KEEP after post-triangulation decimation.
    /// `1.0` = no decimation (keep all triangles).
    /// `0.1` = keep only 10% of triangles (very coarse, ~90% reduction).
    /// `0.0` is invalid (treated as 1.0).
    ///
    /// Decimation is applied as a POST-PROCESS step on the final mesh:
    ///   1. Triangulate the BREP normally (per-face).
    ///   2. Weld shared vertices (so adjacent triangles actually share edges).
    ///   3. Apply shortest-edge-collapse decimation until the target triangle
    ///      count is reached OR no more collapsible edges remain.
    ///
    /// This is what makes "Preview" (LOD 0.1) visibly different from "Ultra"
    /// (LOD 1.0) on files like Zentralstaender.stp — most of whose faces are
    /// planar with linear edges, so per-face triangulation alone produces the
    /// same N-2 triangles regardless of LOD. Decimation collapses coplanar
    /// internal edges, drastically reducing the count for low LOD.
    ///
    /// When `adaptive_lod_enabled` is true, decimation is SKIPPED because
    /// the per-face triangle budget is already controlled via
    /// `target_triangles_per_face` → `max_face_triangles`.
    pub keep_ratio: f64,
    /// Target number of triangles PER FACE when adaptive LOD is enabled.
    ///
    /// When `Some(n)`, each face is triangulated with a budget of ≤ n
    /// triangles, and `max_face_triangles` is capped to this value.
    /// This replaces the old approach of triangulating every face at
    /// full quality and then decimating the combined mesh.
    ///
    /// The budget is computed as:
    ///   target_per_face = (lod × TOTAL_BUDGET) / face_count
    /// where TOTAL_BUDGET = 100 000 for LOD 1.0.
    ///
    /// Small faces naturally use fewer triangles (they have fewer boundary
    /// points), leaving budget for larger, more curved faces.
    ///
    /// When `None`, the original `max_face_triangles` from `for_lod()`
    /// is used (uniform per face, same as before).
    pub target_triangles_per_face: Option<usize>,
    /// Whether adaptive LOD is enabled.
    ///
    /// When `true`:
    /// - `target_triangles_per_face` controls the per-face triangle budget
    ///   (computed from total budget / face count × LOD factor).
    /// - Post-triangulation decimation is SKIPPED (each face already
    ///   respects its budget, so global decimation is unnecessary).
    /// - `max_face_triangles` is capped to `target_triangles_per_face`.
    ///
    /// When `false` (default):
    /// - The original uniform per-face budget is used.
    /// - Post-triangulation decimation is applied when `keep_ratio < 1.0`.
    pub adaptive_lod_enabled: bool,
    /// Total surface area of the bounding box of the part, used for
    /// adaptive per-face-area budget scaling (task 1.1.4).
    ///
    /// When `Some(area)`, each face's `max_face_triangles` is scaled by
    /// `steiner_profile.face_area_budget_multiplier(face_area / area)`.
    /// Large faces (>25% of bbox) get up to 2× budget; small faces (<1%)
    /// get 0.5× budget. This prevents budget overflow on parts with many
    /// tiny faces (e.g. fillets on drill_top.stp) while giving large
    /// curved faces enough Steiner points.
    ///
    /// When `None`, no per-face-area adjustment is applied (uniform budget).
    pub bbox_surface_area: Option<f64>,
    /// Override for the per-BREP wall-clock time limit.
    ///
    /// Defaults to `None` (use platform-specific defaults: 30s WASM,
    /// **unlimited** native — load-dependent face skipping made output
    /// non-reproducible, so native defaults to no wall-clock budget).
    /// When `Some(duration)`, the BREP session uses this value instead of the
    /// default, allowing tests to simulate timeout scenarios with very short
    /// limits (e.g. 1s).
    pub brep_time_limit_override: Option<std::time::Duration>,
    /// Override for the per-face wall-clock time limit.
    ///
    /// Defaults to `None` (use platform-specific defaults: 3s WASM,
    /// **unlimited** native). When `Some(duration)`, each face gets this time
    /// budget instead of the default, allowing tests to force face-level
    /// timeouts.
    pub face_time_limit_override: Option<std::time::Duration>,
}

impl std::fmt::Debug for TriangulationParams {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("TriangulationParams")
            .field("max_edge_length", &self.max_edge_length)
            .field("max_deviation", &self.max_deviation)
            .field("angular_samples", &self.angular_samples)
            .field("height_samples", &self.height_samples)
            .field("max_angular_deviation", &self.max_angular_deviation)
            .field("detail_level", &self.detail_level)
            .field("adaptive", &self.adaptive)
            .field("parallel", &self.parallel)
            .field("max_face_triangles", &self.max_face_triangles)
            .field("steiner_profile", &self.steiner_profile)
            .field("keep_ratio", &self.keep_ratio)
            .field("target_triangles_per_face", &self.target_triangles_per_face)
            .field("adaptive_lod_enabled", &self.adaptive_lod_enabled)
            .field("bbox_surface_area", &self.bbox_surface_area)
            .field("brep_time_limit_override", &self.brep_time_limit_override)
            .field("face_time_limit_override", &self.face_time_limit_override)
            .field("progress_callback", &self.progress_callback.as_ref().map(|_| "Some(...)"))
            .finish()
    }
}

impl Default for TriangulationParams {
    fn default() -> Self {
        Self {
            max_edge_length: 1.0,
            max_deviation: 0.01,
            angular_samples: 32,
            height_samples: 8,
            max_angular_deviation: 0.1,
            detail_level: 1.0,
            adaptive: true,
            parallel: false,
            progress_callback: None,
            max_face_triangles: 8000,
            steiner_profile: SteinerBudgetProfile::default(),
            use_cdt_steiner: false,
            use_surface_canonical_cdt: false,
            keep_ratio: 1.0, // No decimation by default — preserve backward compatibility
            target_triangles_per_face: None,
            adaptive_lod_enabled: false,
            bbox_surface_area: None,
            brep_time_limit_override: None,
            face_time_limit_override: None,
        }
    }
}

impl TriangulationParams {
    /// Create parameters for a specific Level of Detail (LOD).
    ///
    /// LOD is a value in [0.0, 1.0] where:
    /// - `0.0` = coarsest (minimum triangles, for distant/preview)
    /// - `0.5` = medium (balanced quality/performance)
    /// - `1.0` = full quality (default parameters)
    ///
    /// The LOD value scales `max_deviation`, `angular_samples`,
    /// `height_samples`, and `max_face_triangles` accordingly.
    /// Lower LOD means fewer triangles (coarser mesh) and larger
    /// allowed deviation from the true surface.
    ///
    /// # Example
    /// ```ignore
    /// // Preview quality (very coarse, fast)
    /// let preview = TriangulationParams::for_lod(0.1);
    /// // Medium quality (interactive)
    /// let medium = TriangulationParams::for_lod(0.5);
    /// // Full quality
    /// let full = TriangulationParams::for_lod(1.0);
    /// ```
    pub fn for_lod(lod: f64) -> Self {
        let lod = lod.clamp(0.0, 1.0);

        // Scale max_deviation: at LOD 0.0, allow 100× more deviation;
        // at LOD 1.0, use the default 0.01.
        // The relationship is exponential: deviation = 0.01 / lod^2
        // (capped at 1.0 for very low LOD).
        let max_deviation = if lod < 0.01 {
            1.0 // Very coarse — large deviation allowed
        } else {
            0.01 / (lod * lod).min(1.0)
        };

        // Scale angular samples: at LOD 0.0 → 6 (hexagonal), at 1.0 → 32
        let angular_samples = (6.0 + 26.0 * lod).round() as usize;

        // Scale height samples: at LOD 0.0 → 2 (minimum), at 1.0 → 8
        let height_samples = (2.0 + 6.0 * lod).round() as usize;

        // Scale max_face_triangles: at LOD 0.0 → 100, at 1.0 → 8000
        let max_face_triangles = (100.0 + 7900.0 * lod).round() as usize;

        // Scale detail_level: at LOD 0.0 → 0.25, at 1.0 → 1.0
        let detail_level = 0.25 + 0.75 * lod;

        // Post-triangulation decimation ratio (fraction of triangles to KEEP).
        // For very low LODs, decimate aggressively (keep only ~10%).
        // For high LODs (≥ 0.75), no decimation (keep all triangles).
        // In between, interpolate smoothly.
        //
        // The mapping is:
        //   LOD 0.0  → keep 0.05 (very coarse — 5% of triangles)
        //   LOD 0.1  → keep 0.25 (Preview quality)
        //   LOD 0.3  → keep 0.60 (Low quality)
        //   LOD 0.5  → keep 0.85 (Medium quality — light decimation)
        //   LOD 0.75 → keep 1.00 (High quality — no decimation)
        //   LOD 1.0  → keep 1.00 (Ultra quality — no decimation)
        //
        // This is what makes "Preview" visibly different from "Ultra" on
        // STEP files whose faces are predominantly planar with linear edges
        // (where per-face triangulation alone gives the same N-2 triangles
        // regardless of LOD).
        let keep_ratio = if lod >= 0.75 {
            1.0 // No decimation for high LOD
        } else {
            // Linear interpolation from (lod=0.0, keep=0.05) to (lod=0.75, keep=1.0)
            // keep = 0.05 + (lod / 0.75) * 0.95
            (0.05 + (lod / 0.75) * 0.95).clamp(0.05, 1.0)
        };

        Self {
            max_edge_length: 1.0 / lod.max(0.1), // Longer edges at lower LOD
            max_deviation,
            angular_samples,
            height_samples,
            max_angular_deviation: 0.1 / lod.max(0.1), // More angular deviation at lower LOD
            detail_level,
            adaptive: true,
            parallel: false,
            progress_callback: None,
            max_face_triangles,
            steiner_profile: SteinerBudgetProfile::default(),
            use_cdt_steiner: false,
            use_surface_canonical_cdt: false,
            keep_ratio,
            target_triangles_per_face: None,
            adaptive_lod_enabled: false,
            bbox_surface_area: None,
            brep_time_limit_override: None,
            face_time_limit_override: None,
        }
    }

    /// Audit item 7.3 (2026-07-19): Compute a hash of the parameters for
    /// face cache keying.
    ///
    /// Two param sets with the same hash will produce the same triangulation
    /// for the same face geometry. This enables incremental triangulation:
    /// when only some faces change, unchanged faces can be reused from cache.
    ///
    /// The hash covers: max_deviation, angular_samples, height_samples,
    /// detail_level, max_face_triangles, keep_ratio.
    pub fn params_hash(&self) -> u64 {
        use std::hash::{Hash, Hasher};
        let mut hasher = std::collections::hash_map::DefaultHasher::new();
        self.max_deviation.to_bits().hash(&mut hasher);
        self.angular_samples.hash(&mut hasher);
        self.height_samples.hash(&mut hasher);
        self.detail_level.to_bits().hash(&mut hasher);
        self.max_face_triangles.hash(&mut hasher);
        self.keep_ratio.to_bits().hash(&mut hasher);
        self.max_angular_deviation.to_bits().hash(&mut hasher);
        self.adaptive.hash(&mut hasher);
        self.adaptive_lod_enabled.hash(&mut hasher);
        self.use_cdt_steiner.hash(&mut hasher);
        self.use_surface_canonical_cdt.hash(&mut hasher);
        hasher.finish()
    }

    /// Total triangle budget at a given LOD level.
    ///
    /// At LOD 1.0 the total budget is 100 000 triangles for the entire BREP.
    /// This scales linearly with LOD: LOD 0.5 → 50 000, LOD 0.3 → 30 000.
    ///
    /// This constant was chosen so that a typical CAD assembly (drill_top.stp,
    /// ~2971 faces) produces ~33 triangles per face at LOD 1.0 — enough
    /// for good visual quality on curved surfaces while keeping the total
    /// count under 100K for GPU efficiency.
    pub const TOTAL_TRIANGLE_BUDGET: usize = 100_000;

    /// Compute the per-face triangle budget for adaptive LOD.
    ///
    /// The formula is:
    /// ```ignore
    /// target_per_face = (lod × TOTAL_TRIANGLE_BUDGET) / face_count
    /// ```
    ///
    /// This is clamped to at least 4 triangles (minimum for a visible face)
    /// and at most `max_face_triangles` (the hard ceiling from the LOD preset).
    ///
    /// When `adaptive_lod_enabled` is false, returns `None`.
    pub fn compute_target_triangles_per_face(&self, face_count: usize) -> Option<usize> {
        if !self.adaptive_lod_enabled || face_count == 0 {
            return None;
        }
        let total_budget = (self.detail_level * Self::TOTAL_TRIANGLE_BUDGET as f64).round() as usize;
        let per_face = (total_budget / face_count).max(4);
        // Don't exceed the hard ceiling from for_lod()
        let capped = per_face.min(self.max_face_triangles);
        Some(capped)
    }

    /// Enable adaptive LOD, computing the per-face budget from face count.
    ///
    /// This replaces the old approach of triangulating every face at full
    /// quality and then decimating the combined mesh. Instead, each face
    /// gets a fair share of the total triangle budget, proportional to
    /// `detail_level` (which scales with LOD).
    ///
    /// After calling this:
    /// - `adaptive_lod_enabled` = `true`
    /// - `target_triangles_per_face` = `Some(budget)`
    /// - `max_face_triangles` is capped to `target_triangles_per_face`
    /// - `keep_ratio` is set to 1.0 (no decimation — each face already
    ///   respects its budget)
    pub fn with_adaptive_lod(&mut self, face_count: usize) {
        if face_count == 0 {
            return;
        }
        self.adaptive_lod_enabled = true;
        let total_budget = (self.detail_level * Self::TOTAL_TRIANGLE_BUDGET as f64).round() as usize;
        let per_face = (total_budget / face_count).max(4);
        // Don't exceed the hard ceiling from for_lod()
        let budget = per_face.min(self.max_face_triangles);
        self.target_triangles_per_face = Some(budget);
        self.max_face_triangles = budget;
        // No decimation needed — each face already respects its budget
        self.keep_ratio = 1.0;
        log::info!(
            "Adaptive LOD: {} faces × {} tris/face = {} total budget (LOD {:.2})",
            face_count, budget, face_count * budget, self.detail_level
        );
    }

    /// Create parameters optimized for preview (LOD ≈ 0.15).
    ///
    /// Very coarse mesh suitable for:
    /// - Thumbnail generation
    /// - Distant objects in a scene
    /// - First-pass progressive loading
    pub fn preview() -> Self {
        Self::for_lod(0.15)
    }

    /// Create parameters for interactive editing (LOD ≈ 0.5).
    ///
    /// Balanced quality/performance suitable for:
    /// - Real-time rotation/pan/zoom
    /// - Model inspection at medium distance
    pub fn interactive() -> Self {
        Self::for_lod(0.5)
    }

    /// Create parameters for high-quality rendering (LOD = 1.0).
    ///
    /// Full quality suitable for:
    /// - Close-up inspection
    /// - Export to manufacturing formats
    /// - Final rendering / screenshots
    pub fn high_quality() -> Self {
        Self::for_lod(1.0)
    }

    /// Derive a coarser set of params from this one by the given LOD factor.
    ///
    /// Returns a new `TriangulationParams` with the same settings except
    /// `detail_level` scaled by `factor`. This is useful for generating
    /// multiple LOD levels from a base configuration.
    pub fn with_detail_level(&self, detail_level: f64) -> Self {
        let mut params = self.clone();
        params.detail_level = detail_level;
        // Also scale angular/height samples proportionally
        let scale = (detail_level / self.detail_level).max(0.25);
        params.angular_samples = (self.angular_samples as f64 * scale).round() as usize;
        params.height_samples = (self.height_samples as f64 * scale).round() as usize;
        params.max_face_triangles = (self.max_face_triangles as f64 * scale).round() as usize;
        params
    }
}

/// Number of samples per edge curve for boundary discretization.
/// Reduced from 48 to 20 for performance — each boundary point on a NURBS
/// face requires expensive project_point() or reproject_nurbs_point() calls.
/// For watertightness, the edge cache ensures shared edges produce identical
/// 3D points regardless of sample count. 20 samples provides sufficient
/// boundary resolution for accurate triangulation while being ~2.4x faster
/// than 48 samples.
const EDGE_SAMPLES: usize = 20;

/// Named Level-of-Detail presets for triangulation.
///
/// These provide a convenient, typed way to select LOD levels without
/// remembering the exact float values. Each variant maps to a specific
/// LOD factor that controls triangle density and surface accuracy.
///
/// # Usage
/// ```ignore
/// let params = TriangulationParams::for_lod(LodLevel::Preview.lod_factor());
/// // or directly:
/// let params = LodLevel::Interactive.params();
/// ```
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum LodLevel {
    /// Coarsest mesh (LOD ≈ 0.1). Suitable for thumbnails, distant objects,
    /// and initial progressive loading. Produces ~6-10 angular samples
    /// per curved face and allows 1.0 max deviation.
    Preview,
    /// Low-detail mesh (LOD ≈ 0.3). Suitable for medium-distance viewing.
    /// Better shape than Preview but still fast to compute.
    Low,
    /// Medium-detail mesh (LOD ≈ 0.5). Balanced quality/performance for
    /// interactive rotation and inspection.
    Interactive,
    /// High-detail mesh (LOD ≈ 0.75). Close inspection with good surface
    /// accuracy. Suitable for most engineering visualization.
    High,
    /// Maximum quality (LOD = 1.0). Full resolution for manufacturing
    /// export, close-up rendering, and analysis.
    Ultra,
}

impl LodLevel {
    /// Return the LOD factor as a float in [0.0, 1.0].
    pub fn lod_factor(self) -> f64 {
        match self {
            LodLevel::Preview => 0.10,
            LodLevel::Low => 0.30,
            LodLevel::Interactive => 0.50,
            LodLevel::High => 0.75,
            LodLevel::Ultra => 1.00,
        }
    }

    /// Create triangulation parameters for this LOD level.
    pub fn params(self) -> TriangulationParams {
        TriangulationParams::for_lod(self.lod_factor())
    }

    /// Get the next coarser LOD level, or `None` if already at Preview.
    pub fn coarser(self) -> Option<LodLevel> {
        match self {
            LodLevel::Preview => None,
            LodLevel::Low => Some(LodLevel::Preview),
            LodLevel::Interactive => Some(LodLevel::Low),
            LodLevel::High => Some(LodLevel::Interactive),
            LodLevel::Ultra => Some(LodLevel::High),
        }
    }

    /// Get the next finer LOD level, or `None` if already at Ultra.
    pub fn finer(self) -> Option<LodLevel> {
        match self {
            LodLevel::Preview => Some(LodLevel::Low),
            LodLevel::Low => Some(LodLevel::Interactive),
            LodLevel::Interactive => Some(LodLevel::High),
            LodLevel::High => Some(LodLevel::Ultra),
            LodLevel::Ultra => None,
        }
    }
}

/// Project a sequence of 3D points onto a NURBS surface efficiently.
///
/// Uses Newton-Raphson with UV chaining: the first point uses the expensive
/// `project_point()` (146+ evaluations), and subsequent points use
/// Newton-Raphson from the previous point's UV as starting guess (~15
/// evaluations each). This is ~10x faster than calling `project_point()`
/// on every point, and also more accurate since the initial guess is close.
fn project_points_nurbs_fast(surface: &Surface, points: &[Point3d]) -> Vec<Point2d> {
    if points.is_empty() {
        return Vec::new();
    }
    if let Surface::Nurbs(ref nurbs) = surface {
        let (u_min, u_max) = nurbs.u_range();
        let (v_min, v_max) = nurbs.v_range();
        let u_range = u_max - u_min;
        let v_range = v_max - v_min;
        // s117: coiled thin ruled ribbons need CHAIN projection —
        // see nurbs_ribbon_chain_projection (edge_cache.rs).
        let use_chain_newton = (u_range < 10.0 && v_range < 10.0)
            || crate::nurbs_ribbon_chain_projection(nurbs);

        let mut uvs = Vec::with_capacity(points.len());
        let mut prev_u = (u_min + u_max) * 0.5;
        let mut prev_v = (v_min + v_max) * 0.5;

        for (i, p) in points.iter().enumerate() {
            let (u, v) = if use_chain_newton && i > 0 {
                crate::parametric_domain::reproject_nurbs_point(nurbs, p, prev_u, prev_v)
            } else {
                surface.project_point(p)
            };

            let proj_p = surface.point_at(u, v);
            let err = p.distance_to(&proj_p);

            if err > 1e-4 {
                let grid_size = crate::edge_cache::adaptive_grid_size(u_range, v_range);
                let (ub, vb) = crate::edge_cache::brute_force_project_point(nurbs, p, grid_size);
                let bf_p = surface.point_at(ub, vb);
                let bf_err = p.distance_to(&bf_p);

                if bf_err < err {
                    uvs.push(Point2d::new(ub, vb));
                    prev_u = ub;
                    prev_v = vb;
                } else {
                    uvs.push(Point2d::new(u, v));
                    prev_u = u;
                    prev_v = v;
                }
            } else {
                uvs.push(Point2d::new(u, v));
                prev_u = u;
                prev_v = v;
            }
        }
        uvs
    } else {
        points.iter().map(|p| {
            let (u, v) = surface.project_point(p);
            Point2d::new(u, v)
        }).collect()
    }
}

// ============================================================
// Top-level entry points
// ============================================================

/// Triangulate a solid into a triangle mesh using topology-first approach.
///
/// The unified edge cache guarantees bit-identical 3D points on shared edges,
/// making the mesh watertight **by construction** — no post-hoc vertex merging
/// or edge stitching is needed.
///
/// Post-processing steps (topology-first):
/// 1. Filter degenerate (zero-area) triangles and NaN/Inf vertices
/// 2. Validate watertightness and attempt automatic repair if needed
/// 3. Smooth normals across shared edges with adaptive crease angle
///
/// When `params.parallel` is `true`, faces are triangulated in parallel using
/// rayon and per-face meshes are merged with pre-computed vertex offsets.
pub fn triangulate_solid(solid: &Solid, params: &TriangulationParams) -> TriangleMesh {
    triangulate_solid_with_report(solid, params).mesh
}

/// Result of triangulating a solid — includes a diagnostic report so callers
/// (UI, tests, exporters) can detect non-watertight results without parsing
/// log output.
pub struct TriangulationReport {
    /// `true` if the resulting mesh has 0 boundary edges and 0 non-manifold
    /// edges (i.e., it's watertight).
    pub is_watertight: bool,
    /// Number of boundary edges in the resulting mesh. Should be 0 for a
    /// correctly-triangulated closed solid.
    pub boundary_edge_count: usize,
    /// Total number of edges in the mesh (used to compute boundary %).
    pub edge_count: usize,
    /// Boundary edges as a percentage of total edges: 0% = perfect.
    pub boundary_pct: f64,
    /// Number of non-manifold edges (edges shared by >2 triangles).
    pub non_manifold_edge_count: usize,
    /// Number of degenerate triangles removed during post-processing.
    pub degenerate_triangle_count: usize,
    /// Vertex / Edge / Face counts of the resulting mesh.
    pub vertex_count: usize,
    pub triangle_count: usize,
    /// Euler characteristic of the resulting mesh (V - E + F).
    /// For a closed genus-0 solid, this should be 2.
    pub euler_characteristic: i64,
    /// Merge tolerance used by the vertex dedup step.
    pub merge_tolerance: f64,
}

impl TriangulationReport {
    /// `true` if the triangulation quality is acceptable (≤1% boundary edges).
    pub fn is_acceptable(&self) -> bool {
        self.boundary_pct <= 1.0
    }

    /// Human-readable one-line summary.
    pub fn summary(&self) -> String {
        format!(
            "watertight={}, boundary={}/{} ({:.2}%), non_manifold={}, degenerate={}, V={}, E={}, F={}, χ={}, tol={:.2e}",
            self.is_watertight,
            self.boundary_edge_count, self.edge_count, self.boundary_pct,
            self.non_manifold_edge_count,
            self.degenerate_triangle_count,
            self.vertex_count, self.edge_count, self.triangle_count,
            self.euler_characteristic,
            self.merge_tolerance,
        )
    }
}

/// Triangulate a solid and return both the mesh and a diagnostic report.
/// UI callers should use this to surface warnings to the user when the
/// triangulation is leaky (boundary_pct > 1%).
pub fn triangulate_solid_with_report(
    solid: &Solid,
    params: &TriangulationParams,
) -> TriangulationResult {
    // Compute adaptive tolerance from the solid's bounding box
    let bbox = solid_bounding_box(solid);
    let mut cache = EdgeDiscretizationCache::with_adaptive_tolerance(
        &bbox.0, &bbox.1, 64,
    );
    // Override the chord tolerance with the LOD-driven max_deviation so that
    // curved edges (arcs on cylinder caps, fillets, etc.) get coarser or finer
    // subdivision depending on the user's Quality selection. Without this
    // override, the chord tolerance is derived from the bounding box and gives
    // a fixed, very fine subdivision regardless of LOD — making the Quality
    // selector appear to have no effect on cylinder caps (which look perfectly
    // circular at all LODs because their boundary arcs are always sampled
    // with ~50+ points).
    cache.set_chord_tolerance_override(Some(params.max_deviation));
    let mesh = triangulate_solid_with_cache(solid, params, &mut cache);

    // Build the diagnostic report.
    let report_w = crate::watertight::validate_watertight(&mesh, false);
    let merge_tolerance = cache.adaptive_tolerance().merge_tolerance();
    let report = TriangulationReport {
        is_watertight: report_w.is_watertight(),
        boundary_edge_count: report_w.boundary_edge_count,
        edge_count: report_w.edge_count,
        boundary_pct: if report_w.edge_count > 0 {
            report_w.boundary_edge_count as f64 / report_w.edge_count as f64 * 100.0
        } else {
            0.0
        },
        non_manifold_edge_count: report_w.non_manifold_edge_count,
        degenerate_triangle_count: report_w.degenerate_triangle_count,
        vertex_count: report_w.vertex_count,
        triangle_count: report_w.triangle_count,
        euler_characteristic: report_w.euler_characteristic,
        merge_tolerance,
    };
    TriangulationResult { mesh, report }
}

/// Returned by `triangulate_solid_with_report`.
pub struct TriangulationResult {
    /// The resulting triangle mesh.
    pub mesh: TriangleMesh,
    /// Diagnostic report (watertightness, boundary edges, etc.).
    pub report: TriangulationReport,
}

/// Triangulate a solid using a shared edge discretization cache.
///
/// The cache ensures that shared edges between adjacent faces produce
/// identical 3D point sequences, which is critical for watertight meshes.
pub fn triangulate_solid_with_cache(solid: &Solid, params: &TriangulationParams, cache: &mut EdgeDiscretizationCache) -> TriangleMesh {
    if params.parallel {
        // For parallel: pre-populate the cache fully, then share as immutable
        cache.pre_populate_for_solid_full(solid, EDGE_SAMPLES);
        triangulate_solid_parallel(solid, params, cache)
    } else {
        triangulate_solid_sequential(solid, params, cache)
    }
}

/// Triangulate a solid in parallel using a pre-populated, Arc-wrapped edge cache.
///
/// This is the recommended API for callers that need fine-grained control over
/// the cache lifecycle (e.g., caching across multiple solids, WASM workers).
/// The cache must be fully pre-populated (all edges + UV coordinates) before
/// calling this function — use `EdgeDiscretizationCache::pre_populate_for_solid_full()`.
///
/// # Thread safety
///
/// The `Arc<EdgeDiscretizationCache>` is shared immutably across rayon worker
/// threads. Since the cache is fully pre-populated before triangulation starts,
/// no synchronization is needed — each worker reads its own face's boundary data.
///
/// # Performance
///
/// Uses a two-level tree-reduce merge strategy:
/// 1. Faces are triangulated in parallel via `rayon::par_iter()`
/// 2. Per-face meshes are merged in parallel pairs (tree-reduce), reducing
///    the merge from O(n) sequential to O(log n) parallel depth
/// 3. Final dedup and validation runs on the single merged result
///
/// For models with 100+ faces, this provides ~2-4x speedup over sequential
/// triangulation on 8-core machines, with the merge step being ~2x faster
/// than the previous sequential merge.
pub fn triangulate_solid_parallel_arc(
    solid: &Solid,
    params: &TriangulationParams,
    cache: Arc<EdgeDiscretizationCache>,
) -> TriangleMesh {
    let start = Instant::now();

    // Collect faces into a Vec for parallel iteration
    let faces: Vec<&Face> = solid.faces();
    let total_faces = faces.len();

    if total_faces == 0 {
        return TriangleMesh::new();
    }

    // Step 1: Parallel face triangulation
    let completed_count = AtomicUsize::new(0);
    let progress_cb = params.progress_callback.clone();

    use rayon::prelude::*;

    let face_meshes: Vec<TriangleMesh> = faces
        .par_iter()
        .map(|face| {
            // C5 Stage 7.2: store-first per-face resolution — stage the face
            // with instance-faithful edges resolved through the solid's
            // `EdgeStore` before running the immutable-cache triangulator, so
            // the parallel pipeline (like the sequential one) no longer reads
            // the per-face `edges` mirrors and works on compacted
            // (mirror-free) solids. `face.id` is preserved, so cache keys
            // `(edge_id, face_id)` match the legacy path exactly.
            let staged = stage_solid_face(solid, face);
            let mesh = triangulate_face_impl(&staged, params, &cache);

            // Progress reporting (lock-free)
            if progress_cb.is_some() {
                let completed = completed_count.fetch_add(1, Ordering::Relaxed) + 1;
                if let Some(ref cb) = progress_cb {
                    cb(completed, total_faces);
                }
            }

            mesh
        })
        .collect();

    let triangulate_time = start.elapsed();

    // Step 2: Parallel tree-reduce merge with tolerance-based dedup
    let adaptive_tol = cache.adaptive_tolerance().merge_tolerance();
    let merged = merge_meshes_tree_reduce(&face_meshes, adaptive_tol);
    let merge_time = start.elapsed();

    // Step 3: Post-processing (topology-first — no mandatory merge/stitch)
    let mut mesh = merged;
    filter_degenerate_triangles(&mut mesh, 1e-10);

    // Step 4: Validation
    let report = crate::watertight::validate_watertight(&mesh, false);
    if !report.is_watertight() {
        let adaptive_tol = cache.adaptive_tolerance().merge_tolerance();
        let boundary_pct = if report.edge_count > 0 {
            report.boundary_edge_count as f64 / report.edge_count as f64 * 100.0
        } else {
            0.0
        };
        log::error!(
            "BUG: Solid triangulation not watertight (parallel-arc): {} boundary edges ({:.2}%), {} non-manifold, {} degenerate (V={}, E={}, F={}, χ={}, tol={:.2e})",
            report.boundary_edge_count,
            boundary_pct,
            report.non_manifold_edge_count,
            report.degenerate_triangle_count,
            report.vertex_count,
            report.edge_count,
            report.triangle_count,
            report.euler_characteristic,
            adaptive_tol,
        );
    } else {
        log::info!("Solid is watertight ✓ (parallel-arc, {} interior edges, {} triangles, χ={})",
            report.interior_edge_count, report.triangle_count, report.euler_characteristic);
    }

    // Step 5: Smooth normals with adaptive crease angle
    crate::watertight::smooth_normals_adaptive(&mut mesh, solid);

    debug_assert_mesh_consistency(&mesh);

    let total_time = start.elapsed();
    log::info!(
        "Parallel-arc triangulation timing: triangulate={:.1}ms, merge={:.1}ms, total={:.1}ms ({} faces)",
        triangulate_time.as_secs_f64() * 1000.0,
        (merge_time - triangulate_time).as_secs_f64() * 1000.0,
        total_time.as_secs_f64() * 1000.0,
        total_faces,
    );

    mesh
}

/// Sequential (single-threaded) solid triangulation with edge cache.
///
/// Uses topology-first approach: the edge cache guarantees bit-identical
/// 3D points on shared edges, so the mesh is watertight by construction.
fn triangulate_solid_sequential(solid: &Solid, params: &TriangulationParams, cache: &mut EdgeDiscretizationCache) -> TriangleMesh {
    // Phase 1: Pre-populate edge cache with deterministic rounding
    cache.pre_populate_for_solid(solid, EDGE_SAMPLES);

    // Phase 2: Triangulate all faces using cached boundary data.
    // Use merge_deduplicating to ensure shared-edge vertices get the same
    // vertex index in the final mesh.
    //
    // Dedup strategy: bit-exact + tolerance fallback.
    // The edge cache with deterministic rounding (48-bit mantissa) produces
    // bit-identical 3D coordinates for shared STEP EDGE_CURVEs. However,
    // some edges in STEP files don't share the same EDGE_CURVE entity
    // (different STEP IDs for the same geometric boundary). In those cases,
    // the edge cache produces near-identical but not bit-identical vertices.
    //
    // The tolerance fallback catches these near-misses: vertices within
    // the adaptive merge tolerance (model_scale × 1e-6) are merged. This is
    // essential for watertightness — without it, 11-21% boundary edges remain
    // unmerged even though the edge cache is working correctly for shared edges.
    //
    // The tolerance is very small (1 PPM of model scale), so it will never
    // merge genuinely distinct features.
    let adaptive_tol = cache.adaptive_tolerance().merge_tolerance();
    let mut mesh = TriangleMesh::new();
    let mut dedup_map = crate::mesh::VertexDedupMap::with_tolerance(adaptive_tol);
    let mut total_face_vertices = 0usize;
    for (face_idx, face) in solid.faces().iter().enumerate() {
        // C5 Stage 7.2: store-first per-face resolution — the face is staged
        // with instance-faithful edges resolved through the solid's
        // `EdgeStore` (see `triangulate_solid_face_with_cache`), so the
        // sequential pipeline no longer reads the per-face `edges` mirrors
        // and works on compacted (mirror-free) solids. Bit-identical to the
        // legacy mirror path on indexed solids — proven by
        // `test_solid_pipeline_store_resolved_bit_identical`.
        let mut face_mesh = triangulate_solid_face_with_cache(solid, face, params, cache);
        // Set triangle_face_ids using SEQUENTIAL INDICES (0, 1, 2, ...)
        // NOT face.id.to_u64(). This ensures consistency between
        // triangulation, face info, tree panel, and model picking.
        let face_tri_count = face_mesh.triangles.len();
        face_mesh.triangle_face_ids = Some(vec![face_idx as u64; face_tri_count]);
        total_face_vertices += face_mesh.vertices.len();
        mesh.merge_deduplicating(&face_mesh, &mut dedup_map);
    }
    let deduped_vertices = total_face_vertices - mesh.vertices.len();
    if deduped_vertices > 0 {
        let (exact_hits, tolerance_hits, misses) = dedup_map.stats();
        let total_lookups = exact_hits + tolerance_hits + misses;
        let exact_pct = if total_lookups > 0 { exact_hits as f64 / total_lookups as f64 * 100.0 } else { 0.0 };
        let tol_pct = if total_lookups > 0 { tolerance_hits as f64 / total_lookups as f64 * 100.0 } else { 0.0 };
        log::info!(
            "Vertex dedup: {} face vertices → {} unique ({} shared: {:.1}% bit-exact, {:.1}% tolerance, tol={:.2e})",
            total_face_vertices, mesh.vertices.len(), deduped_vertices,
            exact_pct, tol_pct, adaptive_tol,
        );
    }

    // Phase 3: Post-processing (topology-first — no merge/stitch needed)
    // Filter degenerate triangles (zero area or NaN/Inf)
    filter_degenerate_triangles(&mut mesh, 1e-10);

    // Phase 4: Validation — log but do NOT apply repair_mesh.
    // If the mesh is not watertight, that indicates a BUG in the edge cache
    // or the face triangulation. repair_mesh/stitch_boundary_edges mask the
    // real problem by moving vertices by up to 100× base_tol, which
    // degrades mesh quality and breaks normals. Instead, we log the
    // boundary edge count as an error so the root cause can be fixed.
    let report = crate::watertight::validate_watertight(&mesh, false);
    if !report.is_watertight() {
        let adaptive_tol = cache.adaptive_tolerance().merge_tolerance();
        let boundary_pct = if report.edge_count > 0 {
            report.boundary_edge_count as f64 / report.edge_count as f64 * 100.0
        } else {
            0.0
        };
        log::error!(
            "BUG: Solid triangulation not watertight: {} boundary edges ({:.2}%), {} non-manifold, {} degenerate (V={}, E={}, F={}, χ={}, tol={:.2e})",
            report.boundary_edge_count,
            boundary_pct,
            report.non_manifold_edge_count,
            report.degenerate_triangle_count,
            report.vertex_count,
            report.edge_count,
            report.triangle_count,
            report.euler_characteristic,
            adaptive_tol,
        );
        if boundary_pct > 1.0 {
            log::error!("More than 1% boundary edges — edge cache is NOT working correctly for this solid!");
        }
        // Run edge consistency validation to diagnose the root cause
        let consistency = crate::watertight::validate_edge_consistency(&mesh, adaptive_tol);
        log::error!(
            "Edge consistency: {}/{} shared edges consistent, {} inconsistent ({:.2}%), max_dist={:.2e}",
            consistency.consistent_edges,
            consistency.shared_edges_checked,
            consistency.inconsistent_edges,
            consistency.inconsistency_rate(),
            consistency.max_vertex_distance,
        );
        for inc in &consistency.worst_inconsistencies {
            log::error!(
                "  Inconsistent edge: vertices ({}, {}), distance={:.2e}, faces={:?}",
                inc.vertex_indices.0, inc.vertex_indices.1, inc.distance, inc.face_ids,
            );
        }
        // Log edge cache statistics for debugging
        let stats = cache.stats();
        log::info!("Edge cache stats: {} entries, {} hits, {} misses, {} shared edges, hit_rate={:.1}%",
            stats.total_edges, stats.cache_hits, stats.cache_misses, stats.shared_edges,
            if stats.cache_hits + stats.cache_misses > 0 {
                stats.cache_hits as f64 / (stats.cache_hits + stats.cache_misses) as f64 * 100.0
            } else { 0.0 },
        );

        // Phase 4.5: Apply weld_boundary_edge_vertices to fix cross-face
        // vertex mismatches. This handles cases where two faces share an edge
        // geometrically but produce slightly different vertex positions due
        // to different discretization paths (e.g., cone lateral face tube
        // grid vs plane face earcutr triangulation of the same circle).
        //
        // We use a tolerance based on the model scale (0.01% of the largest
        // bounding box dimension) to catch near-misses without merging
        // genuinely distinct features.
        if boundary_pct > 1.0 {
            // Compute model scale from bounding box
            let (bb_min, bb_max) = mesh.bounding_box();
            let model_scale = ((bb_max.x - bb_min.x).max(bb_max.y - bb_min.y).max(bb_max.z - bb_min.z)).max(1e-6);
            // Use 1% of model scale for weld tolerance — this is aggressive
            // enough to catch cross-face vertex mismatches (e.g., cone lateral
            // face vs plane cap face using slightly different angular sampling
            // for the same circle) while being small enough to not merge
            // genuinely distinct features (which are typically >5% of model
            // scale apart).
            let weld_tol = model_scale * 1e-2; // 1% of model scale
            log::info!(
                "Applying weld_boundary_edge_vertices (model_scale={:.4}, tol={:.2e}) to fix cross-face vertex mismatches",
                model_scale, weld_tol
            );
            crate::watertight::weld_boundary_edge_vertices(&mut mesh, weld_tol);
            // Re-validate after weld
            let report2 = crate::watertight::validate_watertight(&mesh, false);
            let boundary_pct2 = if report2.edge_count > 0 {
                report2.boundary_edge_count as f64 / report2.edge_count as f64 * 100.0
            } else {
                0.0
            };
            if boundary_pct2 < boundary_pct {
                log::info!(
                    "After weld: {} boundary edges ({:.2}%) — was {} ({:.2}%)",
                    report2.boundary_edge_count, boundary_pct2,
                    report.boundary_edge_count, boundary_pct
                );
            }
            // If conservative weld didn't fix enough, try aggressive weld
            // as a last resort. This merges ANY two boundary vertices within
            // the weld tolerance, even if they share a face ID. This is
            // necessary when cross-face vertex mismatches are larger than
            // the conservative weld tolerance (e.g., cone lateral face
            // has fewer bottom ring points than the Plane cap face due
            // to dedup in split_boundary_into_rings_with_u).
            //
            // D2 status (2026-09-01, data-driven): NOT removed. Measured on
            // the industrial regression set the aggressive weld still closes
            // real gaps (transmission: 453+250 merged pairs, Vulcan #0: 439)
            // — removing it would regress boundary% on NURBS CDT mismatch
            // regions that are separate, deeper issues. It is instrumented
            // (WELD PASS logs) and hard-errors under `--features strict`
            // so the masking layer stays visible until the NURBS CDT
            // mismatches are fixed at the root.
            if boundary_pct2 > 1.0 {
                if cfg!(feature = "strict") {
                    panic!(
                        "strict mode: weld_boundary_edge_vertices_aggressive invoked \
                         (boundary {:.2}% > 1.0% after conservative weld) — a masking \
                         layer is still needed for this solid",
                        boundary_pct2
                    );
                }
                let aggressive_tol = model_scale * 2e-2; // 2% of model scale
                log::info!(
                    "Applying weld_boundary_edge_vertices_aggressive (tol={:.2e}) as fallback",
                    aggressive_tol
                );
                crate::watertight::weld_boundary_edge_vertices_aggressive(&mut mesh, aggressive_tol);
            }
        }
    } else {
        log::info!("Solid is watertight ✓ ({} interior edges, {} triangles, χ={})",
            report.interior_edge_count, report.triangle_count, report.euler_characteristic);
    }

    // Phase 5: Smooth normals with adaptive crease angle per surface type
    crate::watertight::smooth_normals_adaptive(&mut mesh, solid);

    // Chord error refinement is handled internally by
    // refine_mesh_chord_error_uv() in triangulate_surface_consistent(),
    // so no post-hoc refinement is needed here.

    debug_assert_mesh_consistency(&mesh);
    mesh
}

// ============================================================
// Parallel triangulation (3.5)
// ============================================================

// Note: The old EdgeSampleCache and related functions (collect_face_boundary_points_cached,
// collect_face_hole_points_cached, triangulate_face_cached) have been removed.
// They were superseded by EdgeDiscretizationCache (in edge_cache.rs), which stores
// both 3D points AND per-face UV coordinates. The main pipeline uses
// EdgeDiscretizationCache with pre_populate_for_solid_full().

/// Parallel solid triangulation using rayon (topology-first approach).
///
/// # Algorithm
/// 1. **Pre-compute** edge discretizations into a read-only `EdgeDiscretizationCache`
///    with deterministic rounding (done before calling this function).
/// 2. **Parallel triangulate** each face independently using `rayon::par_iter()`.
/// 3. **Merge** per-face meshes with pre-computed vertex offsets (avoids
///    sequential `merge` calls).
/// 4. **Post-process**: filter degenerate triangles, validate watertightness,
///    adaptive repair if needed, smooth normals with adaptive crease angle.
///
/// # Thread safety
/// - The `EdgeDiscretizationCache` is shared immutably across threads (no locking needed).
/// - Each face produces its own `TriangleMesh` — no shared mutable state.
/// - The progress callback uses `AtomicUsize` for lock-free counting.
fn triangulate_solid_parallel(solid: &Solid, params: &TriangulationParams, cache: &EdgeDiscretizationCache) -> TriangleMesh {
    // Wrap in Arc and delegate to the Arc-based implementation
    let arc_cache = Arc::new(cache.clone());
    triangulate_solid_parallel_arc(solid, params, arc_cache)
}

/// Merge multiple per-face meshes using a two-level tree-reduce strategy.
///
/// Instead of merging N meshes sequentially (O(n) depth), we merge in pairs
/// using rayon's parallel reduce: at each level, adjacent mesh pairs are merged
/// in parallel, reducing the total depth from O(n) to O(log n). This is
/// significantly faster for models with 50+ faces.
///
/// The tree-reduce approach also improves cache locality: each merge step
/// operates on smaller meshes, keeping the dedup map in L1/L2 cache rather
/// than thrashing L3 for a single massive dedup map.
///
/// # Algorithm
/// 1. Split meshes into chunks (one per rayon worker)
/// 2. Each worker sequentially merges its chunk with a local dedup map
/// 3. The partially-merged results are then merged sequentially (small N)
///
/// # Why not full parallel reduce?
///
/// True parallel reduce would merge pairs at each level, but the merge
/// operation is not commutative in the presence of dedup (vertex indices
/// depend on insertion order). Instead, we use a chunked approach that
/// preserves deterministic ordering while parallelizing the bulk of the work.
fn merge_meshes_tree_reduce(meshes: &[TriangleMesh], tolerance: f64) -> TriangleMesh {
    use rayon::prelude::*;

    if meshes.is_empty() {
        return TriangleMesh::new();
    }
    if meshes.len() == 1 {
        return meshes[0].clone();
    }

    // For small mesh counts, sequential merge is faster (avoids rayon overhead)
    if meshes.len() < 8 {
        return merge_meshes_sequential(meshes, tolerance);
    }

    // Chunked parallel merge: split into rayon-sized chunks, merge each
    // chunk sequentially with its own dedup map, then merge the results.
    let n_chunks = rayon::current_num_threads().max(1).min(meshes.len());
    let chunk_size = (meshes.len() + n_chunks - 1) / n_chunks;

    let chunks: Vec<TriangleMesh> = meshes
        .par_chunks(chunk_size)
        .map(|chunk| merge_meshes_sequential(chunk, tolerance))
        .collect();

    // Final merge of chunk results (small N, sequential is fine)
    let merged = merge_meshes_sequential(&chunks, tolerance);

    let total_face_vertices: usize = meshes.iter().map(|m| m.vertices.len()).sum();
    let deduped_vertices = total_face_vertices - merged.vertices.len();
    if deduped_vertices > 0 {
        log::info!(
            "Parallel tree-reduce dedup: {} face vertices → {} unique ({} shared, {} chunks, tol={:.2e})",
            total_face_vertices, merged.vertices.len(), deduped_vertices, chunks.len(), tolerance,
        );
    }
    merged
}

/// Sequential merge of meshes with tolerance-based dedup (worker function).
///
/// This is the inner loop of `merge_meshes_tree_reduce` — each rayon worker
/// calls this on its assigned chunk. Uses bit-exact + tolerance dedup to catch
/// both shared STEP EDGE_CURVE vertices and near-identical vertices from
/// different STEP entities on the same geometric boundary.
fn merge_meshes_sequential(meshes: &[TriangleMesh], tolerance: f64) -> TriangleMesh {
    if meshes.is_empty() {
        return TriangleMesh::new();
    }

    let mut merged = TriangleMesh::new();
    let mut dedup_map = crate::mesh::VertexDedupMap::with_tolerance(tolerance);
    for mesh in meshes {
        merged.merge_deduplicating(mesh, &mut dedup_map);
    }
    merged
}

/// Compute the bounding box of a Solid from its face surfaces and edge vertices.
fn solid_bounding_box(solid: &Solid) -> (Point3d, Point3d) {
    let mut min = Point3d::new(f64::MAX, f64::MAX, f64::MAX);
    let mut max = Point3d::new(f64::MIN, f64::MIN, f64::MIN);
    let mut has_points = false;

    for face in solid.faces() {
        // C5 Stage 5: store-resolved edge list — works with cleared mirrors.
        for edge in solid.face_edges(face) {
            if edge.degenerate { continue; }
            if let Some(p) = edge.start_point() {
                min.x = min.x.min(p.x); min.y = min.y.min(p.y); min.z = min.z.min(p.z);
                max.x = max.x.max(p.x); max.y = max.y.max(p.y); max.z = max.z.max(p.z);
                has_points = true;
            }
            if let Some(p) = edge.end_point() {
                min.x = min.x.min(p.x); min.y = min.y.min(p.y); min.z = min.z.min(p.z);
                max.x = max.x.max(p.x); max.y = max.y.max(p.y); max.z = max.z.max(p.z);
                has_points = true;
            }
        }
    }

    if !has_points {
        return (Point3d::ORIGIN, Point3d::new(1.0, 1.0, 1.0));
    }
    (min, max)
}

/// Triangulate a compound into a triangle mesh.
pub fn triangulate_compound(compound: &Compound, params: &TriangulationParams) -> TriangleMesh {
    let mut mesh = TriangleMesh::new();
    for solid in &compound.solids {
        mesh.merge(&triangulate_solid(solid, params));
    }
    for sub in &compound.compounds {
        mesh.merge(&triangulate_compound(sub, params));
    }
    mesh
}

/// Triangulate a single face.
///
/// This is the backward-compatible public API that creates a local cache.
/// For better watertightness when triangulating multiple faces of a solid,
/// use `triangulate_face_with_cache` with a shared cache instead.
pub fn triangulate_face(face: &Face, params: &TriangulationParams) -> TriangleMesh {
    let mut cache = EdgeDiscretizationCache::new();
    triangulate_face_with_cache(face, params, &mut cache)
}

/// Triangulate a single face using a shared edge discretization cache.
///
/// The cache ensures that shared edges between adjacent faces produce
/// identical 3D point sequences, which is critical for watertight meshes.
/// This function pre-populates the cache for the face's edges, then
/// delegates to `triangulate_face_impl` which uses the immutable cache.
///
/// C5 7.6b: a standalone `Face` carries NO edge payload (the mirror field
/// is gone) — this legacy entry triangulates the FULL surface (wire-less),
/// matching the historical behavior for faces without mirrors. Boundary-
/// constrained triangulation goes through the explicit-edge entries
/// ([`triangulate_face_with_edges`]) or the solid entries
/// ([`triangulate_solid_face_with_cache`]).
pub fn triangulate_face_with_cache(face: &Face, params: &TriangulationParams, cache: &mut EdgeDiscretizationCache) -> TriangleMesh {
    let staged = StagedFace::from_parts(face.clone(), Vec::new());
    triangulate_staged_with_cache(&staged, params, cache)
}

/// Triangulate a single face with EXPLICITLY supplied edge geometry
/// (C5 Stage 5.2 — standalone API decoupled from `Face.edges`).
///
/// `face` contributes the surface, wires and orientation; `edges` carries
/// the boundary edge geometry — the ids referenced by the face's coedges
/// and the instance `param_range` orientation. Callers resolve the
/// instance shells from the owning solid's `EdgeStore`
/// (`Solid::resolve_face_edges` / `Solid::instance_edges`), or supply the
/// construction lists directly (STEP converter paths).
///
/// Semantically equivalent to [`triangulate_face`] when handed the face's
/// own mirrors: the provided edges are staged into a face view which the
/// existing pipeline consumes unchanged.
pub fn triangulate_face_with_edges(
    face: &Face,
    edges: &[&Edge],
    params: &TriangulationParams,
) -> TriangleMesh {
    let mut cache = EdgeDiscretizationCache::new();
    triangulate_face_with_edges_and_cache(face, edges, params, &mut cache)
}

/// Cache-sharing variant of [`triangulate_face_with_edges`].
///
/// Use this when triangulating several faces: one shared
/// `EdgeDiscretizationCache` makes shared edges discretize identically,
/// which is what keeps the resulting meshes watertight across faces.
pub fn triangulate_face_with_edges_and_cache(
    face: &Face,
    edges: &[&Edge],
    params: &TriangulationParams,
    cache: &mut EdgeDiscretizationCache,
) -> TriangleMesh {
    let view = stage_face_view(face, edges);
    triangulate_staged_with_cache(&view, params, cache)
}

/// Build a staging view of `face` on the supplied edge geometry (C5 7.6b).
///
/// The view carries the face's surface/wires/orientation plus the supplied
/// edge list as the vehicle's payload. The caller's original face is not
/// modified.
///
/// **Replacement contract** (the only contract post-7.6b): the slice
/// defines the view's edge set and id space outright — the edges must
/// carry the ids the face's coedges reference (instance ids for
/// store-resolved instance lists, canonical ids for canonical lists;
/// `edge_ids` is derived from the slice).
pub fn stage_face_view(face: &Face, edges: &[&Edge]) -> StagedFace {
    let staged_edges: Vec<Edge> = edges.iter().map(|e| (*e).clone()).collect();
    let mut inner = face.clone();
    inner.edge_ids = staged_edges.iter().map(|e| e.id).collect();
    StagedFace::from_parts(inner, staged_edges)
}

/// Stage a mirror-free instance view: like [`stage_face_view`] but
/// built field-by-field from `face` (surface, wires, orientation,
/// tolerance, id) plus OWNED instance edges — the source face's `edges` /
/// `edge_ids` fields are never read, so faces with cleared mirrors
/// (the Stage 5 end-state) stage identically. `face.id` is preserved, so
/// edge-discretization cache keys `(edge_id, face_id)` match the legacy
/// path exactly.
fn stage_instance_view(face: &Face, edges: &[Edge]) -> StagedFace {
    let mut inner = face.clone();
    inner.edge_ids = edges.iter().map(|e| e.id).collect();
    StagedFace::from_parts(inner, edges.to_vec())
}

// ============================================================
// C5 Stage 7.6 — explicit-edge pipeline vehicle
// ============================================================

/// The pipeline vehicle for face triangulation (C5 Stage 7.6 → 7.6b).
///
/// Carries the face's topology (surface, wires, orientation — via
/// `Deref<Target = Face>`) TOGETHER with an explicit, owned list of
/// instance-faithful boundary edges. Edge access (`edges`, `edge_by_id`,
/// `edge_by_id_mut`) resolves on the VEHICLE and shadows any deref'd
/// lookup: a `Face` alone carries NO edge geometry (the mirror field is
/// physically removed), the vehicle is the pipeline's only edge source.
///
/// Construction: [`StagedFace::from_parts`] (store-resolved / explicit
/// edges) — every entry point stages through it.
#[derive(Clone, Debug)]
pub struct StagedFace {
    /// Face topology — surface, wires, orientation, id, tolerance.
    /// Its `edges` mirror is intentionally empty (see type docs).
    pub face: Face,
    /// Instance-faithful boundary edges, id-keyed to the wire coedges.
    pub edges: Vec<Edge>,
}

impl std::ops::Deref for StagedFace {
    type Target = Face;
    fn deref(&self) -> &Face {
        &self.face
    }
}

impl std::ops::DerefMut for StagedFace {
    fn deref_mut(&mut self) -> &mut Face {
        &mut self.face
    }
}

impl StagedFace {
    /// Assemble from parts: topology-carrying face + explicit edges.
    ///
    /// Callers are responsible for keeping `edges` id-keyed to the face's
    /// wire coedges (the vehicle does not re-key).
    pub fn from_parts(face: Face, edges: Vec<Edge>) -> Self {
        Self { face, edges }
    }

    /// Look up one staged edge instance by id (wire coedge resolution).
    pub fn edge_by_id(&self, id: TopoId) -> Option<&Edge> {
        self.edges.iter().find(|e| e.id == id)
    }

    /// Mutable staged-edge lookup — see [`StagedFace::edge_by_id`].
    pub fn edge_by_id_mut(&mut self, id: TopoId) -> Option<&mut Edge> {
        self.edges.iter_mut().find(|e| e.id == id)
    }
}

/// Triangulate one face of a solid through the store-first edge resolution
/// (C5 Stage 5 consumer entry point).
///
/// The face's wire coedges drive the resolution: each coedge id resolves
/// through the solid's canonical `EdgeStore` (alias-following, mirror
/// fallback via `Solid::resolve_edge`), and the canonical edge is re-keyed
/// to the coedge's INSTANCE id so the staged view matches the wire exactly
/// (`edge_by_id` lookups succeed). Shared edges contribute their canonical
/// geometry under every incident face's instance id - one cache entry,
/// watertight by construction. The per-face `edges` mirror is never
/// consulted.
pub fn triangulate_solid_face_with_cache(
    solid: &Solid,
    face: &Face,
    params: &TriangulationParams,
    cache: &mut EdgeDiscretizationCache,
) -> TriangleMesh {
    let staged = stage_solid_face(solid, face);
    triangulate_staged_with_cache(&staged, params, cache)
}

/// Triangulate an already-staged face with a mutable shared cache
/// (C5 Stage 7.6 — the internal staged entry point).
///
/// Pre-populates the cache from the VEHICLE's edges, then runs the
/// immutable-cache pipeline. All vehicle-carrying callers must enter here:
/// passing a `&StagedFace` to [`triangulate_face_with_cache`] would coerce
/// to the inner `&Face` (whose mirror field is empty by design) and lose
/// the staged edges.
fn triangulate_staged_with_cache(
    staged: &StagedFace,
    params: &TriangulationParams,
    cache: &mut EdgeDiscretizationCache,
) -> TriangleMesh {
    if let Some(ref surface) = staged.surface {
        pre_populate_face_edges(cache, staged, surface);
    }
    triangulate_face_impl(staged, params, cache)
}

/// Stage `face` with instance-faithful store-resolved edges (C5 Stage 7.2).
///
/// Shared staging helper for the sequential (mutable cache) and parallel
/// (immutable cache) solid pipelines: resolves the face's edges through the
/// solid's `EdgeStore` (`Solid::resolve_face_edges` — wire coedges first,
/// wire-less `edge_ids` second, mirrors as the un-indexed fallback) and
/// rebuilds the per-face mirror of the STAGED copy from that data. The
/// source face's `edges` / `edge_ids` fields are never read when the face
/// is indexed, so compacted (mirror-free) solids stage identically to
/// mirror-bearing ones. `face.id` is preserved, so edge-discretization
/// cache keys `(edge_id, face_id)` match the legacy path exactly.
pub fn stage_solid_face(solid: &Solid, face: &Face) -> StagedFace {
    let owned = collect_instance_edges(solid, face);
    stage_instance_view(face, &owned)
}

/// Instance-faithful explicit edge list for `face` (C5 Stage 5).
///
/// C5 Stage 6.4: now a thin delegation to `Solid::resolve_face_edges`
/// (topology crate) — the same resolution order, owned by the topology
/// crate and shared with the boolean readers (6.2) and healing
/// re-derivation (6.3):
///
/// 1. **Wire coedges** — each coedge's instance id resolves through the
///    store (`EdgeStore::instance_edge`, alias-following) with per-id
///    mirror fallback; reversed instances are param-reversed via
///    `Edge::reversed()`, so the staged view reproduces the legacy
///    mirror's traversal exactly.
/// 2. **Indexed references without a coedge** — wire-less `edge_ids`
///    entries resolve through the store, deduped against the canonicals
///    already covered by wire instances (strict key space).
/// 3. **Un-indexed fallback** — a face with no `edge_ids` falls back to
///    its `edges` mirrors (the pre-C5 semantics; also the only source for
///    builder faces never passed through `Solid::index_edges`).
///
/// The local Stage 5.3 copy is retired — one implementation, one contract.
fn collect_instance_edges(solid: &Solid, face: &Face) -> Vec<Edge> {
    solid.resolve_face_edges(face)
}

/// Internal implementation: triangulate a face with a read-only cache.
///
/// This is used both by `triangulate_face_with_cache` (sequential path)
/// and by the parallel path (after the cache has been fully pre-populated).
///
/// # Fallback strategy — REMOVED (Phase 2.2 → D4, 2026-09-01)
///
/// The former three-tier fallback (ApproximatePlane → BoundaryFan →
/// SurfacePointSample) has been removed per BREP_CORE_FIX_PLAN Этап D:
/// fallbacks masked primary-triangulation bugs. Known trigger cases were
/// fixed at the root (scale-relative cone apex threshold in
/// `is_degenerate_uv`; fan-path ≥3 non-degenerate ring points in
/// `triangulate_surface_consistent`). A face whose primary triangulation
/// now fails logs `PrimaryTriangulationFailed` and returns an empty mesh;
/// with the `strict` feature enabled it panics instead (CI guard).
fn triangulate_face_impl(face: &StagedFace, params: &TriangulationParams, cache: &EdgeDiscretizationCache) -> TriangleMesh {
    let primary_mesh = if let Some(ref surface) = face.surface {
        match surface {
            Surface::Plane(plane) => triangulate_planar_face(face, plane, params, cache),
            Surface::Cylinder(cyl) => triangulate_cylinder_face(face, cyl, params, cache),
            Surface::Sphere(sphere) => triangulate_sphere_face(face, sphere, params, cache),
            Surface::Torus(torus) => triangulate_torus_face(face, torus, params, cache),
            Surface::Cone(cone) => triangulate_cone_face(face, cone, params, cache),
            Surface::Revolution(rev) => triangulate_revolution_face(face, rev, params, cache),
            Surface::Extrusion(ext) => triangulate_extrusion_face(face, ext, params, cache),
            Surface::Nurbs(nurbs) => {
                // MS-2: Set the shared NURBS refinement grid before
                // triangulation. The grid was pre-computed by
                // `pre_compute_nurbs_refinement_grid` (called from
                // converter.rs or pre_populate_for_solid). It ensures
                // all faces sharing this NURBS surface get the SAME
                // interior Steiner points → watertight by construction.
                let grid_was_set = if let Some(shared_grid) = cache.get_nurbs_refinement_grid(nurbs) {
                    crate::parametric_domain::set_shared_nurbs_grid(shared_grid.clone());
                    true
                } else {
                    false
                };

                // LT-1: Pre-compute the NURBS projection grid cache so
                // that `brute_force_project_point` (used as fallback when
                // surface.project_point() fails) doesn't recompute the
                // 10,000-point grid on every call. The cached grid produces
                // bit-identical results (same grid, same scan) → no
                // watertightness impact.
                let u_range = nurbs.u_range();
                let v_range = nurbs.v_range();
                let grid_size = crate::edge_cache::adaptive_grid_size(
                    u_range.1 - u_range.0,
                    v_range.1 - v_range.0,
                );
                crate::edge_cache::set_nurbs_projection_cache(nurbs, grid_size);

                let mesh = triangulate_nurbs_cdt(face, surface, params, cache);

                if grid_was_set {
                    crate::parametric_domain::clear_shared_nurbs_grid();
                }
                crate::edge_cache::clear_nurbs_projection_cache();
                mesh
            }
            Surface::Offset(offset) => {
                // Dedicated Steiner grid for OffsetSurface (ROADMAP_VISION_2036 §2.3).
                // Instead of falling back to generic triangulation, we:
                // 1. Use the base surface's UV domain
                // 2. Generate a Steiner grid on the base surface
                // 3. Offset each grid point along the base surface's normal
                // This preserves the base surface's parametric structure and
                // handles inner contours (holes) correctly without NURBS approximation.
                triangulate_offset_surface_face(face, offset, params, cache)
            }
            Surface::Ruled(ruled) => {
                // Dedicated Steiner grid for RuledSurface (ROADMAP_VISION_2036 §2.3).
                // S(u,v) = (1-v)*curve1(u) + v*curve2(u)
                // We sample both curves at the same u-parameters and connect
                // corresponding points with ruled triangles.
                triangulate_ruled_surface_face(face, ruled, params, cache)
            }
        }
    } else {
        TriangleMesh::new()
    };

    // Phase 2.2 (D4, 2026-09-01): the three-tier fallback
    // (ApproximatePlane → BoundaryFan → SurfacePointSample) has been
    // REMOVED per BREP_CORE_FIX_PLAN Этап D — fallbacks masked
    // primary-triangulation bugs instead of surfacing them. The known
    // trigger cases are fixed at the root:
    //   - Vulcan faces #40443/#40583: tiny 0.01-radius cones whose whole
    //     base ring was mis-flagged as apex-degenerate (scale-relative
    //     threshold fix in `is_degenerate_uv` + fan-path ≥3-point guard
    //     in `triangulate_surface_consistent`).
    //   - cube_with_void #55: a Plane face whose outer wire is a single
    //     zero-length LINE loop — genuinely degenerate STEP geometry
    //     where an empty mesh is the CORRECT result.
    //
    // A face whose primary triangulation fails now yields an empty mesh
    // with a loud warn — the hole stays visible in the boundary report
    // instead of being silently papered over by an approximation.
    //
    // CRITICAL: We check `triangles.is_empty()`, not just `vertices.is_empty()`.
    // A mesh with vertices but 0 triangles leaves a hole in the BREP that no
    // weld pass can fix — this was the root cause of Zentralstaender.stp
    // leaky watertightness (5.9% boundary edges).
    if !primary_mesh.triangles.is_empty() {
        return primary_mesh;
    }

    log::warn!(
        "PrimaryTriangulationFailed: face {} (surface={}) produced {} vertices / {} triangles — \
         returning empty mesh. Valid solids must never hit this path (bug — please report); \
         degenerate STEP geometry (e.g. zero-length edge loops) legitimately can.",
        face.id,
        face.surface.as_ref().map_or("None", |s| s.type_name()),
        primary_mesh.vertices.len(),
        primary_mesh.triangles.len(),
    );
    if cfg!(feature = "strict") {
        // A3 (Этап D): in strict mode a failed primary triangulation is a
        // hard error — CI can catch regressions that default mode only logs.
        panic!(
            "strict mode: primary triangulation failed for face {} (surface={}, {} vertices / {} triangles)",
            face.id,
            face.surface.as_ref().map_or("None", |s| s.type_name()),
            primary_mesh.vertices.len(),
            primary_mesh.triangles.len(),
        );
    }
    TriangleMesh::new()
}

// ============================================================
// Edge curve sampling — the foundation of consistent triangulation
// ============================================================

/// Sample points along a single edge curve.
/// Returns the sampled 3D points (not including the endpoint to avoid duplicates
/// when chaining edges into a wire).
///
/// Samples in the CANONICAL direction (from param_min to param_max) regardless
/// of the edge's stored param_range orientation. This ensures that the same
/// STEP edge_curve always produces identical 3D points when sampled, even when
/// adjacent faces have reversed Edge copies with swapped param_ranges.
/// The coedge.forward flag controls whether the result is reversed to match
/// the wire traversal direction.
pub fn sample_edge_points(edge: &Edge, n_samples: usize) -> Vec<Point3d> {
    let mut pts = Vec::with_capacity(n_samples);
    if let Some(ref curve) = edge.curve {
        let (tmin, tmax) = edge.param_range;
        // Always sample from the smaller parameter to the larger one
        // (canonical direction). This guarantees that two Edge objects
        // referencing the same STEP EDGE_CURVE produce identical point
        // sequences, even if one has a reversed param_range.
        let (pmin, pmax) = if tmin <= tmax { (tmin, tmax) } else { (tmax, tmin) };
        for i in 0..n_samples {
            let t = pmin + (i as f64 / n_samples as f64) * (pmax - pmin);
            pts.push(curve.point_at(t));
        }
    }
    // Apply deterministic rounding for consistent vertex deduplication
    for p in &mut pts {
        *p = crate::edge_cache::deterministic_round_point(*p);
    }
    pts
}

/// Fast UV projection for a sequence of 3D points on a NURBS surface.
///
/// Uses one full `project_point()` call to bootstrap, then chains
/// Newton-Raphson re-projection from each point's predecessor.
/// This is ~8× faster than calling `project_point()` for each point.
fn nurbs_uv_fast_projection(surface: &Surface, points_3d: &[Point3d]) -> Vec<Point2d> {
    if points_3d.is_empty() {
        return Vec::new();
    }

    if let Surface::Nurbs(ref nurbs) = surface {
        let (u_min, u_max) = nurbs.u_range();
        let (v_min, v_max) = nurbs.v_range();
        let u_range = u_max - u_min;
        let v_range = v_max - v_min;
        let use_chain_newton = u_range < 10.0 && v_range < 10.0;

        let mut uvs = Vec::with_capacity(points_3d.len());
        let mut newton_failures = 0usize;

        for (i, p) in points_3d.iter().enumerate() {
            let (u, v) = if use_chain_newton && i > 0 && !uvs.is_empty() {
                let prev: Point2d = uvs[i - 1];
                crate::parametric_domain::reproject_nurbs_point(nurbs, p, prev.u, prev.v)
            } else {
                surface.project_point(p)
            };

            // Validate: check that the projected UV maps back close to the target
            let reconstructed = surface.point_at(u, v);
            let error = p.distance_to(&reconstructed);

            if error > 1e-4 {
                // Projection failed — try brute-force grid search
                let grid_size = crate::edge_cache::adaptive_grid_size(u_range, v_range);
                let (ub, vb) = crate::edge_cache::brute_force_project_point(nurbs, p, grid_size);
                let bf_p = surface.point_at(ub, vb);
                let bf_err = p.distance_to(&bf_p);

                if bf_err < error {
                    uvs.push(Point2d::new(ub, vb));
                } else {
                    uvs.push(Point2d::new(u, v));
                }
                newton_failures += 1;
            } else {
                uvs.push(Point2d::new(u, v));
            }
        }
        if newton_failures > 0 {
            log::warn!(
                "NURBS fast projection: {}/{} projections failed (u_range={:.1}, v_range={:.1})",
                newton_failures, points_3d.len(), u_range, v_range,
            );
        }
        uvs
    } else {
        // Non-NURBS: project_point() is fast, use it directly
        points_3d.iter().map(|p| {
            let (u, v) = surface.project_point(p);
            Point2d::new(u, v)
        }).collect()
    }
}

// ============================================================
// Cached boundary collection — uses EdgeDiscretizationCache
// ============================================================

/// Pre-populate the cache with all edge discretizations for a single face.
///
/// This is used in the sequential path where each face's edges are
/// lazily populated into the cache. After calling this, the cache
/// contains entries for all non-degenerate edges of this face,
/// and the face can be triangulated using only `&EdgeDiscretizationCache`.
fn pre_populate_face_edges(cache: &mut EdgeDiscretizationCache, face: &StagedFace, surface: &Surface) {
    // Outer wire
    if let Some(ref wire) = face.outer_wire {
        for coedge in &wire.coedges {
            if let Some(edge) = face.edge_by_id(coedge.edge) {
                if edge.degenerate { continue; }
                cache.discretize_edge(edge, face.id, surface, EDGE_SAMPLES, coedge.curve_2d.as_ref());
            }
        }
    }
    // Inner wires
    for wire in &face.inner_wires {
        for coedge in &wire.coedges {
            if let Some(edge) = face.edge_by_id(coedge.edge) {
                if edge.degenerate { continue; }
                cache.discretize_edge(edge, face.id, surface, EDGE_SAMPLES, coedge.curve_2d.as_ref());
            }
        }
    }
}

/// Collect boundary points from a face's outer wire using the edge discretization cache.
///
/// This replaces `collect_face_boundary_points` in the main pipeline.
/// The cache ensures that shared edges between adjacent faces produce
/// identical 3D point sequences, which is critical for watertight meshes.
///
/// NOTE: This function requires that the cache has been pre-populated for
/// this face (via `pre_populate_face_edges` or `pre_populate_for_solid_full`).
fn collect_face_boundary_from_cache(
    face: &StagedFace,
    cache: &EdgeDiscretizationCache,
    _surface: &Surface,
) -> Vec<Point3d> {
    let mut points = Vec::new();

    if let Some(ref wire) = face.outer_wire {
        for coedge in &wire.coedges {
            let edge = face.edge_by_id(coedge.edge);
            if let Some(edge) = edge {
                if edge.degenerate { continue; }

                // Get cached discretization
                if let Some(disc) = cache.get(edge.id) {
                    let mut edge_pts = disc.points_3d.clone();

                    // Same reversal logic as collect_face_boundary_points
                    let edge_is_reversed = edge.param_range.0 > edge.param_range.1;
                    let should_reverse = !coedge.forward != edge_is_reversed;
                    if should_reverse {
                        edge_pts.reverse();
                    }
                    points.extend(edge_pts);
                } else {
                    // Fallback: should not happen if cache was pre-populated
                    log::warn!("Edge {} not found in cache for face {}, falling back to sample_edge_points", edge.id, face.id);
                    let mut edge_pts = sample_edge_points(edge, EDGE_SAMPLES);
                    let edge_is_reversed = edge.param_range.0 > edge.param_range.1;
                    let should_reverse = !coedge.forward != edge_is_reversed;
                    if should_reverse {
                        edge_pts.reverse();
                    }
                    points.extend(edge_pts);
                }
            }
        }
    }

    // Remove duplicate consecutive points (within tolerance)
    if !points.is_empty() {
        let mut unique = vec![points[0]];
        for p in &points[1..] {
            if let Some(last) = unique.last() {
                if !last.is_coincident_with_tolerance(&p, &ToleranceContext::default()) {
                    unique.push(*p);
                }
            }
        }
        // Also check last vs first (closed loop)
        if unique.len() > 1 {
            if let Some(last) = unique.last() {
                if last.is_coincident_with_tolerance(&unique[0], &ToleranceContext::default()) {
                    unique.pop();
                }
            }
        }
        points = unique;
    }

    points
}

/// Collect boundary points AND UV coordinates from a face's outer wire using the cache.
///
/// This replaces `collect_face_boundary_points_with_uv` in the main pipeline.
/// UV coordinates are retrieved from the cache's per-face UV map.
pub fn collect_face_boundary_with_uv_from_cache(
    face: &StagedFace,
    cache: &EdgeDiscretizationCache,
    surface: &Surface,
) -> (Vec<Point3d>, Vec<Point2d>) {
    let mut points_3d = Vec::new();
    let mut points_uv = Vec::new();

    if let Some(ref wire) = face.outer_wire {
        for coedge in &wire.coedges {
            let edge = face.edge_by_id(coedge.edge);
            if let Some(edge) = edge {
                if edge.degenerate { continue; }

                if let Some(disc) = cache.get(edge.id) {
                    let mut edge_pts_3d = disc.points_3d.clone();

                    // Get UV for this face; if missing, compute as fallback
                    let mut edge_pts_uv = if let Some(uvs) = disc.uv_per_face.get(&face.id) {
                        uvs.clone()
                    } else {
                        // Fallback: compute UVs from the surface projection
                        log::debug!("Computing UV fallback for edge {} face {}", edge.id, face.id);
                        EdgeDiscretizationCache::compute_uvs(
                            &disc.points_3d, &disc.params, surface, coedge.curve_2d.as_ref(),
                        )
                    };

                    // Same reversal logic — both 3D and UV must be reversed together
                    let edge_is_reversed = edge.param_range.0 > edge.param_range.1;
                    let should_reverse = !coedge.forward != edge_is_reversed;
                    if should_reverse {
                        edge_pts_3d.reverse();
                        edge_pts_uv.reverse();
                    }

                    points_3d.extend(edge_pts_3d);
                    points_uv.extend(edge_pts_uv);
                } else {
                    // Fallback: should not happen if cache was pre-populated
                    log::warn!("Edge {} not found in cache for face {}, falling back to uncached collection", edge.id, face.id);
                    // Use the old uncached path for this edge
                    let mut edge_pts_3d = sample_edge_points(edge, EDGE_SAMPLES);
                    let edge_is_reversed = edge.param_range.0 > edge.param_range.1;
                    let should_reverse = !coedge.forward != edge_is_reversed;

                    let edge_pts_uv = nurbs_uv_fast_projection(surface, &edge_pts_3d);

                    if should_reverse {
                        edge_pts_3d.reverse();
                    }
                    let mut edge_pts_uv = edge_pts_uv;
                    if should_reverse {
                        edge_pts_uv.reverse();
                    }

                    points_3d.extend(edge_pts_3d);
                    points_uv.extend(edge_pts_uv);
                }
            }
        }
    }

    // Remove duplicate consecutive points (within tolerance) — keep 3D and UV in sync
    if !points_3d.is_empty() {
        let mut unique_3d = vec![points_3d[0]];
        let mut unique_uv = vec![points_uv[0]];
        for i in 1..points_3d.len() {
            if let Some(last) = unique_3d.last() {
                if !last.is_coincident_with_tolerance(&points_3d[i], &ToleranceContext::default()) {
                    unique_3d.push(points_3d[i]);
                    unique_uv.push(points_uv[i]);
                }
            }
        }
        // Also check last vs first (closed loop)
        if unique_3d.len() > 1 {
            if let Some(last) = unique_3d.last() {
                if last.is_coincident_with_tolerance(&unique_3d[0], &ToleranceContext::default()) {
                    unique_3d.pop();
                    unique_uv.pop();
                }
            }
        }
        points_3d = unique_3d;
        points_uv = unique_uv;
    }

    (points_3d, points_uv)
}

/// Collect hole boundary points from a face's inner wires using the cache.
///
/// This replaces `collect_face_hole_points` in the main pipeline.
fn collect_face_holes_from_cache(
    face: &StagedFace,
    cache: &EdgeDiscretizationCache,
    _surface: &Surface,
) -> Vec<Vec<Point3d>> {
    let mut holes = Vec::new();
    for wire in &face.inner_wires {
        let mut points = Vec::new();
        for coedge in &wire.coedges {
            let edge = face.edge_by_id(coedge.edge);
            if let Some(edge) = edge {
                if edge.degenerate { continue; }

                if let Some(disc) = cache.get(edge.id) {
                    let mut edge_pts = disc.points_3d.clone();
                    let edge_is_reversed = edge.param_range.0 > edge.param_range.1;
                    let should_reverse = !coedge.forward != edge_is_reversed;
                    if should_reverse {
                        edge_pts.reverse();
                    }
                    points.extend(edge_pts);
                } else {
                    let mut edge_pts = sample_edge_points(edge, EDGE_SAMPLES);
                    let edge_is_reversed = edge.param_range.0 > edge.param_range.1;
                    let should_reverse = !coedge.forward != edge_is_reversed;
                    if should_reverse {
                        edge_pts.reverse();
                    }
                    points.extend(edge_pts);
                }
            }
        }
        // Deduplicate
        if !points.is_empty() {
            let mut unique = vec![points[0]];
            for p in &points[1..] {
                if let Some(last) = unique.last() {
                    if !last.is_coincident_with_tolerance(&p, &ToleranceContext::default()) {
                        unique.push(*p);
                    }
                }
            }
            if unique.len() > 1 {
                if let Some(last) = unique.last() {
                    if last.is_coincident_with_tolerance(&unique[0], &ToleranceContext::default()) {
                        unique.pop();
                    }
                }
            }
            holes.push(unique);
        }
    }
    holes
}

/// Collect hole boundary points AND UV coordinates from a face's inner wires using the cache.
///
/// This replaces `collect_face_hole_points_with_uv` in the main pipeline.
pub fn collect_face_holes_with_uv_from_cache(
    face: &StagedFace,
    cache: &EdgeDiscretizationCache,
    surface: &Surface,
) -> (Vec<Vec<Point3d>>, Vec<Vec<Point2d>>) {
    let mut holes_3d = Vec::new();
    let mut holes_uv = Vec::new();

    for wire in &face.inner_wires {
        let mut pts_3d = Vec::new();
        let mut pts_uv = Vec::new();

        for coedge in &wire.coedges {
            let edge = face.edge_by_id(coedge.edge);
            if let Some(edge) = edge {
                if edge.degenerate { continue; }

                if let Some(disc) = cache.get(edge.id) {
                    let mut edge_pts_3d = disc.points_3d.clone();

                    let mut edge_pts_uv = if let Some(uvs) = disc.uv_per_face.get(&face.id) {
                        uvs.clone()
                    } else {
                        EdgeDiscretizationCache::compute_uvs(
                            &disc.points_3d, &disc.params, surface, coedge.curve_2d.as_ref(),
                        )
                    };

                    let edge_is_reversed = edge.param_range.0 > edge.param_range.1;
                    let should_reverse = !coedge.forward != edge_is_reversed;
                    if should_reverse {
                        edge_pts_3d.reverse();
                        edge_pts_uv.reverse();
                    }

                    pts_3d.extend(edge_pts_3d);
                    pts_uv.extend(edge_pts_uv);
                } else {
                    // Fallback
                    let mut edge_pts_3d = sample_edge_points(edge, EDGE_SAMPLES);
                    let edge_is_reversed = edge.param_range.0 > edge.param_range.1;
                    let should_reverse = !coedge.forward != edge_is_reversed;
                    let edge_pts_uv = nurbs_uv_fast_projection(surface, &edge_pts_3d);
                    if should_reverse {
                        edge_pts_3d.reverse();
                    }
                    let mut edge_pts_uv = edge_pts_uv;
                    if should_reverse {
                        edge_pts_uv.reverse();
                    }
                    pts_3d.extend(edge_pts_3d);
                    pts_uv.extend(edge_pts_uv);
                }
            }
        }

        // Deduplicate — keep 3D and UV in sync
        if !pts_3d.is_empty() {
            let mut unique_3d = vec![pts_3d[0]];
            let mut unique_uv = vec![pts_uv[0]];
            for i in 1..pts_3d.len() {
                if let Some(last) = unique_3d.last() {
                    if !last.is_coincident_with_tolerance(&pts_3d[i], &ToleranceContext::default()) {
                        unique_3d.push(pts_3d[i]);
                        unique_uv.push(pts_uv[i]);
                    }
                }
            }
            if unique_3d.len() > 1 {
                if let Some(last) = unique_3d.last() {
                    if last.is_coincident_with_tolerance(&unique_3d[0], &ToleranceContext::default()) {
                        unique_3d.pop();
                        unique_uv.pop();
                    }
                }
            }
            holes_3d.push(unique_3d);
            holes_uv.push(unique_uv);
        }
    }

    (holes_3d, holes_uv)
}

// ============================================================
// Session-48: inner-wire-first planar faces — role reclassification
// ============================================================

/// Signed area of a 2D ring (shoelace). Positive = CCW.
fn planar_ring_signed_area(ring: &[Point2d]) -> f64 {
    let mut a = 0.0;
    for i in 0..ring.len() {
        let j = (i + 1) % ring.len();
        a += ring[i].u * ring[j].v - ring[j].u * ring[i].v;
    }
    a * 0.5
}

/// Point-in-polygon test that also accepts points ON the boundary
/// (within a small epsilon). Crossing test for strict interior plus an
/// explicit on-segment distance check.
fn point_in_polygon_inclusive(pt: &Point2d, poly: &[Point2d]) -> bool {
    let n = poly.len();
    if n < 3 {
        return false;
    }
    let eps = 1e-7_f64;
    let eps2 = eps * eps;
    for i in 0..n {
        let a = &poly[i];
        let b = &poly[(i + 1) % n];
        if pt.u < a.u.min(b.u) - eps
            || pt.u > a.u.max(b.u) + eps
            || pt.v < a.v.min(b.v) - eps
            || pt.v > a.v.max(b.v) + eps
        {
            continue;
        }
        let abu = b.u - a.u;
        let abv = b.v - a.v;
        let apu = pt.u - a.u;
        let apv = pt.v - a.v;
        let len2 = abu * abu + abv * abv;
        if len2 < 1e-30 {
            if apu * apu + apv * apv <= eps2 {
                return true;
            }
            continue;
        }
        let cross = abu * apv - abv * apu;
        if cross * cross / len2 <= eps2 {
            let t = (apu * abu + apv * abv) / len2;
            if t >= -eps && t <= 1.0 + eps {
                return true;
            }
        }
    }
    point_in_polygon_check(pt, poly)
}

/// Whether every vertex of `inner` lies inside-or-on `outer`.
fn planar_ring_contains(outer: &[Point2d], inner: &[Point2d]) -> bool {
    if outer.len() < 3 || inner.is_empty() {
        return false;
    }
    inner.iter().all(|p| point_in_polygon_inclusive(p, outer))
}

/// Project a 3D ring onto the plane's (u, v) basis.
fn project_ring_onto_plane(ring: &[Point3d], plane: &Plane) -> Vec<Point2d> {
    ring.iter()
        .map(|p| {
            let dx = p.x - plane.origin.x;
            let dy = p.y - plane.origin.y;
            let dz = p.z - plane.origin.z;
            Point2d::new(
                dx * plane.u_dir.x + dy * plane.u_dir.y + dz * plane.u_dir.z,
                dx * plane.v_dir.x + dy * plane.v_dir.y + dz * plane.v_dir.z,
            )
        })
        .collect()
}

/// Detect an inner-wire-first planar face: the parsed outer ring lies
/// strictly inside one of the parsed hole rings (which then must have a
/// strictly larger absolute area). Returns the index of the largest
/// containing hole ring, or `None` for healthy faces (holes inside the
/// outer boundary ⇒ smaller area ⇒ never detected).
///
/// Trigger evidence (Zentralstaender, session-48): faces #1722/#1749
/// (6-arc circle r≈2.887/4.041 listed FIRST + concentric self-loop
/// r=5.7/7.0 listed second), #1723 (circle r=4.4 first + r=6.5 second),
/// B_WELLE #1591 (circle r=6.5 first + hexagon second) — exported with
/// no FACE_OUTER_BOUND anywhere, inner wire listed first.
///
/// Public: shared with the draper-step converter's planar path
/// (`triangulate_planar_face_with_holes_cached`), which is the
/// production path for STEP planar faces.
pub fn find_inverted_outer_ring(
    boundary_3d: &[Point3d],
    holes_3d: &[Vec<Point3d>],
    plane: &Plane,
) -> Option<usize> {
    let outer_2d = project_ring_onto_plane(boundary_3d, plane);
    if outer_2d.len() < 3 {
        return None;
    }
    let outer_area = planar_ring_signed_area(&outer_2d).abs();
    if outer_area <= 1e-12 {
        return None;
    }
    let mut best: Option<(usize, f64)> = None;
    for (hi, hole_3d) in holes_3d.iter().enumerate() {
        if hole_3d.len() < 3 {
            continue;
        }
        let hole_2d = project_ring_onto_plane(hole_3d, plane);
        let hole_area = planar_ring_signed_area(&hole_2d).abs();
        // The containing ring must be strictly larger — this also rejects
        // identical/mutually-containing ring pathologies and guarantees
        // healthy faces never trigger.
        if hole_area <= outer_area {
            continue;
        }
        if planar_ring_contains(&hole_2d, &outer_2d) {
            if best.map_or(true, |(_, ba)| hole_area > ba) {
                best = Some((hi, hole_area));
            }
        }
    }
    best.map(|(hi, _)| hi)
}

// ============================================================
// Planar face triangulation — minimum triangle count
// ============================================================

/// Triangulate a planar face.
/// Uses ear-clipping on the boundary polygon — this produces the minimum
/// number of triangles for a given boundary polygon (N-2 for convex).
/// Supports holes via bridge-edge technique.
fn triangulate_planar_face(face: &StagedFace, plane: &Plane, _params: &TriangulationParams, cache: &EdgeDiscretizationCache) -> TriangleMesh {
    let mut mesh = TriangleMesh::new();

    // Use cached boundary collection for watertight meshes
    let surface = Surface::Plane(plane.clone());
    let mut boundary_3d = collect_face_boundary_from_cache(face, cache, &surface);
    if boundary_3d.is_empty() {
        return mesh;
    }

    let mut holes_3d = collect_face_holes_from_cache(face, cache, &surface);

    // ── Session-48: inner-wire-first reclassification ─────────────
    // Some exporters list the INNER wire first among the ADVANCED_FACE
    // bounds (the file has no FACE_OUTER_BOUND at all). The STEP reader
    // then takes the true hole as the outer boundary and the true outer
    // boundary as a hole (extract_face_bounds_separated_with_step_ids:
    // first FACE_BOUND = outer). earcut receives an "outer" ring that
    // lies INSIDE a "hole" ring and emits garbage: needle bridges across
    // the gap plus double coverage of the annulus — observed as the 180°
    // fold-over families Plane|Cone (002402/002407) and Plane|Plane COIN
    // (B_WELLE / 002402 / 002407) on Zentralstaender.
    //
    // Healthy faces (holes strictly inside the outer, smaller area)
    // never trigger the swap → bit-identical output. Winding after the
    // swap is handled by the CCW normalization inside
    // earcutr_triangulate_planar.
    if !holes_3d.is_empty() {
        if let Some(hi) = find_inverted_outer_ring(&boundary_3d, &holes_3d, plane) {
            let new_outer = holes_3d.remove(hi);
            let old_outer = std::mem::replace(&mut boundary_3d, new_outer);
            holes_3d.push(old_outer);
            log::info!(
                "planar face {}: wire roles reclassified — parsed outer ring was inside hole ring #{} (exporter listed inner wire first)",
                face.id, hi
            );
            if std::env::var("DRAPPER_DUMP_PLANAR").is_ok() {
                eprintln!(
                    "PLANARSWAP: face {} — parsed outer inside hole[{}]; outer/hole roles swapped",
                    face.id, hi
                );
            }
        }
    }

    let forward = face.forward;

    // NOTE: We intentionally do NOT snap boundary points to the plane here.
    // Snapping was previously done to eliminate numerical drift, but it
    // causes boundary vertices on shared edges to have DIFFERENT 3D positions
    // between adjacent faces. The boundary points come from edge curve sampling
    // (potentially via StepEdgeCache), and snapping breaks the guarantee that
    // shared edges produce identical 3D points.

    // Project 3D boundary points onto the plane's 2D coordinate system
    let project = |p: &Point3d| -> Point2d {
        let dx = p.x - plane.origin.x;
        let dy = p.y - plane.origin.y;
        let dz = p.z - plane.origin.z;
        Point2d::new(
            dx * plane.u_dir.x + dy * plane.u_dir.y + dz * plane.u_dir.z,
            dx * plane.v_dir.x + dy * plane.v_dir.y + dz * plane.v_dir.z,
        )
    };

    let points_2d: Vec<Point2d> = boundary_3d.iter().map(|p| project(p)).collect();

    if holes_3d.is_empty() {
        // No holes — simple polygon triangulation
        let is_convex = is_convex_polygon(&points_2d);

        if is_convex && boundary_3d.len() >= 3 {
            // Fan triangulation — N-2 triangles for N boundary vertices (minimum)
            for p in &boundary_3d {
                mesh.add_vertex(*p);
            }
            let n = boundary_3d.len() as u32;
            for i in 1..n - 1 {
                if forward {
                    mesh.add_triangle(0, i, i + 1);
                } else {
                    mesh.add_triangle(0, i + 1, i);
                }
            }
        } else {
            // Ear clipping for non-convex polygons
            let triangles = ear_clip(&points_2d);
            for p in &boundary_3d {
                mesh.add_vertex(*p);
            }
            for tri in &triangles {
                if forward {
                    mesh.add_triangle(tri[0], tri[1], tri[2]);
                } else {
                    mesh.add_triangle(tri[0], tri[2], tri[1]);
                }
            }
        }
    } else {
        // Has holes — use earcutr (mapbox/earcut algorithm) which natively
        // supports holes without bridge-edge tricks. The bridge-edge approach
        // fails for circular bolt holes because ear-clipping can produce
        // triangles that span across the thin bridge-edge passage.
        // TEMPORARY DIAGNOSTIC (session-42): dump hole geometry stats
        if std::env::var("DRAPPER_DUMP_PLANAR").is_ok() {
            let ring_area = |pts: &[Point2d]| -> f64 {
                let mut a = 0.0;
                for i in 0..pts.len() {
                    let j = (i + 1) % pts.len();
                    a += pts[i].u * pts[j].v - pts[j].u * pts[i].v;
                }
                a.abs() * 0.5
            };
            let outer_area = ring_area(&points_2d);
            eprintln!(
                "PLANARHOLES: outer={} pts area={:.6}",
                points_2d.len(),
                outer_area
            );
            for (hi, h) in holes_3d.iter().enumerate() {
                let h2: Vec<Point2d> = h.iter().map(|p| project(p)).collect();
                eprintln!(
                    "PLANARHOLES: hole[{}]={} pts area={:.6}",
                    hi,
                    h2.len(),
                    ring_area(&h2)
                );
                // coincidence check: min distance from each hole point to outer ring
                if !points_2d.is_empty() && !h2.is_empty() {
                    let mut max_min_d = 0.0f64;
                    for hp in &h2 {
                        let mut mind = f64::MAX;
                        for op in &points_2d {
                            let d = ((hp.u - op.u).powi(2) + (hp.v - op.v).powi(2)).sqrt();
                            if d < mind {
                                mind = d;
                            }
                        }
                        if mind > max_min_d {
                            max_min_d = mind;
                        }
                    }
                    eprintln!(
                        "PLANARHOLES: hole[{}] max-of-min dist to outer ring = {:.6}",
                        hi, max_min_d
                    );
                }
            }
        }
        let holes_2d: Vec<Vec<Point2d>> = holes_3d.iter()
            .map(|h| h.iter().map(|p| project(p)).collect())
            .collect();

        match earcutr_triangulate_planar(&points_2d, &boundary_3d, &holes_2d, &holes_3d, forward, plane.normal) {
            Some(m) => return m,
            None => {
                // Fallback to bridge-edge + ear-clip if earcutr fails
                log::warn!("earcutr failed for planar face, falling back to bridge-edge ear-clip");
                let (merged_2d, merged_3d) = merge_holes_into_polygon_planar(
                    &points_2d, &boundary_3d, &holes_2d, &holes_3d,
                );
                let triangles = ear_clip(&merged_2d);
                let filtered_triangles: Vec<[u32; 3]> = triangles.iter()
                    .filter(|tri| {
                        let a = merged_2d[tri[0] as usize];
                        let b = merged_2d[tri[1] as usize];
                        let c = merged_2d[tri[2] as usize];
                        let centroid_u = (a.u + b.u + c.u) / 3.0;
                        let centroid_v = (a.v + b.v + c.v) / 3.0;
                        for hole in &holes_2d {
                            if point_in_polygon_check(&Point2d::new(centroid_u, centroid_v), hole) {
                                return false;
                            }
                        }
                        point_in_polygon_check(&Point2d::new(centroid_u, centroid_v), &points_2d)
                    })
                    .cloned()
                    .collect();
                for p in &merged_3d {
                    mesh.add_vertex(*p);
                }
                for tri in &filtered_triangles {
                    if forward {
                        mesh.add_triangle(tri[0], tri[1], tri[2]);
                    } else {
                        mesh.add_triangle(tri[0], tri[2], tri[1]);
                    }
                }
            }
        }
    }

    // Compute face normals for the planar face
    let normal = if forward {
        plane.normal
    } else {
        Direction3d::new(-plane.normal.x, -plane.normal.y, -plane.normal.z).unwrap_or(Direction3d::Z)
    };
    mesh.face_normals = Some(vec![[normal.x, normal.y, normal.z]; mesh.triangles.len()]);

    mesh
}

/// Triangulate a planar face with holes using the earcutr (mapbox/earcut) algorithm.
///
/// Unlike the bridge-edge + ear-clip approach, earcutr natively handles holes
/// by connecting them to the outer boundary using an optimal Z-order curve strategy.
/// This produces correct triangulations for circular bolt holes and other complex
/// hole shapes where bridge edges fail.
///
/// Returns None if the input is degenerate (too few points, zero-area polygon, etc.),
/// in which case the caller should fall back to bridge-edge ear-clip.
fn earcutr_triangulate_planar(
    outer_2d: &[Point2d],
    outer_3d: &[Point3d],
    holes_2d: &[Vec<Point2d>],
    holes_3d: &[Vec<Point3d>],
    forward: bool,
    plane_normal: Direction3d,
) -> Option<TriangleMesh> {
    if outer_2d.len() < 3 {
        return None;
    }

    // ============================================================
    // CCW normalization (same as parametric_domain.rs Step 1.25)
    //
    // When `forward:false`, the boundary coedges are reversed,
    // producing a CW (clockwise) UV polygon. earcutr interprets
    // CW input as a hole and produces CW triangles. The subsequent
    // `forward:false` winding swap (tri[0],tri[2],tri[1]) then
    // over-corrects, resulting in normals pointing outward when
    // they should point inward.
    //
    // Fix: Detect CW polygons via signed area and reverse them to CCW.
    // This ensures earcutr always receives CCW input and produces
    // CCW triangles, so the `forward` flag's winding swap is the
    // only correction needed. The 3D boundary points must be
    // reversed in sync to maintain UV↔3D correspondence.
    // ============================================================
    let (outer_2d, outer_3d, holes_2d, holes_3d): (Vec<Point2d>, Vec<Point3d>, Vec<Vec<Point2d>>, Vec<Vec<Point3d>>) = {
        let mut area = 0.0_f64;
        for i in 0..outer_2d.len() {
            let j = (i + 1) % outer_2d.len();
            area += outer_2d[i].u * outer_2d[j].v - outer_2d[j].u * outer_2d[i].v;
        }
        let signed_area = area * 0.5;
        if signed_area < 0.0 {
            log::info!(
                "CCW normalization (planar): UV polygon has negative signed area ({:.6}) — reversing to CCW (forward={})",
                signed_area, forward
            );
            let mut rev_2d: Vec<Point2d> = outer_2d.to_vec();
            rev_2d.reverse();
            let mut rev_3d: Vec<Point3d> = outer_3d.to_vec();
            rev_3d.reverse();
            let mut rev_holes_2d = Vec::with_capacity(holes_2d.len());
            let mut rev_holes_3d = Vec::with_capacity(holes_3d.len());
            for h2d in holes_2d.iter() {
                let mut h = h2d.to_vec();
                h.reverse();
                rev_holes_2d.push(h);
            }
            for h3d in holes_3d.iter() {
                let mut h = h3d.to_vec();
                h.reverse();
                rev_holes_3d.push(h);
            }
            (rev_2d, rev_3d, rev_holes_2d, rev_holes_3d)
        } else {
            (outer_2d.to_vec(), outer_3d.to_vec(), holes_2d.to_vec(), holes_3d.to_vec())
        }
    };

    let mut mesh = TriangleMesh::new();

    // Build the flat coordinate array for earcutr.
    // Layout: [outer_pts...][hole0_pts...][hole1_pts...]
    // earcutr expects coordinates as [x0,y0, x1,y1, ...] (2D flat)
    let mut coords: Vec<f64> = Vec::with_capacity((outer_2d.len() + holes_2d.iter().map(|h| h.len()).sum::<usize>()) * 2);
    let mut hole_indices: Vec<usize> = Vec::with_capacity(holes_2d.len());

    // Outer boundary points
    for p in &outer_2d {
        coords.push(p.u);
        coords.push(p.v);
    }

    // Hole points — each hole starts at the current vertex count
    // Track which holes are included so the 3D vertex array stays in sync
    let mut valid_hole_indices: Vec<usize> = Vec::new();
    for (hi, hole) in holes_2d.iter().enumerate() {
        if hole.len() < 3 {
            continue;
        }
        valid_hole_indices.push(hi);
        hole_indices.push(coords.len() / 2);
        for p in hole {
            coords.push(p.u);
            coords.push(p.v);
        }
    }

    // Run triangulation via adapter (tries earcut int, i_triangle, earcutr)
    let triangle_indices = crate::earcut_adapter::triangulate_polygon_with_holes(&coords, &hole_indices);

    if triangle_indices.is_empty() {
        return None;
    }

    // Build combined 3D vertex array: outer vertices first, then valid hole vertices
    // CRITICAL: Only include holes that were also added to coords, so 3D indices
    // match earcutr's 2D indices exactly.
    let mut all_3d: Vec<Point3d> = outer_3d.clone();
    for &hi in &valid_hole_indices {
        all_3d.extend_from_slice(&holes_3d[hi]);
    }

    // Verify that all triangle indices are within bounds
    let n_verts = coords.len() / 2;
    for &idx in &triangle_indices {
        if idx >= n_verts {
            log::warn!("earcut adapter produced out-of-bounds index {} (max {})", idx, n_verts - 1);
            return None;
        }
    }

    // Add vertices and triangles to the mesh
    for p in &all_3d {
        mesh.add_vertex(*p);
    }

    // The adapter produces triangles as [i0, i1, i2, i0, i1, i2, ...]
    for chunk in triangle_indices.chunks(3) {
        if chunk.len() < 3 {
            break;
        }
        let a = chunk[0] as u32;
        let b = chunk[1] as u32;
        let c = chunk[2] as u32;

        // Skip degenerate triangles
        if a == b || b == c || a == c {
            continue;
        }

        // Verify vertices are valid
        if (a as usize) < all_3d.len() && (b as usize) < all_3d.len() && (c as usize) < all_3d.len() {
            if forward {
                mesh.add_triangle(a, b, c);
            } else {
                mesh.add_triangle(a, c, b);
            }
        }
    }

    // Compute face normals for the planar face using the analytical plane normal
    if mesh.triangles.is_empty() {
        return None;
    }

    let normal = if forward {
        plane_normal
    } else {
        Direction3d::new(-plane_normal.x, -plane_normal.y, -plane_normal.z).unwrap_or(Direction3d::Z)
    };

    mesh.face_normals = Some(vec![[normal.x, normal.y, normal.z]; mesh.triangles.len()]);

    Some(mesh)
}

/// Result of finding a bridge edge between outer polygon and a hole.
struct BridgeResult {
    outer_idx: usize,
    hole_idx: usize,
}

/// Merge holes into the outer polygon using the bridge-edge technique.
/// Returns the merged polygon as flat (2D, 3D) arrays suitable for ear-clipping.
///
/// This function rebuilds the polygon as a flat array after each hole insertion,
/// ensuring that bridge-edge search always operates on the current polygon and
/// indices remain consistent across multiple holes.
fn merge_holes_into_polygon_planar(
    outer_2d: &[Point2d],
    outer_3d: &[Point3d],
    holes_2d: &[Vec<Point2d>],
    holes_3d: &[Vec<Point3d>],
) -> (Vec<Point2d>, Vec<Point3d>) {
    if outer_2d.is_empty() {
        return (Vec::new(), Vec::new());
    }
    if holes_2d.is_empty() {
        return (outer_2d.to_vec(), outer_3d.to_vec());
    }

    let mut poly_2d: Vec<Point2d> = outer_2d.to_vec();
    let mut poly_3d: Vec<Point3d> = outer_3d.to_vec();

    // Sort holes by rightmost point (u-coordinate) descending
    let mut hole_indices: Vec<usize> = (0..holes_2d.len()).collect();
    hole_indices.sort_by(|&a, &b| {
        let max_u_a = holes_2d[a].iter().map(|p| p.u).fold(f64::NEG_INFINITY, f64::max);
        let max_u_b = holes_2d[b].iter().map(|p| p.u).fold(f64::NEG_INFINITY, f64::max);
        max_u_b.partial_cmp(&max_u_a).unwrap_or(std::cmp::Ordering::Equal)
    });

    for hole_idx in hole_indices {
        let hole_2d = &holes_2d[hole_idx];
        let hole_3d = &holes_3d[hole_idx];
        if hole_2d.is_empty() { continue; }

        let bridge_result = find_bridge_edge(&poly_2d, hole_2d);

        // Rotate hole to start at bridge point
        let n_hole = hole_2d.len();
        let mut rotated_hole_2d = Vec::with_capacity(n_hole + 1);
        let mut rotated_hole_3d = Vec::with_capacity(n_hole + 1);
        for i in 0..=n_hole {
            let idx = (bridge_result.hole_idx + i) % n_hole;
            rotated_hole_2d.push(hole_2d[idx]);
            rotated_hole_3d.push(hole_3d[idx]);
        }

        // Insert hole into polygon at the bridge point
        let mut new_poly_2d = Vec::new();
        let mut new_poly_3d = Vec::new();

        // Part 1: outer polygon up to and including the bridge point
        for i in 0..=bridge_result.outer_idx {
            new_poly_2d.push(poly_2d[i]);
            new_poly_3d.push(poly_3d[i]);
        }

        // Part 2: bridge to hole (rightmost point)
        new_poly_2d.push(hole_2d[bridge_result.hole_idx]);
        new_poly_3d.push(hole_3d[bridge_result.hole_idx]);

        // Part 3: hole vertices starting from rightmost+1 going around back to rightmost
        for i in 1..rotated_hole_2d.len() {
            new_poly_2d.push(rotated_hole_2d[i]);
            new_poly_3d.push(rotated_hole_3d[i]);
        }

        // Part 4: bridge back to the same outer polygon point
        new_poly_2d.push(poly_2d[bridge_result.outer_idx]);
        new_poly_3d.push(poly_3d[bridge_result.outer_idx]);

        // Part 5: rest of outer polygon after bridge point
        for i in (bridge_result.outer_idx + 1)..poly_2d.len() {
            new_poly_2d.push(poly_2d[i]);
            new_poly_3d.push(poly_3d[i]);
        }

        poly_2d = new_poly_2d;
        poly_3d = new_poly_3d;
    }

    (poly_2d, poly_3d)
}

/// Find the best bridge edge between an outer polygon and a hole.
/// Uses the rightmost-hole-point / closest-visible-outer-point technique.
///
/// For non-convex polygons (like L-shapes), the simple "closest point" approach
/// can produce bridge edges that cross through the concave part of the polygon,
/// creating self-intersecting merged polygons. This function verifies that the
/// bridge edge doesn't cross any polygon edges before accepting it.
fn find_bridge_edge(outer_2d: &[Point2d], hole_2d: &[Point2d]) -> BridgeResult {
    // Guard against empty inputs
    if hole_2d.is_empty() || outer_2d.is_empty() {
        return BridgeResult { outer_idx: 0, hole_idx: 0 };
    }
    // Find rightmost point of the hole
    let mut hole_idx = 0;
    let mut max_u = hole_2d[0].u;
    for (i, p) in hole_2d.iter().enumerate() {
        if p.u > max_u {
            max_u = p.u;
            hole_idx = i;
        }
    }

    let hole_pt = hole_2d[hole_idx];

    // Sort outer polygon vertices by distance to the rightmost hole point (closest first)
    let mut candidates: Vec<(usize, f64)> = outer_2d.iter().enumerate()
        .map(|(i, p)| {
            let dx = p.u - hole_pt.u;
            let dy = p.v - hole_pt.v;
            (i, dx * dx + dy * dy)
        })
        .collect();
    candidates.sort_by(|a, b| a.1.partial_cmp(&b.1).unwrap_or(std::cmp::Ordering::Equal));

    if candidates.is_empty() {
        return BridgeResult { outer_idx: 0, hole_idx };
    }

    // Try each candidate in order of distance — accept the first visible one
    let fallback_idx = candidates[0].0;
    let bridge = candidates.into_iter().find(|(outer_idx, _)| {
        let outer_pt = outer_2d[*outer_idx];
        is_bridge_visible(outer_2d, hole_pt, outer_pt, *outer_idx)
    });

    let outer_idx = bridge.map(|(idx, _)| idx).unwrap_or(fallback_idx);

    BridgeResult { outer_idx, hole_idx }
}

/// Check if a bridge edge from `hole_pt` to `outer_pt` (at `outer_idx`) is visible,
/// meaning it doesn't cross any edge of the outer polygon.
fn is_bridge_visible(
    outer_2d: &[Point2d],
    hole_pt: Point2d,
    outer_pt: Point2d,
    outer_idx: usize,
) -> bool {
    let n = outer_2d.len();

    // Check if the bridge edge intersects any edge of the outer polygon.
    // We skip the two edges adjacent to outer_idx since they share the endpoint.
    for i in 0..n {
        let j = (i + 1) % n;

        // Skip edges adjacent to the bridge endpoint
        if i == outer_idx || j == outer_idx {
            continue;
        }

        let a = outer_2d[i];
        let b = outer_2d[j];

        if segments_intersect(hole_pt, outer_pt, a, b) {
            return false;
        }
    }

    // Also check that the bridge edge doesn't go outside the polygon
    // by verifying the midpoint is inside the outer polygon
    let mid_u = (hole_pt.u + outer_pt.u) / 2.0;
    let mid_v = (hole_pt.v + outer_pt.v) / 2.0;
    let mid = Point2d::new(mid_u, mid_v);
    if !point_in_polygon_check(&mid, outer_2d) {
        return false;
    }

    true
}

/// Check if two line segments (p1→p2 and p3→p4) properly intersect.
/// Uses the orientation test approach.
fn segments_intersect(p1: Point2d, p2: Point2d, p3: Point2d, p4: Point2d) -> bool {
    let d1 = cross_2d(p3, p4, p1);
    let d2 = cross_2d(p3, p4, p2);
    let d3 = cross_2d(p1, p2, p3);
    let d4 = cross_2d(p1, p2, p4);

    if ((d1 > 0.0 && d2 < 0.0) || (d1 < 0.0 && d2 > 0.0))
        && ((d3 > 0.0 && d4 < 0.0) || (d3 < 0.0 && d4 > 0.0))
    {
        return true;
    }

    // Check collinear cases (degenerate — treat as non-intersecting for robustness)
    false
}

/// Cross product of vectors (p2-p1) and (p3-p1) in 2D.
fn cross_2d(p1: Point2d, p2: Point2d, p3: Point2d) -> f64 {
    (p2.u - p1.u) * (p3.v - p1.v) - (p2.v - p1.v) * (p3.u - p1.u)
}

/// Point-in-polygon test using ray casting for 2D points.
/// (Used by bridge edge visibility checking for hole merging)
fn point_in_polygon_check(point: &Point2d, polygon: &[Point2d]) -> bool {
    let n = polygon.len();
    if n < 3 {
        return false;
    }
    let mut inside = false;
    let mut j = n - 1;
    for i in 0..n {
        let yi = polygon[i].v;
        let yj = polygon[j].v;
        let xi = polygon[i].u;
        let xj = polygon[j].u;
        if ((yi > point.v) != (yj > point.v))
            && (point.u < (xj - xi) * (point.v - yi) / (yj - yi) + xi)
        {
            inside = !inside;
        }
        j = i;
    }
    inside
}

// ============================================================
// Unified ring-based surface triangulation
// ============================================================

/// Information about a single ring row in a ring-based surface.
struct RingRow {
    /// Base vertex index for this row.
    base_index: u32,
    /// Number of vertices in this row (1 for degenerate/pole rows, n_u for normal rows).
    vertex_count: usize,
}

/// Triangulate a ring-based surface using a unified algorithm.
///
/// Ring-based surfaces (cylinder, cone, sphere, torus) share a common
/// parameterization: u = angle around the axis, v = position along the axis.
/// This function generates vertices in rings (one per v-step) and connects
/// them with triangle strips, handling:
/// - Periodic u (seam closing when full_circle)
/// - Degenerate rows (cone apex, sphere poles with single vertex)
/// - Partial u/v ranges
fn triangulate_ring_surface(
    n_u: usize,
    n_v: usize,
    full_circle: bool,
    forward: bool,
    point_at: impl Fn(usize, usize) -> Point3d,       // (i_u, j_v) -> Point3d
    normal_at: impl Fn(usize, usize) -> Direction3d,   // (i_u, j_v) -> Direction3d
    is_degenerate_row: impl Fn(usize) -> bool,          // j_v -> is this row degenerate (1 vertex)?
) -> TriangleMesh {
    let mut mesh = TriangleMesh::new();

    // Generate vertices for each ring row
    let mut rows: Vec<RingRow> = Vec::with_capacity(n_v + 1);
    let mut total_vertices = 0u32;

    for j in 0..=n_v {
        if is_degenerate_row(j) {
            // Degenerate row — single vertex (pole or apex)
            let p = point_at(0, j);
            let n = normal_at(0, j);
            let idx = mesh.add_vertex(p);
            mesh.add_vertex_normal(idx, [n.x, n.y, n.z]);
            rows.push(RingRow { base_index: idx, vertex_count: 1 });
            total_vertices += 1;
        } else {
            // Normal ring row — n_u vertices
            let base = total_vertices;
            for i in 0..n_u {
                let p = point_at(i, j);
                let n = normal_at(i, j);
                let idx = mesh.add_vertex(p);
                mesh.add_vertex_normal(idx, [n.x, n.y, n.z]);
            }
            rows.push(RingRow { base_index: base, vertex_count: n_u });
            total_vertices += n_u as u32;
        }
    }

    // Generate triangle strips between adjacent rows
    for j in 0..n_v {
        let row = &rows[j];
        let next_row = &rows[j + 1];

        if next_row.vertex_count == 1 {
            // Next row is a single vertex (pole/apex) — fan triangulation
            let apex = next_row.base_index;
            let loop_count = if full_circle { row.vertex_count } else { row.vertex_count - 1 };
            for i in 0..loop_count {
                let i_next = (i + 1) % row.vertex_count;
                let v0 = row.base_index + i as u32;
                let v1 = row.base_index + i_next as u32;
                if v0 != v1 {
                    if forward {
                        mesh.add_triangle(v0, v1, apex);
                    } else {
                        mesh.add_triangle(v1, v0, apex);
                    }
                }
            }
        } else if row.vertex_count == 1 {
            // Current row is a single vertex (pole) — fan from pole
            let pole = row.base_index;
            let loop_count = if full_circle { next_row.vertex_count } else { next_row.vertex_count - 1 };
            for i in 0..loop_count {
                let i_next = (i + 1) % next_row.vertex_count;
                let v1 = next_row.base_index + i as u32;
                let v2 = next_row.base_index + i_next as u32;
                if v1 != v2 {
                    if forward {
                        mesh.add_triangle(pole, v1, v2);
                    } else {
                        mesh.add_triangle(pole, v2, v1);
                    }
                }
            }
        } else {
            // Both rows are normal rings — quad strip
            let loop_count = if full_circle { row.vertex_count } else { row.vertex_count - 1 };
            for i in 0..loop_count {
                let i_next = (i + 1) % row.vertex_count;
                let v0 = row.base_index + i as u32;
                let v1 = row.base_index + i_next as u32;
                let v2 = next_row.base_index + i_next as u32;
                let v3 = next_row.base_index + i as u32;
                if forward {
                    mesh.add_triangle(v0, v1, v2);
                    mesh.add_triangle(v0, v2, v3);
                } else {
                    mesh.add_triangle(v0, v2, v1);
                    mesh.add_triangle(v0, v3, v2);
                }
            }
        }
    }

    mesh
}

// ============================================================
// Curved surface triangulation — boundary-consistent
// ============================================================

/// Triangulate a cylinder face.
/// The boundary ring vertices are sampled from edge curves (ensuring consistency
/// with adjacent faces). Interior vertices are sampled from the parametric grid.
/// Top/bottom cap rings are snapped to edge curves when available.
///
/// A cylinder is periodic in u with period 2π. When the boundary doesn't
/// constrain the u direction (u_range < ~half period), we use the full
/// u range [0, 2π] — this handles the common case of a full cylinder
/// where the boundary edges are only the top/bottom circles and seam.
fn triangulate_cylinder_face(face: &StagedFace, cyl: &CylinderSurface, params: &TriangulationParams, cache: &EdgeDiscretizationCache) -> TriangleMesh {
    let surface = Surface::Cylinder(cyl.clone());

    // Use cached boundary collection WITH UVs for consistency.
    // This uses PCURVE-based UVs when available (more accurate than project_point)
    // and ensures UVs match the edge cache's pre-computed values.
    let (boundary_3d, boundary_uvs) = collect_face_boundary_with_uv_from_cache(face, cache, &surface);

    if boundary_3d.is_empty() {
        // No outer wire → try to recover boundary points directly from face.edges.
        //
        // This happens for `make_cylinder()`'s lateral face, which has
        // `edges = [bottom_circle, top_circle]` but `outer_wire = Wire::new(vec![])`.
        // Without this recovery, we'd fall through to `triangulate_cylinder_full`
        // which generates its OWN regular grid (n_u points uniformly spaced in u),
        // giving the lateral face a DIFFERENT number of ring vertices than the
        // adjacent cap faces (which use the edge cache's adaptively-sampled points).
        //
        // The mismatch (e.g. 6 lateral ring pts vs 19 cap ring pts at LOD 0.1)
        // produces a non-watertight mesh with ~50 boundary edges and a
        // "crumpled, inconsistent" appearance.
        //
        // By recovering the cached edge points here, we ensure the lateral face
        // SHARES its bottom/top ring vertices with the cap faces → watertight.
        let mut direct_boundary: Vec<Point3d> = Vec::new();
        for edge in &face.edges {
            if edge.degenerate { continue; }
            // Skip edges that are in inner_wires (holes) — they're not part of the outer boundary
            let is_hole_edge = face.inner_wires.iter().any(|w| {
                w.coedges.iter().any(|c| c.edge == edge.id)
            });
            if is_hole_edge { continue; }
            if let Some(disc) = cache.get(edge.id) {
                direct_boundary.extend(disc.points_3d.iter().cloned());
            }
        }
        if !direct_boundary.is_empty() {
            // Deduplicate consecutive coincident points (the edge cache may
            // store the seam point at both t=0 and t=2π for a closed circle).
            let adaptive_tol = cache.adaptive_tolerance().merge_tolerance();
            let mut dedup: Vec<Point3d> = Vec::with_capacity(direct_boundary.len());
            for p in &direct_boundary {
                if let Some(last) = dedup.last() {
                    if last.distance_to(p) <= adaptive_tol { continue; }
                }
                dedup.push(*p);
            }
            // Also drop last if it coincides with first (closed loop)
            if dedup.len() > 1 {
                if let Some(last) = dedup.last() {
                    if last.distance_to(&dedup[0]) <= adaptive_tol {
                        dedup.pop();
                    }
                }
            }
            if dedup.len() >= 6 {
                // Check if there are holes (from boolean operations)
                let (hole_polylines, hole_uvs) = collect_face_holes_with_uv_from_cache(face, cache, &surface);
                if !hole_polylines.is_empty() {
                    // Has holes — use general surface triangulation with holes
                    // Compute boundary UVs using PCurve from cache when available,
                    // otherwise project points onto cylinder UV
                    let boundary_uvs: Vec<Point2d> = dedup.iter()
                        .map(|p| {
                            let (u, v) = cyl.project_point(p);
                            Point2d::new(u, v)
                        })
                        .collect();
                    return crate::parametric_domain::triangulate_surface_consistent(
                        &surface,
                        &dedup,
                        &boundary_uvs,
                        &hole_polylines,
                        &hole_uvs,
                        face.forward,
                        params,
                    );
                }
                log::debug!(
                    "Cylinder face #{}: no outer_wire but {} edge points recovered from cache — using tube grid triangulation",
                    face.id, dedup.len()
                );
                return triangulate_cylinder_tube_from_boundary(cyl, params, &dedup, face.forward);
            }
        }
        // No edges at all — sample full cylinder from analytic surface
        return triangulate_cylinder_full(face, cyl, params);
    }

    // Detect "full U-period wrap" tube face and use grid triangulation for watertightness.
    if boundary_uvs.len() >= 4 && is_full_u_period_wrap(&boundary_uvs, 2.0 * PI) {
        let (hole_polylines, _hole_uvs) = collect_face_holes_with_uv_from_cache(face, cache, &surface);
        if hole_polylines.is_empty() {
            log::info!(
                "Cylinder face #{}: full U-period wrap detected ({} bnd pts, u-range≈2π) — using tube grid triangulation",
                face.id, boundary_3d.len()
            );
            return triangulate_cylinder_tube_from_boundary(cyl, params, &boundary_3d, face.forward);
        }
    }

    // Collect holes from inner loops — critical for faces with through-holes,
    // keyways, and other internal boundaries. Without holes, earcutr fills
    // the entire outer boundary, producing triangles where there should be voids.
    let (hole_polylines, hole_uvs) = collect_face_holes_with_uv_from_cache(face, cache, &surface);

    // Detect PARTIAL-wrap tube face: boundary has 2 arc edges (at v_min and
    // v_max) + 2 seam line edges (at u_start and u_end), covering <2π of
    // angular range. earcutr produces TWISTED triangles for these because
    // the UV polygon self-intersects when the top arc is parameterized to
    // go around the "long way" (e.g., from u=0 through u=3π/2 to u=π,
    // instead of the "short way" through u=π/2).
    //
    // Detection: no holes, both bottom_ring and top_ring have ≥3 points.
    // Triangulation: `triangulate_cylinder_tube_from_boundary` handles both
    // full and partial wrap (uses `is_full_wrap` to decide wrap-around).
    if hole_polylines.is_empty() && boundary_3d.len() >= 6 {
        let (v_min_pw, v_max_pw) = compute_axis_v_range_pts(&boundary_3d, &cyl.origin, &cyl.axis);
        if v_max_pw > v_min_pw {
            let dedup_tol = tube_ring_dedup_tol((v_max_pw - v_min_pw).abs() * 0.01 + 1e-12);
            let (bottom_ring, top_ring, _) = split_boundary_into_rings_with_u(
                &boundary_3d, &cyl.origin, &cyl.axis, &cyl.x_dir,
                v_min_pw, v_max_pw, dedup_tol,
            );
            if bottom_ring.len() >= 3 && top_ring.len() >= 3
                && !has_intermediate_v_ring(&boundary_3d, &cyl.origin, &cyl.axis, v_min_pw, v_max_pw)
            {
                log::info!(
                    "Cylinder face #{}: PARTIAL tube face detected ({} bottom + {} top ring points, {} bnd pts) — using tube grid triangulation",
                    face.id, bottom_ring.len(), top_ring.len(), boundary_3d.len()
                );
                return triangulate_cylinder_tube_from_boundary(cyl, params, &boundary_3d, face.forward);
            }
        }
    }

    crate::parametric_domain::triangulate_surface_consistent(
        &surface,
        &boundary_3d,
        &boundary_uvs,
        &hole_polylines,
        &hole_uvs,
        face.forward,
        params,
    )
}

/// Detect whether boundary UVs wrap around the full U period of a periodic surface.
///
/// A "full U-period wrap" face is one whose boundary traverses the entire U range
/// of the surface (e.g., a cylindrical tube face with bottom circle + top circle +
/// 2 seam edges at u=0 and u=2π). In UV space, the boundary's U span is close to
/// the U period (within 5% tolerance).
///
/// Such faces confuse earcutr because the boundary polygon "wraps around" the seam
/// — points near u=0 and u=2π are at the same 3D location but may have different
/// u values in UV. The earcutr triangulation collapses these into too few vertices.
///
/// For these faces, a dedicated grid triangulation (e.g., `triangulate_cylinder_tube`)
/// produces a proper watertight mesh.
fn is_full_u_period_wrap(boundary_uvs: &[draper_geometry::Point2d], u_period: f64) -> bool {
    if boundary_uvs.is_empty() || u_period <= 0.0 {
        return false;
    }
    // Normalize all u values to [0, u_period) first.
    let mut us: Vec<f64> = boundary_uvs.iter().map(|p| {
        let mut u = p.u % u_period;
        if u < 0.0 { u += u_period; }
        u
    }).collect();
    us.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));

    // The "wrapped range" is the total U span accounting for periodicity.
    // If the points wrap around, the largest gap between consecutive sorted
    // u values (including wrap from last to first+period) represents the
    // "missing" portion. The wrapped range is period - max_gap.
    let n = us.len();
    if n < 2 { return false; }
    let mut max_gap = 0.0f64;
    let mut second_max_gap = 0.0f64;
    for i in 0..n {
        let next = if i + 1 < n { us[i + 1] } else { us[0] + u_period };
        let gap = next - us[i];
        if gap > max_gap {
            second_max_gap = max_gap;
            max_gap = gap;
        } else if gap > second_max_gap {
            second_max_gap = gap;
        }
    }
    let wrapped_range = u_period - max_gap;
    // Full-range threshold: ≥90% of u_period. See
    // split_boundary_into_rings_with_u for the rationale.
    let is_full_range = wrapped_range >= u_period * 0.90;
    // Uniform-gap threshold using second-max gap as the arc-step reference.
    // See split_boundary_into_rings_with_u for the rationale.
    let seam_to_arc_ratio = if second_max_gap > 1e-9 { max_gap / second_max_gap } else { 1.0 };
    let is_uniform_gap = seam_to_arc_ratio <= 1.5;
    let is_full = is_full_range && is_uniform_gap;
    log::debug!(
        "is_full_u_period_wrap: n={}, u_period={:.4}, u_min={:.4}, u_max={:.4}, max_gap={:.4}, wrapped_range={:.4} ({:.1}% of period), is_full={}",
        n, u_period, us[0], us[n - 1], max_gap, wrapped_range,
        100.0 * wrapped_range / u_period, is_full
    );
    is_full
}

/// Triangulate a cylinder face whose boundary forms a closed tube
/// (bottom circle + top circle + 2 seam edges wrapping the full U period).
///
/// This produces a watertight grid mesh using the cylinder's analytic
/// surface. The v range is computed from the boundary 3D points (which
/// include the bottom and top circles at specific axis heights).
///
/// CRITICAL for watertightness AND correct visual geometry:
/// 1. The bottom and top ring vertices are taken DIRECTLY from the cached
///    boundary 3D points (shared with adjacent plane faces via the edge
///    cache), so the mesh has bit-identical vertices on shared edges.
/// 2. The intermediate grid rows are sampled at the SAME u angles as the
///    bottom ring (using `cyl.point_at(bottom_ring.u[i], v)`), NOT at
///    uniform `2π*i/n_u` spacing. This ensures each quad of the grid
///    connects vertices at matching angular positions, producing a clean
///    cylindrical tube instead of a "twisted/lobed" appearance.
///
/// Bug history: The previous implementation sorted the boundary ring by
/// `atan2` (which returns values in (-π, π]) and then sampled intermediate
/// rows at uniform `u = 2π*i/n_u` starting from u=0. The sorted ring's
/// first element was at angle ≈ -π (i.e., u ≈ π), while the intermediate
/// row's first element was at angle 0. This ~π angular offset caused every
/// triangle to span ~180° of the cylinder, producing the "twisted, lobed,
/// spiked" appearance reported by the user.
fn triangulate_cylinder_tube_from_boundary(
    cyl: &CylinderSurface,
    params: &TriangulationParams,
    boundary_3d: &[draper_geometry::Point3d],
    forward: bool,
) -> TriangleMesh {
    let mut mesh = TriangleMesh::new();

    // Compute v range from boundary 3D points projected onto cylinder axis.
    let mut v_min = f64::MAX;
    let mut v_max = f64::MIN;
    for p in boundary_3d {
        let v = (p.x - cyl.origin.x) * cyl.axis.x
              + (p.y - cyl.origin.y) * cyl.axis.y
              + (p.z - cyl.origin.z) * cyl.axis.z;
        v_min = v_min.min(v);
        v_max = v_max.max(v);
    }
    if v_min >= v_max {
        v_min = 0.0;
        v_max = 1.0;
    }

    // Split boundary into bottom/top rings, each as a sorted Vec<(u, Point3d)>
    // with u in [0, 2π) (full-wrap) or unwrapped to a continuous range
    // [u_start, u_end] (partial-wrap). `is_full_wrap` indicates which.
    // Dedup tolerance: s138 dedup-quantum (see tube_ring_dedup_tol) — the
    // legacy 1%-of-v-range tolerance ate fine rim chains (gear tip/root
    // arcs: chords 0.013..0.017 vs tol 0.04), breaking watertightness with
    // the neighbouring Plane faces.
    let dedup_tol = tube_ring_dedup_tol((v_max - v_min).abs() * 0.01 + 1e-12);
    let (bottom_ring, top_ring, is_full_wrap) = split_boundary_into_rings_with_u(
        boundary_3d, &cyl.origin, &cyl.axis, &cyl.x_dir, v_min, v_max, dedup_tol,
    );

    if bottom_ring.len() < 3 {
        // Not enough points for a proper ring — fall back to analytic full
        // triangulation. This should not happen for well-formed BREP solids
        // but is a safety net for degenerate inputs.
        log::warn!(
            "Cylinder tube face has only {} bottom ring points (need ≥3) — falling back to analytic full triangulation",
            bottom_ring.len()
        );
        return triangulate_cylinder_full_at_v_range(cyl, params, v_min, v_max, forward);
    }

    let n_u = bottom_ring.len();
    let bottom_u: Vec<f64> = bottom_ring.iter().map(|(u, _)| *u).collect();

    // Use cached top ring points when available (same count as bottom).
    // See cone tube function for full rationale.
    let use_cached_top = top_ring.len() == n_u;

    // Compute n_v from adaptive sampling (height direction only — u direction
    // is determined by the cached ring point count, not adaptive sampling).
    let n_v = if params.adaptive {
        crate::adaptive::required_samples(
            &Surface::Cylinder(cyl.clone()), 0.0, 2.0 * PI, v_min, v_max,
            params.max_deviation, params.detail_level,
        ).1.max(2)
    } else {
        params.height_samples.max(2)
    };

    // When using cached top ring points, ALWAYS force n_v=1.
    // See cone tube function for full rationale.
    let n_v = if use_cached_top && top_ring.len() == n_u {
        1
    } else {
        n_v
    };

    log::debug!(
        "Cylinder tube face: n_u={}, n_v={}, full_wrap={}, use_cached_top={}, v=[{:.3},{:.3}]",
        n_u, n_v, is_full_wrap, use_cached_top, v_min, v_max
    );

    // Generate vertices: n_v+1 rows × n_u columns.
    // - j=0 (bottom): use cached bottom_ring points (shared with bottom cap face).
    // - j=n_v (top): use cached top_ring points (if use_cached_top) — shared
    //   with top cap face. Otherwise, analytic cyl.point_at(bottom_u[i], v_max).
    // - 0 < j < n_v (intermediate): analytic cyl.point_at(bottom_u[i], v_j).
    //   Using bottom_u[i] (not uniform 2π*i/n_u) ensures each column of the
    //   grid is at a single angular position, producing clean rectangular
    //   quads faces instead of twisted/spiraling triangles.
    //
    // IMPORTANT: for partial-wrap faces, bottom_u[i] is in unwrapped range
    // [u_start, u_end] (possibly > 2π). cyl.point_at(u, v) is periodic in u,
    // so passing u > 2π is fine — it produces the same point as u mod 2π.
    for j in 0..=n_v {
        let v = v_min + (v_max - v_min) * j as f64 / n_v as f64;
        for i in 0..n_u {
            let u = bottom_u[i];
            let p = if j == 0 {
                bottom_ring[i].1
            } else if j == n_v && use_cached_top {
                top_ring[i].1
            } else {
                crate::edge_cache::deterministic_round_point(cyl.point_at(u, v))
            };
            let n = orient_normal(cyl.normal_at(u, v), forward);
            let idx = mesh.add_vertex(p);
            mesh.add_vertex_normal(idx, [n.x, n.y, n.z]);
        }
    }

    // Generate triangles.
    // v0 = (j, i), v1 = (j, i+1), v2 = (j+1, i+1), v3 = (j+1, i).
    // Forward winding: (v0,v1,v2)+(v0,v2,v3) → CCW from outside.
    //
    // For FULL-wrap: i_next = (i+1) % n_u (wrap around to close the tube).
    // Produces n_u quads per row.
    //
    // For PARTIAL-wrap: i_next = i+1, NO wrap (last column has no neighbor
    // to the right — that's where the seam line lives, shared with the
    // adjacent half-cylinder face). Produces n_u-1 quads per row.
    for j in 0..n_v {
        for i in 0..n_u {
            let i_next = if is_full_wrap {
                (i + 1) % n_u
            } else {
                if i + 1 >= n_u { continue; }
                i + 1
            };
            let v0 = (j * n_u + i) as u32;
            let v1 = (j * n_u + i_next) as u32;
            let v2 = ((j + 1) * n_u + i_next) as u32;
            let v3 = ((j + 1) * n_u + i) as u32;
            if forward {
                mesh.add_triangle(v0, v1, v2);
                mesh.add_triangle(v0, v2, v3);
            } else {
                mesh.add_triangle(v0, v2, v1);
                mesh.add_triangle(v0, v3, v2);
            }
        }
    }

    mesh
}

/// Split a closed-tube boundary 3D point list into two sorted rings:
/// bottom (v=v_min) and top (v=v_max), each as a `Vec<(u, Point3d)>`.
///
/// For each point we compute:
/// - `v` = projection onto the axis (used to classify into bottom/top ring).
/// - `u` = angular position around the axis, in `[0, 2π)`, measured CCW from
///   `x_dir`. This u is consistent with `Cylinder::point_at(u, v)` and
///   `Cone::point_at(u, v)` parameterizations, so points generated by
///   `surface.point_at(bottom_u[i], v)` align perfectly with `bottom_ring[i]`.
///
/// Each ring is sorted by u ascending in [0, 2π). Consecutive coincident
/// points (e.g., seam duplicates where the cache stores the same point at
/// both u=0 and u=2π) are removed, as is the wraparound duplicate (last
/// point coincident with first).
fn split_boundary_into_rings_with_u(
    boundary_3d: &[draper_geometry::Point3d],
    origin: &draper_geometry::Point3d,
    axis: &draper_geometry::Direction3d,
    x_dir: &draper_geometry::Direction3d,
    v_min: f64,
    v_max: f64,
    dedup_tol: f64,
) -> (
    Vec<(f64, draper_geometry::Point3d)>,
    Vec<(f64, draper_geometry::Point3d)>,
    bool,
) {
    let y_dir = axis.cross(x_dir);
    let v_tol = (v_max - v_min).abs() * 0.05 + 1e-9;

    let mut bottom: Vec<(f64, draper_geometry::Point3d)> = Vec::new();
    let mut top: Vec<(f64, draper_geometry::Point3d)> = Vec::new();

    for p in boundary_3d {
        let dx = p.x - origin.x;
        let dy = p.y - origin.y;
        let dz = p.z - origin.z;
        let v = dx * axis.x + dy * axis.y + dz * axis.z;
        let x_comp = dx * x_dir.x + dy * x_dir.y + dz * x_dir.z;
        let y_comp = dx * y_dir.x + dy * y_dir.y + dz * y_dir.z;
        // atan2 returns (-π, π]; rem_euclid(2π) maps to [0, 2π).
        let u = y_comp.atan2(x_comp).rem_euclid(2.0 * PI);

        if (v - v_min).abs() <= v_tol {
            bottom.push((u, *p));
        } else if (v - v_max).abs() <= v_tol {
            top.push((u, *p));
        }
        // else: point is at intermediate v (e.g. seam midpoint) — skip
    }

    // Sort by u ascending in [0, 2π).
    bottom.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
    top.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));

    // Remove consecutive coincident points (e.g., seam at u=0 and u=2π).
    let dedup_consecutive = |ring: &mut Vec<(f64, draper_geometry::Point3d)>| {
        if ring.len() < 2 {
            return;
        }
        let mut i = 1;
        while i < ring.len() {
            if ring[i - 1].1.distance_to(&ring[i].1) <= dedup_tol {
                ring.remove(i);
            } else {
                i += 1;
            }
        }
        // Also check wraparound: last vs first (closed loop)
        if ring.len() > 1 {
            if ring[0].1.distance_to(&ring[ring.len() - 1].1) <= dedup_tol {
                ring.pop();
            }
        }
    };
    dedup_consecutive(&mut bottom);
    dedup_consecutive(&mut top);

    // ============================================================
    // Detect full vs partial U-period wrap and unwrap u values.
    //
    // For a FULL-wrap face (boundary covers ≈2π of angular range), the
    // bottom_ring and top_ring points are roughly uniformly distributed
    // in [0, 2π). The largest gap between consecutive sorted u values
    // (including wraparound from last to first+2π) is small (≈2π/n_u).
    // We keep u values in [0, 2π) and use `(i+1) % n_u` for triangle
    // winding to close the loop.
    //
    // For a PARTIAL-wrap face (boundary covers <2π, e.g., a half-cylinder
    // face from a STEP file with 2 half-circle arcs + 2 seam lines), the
    // u values cluster in [u_start, u_end] with u_end - u_start < 2π. The
    // largest gap is the "missing" angular range = 2π - (u_end - u_start).
    //
    // For partial-wrap, we must UNWRAP u values to a continuous range
    // [u_start, u_end] (or [u_start, u_end + 2π] if the cluster wraps
    // around the u=0 seam). This is done by shifting points on the "low"
    // side of the largest gap by +2π, so all u values become monotonic.
    //
    // We then use `i+1` (no mod) for triangle winding, producing n_u-1
    // quads per row instead of n_u (no wraparound edge — that's where
    // the seam lines live).
    //
    // Threshold: full-wrap requires BOTH:
    //   (1) wrapped_range = 2π - max_gap >= 99% of 2π (covers ≈ entire period).
    //   (2) max_gap ≤ 2 × mean_gap (gap uniformity — partial-wrap has a
    //       distinctly larger seam gap than arc step gaps).
    //
    // The previous single-threshold `max_gap ≤ π/4 (45°)` was too loose for
    // 351°-wrap STEP faces with n_u=64: the seam gap ≈ 0.157 rad (9°) is
    // well below π/4, so the face was misclassified as full-wrap, causing
    // wrap-link triangles between the two seam endpoints across the missing
    // 9° gap — visible as twisted/spike artifacts on cone/cylinder lateral
    // faces (test/3.05.078.stp faces #78, #84 reported by user).
    // ============================================================
    let mut all_us: Vec<f64> = bottom.iter().map(|(u, _)| *u).collect();
    all_us.extend(top.iter().map(|(u, _)| *u));
    if all_us.is_empty() {
        return (bottom, top, false);
    }
    all_us.sort_by(|a, b| a.partial_cmp(&b).unwrap_or(std::cmp::Ordering::Equal));

    let n_all = all_us.len();
    let mut max_gap = 0.0f64;
    let mut second_max_gap = 0.0f64;
    let mut gap_idx = 0usize;
    for i in 0..n_all {
        let next = if i + 1 < n_all { all_us[i + 1] } else { all_us[0] + 2.0 * PI };
        let gap = next - all_us[i];
        if gap > max_gap {
            second_max_gap = max_gap;
            max_gap = gap;
            gap_idx = i;
        } else if gap > second_max_gap {
            second_max_gap = gap;
        }
    }
    let wrapped_range = 2.0 * PI - max_gap;
    // Full-range threshold: ≥90% of 2π. Lower than 99% because arc sampling
    // excludes the last point (sample_edge_points uses i in 0..n, so the
    // last sample is at i=n-1, not i=n). For a primitive cylinder with
    // n_u=19, the wrapped range is 18/19 × 2π ≈ 94.7%, which is below 99%
    // but above 90%.
    let is_full_range = wrapped_range >= 2.0 * PI * 0.90;
    // Uniform-gap threshold using SECOND-MAX gap as the "arc step" reference.
    // For full-wrap: max_gap ≈ second_max_gap (all gaps uniform), ratio ≈ 1.
    // For partial-wrap: max_gap is the seam gap, second_max_gap is the arc
    //   step. Seam gap > arc step, ratio > 1 (typically ≥1.5 for STEP files
    //   with partial-wrap faces like 351°-wrap cones).
    // We use ratio ≤ 1.5 as the full-wrap threshold.
    //
    // Why not use mean_gap? Because `all_us` contains BOTH bottom_ring and
    // top_ring u values, which may be duplicated (same u for both rings).
    // Duplicates make mean_gap smaller than the true arc step, inflating
    // max_gap / mean_gap ratio. Using second_max_gap avoids this — the
    // second-largest gap is the largest "non-seam" gap, which is the arc
    // step regardless of duplicates.
    let seam_to_arc_ratio = if second_max_gap > 1e-9 { max_gap / second_max_gap } else { 1.0 };
    let is_uniform_gap = seam_to_arc_ratio <= 1.5;
    let is_full_wrap = is_full_range && is_uniform_gap;
    log::debug!(
        "split_boundary wrap detection: n_all={}, gap_idx={}, max_gap={:.4}, second_max_gap={:.4}, ratio={:.2}, wrapped_range={:.4} ({:.1}%), is_full_range={}, is_uniform_gap={}, is_full_wrap={}",
        n_all, gap_idx, max_gap, second_max_gap, seam_to_arc_ratio,
        wrapped_range, 100.0 * wrapped_range / (2.0 * PI),
        is_full_range, is_uniform_gap, is_full_wrap
    );

    if !is_full_wrap {
        // Partial-wrap: unwrap u values to a continuous range.
        //
        // The largest gap is between `all_us[gap_idx]` and `all_us[gap_idx+1]`
        // (or between `all_us[n-1]` and `all_us[0]+2π` when `gap_idx == n-1`).
        //
        // Case A — gap in the MIDDLE (gap_idx < n_all-1):
        //   u values in [all_us[0], all_us[gap_idx]] are on the "low" side
        //   of the gap. Shift them by +2π so all u values become
        //   monotonically increasing in [all_us[gap_idx+1], all_us[gap_idx]+2π].
        //
        // Case B — gap at the END (gap_idx == n_all-1):
        //   u values are already sorted and continuous in
        //   [all_us[0], all_us[n_all-1]]. No unwrap needed.
        //   (Previous code incorrectly shifted ALL points by +2π here,
        //    producing a range like [0.083+2π, 6.283+2π] which broke
        //    triangulation for 351°-wrap cone faces.)
        if gap_idx < n_all - 1 {
            let u_threshold = all_us[gap_idx];
            for (u, _) in bottom.iter_mut() {
                if *u <= u_threshold {
                    *u += 2.0 * PI;
                }
            }
            for (u, _) in top.iter_mut() {
                if *u <= u_threshold {
                    *u += 2.0 * PI;
                }
            }
            // Re-sort by unwrapped u.
            bottom.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
            top.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
        }
    }

    (bottom, top, is_full_wrap)
}

/// Session-49: detect an INTERMEDIATE v-ring in the boundary of a
/// would-be "partial tube" face.
///
/// A genuine partial-tube face (2 arcs at v_min/v_max + 2 ruling lines)
/// has NO boundary points at intermediate v — the ruling lines are
/// straight and discretize to their 2 endpoints, which lie ON the rings.
/// But a stepped/L-shaped band (e.g. a fillet cylinder cut by a
/// chamfer-step: quarter-arc at v_max, ELLIPSE at v_min, a SECOND
/// quarter-arc at an intermediate v, and three ruling lines) ALSO
/// satisfies "bottom_ring ≥ 3 && top_ring ≥ 3" — the ring splitter
/// keeps only the points within v_tol of v_min/v_max and the tube-grid
/// triangulation silently DROPS the rest (observed at Zentralstaender
/// TRANSPORTROLLE #1092 faces #1831/#1834: 96 bnd pts → mesh covered
/// only the [~72°,90°] sector, 208 boundary edges at merged level).
///
/// Detection: cluster boundary points whose v is strictly between
/// v_min+v_tol and v_max−v_tol; if any v_tol-wide window holds ≥3
/// points, there is an intermediate ring (an arc at constant v) and the
/// face is NOT a simple tube → the caller must fall through to the
/// earcutr/consistent path which honours every boundary point.
///
/// Stray intermediate points from a curved seam edge (each at a distinct
/// v) do NOT trigger this: they never cluster 3-deep inside one window.
fn has_intermediate_v_ring(
    boundary_3d: &[draper_geometry::Point3d],
    origin: &draper_geometry::Point3d,
    axis: &draper_geometry::Direction3d,
    v_min: f64,
    v_max: f64,
) -> bool {
    // Same tolerance as split_boundary_into_rings_with_u (5% of v range).
    let v_tol = (v_max - v_min).abs() * 0.05 + 1e-9;
    let lo = v_min + v_tol;
    let hi = v_max - v_tol;
    if lo >= hi {
        return false;
    }
    let mut mids: Vec<f64> = Vec::new();
    for p in boundary_3d {
        let dx = p.x - origin.x;
        let dy = p.y - origin.y;
        let dz = p.z - origin.z;
        let v = dx * axis.x + dy * axis.y + dz * axis.z;
        if v > lo && v < hi {
            mids.push(v);
        }
    }
    if mids.len() < 3 {
        return false;
    }
    mids.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    // Sliding window of width v_tol: any 3+ points inside one window
    // means a constant-v arc lives at an intermediate height.
    let mut count = 1;
    for i in 1..mids.len() {
        if mids[i] - mids[i - count] <= v_tol {
            count += 1;
            if count >= 3 {
                return true;
            }
        } else {
            count = 1;
        }
    }
    false
}

/// s137-п.1: PARTIAL tube-grid gate — the two rings must carry the SAME
/// number of cached boundary vertices. The tube emitter's `use_cached_top`
/// path only reuses the cached top-ring chain when `top_ring.len() == n_u`
/// (n_u = bottom_ring.len()); with mismatched ring sizes it re-emits the
/// top row ANALYTICALLY at the bottom ring's angles, diverging from the
/// edge-cache chain the neighbouring face emits for the shared edge
/// (measured: Zentralstaender BREP#1086/#1088 cone "petal" faces at coarse
/// LOD — 5 bottom (the sagging B_SPLINE's v-min band) + 17 top (CIRCLE) —
/// 12 of 17 cached seam vertices dropped → 264 boundary edges; onset at
/// LOD 0.15 where the coarser contour no longer forms a detectable
/// intermediate v-ring). Routing mismatched-ring faces to the earcut path
/// (the same path they take at finer LOD, where has_intermediate_v_ring
/// already rejects them) keeps ALL cached boundary vertices — watertight
/// by construction, never-worse by the analytic row's guaranteed seam
/// divergence. Kill-switch DRAPPER_TUBE_RING_EQ=0 restores the legacy
/// behaviour.
fn tube_ring_sizes_compatible(bottom_len: usize, top_len: usize) -> bool {
    if bottom_len == top_len {
        return true;
    }
    let legacy = std::env::var("DRAPPER_TUBE_RING_EQ").as_deref() == Ok("0");
    if legacy {
        return true;
    }
    log::debug!(
        "tube ring size mismatch ({} bottom vs {} top) — routing to consistent earcut path",
        bottom_len,
        top_len
    );
    false
}

/// s138 (dedup-quantum): tolerance for the consecutive-point dedup in
/// tube ring construction (`split_boundary_into_rings_with_u` callers
/// and the cone wavy-rim apex fan).
///
/// The legacy tolerance — 1% of the face's v-range — was a COARSENESS
/// knob, not a duplicate detector: on faces whose cached rim chains are
/// finer than 1% of the face height it silently deleted real boundary
/// points. Measured (transmission_top REV_GEAR_C #26907, the GEAR
/// leaky-industrial band): the gear tip/root Cylinder faces share their
/// rim CIRCLE arcs with the Plane side faces; the cache chains hold 32
/// points per arc (chords 0.0127..0.0174) while the cylinder v-range
/// is 4.0 → legacy dedup_tol 0.04 deleted every 2nd..4th point (tube
/// rings emitted with 11/8 points instead of 32) → 21+ unmatched
/// Plane rim vertices per arc per rim — the 5-8k boundary-edge band per
/// gear BREP (26-28% of all edges), the largest remaining leaky class
/// (allfiles 24 ok / 3 leaky → s138: trans 12.47% → 3.78%, Vulcan
/// 6.08% → 4.16%, both flip ok).
///
/// The quantum default aligns the tube dedup with the contour collector
/// (`collect_face_boundary_with_uv_from_cache`): both remove exactly the
/// same true-duplicate class (closed-curve seam endpoints, cache
/// junction vertices — coincident within `ToleranceContext::default()
/// .coincidence_tolerance()`), so the tube rings keep every boundary
/// point the collector kept → bit-identical rims with the neighbouring
/// faces → watertight by construction. Never-worse by the same
/// argument: a ring can only gain real points relative to legacy, never
/// lose them.
///
/// Kill-switch: `DRAPPER_TUBE_RING_DEDUP_LEGACY=1` restores the legacy
/// v-range-proportional tolerance bit-exactly (each call site passes
/// its original formula verbatim).
fn tube_ring_dedup_tol(legacy_tol: f64) -> f64 {
    let legacy = std::env::var("DRAPPER_TUBE_RING_DEDUP_LEGACY").as_deref() == Ok("1");
    if legacy {
        legacy_tol
    } else {
        draper_geometry::ToleranceContext::default().coincidence_tolerance()
    }
}

/// Detect a WAVY (scalloped) full-u-wrap rim: the boundary oscillates in
/// v around the whole period instead of forming two constant-v rings.
///
/// Session-63 (Zentralstaender cone #1736): the scalloped 6-B-spline rim
/// has smooth flanks whose consecutive points differ in v by ~v_tol, so
/// `has_intermediate_v_ring` (which looks for ≥3 points inside ONE v_tol
/// window — a flat constant-v arc) never fires. The discriminator that
/// actually separates a wavy rim from a legitimate tube-with-seams face
/// is the ANGULAR SPREAD of the mid-v points: a wavy rim's flanks cover
/// the whole period (points in most 10° bins), while seam-line midpoints
/// cluster at a couple of angular positions.
///
/// Returns true when ≥6 mid-v points occupy ≥half of the 36 angular bins.
fn wavy_full_wrap_rim(
    boundary_3d: &[draper_geometry::Point3d],
    origin: &draper_geometry::Point3d,
    axis: &draper_geometry::Direction3d,
    x_dir: &draper_geometry::Direction3d,
    v_min: f64,
    v_max: f64,
) -> bool {
    let v_tol = (v_max - v_min).abs() * 0.05 + 1e-9;
    let lo = v_min + v_tol;
    let hi = v_max - v_tol;
    if lo >= hi {
        return false;
    }
    let y_dir = axis.cross(x_dir);
    const N_BINS: usize = 36;
    let mut bins = [false; N_BINS];
    let mut n_mid = 0usize;
    for p in boundary_3d {
        let dx = p.x - origin.x;
        let dy = p.y - origin.y;
        let dz = p.z - origin.z;
        let v = dx * axis.x + dy * axis.y + dz * axis.z;
        if v > lo && v < hi {
            n_mid += 1;
            let x_comp = dx * x_dir.x + dy * x_dir.y + dz * x_dir.z;
            let y_comp = dx * y_dir.x + dy * y_dir.y + dz * y_dir.z;
            let u = y_comp.atan2(x_comp).rem_euclid(2.0 * PI);
            let b = (u / (2.0 * PI / N_BINS as f64)) as usize % N_BINS;
            bins[b] = true;
        }
    }
    if n_mid < 6 {
        return false;
    }
    let occupied = bins.iter().filter(|b| **b).count();
    occupied >= N_BINS / 2
}

/// Analytic fallback: triangulate a full cylinder between v_min and v_max
/// using a uniform `2π*i/n_u` angular grid. Used when `triangulate_cylinder_tube_from_boundary`
/// can't recover enough cached boundary points (e.g., degenerate input).
///
/// `n_u` is chosen as `max(params.angular_samples, 8)`; `n_v` is chosen as
/// `max(params.height_samples, 2)` or the adaptive sample count.
fn triangulate_cylinder_full_at_v_range(
    cyl: &CylinderSurface,
    params: &TriangulationParams,
    v_min: f64,
    v_max: f64,
    forward: bool,
) -> TriangleMesh {
    let mut mesh = TriangleMesh::new();
    let (n_u, n_v) = if params.adaptive {
        crate::adaptive::required_samples(
            &Surface::Cylinder(cyl.clone()), 0.0, 2.0 * PI, v_min, v_max,
            params.max_deviation, params.detail_level,
        )
    } else {
        (params.angular_samples.max(8), params.height_samples.max(2))
    };

    for j in 0..=n_v {
        for i in 0..n_u {
            let u = 2.0 * PI * i as f64 / n_u as f64;
            let v = v_min + (v_max - v_min) * j as f64 / n_v as f64;
            let p = crate::edge_cache::deterministic_round_point(cyl.point_at(u, v));
            let n = orient_normal(cyl.normal_at(u, v), forward);
            let idx = mesh.add_vertex(p);
            mesh.add_vertex_normal(idx, [n.x, n.y, n.z]);
        }
    }
    for j in 0..n_v {
        for i in 0..n_u {
            let i_next = (i + 1) % n_u;
            let v0 = (j * n_u + i) as u32;
            let v1 = (j * n_u + i_next) as u32;
            let v2 = ((j + 1) * n_u + i_next) as u32;
            let v3 = ((j + 1) * n_u + i) as u32;
            if forward {
                mesh.add_triangle(v0, v1, v2);
                mesh.add_triangle(v0, v2, v3);
            } else {
                mesh.add_triangle(v0, v2, v1);
                mesh.add_triangle(v0, v3, v2);
            }
        }
    }
    mesh
}

/// Negate a surface normal for `forward:false` faces (Bug B fix — 8.2.1/8.2.2).
/// For `forward:false`, the geometric outward normal must be flipped so it
/// points inward (toward the solid), matching the inverted triangle winding.
#[inline]
fn orient_normal(n: Direction3d, forward: bool) -> Direction3d {
    if forward {
        n
    } else {
        Direction3d::new(-n.x, -n.y, -n.z).unwrap_or(n)
    }
}

/// Triangulate a cone face whose boundary is a single full-u-wrap WAVY
/// (non-constant-v) rim and whose region extends to the apex.
///
/// Session-63 root cause (Zentralstaender BNO #1086/#1088, cone face
/// #1736): the scalloped 6-B-spline rim (6 corners at v_max + 6 valleys
/// at v_min, all wrapping the full u-period) was routed to
/// `triangulate_cone_tube_from_boundary`, which (a) built a band between
/// the valley and corner v-levels only, leaving the whole apex region
/// below the valleys uncovered (the face's VERTEX_LOOP apex bound marks
/// the region as rim→apex); (b) kept only the valley-bottom points as
/// the boundary row and synthesized an ANALYTIC top ring at v_max — no
/// neighbor has geometry there, so it became 72 orphan boundary edges;
/// (c) dropped the rim flank points, so the adjacent planar faces'
/// cached rims only stitched at the valley points (42 unmatched rim
/// points per neighbor face).
///
/// Geometry: a single star-shaped u-wrapping loop on a cone bounds
/// exactly the rim→apex region (the alternative is unbounded). We keep
/// EVERY cached boundary point as the rim row (watertight with
/// neighbors by construction), emit intermediate analytic rows along
/// each rim point's generator (constant-u lines are straight on a
/// cone), and collapse row 0 to the single apex vertex — the same
/// row/triangle layout as the `apex_at_bottom` case of the tube
/// builder, generalized to a wavy rim.
///
/// Returns an EMPTY mesh when the boundary does not qualify (caller
/// falls back to the tube path).
fn triangulate_cone_wavy_rim_to_apex(
    cone: &ConeSurface,
    params: &TriangulationParams,
    boundary_3d: &[draper_geometry::Point3d],
    forward: bool,
) -> TriangleMesh {
    let mut mesh = TriangleMesh::new();
    let apex_v = cone.apex_v();
    if !apex_v.is_finite() {
        return mesh; // ha≈0 (cylinder-like) — no apex
    }

    // Project boundary onto (u, v) — same convention as
    // split_boundary_into_rings_with_u.
    let y_dir = cone.axis.cross(&cone.x_dir);
    let mut ring: Vec<(f64, f64, draper_geometry::Point3d)> = Vec::with_capacity(boundary_3d.len());
    for p in boundary_3d {
        let dx = p.x - cone.origin.x;
        let dy = p.y - cone.origin.y;
        let dz = p.z - cone.origin.z;
        let v = dx * cone.axis.x + dy * cone.axis.y + dz * cone.axis.z;
        let x_comp = dx * cone.x_dir.x + dy * cone.x_dir.y + dz * cone.x_dir.z;
        let y_comp = dx * y_dir.x + dy * y_dir.y + dz * y_dir.z;
        let u = y_comp.atan2(x_comp).rem_euclid(2.0 * PI);
        ring.push((u, v, *p));
    }
    if ring.len() < 6 {
        return mesh;
    }
    let v_max_b = ring.iter().fold(f64::MIN, |m, r| m.max(r.1));
    let v_min_b = ring.iter().fold(f64::MAX, |m, r| m.min(r.1));
    if v_max_b <= v_min_b {
        return mesh; // constant-v rim — not wavy
    }
    // Apex must lie strictly below the whole rim (region = rim→apex).
    let apex_eps = (v_max_b - apex_v).abs() * 1e-9 + 1e-12;
    if apex_v > v_min_b - apex_eps {
        return mesh;
    }

    // Sort by u ascending, then dedup by 3D position (adjacent B-spline
    // edges share their corner vertices → duplicates in the cache).
    ring.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
    let dedup_tol = tube_ring_dedup_tol((v_max_b - v_min_b).abs() * 0.01 + 1e-12);
    let mut rim: Vec<(f64, f64, draper_geometry::Point3d)> = Vec::with_capacity(ring.len());
    for r in ring {
        if let Some(last) = rim.last() {
            if last.2.distance_to(&r.2) <= dedup_tol {
                continue;
            }
        }
        rim.push(r);
    }
    if rim.len() > 1 && rim[0].2.distance_to(&rim[rim.len() - 1].2) <= dedup_tol {
        rim.pop();
    }
    let n_u = rim.len();
    if n_u < 6 {
        return mesh;
    }

    // Star-shape / full-coverage guards:
    // (a) max angular gap between consecutive rim points < π/2 (a dense
    //     full-period rim; a big gap means a partial wrap — the apex-fan
    //     would be wrong there);
    // (b) no two rim points at (nearly) the same u with very different v
    //     (non-star-shaped rim — sorting by u would zigzag).
    let v_range = v_max_b - v_min_b;
    for i in 0..n_u {
        let j = (i + 1) % n_u;
        let du = if j == 0 {
            rim[0].0 + 2.0 * PI - rim[i].0
        } else {
            rim[j].0 - rim[i].0
        };
        if du > PI / 2.0 {
            return mesh;
        }
        if du <= 1e-9 && (rim[j].1 - rim[i].1).abs() > v_range * 0.05 {
            return mesh;
        }
    }

    // Row count: apex (j=0) → rim (j=n_v).
    let n_v = if params.adaptive {
        crate::adaptive::required_samples(
            &Surface::Cone(cone.clone()),
            0.0,
            2.0 * PI,
            apex_v,
            v_max_b,
            params.max_deviation,
            params.detail_level,
        )
        .1
        .max(2)
    } else {
        params.height_samples.max(2)
    };

    let mut row_vertex_offset: Vec<u32> = Vec::with_capacity(n_v + 1);
    let mut row_vertex_count: Vec<usize> = Vec::with_capacity(n_v + 1);

    // Row 0: the apex (single vertex).
    {
        let p = cone.point_at(0.0, apex_v);
        let n = orient_normal(cone.normal_at(0.0, apex_v), forward);
        let idx = mesh.add_vertex(p);
        mesh.add_vertex_normal(idx, [n.x, n.y, n.z]);
        row_vertex_offset.push(idx);
        row_vertex_count.push(1);
    }
    // Rows 1..n_v: along each rim point's generator; row n_v uses the
    // CACHED rim points bit-exactly (watertight with adjacent faces).
    let mut total_vertices = 1u32;
    for j in 1..=n_v {
        let t = j as f64 / n_v as f64;
        let base = total_vertices;
        row_vertex_offset.push(base);
        row_vertex_count.push(n_u);
        for i in 0..n_u {
            let (u_i, v_i, p_i) = &rim[i];
            let v_ij = apex_v + (v_i - apex_v) * t;
            let p = if j == n_v {
                *p_i
            } else {
                crate::edge_cache::deterministic_round_point(cone.point_at(*u_i, v_ij))
            };
            let n = orient_normal(cone.normal_at(*u_i, v_ij), forward);
            let idx = mesh.add_vertex(p);
            mesh.add_vertex_normal(idx, [n.x, n.y, n.z]);
        }
        total_vertices += n_u as u32;
    }

    // Triangles — identical winding to the tube builder's apex_at_bottom
    // case: apex fan to row 1, quads with u-wrap between higher rows.
    for j in 0..n_v {
        let row_count = row_vertex_count[j];
        let next_row_count = row_vertex_count[j + 1];
        let row_base = row_vertex_offset[j];
        let next_row_base = row_vertex_offset[j + 1];
        if row_count == 1 {
            for i in 0..next_row_count {
                let i_next = (i + 1) % next_row_count;
                let v0 = next_row_base + i as u32;
                let v1 = next_row_base + i_next as u32;
                if forward {
                    mesh.add_triangle(row_base, v0, v1);
                } else {
                    mesh.add_triangle(row_base, v1, v0);
                }
            }
        } else {
            for i in 0..row_count {
                let i_next = (i + 1) % row_count;
                let v0 = row_base + i as u32;
                let v1 = row_base + i_next as u32;
                let v2 = next_row_base + i_next as u32;
                let v3 = next_row_base + i as u32;
                if forward {
                    mesh.add_triangle(v0, v1, v2);
                    mesh.add_triangle(v0, v2, v3);
                } else {
                    mesh.add_triangle(v0, v2, v1);
                    mesh.add_triangle(v0, v3, v2);
                }
            }
        }
    }

    log::debug!(
        "Cone wavy-rim→apex: n_u={}, n_v={}, rim v=[{:.4},{:.4}], apex_v={:.4}",
        n_u, n_v, v_min_b, v_max_b, apex_v
    );
    mesh
}

/// Triangulate a cone face whose boundary forms a closed tube
/// (bottom circle + top circle/apex + 2 seam edges wrapping the full U period).
///
/// Same angular-alignment fix as `triangulate_cylinder_tube_from_boundary`:
/// intermediate grid rows are sampled at the bottom ring's actual u angles
/// (not uniform 2π*i/n_u), so each column of the grid is at a single angular
/// position. This avoids the "twisted/lobed" bug.
///
/// Apex degeneracy: when v_max reaches the cone's apex height, the top row
/// collapses to a single apex vertex (since `cone.point_at(u, apex_v)` is
/// the apex point for any u). Triangles connecting the bottom row to the
/// apex row are fan-triangulated.
fn triangulate_cone_tube_from_boundary(
    cone: &ConeSurface,
    params: &TriangulationParams,
    boundary_3d: &[draper_geometry::Point3d],
    forward: bool,
) -> TriangleMesh {
    let mut mesh = TriangleMesh::new();

    // Compute v range from boundary 3D points projected onto cone axis.
    let mut v_min = f64::MAX;
    let mut v_max = f64::MIN;
    for p in boundary_3d {
        let v = (p.x - cone.origin.x) * cone.axis.x
              + (p.y - cone.origin.y) * cone.axis.y
              + (p.z - cone.origin.z) * cone.axis.z;
        v_min = v_min.min(v);
        v_max = v_max.max(v);
    }
    if v_min >= v_max {
        // All boundary points at the same v — use the full cone range.
        // With STEP parameterization, apex is at v_apex = -radius/tan(ha).
        // For a standard cone tube from base (v=0) to apex (v=apex_v):
        let apex_v = cone.apex_v();
        if cone.expanding {
            v_min = 0.0;
            v_max = cone.height().min(100.0);
        } else {
            v_min = apex_v;
            v_max = 0.0;
        }
    }

    // Clamp v range to exclude the apex (where radius = 0).
    // With STEP parameterization (r = radius + v*tan(ha)), the apex is at
    // v_apex = -radius/tan(ha) (negative for standard cones). Clamp v_min
    // to not go past the apex. For expanding cones, apex is at v=0.
    let apex_v = cone.apex_v();
    if !cone.expanding && apex_v.is_finite() {
        v_min = v_min.max(apex_v);
    }
    let top_row_at_apex = !cone.expanding && apex_v.is_finite() && (v_min - apex_v).abs() < apex_v.abs() * 0.01 + 1e-6;

    // Split boundary into bottom/top rings, each as a sorted Vec<(u, Point3d)>
    // with u in [0, 2π) (full-wrap) or unwrapped to a continuous range
    // [u_start, u_end] (partial-wrap). `is_full_wrap` indicates which.
    // Dedup tolerance: s138 dedup-quantum (see tube_ring_dedup_tol) — the
    // legacy 1%-of-v-range tolerance ate fine rim chains (gear tip/root
    // arcs: chords 0.013..0.017 vs tol 0.04), breaking watertightness with
    // the neighbouring Plane faces.
    let dedup_tol = tube_ring_dedup_tol((v_max - v_min).abs() * 0.01 + 1e-12);
    let (bottom_ring, top_ring, is_full_wrap) = split_boundary_into_rings_with_u(
        boundary_3d, &cone.origin, &cone.axis, &cone.x_dir, v_min, v_max, dedup_tol,
    );

    // When bottom ring is empty but top ring has points (boundary is at v_max,
    // apex is at v_min), swap the direction so the boundary ring becomes the
    // "bottom" and the apex is at the "top" of the iteration.
    let (effective_bottom, effective_top, _effective_v_min, _effective_v_max, _swapped) =
        if bottom_ring.len() < 3 && top_ring.len() >= 3 {
            // Boundary points are at v_max (top), apex at v_min (bottom).
            // Swap: use top_ring as bottom, generate toward apex at v_min.
            (top_ring.clone(), bottom_ring.clone(), v_min, v_max, true)
        } else {
            (bottom_ring.clone(), top_ring.clone(), v_min, v_max, false)
        };

    if effective_bottom.len() < 3 {
        log::warn!(
            "Cone tube face has only {} ring points (need ≥3) — falling back to analytic full triangulation",
            effective_bottom.len()
        );
        return triangulate_cone_full_at_v_range(cone, params, v_min, v_max, forward);
    }

    let n_u = effective_bottom.len();
    let bottom_u: Vec<f64> = effective_bottom.iter().map(|(u, _)| *u).collect();

    // Use cached top ring points when available (same count as bottom).
    // When the two rings have different angular samplings (different CIRCLE
    // entities with different radii), this produces slightly non-rectangular
    // quads, but the vertices match the edge cache → watertight by construction.
    // The alternative (interpolating top ring to bottom ring's angles) would
    // produce rectangular quads but break watertightness (interpolated points
    // don't match edge cache points).
    let use_cached_top = !top_row_at_apex && effective_top.len() == n_u;

    // Compute n_v from adaptive sampling (height direction only).
    let n_v = if params.adaptive {
        crate::adaptive::required_samples(
            &Surface::Cone(cone.clone()), 0.0, 2.0 * PI, v_min, v_max,
            params.max_deviation, params.detail_level,
        ).1.max(2)
    } else {
        params.height_samples.max(2)
    };

    // When using cached top ring points, ALWAYS force n_v=1 (only 2 rows:
    // bottom and top, no intermediate analytic row).
    //
    // For cone/cylinder surfaces, the axial direction is straight (zero chord
    // error), so n_v=1 is always sufficient — there's no geometric benefit
    // from intermediate rows. Using n_v=1 produces cleaner triangulation
    // that matches what other CAD applications produce: each quad connects
    // a bottom ring vertex directly to the top ring vertex at the same
    // angular position, creating a clean developable surface.
    //
    // Using n_v>1 adds an analytic middle row that creates extra facets
    // visible as a "band" on the cone surface.
    let n_v = if use_cached_top && !top_row_at_apex && effective_top.len() == n_u {
        1
    } else {
        n_v
    };

    log::debug!(
        "Cone tube face: n_u={}, n_v={}, full_wrap={}, apex={}, use_cached_top={}, v=[{:.3},{:.3}]",
        n_u, n_v, is_full_wrap, top_row_at_apex, use_cached_top, v_min, v_max
    );

    // Generate vertex grid with apex degeneracy handling.
    // - j=0 (bottom): use cached bottom_ring points (shared with bottom cap face).
    // - If apex is at v_min (j=0): single apex vertex at row 0.
    // - j=n_v (top, if apex at v_max): single apex vertex.
    // - j=n_v (top, if not apex & use_cached_top): cached top_ring points.
    // - j=n_v (top, if not apex & !use_cached_top): analytic cone.point_at(bottom_u[i], v_max).
    // - 0 < j < n_v (intermediate): analytic cone.point_at(bottom_u[i], v_j).
    
    // Determine which row the apex is at (if any)
    let apex_at_bottom = top_row_at_apex && apex_v <= v_min;
    let apex_at_top = top_row_at_apex && apex_v >= v_max;
    
    let mut row_vertex_offset: Vec<u32> = Vec::with_capacity(n_v + 1);
    let mut row_vertex_count: Vec<usize> = Vec::with_capacity(n_v + 1);
    let mut total_vertices = 0u32;

    for j in 0..=n_v {
        let v = v_min + (v_max - v_min) * j as f64 / n_v as f64;

        if (apex_at_bottom && j == 0) || (apex_at_top && j == n_v) {
            // Apex row — single vertex (all u values map to the apex point).
            let p = cone.point_at(0.0, apex_v);
            let n = orient_normal(cone.normal_at(0.0, apex_v), forward);
            let idx = mesh.add_vertex(p);
            mesh.add_vertex_normal(idx, [n.x, n.y, n.z]);
            row_vertex_offset.push(idx);
            row_vertex_count.push(1);
            total_vertices += 1;
        } else {
            let base = total_vertices;
            row_vertex_offset.push(base);
            row_vertex_count.push(n_u);
            for i in 0..n_u {
                let u = bottom_u[i];
                // Determine which row this is and use cached points when
                // available. CRITICAL for watertightness: the boundary row
                // (the row that coincides with a face edge) MUST use cached
                // points so it matches the adjacent cap face's ring vertices.
                //
                // - j==0 && !apex_at_bottom: bottom row, use cached bottom ring
                // - j==n_v && !apex_at_top: top row
                //   * If apex_at_bottom: the boundary ring is at the top
                //     (effective_bottom after swap holds the cached points).
                //     Use effective_bottom[i].1 — NOT analytic, otherwise
                //     the cap face's ring vertices won't match.
                //   * If use_cached_top: effective_top holds cached top ring
                //   * Otherwise: analytic (no cached top ring available)
                // - Intermediate rows: analytic (cone.point_at)
                let p = if j == 0 && !apex_at_bottom {
                    effective_bottom[i].1
                } else if j == n_v && !apex_at_top {
                    if apex_at_bottom {
                        // Boundary ring at top (apex is at bottom) — use
                        // the cached boundary points from effective_bottom.
                        effective_bottom[i].1
                    } else if use_cached_top {
                        effective_top[i].1
                    } else {
                        crate::edge_cache::deterministic_round_point(cone.point_at(u, v))
                    }
                } else {
                    crate::edge_cache::deterministic_round_point(cone.point_at(u, v))
                };
                let n = orient_normal(cone.normal_at(u, v), forward);
                let idx = mesh.add_vertex(p);
                mesh.add_vertex_normal(idx, [n.x, n.y, n.z]);
            }
            total_vertices += n_u as u32;
        }
    }

    // Generate triangles.
    // Apex row fans from the adjacent ring; other rows use standard quad split.
    //
    // For FULL-wrap: i_next = (i+1) % row_count (wrap around).
    // For PARTIAL-wrap: i_next = i+1, NO wrap (last column has no right
    // neighbor — that's where the seam line lives).
    for j in 0..n_v {
        let j_next = j + 1;
        let row_count = row_vertex_count[j];
        let next_row_count = row_vertex_count[j_next];
        let row_base = row_vertex_offset[j];
        let next_row_base = row_vertex_offset[j_next];

        if row_count == 1 {
            // Current row is apex — fan from apex to next row ring.
            let apex = row_base;
            for i in 0..next_row_count {
                let i_next = if is_full_wrap {
                    (i + 1) % next_row_count
                } else {
                    if i + 1 >= next_row_count { continue; }
                    i + 1
                };
                let v0 = next_row_base + i as u32;
                let v1 = next_row_base + i_next as u32;
                if forward {
                    mesh.add_triangle(apex, v0, v1);
                } else {
                    mesh.add_triangle(apex, v1, v0);
                }
            }
        } else if next_row_count == 1 {
            // Next row is apex — fan from current row ring to apex.
            let apex = next_row_base;
            for i in 0..row_count {
                let i_next = if is_full_wrap {
                    (i + 1) % row_count
                } else {
                    if i + 1 >= row_count { continue; }
                    i + 1
                };
                let v0 = row_base + i as u32;
                let v1 = row_base + i_next as u32;
                if forward {
                    mesh.add_triangle(v0, v1, apex);
                } else {
                    mesh.add_triangle(v0, apex, v1);
                }
            }
        } else {
            for i in 0..row_count {
                let i_next = if is_full_wrap {
                    (i + 1) % row_count
                } else {
                    if i + 1 >= row_count { continue; }
                    i + 1
                };
                let v0 = row_base + i as u32;
                let v1 = row_base + i_next as u32;
                let v2 = next_row_base + i_next as u32;
                let v3 = next_row_base + i as u32;
                if forward {
                    mesh.add_triangle(v0, v1, v2);
                    mesh.add_triangle(v0, v2, v3);
                } else {
                    mesh.add_triangle(v0, v2, v1);
                    mesh.add_triangle(v0, v3, v2);
                }
            }
        }
    }

    // Weld seam vertices: on a periodic cone (u range = 2π), the first and
    // last vertices in each ring are at the same 3D position (u=0 and u=2π
    // map to the same point). Without welding, they appear as separate
    // vertices → boundary edges where there should be interior edges.
    //
    // We detect seam vertices as those that are within merge_tolerance of
    // each other AND have the same v (i.e., same ring). The tolerance is
    // derived from the cone's height to be scale-independent.
    weld_cone_seam_vertices(&mut mesh, cone, v_min, v_max);

    mesh
}

/// Weld seam vertices on a periodic cone mesh.
///
/// On a cone with full u-period (2π), the first and last vertex in each
/// ring are at the same 3D position (u=0 and u=2π map to the same point).
/// Without welding, they appear as separate vertices → boundary edges.
///
/// This function identifies duplicate vertices within `tolerance` and
/// merges them by remapping triangle indices.
fn weld_cone_seam_vertices(
    mesh: &mut TriangleMesh,
    cone: &ConeSurface,
    v_min: f64,
    v_max: f64,
) {
    if mesh.vertices.len() < 2 {
        return;
    }
    // Tolerance: 0.01% of the cone's height, with a minimum of 1e-9.
    let height = (v_max - v_min).abs();
    let tolerance = (height * 1e-4).max(1e-9);
    let tol_sq = tolerance * tolerance;

    // Build a vertex merge map: for each vertex, find any earlier vertex
    // that is within tolerance and remap to it.
    let n = mesh.vertices.len();
    let mut remap: Vec<u32> = (0..n as u32).collect();
    for i in 1..n {
        let pi = &mesh.vertices[i];
        for j in 0..i {
            // Skip if j was already remapped to something else.
            let j_target = remap[j] as usize;
            if j_target != j {
                continue;
            }
            let pj = &mesh.vertices[j];
            let dx = pi.x - pj.x;
            let dy = pi.y - pj.y;
            let dz = pi.z - pj.z;
            let dist_sq = dx * dx + dy * dy + dz * dz;
            if dist_sq < tol_sq {
                remap[i] = j as u32;
                break;
            }
        }
    }

    // Check if any remapping is needed.
    let needs_remap = remap.iter().enumerate().any(|(i, &r)| r != i as u32);
    if !needs_remap {
        return;
    }

    // Apply remapping to triangles.
    for tri in &mut mesh.triangles {
        tri[0] = remap[tri[0] as usize];
        tri[1] = remap[tri[1] as usize];
        tri[2] = remap[tri[2] as usize];
    }

    // Compact vertices: keep only those that are still referenced.
    let mut used = vec![false; n];
    for tri in &mesh.triangles {
        used[tri[0] as usize] = true;
        used[tri[1] as usize] = true;
        used[tri[2] as usize] = true;
    }
    let mut new_vertices = Vec::new();
    let mut old_to_new: Vec<u32> = vec![0; n];
    for (i, &u) in used.iter().enumerate() {
        if u {
            old_to_new[i] = new_vertices.len() as u32;
            new_vertices.push(mesh.vertices[i]);
        }
    }
    for tri in &mut mesh.triangles {
        tri[0] = old_to_new[tri[0] as usize];
        tri[1] = old_to_new[tri[1] as usize];
        tri[2] = old_to_new[tri[2] as usize];
    }
    let removed = n - new_vertices.len();
    if removed > 0 {
        mesh.vertices = new_vertices;
        log::debug!(
            "weld_cone_seam_vertices: welded {} duplicate vertices (cone height={:.4}, tol={:.2e})",
            removed, height, tolerance,
        );
    }
    let _ = cone; // suppress unused warning
}

/// Analytic fallback for cone triangulation between v_min and v_max.
/// Same role as `triangulate_cylinder_full_at_v_range` but for cones.
fn triangulate_cone_full_at_v_range(
    cone: &ConeSurface,
    params: &TriangulationParams,
    v_min: f64,
    v_max: f64,
    forward: bool,
) -> TriangleMesh {
    let mut mesh = TriangleMesh::new();
    let apex_v = cone.apex_v();
    // Clamp v_min to not go past the apex (apex is at negative v for standard cones)
    let v_min = if !cone.expanding && apex_v.is_finite() { v_min.max(apex_v) } else { v_min };
    let apex_near_v_min = !cone.expanding && apex_v.is_finite()
        && (v_min - apex_v).abs() < apex_v.abs().max(1e-6) * 0.01 + 1e-6;
    let apex_near_v_max = !cone.expanding && apex_v.is_finite()
        && (v_max - apex_v).abs() < apex_v.abs().max(1e-6) * 0.01 + 1e-6;
    let apex_at_bottom = apex_near_v_min; // apex is at j=0
    let apex_at_top    = apex_near_v_max; // apex is at j=n_v

    let (n_u, n_v) = if params.adaptive {
        crate::adaptive::required_samples(
            &Surface::Cone(cone.clone()), 0.0, 2.0 * PI, v_min, v_max,
            params.max_deviation, params.detail_level,
        )
    } else {
        (params.angular_samples.max(8), params.height_samples.max(2))
    };

    let mut row_vertex_offset: Vec<u32> = Vec::with_capacity(n_v + 1);
    let mut row_vertex_count: Vec<usize> = Vec::with_capacity(n_v + 1);
    let mut total_vertices = 0u32;

    for j in 0..=n_v {
        let v = v_min + (v_max - v_min) * j as f64 / n_v as f64;
        if (apex_at_bottom && j == 0) || (apex_at_top && j == n_v) {
            // Apex row — single vertex (all u values map to the apex point)
            let p = cone.point_at(0.0, apex_v);
            let n = orient_normal(cone.normal_at(0.0, apex_v), forward);
            let idx = mesh.add_vertex(p);
            mesh.add_vertex_normal(idx, [n.x, n.y, n.z]);
            row_vertex_offset.push(idx);
            row_vertex_count.push(1);
            total_vertices += 1;
        } else {
            let base = total_vertices;
            row_vertex_offset.push(base);
            row_vertex_count.push(n_u);
            for i in 0..n_u {
                let u = 2.0 * PI * i as f64 / n_u as f64;
                let p = crate::edge_cache::deterministic_round_point(cone.point_at(u, v));
                let n = orient_normal(cone.normal_at(u, v), forward);
                let idx = mesh.add_vertex(p);
                mesh.add_vertex_normal(idx, [n.x, n.y, n.z]);
            }
            total_vertices += n_u as u32;
        }
    }
    for j in 0..n_v {
        let j_next = j + 1;
        let row_count = row_vertex_count[j];
        let next_row_count = row_vertex_count[j_next];
        let row_base = row_vertex_offset[j];
        let next_row_base = row_vertex_offset[j_next];
        if row_count == 1 {
            // Current row is apex — fan from apex to next row ring
            let apex = row_base;
            for i in 0..next_row_count {
                let i_next = (i + 1) % next_row_count;
                let v0 = next_row_base + i as u32;
                let v1 = next_row_base + i_next as u32;
                if v0 != v1 {
                    if forward {
                        mesh.add_triangle(apex, v0, v1);
                    } else {
                        mesh.add_triangle(apex, v1, v0);
                    }
                }
            }
        } else if next_row_count == 1 {
            // Next row is apex — fan from current row ring to apex
            let apex = next_row_base;
            for i in 0..row_count {
                let i_next = (i + 1) % row_count;
                let v0 = row_base + i as u32;
                let v1 = row_base + i_next as u32;
                if v0 != v1 {
                    if forward {
                        mesh.add_triangle(v0, v1, apex);
                    } else {
                        mesh.add_triangle(v0, apex, v1);
                    }
                }
            }
        } else {
            for i in 0..row_count {
                let i_next = (i + 1) % row_count;
                let v0 = row_base + i as u32;
                let v1 = row_base + i_next as u32;
                let v2 = next_row_base + i_next as u32;
                let v3 = next_row_base + i as u32;
                if forward {
                    mesh.add_triangle(v0, v1, v2);
                    mesh.add_triangle(v0, v2, v3);
                } else {
                    mesh.add_triangle(v0, v2, v1);
                    mesh.add_triangle(v0, v3, v2);
                }
            }
        }
    }
    mesh
}

/// Full cylinder triangulation (no boundary edges).
fn triangulate_cylinder_full(face: &StagedFace, cyl: &CylinderSurface, params: &TriangulationParams) -> TriangleMesh {
    let mut mesh = TriangleMesh::new();
    let forward = face.forward;
    let (v_min, v_max) = compute_axis_v_range(face, &cyl.origin, &cyl.axis);
    let (v_min, v_max) = if v_min < v_max { (v_min, v_max) } else { (0.0, 1.0) };

    let (n_u, n_v) = if params.adaptive {
        crate::adaptive::required_samples(
            &Surface::Cylinder(cyl.clone()), 0.0, 2.0 * PI, v_min, v_max,
            params.max_deviation, params.detail_level,
        )
    } else {
        (params.angular_samples, params.height_samples.max(2))
    };

    // Generate vertices: n_v+1 rows (from v_min to v_max inclusive)
    // Apply deterministic rounding for consistency with edge cache,
    // even though full cylinders have no shared edges with other faces.
    for j in 0..=n_v {
        for i in 0..n_u {
            let u = 2.0 * PI * i as f64 / n_u as f64;
            let v = v_min + (v_max - v_min) * j as f64 / n_v as f64;
            let p = crate::edge_cache::deterministic_round_point(cyl.point_at(u, v));
            let n = orient_normal(cyl.normal_at(u, v), forward);
            let idx = mesh.add_vertex(p);
            mesh.add_vertex_normal(idx, [n.x, n.y, n.z]);
        }
    }

    for j in 0..n_v {
        for i in 0..n_u {
            let i_next = (i + 1) % n_u;
            let v0 = (j * n_u + i) as u32;
            let v1 = (j * n_u + i_next) as u32;
            let v2 = ((j + 1) * n_u + i_next) as u32;
            let v3 = ((j + 1) * n_u + i) as u32;
            if face.forward {
                mesh.add_triangle(v0, v1, v2);
                mesh.add_triangle(v0, v2, v3);
            } else {
                mesh.add_triangle(v0, v2, v1);
                mesh.add_triangle(v0, v3, v2);
            }
        }
    }

    mesh
}

/// Triangulate a cone face.
///
/// A cone is periodic in u with period 2π. When the boundary doesn't
/// constrain the u direction, we use the full u range [0, 2π].
/// Handles apex degeneracy: when v_max reaches the apex height, all
/// vertices in the top row collapse to a single point.
fn triangulate_cone_face(face: &StagedFace, cone: &ConeSurface, params: &TriangulationParams, cache: &EdgeDiscretizationCache) -> TriangleMesh {
    let surface = Surface::Cone(cone.clone());

    // Use cached boundary collection WITH UVs for consistency.
    let (boundary_3d, boundary_uvs) = collect_face_boundary_with_uv_from_cache(face, cache, &surface);

    if boundary_3d.is_empty() {
        // No outer wire → recover boundary points directly from face.edges.
        // Same fix as triangulate_cylinder_face — see comment there for details.
        let mut direct_boundary: Vec<Point3d> = Vec::new();
        for edge in &face.edges {
            if edge.degenerate { continue; }
            if let Some(disc) = cache.get(edge.id) {
                direct_boundary.extend(disc.points_3d.iter().cloned());
            }
        }
        if !direct_boundary.is_empty() {
            let adaptive_tol = cache.adaptive_tolerance().merge_tolerance();
            let mut dedup: Vec<Point3d> = Vec::with_capacity(direct_boundary.len());
            for p in &direct_boundary {
                if let Some(last) = dedup.last() {
                    if last.distance_to(p) <= adaptive_tol { continue; }
                }
                dedup.push(*p);
            }
            if dedup.len() > 1 {
                if let Some(last) = dedup.last() {
                    if last.distance_to(&dedup[0]) <= adaptive_tol {
                        dedup.pop();
                    }
                }
            }
            if dedup.len() >= 6 {
                log::debug!(
                    "Cone face #{}: no outer_wire but {} edge points recovered from cache — using tube grid triangulation",
                    face.id, dedup.len()
                );
                return triangulate_cone_tube_from_boundary(cone, params, &dedup, face.forward);
            }
        }
        return triangulate_cone_full(face, cone, params);
    }

    // Detect "full U-period wrap" tube face and use grid triangulation.
    if boundary_uvs.len() >= 4 && is_full_u_period_wrap(&boundary_uvs, 2.0 * PI) {
        let (hole_polylines, _hole_uvs) = collect_face_holes_with_uv_from_cache(face, cache, &surface);
        if hole_polylines.is_empty() {
            // s63: a WAVY (non-constant-v) full-wrap rim bounds the
            // rim→apex region — the tube grid would band-ify it (drop
            // rim flank points, synthesize an orphan analytic ring at
            // v_max, and leave the apex uncovered). Clean 2-ring tubes
            // (with or without seam lines) keep the existing path.
            let (v_min_fw, v_max_fw) = compute_axis_v_range_pts(&boundary_3d, &cone.origin, &cone.axis);
            if v_max_fw > v_min_fw
                && wavy_full_wrap_rim(&boundary_3d, &cone.origin, &cone.axis, &cone.x_dir, v_min_fw, v_max_fw)
            {
                let mesh = triangulate_cone_wavy_rim_to_apex(cone, params, &boundary_3d, face.forward);
                if !mesh.triangles.is_empty() {
                    log::info!(
                        "Cone face #{}: WAVY full-wrap rim → apex-fan grid ({} bnd pts, {} tris)",
                        face.id, boundary_3d.len(), mesh.triangles.len()
                    );
                    return mesh;
                }
            }
            log::info!(
                "Cone face #{}: full U-period wrap detected ({} bnd pts, u-range≈2π) — using tube grid triangulation",
                face.id, boundary_3d.len()
            );
            return triangulate_cone_tube_from_boundary(cone, params, &boundary_3d, face.forward);
        }
    }

    // Collect holes from inner loops
    let (hole_polylines, hole_uvs) = collect_face_holes_with_uv_from_cache(face, cache, &surface);

    // Detect PARTIAL-wrap tube face (same logic as triangulate_cylinder_face).
    // See triangulate_cylinder_face for detailed comments on why partial-wrap
    // faces need this detection (earcutr produces twisted triangles for them).
    if hole_polylines.is_empty() && boundary_3d.len() >= 6 {
        let (v_min_pw, v_max_pw) = compute_axis_v_range_pts(&boundary_3d, &cone.origin, &cone.axis);
        if v_max_pw > v_min_pw {
            // Use v_range-based dedup_tol — scale-independent, always proportional
            let dedup_tol = tube_ring_dedup_tol((v_max_pw - v_min_pw).abs() * 0.01 + 1e-12);
            let (bottom_ring, top_ring, _) = split_boundary_into_rings_with_u(
                &boundary_3d, &cone.origin, &cone.axis, &cone.x_dir,
                v_min_pw, v_max_pw, dedup_tol,
            );
            if bottom_ring.len() >= 3 && top_ring.len() >= 3
                && !has_intermediate_v_ring(&boundary_3d, &cone.origin, &cone.axis, v_min_pw, v_max_pw)
            {
                log::info!(
                    "Cone face #{}: PARTIAL tube face detected ({} bottom + {} top ring points, {} bnd pts) — using tube grid triangulation",
                    face.id, bottom_ring.len(), top_ring.len(), boundary_3d.len()
                );
                return triangulate_cone_tube_from_boundary(cone, params, &boundary_3d, face.forward);
            }
        }
    }

    crate::parametric_domain::triangulate_surface_consistent(
        &surface,
        &boundary_3d,
        &boundary_uvs,
        &hole_polylines,
        &hole_uvs,
        face.forward,
        params,
    )
}

/// Full cone triangulation (no boundary edges).
///
/// Handles apex degeneracy: when the top row of vertices reaches the apex,
/// all vertices collapse to a single point. We generate only 1 apex vertex
/// instead of n_u to avoid degenerate (zero-area) triangles.
fn triangulate_cone_full(face: &StagedFace, cone: &ConeSurface, params: &TriangulationParams) -> TriangleMesh {
    let forward = face.forward;
    let mut mesh = TriangleMesh::new();
    let (v_min, v_max) = compute_axis_v_range(face, &cone.origin, &cone.axis);
    // For a full cone without wires, the v range goes from the apex to the base.
    // With STEP parameterization, apex is at negative v and base is at v=0 (or wherever the edges are).
    let (mut v_min, v_max) = if v_min < v_max {
        (v_min, v_max)
    } else {
        // No edges found — use default range from apex to a reasonable height above base
        let apex_v = cone.apex_v();
        (apex_v, apex_v + cone.height().min(100.0))
    };

    let (n_u, n_v) = if params.adaptive {
        crate::adaptive::required_samples(
            &Surface::Cone(cone.clone()), 0.0, 2.0 * PI, v_min, v_max,
            params.max_deviation, params.detail_level,
        )
    } else {
        (params.angular_samples, params.height_samples.max(2))
    };

    // Clamp v_min to apex v value (apex is at negative v for standard cones)
    let apex_v = cone.apex_v();
    if !cone.expanding && apex_v.is_finite() {
        v_min = v_min.max(apex_v);
    }

    // Check if the apex lies at one of the v-range boundaries.
    // After clamping v_min to apex_v, v_min == apex_v means the apex
    // is at the BOTTOM row (j=0).  If apex_v ≈ v_max the apex is at
    // the TOP row (j=n_v).
    let apex_near_v_min = !cone.expanding && apex_v.is_finite()
        && (v_min - apex_v).abs() < apex_v.abs().max(1e-6) * 0.01 + 1e-6;
    let apex_near_v_max = !cone.expanding && apex_v.is_finite()
        && (v_max - apex_v).abs() < apex_v.abs().max(1e-6) * 0.01 + 1e-6;
    let apex_at_bottom = apex_near_v_min; // apex is at j=0
    let apex_at_top    = apex_near_v_max; // apex is at j=n_v

    // Generate vertex grid with apex degeneracy handling
    let mut _apex_vertex: Option<u32> = None;
    let mut row_vertex_offset: Vec<u32> = Vec::with_capacity(n_v + 1);
    let mut row_vertex_count: Vec<usize> = Vec::with_capacity(n_v + 1);
    let mut total_vertices = 0u32;

    for j in 0..=n_v {
        let v = v_min + (v_max - v_min) * j as f64 / n_v as f64;

        if (apex_at_bottom && j == 0) || (apex_at_top && j == n_v) {
            // Apex row — single vertex (all u values map to the apex point)
            let p = cone.point_at(0.0, apex_v);
            let n = orient_normal(cone.normal_at(0.0, apex_v), forward);
            let idx = mesh.add_vertex(p);
            mesh.add_vertex_normal(idx, [n.x, n.y, n.z]);
            _apex_vertex = Some(idx);
            row_vertex_offset.push(idx);
            row_vertex_count.push(1);
            total_vertices += 1;
        } else {
            // Normal ring row
            let base = total_vertices;
            row_vertex_offset.push(base);
            row_vertex_count.push(n_u);
            for i in 0..n_u {
                let u = 2.0 * PI * i as f64 / n_u as f64;
                let p = cone.point_at(u, v);
                let n = orient_normal(cone.normal_at(u, v), forward);
                let idx = mesh.add_vertex(p);
                mesh.add_vertex_normal(idx, [n.x, n.y, n.z]);
            }
            total_vertices += n_u as u32;
        }
    }

    // Generate triangles
    for j in 0..n_v {
        let j_next = j + 1;
        let row_count = row_vertex_count[j];
        let next_row_count = row_vertex_count[j_next];
        let row_base = row_vertex_offset[j];
        let next_row_base = row_vertex_offset[j_next];

        if row_count == 1 {
            // Current row is apex — fan from apex to next row ring
            let apex = row_base;
            for i in 0..next_row_count {
                let i_next = (i + 1) % next_row_count;
                let v0 = next_row_base + i as u32;
                let v1 = next_row_base + i_next as u32;
                if v0 != v1 {
                    if face.forward {
                        mesh.add_triangle(apex, v0, v1);
                    } else {
                        mesh.add_triangle(apex, v1, v0);
                    }
                }
            }
        } else if next_row_count == 1 {
            // Next row is apex — fan from current row ring to apex
            let apex = next_row_base;
            for i in 0..row_count {
                let i_next = (i + 1) % row_count;
                let v0 = row_base + i as u32;
                let v1 = row_base + i_next as u32;
                if v0 != v1 {
                    if face.forward {
                        mesh.add_triangle(v0, v1, apex);
                    } else {
                        mesh.add_triangle(v1, v0, apex);
                    }
                }
            }
        } else {
            // Normal quad strip between two ring rows
            for i in 0..row_count {
                let i_next = (i + 1) % row_count;
                let v0 = row_base + i as u32;
                let v1 = row_base + i_next as u32;
                let v2 = next_row_base + i_next as u32;
                let v3 = next_row_base + i as u32;
                if face.forward {
                    mesh.add_triangle(v0, v1, v2);
                    mesh.add_triangle(v0, v2, v3);
                } else {
                    mesh.add_triangle(v0, v2, v1);
                    mesh.add_triangle(v0, v3, v2);
                }
            }
        }
    }

    mesh
}

/// Triangulate a sphere face.
///
/// A sphere is periodic in u (period 2π) and semi-periodic in v (range [0, π]).
/// When the boundary edges don't constrain a direction, we default to the
/// full range for that direction. This handles both full spheres and partial
/// spherical faces correctly.
///
/// Pole degeneracy handling: At v=0 (north pole) and v=π (south pole),
/// all vertices in that row collapse to a single point. We merge them
/// into a single vertex to avoid degenerate (zero-area) triangles.
fn triangulate_sphere_face(face: &StagedFace, sphere: &SphereSurface, params: &TriangulationParams, cache: &EdgeDiscretizationCache) -> TriangleMesh {
    let surface = Surface::Sphere(sphere.clone());

    // Use cached boundary collection WITH UVs for consistency.
    let (boundary_3d, boundary_uvs) = collect_face_boundary_with_uv_from_cache(face, cache, &surface);

    if boundary_3d.is_empty() {
        // No boundary edges — fall back to grid-based full sphere.
        // Since there are no shared edges, watertightness is not a concern here.
        return triangulate_sphere_full_grid(face, sphere, params);
    }

    // Check if the boundary edges are just a "seam" — a single closed loop
    // along a constant-u or constant-v line, OR a meridian (great circle
    // through both poles). Such a seam doesn't actually constrain the
    // surface's parameterization — the sphere is still periodic in u and
    // has poles at v=0 and v=π. Using `triangulate_surface_consistent`
    // on a sphere with a seam produces 30% boundary edges because the
    // generic 2D CDT can't handle the pole degeneracy and UV wrap-around.
    //
    // Heuristic: if the boundary forms a meridian (v_span ≈ π with u_span
    // < 2π) or a latitude (u_span ≈ 2π with v_span < π) — treat it as a
    // seam and use the dedicated full-grid sphere path.
    let is_seam = detect_sphere_seam(&boundary_uvs);

    if is_seam {
        // Single solid with a seam edge — use full grid triangulation.
        // The seam edge will not appear in the mesh, but since there are
        // no neighboring faces sharing this edge, watertightness is not
        // a concern at the topology level (the mesh itself will be closed).
        return triangulate_sphere_full_grid(face, sphere, params);
    }

    // Collect holes from inner loops
    let (hole_polylines, hole_uvs) = collect_face_holes_with_uv_from_cache(face, cache, &surface);

    crate::parametric_domain::triangulate_surface_consistent(
        &surface,
        &boundary_3d,
        &boundary_uvs,
        &hole_polylines,
        &hole_uvs,
        face.forward,
        params,
    )
}

/// Detect if the boundary UVs of a sphere face form a "seam" — a single
/// closed loop along a constant-u or constant-v line.
///
/// This is used to decide whether to use the dedicated full-grid sphere
/// triangulation (which handles poles and periodic u correctly) instead
/// of the generic 2D CDT path (which produces 30% boundary edges on
/// spheres due to pole degeneracy and UV wrap-around).
///
/// Returns `true` if:
/// - There is exactly 1 boundary loop
/// - All UVs have approximately the same u value (constant-u seam, the
///   typical case for STEP spheres where the seam is at u=0), OR
/// - All UVs have approximately the same v value (constant-v seam, less common)
fn detect_sphere_seam(boundary_uvs: &[draper_geometry::Point2d]) -> bool {
    if boundary_uvs.len() < 3 {
        return false;
    }
    // Compute u and v ranges
    let min_u = boundary_uvs.iter().map(|p| p.u).fold(f64::INFINITY, f64::min);
    let max_u = boundary_uvs.iter().map(|p| p.u).fold(f64::NEG_INFINITY, f64::max);
    let min_v = boundary_uvs.iter().map(|p| p.v).fold(f64::INFINITY, f64::min);
    let max_v = boundary_uvs.iter().map(|p| p.v).fold(f64::NEG_INFINITY, f64::max);
    let u_span = max_u - min_u;
    let v_span = max_v - min_v;

    // Check if all u values are approximately the same (constant-u seam).
    if u_span < 0.01 {
        return true;
    }
    // Check u ≈ 0 vs u ≈ 2π (periodic seam at u=0 / u=2π boundary).
    let periodic_u = boundary_uvs.iter().all(|p|
        (p.u - 0.0).abs() < 0.01 || (p.u - 2.0 * std::f64::consts::PI).abs() < 0.01
    );
    if periodic_u {
        return true;
    }
    // Check if all v values are approximately the same (constant-v seam).
    if v_span < 0.01 {
        return true;
    }
    // If the boundary spans the full v range [0, π] AND the u range is less
    // than the full [0, 2π], the boundary is a meridian (great circle through
    // both poles). This is a single-edge seam — the sphere is still topologically
    // full, just with a parameterization seam.
    if v_span > std::f64::consts::PI - 0.01 && u_span < 2.0 * std::f64::consts::PI - 0.01 {
        return true;
    }
    // If the boundary spans the full u range [0, 2π] AND the v range is less
    // than [0, π], the boundary is a latitude circle. This is a cap, not a full
    // sphere — but if it's the only face and spans most of the sphere, treat
    // as a seam too.
    if u_span > 2.0 * std::f64::consts::PI - 0.01 && v_span < std::f64::consts::PI - 0.01 {
        return true;
    }
    false
}

/// Full sphere triangulation (no boundary edges) using a simple grid approach.
/// Since there are no shared edges with other faces, watertightness is not a concern.
fn triangulate_sphere_full_grid(face: &StagedFace, sphere: &SphereSurface, params: &TriangulationParams) -> TriangleMesh {
    let mut mesh = TriangleMesh::new();

    let (n_u, n_v) = if params.adaptive {
        crate::adaptive::required_samples(
            &Surface::Sphere(sphere.clone()), 0.0, 2.0 * PI, 0.0, PI,
            params.max_deviation, params.detail_level,
        )
    } else {
        (params.angular_samples, (params.angular_samples / 2).max(4))
    };
    let n_v = n_v.max(4);

    // North pole vertex
    let p_north = sphere.point_at(0.0, 0.0);
    let n_north = orient_normal(sphere.normal_at(0.0, 0.0), face.forward);
    let north_idx = mesh.add_vertex(p_north);
    mesh.add_vertex_normal(north_idx, [n_north.x, n_north.y, n_north.z]);

    // Ring vertices (rows 1..n_v-1, NOT including n_v which would be the south pole)
    //
    // Note: the loop range `1..n_v` already excludes j=n_v, so we never
    // produce v=PI here. The south pole vertex is added separately below.
    for j in 1..n_v {
        let v = PI * j as f64 / n_v as f64;
        for i in 0..n_u {
            let u = 2.0 * PI * i as f64 / n_u as f64;
            let p = sphere.point_at(u, v);
            let n = orient_normal(sphere.normal_at(u, v), face.forward);
            let idx = mesh.add_vertex(p);
            mesh.add_vertex_normal(idx, [n.x, n.y, n.z]);
        }
    }

    // South pole vertex
    let p_south = sphere.point_at(0.0, PI);
    let n_south = orient_normal(sphere.normal_at(0.0, PI), face.forward);
    let south_idx = mesh.add_vertex(p_south);
    mesh.add_vertex_normal(south_idx, [n_south.x, n_south.y, n_south.z]);

    // North pole fan
    let first_ring_base = 1u32;
    for i in 0..n_u {
        let i_next = (i + 1) % n_u;
        let v1 = first_ring_base + i as u32;
        let v2 = first_ring_base + i_next as u32;
        if face.forward {
            mesh.add_triangle(north_idx, v1, v2);
        } else {
            mesh.add_triangle(north_idx, v2, v1);
        }
    }

    // Ring strips
    for j in 1..(n_v - 1) {
        let row_base = 1 + ((j - 1) * n_u) as u32;
        let next_row_base = 1 + (j * n_u) as u32;
        for i in 0..n_u {
            let i_next = (i + 1) % n_u;
            let v0 = row_base + i as u32;
            let v1 = row_base + i_next as u32;
            let v2 = next_row_base + i_next as u32;
            let v3 = next_row_base + i as u32;
            if face.forward {
                mesh.add_triangle(v0, v1, v2);
                mesh.add_triangle(v0, v2, v3);
            } else {
                mesh.add_triangle(v0, v2, v1);
                mesh.add_triangle(v0, v3, v2);
            }
        }
    }

    // South pole fan
    let last_ring_base = 1 + ((n_v - 2) * n_u) as u32;
    for i in 0..n_u {
        let i_next = (i + 1) % n_u;
        let v1 = last_ring_base + i as u32;
        let v2 = last_ring_base + i_next as u32;
        if face.forward {
            mesh.add_triangle(v1, v2, south_idx);
        } else {
            mesh.add_triangle(v2, v1, south_idx);
        }
    }

    mesh
}

/// Triangulate a torus face.
///
/// A torus is periodic in both u and v (both have period 2π).
/// When the boundary edges don't constrain a periodic direction
/// (i.e. the projected boundary points span less than ~half the period),
/// we assume the face needs the full period in that direction.
/// This handles the common case of a full torus with only a single
/// v-circle boundary edge.
fn triangulate_torus_face(face: &StagedFace, torus: &TorusSurface, params: &TriangulationParams, cache: &EdgeDiscretizationCache) -> TriangleMesh {
    let surface = Surface::Torus(torus.clone());

    // Use cached boundary collection WITH UVs for consistency.
    let (boundary_3d, boundary_uvs) = collect_face_boundary_with_uv_from_cache(face, cache, &surface);

    if boundary_3d.is_empty() {
        // No boundary edges — fall back to grid-based full torus.
        // Since there are no shared edges, watertightness is not a concern here.
        return triangulate_torus_full_grid(face, torus, params);
    }

    // session-66 (#1083 ELBETAETIGUNG root): MERIDIAN-STRIP (bend/elbow)
    // class. A torus digon whose two boundary loops are each a FULL wrap of
    // one parametric direction (e.g. v ∈ [0, 2π]) at ~constant value of the
    // other (u = u1 and u = u2) — the elbow-bend wall of a bent pipe. The
    // face region is the annulus strip u ∈ [u1, u2] × v full-wrap.
    //
    // Why neither existing path can handle it:
    //  * earcutr gets outer = one meridian line (31 collinear UV pts) +
    //    hole = the other meridian line → zero-area polygon → collapsed
    //    single-ring disk (measured on #1083: 29-33 tris hugging ONE circle,
    //    the neighbor face's circle left as 31 open boundary edges ×4 tori).
    //  * the u_range<1e-6 full-grid guard below does not fire (atan2 noise
    //    gives u_range ≈ 3e-5) and would be WRONG anyway: the face is a
    //    partial strip, not the full torus.
    //
    // Fix (mirrors the cylinder tube path): ring-grid along the stack
    // direction between the two cached meridian circles — end rows reuse
    // the CACHED edge points (watertight weld with the neighboring faces),
    // interior rows are analytic samples on a merged wrap-angle partition,
    // adjacent rows connected by a two-pointer zipper band (watertight by
    // construction: every frontier edge is shared by exactly 2 triangles).
    // Kill-switch: DRAPPER_TORUS_STRIP=0.
    if std::env::var("DRAPPER_TORUS_STRIP").map(|v| v != "0").unwrap_or(true) {
        let (hole_polylines, hole_uvs) =
            collect_face_holes_with_uv_from_cache(face, cache, &surface);
        if let Some(strip) = detect_torus_meridian_strip(
            &boundary_3d, &boundary_uvs, &hole_polylines, &hole_uvs,
        ) {
            log::warn!(
                "TORUS_STRIP: face #{} meridian-strip (bend) class — {}+{} cached ring pts, stack [{:.4},{:.4}] (span {:.4}), wrap={} — ring grid",
                face.id, strip.ring_a.len(), strip.ring_b.len(),
                strip.a, strip.b, (strip.b - strip.a).abs(),
                if strip.wrap_v { 'v' } else { 'u' },
            );
            return triangulate_torus_strip_grid(face.id.to_u64(), face.forward, torus, params, &strip);
        }
    }

    // A torus is closed in BOTH U and V directions. If the face's boundary
    // forms a degenerate UV polygon (all u values constant or all v values
    // constant), it means the boundary is a 1D loop wrapping around ONE
    // parametric direction, while the OTHER direction is unbounded.
    // In this case, we should triangulate the full torus surface (the
    // boundary is just the "seam" of the closed surface, not a real
    // trimming curve).
    //
    // Example: make_torus() creates a torus with a single edge — the minor
    // circle at u=0, v∈[0, 2π]. The boundary UV is {(0, v) : v ∈ [0, 2π]},
    // which has constant u=0. This is degenerate — the actual face covers
    // the entire torus surface u∈[0, 2π] × v∈[0, 2π].
    if !boundary_uvs.is_empty() {
        let u_min = boundary_uvs.iter().map(|p| p.u).fold(f64::MAX, f64::min);
        let u_max = boundary_uvs.iter().map(|p| p.u).fold(f64::MIN, f64::max);
        let v_min = boundary_uvs.iter().map(|p| p.v).fold(f64::MAX, f64::min);
        let v_max = boundary_uvs.iter().map(|p| p.v).fold(f64::MIN, f64::max);
        let u_range = u_max - u_min;
        let v_range = v_max - v_min;
        // Torus UV range is [0, 2π] × [0, 2π]. A "real" trimmed face should
        // have non-trivial extent in BOTH directions. If extent in either
        // direction is < 1e-6, the boundary is degenerate (1D loop).
        if u_range < 1e-6 || v_range < 1e-6 {
            log::info!(
                "torus_face: degenerate UV boundary (u=[{:.4},{:.4}], v=[{:.4},{:.4}], {} pts) — using full grid",
                u_min, u_max, v_min, v_max, boundary_3d.len(),
            );
            return triangulate_torus_full_grid(face, torus, params);
        }
    }

    // Collect holes from inner loops
    let (hole_polylines, hole_uvs) = collect_face_holes_with_uv_from_cache(face, cache, &surface);

    // Detect "half-wrap" torus face: one axis spans >1.9π (full wrap) while
    // the other spans a partial arc. earcutr cannot handle periodic-wrap
    // polygons — boundary points at v=0 and v=2π (which are the SAME 3D
    // point) appear as different UV points, producing twisted triangles.
    //
    // Fix: UNWRAP the periodic axis so the polygon lies in a continuous
    // UV range. For each point with u (or v) > π, shift it by -2π. This
    // moves the "wrapped" half of the polygon to negative coordinates,
    // producing a continuous range like [-π, π/4] instead of [0, 2π].
    //
    // Example (drill_top.stp Face #4, STEP #803):
    //   Boundary has v values 0.7854, 0.6283, ..., 0.0393, 6.2832, 0.1178, ..., 0.7069
    //   The 6.2832 value (=2π) is the same 3D point as v=0. After unwrapping
    //   (shift v > π to v - 2π), the polygon has v ∈ [-6.16e-7, 0.7854]
    //   (continuous), and earcutr produces correct triangulation.
    let (boundary_3d_eff, boundary_uvs_eff, hole_polylines_eff, hole_uvs_eff) =
        unwrap_periodic_torus_boundary(
            &boundary_3d, &boundary_uvs, &hole_polylines, &hole_uvs,
        );

    // session-88 diagnostics: per-face dump of the torus boundary UVs
    // AFTER unwrap, tagged with the face id (DRAPPER_DUMP_TORUS_FACES).
    if let Ok(dir) = std::env::var("DRAPPER_DUMP_TORUS_FACES") {
        use std::sync::atomic::{AtomicU32, Ordering};
        static TORUS_FACE_CALL: AtomicU32 = AtomicU32::new(0);
        let n = TORUS_FACE_CALL.fetch_add(1, Ordering::SeqCst);
        let _ = std::fs::create_dir_all(&dir);
        let mut out = String::new();
        out.push_str(&format!(
            "# face_id={} forward={} R={} r={} bnd={} holes={}\n",
            face.id.to_u64(), face.forward,
            torus.major_radius, torus.minor_radius,
            boundary_uvs_eff.len(), hole_uvs_eff.len(),
        ));
        for p in &boundary_uvs_eff {
            out.push_str(&format!("o {:.9} {:.9}\n", p.u, p.v));
        }
        for (hi, h) in hole_uvs_eff.iter().enumerate() {
            for p in h {
                out.push_str(&format!("h{} {:.9} {:.9}\n", hi, p.u, p.v));
            }
        }
        let _ = std::fs::write(format!("{}/tface_{:04}.txt", dir, n), out);
    }

    crate::parametric_domain::triangulate_surface_consistent(
        &surface,
        &boundary_3d_eff,
        &boundary_uvs_eff,
        &hole_polylines_eff,
        &hole_uvs_eff,
        face.forward,
        params,
    )
}

/// session-66: a torus face detected as a MERIDIAN STRIP (bend/elbow wall).
///
/// Produced by [`detect_torus_meridian_strip`]: the face has exactly two
/// boundary loops, each a full wrap of one parametric direction at
/// ~constant value of the other. `ring_a`/`ring_b` are the two loops as
/// wrap-angle-sorted rings (`(angle in [0, 2π), cached 3D point)`), and
/// `a`/`b` are the UNWRAPPED stack-direction endpoint values (|b - a| < π;
/// if the short arc crosses the seam, b may be < a or negative —
/// `point_at` is periodic, so this is fine).
struct TorusMeridianStrip {
    /// true: loops wrap v (rows stack along u); false: loops wrap u.
    wrap_v: bool,
    /// stack-direction value of ring_a's meridian (unwrapped).
    a: f64,
    /// stack-direction value of ring_b's meridian (unwrapped, |b-a| < π).
    b: f64,
    /// ring at stack value `a`: (wrap angle in [0, 2π), cached 3D point).
    ring_a: Vec<(f64, draper_geometry::Point3d)>,
    /// ring at stack value `b`.
    ring_b: Vec<(f64, draper_geometry::Point3d)>,
}

/// Detect the torus meridian-strip (bend/elbow) face class.
///
/// Signature (all must hold):
/// * exactly one outer loop + one hole loop, each with ≥ 8 points;
/// * BOTH loops span ≥ 87.5% of the period in the SAME parametric
///   direction (the wrap direction; a ring of n ≥ 8 evenly spread
///   points spans 2π − 2π/n — cf. `unwrap_periodic_torus_boundary`);
/// * BOTH loops are ~constant (range < 1e-3, seam-normalized) in the OTHER
///   direction (atan2 projection noise is ~3e-5, real spans are ≥ 0.05);
/// * the two meridians are distinct (cyclic separation ∈ [0.05, π));
/// * the two rings share no 3D point (else the strip is a degenerate
///   sliver — leave it to the legacy paths).
fn detect_torus_meridian_strip(
    boundary_3d: &[draper_geometry::Point3d],
    boundary_uvs: &[draper_geometry::Point2d],
    hole_polylines: &[Vec<draper_geometry::Point3d>],
    hole_uvs: &[Vec<draper_geometry::Point2d>],
) -> Option<TorusMeridianStrip> {
    use draper_geometry::Point2d;

    if hole_polylines.len() != 1 || hole_uvs.len() != 1 {
        return None;
    }
    let h3 = &hole_polylines[0];
    let hu = &hole_uvs[0];
    if boundary_3d.len() != boundary_uvs.len() || h3.len() != hu.len() {
        return None;
    }
    if boundary_3d.len() < 8 || h3.len() < 8 {
        return None;
    }

    /// (range, center) of one parametric direction, seam-normalized: when
    /// the raw range exceeds π the values may straddle the 0/2π seam, so
    /// remap values > π by -2π and take whichever range is smaller.
    fn dir_stats(vals: &[f64]) -> (f64, f64) {
        let lo = vals.iter().cloned().fold(f64::MAX, f64::min);
        let hi = vals.iter().cloned().fold(f64::MIN, f64::max);
        let raw_range = hi - lo;
        let center = |xs: &[f64]| xs.iter().sum::<f64>() / xs.len() as f64;
        if raw_range > PI {
            let sn: Vec<f64> =
                vals.iter().map(|&x| if x > PI { x - 2.0 * PI } else { x }).collect();
            let sn_lo = sn.iter().cloned().fold(f64::MAX, f64::min);
            let sn_hi = sn.iter().cloned().fold(f64::MIN, f64::max);
            if sn_hi - sn_lo < raw_range {
                return (sn_hi - sn_lo, center(&sn));
            }
        }
        (raw_range, center(vals))
    }

    let stats = |uvs: &[Point2d]| {
        let us: Vec<f64> = uvs.iter().map(|p| p.u).collect();
        let vs: Vec<f64> = uvs.iter().map(|p| p.v).collect();
        let (ur, uc) = dir_stats(&us);
        let (vr, vc) = dir_stats(&vs);
        (ur, vr, uc, vc)
    };
    let (u_r0, v_r0, u_c0, v_c0) = stats(boundary_uvs);
    let (u_r1, v_r1, u_c1, v_c1) = stats(hu);

    const WRAP_MIN: f64 = 2.0 * PI - PI / 4.0; // ≥ 87.5% of the period:
    // a ring of n ≥ 8 evenly spread points spans 2π − 2π/n ≥ 2π − π/4.
    // (The old 1.9π house threshold needs n ≥ 20 — too strict for coarse
    // LOD rings; sparser-than-87.5% arcs are open arcs, not closed rings,
    // and strips with span ≥ π are rejected below by the separation cap.)
    const CONST_MAX: f64 = 1e-3;    // const-direction noise (atan2 FP ~3e-5)
    const MIN_SEP: f64 = 0.05;      // min meridian separation (rad)

    let wrap_v = v_r0 > WRAP_MIN && v_r1 > WRAP_MIN && u_r0 < CONST_MAX && u_r1 < CONST_MAX;
    let wrap_u = u_r0 > WRAP_MIN && u_r1 > WRAP_MIN && v_r0 < CONST_MAX && v_r1 < CONST_MAX;
    // XOR: exactly one orientation may match; both = contradictory input.
    if wrap_v == wrap_u {
        return None;
    }

    let (c0, c1) = if wrap_v { (u_c0, u_c1) } else { (v_c0, v_c1) };
    let mut sep = (c1 - c0).abs();
    if sep > PI {
        sep = 2.0 * PI - sep;
    }
    if sep < MIN_SEP || sep >= PI {
        return None;
    }

    // Build wrap-angle-sorted rings; drop a seam duplicate (first/last
    // point of the loop coinciding in 3D after the angle sort).
    let ring_of = |pts: &[draper_geometry::Point3d], uvs: &[Point2d]| -> Vec<(f64, draper_geometry::Point3d)> {
        let mut ring: Vec<(f64, draper_geometry::Point3d)> = pts
            .iter()
            .zip(uvs.iter())
            .map(|(p, uv)| {
                let ang = if wrap_v { uv.v } else { uv.u };
                (ang.rem_euclid(2.0 * PI), *p)
            })
            .collect();
        ring.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
        // seam duplicate guard: identical 3D points at both ends of the
        // angle-sorted ring (angle ~0 and ~2π)
        if ring.len() >= 2 {
            let n = ring.len();
            if ring[0].1.distance_to(&ring[n - 1].1) <= 1e-7 {
                ring.pop();
            }
        }
        ring
    };
    let mut ring0 = ring_of(boundary_3d, boundary_uvs);
    let mut ring1 = ring_of(h3, hu);
    if ring0.len() < 8 || ring1.len() < 8 {
        return None;
    }

    // Degenerate-sliver guard: the two meridians must be geometrically
    // disjoint point sets (a shared point means zero-width strip).
    {
        let mut min_d2 = f64::MAX;
        'outer: for p in &ring0 {
            for q in &ring1 {
                let dx = p.1.x - q.1.x;
                let dy = p.1.y - q.1.y;
                let dz = p.1.z - q.1.z;
                min_d2 = min_d2.min(dx * dx + dy * dy + dz * dz);
                if min_d2 < 1e-12 {
                    break 'outer;
                }
            }
        }
        if min_d2 < 1e-12 {
            return None;
        }
    }

    // Unwrap the stack endpoints along the SHORT arc: order so lo < hi,
    // and if hi - lo > π shift hi by -2π (rows then run "downward" from
    // the lo-side ring to the hi-side ring — point_at is periodic).
    let (lo_ring, hi_ring, lo_c, hi_c) =
        if c0 <= c1 { (&mut ring0, &mut ring1, c0, c1) } else { (&mut ring1, &mut ring0, c1, c0) };
    let (a, b) = if hi_c - lo_c > PI {
        (lo_c, hi_c - 2.0 * PI)
    } else {
        (lo_c, hi_c)
    };
    Some(TorusMeridianStrip {
        wrap_v,
        a,
        b,
        ring_a: std::mem::take(lo_ring),
        ring_b: std::mem::take(hi_ring),
    })
}

/// session-66: ring-grid triangulation of a torus meridian strip.
///
/// Rows run along the stack direction from `strip.a` (ring_a — CACHED edge
/// points, welds with the neighbor face) to `strip.b` (ring_b — cached),
/// with `n_rows - 2` analytic interior rows sampled on a merged wrap-angle
/// partition (union of both end rings' angles, deduplicated). Adjacent
/// rows are connected by [`zipper_band`] — watertight by construction.
fn triangulate_torus_strip_grid(
    face_id: u64,
    forward: bool,
    torus: &TorusSurface,
    params: &TriangulationParams,
    strip: &TorusMeridianStrip,
) -> TriangleMesh {
    let _ = face_id; // logging only (caller logs the detection)
    let mut mesh = TriangleMesh::new();
    let surface = Surface::Torus(torus.clone());

    // Adaptive row count along the stack arc (the u-range passed to
    // required_samples must be an ascending span; direction of row travel
    // is a<b handled below).
    let (lo, hi) = if strip.a <= strip.b { (strip.a, strip.b) } else { (strip.b, strip.a) };
    let n_rows = crate::adaptive::required_samples(
        &surface, lo, hi, 0.0, 2.0 * PI,
        params.max_deviation, params.detail_level,
    )
    .0
    .max(3);

    // Merged wrap-angle partition for interior rows: union of both rings'
    // angles, deduplicated within a quarter of the finer ring's step.
    let step_a = 2.0 * PI / strip.ring_a.len() as f64;
    let step_b = 2.0 * PI / strip.ring_b.len() as f64;
    let merge_tol = 0.25 * step_a.min(step_b);
    let mut merged: Vec<f64> = strip
        .ring_a
        .iter()
        .chain(strip.ring_b.iter())
        .map(|x| x.0)
        .collect();
    merged.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    merged.dedup_by(|a, b| (*a - *b).abs() <= merge_tol);

    // Build rows: each row is (wrap angles, vertex ids).
    let mut rows: Vec<Vec<(f64, u32)>> = Vec::with_capacity(n_rows);
    for j in 0..n_rows {
        let t = j as f64 / (n_rows - 1) as f64;
        let stack = strip.a + (strip.b - strip.a) * t;
        let is_end_a = j == 0;
        let is_end_b = j == n_rows - 1;
        let mut row: Vec<(f64, u32)> = Vec::new();
        if is_end_a {
            for (ang, p) in &strip.ring_a {
                let (uu, vv) = if strip.wrap_v { (stack, *ang) } else { (*ang, stack) };
                let n = orient_normal(torus.normal_at(uu, vv), forward);
                let idx = mesh.add_vertex(*p);
                mesh.add_vertex_normal(idx, [n.x, n.y, n.z]);
                row.push((*ang, idx));
            }
        } else if is_end_b {
            for (ang, p) in &strip.ring_b {
                let (uu, vv) = if strip.wrap_v { (stack, *ang) } else { (*ang, stack) };
                let n = orient_normal(torus.normal_at(uu, vv), forward);
                let idx = mesh.add_vertex(*p);
                mesh.add_vertex_normal(idx, [n.x, n.y, n.z]);
                row.push((*ang, idx));
            }
        } else {
            for &ang in &merged {
                let (uu, vv) = if strip.wrap_v { (stack, ang) } else { (ang, stack) };
                let p = crate::edge_cache::deterministic_round_point(torus.point_at(uu, vv));
                let n = orient_normal(torus.normal_at(uu, vv), forward);
                let idx = mesh.add_vertex(p);
                mesh.add_vertex_normal(idx, [n.x, n.y, n.z]);
                row.push((ang.rem_euclid(2.0 * PI), idx));
            }
        }
        rows.push(row);
    }

    for w in rows.windows(2) {
        zipper_band(&w[0], &w[1], forward, &mut mesh);
    }

    mesh
}

/// session-66: two-pointer zipper band between two wrap-angle-sorted
/// cyclic rings (the strip triangulation between adjacent grid rows).
///
/// Classic zipper walk: each "advance" emits the triangle (anchor_a, new,
/// anchor_b), covering the old frontier edge and creating the new one.
/// Ties advance the lower ring first. The two closure triangles cover the
/// wrap cell (through angle 2π) plus the final frontier and the start
/// edge. Every ring edge appears in exactly one triangle (band boundary);
/// every frontier/diagonal edge in exactly two (internal) — watertight.
///
/// Degenerate triangles (repeated vertex indices) are skipped — they can
/// only arise from coincident angles after dedup.
fn zipper_band(
    lower: &[(f64, u32)],
    upper: &[(f64, u32)],
    forward: bool,
    mesh: &mut TriangleMesh,
) {
    let n_a = lower.len();
    let n_b = upper.len();
    if n_a < 3 || n_b < 3 {
        return;
    }
    let mut emit = |mesh: &mut TriangleMesh, x: u32, y: u32, z: u32| {
        if x != y && y != z && x != z {
            if forward {
                mesh.add_triangle(x, y, z);
            } else {
                mesh.add_triangle(x, z, y);
            }
        }
    };
    let mut i = 1usize; // next unvisited lower event
    let mut j = 1usize; // next unvisited upper event
    let mut a = 0usize; // current lower anchor
    let mut b = 0usize; // current upper anchor
    while i < n_a || j < n_b {
        let take_a = if i >= n_a {
            false
        } else if j >= n_b {
            true
        } else {
            lower[i].0 <= upper[j].0
        };
        if take_a {
            emit(mesh, lower[a].1, lower[i].1, upper[b].1);
            a = i;
            i += 1;
        } else {
            emit(mesh, lower[a].1, upper[j].1, upper[b].1);
            b = j;
            j += 1;
        }
    }
    // Closure: wrap cell between the last events and angle 2π.
    emit(mesh, lower[n_a - 1].1, lower[0].1, upper[n_b - 1].1);
    emit(mesh, lower[0].1, upper[0].1, upper[n_b - 1].1);
}

/// Unwrap a torus face's periodic UV boundary so earcutr can triangulate it.
///
/// A torus is periodic in BOTH u and v (period 2π). When a face's boundary
/// spans more than ~1.9π in one axis, the polygon "wraps around" the seam
/// — points near v=0 and v=2π are at the same 3D location but have different
/// UV values. earcutr treats them as distinct points and produces twisted
/// triangulation.
///
/// This function detects the wrap and applies CHAIN-BASED adjustment:
/// each UV point is adjusted to be close to the PREVIOUS point by adding
/// or subtracting 2π. This maintains boundary continuity while unwrapping
/// the periodic axis.
///
/// If no wrap is detected, returns the inputs unchanged.
fn unwrap_periodic_torus_boundary(
    boundary_3d: &[draper_geometry::Point3d],
    boundary_uvs: &[draper_geometry::Point2d],
    hole_polylines: &[Vec<draper_geometry::Point3d>],
    hole_uvs: &[Vec<draper_geometry::Point2d>],
) -> (
    Vec<draper_geometry::Point3d>,
    Vec<draper_geometry::Point2d>,
    Vec<Vec<draper_geometry::Point3d>>,
    Vec<Vec<draper_geometry::Point2d>>,
) {
    use draper_geometry::Point2d;

    if boundary_uvs.is_empty() {
        return (
            boundary_3d.to_vec(),
            boundary_uvs.to_vec(),
            hole_polylines.to_vec(),
            hole_uvs.to_vec(),
        );
    }

    // Compute u and v ranges
    let mut u_min = f64::MAX;
    let mut u_max = f64::MIN;
    let mut v_min = f64::MAX;
    let mut v_max = f64::MIN;
    for p in boundary_uvs {
        u_min = u_min.min(p.u);
        u_max = u_max.max(p.u);
        v_min = v_min.min(p.v);
        v_max = v_max.max(p.v);
    }
    let u_range = u_max - u_min;
    let v_range = v_max - v_min;

    // Detect wrap: range > 1.9π in either axis
    let wrap_u = u_range > 1.9 * PI;
    let wrap_v = v_range > 1.9 * PI;

    log::warn!(
        "TORUS_UNWRAP_CHECK: n_bnd={}, u=[{:.4},{:.4}] (range={:.4}), v=[{:.4},{:.4}] (range={:.4}), wrap_u={}, wrap_v={}",
        boundary_uvs.len(), u_min, u_max, u_range, v_min, v_max, v_range, wrap_u, wrap_v,
    );

    if !wrap_u && !wrap_v {
        // No wrap — return inputs unchanged
        return (
            boundary_3d.to_vec(),
            boundary_uvs.to_vec(),
            hole_polylines.to_vec(),
            hole_uvs.to_vec(),
        );
    }

    log::warn!(
        "TORUS_UNWRAP: wrap_u={}, wrap_v={}, u=[{:.4},{:.4}], v=[{:.4},{:.4}], {} bnd pts, {} holes",
        wrap_u, wrap_v, u_min, u_max, v_min, v_max,
        boundary_uvs.len(), hole_uvs.len(),
    );

    // CHAIN-BASED adjustment: for each point, adjust u (or v) to be close to
    // the PREVIOUS point by adding/subtracting 2π. This maintains boundary
    // continuity.
    //
    // The period for both u and v on a torus is 2π.
    let period = 2.0 * PI;
    let half_period = period * 0.5;

    let chain_adjust = |uvs: &[Point2d]| -> Vec<Point2d> {
        if uvs.is_empty() {
            return Vec::new();
        }
        let mut result = Vec::with_capacity(uvs.len());
        result.push(uvs[0]);
        for i in 1..uvs.len() {
            let prev = result[i - 1];
            let mut new_u = uvs[i].u;
            let mut new_v = uvs[i].v;
            if wrap_u {
                let diff = new_u - prev.u;
                if diff > half_period {
                    new_u -= period;
                } else if diff < -half_period {
                    new_u += period;
                }
            }
            if wrap_v {
                let diff = new_v - prev.v;
                if diff > half_period {
                    new_v -= period;
                } else if diff < -half_period {
                    new_v += period;
                }
            }
            result.push(Point2d::new(new_u, new_v));
        }
        result
    };

    let new_boundary_uvs = chain_adjust(boundary_uvs);
    let new_hole_uvs: Vec<Vec<Point2d>> = hole_uvs.iter()
        .map(|hole| chain_adjust(hole))
        .collect();

    // 3D points are unchanged (UV unwrap doesn't affect geometry)
    (
        boundary_3d.to_vec(),
        new_boundary_uvs,
        hole_polylines.to_vec(),
        new_hole_uvs,
    )
}

/// Full torus triangulation (no boundary edges) using a doubly-periodic grid.
///
/// A torus is closed in BOTH U and V directions (both have period 2π). We must
/// generate a grid that wraps around in BOTH directions — n_u × n_v vertices
/// with NO duplicate seam vertices. Using `triangulate_ring_surface` here
/// would create n_v+1 rows (j=0..=n_v), duplicating the v=0 / v=2π seam and
/// producing 2*n_u boundary edges. This custom generator avoids that by
/// using modulo wrap-around in BOTH directions.
fn triangulate_torus_full_grid(face: &StagedFace, torus: &TorusSurface, params: &TriangulationParams) -> TriangleMesh {
    let surface = Surface::Torus(torus.clone());
    let (n_u, n_v) = if params.adaptive {
        crate::adaptive::required_samples(
            &surface, 0.0, 2.0 * PI, 0.0, 2.0 * PI,
            params.max_deviation, params.detail_level,
        )
    } else {
        (params.angular_samples.max(8), params.angular_samples.max(8))
    };

    let mut mesh = TriangleMesh::new();

    // Generate n_u × n_v vertices (NO duplicates — v wraps via modulo).
    // Vertex index = j * n_u + i, where i ∈ [0, n_u) and j ∈ [0, n_v).
    for j in 0..n_v {
        let v = 2.0 * PI * j as f64 / n_v as f64;
        for i in 0..n_u {
            let u = 2.0 * PI * i as f64 / n_u as f64;
            let p = crate::edge_cache::deterministic_round_point(torus.point_at(u, v));
            let n = if face.forward {
                torus.normal_at(u, v)
            } else {
                // For forward:false, negate the outward normal so it points inward
                let n = torus.normal_at(u, v);
                draper_geometry::Direction3d::new(-n.x, -n.y, -n.z).unwrap_or(n)
            };
            let idx = mesh.add_vertex(p);
            mesh.add_vertex_normal(idx, [n.x, n.y, n.z]);
        }
    }

    // Generate triangle quads with modulo wrap-around in BOTH directions.
    // This produces n_u × n_v quads = 2 × n_u × n_v triangles, with every
    // edge shared by exactly 2 triangles → fully watertight.
    for j in 0..n_v {
        let j_next = (j + 1) % n_v;
        for i in 0..n_u {
            let i_next = (i + 1) % n_u;
            let v0 = (j * n_u + i) as u32;
            let v1 = (j * n_u + i_next) as u32;
            let v2 = (j_next * n_u + i_next) as u32;
            let v3 = (j_next * n_u + i) as u32;
            if face.forward {
                mesh.add_triangle(v0, v1, v2);
                mesh.add_triangle(v0, v2, v3);
            } else {
                mesh.add_triangle(v0, v2, v1);
                mesh.add_triangle(v0, v3, v2);
            }
        }
    }

    mesh
}

/// Triangulate a revolution surface face.
fn triangulate_revolution_face(face: &StagedFace, rev: &draper_geometry::RevolutionSurface, params: &TriangulationParams, cache: &EdgeDiscretizationCache) -> TriangleMesh {
    let surface = face.surface.as_ref().cloned().unwrap_or(Surface::Revolution(rev.clone()));

    // Use cached boundary collection WITH UVs for consistency.
    let (boundary_3d, boundary_uvs) = collect_face_boundary_with_uv_from_cache(face, cache, &surface);

    if boundary_3d.is_empty() {
        // No boundary edges — fallback to full revolution grid without cache snapping
        return triangulate_revolution_full(face, rev, params);
    }

    // Collect holes from inner loops
    let (hole_polylines, hole_uvs) = collect_face_holes_with_uv_from_cache(face, cache, &surface);

    crate::parametric_domain::triangulate_surface_consistent(
        &surface,
        &boundary_3d,
        &boundary_uvs,
        &hole_polylines,
        &hole_uvs,
        face.forward,
        params,
    )
}

/// Full revolution triangulation (no boundary edges) — fallback when cache is empty.
fn triangulate_revolution_full(face: &StagedFace, rev: &draper_geometry::RevolutionSurface, params: &TriangulationParams) -> TriangleMesh {
    let mut mesh = TriangleMesh::new();
    let (v_min, v_max) = rev.profile.param_range();

    let surface = face.surface.as_ref().cloned().unwrap_or(Surface::Revolution(rev.clone()));
    let (n_u, n_v) = if params.adaptive {
        crate::adaptive::required_samples(
            &surface, 0.0, 2.0 * PI, v_min, v_max,
            params.max_deviation, params.detail_level,
        )
    } else {
        (params.angular_samples, params.angular_samples)
    };

    for j in 0..=n_v {
        for i in 0..n_u {
            let u = 2.0 * PI * i as f64 / n_u as f64;
            let v = v_min + (v_max - v_min) * j as f64 / n_v as f64;
            let p = crate::edge_cache::deterministic_round_point(rev.point_at(u, v));
            let n = face.surface.as_ref().map(|s| s.normal_at(u, v)).unwrap_or(Direction3d::Z);
            let idx = mesh.add_vertex(p);
            mesh.add_vertex_normal(idx, [n.x, n.y, n.z]);
        }
    }

    for j in 0..n_v {
        for i in 0..n_u {
            let i_next = (i + 1) % n_u;
            let v0 = (j * n_u + i) as u32;
            let v1 = (j * n_u + i_next) as u32;
            let v2 = ((j + 1) * n_u + i_next) as u32;
            let v3 = ((j + 1) * n_u + i) as u32;
            if face.forward {
                mesh.add_triangle(v0, v1, v2);
                mesh.add_triangle(v0, v2, v3);
            } else {
                mesh.add_triangle(v0, v2, v1);
                mesh.add_triangle(v0, v3, v2);
            }
        }
    }

    mesh
}

/// Triangulate an extrusion surface face.
fn triangulate_extrusion_face(face: &StagedFace, ext: &draper_geometry::ExtrusionSurface, params: &TriangulationParams, cache: &EdgeDiscretizationCache) -> TriangleMesh {
    let surface = face.surface.as_ref().cloned().unwrap_or(Surface::Extrusion(ext.clone()));

    // Use cached boundary collection WITH UVs for consistency.
    let (boundary_3d, boundary_uvs) = collect_face_boundary_with_uv_from_cache(face, cache, &surface);

    if boundary_3d.is_empty() {
        // No boundary edges — fallback to full extrusion grid without cache snapping
        return triangulate_extrusion_full(face, ext, params);
    }

    // Collect holes from inner loops
    let (hole_polylines, hole_uvs) = collect_face_holes_with_uv_from_cache(face, cache, &surface);

    crate::parametric_domain::triangulate_surface_consistent(
        &surface,
        &boundary_3d,
        &boundary_uvs,
        &hole_polylines,
        &hole_uvs,
        face.forward,
        params,
    )
}

// ============================================================
// Dedicated Steiner grid triangulators for Offset/Ruled surfaces
// (ROADMAP_VISION_2036.md §2.3 — Sprint 4, Task 3)
// ============================================================

/// Triangulate an OffsetSurface face using a dedicated Steiner grid.
///
/// Instead of approximating the offset surface as NURBS and falling back
/// to generic triangulation, this function:
/// 1. Uses the base surface's UV domain and boundary edges from the cache
/// 2. Calls triangulate_surface_consistent() with the Offset surface
///    (which evaluates S(u,v) = base.point_at(u,v) + distance * base.normal_at(u,v))
/// 3. This preserves the base surface's parametric structure and handles
///    inner contours (holes) correctly
///
/// The surface's point_at() and normal_at() already handle the offset
/// computation, so triangulate_surface_consistent() works directly —
/// no NURBS approximation needed.
fn triangulate_offset_surface_face(
    face: &StagedFace,
    offset: &draper_geometry::OffsetSurface,
    params: &TriangulationParams,
    cache: &EdgeDiscretizationCache,
) -> TriangleMesh {
    let surface = face.surface.as_ref().cloned()
        .unwrap_or(Surface::Offset(offset.clone()));

    // Collect boundary from cache (same as other surface types)
    let (boundary_3d, boundary_uvs) = collect_face_boundary_with_uv_from_cache(face, cache, &surface);

    if boundary_3d.is_empty() {
        // No boundary edges — fall back to generic triangulation
        log::warn!("OffsetSurface face: no boundary edges — falling back to generic triangulation");
        return crate::triangulate_face(face, params);
    }

    // Collect holes from inner loops
    let (hole_polylines, hole_uvs) = collect_face_holes_with_uv_from_cache(face, cache, &surface);

    // Use the consistent triangulation path — it evaluates surface.point_at(u,v)
    // which for OffsetSurface computes base.point_at(u,v) + distance * base.normal_at(u,v)
    crate::parametric_domain::triangulate_surface_consistent(
        &surface,
        &boundary_3d,
        &boundary_uvs,
        &hole_polylines,
        &hole_uvs,
        face.forward,
        params,
    )
}

/// Triangulate a RuledSurface face using a dedicated Steiner grid.
///
/// S(u,v) = (1-v)*curve1.point_at(u) + v*curve2.point_at(u)
///
/// This function samples both curves at the same u-parameters and connects
/// corresponding points with ruled triangles. The boundary edges from the
/// cache ensure watertightness with adjacent faces.
fn triangulate_ruled_surface_face(
    face: &StagedFace,
    ruled: &draper_geometry::RuledSurface,
    params: &TriangulationParams,
    cache: &EdgeDiscretizationCache,
) -> TriangleMesh {
    let surface = face.surface.as_ref().cloned()
        .unwrap_or(Surface::Ruled(ruled.clone()));

    // Collect boundary from cache
    let (boundary_3d, boundary_uvs) = collect_face_boundary_with_uv_from_cache(face, cache, &surface);

    if boundary_3d.is_empty() {
        // No boundary edges — fall back to generic triangulation
        log::warn!("RuledSurface face: no boundary edges — falling back to generic triangulation");
        return crate::triangulate_face(face, params);
    }

    // Collect holes from inner loops
    let (hole_polylines, hole_uvs) = collect_face_holes_with_uv_from_cache(face, cache, &surface);

    // Use the consistent triangulation path — it evaluates surface.point_at(u,v)
    // which for RuledSurface computes (1-v)*curve1(u) + v*curve2(u)
    crate::parametric_domain::triangulate_surface_consistent(
        &surface,
        &boundary_3d,
        &boundary_uvs,
        &hole_polylines,
        &hole_uvs,
        face.forward,
        params,
    )
}

/// Full extrusion triangulation (no boundary edges) — fallback when cache is empty.
fn triangulate_extrusion_full(face: &StagedFace, ext: &draper_geometry::ExtrusionSurface, params: &TriangulationParams) -> TriangleMesh {
    let mut mesh = TriangleMesh::new();

    let (v_min, v_max) = compute_extrusion_v_range(face, ext);
    let (u_min, u_max) = ext.profile.param_range();

    let surface = face.surface.as_ref().cloned().unwrap_or(Surface::Extrusion(ext.clone()));
    let (n_u, n_v) = if params.adaptive {
        crate::adaptive::required_samples(
            &surface, u_min, u_max, v_min, v_max,
            params.max_deviation, params.detail_level,
        )
    } else {
        (params.angular_samples, params.height_samples.max(2))
    };

    for j in 0..=n_v {
        for i in 0..n_u {
            let u = u_min + (u_max - u_min) * i as f64 / (n_u - 1).max(1) as f64;
            let v = v_min + (v_max - v_min) * j as f64 / n_v as f64;
            let p = crate::edge_cache::deterministic_round_point(ext.point_at(u, v));
            mesh.add_vertex(p);
        }
    }

    for j in 0..n_v {
        for i in 0..n_u - 1 {
            let v0 = (j * n_u + i) as u32;
            let v1 = (j * n_u + i + 1) as u32;
            let v2 = ((j + 1) * n_u + i + 1) as u32;
            let v3 = ((j + 1) * n_u + i) as u32;
            if face.forward {
                mesh.add_triangle(v0, v1, v2);
                mesh.add_triangle(v0, v2, v3);
            } else {
                mesh.add_triangle(v0, v2, v1);
                mesh.add_triangle(v0, v3, v2);
            }
        }
    }

    mesh
}

/// NURBS surface triangulation using UV-space earcutr with Newton-Raphson re-projection.
///
/// This function produces high-quality NURBS triangulation by delegating to
/// `parametric_domain::triangulate_surface_consistent()`, which provides:
/// Try strip triangulation for a ruled NURBS surface.
///
/// A ruled NURBS surface (degree 1 in one direction) has two "rails" —
/// the two boundary edges that run along the linear direction. A strip
/// triangulation connects corresponding points on the two rails, creating
/// a ladder-like mesh that uses ALL rim edges.
///
/// This is critical for watertightness: earcutr's generic triangulation
/// often skips rim edges, creating boundary edges in the merged mesh.
/// The strip triangulation guarantees all rim edges are used.
///
/// # Requirements
/// - The boundary must have exactly 4 edges (a quadrilateral UV domain)
/// - The two rails must have the same number of points
/// - No holes
///
/// # Returns
/// Some(mesh) if strip triangulation was applied, None if not applicable.
fn try_strip_triangulation_ruled_nurbs(
    nurbs: &NurbsSurface,
    boundary_points: &[Point3d],
    boundary_uvs: &[Point2d],
    forward: bool,
) -> Option<TriangleMesh> {
    use draper_geometry::{Point3d, Point2d};

    log::debug!(
        "STRIP_ENTER: bnd={} u_deg={} v_deg={} u_range=[{:.3},{:.3}] v_range=[{:.3},{:.3}]",
        boundary_points.len(), nurbs.u_degree, nurbs.v_degree,
        nurbs.u_knots.first().copied().unwrap_or(0.0),
        nurbs.u_knots.last().copied().unwrap_or(0.0),
        nurbs.v_knots.first().copied().unwrap_or(0.0),
        nurbs.v_knots.last().copied().unwrap_or(0.0),
    );

    if boundary_points.is_empty() || boundary_uvs.len() != boundary_points.len() {
        log::debug!("STRIP_EXIT: empty boundary or length mismatch");
        return None;
    }

    // DISABLED: Deduplicate consecutive boundary points
    // This was removing DIFFERENT points from different faces (order-dependent),
    // creating T-junctions and boundary edges between Plane and NURBS faces
    // sharing the same EDGE_CURVE. The edge cache's deterministic rounding
    // already handles FP drift. Duplicate points at edge junctions are handled
    // by the position_map dedup in the mesh builder.
    let deduped_points: Vec<Point3d> = boundary_points.to_vec();
    let deduped_uvs: Vec<Point2d> = boundary_uvs.to_vec();
    let orig_to_dedup: Vec<usize> = (0..boundary_points.len()).collect();
    let boundary_points: &[Point3d] = &deduped_points;
    let boundary_uvs: &[Point2d] = &deduped_uvs;
    log::debug!(
        "STRIP_DEDUP: {} → {} unique points",
        orig_to_dedup.len(), deduped_points.len()
    );

    // Identify the 4 edges of the boundary by finding "corners" — points where
    // the UV direction changes significantly.
    //
    // For a ruled NURBS with u_degree=1, the two rails are at constant u
    // (u_min and u_max), running along v. The other two edges are at constant
    // v (v_min and v_max), running along u.
    //
    // For v_degree=1, the rails are at constant v, running along u.
    let (u_min, u_max) = nurbs.u_range();
    let (v_min, v_max) = nurbs.v_range();
    let u_range = u_max - u_min;
    let v_range = v_max - v_min;

    if u_range < 1e-10 || v_range < 1e-10 {
        return None; // Degenerate surface
    }

    let is_u_ruled = nurbs.u_degree == 1 && nurbs.v_degree > 1;
    let is_v_ruled = nurbs.v_degree == 1 && nurbs.u_degree > 1;

    if !is_u_ruled && !is_v_ruled {
        return None; // Not a ruled surface
    }

    // Find the 4 corners of the UV rectangle: for each combination of
    // (u extreme, v extreme), select the boundary point CLOSEST to that
    // UV corner in normalized parameter distance.
    //
    // The previous approach (any point within 1% of both extremes counts as
    // a corner) over-detected on faces where one parameter range is much
    // larger than the other. For the as1-oc-214 rod surface (u_range=200,
    // v_range=30 → u_tol=2.0), every point of the u-extreme edges qualified
    // as a "corner", 18..107 candidates were found, the == 4 check failed,
    // and the face fell back to the degenerate earcutr polygon fill.
    //
    // Selecting the NEAREST point to each UV rectangle corner is robust to
    // uneven edge sampling: the true corner vertex is at distance 0 (or FP
    // noise), while any other boundary point is strictly farther.
    let mut corner_indices: Vec<usize> = Vec::with_capacity(4);
    for &(uc, vc) in &[(u_min, v_min), (u_min, v_max), (u_max, v_min), (u_max, v_max)] {
        let mut best_i = usize::MAX;
        let mut best_d = f64::MAX;
        for (i, uv) in boundary_uvs.iter().enumerate() {
            let d = ((uv.u - uc).abs() / u_range) + ((uv.v - vc).abs() / v_range);
            if d < best_d {
                best_d = d;
                best_i = i;
            }
        }
        // The selected point must actually be near the UV rectangle corner
        // (each component within 2% of its parameter range). Otherwise the
        // face is not an untrimmed quad patch — bail and let the earcutr
        // path handle it (same failure mode as the old != 4 corners check).
        let uv = boundary_uvs[best_i];
        if (uv.u - uc).abs() > 0.02 * u_range || (uv.v - vc).abs() > 0.02 * v_range {
            log::debug!(
                "STRIP_FAIL: no boundary point near UV corner ({:.4},{:.4}) — closest is ({:.4},{:.4})",
                uc, vc, uv.u, uv.v
            );
            return None;
        }
        corner_indices.push(best_i);
    }

    // The four selections must be distinct boundary points...
    corner_indices.sort_unstable();
    corner_indices.dedup();
    if corner_indices.len() != 4 {
        log::debug!("STRIP_FAIL: UV-corner selection collapsed to {} distinct points", corner_indices.len());
        return None;
    }
    // ...and distinct 3D positions. Corners that come from the same
    // VERTEX_POINT are bit-identical from the edge cache (1 micron check).
    {
        let corner_dist_tol = 1e-6;
        for i in 0..4 {
            for j in (i + 1)..4 {
                let pa = boundary_points[corner_indices[i]];
                let pb = boundary_points[corner_indices[j]];
                let dist = ((pa.x - pb.x).powi(2)
                    + (pa.y - pb.y).powi(2)
                    + (pa.z - pb.z).powi(2)).sqrt();
                if dist < corner_dist_tol {
                    log::debug!(
                        "STRIP_FAIL: corner candidates {} and {} are the same 3D point (dist {:.2e})",
                        corner_indices[i], corner_indices[j], dist
                    );
                    return None;
                }
            }
        }
    }
    // Ascending index order = cyclic boundary order (the boundary is a
    // closed loop, so the 4 corners in index order walk the perimeter).
    log::debug!("STRIP_CORNERS: 4 corners at {:?} (UV-corner nearest selection)", corner_indices);

    // Split the boundary into 4 edges using the corners
    // The edges are: corner[0]→corner[1], corner[1]→corner[2], corner[2]→corner[3], corner[3]→corner[0]
    let n = boundary_points.len();
    let mut edges: Vec<Vec<usize>> = Vec::with_capacity(4);
    for i in 0..4 {
        let start = corner_indices[i];
        let end = corner_indices[(i + 1) % 4];
        let mut edge: Vec<usize> = Vec::new();
        let mut j = start;
        edge.push(j);
        while j != end {
            j = (j + 1) % n;
            edge.push(j);
        }
        edges.push(edge);
    }

    // Identify which edges are the rails
    // For u_ruled: rails are the edges at u_min and u_max (constant u, varying v)
    // For v_ruled: rails are the edges at v_min and v_max (constant v, varying u)
    //
    // Classify each edge by the MEAN UV of all its points (robust to uneven
    // per-edge sampling — a single midpoint index can hit an outlier sample,
    // and edges with very different point counts make midpoint indices land
    // at incomparable positions).
    let mut rail_a_idx: Option<usize> = None;
    let mut rail_b_idx: Option<usize> = None;
    let mut side_a_idx: Option<usize> = None;
    let mut side_b_idx: Option<usize> = None;

    for (ei, edge) in edges.iter().enumerate() {
        if edge.is_empty() {
            return None;
        }
        let mut mean_u = 0.0_f64;
        let mut mean_v = 0.0_f64;
        for &idx in edge {
            mean_u += boundary_uvs[idx].u;
            mean_v += boundary_uvs[idx].v;
        }
        mean_u /= edge.len() as f64;
        mean_v /= edge.len() as f64;

        let at_u_min = (mean_u - u_min).abs() < 0.02 * u_range;
        let at_u_max = (mean_u - u_max).abs() < 0.02 * u_range;
        let at_v_min = (mean_v - v_min).abs() < 0.02 * v_range;
        let at_v_max = (mean_v - v_max).abs() < 0.02 * v_range;

        if is_u_ruled {
            if at_u_min && !at_u_max {
                rail_a_idx = Some(ei);
            } else if at_u_max && !at_u_min {
                rail_b_idx = Some(ei);
            } else if at_v_min || at_v_max {
                if side_a_idx.is_none() {
                    side_a_idx = Some(ei);
                } else {
                    side_b_idx = Some(ei);
                }
            }
        } else {
            // v_ruled
            if at_v_min && !at_v_max {
                rail_a_idx = Some(ei);
            } else if at_v_max && !at_v_min {
                rail_b_idx = Some(ei);
            } else if at_u_min || at_u_max {
                if side_a_idx.is_none() {
                    side_a_idx = Some(ei);
                } else {
                    side_b_idx = Some(ei);
                }
            }
        }
    }

    let rail_a_idx = rail_a_idx?;
    let rail_b_idx = rail_b_idx?;
    let side_a_idx = side_a_idx?;
    let side_b_idx = side_b_idx?;

    let rail_a = &edges[rail_a_idx];
    let rail_b = &edges[rail_b_idx];

    // TEMPORARY DIAGNOSTIC (session-42): full strip dump
    // session-43: was "DRAPER_DUMP_STRIP" (single-P typo, session-40 family)
    // — the gate was SILENT since session-42; canonical name restored.
    let dump_strip = std::env::var("DRAPPER_DUMP_STRIP").is_ok();
    if dump_strip {
        eprintln!(
            "STRIPDUMP: bnd={} u_ruled={} corners={:?} rail_a(edge#{})={} rail_b(edge#{})={} side_a(edge#{})={} side_b(edge#{})={}",
            boundary_points.len(), is_u_ruled, corner_indices,
            rail_a_idx, rail_a.len(), rail_b_idx, rail_b.len(),
            side_a_idx, edges[side_a_idx].len(), side_b_idx, edges[side_b_idx].len()
        );
        for (i, (p, uv)) in boundary_points.iter().zip(boundary_uvs.iter()).enumerate() {
            let tag = if rail_a.contains(&i) {
                "RAIL_A"
            } else if rail_b.contains(&i) {
                "RAIL_B"
            } else if edges[side_a_idx].contains(&i) {
                "SIDE_A"
            } else if edges[side_b_idx].contains(&i) {
                "SIDE_B"
            } else {
                "??"
            };
            eprintln!(
                "STRIPDUMP: pt[{}] {} ({:.5},{:.5},{:.5}) uv=({:.5},{:.5})",
                i, tag, p.x, p.y, p.z, uv.u, uv.v
            );
        }
    }

    // ─── ZIPPER STITCHING OF THE TWO RAILS ────────────────────────────
    //
    // Stitch rail_a and rail_b (reversed to run in the same direction as
    // rail_a) into a triangle strip using ONLY the ORIGINAL boundary
    // points from the edge cache. Watertightness with adjacent faces
    // (caps, the opposite half-cylinder, planes) is guaranteed by
    // construction: every consecutive pair of boundary points becomes a
    // mesh edge, exactly matching the polylines those faces triangulate.
    //
    // The two rails can have DIFFERENT point counts (the edge cache
    // discretizes each EDGE_CURVE independently with chord-error
    // adaptation, e.g., 48 vs 47 points for two congruent end arcs).
    // The zipper walks both rails by arc-length fraction and emits a quad
    // where the fractions align, or a single triangle where one rail is
    // ahead — a classic polyline-to-polyline stitch. NO points are
    // dropped and NO points are interpolated.
    //
    // This replaces the previous even-arc-length RESAMPLE of both rails:
    // resampling discarded most ORIGINAL (chord-adaptive) rail points,
    // replacing them with evenly-spaced interpolated vertices. The
    // original points survived as orphan vertices, and the adjacent
    // faces' meshes (which use the original polylines) no longer shared
    // edges with the strip → T-junctions → boundary-edge explosions
    // (2212 boundary edges on the as1-oc-214 bracket).
    let rail_a_ids: Vec<usize> = rail_a.clone();
    // Reverse rail_b so that rail_b_ids[k] corresponds to rail_a_ids[k]
    // (running the same direction along the surface).
    let rail_b_ids: Vec<usize> = rail_b.iter().rev().copied().collect();

    let na = rail_a_ids.len();
    let nb = rail_b_ids.len();
    if na < 2 || nb < 2 {
        return None;
    }

    // Cumulative arc-length fractions along each rail (3D distances).
    let cum_frac = |rail: &[usize]| -> Vec<f64> {
        let mut cum = vec![0.0_f64];
        for i in 1..rail.len() {
            let p0 = boundary_points[rail[i - 1]];
            let p1 = boundary_points[rail[i]];
            let d = ((p1.x - p0.x).powi(2) + (p1.y - p0.y).powi(2) + (p1.z - p0.z).powi(2)).sqrt();
            cum.push(cum[i - 1] + d);
        }
        let total = *cum.last().unwrap_or(&1.0);
        if total > 1e-15 {
            cum.iter().map(|c| c / total).collect()
        } else {
            (0..rail.len()).map(|i| i as f64 / (rail.len() - 1) as f64).collect()
        }
    };
    let fa = cum_frac(&rail_a_ids);
    let fb = cum_frac(&rail_b_ids);

    // ─── SIDE CHAINS ─────────────────────────────────────────────────
    //
    // The two remaining boundary edges (the "sides") run along the ruling
    // direction of the degree-1 parameterization, so they are STRAIGHT
    // lines in 3D (S(u, v_min) is a ruling from rail_a[0] to rail_b[0]).
    // The edge cache may still discretize them with intermediate points
    // (adjacent faces use those polylines). Thread them into the first
    // and last zipper columns as fans; bail out if a side point is NOT
    // on the ruling line (the surface is not a clean ruled patch).
    let side_chain = |side: &Vec<usize>, from: usize, to: usize| -> Option<Vec<usize>> {
        // Orient the chain from `from` to `to`.
        let mut chain = side.clone();
        if chain.first().copied() != Some(from) {
            chain.reverse();
        }
        if chain.first().copied() != Some(from) || chain.last().copied() != Some(to) {
            return None;
        }
        // Collinearity check against the ruling segment (from → to).
        let p0 = boundary_points[from];
        let p1 = boundary_points[to];
        let seg = (p1.x - p0.x, p1.y - p0.y, p1.z - p0.z);
        let seg_len = (seg.0 * seg.0 + seg.1 * seg.1 + seg.2 * seg.2).sqrt();
        if seg_len < 1e-12 {
            return None;
        }
        let tol = 1e-6 * seg_len + 1e-12;
        for &idx in chain.iter().skip(1).take(chain.len().saturating_sub(2)) {
            let p = boundary_points[idx];
            // Perpendicular distance from p to the line (p0, p1).
            let d = (
                (p.x - p0.x) * seg.1 - (p.y - p0.y) * seg.0,
                (p.x - p0.x) * seg.2 - (p.z - p0.z) * seg.0,
                (p.y - p0.y) * seg.2 - (p.z - p0.z) * seg.1,
            );
            let dist = (d.0 * d.0 + d.1 * d.1 + d.2 * d.2).sqrt() / seg_len;
            if dist > tol {
                log::debug!(
                    "STRIP_FAIL: side point {} deviates {:.2e} from the ruling (tol {:.2e}) — not a ruled patch",
                    idx, dist, tol
                );
                return None;
            }
        }
        Some(chain)
    };

    // Which of the two side edges connects rail_a[0]↔rail_b[0] vs
    // rail_a[na-1]↔rail_b[nb-1]?
    let start_corner_a = rail_a_ids[0];
    let start_corner_b = rail_b_ids[0];
    let end_corner_a = rail_a_ids[na - 1];
    let end_corner_b = rail_b_ids[nb - 1];

    let mut side_a_chain: Option<Vec<usize>> = None;
    let mut side_b_chain: Option<Vec<usize>> = None;
    for &ei in &[side_a_idx, side_b_idx] {
        let edge = &edges[ei];
        let endpoints = (edge.first().copied(), edge.last().copied());
        if endpoints == (Some(start_corner_a), Some(start_corner_b))
            || endpoints == (Some(start_corner_b), Some(start_corner_a))
        {
            side_a_chain = side_chain(edge, start_corner_a, start_corner_b);
        } else if endpoints == (Some(end_corner_a), Some(end_corner_b))
            || endpoints == (Some(end_corner_b), Some(end_corner_a))
        {
            side_b_chain = side_chain(edge, end_corner_a, end_corner_b);
        }
    }
    let side_a_chain = side_a_chain?;
    let side_b_chain = side_b_chain?;

    let mut mesh = TriangleMesh::new();

    // Vertex normal from NURBS derivatives, oriented to match the face's
    // `forward` flag. The geometric surface normal must be NEGATED for
    // reversed faces (same convention as `uv_triangles_to_3d`), otherwise
    // half the cylinder sides shade with inward-pointing normals.
    let oriented_normal = |d: &draper_geometry::SurfaceDerivatives| -> [f64; 3] {
        let n = d.normal();
        if forward {
            [n.x, n.y, n.z]
        } else {
            [-n.x, -n.y, -n.z]
        }
    };

    // Add all ORIGINAL boundary points as vertices (for watertightness with
    // adjacent faces — they share these exact vertices via the edge cache).
    let mut vertex_map: std::collections::HashMap<usize, u32> = std::collections::HashMap::new();
    for (i, p) in boundary_points.iter().enumerate() {
        let vi = mesh.add_vertex(*p);
        // Compute normal from NURBS derivatives
        let uv = boundary_uvs[i];
        let derivs = nurbs.derivatives_at(uv.u, uv.v);
        mesh.add_vertex_normal(vi, oriented_normal(&derivs));
        vertex_map.insert(i, vi);
    }

    // Emit a triangle with winding flipped for reversed faces.
    let dump_emit = dump_strip;
    let emit = |mesh: &mut TriangleMesh, x: u32, y: u32, z: u32| {
        if x == y || y == z || x == z {
            return; // degenerate — skip
        }
        if dump_emit {
            let px = mesh.vertices[x as usize];
            let py = mesh.vertices[y as usize];
            let pz = mesh.vertices[z as usize];
            eprintln!(
                "STRIPEMIT: ({:.5},{:.5},{:.5}) ({:.5},{:.5},{:.5}) ({:.5},{:.5},{:.5})",
                px.x, px.y, px.z, py.x, py.y, py.z, pz.x, pz.y, pz.z
            );
        }
        if forward {
            mesh.add_triangle(x, y, z);
        } else {
            mesh.add_triangle(x, z, y);
        }
    };

    // Replace triangle (P, apex, R) — whose boundary edge (P→R) carries the
    // chain c[0]=P … c[last]=R — with a fan (c_k, apex, c_{k+1}).
    // Preserves the winding of the triangle it replaces.
    let emit_fan = |mesh: &mut TriangleMesh, chain: &[usize], apex: u32, emit: &dyn Fn(&mut TriangleMesh, u32, u32, u32)| {
        for w in 0..chain.len().saturating_sub(1) {
            let ck = vertex_map[&chain[w]];
            let ck1 = vertex_map[&chain[w + 1]];
            emit(mesh, ck, apex, ck1);
        }
    };

    // Same, but with the OPPOSITE winding: (apex, c_k, c_{k+1}). Used for
    // the LAST column, where the replaced triangle is (apex, c_0, c_last)
    // — the chain runs Q→R in the triangle (P, Q, R) there instead of P→R,
    // so the fan orientation flips.
    let emit_fan_rev = |mesh: &mut TriangleMesh, chain: &[usize], apex: u32, emit: &dyn Fn(&mut TriangleMesh, u32, u32, u32)| {
        for w in 0..chain.len().saturating_sub(1) {
            let ck = vertex_map[&chain[w]];
            let ck1 = vertex_map[&chain[w + 1]];
            emit(mesh, apex, ck, ck1);
        }
    };

    let a_id = |i: usize| vertex_map[&rail_a_ids[i]];
    let b_id = |j: usize| vertex_map[&rail_b_ids[j]];

    // ─── ZIPPER WALK ─────────────────────────────────────────────────
    //
    // Invariant at the top of each step: column (i, j) is closed on the
    // left by the edge (a_i, b_j) and must be closed on the right by
    // either (a_{i+1}, b_j), (a_i, b_{j+1}) or (a_{i+1}, b_{j+1}).
    // Compare the NEXT arc-length fractions to decide which:
    //   fa[i+1] ≈ fb[j+1] → quad      (a_i, a_{i+1}, b_{j+1}, b_j)
    //   fa[i+1] < fb[j+1] → tri-a     (a_i, a_{i+1}, b_j)
    //   fb[j+1] < fa[i+1] → tri-b     (a_i, b_{j+1}, b_j)
    // ε scaled to the rail sampling density so near-equal fractions
    // (congruent arcs sampled 48 vs 47) still zip as quads.
    let eps = 0.25 / (na.max(nb)) as f64;
    let mut i = 0usize;
    let mut j = 0usize;
    while i + 1 < na || j + 1 < nb {
        let next_a = i + 1 < na;
        let next_b = j + 1 < nb;
        let (adv_a, adv_b) = match (next_a, next_b) {
            (true, true) => {
                let da = fa[i + 1];
                let db = fb[j + 1];
                if (da - db).abs() <= eps {
                    (true, true)
                } else if da < db {
                    (true, false)
                } else {
                    (false, true)
                }
            }
            (true, false) => (true, false),
            (false, true) => (false, true),
            (false, false) => break,
        };

        let is_first_column = i == 0 && j == 0;
        let is_last_column =
            (i + adv_a as usize + 1 >= na) && (j + adv_b as usize + 1 >= nb);

        if adv_a && adv_b {
            // Quad (a_i, a_{i+1}, b_{j+1}, b_j) → two triangles.
            let a0 = a_id(i);
            let a1 = a_id(i + 1);
            let b0 = b_id(j);
            let b1 = b_id(j + 1);
            // T1 = (a0, a1, b1): boundary edge (a1, b1) — carries the
            // side_b chain when this is the LAST column. The replaced
            // triangle is (a0, a1, b1) = (apex, c_0, c_last) → reversed
            // fan winding.
            if is_last_column && side_b_chain.len() > 2 {
                emit_fan_rev(&mut mesh, &side_b_chain, a0, &emit);
            } else {
                emit(&mut mesh, a0, a1, b1);
            }
            // T2 = (a0, b1, b0): boundary edge (a0, b0) — carries the
            // side_a chain when this is the FIRST column.
            if is_first_column && side_a_chain.len() > 2 {
                emit_fan(&mut mesh, &side_a_chain, b1, &emit);
            } else {
                emit(&mut mesh, a0, b1, b0);
            }
            i += 1;
            j += 1;
        } else if adv_a {
            // Triangle (a_i, a_{i+1}, b_j): boundary edge (a0, b0) when
            // first column; boundary edge (a_{i+1}, b_j) when last.
            let a0 = a_id(i);
            let a1 = a_id(i + 1);
            let b0 = b_id(j);
            if is_first_column && side_a_chain.len() > 2 {
                emit_fan(&mut mesh, &side_a_chain, a1, &emit);
            } else if is_last_column && side_b_chain.len() > 2 {
                emit_fan_rev(&mut mesh, &side_b_chain, a0, &emit);
            } else {
                emit(&mut mesh, a0, a1, b0);
            }
            i += 1;
        } else {
            // Triangle (a_i, b_{j+1}, b_j): boundary edge (a0, b0) when
            // first column; boundary edge (a_i, b_{j+1}) when last.
            let a0 = a_id(i);
            let b0 = b_id(j);
            let b1 = b_id(j + 1);
            if is_first_column && side_a_chain.len() > 2 {
                emit_fan(&mut mesh, &side_a_chain, b1, &emit);
            } else if is_last_column && side_b_chain.len() > 2 {
                emit_fan_rev(&mut mesh, &side_b_chain, b0, &emit);
            } else {
                emit(&mut mesh, a0, b1, b0);
            }
            j += 1;
        }
    }

    // ─── BOUNDARY EDGE VERIFICATION ───────────────────────────────────
    //
    // The zipper covers every consecutive boundary pair on the rails
    // (they are quad/triangle edges by construction) and the side chains
    // are threaded as fans, so the face boundary is fully present. Verify
    // and BAIL OUT to the earcutr path if anything is missing — the old
    // "closest-interior-vertex fill" patched gaps with garbage slivers
    // that produced non-manifold edges and shading artifacts.
    {
        let n_bnd = boundary_points.len();
        let mut mesh_edges: std::collections::HashSet<(u32, u32)> = std::collections::HashSet::new();
        for tri in &mesh.triangles {
            for k in 0..3 {
                let a = tri[k];
                let b = tri[(k + 1) % 3];
                mesh_edges.insert((a.min(b), a.max(b)));
            }
        }
        let mut missing = 0usize;
        for i in 0..n_bnd {
            let va = vertex_map[&i];
            let vb = vertex_map[&((i + 1) % n_bnd)];
            if va == vb {
                continue;
            }
            if !mesh_edges.contains(&(va.min(vb), va.max(vb))) {
                missing += 1;
            }
        }
        if missing > 0 {
            log::debug!(
                "STRIP_FAIL: {} of {} boundary edges missing after zipper — falling back to earcutr",
                missing, n_bnd
            );
            return None;
        }
    }

    log::debug!(
        "STRIP_BUILD: rails {}×{} (zipper), sides {}/{} pts, {} triangles",
        na, nb, side_a_chain.len(), side_b_chain.len(),
        mesh.triangle_count()
    );

    // NOTE: The side cap fan triangulation was REMOVED.
    //
    // Previously, this code added fan triangles for the side edges (the edges
    // at v_min and v_max for u_ruled surfaces, or u_min and u_max for v_ruled).
    // The fan triangulation created SPURIOUS triangles that:
    // 1. Overlapped with the strip triangles (which already cover the surface)
    // 2. Created non-manifold edges (3+ triangles sharing an edge)
    // 3. Produced inconsistent results depending on face processing order
    //
    // For ruled NURBS surfaces, the sides are STRAIGHT LINES (because the
    // surface is ruled in one direction). The strip triangulation already
    // uses the endpoints of the sides (via the rail endpoints). If the edge
    // cache produces intermediate points on the sides (which are collinear),
    // those points are added as vertices but not used in any triangle.
    //
    // This is correct behavior: the intermediate side points are collinear
    // and don't affect the surface geometry. They're shared with adjacent
    // faces via the edge cache, ensuring watertightness.

    log::debug!(
        "strip_triangulation: created {} triangles (rails: {} and {} pts, sides: {} and {} pts)",
        mesh.triangle_count(),
        na, nb,
        side_a_chain.len(),
        side_b_chain.len(),
    );

    Some(mesh)
}

/// s119: MONOTONE-BAND ZIPPER for coiled thin ruled ribbons (helical bands).
///
/// MEASURED STRUCTURE (s119, forensics/s119/): the ribbon faces that
/// `nurbs_ribbon_chain_projection` accepts are NOT axis-aligned UV
/// sub-rectangles — they are HELICAL BANDS whose UV domain is a
/// PARALLELOGRAM: two long rails at (nearly) constant v (e.g. Spit
/// #31360 f25: top u∈[41,515] at v=1.0, bottom u∈[61,534] at v≈0.129)
/// closed by two SLANTED runout sides (the helix lead displaces u by
/// ~19.3 across the band width). The legacy
/// `try_strip_triangulation_ruled_nurbs` corner check (nearest point
/// to the 4 rectangle corners, 2% tolerance) rejects these BY
/// CONSTRUCTION — the slanted corners sit far outside the 2% corner
/// zones — and even a face-bbox retry cannot fix it (Vulcan #10220
/// f25's UV bbox v_min is polluted to 0.074 by drifted notch points
/// while the real band bottom is v≈0.1725).
///
/// The correct correspondence for a v-ruled band is PARAMETRIC, not
/// arc-length: the ruling S(u, ·) connects rail points with the SAME
/// u. This function therefore performs a classic MONOTONE-POLYGON
/// TRIANGULATION in the (u, v) domain:
///   1. split the boundary loop at the global u-min/u-max runs into
///      two u-monotone chains (upper and lower boundary of the band),
///   2. sweep both chains in ascending u, emitting a quad (2 tris)
///      where both advance and a triangle where one does — every
///      crossbar connects points at (nearly) the same u, i.e. lies
///      along a ruling ON the surface, never cutting across the coil
///      bundle (the failure mode of the arc-length zipper, the CDT
///      lattice and the 3D ear-clip alike),
///   3. thread the extreme-run points (vertical closing sides, e.g.
///      Vulcan f27's u=0 ruling) as fans into the first/last column,
///      exactly like the legacy strip's side chains.
///
/// Never-worsen guards (each returns None → the caller falls through
/// to the legacy strip/CDT/ear-clip path):
///   - the s117 criterion `nurbs_ribbon_chain_projection`
///     (s122-п.2: DEFAULT ON; kill-switch DRAPPER_RIBBON_CHAIN=0
///     disables the whole chain+zipper layer → pre-s122 default
///     bit-exactly),
///     plus its own kill-switch DRAPPER_RIBBON_ZIPPER=0;
///   - strict u-monotonicity of both chains (Vulcan f25's notch with
///     drifted UVs doubles back in u → rejected);
///   - reprojection consistency: p90 of |P − S(uv)| must be within
///     3× of the median (Vulcan f27: 21% of points carry coil-jumped
///     UVs with ~6× the clean error → rejected; Spit #31360/#31359's
///     563/225-span ribbons measure clean);
///   - per-triangle UV orientation must match the polygon's signed
///     area (detects chain crossings / self-intersection);
///   - per-triangle 3D diameter must be within 3× of the local
///     derivative-scale of its UV cell (catches cross-bundle chords
///     on narrow bands where a drifted UV slipped past the p90 gate);
///   - full boundary-edge coverage after the sweep (watertightness).
pub fn try_ribbon_monotone_zipper(
    nurbs: &NurbsSurface,
    boundary_points: &[Point3d],
    boundary_uvs: &[Point2d],
    forward: bool,
) -> Option<TriangleMesh> {
    // Kill-switch for this emitter alone (evaluated inside chain mode).
    if std::env::var("DRAPPER_RIBBON_ZIPPER").as_deref() == Ok("0") {
        return None;
    }
    // s120 forensic dump switch (read-only; see the dump block near the
    // end of this function). Off in default/production runs.
    let dump_zipper = std::env::var("DRAPPER_DUMP_ZIPPER").is_ok();
    // The s117 chain-projection criterion: env-gated (OPT-IN), thin
    // ruled ribbon, ruling width above the merge tolerance. In default
    // builds this returns false immediately → bit-identical behavior.
    if !crate::nurbs_ribbon_chain_projection(nurbs) {
        return None;
    }

    let n = boundary_points.len();
    if n < 4 || boundary_uvs.len() != n {
        return None;
    }

    // Ruled direction (mirrors the criterion's classification).
    let (u0, u1) = nurbs.u_range();
    let (v0, v1) = nurbs.v_range();
    let u_span = u1 - u0;
    let v_span = v1 - v0;
    let v_ruled = nurbs.v_degree == 1 && v_span < 10.0 && u_span >= 10.0;
    let u_ruled = !v_ruled && nurbs.u_degree == 1 && u_span < 10.0 && v_span >= 10.0;
    if !v_ruled && !u_ruled {
        return None;
    }
    // L = the long coordinate (the sweep direction), S = the ruled one.
    let l_of = |uv: &Point2d| if v_ruled { uv.u } else { uv.v };
    let s_of = |uv: &Point2d| if v_ruled { uv.v } else { uv.u };

    // ── Reprojection consistency gate (drift detector) ────────────────
    let mut errs: Vec<f64> = Vec::with_capacity(n);
    for (p, uv) in boundary_points.iter().zip(boundary_uvs.iter()) {
        let sp = nurbs.point_at(uv.u, uv.v);
        errs.push(p.distance_to(&sp));
    }
    let mut sorted_errs = errs.clone();
    sorted_errs.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let e_med = sorted_errs[n / 2];
    let e_p90 = sorted_errs[((n as f64 * 0.9) as usize).min(n - 1)];
    if e_p90 > 3.0 * e_med.max(1e-6) {
        log::debug!(
            "RIBBON_ZIPPER: reprojection drift (median {:.2e}, p90 {:.2e}) — bail",
            e_med, e_p90
        );
        return None;
    }

    // ── Global L extremes and their tie runs ──────────────────────────
    let mut l_min = f64::MAX;
    let mut l_max = f64::MIN;
    for uv in boundary_uvs.iter() {
        let l = l_of(uv);
        if l < l_min { l_min = l; }
        if l > l_max { l_max = l; }
    }
    let l_span = l_max - l_min;
    if l_span <= 0.0 {
        return None;
    }
    let tie_tol = l_span * 1e-9;
    let is_min_tie: Vec<bool> = boundary_uvs.iter()
        .map(|uv| (l_of(uv) - l_min).abs() <= tie_tol)
        .collect();
    let is_max_tie: Vec<bool> = boundary_uvs.iter()
        .map(|uv| (l_max - l_of(uv)).abs() <= tie_tol)
        .collect();

    // Rotate the loop so index 0 is a non-tie for BOTH extremes (the
    // runs must not wrap the array). If no such index exists, the loop
    // is degenerate (only extreme points) — bail.
    let origin = (0..n).find(|&i| !is_min_tie[i] && !is_max_tie[i])?;
    let rot: Vec<usize> = (0..n).map(|k| (origin + k) % n).collect();
    let is_min_tie: Vec<bool> = rot.iter().map(|&i| is_min_tie[i]).collect();
    let is_max_tie: Vec<bool> = rot.iter().map(|&i| is_max_tie[i]).collect();

    // Each tie set must be ONE contiguous cyclic run (now a contiguous
    // interval not touching index 0).
    let run_bounds = |flags: &[bool]| -> Option<(usize, usize)> {
        let first = flags.iter().position(|&f| f)?;
        let last = flags.iter().rposition(|&f| f)?;
        if flags.iter().skip(first).take(last - first + 1).all(|&f| f) {
            Some((first, last))
        } else {
            None
        }
    };
    let (min_s, min_e) = run_bounds(&is_min_tie)?;
    let (max_s, max_e) = run_bounds(&is_max_tie)?;

    // Run endpoints in loop order: the min run [min_s..=min_e] connects
    // the START of one chain to the START of the other; the max run
    // [max_s..=max_e] connects the two chain ENDs.
    //   chain_lower (ascending L) = forward walk min_e → max_s,
    //   chain_upper (ascending L) = reverse of forward walk max_e → min_s.
    let q0 = min_s; // upper chain start (min run's first point)
    let qm = min_e; // lower chain start (min run's last point)
    let r0 = max_s; // lower chain end (max run's first point)
    let rk = max_e; // upper chain end (max run's last point)
    if q0 == qm && r0 == rk && n <= 2 {
        return None;
    }
    let walk_fwd = |from: usize, to: usize| -> Vec<usize> {
        let mut v = Vec::new();
        let mut i = from;
        v.push(i);
        while i != to {
            i = (i + 1) % n;
            v.push(i);
        }
        v
    };
    let lower_raw = walk_fwd(qm, r0); // ascending L (min → max)
    let upper_raw = walk_fwd(rk, q0); // DESCENDING L (max → min)
    let mut upper = upper_raw;
    upper.reverse(); // ascending L
    let lower = lower_raw;

    if upper.len() < 2 || lower.len() < 2 {
        return None;
    }

    // ── Strict monotonicity of both chains ────────────────────────────
    let mono_ok = |chain: &[usize]| -> bool {
        for w in 1..chain.len() {
            let lp = l_of(&boundary_uvs[rot[chain[w - 1]]]);
            let lc = l_of(&boundary_uvs[rot[chain[w]]]);
            if lc < lp - tie_tol {
                return false;
            }
        }
        true
    };
    if !mono_ok(&upper) || !mono_ok(&lower) {
        log::debug!("RIBBON_ZIPPER: non-monotone chain (notch or UV drift) — bail");
        return None;
    }

    // UV polygon orientation (shoelace over the loop in the given
    // order, in (L, S) coordinates).
    let mut sigma = 0.0f64;
    for k in 0..n {
        let a = &boundary_uvs[rot[k]];
        let b = &boundary_uvs[rot[(k + 1) % n]];
        sigma += l_of(a) * s_of(b) - l_of(b) * s_of(a);
    }
    if sigma.abs() < 1e-12 {
        return None; // degenerate polygon
    }

    // ── Reflex-side extraction ────────────────────────────────────────
    //
    // The head-based sweep below is only correct for chains that are
    // CONVEX toward the interior. The rails are (helices at nearly
    // constant S — no reflex vertices), but the RUNOUT side curves can
    // bulge INTO the band (reflex): a plain sweep triangle then wraps
    // the bulge and overlaps the neighbour (s119 lesson, caught by the
    // unit test: zipped area 79.955 > polygon 79.595). Reflex vertices
    // are therefore split off into SIDE chains at the two ends and
    // threaded as fans into the first/last column — exactly like the
    // constant-L extreme runs below.
    let s_mid = |chain: &[usize]| s_of(&boundary_uvs[rot[chain[chain.len() / 2]]]);
    let upper_is_higher = s_mid(&upper) > s_mid(&lower);
    let mut s_lo = f64::MAX;
    let mut s_hi = f64::MIN;
    for uv in boundary_uvs.iter() {
        let s = s_of(uv);
        if s < s_lo { s_lo = s; }
        if s > s_hi { s_hi = s; }
    }
    let s_band = (s_hi - s_lo).max(1e-12);
    let reflex_tol = 0.01 * s_band;
    // reflex[k]: vertex k bulges toward the polygon interior (above the
    // chord (k-1, k+1) for the lower-S chain, below it for the higher).
    let reflex_flags = |chain: &[usize], interior_above: bool| -> Vec<bool> {
        (0..chain.len())
            .map(|k| {
                if k == 0 || k + 1 >= chain.len() {
                    return false;
                }
                let a = &boundary_uvs[rot[chain[k - 1]]];
                let b = &boundary_uvs[rot[chain[k]]];
                let c = &boundary_uvs[rot[chain[k + 1]]];
                let (la, lb, lc) = (l_of(a), l_of(b), l_of(c));
                let t = if lc > la {
                    ((lb - la) / (lc - la)).clamp(0.0, 1.0)
                } else {
                    0.5
                };
                let s_seg = s_of(a) + t * (s_of(c) - s_of(a));
                let dev = s_of(b) - s_seg;
                if interior_above {
                    dev > reflex_tol
                } else {
                    dev < -reflex_tol
                }
            })
            .collect()
    };
    let up_reflex = reflex_flags(&upper, !upper_is_higher);
    let lo_reflex = reflex_flags(&lower, upper_is_higher);
    // Split each chain into [leading side | core | trailing side].
    // Returns None on middle reflex vertices (notched rail) — those
    // need a stack-based sweep, out of scope (conservative reject).
    let side_split = |flags: &[bool]| -> Option<(usize, usize, usize, usize)> {
        let len = flags.len();
        if len < 3 {
            return Some((0, 0, len - 1, 0)); // too short to be reflex
        }
        // Leading run: interior vertices flags[1..=lead] are reflex.
        let mut lead = 0usize;
        while lead + 1 < len - 1 && flags[lead + 1] {
            lead += 1;
        }
        // Trailing run: interior vertices flags[len-2-trail..=len-2].
        let mut trail = 0usize;
        while trail + 1 < len - 1 && flags[len - 2 - trail] {
            trail += 1;
        }
        for k in (lead + 1)..=(len - 2 - trail) {
            if flags[k] {
                log::debug!("RIBBON_ZIPPER: middle reflex vertex at chain pos {} — bail", k);
                return None;
            }
        }
        // Leading side = chain[0..=lead+1] (lead+2 pts); trailing side =
        // chain[len-2-trail..=len-1] (trail+2 pts); core between.
        Some((
            lead,
            if lead > 0 { lead + 1 } else { 0 },
            if trail > 0 { len - 2 - trail } else { len - 1 },
            trail,
        ))
    };
    let (up_lead, up_core_s, up_core_e, up_trail) = side_split(&up_reflex)?;
    let (lo_lead, lo_core_s, lo_core_e, lo_trail) = side_split(&lo_reflex)?;
    // One side per column edge only: two-sided columns (both chains
    // reflex at the same end, or a reflex side next to a multi-point
    // extreme run) form lens regions the single fan cannot express.
    let min_run: Vec<usize> = (min_s..=min_e).collect();
    let max_run: Vec<usize> = (max_s..=max_e).collect();
    if (up_lead > 0 && lo_lead > 0)
        || (up_trail > 0 && lo_trail > 0)
        || (min_run.len() > 2 && (up_lead > 0 || lo_lead > 0))
        || (max_run.len() > 2 && (up_trail > 0 || lo_trail > 0))
    {
        log::debug!("RIBBON_ZIPPER: two-sided or run+side column — bail");
        return None;
    }

    // ── Monotone sweep over the convex cores ──────────────────────────
    let upper_core = &upper[up_core_s..=up_core_e];
    let lower_core = &lower[lo_core_s..=lo_core_e];
    let na = upper_core.len();
    let nb = lower_core.len();
    if na < 2 || nb < 2 {
        return None;
    }
    let mut tris: Vec<(usize, usize, usize)> = Vec::with_capacity(na + nb);
    let mut i = 1usize;
    let mut j = 1usize;
    while i < na || j < nb {
        let la = if i < na { l_of(&boundary_uvs[rot[upper_core[i]]]) } else { f64::INFINITY };
        let lb = if j < nb { l_of(&boundary_uvs[rot[lower_core[j]]]) } else { f64::INFINITY };
        let adv_a = i < na && la <= lb;
        let adv_b = j < nb && lb <= la;
        let ha = i - 1; // current upper head
        let hb = j - 1; // current lower head
        if adv_a && adv_b {
            tris.push((upper_core[ha], upper_core[i], lower_core[j]));
            tris.push((upper_core[ha], lower_core[j], lower_core[hb]));
            i += 1;
            j += 1;
        } else if adv_a {
            tris.push((upper_core[ha], upper_core[i], lower_core[hb]));
            i += 1;
        } else {
            tris.push((upper_core[ha], lower_core[j], lower_core[hb]));
            j += 1;
        }
    }

    // ── Side fans (extreme runs + reflex runout sides) ────────────────
    // Each column crossbar (first: upper_core[0] ↔ lower_core[0], last:
    // the two core ends) may carry ONE side chain: either the constant-L
    // extreme run or a reflex runout side. The runout sides are curves,
    // so NO collinearity requirement — unlike the legacy strip's
    // straight-ruling side chains.
    let fan_into = |tris: &mut Vec<(usize, usize, usize)>,
                    edge: (usize, usize),
                    run: &Vec<usize>| {
        if run.len() <= 2 {
            return; // single point or a plain edge — nothing to thread
        }
        // Find the triangle carrying the (a, b) edge.
        let (a, b) = edge;
        let pos = tris.iter().position(|&(x, y, z)| {
            (x == a && (y == b || z == b)) || (y == a && (x == b || z == b))
                || (z == a && (x == b || y == b))
        });
        if let Some(idx) = pos {
            let (tx, ty, tz) = tris[idx];
            let apex = if tx != a && tx != b {
                tx
            } else if ty != a && ty != b {
                ty
            } else {
                tz
            };
            tris.remove(idx);
            for w in 0..run.len() - 1 {
                tris.push((run[w], apex, run[w + 1]));
            }
        }
    };
    // First column: extreme run, or the (single) reflex leading side.
    if min_run.len() > 2 {
        fan_into(&mut tris, (upper_core[0], lower_core[0]), &min_run);
    } else if up_lead > 0 {
        let side: Vec<usize> = upper[..up_core_s + 1].to_vec();
        fan_into(&mut tris, (upper_core[0], lower_core[0]), &side);
    } else if lo_lead > 0 {
        let side: Vec<usize> = lower[..lo_core_s + 1].to_vec();
        fan_into(&mut tris, (upper_core[0], lower_core[0]), &side);
    }
    // Last column: extreme run, or the (single) reflex trailing side.
    if max_run.len() > 2 {
        fan_into(&mut tris, (lower_core[nb - 1], upper_core[na - 1]), &max_run);
    } else if up_trail > 0 {
        let side: Vec<usize> = upper[up_core_e..].to_vec();
        fan_into(&mut tris, (lower_core[nb - 1], upper_core[na - 1]), &side);
    } else if lo_trail > 0 {
        let side: Vec<usize> = lower[lo_core_e..].to_vec();
        fan_into(&mut tris, (lower_core[nb - 1], upper_core[na - 1]), &side);
    }

    // ── Per-triangle checks: degeneracy, orientation, 3D diameter ────
    let p3 = |ri: usize| boundary_points[rot[ri]];
    let uv_of = |ri: usize| boundary_uvs[rot[ri]];
    let dist3 = |a: Point3d, b: Point3d| a.distance_to(&b);
    let mut checked: Vec<(usize, usize, usize)> = Vec::with_capacity(tris.len());
    for &(ta, tb, tc) in tris.iter() {
        if ta == tb || tb == tc || ta == tc {
            continue; // collapsed column (shared extreme vertex) — its
                      // chain edges are covered by the neighbouring tris
        }
        // UV orientation must match the polygon's.
        let uva = uv_of(ta);
        let uvb = uv_of(tb);
        let uvc = uv_of(tc);
        let area2 = (l_of(&uvb) - l_of(&uva)) * (s_of(&uvc) - s_of(&uva))
            - (l_of(&uvc) - l_of(&uva)) * (s_of(&uvb) - s_of(&uva));
        if area2.abs() < 1e-15 {
            // Collinear in UV: only legitimate if also 3D-collinear
            // (all on one ruling) — then it is degenerate and would die
            // in the merge anyway; reject otherwise.
            let pa = p3(ta);
            let pb = p3(tb);
            let pc = p3(tc);
            let e1 = (pb.x - pa.x, pb.y - pa.y, pb.z - pa.z);
            let e2 = (pc.x - pa.x, pc.y - pa.y, pc.z - pa.z);
            let cr = (
                e1.1 * e2.2 - e1.2 * e2.1,
                e1.2 * e2.0 - e1.0 * e2.2,
                e1.0 * e2.1 - e1.1 * e2.0,
            );
            let area3 = (cr.0 * cr.0 + cr.1 * cr.1 + cr.2 * cr.2).sqrt() * 0.5;
            let scale = dist3(pa, pb).max(dist3(pb, pc)).max(dist3(pa, pc)).max(1e-12);
            if area3 <= 1e-9 * scale * scale {
                continue; // 3D-collinear → skip the degenerate triangle
            }
            log::debug!("RIBBON_ZIPPER: zero-UV-area non-collinear triangle — bail");
            return None;
        }
        let (mut x, mut y, mut z) = (ta, tb, tc);
        // UV bbox (order-independent; used for the s120 colinearity
        // ratio below and the derivative-scale cell further down).
        let lu = (l_of(&uva)).min(l_of(&uvb)).min(l_of(&uvc));
        let hu = (l_of(&uva)).max(l_of(&uvb)).max(l_of(&uvc));
        let ls = (s_of(&uva)).min(s_of(&uvb)).min(s_of(&uvc));
        let hs = (s_of(&uva)).max(s_of(&uvb)).max(s_of(&uvc));
        // s120: near-colinear slivers carry NOISE-SIGN UV areas. They
        // arise when one chain races ahead while the opposite head sits
        // on a SHARED pointed-end vertex (a single-point extreme run:
        // the helical band's runout tops, f11/f13 #31359, f25 #31360):
        // the single-step sweep forms degenerate into apex-anchored
        // strips along the leaving chain, colinear in (L,S). Their own
        // area sign is rail/runout wiggle noise, so the individual
        // sigma-flip orients them inconsistently — same-direction
        // shared spokes that surface as REAL WINDING-FLIP census pairs
        // (h≈0.02). For such slivers orient by the LOOP rule instead:
        // loop-adjacent (boundary) edges must run forward in rot order
        // — the boundary direction is the reliable local orientation
        // signal (it is exactly what sigma aggregates over the loop,
        // and it is consistent with the sigma-normalized wedge
        // neighbour across the shared spoke).
        let colin = area2.abs() <= 1e-2 * ((hu - lu) * (hs - ls)).max(1e-15);
        let mut oriented_by_loop = false;
        if colin {
            let fwd = |a: usize, b: usize| (b + n - a) % n == 1;
            let (mut f, mut bw) = (0usize, 0usize);
            for (a, b) in [(ta, tb), (tb, tc), (tc, ta)] {
                if fwd(a, b) {
                    f += 1;
                } else if fwd(b, a) {
                    bw += 1;
                }
            }
            if f + bw > 0 {
                oriented_by_loop = true;
                if bw > f {
                    // All boundary edges currently run backward —
                    // reverse the cycle. (f == bw is impossible for a
                    // non-degenerate triangle: two loop-adjacent edges
                    // of one cycle always agree in direction.)
                    std::mem::swap(&mut y, &mut z);
                }
            }
        }
        if !oriented_by_loop && (area2 > 0.0) != (sigma > 0.0) {
            std::mem::swap(&mut y, &mut z);
        }
        // 3D diameter vs the local derivative scale of the UV cell
        // (cross-bundle chord detector).
        let (cu, cv) = if v_ruled {
            ((lu + hu) * 0.5, (ls + hs) * 0.5)
        } else {
            ((ls + hs) * 0.5, (lu + hu) * 0.5)
        };
        let d = nurbs.derivatives_at(cu, cv);
        let dl = if v_ruled {
            (d.du.x * d.du.x + d.du.y * d.du.y + d.du.z * d.du.z).sqrt()
        } else {
            (d.dv.x * d.dv.x + d.dv.y * d.dv.y + d.dv.z * d.dv.z).sqrt()
        };
        let ds = if v_ruled {
            (d.dv.x * d.dv.x + d.dv.y * d.dv.y + d.dv.z * d.dv.z).sqrt()
        } else {
            (d.du.x * d.du.x + d.du.y * d.du.y + d.du.z * d.du.z).sqrt()
        };
        let expected = dl * (hu - lu) + ds * (hs - ls);
        let pa = p3(x);
        let pb = p3(y);
        let pc = p3(z);
        let actual = dist3(pa, pb).max(dist3(pb, pc)).max(dist3(pa, pc));
        if actual > 3.0 * expected.max(1e-9) {
            log::debug!(
                "RIBBON_ZIPPER: triangle 3D diameter {:.3} >> cell scale {:.3} (cross-bundle chord) — bail",
                actual, expected
            );
            return None;
        }
        checked.push((x, y, z));
    }
    if checked.is_empty() {
        return None;
    }

    // ── Build the mesh ────────────────────────────────────────────────
    let mut mesh = TriangleMesh::new();
    let mut vertex_map: std::collections::HashMap<usize, u32> = std::collections::HashMap::new();
    let oriented_normal = |d: &draper_geometry::SurfaceDerivatives| -> [f64; 3] {
        let nn = d.normal();
        if forward {
            [nn.x, nn.y, nn.z]
        } else {
            [-nn.x, -nn.y, -nn.z]
        }
    };
    for &ri in rot.iter() {
        let vi = mesh.add_vertex(boundary_points[ri]);
        let d = nurbs.derivatives_at(boundary_uvs[ri].u, boundary_uvs[ri].v);
        mesh.add_vertex_normal(vi, oriented_normal(&d));
        vertex_map.insert(ri, vi);
    }

    // Global winding: the UV-normalized triangles are consistently
    // oriented in the polygon; decide the 3D flip from the first
    // triangle against the oriented surface normal.
    let (t0a, t0b, t0c) = checked[0];
    let p0 = boundary_points[rot[t0a]];
    let p1 = boundary_points[rot[t0b]];
    let p2 = boundary_points[rot[t0c]];
    let e1 = (
        p1.x - p0.x,
        p1.y - p0.y,
        p1.z - p0.z,
    );
    let e2 = (
        p2.x - p0.x,
        p2.y - p0.y,
        p2.z - p0.z,
    );
    let nrm = (
        e1.1 * e2.2 - e1.2 * e2.1,
        e1.2 * e2.0 - e1.0 * e2.2,
        e1.0 * e2.1 - e1.1 * e2.0,
    );
    let uv0 = boundary_uvs[rot[t0a]];
    let uv1 = boundary_uvs[rot[t0b]];
    let uv2 = boundary_uvs[rot[t0c]];
    let cc = (
        (uv0.u + uv1.u + uv2.u) / 3.0,
        (uv0.v + uv1.v + uv2.v) / 3.0,
    );
    let d0 = nurbs.derivatives_at(cc.0, cc.1);
    let sn = d0.normal();
    let sn_oriented = if forward {
        [sn.x, sn.y, sn.z]
    } else {
        [-sn.x, -sn.y, -sn.z]
    };
    let dot = nrm.0 * sn_oriented[0] + nrm.1 * sn_oriented[1] + nrm.2 * sn_oriented[2];
    let flip = dot < 0.0;
    // s120: confidence of the global flip decision (|dot| vs the
    // normal magnitudes). A dot near 0 means the first checked
    // triangle is nearly perpendicular to the surface — the flip is
    // then a coin flip and the whole face's winding hangs on it.
    let nrm_len = (nrm.0 * nrm.0 + nrm.1 * nrm.1 + nrm.2 * nrm.2).sqrt();
    let sn_len = (sn.x * sn.x + sn.y * sn.y + sn.z * sn.z).sqrt();
    let flip_cos = if nrm_len > 1e-15 && sn_len > 1e-15 {
        dot / (nrm_len * sn_len)
    } else {
        0.0
    };
    log::debug!(
        "RIBBON_ZIPPER: global flip decision dot={:.6} cos={:.4} (flip={}) from tri rot=({},{},{})",
        dot, flip_cos, flip, t0a, t0b, t0c
    );

    for &(ta, tb, tc) in checked.iter() {
        let va = vertex_map[&rot[ta]];
        let vb = vertex_map[&rot[tb]];
        let vc = vertex_map[&rot[tc]];
        if flip {
            mesh.add_triangle(va, vc, vb);
        } else {
            mesh.add_triangle(va, vb, vc);
        }
    }

    // ── Boundary coverage verification (watertightness) ───────────────
    {
        let mut mesh_edges: std::collections::HashSet<(u32, u32)> = std::collections::HashSet::new();
        for tri in &mesh.triangles {
            for k in 0..3 {
                let a = tri[k];
                let b = tri[(k + 1) % 3];
                mesh_edges.insert((a.min(b), a.max(b)));
            }
        }
        let mut missing = 0usize;
        for k in 0..n {
            let va = vertex_map[&rot[k]];
            let vb = vertex_map[&rot[(k + 1) % n]];
            if va == vb {
                continue;
            }
            if !mesh_edges.contains(&(va.min(vb), va.max(vb))) {
                log::debug!(
                    "RIBBON_ZIPPER: missing boundary edge k={} (rot idx {} → {}, uv ({:.4},{:.4})→({:.4},{:.4}))",
                    k,
                    rot[k],
                    rot[(k + 1) % n],
                    boundary_uvs[rot[k]].u,
                    boundary_uvs[rot[k]].v,
                    boundary_uvs[rot[(k + 1) % n]].u,
                    boundary_uvs[rot[(k + 1) % n]].v
                );
                missing += 1;
            }
        }
        if missing > 0 {
            log::debug!(
                "RIBBON_ZIPPER: {} of {} boundary edges missing — bail",
                missing, n
            );
            return None;
        }
    }

    log::info!(
        "RIBBON_ZIPPER: emitted {} tris from {} bnd pts (chains {}+{}, extreme runs {}+{}) — monotone band zipper",
        mesh.triangle_count(),
        n,
        na, nb,
        min_run.len(),
        max_run.len()
    );

    // ── s120 forensic dump (DRAPPER_DUMP_ZIPPER, read-only) ───────────
    //
    // Answers the s119-addendum question for the residual f11/f13
    // winding pairs: is the same-direction shared edge ([a,x,b]/[a,y,b])
    // already present in the EMISSION, or does it only form when the
    // merge weld folds two distinct boundary vertices together? Prints:
    //   * face identity (ranges/degrees/cps) and the emission structure
    //     (rot loop with UV + 3D, chain cores, extreme runs, side flags);
    //   * every emitted triangle (local mesh vertex ids + rot positions);
    //   * SELFSCAN: same-direction shared edges in the emitted mesh —
    //     a non-empty list convicts the sweep/fan emission itself;
    //   * NEARPAIR: non-adjacent boundary points closer than 5e-2 —
    //     weld candidates at merge-tolerance scale (a non-empty list
    //     with an empty SELFSCAN points at the merge).
    if dump_zipper {
        let cps_v = nurbs.control_points.first().map_or(0, |r| r.len());
        println!(
            "ZIPPERDUMP BEGIN n={} tris={} u=[{:.4},{:.4}] v=[{:.4},{:.4}] deg={}/{} cps={}x{} ruled={} flip={} sigma={:.4}",
            n,
            mesh.triangle_count(),
            u0, u1, v0, v1,
            nurbs.u_degree, nurbs.v_degree,
            nurbs.control_points.len(),
            cps_v,
            if v_ruled { 'v' } else { 'u' },
            flip, sigma
        );
        for k in 0..n {
            let ri = rot[k];
            let p = &boundary_points[ri];
            let uv = &boundary_uvs[ri];
            println!(
                "ZIPPERDUMP ROT k={} orig={} vtx={} l={:.6} s={:.6} p=({:.6},{:.6},{:.6})",
                k, ri, vertex_map[&ri], l_of(uv), s_of(uv), p.x, p.y, p.z
            );
        }
        let idx_list = |v: &[usize]| -> String {
            v.iter()
                .map(|x| x.to_string())
                .collect::<Vec<_>>()
                .join(",")
        };
        println!(
            "ZIPPERDUMP STRUCT upper_core=[{}] lower_core=[{}] min_run=[{}] max_run=[{}] up_lead={} up_trail={} lo_lead={} lo_trail={}",
            idx_list(upper_core),
            idx_list(lower_core),
            idx_list(&min_run),
            idx_list(&max_run),
            up_lead, up_trail, lo_lead, lo_trail
        );
        for (ti, &(ta, tb, tc)) in checked.iter().enumerate() {
            println!(
                "ZIPPERDUMP TRI t={} rot=({},{},{}) vtx=({},{},{})",
                ti,
                ta, tb, tc,
                vertex_map[&rot[ta]], vertex_map[&rot[tb]], vertex_map[&rot[tc]]
            );
        }
        // Self-scan 1: same-direction shared edges in the emitted mesh.
        let mut dir_use: std::collections::HashMap<(u32, u32), Vec<(u32, u32, usize)>> =
            std::collections::HashMap::new();
        for (ti, tri) in mesh.triangles.iter().enumerate() {
            for w in 0..3 {
                let a = tri[w];
                let b = tri[(w + 1) % 3];
                dir_use
                    .entry((a.min(b), a.max(b)))
                    .or_default()
                    .push((a, b, ti));
            }
        }
        let mut keys: Vec<_> = dir_use.keys().copied().collect();
        keys.sort_unstable();
        let mut same_dir = 0usize;
        for key in &keys {
            let uses = &dir_use[key];
            if uses.len() < 2 {
                continue;
            }
            for x in 0..uses.len() {
                for y in (x + 1)..uses.len() {
                    let (a1, _b1, t1) = uses[x];
                    let (a2, _b2, t2) = uses[y];
                    if a1 == a2 {
                        // Both triangles traverse the undirected edge in
                        // the SAME direction — the winding-defect pattern.
                        same_dir += 1;
                        let q1 = &mesh.triangles[t1];
                        let q2 = &mesh.triangles[t2];
                        let pc = |vi: u32| {
                            let p = &mesh.vertices[vi as usize];
                            format!("({:.5},{:.5},{:.5})", p.x, p.y, p.z)
                        };
                        println!(
                            "ZIPPERDUMP SAME-DIR edge=({},{}) tris=({},{},{})+({},{},{})",
                            key.0, key.1, q1[0], q1[1], q1[2], q2[0], q2[1], q2[2]
                        );
                        println!(
                            "ZIPPERDUMP SAME-DIR coordsT1={} {} {} | T2={} {} {}",
                            pc(q1[0]), pc(q1[1]), pc(q1[2]),
                            pc(q2[0]), pc(q2[1]), pc(q2[2])
                        );
                    }
                }
            }
        }
        // Self-scan 2: non-adjacent near-duplicate boundary points
        // (weld candidates).
        let mut near = 0usize;
        for k1 in 0..n {
            for k2 in (k1 + 2)..n {
                if k1 == 0 && k2 == n - 1 {
                    continue; // closing adjacency of the loop
                }
                let d = boundary_points[rot[k1]].distance_to(&boundary_points[rot[k2]]);
                if d < 5e-2 {
                    near += 1;
                    println!(
                        "ZIPPERDUMP NEARPAIR d={:.6} k=({},{}) orig=({},{}) l=({:.4},{:.4}) s=({:.4},{:.4})",
                        d, k1, k2, rot[k1], rot[k2],
                        l_of(&boundary_uvs[rot[k1]]), l_of(&boundary_uvs[rot[k2]]),
                        s_of(&boundary_uvs[rot[k1]]), s_of(&boundary_uvs[rot[k2]])
                    );
                }
            }
        }
        println!(
            "ZIPPERDUMP END same_dir_edges={} near_pairs={}",
            same_dir, near
        );
    }

    Some(mesh)
}


/// NURBS surface triangulation using UV-space earcutr with Newton-Raphson re-projection.
///
/// This function produces high-quality NURBS triangulation by delegating to
/// `parametric_domain::triangulate_surface_consistent()`, which provides:
/// 1. Newton-Raphson re-projection for accurate UV coordinates
/// 2. UV normalization for periodic surfaces
/// 3. UV polygon quality validation (area ratio check)
/// 4. Knot-span subdivision for interior Steiner points
/// 5. earcutr-based triangulation (O(n log n), handles holes natively)
/// 6. Boundary 3D points used directly for watertight meshes
fn triangulate_nurbs_cdt(face: &StagedFace, surface: &Surface, params: &TriangulationParams, cache: &EdgeDiscretizationCache) -> TriangleMesh {
    // Collect boundary points AND UV coordinates using the edge discretization cache.
    // The cache ensures shared edges produce identical 3D points for watertight meshes.
    // UV coordinates come from the cache's per-face UV map (computed from PCURVEs
    // when available, otherwise via surface projection).
    let (boundary_3d, boundary_uvs) = collect_face_boundary_with_uv_from_cache(face, cache, surface);
    if boundary_3d.len() < 3 {
        return TriangleMesh::new();
    }

    let (holes_3d, holes_uvs) = collect_face_holes_with_uv_from_cache(face, cache, surface);

    // Check if UV projection is valid
    if boundary_uvs.iter().any(|uv| !uv.u.is_finite() || !uv.v.is_finite()) {
        log::warn!("NURBS CDT fallback: UV projection NaN/Inf, using 3D planar fallback");
        return triangulate_face_3d_planar_fallback(face, &boundary_3d, &holes_3d, params);
    }

    // Check hole UV validity
    if holes_uvs.iter().any(|h| h.iter().any(|uv| !uv.u.is_finite() || !uv.v.is_finite())) {
        log::warn!("NURBS CDT fallback: hole UV NaN/Inf, using 3D planar fallback");
        return triangulate_face_3d_planar_fallback(face, &boundary_3d, &holes_3d, params);
    }

    // ── P0 Fix #1: UV projection quality check ──────────────────────────
    //
    // If the UV projection error is too large (>1e-3), the UV coordinates
    // are unreliable and earcutr will produce self-intersecting polygons
    // → non-manifold edges and holes. Fall back to 3D planar triangulation
    // which uses ONLY the bit-identical 3D points from the edge cache.
    //
    // The edge cache guarantees bit-identical boundary 3D points (max_dist
    // ~8e-16), so this fallback preserves watertightness even when the
    // NURBS projection math diverges.
    {
        let mut max_projection_error = 0.0_f64;
        for (p3d, uv) in boundary_3d.iter().zip(boundary_uvs.iter()) {
            let reconstructed = surface.point_at(uv.u, uv.v);
            let err = p3d.distance_to(&reconstructed);
            if err > max_projection_error {
                max_projection_error = err;
            }
        }
        // Also check hole UVs
        for (hole_3d, hole_uvs) in holes_3d.iter().zip(holes_uvs.iter()) {
            for (p3d, uv) in hole_3d.iter().zip(hole_uvs.iter()) {
                let reconstructed = surface.point_at(uv.u, uv.v);
                let err = p3d.distance_to(&reconstructed);
                if err > max_projection_error {
                    max_projection_error = err;
                }
            }
        }

        if max_projection_error > 1e-3 {
            log::warn!(
                "NURBS UV projection FAILED (max error: {:.2e}). Falling back to 3D planar triangulation (face {}, {} bnd pts).",
                max_projection_error, face.id, boundary_3d.len()
            );
            return triangulate_face_3d_planar_fallback(face, &boundary_3d, &holes_3d, params);
        }
    }

    // For RULED NURBS (degree 1 in one direction) with NO holes, try strip
    // triangulation FIRST. Strip triangulation:
    // 1. Uses ALL boundary points from the edge cache (watertight by construction)
    // 2. Evaluates the NURBS surface at rail points (proper NURBS handling)
    // 3. Creates quads between corresponding rail points (follows surface curvature)
    // 4. Does NOT add interior Steiner points (no orphan vertices, no cross-face
    //    vertex contamination that earcutr+Steiner can cause)
    //
    // This is the PREFERRED path for ruled NURBS because earcutr+Steiner can
    // produce triangles that span across the surface's intended domain when
    // the boundary UV polygon has a specific shape (e.g., a rectangle in UV
    // space that maps to a half-cylinder in 3D).
    if holes_3d.is_empty() {
        if let Surface::Nurbs(ref nurbs) = surface {
            if nurbs.u_degree == 1 || nurbs.v_degree == 1 {
                log::warn!(
                    "NURBS_CDT: trying strip for face {} (u_deg={}, v_deg={}, bnd={})",
                    face.id, nurbs.u_degree, nurbs.v_degree, boundary_3d.len()
                );
                // s119: monotone band zipper first for coiled ribbons
                // (criterion-gated no-op in default builds).
                if let Some(zipper_mesh) = try_ribbon_monotone_zipper(
                    nurbs,
                    &boundary_3d,
                    &boundary_uvs,
                    face.forward,
                ) {
                    log::warn!(
                        "NURBS_CDT: ribbon zipper returned {} verts, {} tris",
                        zipper_mesh.vertices.len(), zipper_mesh.triangles.len()
                    );
                    if !zipper_mesh.vertices.is_empty() {
                        return zipper_mesh;
                    }
                }
                if let Some(strip_mesh) = try_strip_triangulation_ruled_nurbs(
                    nurbs,
                    &boundary_3d,
                    &boundary_uvs,
                    face.forward,
                ) {
                    log::warn!(
                        "NURBS_CDT: strip returned {} verts, {} tris",
                        strip_mesh.vertices.len(), strip_mesh.triangles.len()
                    );
                    if !strip_mesh.vertices.is_empty() {
                        return strip_mesh;
                    }
                } else {
                    log::warn!("NURBS_CDT: strip returned None — falling back to earcutr");
                }
            }
        }
    }

    // Use the earcutr-based consistent triangulation approach.
    //
    // RADICAL FIX: The old grid-based approach (triangulate_nurbs_grid_trimmed)
    // had fundamental flaws:
    // 1. Missing triangles at corners — ray-casting containment on regular grid
    //    vertices misclassified corner grid points as "outside", causing gaps
    // 2. No boundary strip triangles — only grid vertex snapping, which doesn't
    //    guarantee coverage when boundary UVs don't align with grid points
    // 3. Over-tessellation — fixed grid resolution regardless of surface curvature
    // 4. Slow — evaluates derivatives_at() for every grid point, even flat regions
    //
    // The earcutr-based approach (triangulate_surface_consistent) fixes all of these:
    // 1. Boundary vertices are part of the triangulation input — earcutr creates
    //    triangles at every corner automatically, no containment check needed
    // 2. Boundary 3D points are used directly — bit-identical for watertight meshes
    // 3. Adaptive interior points — knot-span subdivision + curvature-based sampling
    //    gives more points where the surface curves, fewer where it's flat
    // 4. Chord-error refinement — iterative post-triangulation check ensures
    //    the mesh stays within max_deviation of the true surface
    let result = crate::parametric_domain::triangulate_surface_consistent(
        surface,
        &boundary_3d,
        &boundary_uvs,
        &holes_3d,
        &holes_uvs,
        face.forward,
        params,
    );

    // If the consistent path produced an empty mesh (or a mesh with vertices
    // but 0 triangles — which happens when the UV polygon is degenerate and
    // the 3D ear-clip fallback also fails), fall back to generic surface.
    // The generic surface path samples NURBS on a regular grid and is
    // guaranteed to produce non-empty output.
    if result.vertices.is_empty() || result.triangles.is_empty() {
        log::warn!(
            "NURBS CDT fallback: consistent triangulation produced {} verts / {} tris (empty={}), using generic surface",
            result.vertices.len(), result.triangles.len(),
            result.vertices.is_empty(),
        );
        return triangulate_generic_surface(face, surface, params, cache);
    }

    result
}

/// Generate interior Steiner points for NURBS surface approximation.
///
/// NOTE: This function is kept for potential future use but is currently not
/// called from the main code path. NURBS triangulation now delegates to
/// `parametric_domain::triangulate_surface_consistent()` which uses its own
/// `generate_nurbs_interior_points` with knot-span subdivision.
#[allow(dead_code)]
fn generate_nurbs_interior_points(
    boundary_2d: &[[f64; 2]],
    surface: &Surface,
    params: &TriangulationParams,
) -> Vec<[f64; 2]> {
    let mut interior = Vec::new();

    // Compute UV bounding box from boundary
    let mut u_min = f64::MAX;
    let mut u_max = f64::MIN;
    let mut v_min = f64::MAX;
    let mut v_max = f64::MIN;
    for uv in boundary_2d.iter() {
        u_min = u_min.min(uv[0]);
        u_max = u_max.max(uv[0]);
        v_min = v_min.min(uv[1]);
        v_max = v_max.max(uv[1]);
    }

    // Use adaptive or fixed resolution
    // Increased minimum from 12/48 to 24/96 for better NURBS surface approximation.
    // Bolt threads and other cylindrical NURBS surfaces need more interior points
    // to avoid jagged, faceted results.
    let (n_u, n_v) = if params.adaptive {
        crate::adaptive::required_samples_capped(
            surface, u_min, u_max, v_min, v_max,
            params.max_deviation, params.detail_level, params.max_face_triangles,
        )
    } else {
        let n = params.angular_samples.max(24).min(96);
        (n, n)
    };

    let du = (u_max - u_min) / n_u as f64;
    let dv = (v_max - v_min) / n_v as f64;

    for i in 1..n_u {
        for j in 1..n_v {
            let u = u_min + i as f64 * du;
            let v = v_min + j as f64 * dv;

            // Check if (u, v) is inside the boundary polygon
            if !crate::custom_cdt::point_in_polygon([u, v], boundary_2d) {
                continue;
            }

            // Check if point on surface is valid
            let p3d = surface.point_at(u, v);
            if !p3d.x.is_finite() || !p3d.y.is_finite() || !p3d.z.is_finite() {
                continue;
            }

            interior.push([u, v]);
        }
    }

    interior
}

/// Generic surface triangulation by sampling on a grid.
/// For NURBS surfaces, uses the actual knot range.
fn triangulate_generic_surface(face: &StagedFace, surface: &Surface, params: &TriangulationParams, cache: &EdgeDiscretizationCache) -> TriangleMesh {
    let mut mesh = TriangleMesh::new();

    let (base_u_min, base_u_max, base_v_min, base_v_max) = if let Surface::Nurbs(nurbs) = surface {
        let (u0, u1) = nurbs.u_range();
        let (v0, v1) = nurbs.v_range();
        (u0, u1, v0, v1)
    } else {
        (0.0, 2.0 * PI, 0.0, PI)
    };

    // For NURBS surfaces, we already know the exact UV range from the knot
    // vectors — there's no need to project boundary points to refine it.
    // project_point() on NURBS is catastrophically slow (32×32 grid search
    // + Newton-Raphson ≈ 1767 evaluations per point), so we avoid it entirely.
    let (u_min, u_max, v_min, v_max) = if let Surface::Nurbs(_) = surface {
        (base_u_min, base_u_max, base_v_min, base_v_max)
    } else if let Some(ref wire) = face.outer_wire {
        if wire.coedges.is_empty() {
            (base_u_min, base_u_max, base_v_min, base_v_max)
        } else {
            let boundary_pts = collect_face_boundary_from_cache(face, cache, surface);
            if !boundary_pts.is_empty() {
                let mut proj_u_min = f64::MAX;
                let mut proj_u_max = f64::MIN;
                let mut proj_v_min = f64::MAX;
                let mut proj_v_max = f64::MIN;
                for p in &boundary_pts {
                    let (u, v) = surface.project_point(p);
                    proj_u_min = proj_u_min.min(u);
                    proj_u_max = proj_u_max.max(u);
                    proj_v_min = proj_v_min.min(v);
                    proj_v_max = proj_v_max.max(v);
                }
                let u0 = proj_u_min.max(base_u_min);
                let u1 = proj_u_max.min(base_u_max);
                let v0 = proj_v_min.max(base_v_min);
                let v1 = proj_v_max.min(base_v_max);
                if u0 < u1 && v0 < v1 {
                    let margin_u = (u1 - u0) * 0.01;
                    let margin_v = (v1 - v0) * 0.01;
                    (u0 - margin_u, u1 + margin_u, v0 - margin_v, v1 + margin_v)
                } else {
                    (base_u_min, base_u_max, base_v_min, base_v_max)
                }
            } else {
                (base_u_min, base_u_max, base_v_min, base_v_max)
            }
        }
    } else {
        (base_u_min, base_u_max, base_v_min, base_v_max)
    };

    let (n_u, n_v) = if params.adaptive {
        crate::adaptive::required_samples(
            surface, u_min, u_max, v_min, v_max,
            params.max_deviation, params.detail_level,
        )
    } else {
        let n_u = if let Surface::Nurbs(_) = surface {
            params.angular_samples.max(24)
        } else {
            params.angular_samples
        };
        let n_v = if let Surface::Nurbs(_) = surface {
            params.angular_samples.max(24)
        } else {
            params.angular_samples
        };
        (n_u, n_v)
    };

    for j in 0..n_v {
        for i in 0..n_u {
            let u = u_min + (u_max - u_min) * i as f64 / (n_u - 1).max(1) as f64;
            let v = v_min + (v_max - v_min) * j as f64 / (n_v - 1).max(1) as f64;
            let p = surface.point_at(u, v);
            mesh.add_vertex(p);
        }
    }

    for j in 0..n_v - 1 {
        for i in 0..n_u - 1 {
            let v0 = (j * n_u + i) as u32;
            let v1 = (j * n_u + i + 1) as u32;
            let v2 = ((j + 1) * n_u + i + 1) as u32;
            let v3 = ((j + 1) * n_u + i) as u32;
            if face.forward {
                mesh.add_triangle(v0, v1, v2);
                mesh.add_triangle(v0, v2, v3);
            } else {
                mesh.add_triangle(v0, v2, v1);
                mesh.add_triangle(v0, v3, v2);
            }
        }
    }

    mesh
}

// ============================================================
// Boundary-aware triangulation (new API for STEP converter)
// ============================================================

/// Triangulate a face with boundary points for proper trimming.
/// This is the preferred entry point when boundary 3D points are available
/// from STEP file topology extraction.
pub fn triangulate_face_with_boundary(
    surface: &Surface,
    boundary_points: &[Point3d],
    forward: bool,
    params: &TriangulationParams,
) -> TriangleMesh {
    triangulate_face_with_boundary_and_holes(surface, boundary_points, &[], forward, params)
}

/// Triangulate a face with boundary points and optional hole polygons.
/// For curved surfaces, uses UV-space boundary trimming with proper hole exclusion.
pub fn triangulate_face_with_boundary_and_holes(
    surface: &Surface,
    boundary_points: &[Point3d],
    hole_polylines: &[Vec<Point3d>],
    forward: bool,
    params: &TriangulationParams,
) -> TriangleMesh {
    if boundary_points.is_empty() {
        let wire = Wire::new(vec![]);
        let mut face = Face::new(surface.clone(), wire);
        face.forward = forward;
        return triangulate_face(&face, params);
    }

    match surface {
        Surface::Plane(plane) => {
            if hole_polylines.is_empty() {
                // Planes without holes: simple ear-clipping
                triangulate_plane_with_boundary(plane, boundary_points, forward)
            } else {
                // Planes with holes: use earcutr which natively handles holes
                triangulate_plane_with_boundary_and_holes(plane, boundary_points, hole_polylines, forward)
            }
        }
        Surface::Cone(_) | Surface::Sphere(_) | Surface::Cylinder(_) => {
            // Curved surfaces with degeneracies or periodicity:
            // Use earcutr-based consistent triangulation which:
            // 1. Uses boundary 3D points DIRECTLY (watertight by construction)
            // 2. Handles periodicity (cylinder u-seam, cone/sphere poles)
            // 3. Handles holes natively
            // 4. Inserts Steiner points via surface.point_at() for chord error
            if boundary_points.len() < 3 {
                return TriangleMesh::new();
            }

            // Check if the boundary wraps the full u-period (full surface).
            // When a boundary spans the full period (≈2π for revolution surfaces),
            // the UV polygon degenerates because u=0 and u=2π map to the same
            // geometric line (the seam). Earcutr can't handle this — it needs
            // a non-degenerate 2D polygon. Delegate to grid-based full-surface
            // triangulation instead, which handles seams and degeneracies natively.
            let u_period = surface_u_period(surface);
            if is_full_period_boundary(surface, boundary_points, u_period) {
                log::info!(
                    "triangulate_face_with_boundary: full-period boundary detected ({} pts), delegating to grid-based path",
                    boundary_points.len(),
                );
                let wire = Wire::new(vec![]);
                let mut face = Face::new(surface.clone(), wire);
                face.forward = forward;
                return triangulate_face(&face, params);
            }

            // Project boundary to UV space using CHAIN-BASED projection.
            // For periodic surfaces, project_point() may return u=0 for points
            // at u=2π, collapsing the UV polygon. Chain projection maintains
            // continuity by adjusting each UV to be close to the previous one.
            let v_period = surface_v_period(surface);
            let boundary_uvs = project_boundary_to_uv_chain(
                surface, boundary_points, u_period, v_period,
            );
            // Project hole polylines to UV (same chain-based approach)
            let hole_uvs: Vec<Vec<Point2d>> = hole_polylines.iter().map(|hole| {
                project_boundary_to_uv_chain(surface, hole, u_period, v_period)
            }).collect();
            crate::parametric_domain::triangulate_surface_consistent(
                surface,
                boundary_points,
                &boundary_uvs,
                hole_polylines,
                &hole_uvs,
                forward,
                params,
            )
        }
        _ => {
            // Other curved surfaces (Torus, Revolution, Extrusion):
            // Use earcutr-based consistent triangulation for watertightness,
            // projecting boundary 3D points to UV space.
            if boundary_points.len() < 3 {
                return TriangleMesh::new();
            }
            let u_period = surface_u_period(surface);
            let v_period = surface_v_period(surface);
            let mut boundary_uvs = project_boundary_to_uv_chain(
                surface, boundary_points, u_period, v_period,
            );
            let mut hole_uvs: Vec<Vec<Point2d>> = hole_polylines.iter().map(|hole| {
                project_boundary_to_uv_chain(surface, hole, u_period, v_period)
            }).collect();

            // For torus (periodic in BOTH u and v): unwrap any remaining
            // periodic wrap that chain projection didn't resolve.
            // Chain projection adjusts each point to be close to the PREVIOUS
            // point, but if the boundary crosses the seam MULTIPLE times
            // (e.g., a half-torus face with full V wrap), the chain may
            // still produce values spanning > 1.9π in one axis.
            //
            // This detects such cases and shifts values > π by -2π to
            // produce a continuous range, allowing earcutr to triangulate
            // correctly.
            if let Surface::Torus(_) = surface {
                let (b3d, buvs, hps, huvs) = unwrap_periodic_torus_boundary(
                    boundary_points, &boundary_uvs, hole_polylines, &hole_uvs,
                );
                // Replace with unwrapped versions
                boundary_uvs = buvs;
                hole_uvs = huvs;
                // b3d and hps are unchanged (3D points not affected by UV unwrap)
                let _ = b3d;
                let _ = hps;
            }

            crate::parametric_domain::triangulate_surface_consistent(
                surface,
                boundary_points,
                &boundary_uvs,
                hole_polylines,
                &hole_uvs,
                forward,
                params,
            )
        }
    }
}

/// Triangulate a face with boundary points and optional hole polygons,
/// using **pre-computed UV coordinates** for consistent (watertight) triangulation.
///
/// This is the UV-aware variant of `triangulate_face_with_boundary_and_holes()`.
/// When UV coordinates are available (e.g., from STEP PCURVE or EdgeDiscretizationCache),
/// this function produces meshes where shared edges between adjacent faces have
/// **bit-identical** 3D vertex positions.
///
/// # Key differences from `triangulate_face_with_boundary_and_holes`:
/// - Boundary 3D points are used **directly** (not re-projected from UV),
///   ensuring bit-identical positions across shared edges.
/// - UV coordinates come from the caller (PCURVE or cache), not from
///   `surface.project_point()`, which is slow and inaccurate.
/// - For curved surfaces, uses `triangulate_surface_consistent()` which
///   includes boundary UV points as earcutr vertices directly.
///
/// # Arguments
/// * `surface` — The parametric surface.
/// * `boundary_points` — 3D boundary points (from StepEdgeCache).
/// * `boundary_uvs` — Pre-computed UV coordinates for boundary points.
/// * `hole_polylines` — 3D hole boundary points.
/// * `hole_uvs` — Pre-computed UV coordinates for hole points.
/// * `forward` — Whether face normal matches surface normal.
/// * `params` — Triangulation parameters.
pub fn triangulate_face_with_boundary_and_holes_uv(
    surface: &Surface,
    boundary_points: &[Point3d],
    boundary_uvs: &[Point2d],
    hole_polylines: &[Vec<Point3d>],
    hole_uvs: &[Vec<Point2d>],
    forward: bool,
    params: &TriangulationParams,
) -> TriangleMesh {
    if boundary_points.is_empty() {
        return TriangleMesh::new();
    }
    // ============================================================
    // Decimate collinear boundary points
    //
    // When the edge cache discretizes shared edges, it produces many
    // intermediate points (e.g., 21 points along a 10mm edge at 0.5mm
    // intervals). For STRAIGHT edges in 3D, these intermediate points
    // are collinear and don't add geometric information.
    //
    // However, they cause watertightness issues for PLANAR faces:
    // - Planar face fan triangulation produces degenerate triangles
    //   for collinear points, which are then removed, leaving the
    //   intermediate vertices unused.
    // - The unused vertices in one face's mesh but not the other's
    //   create boundary edges.
    //
    // Solution: decimate collinear boundary points to just the "corner"
    // vertices (where the boundary changes direction). Both faces sharing
    // the edge will decimate the same way (because they share the edge
    // cache), so they'll both keep the same corner vertices.
    //
    // IMPORTANT: Only apply decimation when the boundary is LARGE (>20 points).
    // For small boundaries (e.g., chamfer faces with 8 points), the decimation
    // might remove corners that are "close to collinear" but actually needed
    // for the face topology.
    // ============================================================
    // DISABLED: decimate_collinear_boundary was removing boundary points that
    // are needed for watertightness. When two faces share an edge, both must
    // use the SAME boundary points. If one face decimates (removes intermediate
    // collinear points) and the other doesn't, the shared edge will have
    // different vertex counts, producing boundary edges.
    //
    // The decimation was originally added to reduce triangle count on planar
    // faces with many collinear boundary points. But the edge cache already
    // produces the minimum necessary points (via adaptive_discretize), so
    // decimation is not needed.
    let dec_3d = boundary_points.to_vec();
    let dec_uv = boundary_uvs.to_vec();
    let boundary_points: &[Point3d] = &dec_3d;
    let boundary_uvs: &[Point2d] = &dec_uv;

    let hole_polylines_decimated: Vec<Vec<Point3d>>;
    let hole_uvs_decimated: Vec<Vec<Point2d>>;
    let hole_polylines: &[Vec<Point3d>] = if !hole_polylines.is_empty() {
        let mut hps = Vec::with_capacity(hole_polylines.len());
        let mut huvs = Vec::with_capacity(hole_uvs.len());
        for (hp, huv) in hole_polylines.iter().zip(hole_uvs.iter()) {
            // No decimation — keep all boundary points for watertightness
            hps.push(hp.clone());
            huvs.push(huv.clone());
        }
        hole_polylines_decimated = hps;
        hole_uvs_decimated = huvs;
        &hole_polylines_decimated
    } else {
        #[allow(unused_assignments)]
        {
            hole_polylines_decimated = Vec::new();
            hole_uvs_decimated = Vec::new();
        }
        hole_polylines
    };
    let hole_uvs: &[Vec<Point2d>] = if !hole_uvs_decimated.is_empty() {
        &hole_uvs_decimated
    } else {
        hole_uvs
    };

    // For planar faces, we don't need UV-space triangulation —
    // the boundary 3D points are already on the plane, and ear-clipping
    // in the plane's 2D coordinate system produces consistent results
    // as long as the boundary 3D points are shared (which StepEdgeCache ensures).
    match surface {
        Surface::Plane(plane) => {
            // Planar faces: use the same ear-clipping approach as the non-UV variant,
            // since boundary 3D points are already bit-identical from the cache.
            if hole_polylines.is_empty() {
                triangulate_plane_with_boundary_and_holes_uv(
                    plane, boundary_points, boundary_uvs, &[], &[], forward,
                )
            } else {
                triangulate_plane_with_boundary_and_holes_uv(
                    plane, boundary_points, boundary_uvs, hole_polylines, hole_uvs, forward,
                )
            }
        }
        Surface::Cylinder(cyl) => {
            // Cylinder: detect tube face (full OR partial U-period wrap) and
            // use grid triangulation for watertightness. Otherwise use earcutr.
            //
            // FULL-wrap: boundary covers ≈2π of angular range (e.g., a full
            // cylinder lateral face with bottom + top full circles, no seam
            // edges). Detected by `is_full_u_period_wrap`.
            //
            // PARTIAL-wrap: boundary covers <2π of angular range (e.g., a
            // half-cylinder lateral face from a STEP file with 2 half-circle
            // arcs + 2 seam lines, covering π of angular range). The
            // `is_full_u_period_wrap` check FAILS for these, causing them to
            // fall through to earcutr which produces TWISTED triangles
            // because the UV polygon self-intersects when the top arc is
            // parameterized to go around the "long way" (e.g., from u=0
            // through u=3π/2 to u=π, instead of the "short way" through
            // u=π/2).
            //
            // For partial-wrap, we detect via `split_boundary_into_rings_with_u`:
            // if both bottom_ring and top_ring have ≥3 points (i.e., the face
            // has 2 distinct v-levels with arcs at each), it's a tube face
            // and we use `triangulate_cylinder_tube_from_boundary` which now
            // handles both full and partial wrap.
            if hole_polylines.is_empty() && boundary_points.len() >= 6 {
                if is_full_u_period_wrap(boundary_uvs, 2.0 * PI) {
                    log::info!(
                        "Cylinder face: full U-period wrap detected ({} bnd pts, u-range≈2π) — using tube grid triangulation",
                        boundary_points.len()
                    );
                    return triangulate_cylinder_tube_from_boundary(cyl, params, boundary_points, forward);
                }
                // Check for PARTIAL-wrap tube face: both bottom_ring and
                // top_ring must have ≥3 points (i.e., the boundary has arcs
                // at two distinct v-levels, plus seam lines connecting them).
                let (v_min_pw, v_max_pw) = compute_axis_v_range_pts(boundary_points, &cyl.origin, &cyl.axis);
                if v_max_pw > v_min_pw {
                    // Dedup tolerance: s138 dedup-quantum (see tube_ring_dedup_tol).
                    // The legacy 1%-of-v-range tolerance ate fine rim chains
                    // (brick_thin-era rationale; see the gear-band measurement).
                    let v_range_pw = v_max_pw - v_min_pw;
                    let dedup_tol = tube_ring_dedup_tol(v_range_pw * 0.01); // legacy: 1% of v-range
                    let (bottom_ring, top_ring, _) = split_boundary_into_rings_with_u(
                        boundary_points, &cyl.origin, &cyl.axis, &cyl.x_dir,
                        v_min_pw, v_max_pw, dedup_tol,
                    );
                    if bottom_ring.len() >= 3 && top_ring.len() >= 3
                        && !has_intermediate_v_ring(boundary_points, &cyl.origin, &cyl.axis, v_min_pw, v_max_pw)
                        && tube_ring_sizes_compatible(bottom_ring.len(), top_ring.len())
                    {
                        log::info!(
                            "Cylinder face: PARTIAL tube face detected ({} bottom + {} top ring points, {} bnd pts) — using tube grid triangulation",
                            bottom_ring.len(), top_ring.len(), boundary_points.len()
                        );
                        return triangulate_cylinder_tube_from_boundary(cyl, params, boundary_points, forward);
                    }
                }
            }
            // Cylinder: use earcutr-based consistent triangulation.
            // The grid-based approach with boundary snapping only approximates
            // boundary vertex positions (nearest grid cell), which can produce
            // gaps on shared edges with non-cylindrical adjacent faces.
            // The consistent path uses cached boundary 3D points directly.
            crate::parametric_domain::triangulate_surface_consistent(
                surface,
                boundary_points,
                boundary_uvs,
                hole_polylines,
                hole_uvs,
                forward,
                params,
            )
        }
        Surface::Cone(cone) => {
            // Cone: detect tube face (full OR partial U-period wrap) similarly
            // to the cylinder case. See the cylinder arm for detailed comments.
            //
            // PARTIAL-wrap cone faces come from STEP files where a cone
            // surface is split into 2 half-cone faces (each covering π of
            // angular range, with 2 half-circle arc edges + 2 seam line
            // edges). Without this detection, they fall through to earcutr
            // which produces twisted triangles due to UV polygon self-
            // intersection when the top arc is parameterized the "long way".
            //
            // Cone apex degeneracy is handled inside
            // `triangulate_cone_tube_from_boundary` — when v_max reaches
            // the apex height, the top row collapses to a single apex vertex.
            if hole_polylines.is_empty() && boundary_points.len() >= 6 {
                if is_full_u_period_wrap(boundary_uvs, 2.0 * PI) {
                    // s63: WAVY (scalloped) full-wrap rim → rim→apex region —
                    // see triangulate_cone_wavy_rim_to_apex. Mirrors the hook
                    // in triangulate_cone_face's full-wrap branch.
                    let (v_min_fw, v_max_fw) = compute_axis_v_range_pts(boundary_points, &cone.origin, &cone.axis);
                    if v_max_fw > v_min_fw
                        && wavy_full_wrap_rim(boundary_points, &cone.origin, &cone.axis, &cone.x_dir, v_min_fw, v_max_fw)
                    {
                        let mesh = triangulate_cone_wavy_rim_to_apex(cone, params, boundary_points, forward);
                        if !mesh.triangles.is_empty() {
                            log::info!(
                                "Cone face: WAVY full-wrap rim → apex-fan grid ({} bnd pts, {} tris)",
                                boundary_points.len(),
                                mesh.triangles.len()
                            );
                            return mesh;
                        }
                    }
                    log::info!(
                        "Cone face: full U-period wrap detected ({} bnd pts, u-range≈2π) — using tube grid triangulation",
                        boundary_points.len()
                    );
                    return triangulate_cone_tube_from_boundary(cone, params, boundary_points, forward);
                }
                // Check for PARTIAL-wrap tube face.
                let (v_min_pw, v_max_pw) = compute_axis_v_range_pts(boundary_points, &cone.origin, &cone.axis);
                if v_max_pw > v_min_pw {
                    // Dedup tolerance: s138 dedup-quantum (see tube_ring_dedup_tol).
                    let dedup_tol = tube_ring_dedup_tol((v_max_pw - v_min_pw).abs() * 0.01 + 1e-12);
                    let (bottom_ring, top_ring, _) = split_boundary_into_rings_with_u(
                        boundary_points, &cone.origin, &cone.axis, &cone.x_dir,
                        v_min_pw, v_max_pw, dedup_tol,
                    );
                    if bottom_ring.len() >= 3 && top_ring.len() >= 3
                        && !has_intermediate_v_ring(boundary_points, &cone.origin, &cone.axis, v_min_pw, v_max_pw)
                        && tube_ring_sizes_compatible(bottom_ring.len(), top_ring.len())
                    {
                        log::info!(
                            "Cone face: PARTIAL tube face detected ({} bottom + {} top ring points, {} bnd pts) — using tube grid triangulation",
                            bottom_ring.len(), top_ring.len(), boundary_points.len()
                        );
                        return triangulate_cone_tube_from_boundary(cone, params, boundary_points, forward);
                    }
                }
            }
            // Cone: must handle apex degeneracy
            triangulate_cone_face_with_boundary_uv(
                cone, boundary_points, boundary_uvs, hole_polylines, hole_uvs, forward, params,
            )
        }
        Surface::Sphere(sphere) => {
            // Sphere: must handle pole degeneracy
            triangulate_sphere_face_with_boundary_uv(
                sphere, boundary_points, boundary_uvs, hole_polylines, hole_uvs, forward, params,
            )
        }
        Surface::Nurbs(ref nurbs) => {
            // NURBS triangulation strategy:
            //
            // For RULED NURBS (degree 1 in one direction), use strip triangulation
            // with IDENTITY resample (preserving original cached boundary points).
            // Strip triangulation:
            // 1. Uses ALL boundary points from the longer rail (edge cache → watertight)
            // 2. Linearly interpolates the shorter rail (deterministic, bit-identical)
            // 3. Creates quads between corresponding rail points
            //
            // For NON-RULED NURBS (both degrees > 1), fall back to earcutr CDT
            // with curvature-adaptive interior Steiner points.
            //
            // If strip triangulation fails (e.g., can't find 4 corners), fall back
            // to earcutr as well.
            if nurbs.u_degree == 1 || nurbs.v_degree == 1 {
                // s119: coiled thin ruled ribbons (helical bands) are
                // parallelograms in UV, not rectangles — the legacy strip's
                // corner check rejects them by construction. The monotone
                // band zipper pairs the rails by u-parameter (rulings) and
                // is a no-op unless the opt-in chain criterion accepts the
                // surface (default builds are untouched).
                if let Some(zipper_mesh) = try_ribbon_monotone_zipper(
                    nurbs,
                    boundary_points,
                    boundary_uvs,
                    forward,
                ) {
                    return zipper_mesh;
                }
                if let Some(strip_mesh) = try_strip_triangulation_ruled_nurbs(
                    nurbs,
                    boundary_points,
                    boundary_uvs,
                    forward,
                ) {
                    return strip_mesh;
                }
            }

            // Fall back to earcutr-based consistent triangulation for non-ruled NURBS
            // or when strip triangulation fails.
            crate::parametric_domain::triangulate_surface_consistent(
                surface,
                boundary_points,
                boundary_uvs,
                hole_polylines,
                hole_uvs,
                forward,
                params,
            )
        }
        _ => {
            // Other curved surfaces (Torus, Revolution, Extrusion):
            // use the consistent UV-space triangulation (earcutr CDT)
            //
            // session-66 (#1083 ELBETAETIGUNG): MERIDIAN-STRIP (bend/elbow)
            // torus class FIRST — see the hook in `triangulate_torus_face`
            // for the full rationale. Signature: exactly one outer loop +
            // one hole loop, each a FULL wrap of one parametric direction
            // at ~constant value of the other (the two meridian circles of
            // an elbow-bend wall). earcutr gets a zero-area degenerate
            // polygon here (two parallel UV lines) and collapses the face
            // to a single-ring disk, leaving both neighbor faces' circles
            // open (139 bnd edges on #1083). The ring-grid strip reuses the
            // CACHED edge points on its end rows — watertight weld with the
            // cylinder neighbors. Kill-switch: DRAPPER_TORUS_STRIP=0.
            if let Surface::Torus(torus) = surface {
                if std::env::var("DRAPPER_TORUS_STRIP").map(|v| v != "0").unwrap_or(true) {
                    if let Some(strip) = detect_torus_meridian_strip(
                        boundary_points,
                        boundary_uvs,
                        hole_polylines,
                        hole_uvs,
                    ) {
                        log::warn!(
                            "TORUS_STRIP(UV): meridian-strip (bend) class — {}+{} cached ring pts, stack [{:.4},{:.4}] (span {:.4}), wrap={} — ring grid",
                            strip.ring_a.len(), strip.ring_b.len(),
                            strip.a, strip.b, (strip.b - strip.a).abs(),
                            if strip.wrap_v { 'v' } else { 'u' },
                        );
                        return triangulate_torus_strip_grid(
                            u64::MAX, forward, torus, params, &strip,
                        );
                    }
                }
            }
            // For torus (periodic in BOTH u and v): unwrap any periodic
            // wrap in the pre-computed UVs. PCURVE-based UVs may have
            // values spanning > 1.9π in one axis when the boundary crosses
            // the seam multiple times (e.g., half-torus with full V wrap).
            let (boundary_points_eff, boundary_uvs_eff, hole_polylines_eff, hole_uvs_eff) =
                if let Surface::Torus(_) = surface {
                    unwrap_periodic_torus_boundary(
                        boundary_points, boundary_uvs, hole_polylines, hole_uvs,
                    )
                } else {
                    (
                        boundary_points.to_vec(),
                        boundary_uvs.to_vec(),
                        hole_polylines.to_vec(),
                        hole_uvs.to_vec(),
                    )
                };
            crate::parametric_domain::triangulate_surface_consistent(
                surface,
                &boundary_points_eff,
                &boundary_uvs_eff,
                &hole_polylines_eff,
                &hole_uvs_eff,
                forward,
                params,
            )
        }
    }
}

/// Triangulate a planar face with pre-computed UV (2D projected) coordinates.
///
/// For planar faces, "UV" is actually the 2D projection onto the plane's
/// coordinate system. The boundary 3D points are used directly, and the
/// UV coordinates are used only for the ear-clipping/earcutr algorithm.
fn triangulate_plane_with_boundary_and_holes_uv(
    plane: &Plane,
    boundary_points: &[Point3d],
    _boundary_uvs: &[Point2d],
    hole_polylines: &[Vec<Point3d>],
    _hole_uvs: &[Vec<Point2d>],
    forward: bool,
) -> TriangleMesh {
    let mut mesh = TriangleMesh::new();
    if boundary_points.len() < 3 {
        return mesh;
    }

    // NOTE: We intentionally do NOT snap boundary points to the plane here.
    // Snapping was previously done to eliminate numerical drift, but it
    // causes boundary vertices on shared edges to have DIFFERENT 3D positions
    // between adjacent faces (e.g., a planar cap face and a cylinder side face
    // share a circular edge — the cap face snaps circle points to the cap plane,
    // the cylinder face doesn't — creating gaps).
    // The boundary points come from the StepEdgeCache which ensures shared
    // edges produce identical 3D points. Snapping breaks this guarantee.

    // DISABLED: deduplicate_points_3d — removes different points from different
    // faces (order-dependent), creating T-junctions and boundary edges.
    // The edge cache's deterministic rounding already handles FP drift.
    let boundary_points: Vec<Point3d> = boundary_points.to_vec();
    let _ = &boundary_points; // suppress unused warning
    if boundary_points.len() < 3 {
        log::warn!(
            "PLANE_UV_TRI: after dedup, only {} points (< 3) — returning empty mesh",
            boundary_points.len()
        );
        return mesh;
    }

    // Re-project the 3D points onto the plane's 2D coordinate system
    // (This is more accurate than using the passed-in UVs which may come from
    // a different projection method)
    let project = |p: &Point3d| -> Point2d {
        let dx = p.x - plane.origin.x;
        let dy = p.y - plane.origin.y;
        let dz = p.z - plane.origin.z;
        Point2d::new(
            dx * plane.u_dir.x + dy * plane.u_dir.y + dz * plane.u_dir.z,
            dx * plane.v_dir.x + dy * plane.v_dir.y + dz * plane.v_dir.z,
        )
    };

    let points_2d: Vec<Point2d> = boundary_points.iter().map(|p| project(p)).collect();

    if hole_polylines.is_empty() {
        // No holes — simple polygon triangulation using boundary 3D points directly
        let is_convex = is_convex_polygon(&points_2d);

        if is_convex && boundary_points.len() >= 3 {
            for p in &boundary_points {
                mesh.add_vertex(*p);
            }
            let n = boundary_points.len() as u32;
            for i in 1..n - 1 {
                if forward {
                    mesh.add_triangle(0, i, i + 1);
                } else {
                    mesh.add_triangle(0, i + 1, i);
                }
            }
        } else {
            let triangles = ear_clip(&points_2d);
            for p in &boundary_points {
                mesh.add_vertex(*p);
            }
            for tri in &triangles {
                if forward {
                    mesh.add_triangle(tri[0], tri[1], tri[2]);
                } else {
                    mesh.add_triangle(tri[0], tri[2], tri[1]);
                }
            }
        }
    } else {
        // Has holes — use earcutr with boundary points (no snap_to_plane)
        let holes_2d: Vec<Vec<Point2d>> = hole_polylines.iter()
            .map(|hole| hole.iter().map(|p| project(p)).collect())
            .collect();

        // Try earcutr first
        if let Some(m) = earcutr_triangulate_planar(
            &points_2d, &boundary_points, &holes_2d, &hole_polylines, forward, plane.normal,
        ) {
            return m;
        }

        // Fallback to ear-clip with bridge edges
        log::warn!("earcutr failed for planar face with UV-aware API, falling back to bridge-edge ear-clip");
        let (merged_2d, merged_3d) = merge_holes_into_polygon_planar(
            &points_2d, &boundary_points, &holes_2d, &hole_polylines,
        );
        let triangles = ear_clip(&merged_2d);
        for p in &merged_3d {
            mesh.add_vertex(*p);
        }
        for tri in &triangles {
            if forward {
                mesh.add_triangle(tri[0], tri[1], tri[2]);
            } else {
                mesh.add_triangle(tri[0], tri[2], tri[1]);
            }
        }
    }

    // Compute face normals
    let normal = if forward {
        plane.normal
    } else {
        Direction3d::new(-plane.normal.x, -plane.normal.y, -plane.normal.z).unwrap_or(Direction3d::Z)
    };
    mesh.face_normals = Some(vec![[normal.x, normal.y, normal.z]; mesh.triangles.len()]);

    mesh
}

/// Triangulate a cone face with pre-computed UV coordinates and hole UV coordinates.
///
/// Handles apex degeneracy (all top-row vertices collapse to a single point)
/// while using the cached boundary 3D points directly.
fn triangulate_cone_face_with_boundary_uv(
    cone: &ConeSurface,
    boundary_points: &[Point3d],
    boundary_uvs: &[Point2d],
    hole_polylines: &[Vec<Point3d>],
    hole_uvs: &[Vec<Point2d>],
    forward: bool,
    params: &TriangulationParams,
) -> TriangleMesh {
    // Use the consistent UV-aware triangulation path for cones.
    // This properly handles apex degeneracy, hole support, and
    // uses the boundary_uvs from STEP PCURVE data for accuracy.
    let surface = Surface::Cone(cone.clone());
    crate::parametric_domain::triangulate_surface_consistent(
        &surface,
        boundary_points,
        boundary_uvs,
        hole_polylines,
        hole_uvs,
        forward,
        params,
    )
}

/// Triangulate a sphere face with pre-computed UV coordinates and hole UV coordinates.
///
/// Handles pole degeneracy while using the cached boundary 3D points directly.
fn triangulate_sphere_face_with_boundary_uv(
    sphere: &SphereSurface,
    boundary_points: &[Point3d],
    boundary_uvs: &[Point2d],
    hole_polylines: &[Vec<Point3d>],
    hole_uvs: &[Vec<Point2d>],
    forward: bool,
    params: &TriangulationParams,
) -> TriangleMesh {
    // Detect full-sphere case: the boundary UVs cover approximately the full
    // U range [0, 2π] AND the full V range [0, π]. This happens for spheres
    // defined by a degenerate boundary (equator traversed twice + meridian
    // forward + meridian backward) that traces the entire sphere.
    //
    // In this case, the boundary polygon is self-intersecting in UV space
    // (the equator traversed forward and backward creates a "fold"), and
    // earcutr cannot triangulate it correctly. We fall back to a grid-based
    // triangulation that produces a proper watertight sphere with pole
    // degeneracy handling.
    let is_full_sphere = !boundary_uvs.is_empty()
        && hole_polylines.is_empty()
        && {
            let u_min = boundary_uvs.iter().map(|p| p.u).fold(f64::MAX, f64::min);
            let u_max = boundary_uvs.iter().map(|p| p.u).fold(f64::MIN, f64::max);
            let v_min = boundary_uvs.iter().map(|p| p.v).fold(f64::MAX, f64::min);
            let v_max = boundary_uvs.iter().map(|p| p.v).fold(f64::MIN, f64::max);
            let u_range = u_max - u_min;
            let v_range = v_max - v_min;
            // Full sphere: u covers ~2π AND v covers ~π
            u_range > 1.9 * PI && v_range > 0.9 * PI
        };

    if is_full_sphere {
        log::info!(
            "Sphere face: full-sphere boundary detected ({} bnd pts) — using grid triangulation with pole handling",
            boundary_points.len()
        );
        return triangulate_sphere_full_grid_from_boundary(sphere, params, forward);
    }

    // Detect partial-sphere case where the boundary covers full U but only
    // a band of V (e.g., a sphere band between two latitudes). In this case,
    // the boundary has two ring loops at v_min and v_max connected by seam
    // edges at u=0 and u=2π. We use a tube-like grid triangulation.
    //
    // s150: RIM-COMPLETENESS GUARD. The raw bbox test (u_range > 1.9π) is
    // SEAM-FOOLABLE by sphere LUNE faces (a wedge between two meridians of
    // a sphere whose STEP axis is ⊥ the canonical Z axis — GEAR_LEVER
    // #3556 ball-joint): their outer loop walks nearly all azimuths, so the
    // unwrapped u span reaches ~2π even though the face is NOT a band. In
    // such cases both extreme v levels are open arcs / a handful of points,
    // while a true band has BOTH extreme v levels as closed rings with a
    // full, uniform u-coverage. Gated by DRAPPER_SPHERE_RIM_BAND (default
    // on; =0 restores the legacy detector bit-for-bit, including the
    // legacy v_max fold — see below).
    let sphere_rim_band = std::env::var("DRAPPER_SPHERE_RIM_BAND")
        .map(|v| v != "0")
        .unwrap_or(true);
    let rim_band_ok = |v_lo: f64, v_hi: f64| -> bool {
        // Collect u of points within the outer 10% of the v-range at each edge.
        let v_range = v_hi - v_lo;
        if v_range <= 1e-12 {
            return false;
        }
        let tol = 0.1 * v_range;
        let edge_us = |edge_low: bool| -> Vec<f64> {
            boundary_uvs
                .iter()
                .filter(|p| {
                    if edge_low {
                        p.v < v_lo + tol
                    } else {
                        p.v > v_hi - tol
                    }
                })
                .map(|p| p.u)
                .collect()
        };
        // Full-ring test: normalized u must cover ≥90% of the period with
        // no gap wider than 25% of it (true ring: gaps ≈ arc step; lune
        // edge: a couple of arc apex points with a huge hole).
        let ring_full = |us: &[f64]| -> bool {
            if us.len() < 8 {
                return false;
            }
            let mut n: Vec<f64> = us
                .iter()
                .map(|u| {
                    let mut x = *u % (2.0 * PI);
                    if x < 0.0 {
                        x += 2.0 * PI;
                    }
                    x
                })
                .collect();
            n.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
            let m = n.len();
            let mut max_gap = 0.0f64;
            for i in 0..m {
                let next = if i + 1 < m { n[i + 1] } else { n[0] + 2.0 * PI };
                let gap = next - n[i];
                if gap > max_gap {
                    max_gap = gap;
                }
            }
            let wrapped = 2.0 * PI - max_gap;
            wrapped >= 0.9 * 2.0 * PI && max_gap <= 0.25 * 2.0 * PI
        };
        let lo = edge_us(true);
        let hi = edge_us(false);
        ring_full(&lo) && ring_full(&hi)
    };
    let is_full_u_band = !boundary_uvs.is_empty()
        && hole_polylines.is_empty()
        && {
            let u_min = boundary_uvs.iter().map(|p| p.u).fold(f64::MAX, f64::min);
            let u_max = boundary_uvs.iter().map(|p| p.u).fold(f64::MIN, f64::max);
            let v_min = boundary_uvs.iter().map(|p| p.v).fold(f64::MAX, f64::min);
            let v_max = boundary_uvs.iter().map(|p| p.v).fold(f64::MIN, f64::max);
            let u_range = u_max - u_min;
            let v_range = v_max - v_min;
            // Full U band: u covers ~2π, v is a small range not at the poles
            let bbox_ok = u_range > 1.9 * PI && v_range < 0.9 * PI && v_min > 0.05 && v_max < PI - 0.05;
            bbox_ok && (!sphere_rim_band || rim_band_ok(v_min, v_max))
        };

    if is_full_u_band {
        log::info!(
            "Sphere face: full-U band boundary detected ({} bnd pts) — using band grid triangulation",
            boundary_points.len()
        );
        // s150 forensic dump (read-only, gated): per-point UV of the outer
        // loop right before the band-grid decision — answers the
        // seam-bimodality question for sphere LUNE faces (GEAR_LEVER
        // #3556: bbox u_range≈2π from a lune whose unwrapped azimuth
        // chain spans the whole period although the face is a wedge).
        if std::env::var("DRAPPER_DUMP_SPHERE_BAND").is_ok() {
            let v_proj_min = boundary_points
                .iter()
                .map(|p| sphere.project_point(p).1)
                .fold(f64::MAX, f64::min);
            let v_proj_max = boundary_points
                .iter()
                .map(|p| sphere.project_point(p).1)
                .fold(f64::MIN, f64::max);
            let n_lo = boundary_uvs.iter().filter(|p| p.u < PI).count();
            let n_hi = boundary_uvs.iter().filter(|p| p.u >= PI).count();
            println!(
                "SPHEREBDBG n={} u_lo(<pi)={} u_hi(>=pi)={} v_proj=[{:.4},{:.4}] r={:.3}",
                boundary_uvs.len(),
                n_lo,
                n_hi,
                v_proj_min,
                v_proj_max,
                sphere.radius
            );
            for (i, p) in boundary_uvs.iter().enumerate() {
                let q = boundary_points[i];
                println!(
                    "SPHEREBDBG i={} uv=({:.6},{:.6}) p3d=({:.4},{:.4},{:.4})",
                    i, p.u, p.v, q.x, q.y, q.z
                );
            }
        }
        return triangulate_sphere_band_from_boundary(sphere, boundary_points, params, forward);
    }

    // s150: SPHERE LUNE PLANAR-ARM. A lune face (a wedge whose unwrapped
    // azimuth chain spans ~the whole period while its polar extent is a
    // narrow band — GEAR_LEVER #3556 ball-joint spheres) is NOT
    // representable as a simple polygon in the canonical (azimuth, polar)
    // UV plane: the loop is a self-intersecting "snake" spanning ~2π of u,
    // so the consistent UV path clips garbage triangles across the seam.
    // A lune is nevertheless a CONVEX spherical patch seen from its own
    // centroid direction: project the CACHED rim points onto the tangent
    // plane through the centroid direction, run the s149 polygon CDT there
    // (boundary vertices keep their bit-exact 3D coordinates → merge
    // identity welding with the neighbouring faces' cached rims), and
    // place interior Steiner points ON the sphere (grid → point-in-polygon
    // → radial re-projection). Falls back to the consistent path when the
    // projection degenerates or the CDT fails.
    if sphere_rim_band && hole_polylines.is_empty() && !boundary_points.is_empty() {
        let u_min_dbg = boundary_uvs.iter().map(|p| p.u).fold(f64::MAX, f64::min);
        let u_max_dbg = boundary_uvs.iter().map(|p| p.u).fold(f64::MIN, f64::max);
        let v_min_dbg = boundary_uvs.iter().map(|p| p.v).fold(f64::MAX, f64::min);
        let v_max_dbg = boundary_uvs.iter().map(|p| p.v).fold(f64::MIN, f64::max);
        let u_span = u_max_dbg - u_min_dbg;
        let v_span = v_max_dbg - v_min_dbg;
        // s150: catch ONLY the faces the legacy bbox detector would have
        // routed to the band path (u_span > 1.9π, narrow v) — those are the
        // lune wedges rejected by the rim-completeness guard. Faces with
        // smaller u spans keep their historical consistent-path emission
        // bit-for-bit.
        let lune_shape = u_span > 1.9 * PI && v_span < 0.9 * PI;
        if lune_shape {
            // s151 forensics: dump the lune boundary with duplicate detection
            // (bit-identical non-consecutive rim points split the CDT fan and
            // the same-face merge cannot weld them — the f1/f4 4-bnd class).
            if std::env::var("DRAPPER_DUMP_LUNE").is_ok() {
                use std::collections::HashMap;
                let mut seen: HashMap<(u64, u64, u64), usize> = HashMap::new();
                eprintln!(
                    "LUNEDBG n={} u_span={:.4} v_span={:.4}",
                    boundary_points.len(),
                    u_span,
                    v_span
                );
                for (i, p) in boundary_points.iter().enumerate() {
                    // s152 forensics: full per-point rim dump (the python
                    // probes parse the PT lines to re-derive the polar
                    // frame — on-G classification, cut planes, θ levels).
                    eprintln!("LUNEDBG PT{} ({:.12},{:.12},{:.12})", i, p.x, p.y, p.z);
                    let key = (p.x.to_bits(), p.y.to_bits(), p.z.to_bits());
                    if let Some(&j) = seen.get(&key) {
                        eprintln!(
                            "LUNEDBG DUP i={} same-as j={} ({:.6},{:.6},{:.6})",
                            i,
                            j,
                            p.x,
                            p.y,
                            p.z
                        );
                    } else {
                        seen.insert(key, i);
                    }
                }
            }
            // s151: POLAR SECTOR pre-check. A wrap-lune whose rim is
            // [two arcs of ONE great circle through the far pole] +
            // [one constant-θ cut arc] folds under the tangent-plane
            // projection (measured on GEAR_LEVER #3556 f7/f8: 21 bnd +
            // 36 non-manifold 4-user chords per lune). Such a patch is an
            // axis-aligned rectangle in the cut-axis polar frame — emit it
            // as an apex fan + φ-zipper strips with bit-exact rim chains.
            // Sub-switch DRAPPER_SPHERE_SECTOR_FAN=0 restores the s150
            // planar-arm-only behavior bit-for-bit.
            let sector_fan_on = std::env::var("DRAPPER_SPHERE_SECTOR_FAN")
                .map(|v| v != "0")
                .unwrap_or(true);
            if sector_fan_on {
                if let Some(sector) = detect_sphere_polar_sector(sphere, boundary_points) {
                    let mesh =
                        triangulate_sphere_polar_sector(sphere, boundary_points, &sector, params, forward);
                    if mesh.triangles.len() >= 3 {
                        log::info!(
                            "Sphere face: POLAR SECTOR fan ({} bnd pts, φ-span {:.3} rad, {} levels, {} chain pts) — {} tris",
                            boundary_points.len(),
                            sector.phi_span,
                            sector.theta_levels.len(),
                            sector.chain_a.len(),
                            mesh.triangles.len()
                        );
                        return mesh;
                    }
                    log::warn!(
                        "Sphere face: POLAR SECTOR fan failed ({} tris) — falling back to lune planar-arm",
                        mesh.triangles.len()
                    );
                }
            }
            // s152: POLAR ANNULUS pre-check. A slot-lune whose rim is
            // [two great-circle chains of ONE plane through the center]
            // + [two constant-θ cut arcs of PARALLEL planes] is a polar
            // ANNULUS sector — the f1/f4 GEAR_LEVER class the sector
            // detector correctly rejects at site02 (exactly ONE off-G
            // run required — these rims have TWO). The tangent-plane
            // projection folds the two-arc rim (it is non-convex from
            // the centroid), the rim-offset Steiner ring lands on the
            // meridian circle, and the merge/repair bornfold clone-split
            // births a bit-identical same-face vertex pair — 2 bnd
            // chords per clone × 2 lunes = the residual GEAR_LEVER 8.
            // Emit it as φ-zipper ring strips with bit-exact rims
            // instead. Family hierarchy: the annulus gate is OFF
            // whenever the s151 sector switch is OFF, so
            // DRAPPER_SPHERE_SECTOR_FAN=0 stays bitwise s150 and
            // DRAPPER_SPHERE_RIM_BAND=0 stays bitwise s149.
            let annulus_fan_on = sector_fan_on
                && std::env::var("DRAPPER_SPHERE_ANNULUS_FAN")
                    .map(|v| v != "0")
                    .unwrap_or(true);
            if annulus_fan_on {
                if let Some(ann) = detect_sphere_polar_annulus(sphere, boundary_points) {
                    let mesh =
                        triangulate_sphere_polar_annulus(sphere, boundary_points, &ann, params, forward);
                    if mesh.triangles.len() >= 3 {
                        log::info!(
                            "Sphere face: POLAR ANNULUS fan ({} bnd pts, φ-span {:.3} rad, θ [{:.3},{:.3}], {} levels) — {} tris",
                            boundary_points.len(),
                            ann.phi_span,
                            ann.theta_in,
                            ann.theta_out,
                            ann.theta_levels.len(),
                            mesh.triangles.len()
                        );
                        return mesh;
                    }
                    log::warn!(
                        "Sphere face: POLAR ANNULUS fan failed ({} tris) — falling back to lune planar-arm",
                        mesh.triangles.len()
                    );
                }
            }
            let mesh = triangulate_sphere_lune_planar(sphere, boundary_points, params, forward);
            if mesh.triangles.len() >= boundary_points.len().min(3) {
                log::info!(
                    "Sphere face: LUNE planar-arm ({} bnd pts, u-span {:.3}, v-span {:.3}) — {} tris",
                    boundary_points.len(),
                    u_span,
                    v_span,
                    mesh.triangles.len()
                );
                return mesh;
            }
            log::warn!(
                "Sphere face: LUNE planar-arm failed ({} tris from {} bnd pts) — falling back to consistent path",
                mesh.triangles.len(),
                boundary_points.len()
            );
        }
    }

    // Default path: use the consistent UV-aware triangulation.
    // This properly handles pole degeneracy, hole support, and
    // uses the boundary_uvs from STEP PCURVE data for accuracy.
    let surface = Surface::Sphere(sphere.clone());
    crate::parametric_domain::triangulate_surface_consistent(
        &surface,
        boundary_points,
        boundary_uvs,
        hole_polylines,
        hole_uvs,
        forward,
        params,
    )
}

/// Full sphere triangulation using a grid approach with pole degeneracy handling.
/// This is used when the boundary represents the entire sphere (full U and V range).
/// Produces a watertight mesh: 1 north pole vertex, 1 south pole vertex, and
/// (n_v - 1) rings of n_u vertices each. Triangle count = 2 * n_u * (n_v - 1).
fn triangulate_sphere_full_grid_from_boundary(
    sphere: &SphereSurface,
    params: &TriangulationParams,
    forward: bool,
) -> TriangleMesh {
    let mut mesh = TriangleMesh::new();

    let n_u = params.angular_samples.max(8);
    let n_v = (params.angular_samples / 2).max(6);

    // North pole vertex
    let p_north = sphere.point_at(0.0, 0.0);
    let n_north = orient_normal(sphere.normal_at(0.0, 0.0), forward);
    let north_idx = mesh.add_vertex(p_north);
    mesh.add_vertex_normal(north_idx, [n_north.x, n_north.y, n_north.z]);

    // Ring vertices (rows 1..n_v-1) — exclude the poles
    for j in 1..n_v {
        let v = PI * j as f64 / n_v as f64;
        for i in 0..n_u {
            let u = 2.0 * PI * i as f64 / n_u as f64;
            let p = sphere.point_at(u, v);
            let n = orient_normal(sphere.normal_at(u, v), forward);
            let idx = mesh.add_vertex(p);
            mesh.add_vertex_normal(idx, [n.x, n.y, n.z]);
        }
    }

    // South pole vertex
    let p_south = sphere.point_at(0.0, PI);
    let n_south = orient_normal(sphere.normal_at(0.0, PI), forward);
    let south_idx = mesh.add_vertex(p_south);
    mesh.add_vertex_normal(south_idx, [n_south.x, n_south.y, n_south.z]);

    // North pole fan: north → ring[i] → ring[i+1]
    let first_ring_base = 1u32;  // After north pole (idx 0)
    for i in 0..n_u {
        let i_next = (i + 1) % n_u;
        let v1 = first_ring_base + i as u32;
        let v2 = first_ring_base + i_next as u32;
        if forward {
            mesh.add_triangle(north_idx, v1, v2);
        } else {
            mesh.add_triangle(north_idx, v2, v1);
        }
    }

    // Ring strips: between rows j and j+1 (j from 1 to n_v-2)
    for j in 1..(n_v - 1) {
        let row_base = first_ring_base + ((j - 1) * n_u) as u32;
        let next_row_base = row_base + n_u as u32;
        for i in 0..n_u {
            let i_next = (i + 1) % n_u;
            let v0 = row_base + i as u32;
            let v1 = row_base + i_next as u32;
            let v2 = next_row_base + i_next as u32;
            let v3 = next_row_base + i as u32;
            if forward {
                mesh.add_triangle(v0, v1, v2);
                mesh.add_triangle(v0, v2, v3);
            } else {
                mesh.add_triangle(v0, v2, v1);
                mesh.add_triangle(v0, v3, v2);
            }
        }
    }

    // South pole fan: ring[i] → ring[i+1] → south
    let last_ring_base = south_idx - n_u as u32;
    for i in 0..n_u {
        let i_next = (i + 1) % n_u;
        let v0 = last_ring_base + i as u32;
        let v1 = last_ring_base + i_next as u32;
        if forward {
            mesh.add_triangle(v0, v1, south_idx);
        } else {
            mesh.add_triangle(v1, v0, south_idx);
        }
    }

    mesh
}

// ============================================================
// s150: sphere LUNE planar-arm triangulation
// ============================================================

/// Triangulate a sphere LUNE face (a convex spherical wedge whose unwrapped
/// azimuth chain spans ~2π — NOT a UV-simple polygon) by projecting the
/// CACHED boundary points onto the tangent plane at the patch centroid
/// direction and running the constrained-Delaunay polygon CDT there.
/// Boundary vertices keep their bit-exact 3D coordinates (edge-cache identity
/// → merge welding with the neighbours); interior Steiner points are snapped
/// back onto the sphere. Returns an empty mesh on degenerate input so the
/// caller can fall back to the consistent UV path.
fn triangulate_sphere_lune_planar(
    sphere: &SphereSurface,
    boundary_points: &[Point3d],
    _params: &TriangulationParams,
    forward: bool,
) -> TriangleMesh {
    let mut mesh = TriangleMesh::new();
    let n = boundary_points.len();
    if n < 3 {
        return mesh;
    }

    // 1. Centroid of the patch and its outward (radial) direction.
    let mut cx = 0.0f64;
    let mut cy = 0.0f64;
    let mut cz = 0.0f64;
    for p in boundary_points {
        cx += p.x;
        cy += p.y;
        cz += p.z;
    }
    let centroid = Point3d::new(cx / n as f64, cy / n as f64, cz / n as f64);
    let nx = centroid.x - sphere.center.x;
    let ny = centroid.y - sphere.center.y;
    let nz = centroid.z - sphere.center.z;
    let n_len = (nx * nx + ny * ny + nz * nz).sqrt();
    if n_len < 1e-12 {
        return mesh; // degenerate: centroid at sphere center
    }
    let n_hat = [nx / n_len, ny / n_len, nz / n_len];

    // 2. Deterministic right-handed tangent basis (e1, e2, n_hat).
    let seed = if n_hat[0].abs() < 0.9 {
        [1.0f64, 0.0, 0.0]
    } else {
        [0.0f64, 1.0, 0.0]
    };
    let sd = seed[0] * n_hat[0] + seed[1] * n_hat[1] + seed[2] * n_hat[2];
    let e1_raw = [seed[0] - sd * n_hat[0], seed[1] - sd * n_hat[1], seed[2] - sd * n_hat[2]];
    let e1_len = (e1_raw[0] * e1_raw[0] + e1_raw[1] * e1_raw[1] + e1_raw[2] * e1_raw[2]).sqrt();
    if e1_len < 1e-12 {
        return mesh;
    }
    let e1 = [e1_raw[0] / e1_len, e1_raw[1] / e1_len, e1_raw[2] / e1_len];
    let e2 = [
        n_hat[1] * e1[2] - n_hat[2] * e1[1],
        n_hat[2] * e1[0] - n_hat[0] * e1[2],
        n_hat[0] * e1[1] - n_hat[1] * e1[0],
    ];

    // 3. Project boundary points to 2D (tangent-plane coordinates).
    let mut poly2: Vec<[f64; 2]> = Vec::with_capacity(n);
    for p in boundary_points {
        let dx = p.x - sphere.center.x;
        let dy = p.y - sphere.center.y;
        let dz = p.z - sphere.center.z;
        poly2.push([
            dx * e1[0] + dy * e1[1] + dz * e1[2],
            dx * e2[0] + dy * e2[1] + dz * e2[2],
        ]);
    }

    // 4. Enforce CCW orientation in the (e1, e2) plane (signed shoelace area):
    //    CCW there means triangles look CCW from OUTSIDE the sphere (n_hat
    //    outward, right-handed basis), which matches the forward/outward
    //    face sense.
    let mut area2 = 0.0f64;
    for i in 0..n {
        let j = (i + 1) % n;
        area2 += poly2[i][0] * poly2[j][1] - poly2[j][0] * poly2[i][1];
    }
    let mut idx_order: Vec<usize> = (0..n).collect();
    if area2 < 0.0 {
        idx_order.reverse();
        poly2.reverse();
    }

    // 5. Interior Steiner grid: step ≈ 2× median boundary edge length
    //    (matches the rim sampling density; deterministic regular grid).
    let mut edge_lens: Vec<f64> = Vec::with_capacity(n);
    for i in 0..n {
        let j = (i + 1) % n;
        let dx = boundary_points[j].x - boundary_points[i].x;
        let dy = boundary_points[j].y - boundary_points[i].y;
        let dz = boundary_points[j].z - boundary_points[i].z;
        edge_lens.push((dx * dx + dy * dy + dz * dz).sqrt());
    }
    edge_lens.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let median_edge = edge_lens[edge_lens.len() / 2];
    let step = (2.0 * median_edge).max(1e-6);

    let min_x = poly2.iter().map(|p| p[0]).fold(f64::MAX, f64::min);
    let max_x = poly2.iter().map(|p| p[0]).fold(f64::MIN, f64::max);
    let min_y = poly2.iter().map(|p| p[1]).fold(f64::MAX, f64::min);
    let max_y = poly2.iter().map(|p| p[1]).fold(f64::MIN, f64::max);

    // 5b. s150: RIM-OFFSET Steiner ring — one offset point per boundary
    // vertex, shifted inward along the local interior-normal. Without this
    // ring, a sparse grid leaves the rim zone Steiner-free and the CDT
    // builds "ears" out of PURE CACHE vertices of the shared rim; the
    // neighbouring face (same sphere, opposite lune) builds THE SAME ears
    // from the same shared cache vertices, and the merge drops them as
    // cross-face duplicates (measured: GEAR_LEVER f8 lost 42 of 107 tris,
    // leaving bnd chords with partners at 0.000 on BOTH sides). The offset
    // ring gives each face its OWN interior vertices next to the rim, so
    // the rim chords are 2-user edges of DIFFERENT triangles.
    let offset_dist = {
        let min_sep_pre = 1e-6 * sphere.radius.max(1e-9);
        (0.5 * step).max((0.3 * median_edge).max(0.5 * min_sep_pre) * 2.0)
    };
    let mut interior2: Vec<[f64; 2]> = Vec::new();
    for i in 0..n {
        let prev = if i == 0 { n - 1 } else { i - 1 };
        let next = if i + 1 == n { 0 } else { i + 1 };
        // interior normal = normalized bisector of the two edge normals
        let (ax, ay) = (poly2[i][0], poly2[i][1]);
        let (px, py) = (poly2[prev][0], poly2[prev][1]);
        let (qx, qy) = (poly2[next][0], poly2[next][1]);
        // edge normals pointing inward (polygon is CCW → interior is left
        // of each directed edge → normal = (-ey, ex))
        let e1x = ax - px;
        let e1y = ay - py;
        let e2x = qx - ax;
        let e2y = qy - ay;
        let l1 = (e1x * e1x + e1y * e1y).sqrt().max(1e-15);
        let l2 = (e2x * e2x + e2y * e2y).sqrt().max(1e-15);
        let nx = -e1y / l1 - e2y / l2;
        let ny = e1x / l1 + e2x / l2;
        let nl = (nx * nx + ny * ny).sqrt().max(1e-15);
        let ox = ax + nx / nl * offset_dist;
        let oy = ay + ny / nl * offset_dist;
        if crate::custom_cdt::point_in_polygon([ox, oy], &poly2) {
            interior2.push([ox, oy]);
        }
    }

    // 5c. Interior grid Steiner points (regular deterministic grid).
    let min_sep = 1e-6 * sphere.radius.max(1e-9);
    // s150: Steiner INSET — a grid point that lands ON or very close to a
    // boundary chord SPLITS the constraint edge into two segments (the CDT
    // inserts it on the edge) and the neighbour face keeps the whole chord:
    // the merge then has no edge identity and BOTH sides leak as bnd (measured
    // on GEAR_LEVER #3556 f7/f8: chords 0.1865 with partners at 0.000).
    // Keep every grid Steiner a clear distance away from the polygon EDGES
    // (not just the vertices) — and OUTSIDE the rim-offset ring's zone, so
    // grid points cannot coincide with (or come sub-tolerance close to) the
    // offset points and breed degenerate CDT slivers that the repair eats.
    let inset = (0.75 * step).max(0.3 * median_edge).max(0.5 * min_sep);
    let nx_cells = ((max_x - min_x) / step).ceil() as usize;
    let ny_cells = ((max_y - min_y) / step).ceil() as usize;
    for ix in 0..=nx_cells {
        for iy in 0..=ny_cells {
            let x = min_x + step * ix as f64;
            let y = min_y + step * iy as f64;
            // strictly interior test + keep away from the boundary EDGES
            if !crate::custom_cdt::point_in_polygon([x, y], &poly2) {
                continue;
            }
            let mut near_edge = false;
            for i in 0..n {
                let j = (i + 1) % n;
                let (ax, ay) = (poly2[i][0], poly2[i][1]);
                let (bx, by) = (poly2[j][0], poly2[j][1]);
                let ex = bx - ax;
                let ey = by - ay;
                let elen2 = ex * ex + ey * ey;
                let t = if elen2 > 1e-30 {
                    (((x - ax) * ex + (y - ay) * ey) / elen2).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                let qx = ax + t * ex - x;
                let qy = ay + t * ey - y;
                if (qx * qx + qy * qy).sqrt() < inset {
                    near_edge = true;
                    break;
                }
            }
            if near_edge {
                continue;
            }
            let mut too_close = false;
            for p in &poly2 {
                if (p[0] - x).abs() < min_sep && (p[1] - y).abs() < min_sep {
                    too_close = true;
                    break;
                }
            }
            if too_close {
                continue;
            }
            // also keep clear of the already-placed offset-ring Steiner points
            let sep2 = (0.4 * step).max(min_sep);
            let mut clash = false;
            for p in &interior2 {
                let dx = p[0] - x;
                let dy = p[1] - y;
                if (dx * dx + dy * dy).sqrt() < sep2 {
                    clash = true;
                    break;
                }
            }
            if !clash {
                interior2.push([x, y]);
            }
        }
    }
    // Cap the Steiner count for pathological density (huge faces).
    if interior2.len() > 4096 {
        interior2.truncate(4096);
    }

    // 6. Constrained Delaunay triangulation on the tangent plane.
    let tris = crate::custom_cdt::triangulate_polygon_cdt(&poly2, &[], &interior2);
    if tris.is_empty() {
        return mesh;
    }

    // 7. Assemble the 3D mesh: boundary vertices BIT-EXACT (cache), interior
    //    vertices re-projected ONTO the sphere.
    let nb = poly2.len();
    for &bi in &idx_order {
        let p = boundary_points[bi];
        let idx = mesh.add_vertex(p);
        // radial normal in the ORIGINAL point (exact sphere normal)
        let dx = p.x - sphere.center.x;
        let dy = p.y - sphere.center.y;
        let dz = p.z - sphere.center.z;
        let l = (dx * dx + dy * dy + dz * dz).sqrt().max(1e-15);
        let nrm = orient_normal(
            draper_geometry::Direction3d::new(dx / l, dy / l, dz / l).unwrap_or(draper_geometry::Direction3d::Z),
            forward,
        );
        mesh.add_vertex_normal(idx, [nrm.x, nrm.y, nrm.z]);
    }
    for q in &interior2 {
        // s150: lift the 2D point onto the TANGENT plane at the patch pole
        // (center + R·n̂1 + x·e1 + y·e2), then project radially onto the
        // sphere. Lifting through center + x·e1 + y·e2 (the plane through
        // the CENTER) instead squashes every Steiner into the "equator"
        // plane ⊥ n̂1 — measured: GEAR_LEVER f1 got ALL its Steiner points
        // collapsed into the meridian plane z=0, breeding flat fans the
        // flap-cleaner ate wholesale. The tangent lift keeps the dome shape.
        let px = sphere.center.x + sphere.radius * n_hat[0] + q[0] * e1[0] + q[1] * e2[0];
        let py = sphere.center.y + sphere.radius * n_hat[1] + q[0] * e1[1] + q[1] * e2[1];
        let pz = sphere.center.z + sphere.radius * n_hat[2] + q[0] * e1[2] + q[1] * e2[2];
        let dx = px - sphere.center.x;
        let dy = py - sphere.center.y;
        let dz = pz - sphere.center.z;
        let l = (dx * dx + dy * dy + dz * dz).sqrt().max(1e-15);
        let p = Point3d::new(
            sphere.center.x + sphere.radius * dx / l,
            sphere.center.y + sphere.radius * dy / l,
            sphere.center.z + sphere.radius * dz / l,
        );
        let idx = mesh.add_vertex(p);
        let nrm = orient_normal(
            draper_geometry::Direction3d::new(dx / l, dy / l, dz / l).unwrap_or(draper_geometry::Direction3d::Z),
            forward,
        );
        mesh.add_vertex_normal(idx, [nrm.x, nrm.y, nrm.z]);
    }

    // 8. Triangles: CDT indices refer to [boundary (CCW order) | interior].
    //    CCW in the (e1, e2) plane == outward normals for a forward face.
    for t in &tris {
        let (a, b, c) = (t[0] as usize, t[1] as usize, t[2] as usize);
        if a >= nb + interior2.len() || b >= nb + interior2.len() || c >= nb + interior2.len() {
            return TriangleMesh::new(); // index desync — degenerate, let caller fall back
        }
        if forward {
            mesh.add_triangle(a as u32, b as u32, c as u32);
        } else {
            mesh.add_triangle(a as u32, c as u32, b as u32);
        }
    }
    mesh
}

// ============================================================
// s151: sphere POLAR SECTOR fan triangulation (wrap-lune class)
// ============================================================

/// s151: detected structure of a sphere "polar sector" face.
///
/// The wrap-lune class (GEAR_LEVER #3556 f7/f8 — the second ball head):
/// the face is a HALF of a big polar cap, bounded by
///   * TWO ARCS OF THE SAME GREAT CIRCLE through the far pole P
///     (the STEP model splits the z=0 great circle into two EDGE_CURVEs
///     meeting at the pole vertex), and
///   * ONE ARC of the cut small circle (a plane NOT through the sphere
///     center — the cone/sphere intersection) connecting the two far
///     endpoints.
/// In the polar frame around the cut-plane normal â the patch is an
/// axis-aligned RECTANGLE {φ ∈ [φ_lo, φ_lo+Δ], θ ∈ [θ_cut, π]} with the
/// degenerate apex P at θ=π. The s150 tangent-plane projection of such a
/// patch FOLDS along the great circle (the pole sits inside the tangent
/// region, rim polar angles from the centroid exceed 90°): measured fallout
/// 21 bnd + 36 non-manifold 4-user chords per lune — the rim-offset
/// Steiner ring of the folded boundary lands ON the meridian circle and
/// the two mirror lunes emit mismatched chord networks.
struct SpherePolarSector {
    /// Cut-plane normal â (unit, from the sphere center toward the cut plane).
    axis: [f64; 3],
    /// Deterministic right-handed basis (e1, e2, axis): φ = atan2(·e2, ·e1).
    e1: [f64; 3],
    e2: [f64; 3],
    /// Unwrapped φ of the low side (chain B end / arch start).
    phi_lo: f64,
    /// Unwrapped φ span of the sector (arch sweep, > 0).
    phi_span: f64,
    /// Index of the apex P in boundary_points (bit-exact cached rim point).
    apex_idx: usize,
    /// chain A: indices E_a → … → P (the high-φ side, φ = φ_lo+span).
    chain_a: Vec<usize>,
    /// chain B: indices P → … → E_b (the low-φ side, φ = φ_lo).
    chain_b: Vec<usize>,
    /// arch: indices E_b → … → E_a, unwrapped φ strictly increasing.
    arch: Vec<usize>,
    /// Interior θ levels (exclusive of θ=π apex and θ=θ_cut ring),
    /// sorted from the apex side (θ near π) toward the cut.
    theta_levels: Vec<f64>,
}

/// s151: detect the polar-sector structure on a sphere rim loop.
/// Returns None when the rim is not exactly [two great-circle chains
/// meeting at the far pole] + [one constant-θ cut chain] — the caller then
/// keeps its historical emission bit-for-bit.
fn detect_sphere_polar_sector(
    sphere: &SphereSurface,
    boundary_points: &[Point3d],
) -> Option<SpherePolarSector> {
    let n = boundary_points.len();
    let dbg_sector = std::env::var("DRAPPER_DUMP_SECTOR").is_ok();
    macro_rules! reject {
        ($why:expr) => {{
            if dbg_sector {
                eprintln!("SECTORDBG reject: {}", $why);
            }
            return None;
        }};
    }
    if n < 8 {
        reject!("site01");
    }
    let o = &sphere.center;
    let r = sphere.radius;
    let tol_g = 1e-6 * r.max(1e-9);

    // 1. Find the great-circle plane G (through the center) carrying the
    //    most rim points. The two meridian chains of the sector lie on it.
    let mut best_normal = [0.0f64; 3];
    let mut best_count = 0usize;
    for i in 0..n {
        let a = &boundary_points[i];
        let b = &boundary_points[(i + 1) % n];
        let ux = b.x - a.x;
        let uy = b.y - a.y;
        let uz = b.z - a.z;
        let (ax, ay, az) = (a.x - o.x, a.y - o.y, a.z - o.z);
        let (bx, by, bz) = (b.x - o.x, b.y - o.y, b.z - o.z);
        let nx = ay * bz - az * by;
        let ny = az * bx - ax * bz;
        let nz = ax * by - ay * bx;
        let len = (nx * nx + ny * ny + nz * nz).sqrt();
        if len < 1e-12 * r * r {
            continue;
        }
        let (nx, ny, nz) = (nx / len, ny / len, nz / len);
        let mut cnt = 0usize;
        for p in boundary_points {
            let d = (p.x - o.x) * nx + (p.y - o.y) * ny + (p.z - o.z) * nz;
            if d.abs() <= tol_g {
                cnt += 1;
            }
        }
        if cnt > best_count {
            best_count = cnt;
            best_normal = [nx, ny, nz];
        }
    }
    // Both meridian chains must be present: strictly more than half the rim.
    if best_count * 2 <= n || best_count < 6 {
        reject!("Both meridian chains must be present: strictly more than half the rim.");
    }
    let on_g: Vec<bool> = boundary_points
        .iter()
        .map(|p| {
            let d = (p.x - o.x) * best_normal[0]
                + (p.y - o.y) * best_normal[1]
                + (p.z - o.z) * best_normal[2];
            d.abs() <= tol_g
        })
        .collect();

    // 2. Cyclic run structure: exactly ONE off-G run (the cut arc interior)
    //    with ≥ 2 points; the on-G complement is the meridian chains.
    let mut off_runs: Vec<(usize, usize)> = Vec::new(); // [start, len)
    let mut i = 0usize;
    while i < n {
        if !on_g[i] {
            let start = i;
            let mut len = 0usize;
            while i < n && !on_g[i] {
                len += 1;
                i += 1;
            }
            off_runs.push((start, len));
        } else {
            i += 1;
        }
    }
    // merge wrap-around: if the first run starts at 0 and the last ends at n
    if off_runs.len() >= 2 && off_runs[0].0 == 0 && off_runs[off_runs.len() - 1].0 + off_runs[off_runs.len() - 1].1 == n {
        let last = off_runs.pop().unwrap();
        off_runs[0].1 += last.1;
    }
    if off_runs.len() != 1 || off_runs[0].1 < 2 {
        reject!("site02");
    }
    let (arch_start, arch_len) = off_runs[0];
    let mut arch_interior: Vec<usize> = (0..arch_len).map(|k| (arch_start + k) % n).collect();

    // 3. Cut plane: Newell normal of the arch points; â oriented toward them.
    let mut nx = 0.0f64;
    let mut ny = 0.0f64;
    let mut nz = 0.0f64;
    for k in 0..arch_interior.len() {
        let p = &boundary_points[arch_interior[k]];
        let q = &boundary_points[arch_interior[(k + 1) % arch_interior.len()]];
        nx += (p.y - q.y) * (p.z + q.z);
        ny += (p.z - q.z) * (p.x + q.x);
        nz += (p.x - q.x) * (p.y + q.y);
    }
    let nlen = (nx * nx + ny * ny + nz * nz).sqrt();
    if nlen < 1e-12 * r * r {
        reject!("site03");
    }
    let mut axis = [nx / nlen, ny / nlen, nz / nlen];
    // arch centroid → orient â toward the cut plane
    let mut cx = 0.0f64;
    let mut cy = 0.0f64;
    let mut cz = 0.0f64;
    for &ai in &arch_interior {
        cx += boundary_points[ai].x;
        cy += boundary_points[ai].y;
        cz += boundary_points[ai].z;
    }
    let m = arch_interior.len() as f64;
    let (cx, cy, cz) = (cx / m, cy / m, cz / m);
    let toward = (cx - o.x) * axis[0] + (cy - o.y) * axis[1] + (cz - o.z) * axis[2];
    if toward < 0.0 {
        axis = [-axis[0], -axis[1], -axis[2]];
    }
    // θ_cut sanity: the cut must be a real small circle (plane not through O).
    let plane_off = ((cx - o.x) * axis[0] + (cy - o.y) * axis[1] + (cz - o.z) * axis[2]).abs();
    if plane_off < 1e-6 * r {
        return None; // the "cut" passes through the center — not a sector
    }
    let theta_cut = (plane_off / r).clamp(-1.0, 1.0).acos();
    if !(0.02..(PI - 0.02)).contains(&theta_cut) {
        reject!("site04");
    }
    // every arch point must sit on that plane (constant θ)
    for &ai in &arch_interior {
        let p = &boundary_points[ai];
        let d = (p.x - cx) * axis[0] + (p.y - cy) * axis[1] + (p.z - cz) * axis[2];
        if d.abs() > tol_g {
            reject!("site05");
        }
    }

    // 4. Deterministic right-handed basis (e1, e2, axis).
    let seed = if axis[0].abs() < 0.9 {
        [1.0f64, 0.0, 0.0]
    } else {
        [0.0f64, 1.0, 0.0]
    };
    let sd = seed[0] * axis[0] + seed[1] * axis[1] + seed[2] * axis[2];
    let e1_raw = [
        seed[0] - sd * axis[0],
        seed[1] - sd * axis[1],
        seed[2] - sd * axis[2],
    ];
    let e1_len = (e1_raw[0] * e1_raw[0] + e1_raw[1] * e1_raw[1] + e1_raw[2] * e1_raw[2]).sqrt();
    if e1_len < 1e-12 {
        reject!("site06");
    }
    let e1 = [e1_raw[0] / e1_len, e1_raw[1] / e1_len, e1_raw[2] / e1_len];
    let e2 = [
        axis[1] * e1[2] - axis[2] * e1[1],
        axis[2] * e1[0] - axis[0] * e1[2],
        axis[0] * e1[1] - axis[1] * e1[0],
    ];
    let phi_of = |p: &Point3d| -> f64 {
        let dx = p.x - o.x;
        let dy = p.y - o.y;
        let dz = p.z - o.z;
        let a = dx * e1[0] + dy * e1[1] + dz * e1[2];
        let b = dx * e2[0] + dy * e2[1] + dz * e2[2];
        b.atan2(a)
    };
    let theta_of = |p: &Point3d| -> f64 {
        let dx = p.x - o.x;
        let dy = p.y - o.y;
        let dz = p.z - o.z;
        let d = (dx * axis[0] + dy * axis[1] + dz * axis[2]) / r.max(1e-15);
        d.clamp(-1.0, 1.0).acos()
    };

    // 5. Unwrap the arch φ (RAW loop order — φ values and point indices stay
    //    PAIRED; nothing is reversed here: the on-run adjacency below depends
    //    on the raw block ends). The unwrapped run must be strictly monotonic
    //    (a circular arc); its end VALUES fix φ_lo/φ_hi.
    let mut arch_phis: Vec<f64> = arch_interior.iter().map(|&ai| phi_of(&boundary_points[ai])).collect();
    {
        // unwrap consecutive
        for k in 1..arch_phis.len() {
            let mut d = arch_phis[k] - arch_phis[k - 1];
            while d > PI {
                d -= 2.0 * PI;
            }
            while d < -PI {
                d += 2.0 * PI;
            }
            arch_phis[k] = arch_phis[k - 1] + d;
        }
    }
    for w in 1..arch_phis.len() {
        if (arch_phis[w] - arch_phis[w - 1]).abs() < 1e-12 {
            reject!("site07 arch not strictly monotonic");
        }
    }
    let arch_first_raw = arch_phis[0];
    let arch_last_raw = arch_phis[arch_phis.len() - 1];
    if (arch_last_raw - arch_first_raw).abs() >= 2.0 * PI - 1e-9 {
        return None; // full circle — no chains, not a sector
    }
    // φ_lo/φ_hi by VALUE (independent of the block's traversal direction).
    let (phi_lo, phi_hi) = if arch_first_raw < arch_last_raw {
        (arch_first_raw, arch_last_raw)
    } else {
        (arch_last_raw, arch_first_raw)
    };
    let phi_span = phi_hi - phi_lo;
    if phi_span >= 2.0 * PI - 1e-9 {
        return None; // full circle — no chains, not a sector
    }

    // 6. The apex: the far pole P = O − R·â must be a cached rim point on G.
    let px = o.x - r * axis[0];
    let py = o.y - r * axis[1];
    let pz = o.z - r * axis[2];
    let mut apex_idx = usize::MAX;
    let mut apex_dist = f64::INFINITY;
    for (i, p) in boundary_points.iter().enumerate() {
        let d = ((p.x - px) * (p.x - px) + (p.y - py) * (p.y - py) + (p.z - pz) * (p.z - pz)).sqrt();
        if d < apex_dist {
            apex_dist = d;
            apex_idx = i;
        }
    }
    if apex_dist > 1e-6 * r || !on_g[apex_idx] {
        reject!("site08");
    }

    // 7. Split the on-G run into the two chains at the apex.
    //    on-G run in RAW loop order: starts right after the arch block's
    //    LAST point, ends right before the block's FIRST point.
    let arch_first = arch_interior[0];
    let arch_last = arch_interior[arch_interior.len() - 1];
    let mut on_run: Vec<usize> = Vec::with_capacity(best_count);
    let mut k = (arch_last + 1) % n;
    while k != arch_first {
        if on_g[k] {
            on_run.push(k);
        }
        k = (k + 1) % n;
        if on_run.len() > n {
            reject!("site09");
        }
    }
    let apex_pos = match on_run.iter().position(|&x| x == apex_idx) {
        Some(p) => p,
        None => {
            if dbg_sector {
                eprintln!("SECTORDBG reject: apex not on the on-G run");
            }
            return None;
        }
    };
    // chain_x runs E_x → P (adjacent to the block's LAST point);
    // chain_y runs P → E_y (ends adjacent to the block's FIRST point).
    let chain_x: Vec<usize> = on_run[..=apex_pos].to_vec();
    let chain_y: Vec<usize> = on_run[apex_pos..].to_vec();
    if chain_x.len() < 3 || chain_y.len() < 3 {
        reject!("site10");
    }

    // 8. Assign the φ sides by VALUE: chain_x is adjacent to the block end
    //    whose unwrapped φ is either phi_lo or phi_hi — align and compare.
    let align = |mut phi: f64, target: f64| -> f64 {
        while phi - target > PI {
            phi -= 2.0 * PI;
        }
        while target - phi > PI {
            phi += 2.0 * PI;
        }
        phi
    };
    // NOTE: the APEX P sits at θ=π — the pole of the (φ,θ) frame — where φ
    // is degenerate (atan2 of two ~zeros). It is the shared endpoint of
    // both chains (chain_x's last, chain_y's first) and is emitted as ring 0
    // by the fan — EXCLUDE it from the φ-constancy checks.
    let phi_x = align(phi_of(&boundary_points[chain_x[0]]), (phi_lo + phi_hi) * 0.5);
    let x_is_hi = (phi_x - phi_hi).abs() < (phi_x - phi_lo).abs();
    // chain_a = the HIGH-φ side running E_a → P; chain_b = the LOW-φ side
    // running P → E_b (the emitter's indexing convention).
    let (chain_a, chain_b): (Vec<usize>, Vec<usize>) = if x_is_hi {
        (chain_x, chain_y)
    } else {
        let mut a = chain_y.clone();
        a.reverse(); // E_y → P
        let mut b = chain_x.clone();
        b.reverse(); // P → E_x
        (a, b)
    };
    let phi_a = align(phi_of(&boundary_points[chain_a[0]]), phi_hi);
    let phi_b = align(phi_of(&boundary_points[chain_b[chain_b.len() - 1]]), phi_lo);
    for &ci in chain_a[..chain_a.len() - 1].iter() {
        let p = &boundary_points[ci];
        let d = (phi_of(p) - phi_a).abs();
        let d = d.min((d - 2.0 * PI).abs());
        if d > 1e-6 {
            if dbg_sector {
                let v: Vec<f64> = chain_a
                    .iter()
                    .map(|&kk| phi_of(&boundary_points[kk]))
                    .collect();
                eprintln!(
                    "SECTORDBG site11 phi_a={:.9} nphi={} phis={:.3?}",
                    phi_a,
                    v.len(),
                    &v[..v.len().min(40)]
                );
            }
            reject!("site11 chain_a phi not constant");
        }
    }
    for &ci in chain_b[1..].iter() {
        let p = &boundary_points[ci];
        let d = (phi_of(p) - phi_b).abs();
        let d = d.min((d - 2.0 * PI).abs());
        if d > 1e-6 {
            reject!("site12");
        }
    }
    // The chains' END vertices are the arch's SHARED endpoints E_a/E_b —
    // they sit ON the great circle (classified on_g) and are therefore NOT
    // part of the arch interior run. Their φ values EXTEND the interior's
    // range: [phi_b … interior_lo … interior_hi … phi_a]. The TRUE sector
    // range (used by the emitter) includes the endpoints.
    if !(phi_b <= phi_lo + 1e-6 && phi_hi <= phi_a + 1e-6 && phi_a > phi_b) {
        if dbg_sector {
            eprintln!(
                "SECTORDBG site13 phi_a={:.9} phi_hi={:.9} phi_b={:.9} phi_lo={:.9} x_is_hi={} da={:.3e} db={:.3e}",
                phi_a,
                phi_hi,
                phi_b,
                phi_lo,
                x_is_hi,
                (phi_a - phi_hi).abs(),
                (phi_b - phi_lo).abs()
            );
        }
        reject!("site13 chains do not extend the arch range");
    }
    let phi_hi = phi_a;
    let phi_lo = phi_b;
    let phi_span = phi_hi - phi_lo;
    if phi_span >= 2.0 * PI - 1e-9 {
        return None; // full circle — no chains, not a sector
    }
    if chain_a.len() != chain_b.len() {
        reject!("site14");
    }
    // θ levels: chain A runs E_a → P (θ from θ_cut up to π), chain B P → E_b.
    let mut theta_levels = Vec::with_capacity(chain_a.len());
    let tol_lvl = 1e-7;
    for j in 1..chain_a.len() - 1 {
        let ta = theta_of(&boundary_points[chain_a[j]]);
        let tb = theta_of(&boundary_points[chain_b[chain_b.len() - 1 - j]]);
        if (ta - tb).abs() > tol_lvl {
            reject!("site15");
        }
        theta_levels.push(ta);
    }
    // strictly increasing θ toward the apex (chain A order: E_a → P)
    for w in 1..theta_levels.len() {
        if theta_levels[w] <= theta_levels[w - 1] {
            reject!("strictly increasing θ toward the apex (chain A order: E_a → P)");
        }
    }

    // arch (full outer polyline): E_b → … → E_a with unwrapped increasing φ.
    let mut arch: Vec<usize> = Vec::with_capacity(arch_interior.len() + 2);
    arch.push(chain_b[chain_b.len() - 1]);
    let mut phis_sorted: Vec<(f64, usize)> = arch_interior
        .iter()
        .enumerate()
        .map(|(k, &ai)| (arch_phis[k], ai))
        .collect();
    phis_sorted.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
    for &(_, ai) in &phis_sorted {
        arch.push(ai);
    }
    arch.push(chain_a[0]);

    Some(SpherePolarSector {
        axis,
        e1,
        e2,
        phi_lo,
        phi_span,
        apex_idx,
        chain_a,
        chain_b,
        arch,
        theta_levels,
    })
}

/// s151: emit the polar sector as an apex fan + φ-zipper quad strips.
///
/// All RIM geometry is bit-exact from the edge cache: the apex vertex, the
/// two chain polylines (side rays), and the cut-arc polyline (outer ring).
/// Interior ring points are placed at uniform unwrapped φ with the same
/// 2×median-rim-step convention as the s150 lune planar arm. Adjacent rings
/// may carry different point counts — the φ-ordered zipper walks both
/// chains deterministically.
fn triangulate_sphere_polar_sector(
    sphere: &SphereSurface,
    boundary_points: &[Point3d],
    sector: &SpherePolarSector,
    _params: &TriangulationParams,
    forward: bool,
) -> TriangleMesh {
    let mut mesh = TriangleMesh::new();
    let o = &sphere.center;
    let r = sphere.radius;
    let n = boundary_points.len();
    if n < 8 || sector.arch.len() < 3 {
        return mesh;
    }

    // Target azimuthal step: 2× median rim chord (s150 planar-arm convention).
    let mut chords: Vec<f64> = Vec::with_capacity(n);
    for i in 0..n {
        let a = &boundary_points[i];
        let b = &boundary_points[(i + 1) % n];
        let d = ((b.x - a.x) * (b.x - a.x) + (b.y - a.y) * (b.y - a.y) + (b.z - a.z) * (b.z - a.z)).sqrt();
        if d > 1e-12 {
            chords.push(d);
        }
    }
    if chords.is_empty() {
        return mesh;
    }
    chords.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let step_phi = (2.0 * chords[chords.len() / 2]).max(1e-6);

    let point_at = |phi: f64, theta: f64| -> Point3d {
        let s = theta.sin();
        let c = theta.cos();
        let ex = s * (phi.cos() * sector.e1[0] + phi.sin() * sector.e2[0]) + c * sector.axis[0];
        let ey = s * (phi.cos() * sector.e1[1] + phi.sin() * sector.e2[1]) + c * sector.axis[1];
        let ez = s * (phi.cos() * sector.e1[2] + phi.sin() * sector.e2[2]) + c * sector.axis[2];
        Point3d::new(o.x + r * ex, o.y + r * ey, o.z + r * ez)
    };
    let phi_unwrap_to = |mut phi: f64, lo: f64| -> f64 {
        while phi - lo > PI {
            phi -= 2.0 * PI;
        }
        while lo - phi > PI {
            phi += 2.0 * PI;
        }
        phi
    };

    // ── Rings: ring 0 = [apex], rings 1..m-1 = interior levels,
    //    ring m = the cut-arc polyline (bit-exact). ──
    struct RingPt {
        phi: f64,
    }
    // Radial vertex: add the (bit-exact or Steiner) point with its outward
    // radial normal. One helper fn to avoid double-mutable closures.
    fn add_radial_vertex(mesh: &mut TriangleMesh, p: &Point3d, o: &Point3d, forward: bool) -> u32 {
        let idx = mesh.add_vertex(*p);
        let dx = p.x - o.x;
        let dy = p.y - o.y;
        let dz = p.z - o.z;
        let l = (dx * dx + dy * dy + dz * dz).sqrt().max(1e-15);
        let nrm = orient_normal(
            draper_geometry::Direction3d::new(dx / l, dy / l, dz / l).unwrap_or(draper_geometry::Direction3d::Z),
            forward,
        );
        mesh.add_vertex_normal(idx, [nrm.x, nrm.y, nrm.z]);
        idx
    }
    let mut vertex_of: Vec<Vec<u32>> = Vec::with_capacity(sector.theta_levels.len() + 2);

    let phi_lo = sector.phi_lo;
    let phi_hi = sector.phi_lo + sector.phi_span;

    let mut rings: Vec<Vec<RingPt>> = Vec::with_capacity(sector.theta_levels.len() + 2);

    // Ring 0: the apex (degenerate).
    {
        let p = boundary_points[sector.apex_idx];
        let idx = add_radial_vertex(&mut mesh, &p, o, forward);
        rings.push(vec![RingPt {
            phi: (phi_lo + phi_hi) * 0.5, // mid-φ label for the zipper
        }]);
        vertex_of.push(vec![idx]);
    }

    // Interior rings: chainB[j] (low-φ) … uniform-φ steiners … chainA[j] (high-φ).
    // theta_levels are stored from the CUT side toward the apex (detector
    // walks chain A in E_a → P order); the fan consumes them from the APEX
    // side, hence the reversed index.
    let m_levels = sector.theta_levels.len();
    for j in 0..m_levels {
        let theta = sector.theta_levels[m_levels - 1 - j];
        // chain A runs E_a → P: index (chain_a.len()-2-j) is the point at
        // level j counting from the apex; chain B runs P → E_b: index j+1.
        let ca_j = sector.chain_a[sector.chain_a.len() - 2 - j];
        let cb_j = sector.chain_b[j + 1];
        let arc = r * theta.sin() * sector.phi_span;
        let n_seg = ((arc / step_phi).round() as i64).max(1) as usize; // segments across
        let mut ring: Vec<RingPt> = Vec::with_capacity(n_seg + 1);
        let mut verts: Vec<u32> = Vec::with_capacity(n_seg + 1);
        let pb = &boundary_points[cb_j];
        let ib = add_radial_vertex(&mut mesh, pb, o, forward);
        verts.push(ib);
        ring.push(RingPt { phi: phi_lo });
        for s in 1..n_seg {
            let phi = phi_lo + sector.phi_span * s as f64 / n_seg as f64;
            let p = point_at(phi, theta);
            let is = add_radial_vertex(&mut mesh, &p, o, forward);
            verts.push(is);
            ring.push(RingPt { phi });
        }
        let pa = &boundary_points[ca_j];
        let ia = add_radial_vertex(&mut mesh, pa, o, forward);
        verts.push(ia);
        ring.push(RingPt { phi: phi_hi });
        rings.push(ring);
        vertex_of.push(verts);
    }

    // Outer ring: the cut-arc polyline (bit-exact), unwrapped φ increasing.
    {
        let mut ring: Vec<RingPt> = Vec::with_capacity(sector.arch.len());
        let mut verts: Vec<u32> = Vec::with_capacity(sector.arch.len());
        for &ai in &sector.arch {
            let p = &boundary_points[ai];
            let i = add_radial_vertex(&mut mesh, p, o, forward);
            let phi = phi_unwrap_to(
                {
                    let dx = p.x - o.x;
                    let dy = p.y - o.y;
                    let dz = p.z - o.z;
                    let a = dx * sector.e1[0] + dy * sector.e1[1] + dz * sector.e1[2];
                    let b = dx * sector.e2[0] + dy * sector.e2[1] + dz * sector.e2[2];
                    b.atan2(a)
                },
                phi_lo,
            );
            verts.push(i);
            ring.push(RingPt { phi });
        }
        rings.push(ring);
        vertex_of.push(verts);
    }

    // ── Zipper strips between consecutive rings (φ-ordered walk). ──
    // Canonical winding (see s151 notes): rings ordered from the apex
    // toward the cut; triangle (A_lo, A_hi, B_hi) / (A_lo, B_hi, B_lo)
    // with A = ring nearer the apex and B = ring nearer the cut is
    // CCW seen from OUTSIDE the sphere.
    fn emit_tri(mesh: &mut TriangleMesh, a: u32, b: u32, c: u32, forward: bool) {
        if forward {
            mesh.add_triangle(a, b, c);
        } else {
            mesh.add_triangle(a, c, b);
        }
    }
    for w in 0..rings.len() - 1 {
        let ring_a = &rings[w];
        let ring_b = &rings[w + 1];
        let vert_a = &vertex_of[w];
        let vert_b = &vertex_of[w + 1];
        let (na, nb) = (ring_a.len(), ring_b.len());
        let (mut ia, mut ib) = (0usize, 0usize);
        while ia + 1 < na || ib + 1 < nb {
            let advance_a = if ia + 1 >= na {
                false
            } else if ib + 1 >= nb {
                true
            } else {
                ring_a[ia + 1].phi <= ring_b[ib + 1].phi
            };
            let (va, vb) = (vert_a[ia], vert_b[ib]);
            if advance_a {
                let van = vert_a[ia + 1];
                let vbn = vert_b[ib.min(nb - 1)];
                emit_tri(&mut mesh, va, van, vbn, forward);
                ia += 1;
            } else {
                let vbn = vert_b[ib + 1];
                emit_tri(&mut mesh, va, vbn, vb, forward);
                ib += 1;
            }
        }
    }

    mesh
}

/// s152: the polar-annulus-sector structure of a sphere rim loop:
/// [two constant-φ meridian chains of ONE great circle] +
/// [two constant-θ cut arcs of parallel cut planes ⊥ â].
struct SpherePolarAnnulus {
    /// Polar frame axis (unit; cut planes are perpendicular to it).
    axis: [f64; 3],
    /// Deterministic right-handed basis (e1, e2, axis).
    e1: [f64; 3],
    e2: [f64; 3],
    /// Unwrapped φ of the low side (chain_lo).
    phi_lo: f64,
    /// Unwrapped φ span of the sector (> 0).
    phi_span: f64,
    /// θ of the inner cut arc (SMALLER polar angle).
    theta_in: f64,
    /// θ of the outer cut arc (LARGER polar angle, nearer the far pole).
    theta_out: f64,
    /// Inner cut-arc polyline (bit-exact rim points), unwrapped φ increasing.
    arc_in: Vec<usize>,
    /// Outer cut-arc polyline (bit-exact rim points), unwrapped φ increasing.
    arc_out: Vec<usize>,
    /// Low-φ meridian chain: outer end → inner end (θ from theta_out → theta_in).
    chain_lo: Vec<usize>,
    /// High-φ meridian chain: outer end → inner end.
    chain_hi: Vec<usize>,
    /// Interior θ levels (excluding the two arc levels), descending theta_out → theta_in.
    theta_levels: Vec<f64>,
}

/// s152: detect the polar-annulus structure on a sphere rim loop.
/// Returns None when the rim is not exactly [two great-circle chains of
/// ONE plane through the center] + [two constant-θ cut arcs of parallel
/// planes] — the caller then keeps its historical emission bit-for-bit.
fn detect_sphere_polar_annulus(
    sphere: &SphereSurface,
    boundary_points: &[Point3d],
) -> Option<SpherePolarAnnulus> {
    let n = boundary_points.len();
    let dbg = std::env::var("DRAPPER_DUMP_ANNULUS").is_ok();
    macro_rules! reject {
        ($site:expr, $why:expr) => {{
            if dbg {
                eprintln!("ANNDBG reject {}: {}", $site, $why);
            }
            return None;
        }};
    }
    if n < 12 {
        reject!("A01", "n < 12");
    }
    let o = &sphere.center;
    let r = sphere.radius;
    let tol_g = 1e-6 * r.max(1e-9);

    // 1. Great-circle plane G through the center carrying the most rim
    //    points (the two meridian chains). Same search as s151.
    let mut best_normal = [0.0f64; 3];
    let mut best_count = 0usize;
    for i in 0..n {
        let a = &boundary_points[i];
        let b = &boundary_points[(i + 1) % n];
        let (ax, ay, az) = (a.x - o.x, a.y - o.y, a.z - o.z);
        let (bx, by, bz) = (b.x - o.x, b.y - o.y, b.z - o.z);
        let nx = ay * bz - az * by;
        let ny = az * bx - ax * bz;
        let nz = ax * by - ay * bx;
        let len = (nx * nx + ny * ny + nz * nz).sqrt();
        if len < 1e-12 * r * r {
            continue;
        }
        let (nx, ny, nz) = (nx / len, ny / len, nz / len);
        let mut cnt = 0usize;
        for p in boundary_points {
            let d = (p.x - o.x) * nx + (p.y - o.y) * ny + (p.z - o.z) * nz;
            if d.abs() <= tol_g {
                cnt += 1;
            }
        }
        if cnt > best_count {
            best_count = cnt;
            best_normal = [nx, ny, nz];
        }
    }
    if best_count * 2 <= n || best_count < 6 {
        reject!("A02", format!("great circle carries only {}/{}", best_count, n));
    }
    let on_g: Vec<bool> = boundary_points
        .iter()
        .map(|p| {
            let d = (p.x - o.x) * best_normal[0]
                + (p.y - o.y) * best_normal[1]
                + (p.z - o.z) * best_normal[2];
            d.abs() <= tol_g
        })
        .collect();

    // 2. Cyclic off-G runs: exactly TWO (the two cut-arc interiors).
    let mut off_runs: Vec<(usize, usize)> = Vec::new();
    let mut i = 0usize;
    while i < n {
        if !on_g[i] {
            let start = i;
            let mut len = 0usize;
            while i < n && !on_g[i] {
                len += 1;
                i += 1;
            }
            off_runs.push((start, len));
        } else {
            i += 1;
        }
    }
    if off_runs.len() >= 2 && off_runs[0].0 == 0 && off_runs[off_runs.len() - 1].0 + off_runs[off_runs.len() - 1].1 == n {
        let last = off_runs.pop().unwrap();
        off_runs[0].1 += last.1;
    }
    if off_runs.len() != 2 {
        reject!("A03", format!("off-G runs = {} (need exactly 2)", off_runs.len()));
    }
    for &(_start, len) in &off_runs {
        if len < 2 {
            reject!("A04", "a cut-arc run has < 2 points");
        }
    }
    let run_pts = |run: (usize, usize)| -> Vec<usize> {
        (0..run.1).map(|k| (run.0 + k) % n).collect()
    };
    let run_a = run_pts(off_runs[0]);
    let run_b = run_pts(off_runs[1]);

    // 3. Axis: Newell normal of run A, oriented toward run A's centroid.
    //    Run B's Newell normal must be PARALLEL (parallel cut planes).
    let newell = |ids: &[usize]| -> [f64; 3] {
        let mut nx = 0.0f64;
        let mut ny = 0.0f64;
        let mut nz = 0.0f64;
        for k in 0..ids.len() {
            let p = &boundary_points[ids[k]];
            let q = &boundary_points[ids[(k + 1) % ids.len()]];
            nx += (p.y - q.y) * (p.z + q.z);
            ny += (p.z - q.z) * (p.x + q.x);
            nz += (p.x - q.x) * (p.y + q.y);
        }
        [nx, ny, nz]
    };
    let centroid_of = |ids: &[usize]| -> [f64; 3] {
        let mut c = [0.0f64; 3];
        for &ai in ids {
            c[0] += boundary_points[ai].x;
            c[1] += boundary_points[ai].y;
            c[2] += boundary_points[ai].z;
        }
        let m = ids.len() as f64;
        [c[0] / m, c[1] / m, c[2] / m]
    };
    let na = newell(&run_a);
    let na_len = (na[0] * na[0] + na[1] * na[1] + na[2] * na[2]).sqrt();
    if na_len < 1e-12 * r * r {
        reject!("A05", "run A Newell degenerate");
    }
    let mut axis = [na[0] / na_len, na[1] / na_len, na[2] / na_len];
    let ca = centroid_of(&run_a);
    let da = (ca[0] - o.x) * axis[0] + (ca[1] - o.y) * axis[1] + (ca[2] - o.z) * axis[2];
    if da < 0.0 {
        axis = [-axis[0], -axis[1], -axis[2]];
    }
    let nb = newell(&run_b);
    let nb_len = (nb[0] * nb[0] + nb[1] * nb[1] + nb[2] * nb[2]).sqrt();
    if nb_len < 1e-12 * r * r {
        reject!("A06", "run B Newell degenerate");
    }
    let nb_hat = [nb[0] / nb_len, nb[1] / nb_len, nb[2] / nb_len];
    let par = nb_hat[0] * axis[0] + nb_hat[1] * axis[1] + nb_hat[2] * axis[2];
    if par.abs() < 1.0 - 1e-6 {
        reject!("A07", format!("cut planes not parallel (cos={:.6})", par));
    }

    // 4. θ of the two cut planes; label inner (smaller θ) / outer (larger).
    let cb = centroid_of(&run_b);
    let d_a = ((ca[0] - o.x) * axis[0] + (ca[1] - o.y) * axis[1] + (ca[2] - o.z) * axis[2]) / r;
    let d_b = ((cb[0] - o.x) * axis[0] + (cb[1] - o.y) * axis[1] + (cb[2] - o.z) * axis[2]) / r;
    let th_a = d_a.clamp(-1.0, 1.0).acos();
    let th_b = d_b.clamp(-1.0, 1.0).acos();
    for th in [th_a, th_b] {
        if !(0.02..(PI - 0.02)).contains(&th) {
            reject!("A08", format!("cut θ out of range: {:.4}", th));
        }
    }
    if (th_a - th_b).abs() <= 0.02 {
        reject!("A09", format!("cut planes coincide in θ ({:.6} vs {:.6})", th_a, th_b));
    }
    // plane constancy: every run point sits on its cut plane
    for &ai in run_a.iter() {
        let p = &boundary_points[ai];
        let d = (p.x - ca[0]) * axis[0] + (p.y - ca[1]) * axis[1] + (p.z - ca[2]) * axis[2];
        if d.abs() > tol_g {
            reject!("A10", "run A point off its cut plane");
        }
    }
    for &ai in run_b.iter() {
        let p = &boundary_points[ai];
        let d = (p.x - cb[0]) * axis[0] + (p.y - cb[1]) * axis[1] + (p.z - cb[2]) * axis[2];
        if d.abs() > tol_g {
            reject!("A11", "run B point off its cut plane");
        }
    }
    let (theta_in, arc_in_ids, theta_out, arc_out_ids) = if th_a < th_b {
        (th_a, run_a.clone(), th_b, run_b.clone())
    } else {
        (th_b, run_b.clone(), th_a, run_a.clone())
    };

    // 5. Deterministic right-handed basis (e1, e2, axis) — s151 seed rule.
    let seed = if axis[0].abs() < 0.9 {
        [1.0f64, 0.0, 0.0]
    } else {
        [0.0f64, 1.0, 0.0]
    };
    let sd = seed[0] * axis[0] + seed[1] * axis[1] + seed[2] * axis[2];
    let e1_raw = [
        seed[0] - sd * axis[0],
        seed[1] - sd * axis[1],
        seed[2] - sd * axis[2],
    ];
    let e1_len = (e1_raw[0] * e1_raw[0] + e1_raw[1] * e1_raw[1] + e1_raw[2] * e1_raw[2]).sqrt();
    if e1_len < 1e-12 {
        reject!("A12", "frame e1 degenerate");
    }
    let e1 = [e1_raw[0] / e1_len, e1_raw[1] / e1_len, e1_raw[2] / e1_len];
    let e2 = [
        axis[1] * e1[2] - axis[2] * e1[1],
        axis[2] * e1[0] - axis[0] * e1[2],
        axis[0] * e1[1] - axis[1] * e1[0],
    ];
    let phi_of = |p: &Point3d| -> f64 {
        let dx = p.x - o.x;
        let dy = p.y - o.y;
        let dz = p.z - o.z;
        let a = dx * e1[0] + dy * e1[1] + dz * e1[2];
        let b = dx * e2[0] + dy * e2[1] + dz * e2[2];
        b.atan2(a)
    };
    let theta_of = |p: &Point3d| -> f64 {
        let dx = p.x - o.x;
        let dy = p.y - o.y;
        let dz = p.z - o.z;
        let d = (dx * axis[0] + dy * axis[1] + dz * axis[2]) / r.max(1e-15);
        d.clamp(-1.0, 1.0).acos()
    };

    // 6. Full-loop cyclic φ unwrap (RAW loop order; φ and index stay
    //    paired — s151 lesson 4). Each run must be strictly monotonic in
    //    unwrapped φ (a circular arc); both runs sweep the SAME span.
    let mut phis: Vec<f64> = Vec::with_capacity(n);
    {
        let raw: Vec<f64> = boundary_points.iter().map(|p| phi_of(p)).collect();
        phis.push(raw[0]);
        for k in 1..n {
            let mut d = raw[k] - raw[k - 1];
            while d > PI {
                d -= 2.0 * PI;
            }
            while d < -PI {
                d += 2.0 * PI;
            }
            phis.push(phis[k - 1] + d);
        }
        // fold guard: no consecutive rim step may exceed half a period —
        // a folded rim (the s150 wrap-lune signature) walks long jumps.
        for k in 1..n {
            if (phis[k] - phis[k - 1]).abs() > PI * 1.001 {
                reject!("A13", format!("rim step {} exceeds π (fold signature)", k));
            }
        }
    }
    let unwrap_run = |ids: &[usize]| -> Option<Vec<f64>> {
        let base = phis[ids[0]];
        let mut out = Vec::with_capacity(ids.len());
        for &ai in ids {
            let mut phi = phis[ai];
            // align to the base
            while phi - base > PI {
                phi -= 2.0 * PI;
            }
            while base - phi > PI {
                phi += 2.0 * PI;
            }
            out.push(phi);
        }
        for w in 1..out.len() {
            if (out[w] - out[w - 1]).abs() < 1e-12 {
                return None;
            }
        }
        Some(out)
    };
    let phis_a = match unwrap_run(&run_a) {
        Some(v) => v,
        None => reject!("A14", "run A φ not strictly monotonic"),
    };
    let phis_b = match unwrap_run(&run_b) {
        Some(v) => v,
        None => reject!("A15", "run B φ not strictly monotonic"),
    };
    let span_a = phis_a[phis_a.len() - 1] - phis_a[0];
    let span_b = phis_b[phis_b.len() - 1] - phis_b[0];
    if span_a.abs() >= 2.0 * PI - 1e-9 || span_b.abs() >= 2.0 * PI - 1e-9 {
        reject!("A16", "cut arc sweeps a full circle");
    }
    if (span_a.abs() - span_b.abs()).abs() > 1e-6 * span_a.abs().max(1.0) {
        reject!("A17", format!("arc φ-spans differ ({:.6} vs {:.6})", span_a, span_b));
    }

    // 7. Chains: the two on-G runs between the arc runs (cyclic order:
    //    arc A → chain X → arc B → chain Y). Each chain includes its two
    //    corner vertices (the arc endpoints, classified on-G).
    let a_first = run_a[0];
    let a_last = run_a[run_a.len() - 1];
    let b_first = run_b[0];
    let b_last = run_b[run_b.len() - 1];
    // collect the on-G points strictly between two run ends (the corner
    // vertices adjacent to the runs are on-G and belong to the chains —
    // exactly the s151 on_run semantics)
    let walk_on = |from: usize, before: usize| -> Option<Vec<usize>> {
        let mut out = Vec::new();
        let mut k = from;
        while k != before {
            if !on_g[k] {
                return None;
            }
            out.push(k);
            k = (k + 1) % n;
            if out.len() > n {
                return None;
            }
        }
        Some(out)
    };
    let chain_x = match walk_on((a_last + 1) % n, b_first) {
        Some(c) => c,
        None => reject!("A18", "on-G walk A→B broken"),
    };
    let chain_y = match walk_on((b_last + 1) % n, a_first) {
        Some(c) => c,
        None => reject!("A19", "on-G walk B→A broken"),
    };
    if chain_x.len() < 3 || chain_y.len() < 3 {
        reject!("A20", format!("chains too short ({} / {})", chain_x.len(), chain_y.len()));
    }
    if chain_x.len() != chain_y.len() {
        reject!("A21", format!("chain lengths differ ({} vs {})", chain_x.len(), chain_y.len()));
    }

    // 8. Chain sides by φ VALUE (aligned to the arcs' φ window).
    let arc_lo = phis_a[0].min(phis_a[phis_a.len() - 1]).min(phis_b[0].min(phis_b[phis_b.len() - 1]));
    let arc_hi = phis_a[0].max(phis_a[phis_a.len() - 1]).max(phis_b[0].max(phis_b[phis_b.len() - 1]));
    let mid = 0.5 * (arc_lo + arc_hi);
    let align = |mut phi: f64, target: f64| -> f64 {
        while phi - target > PI {
            phi -= 2.0 * PI;
        }
        while target - phi > PI {
            phi += 2.0 * PI;
        }
        phi
    };
    let mid_phi_x = align(phi_of(&boundary_points[chain_x[chain_x.len() / 2]]), mid);
    let mid_phi_y = align(phi_of(&boundary_points[chain_y[chain_y.len() / 2]]), mid);
    let (chain_lo, chain_hi) = if mid_phi_x < mid_phi_y {
        (chain_x, chain_y)
    } else {
        (chain_y, chain_x)
    };
    let phi_lo_raw = align(phi_of(&boundary_points[chain_lo[0]]), mid);
    let phi_hi_raw = align(phi_of(&boundary_points[chain_hi[0]]), mid);
    for &ci in chain_lo.iter() {
        let p = &boundary_points[ci];
        let d = (phi_of(p) - phi_lo_raw).abs();
        let d = d.min((d - 2.0 * PI).abs());
        if d > 1e-6 {
            reject!("A22", "chain_lo φ not constant");
        }
    }
    for &ci in chain_hi.iter() {
        let p = &boundary_points[ci];
        let d = (phi_of(p) - phi_hi_raw).abs();
        let d = d.min((d - 2.0 * PI).abs());
        if d > 1e-6 {
            reject!("A23", "chain_hi φ not constant");
        }
    }
    if phi_hi_raw <= phi_lo_raw {
        reject!("A24", format!("φ sides inverted ({:.6} >= {:.6})", phi_hi_raw, phi_lo_raw));
    }
    let phi_lo = phi_lo_raw;
    let phi_hi = phi_hi_raw;
    let phi_span = phi_hi - phi_lo;
    if phi_span >= 2.0 * PI - 1e-9 {
        reject!("A25", "φ-span is a full circle");
    }
    // The chains EXTEND the arcs' φ range (the corners are chain ends and
    // the arc interiors nest strictly inside).
    if !(phi_lo <= arc_lo + 1e-6 && arc_hi <= phi_hi + 1e-6) {
        reject!("A26", format!("arcs escape the chain window [{:.6},{:.6}] vs [{:.6},{:.6}]", phi_lo, phi_hi, arc_lo, arc_hi));
    }

    // 9. θ monotonicity + level matching: orient both chains outer→inner.
    let th_chain = |chain: &[usize]| -> Vec<f64> {
        chain.iter().map(|&ci| theta_of(&boundary_points[ci])).collect()
    };
    let orient_outer_first = |chain: Vec<usize>, ths: Vec<f64>| -> (Vec<usize>, Vec<f64>) {
        if ths[0] < ths[ths.len() - 1] {
            let mut c = chain;
            let mut t = ths;
            c.reverse();
            t.reverse();
            (c, t)
        } else {
            (chain, ths)
        }
    };
    let th_lo_pre = th_chain(&chain_lo);
    let th_hi_pre = th_chain(&chain_hi);
    let (chain_lo, th_lo) = orient_outer_first(chain_lo, th_lo_pre);
    let (chain_hi, th_hi) = orient_outer_first(chain_hi, th_hi_pre);
    for ths in [&th_lo, &th_hi] {
        for w in 1..ths.len() {
            if ths[w] >= ths[w - 1] {
                reject!("A27", "chain θ not strictly monotonic");
            }
        }
    }
    for (ta, tb) in th_lo.iter().zip(th_hi.iter()) {
        if (ta - tb).abs() > 1e-7 {
            reject!("A28", format!("chain θ levels mismatch ({:.9} vs {:.9})", ta, tb));
        }
    }
    // chain θ endpoints == the arc planes
    if (th_lo[0] - theta_out).abs() > 1e-7 || (th_lo[th_lo.len() - 1] - theta_in).abs() > 1e-7 {
        reject!("A29", "chain endpoints do not sit on the cut planes");
    }
    let theta_levels: Vec<f64> = th_lo[1..th_lo.len() - 1].to_vec();
    if theta_levels.is_empty() {
        reject!("A30", "no interior θ levels");
    }

    // 10. Arc polylines: [chain-lo corner] + run sorted by unwrapped φ
    //     (pairs stay together) + [chain-hi corner]. The runs EXCLUDE
    //     their corner vertices (the corners are classified on-G — they
    //     belong to the meridian chains), so the corner-identity contract
    //     is ADJACENCY: each run's loop neighbours must be exactly the
    //     chain end corners at the matching θ level.
    let corners_in: [usize; 2] = [chain_lo[chain_lo.len() - 1], chain_hi[chain_hi.len() - 1]];
    let corners_out: [usize; 2] = [chain_lo[0], chain_hi[0]];
    let run_corners_ok = |ids: &[usize], corners: &[usize; 2]| -> bool {
        let before = (ids[0] + n - 1) % n;
        let after = (ids[ids.len() - 1] + 1) % n;
        corners.contains(&before) && corners.contains(&after)
    };
    if !run_corners_ok(&arc_in_ids, &corners_in) {
        if dbg {
            eprintln!(
                "ANNDBG A32 inner run [{}..{}] neighbours ({},{}) ∉ corners {:?}",
                arc_in_ids[0],
                arc_in_ids[arc_in_ids.len() - 1],
                (arc_in_ids[0] + n - 1) % n,
                (arc_in_ids[arc_in_ids.len() - 1] + 1) % n,
                corners_in
            );
        }
        reject!("A32", "inner arc run is not corner-adjacent to the meridian chains");
    }
    if !run_corners_ok(&arc_out_ids, &corners_out) {
        reject!("A33", "outer arc run is not corner-adjacent to the meridian chains");
    }
    let sort_arc = |ids: &[usize], phis_run: &[f64]| -> Vec<usize> {
        let mut pairs: Vec<(f64, usize)> = ids
            .iter()
            .zip(phis_run.iter())
            .map(|(&ai, &ph)| (ph, ai))
            .collect();
        pairs.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
        pairs.into_iter().map(|(_, ai)| ai).collect()
    };
    let mut arc_in: Vec<usize> = Vec::with_capacity(arc_in_ids.len() + 2);
    arc_in.push(chain_lo[chain_lo.len() - 1]);
    arc_in.extend(sort_arc(&arc_in_ids, if th_a < th_b { &phis_a } else { &phis_b }));
    arc_in.push(chain_hi[chain_hi.len() - 1]);
    let mut arc_out: Vec<usize> = Vec::with_capacity(arc_out_ids.len() + 2);
    arc_out.push(chain_lo[0]);
    arc_out.extend(sort_arc(&arc_out_ids, if th_a < th_b { &phis_b } else { &phis_a }));
    arc_out.push(chain_hi[0]);
    if arc_in.len() < 3 || arc_out.len() < 3 {
        reject!("A34", "arc polyline degenerate");
    }

    Some(SpherePolarAnnulus {
        axis,
        e1,
        e2,
        phi_lo,
        phi_span,
        theta_in,
        theta_out,
        arc_in,
        arc_out,
        chain_lo,
        chain_hi,
        theta_levels,
    })
}

/// s152: emit the polar annulus sector as φ-zipper ring strips.
///
/// All RIM geometry is bit-exact from the edge cache: both cut-arc
/// polylines (the two outermost rings) and both chain polylines (the
/// bit-exact side ends of every interior ring). Interior ring points
/// sit at uniform unwrapped φ with the s150 2×median-rim-step
/// convention. Ring order: outer cut arc (θ_out, the apex-side analog)
/// → interior levels (θ descending) → inner cut arc (θ_in). The
/// φ-zipper and the winding mirror the s151 sector fan verbatim
/// (CCW seen from outside, forward-flip).
fn triangulate_sphere_polar_annulus(
    sphere: &SphereSurface,
    boundary_points: &[Point3d],
    ann: &SpherePolarAnnulus,
    _params: &TriangulationParams,
    forward: bool,
) -> TriangleMesh {
    let mut mesh = TriangleMesh::new();
    let o = &sphere.center;
    let r = sphere.radius;
    let n = boundary_points.len();
    if n < 12 || ann.arc_in.len() < 2 || ann.arc_out.len() < 2 {
        return mesh;
    }

    // Target azimuthal step: 2× median rim chord (s150 convention).
    let mut chords: Vec<f64> = Vec::with_capacity(n);
    for i in 0..n {
        let a = &boundary_points[i];
        let b = &boundary_points[(i + 1) % n];
        let d = ((b.x - a.x) * (b.x - a.x) + (b.y - a.y) * (b.y - a.y) + (b.z - a.z) * (b.z - a.z)).sqrt();
        if d > 1e-12 {
            chords.push(d);
        }
    }
    if chords.is_empty() {
        return mesh;
    }
    chords.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let step_phi = (2.0 * chords[chords.len() / 2]).max(1e-6);

    let point_at = |phi: f64, theta: f64| -> Point3d {
        let s = theta.sin();
        let c = theta.cos();
        let ex = s * (phi.cos() * ann.e1[0] + phi.sin() * ann.e2[0]) + c * ann.axis[0];
        let ey = s * (phi.cos() * ann.e1[1] + phi.sin() * ann.e2[1]) + c * ann.axis[1];
        let ez = s * (phi.cos() * ann.e1[2] + phi.sin() * ann.e2[2]) + c * ann.axis[2];
        Point3d::new(o.x + r * ex, o.y + r * ey, o.z + r * ez)
    };
    let phi_lo = ann.phi_lo;
    let phi_hi = ann.phi_lo + ann.phi_span;
    let phi_unwrap_to = |mut phi: f64, lo: f64| -> f64 {
        while phi - lo > PI {
            phi -= 2.0 * PI;
        }
        while lo - phi > PI {
            phi += 2.0 * PI;
        }
        phi
    };

    struct RingPt {
        phi: f64,
    }
    fn add_radial_vertex(mesh: &mut TriangleMesh, p: &Point3d, o: &Point3d, forward: bool) -> u32 {
        let idx = mesh.add_vertex(*p);
        let dx = p.x - o.x;
        let dy = p.y - o.y;
        let dz = p.z - o.z;
        let l = (dx * dx + dy * dy + dz * dz).sqrt().max(1e-15);
        let nrm = orient_normal(
            draper_geometry::Direction3d::new(dx / l, dy / l, dz / l).unwrap_or(draper_geometry::Direction3d::Z),
            forward,
        );
        mesh.add_vertex_normal(idx, [nrm.x, nrm.y, nrm.z]);
        idx
    }

    let mut rings: Vec<Vec<RingPt>> = Vec::with_capacity(ann.theta_levels.len() + 2);
    let mut vertex_of: Vec<Vec<u32>> = Vec::with_capacity(ann.theta_levels.len() + 2);

    let push_arc_ring = |mesh: &mut TriangleMesh,
                         rings: &mut Vec<Vec<RingPt>>,
                         vertex_of: &mut Vec<Vec<u32>>,
                         arc: &[usize]| {
        let mut ring: Vec<RingPt> = Vec::with_capacity(arc.len());
        let mut verts: Vec<u32> = Vec::with_capacity(arc.len());
        for &ai in arc {
            let p = &boundary_points[ai];
            let idx = add_radial_vertex(mesh, p, o, forward);
            let dx = p.x - o.x;
            let dy = p.y - o.y;
            let dz = p.z - o.z;
            let a = dx * ann.e1[0] + dy * ann.e1[1] + dz * ann.e1[2];
            let b = dx * ann.e2[0] + dy * ann.e2[1] + dz * ann.e2[2];
            let phi = phi_unwrap_to(b.atan2(a), phi_lo);
            verts.push(idx);
            ring.push(RingPt { phi });
        }
        rings.push(ring);
        vertex_of.push(verts);
    };

    // Ring 0: the OUTER cut arc (θ_out — the apex-side analog).
    push_arc_ring(&mut mesh, &mut rings, &mut vertex_of, &ann.arc_out);

    // Interior rings: chain_lo[j] (low-φ) … uniform-φ Steiner … chain_hi[j]
    // (high-φ), θ descending from θ_out toward θ_in. Chains are oriented
    // outer→inner: level t (0-based) uses chain index t+1.
    let m_levels = ann.theta_levels.len();
    for t in 0..m_levels {
        let theta = ann.theta_levels[t];
        let cl_j = ann.chain_lo[t + 1];
        let ch_j = ann.chain_hi[t + 1];
        let arc = r * theta.sin() * ann.phi_span;
        let n_seg = ((arc / step_phi).round() as i64).max(1) as usize;
        let mut ring: Vec<RingPt> = Vec::with_capacity(n_seg + 1);
        let mut verts: Vec<u32> = Vec::with_capacity(n_seg + 1);
        let pl = &boundary_points[cl_j];
        let il = add_radial_vertex(&mut mesh, pl, o, forward);
        verts.push(il);
        ring.push(RingPt { phi: phi_lo });
        for s in 1..n_seg {
            let phi = phi_lo + ann.phi_span * s as f64 / n_seg as f64;
            let p = point_at(phi, theta);
            let is = add_radial_vertex(&mut mesh, &p, o, forward);
            verts.push(is);
            ring.push(RingPt { phi });
        }
        let ph = &boundary_points[ch_j];
        let ih = add_radial_vertex(&mut mesh, ph, o, forward);
        verts.push(ih);
        ring.push(RingPt { phi: phi_hi });
        rings.push(ring);
        vertex_of.push(verts);
    }

    // Last ring: the INNER cut arc (θ_in).
    push_arc_ring(&mut mesh, &mut rings, &mut vertex_of, &ann.arc_in);

    // φ-zipper strips between consecutive rings — s151 verbatim
    // (A = ring nearer θ_out = the apex-side analog).
    fn emit_tri(mesh: &mut TriangleMesh, a: u32, b: u32, c: u32, forward: bool) {
        if forward {
            mesh.add_triangle(a, b, c);
        } else {
            mesh.add_triangle(a, c, b);
        }
    }
    for w in 0..rings.len() - 1 {
        let ring_a = &rings[w];
        let ring_b = &rings[w + 1];
        let vert_a = &vertex_of[w];
        let vert_b = &vertex_of[w + 1];
        let (na, nb) = (ring_a.len(), ring_b.len());
        let (mut ia, mut ib) = (0usize, 0usize);
        while ia + 1 < na || ib + 1 < nb {
            let advance_a = if ia + 1 >= na {
                false
            } else if ib + 1 >= nb {
                true
            } else {
                ring_a[ia + 1].phi <= ring_b[ib + 1].phi
            };
            let (va, vb) = (vert_a[ia], vert_b[ib]);
            if advance_a {
                let van = vert_a[ia + 1];
                let vbn = vert_b[ib.min(nb - 1)];
                emit_tri(&mut mesh, va, van, vbn, forward);
                ia += 1;
            } else {
                let vbn = vert_b[ib + 1];
                emit_tri(&mut mesh, va, vbn, vb, forward);
                ib += 1;
            }
        }
    }

    mesh
}

/// Sphere band triangulation: full U range, V range is a band not at the poles.
/// Used for sphere bands / strips between two latitudes.
/// Produces a watertight mesh: n_u vertices per ring × (n_v + 1) rings.
fn triangulate_sphere_band_from_boundary(
    sphere: &SphereSurface,
    boundary_points: &[Point3d],
    params: &TriangulationParams,
    forward: bool,
) -> TriangleMesh {
    let mut mesh = TriangleMesh::new();

    // Compute V range from boundary points
    let v_min = boundary_points.iter()
        .map(|p| sphere.project_point(p).1)
        .fold(f64::MAX, f64::min)
        .max(0.0);
    // s150: the legacy code folded with f64::min here, so v_max always
    // collapsed to f64::MIN (−1.8e308) — the band grid then sampled rows at
    // astronomically large v values whose sin/cos produce garbage points,
    // and the merge had to degenerate 416 of 512 triangles per sphere face
    // (GEAR_LEVER #3556 class). Correct fold is MAX. The kill-switch
    // DRAPPER_SPHERE_RIM_BAND=0 keeps the legacy fold bit-for-bit.
    let legacy_fold = std::env::var("DRAPPER_SPHERE_RIM_BAND")
        .map(|v| v == "0")
        .unwrap_or(false);
    let v_max = if legacy_fold {
        // bit-for-bit legacy behavior (f64::MIN accumulator with min)
        boundary_points.iter()
            .map(|p| sphere.project_point(p).1)
            .fold(f64::MIN, f64::min)
            .min(PI)
    } else {
        boundary_points.iter()
            .map(|p| sphere.project_point(p).1)
            .fold(f64::MIN, f64::max)
            .min(PI)
    };

    let n_u = params.angular_samples.max(8);
    let n_v = (params.angular_samples / 4).max(4);

    // Generate grid: (n_v + 1) rows × n_u vertices
    for j in 0..=n_v {
        let v = v_min + (v_max - v_min) * j as f64 / n_v as f64;
        for i in 0..n_u {
            let u = 2.0 * PI * i as f64 / n_u as f64;
            let p = sphere.point_at(u, v);
            let n = sphere.normal_at(u, v);
            let idx = mesh.add_vertex(p);
            mesh.add_vertex_normal(idx, [n.x, n.y, n.z]);
        }
    }

    // Generate triangles between rows
    for j in 0..n_v {
        let row_base = (j * n_u) as u32;
        let next_row_base = ((j + 1) * n_u) as u32;
        for i in 0..n_u {
            let i_next = (i + 1) % n_u;  // Wrap around for full U
            let v0 = row_base + i as u32;
            let v1 = row_base + i_next as u32;
            let v2 = next_row_base + i_next as u32;
            let v3 = next_row_base + i as u32;
            if forward {
                mesh.add_triangle(v0, v1, v2);
                mesh.add_triangle(v0, v2, v3);
            } else {
                mesh.add_triangle(v0, v2, v1);
                mesh.add_triangle(v0, v3, v2);
            }
        }
    }

    mesh
}

// ============================================================
// UV-space boundary trimming for curved surfaces
// ============================================================

/// Check if a set of 3D points are approximately coplanar within a given tolerance.
/// Uses the best-fit plane and checks the maximum deviation from it.
fn is_nearly_coplanar(points: &[Point3d], tolerance: f64) -> bool {
    if points.len() < 4 {
        return true; // 3 or fewer points are always coplanar
    }

    // Compute centroid
    let n = points.len() as f64;
    let cx = points.iter().map(|p| p.x).sum::<f64>() / n;
    let cy = points.iter().map(|p| p.y).sum::<f64>() / n;
    let cz = points.iter().map(|p| p.z).sum::<f64>() / n;

    // Compute covariance matrix (3x3, symmetric)
    let mut xx = 0.0_f64; let mut xy = 0.0_f64; let mut xz = 0.0_f64;
    let mut yy = 0.0_f64; let mut yz = 0.0_f64; let mut zz = 0.0_f64;
    for p in points {
        let dx = p.x - cx;
        let dy = p.y - cy;
        let dz = p.z - cz;
        xx += dx * dx; xy += dx * dy; xz += dx * dz;
        yy += dy * dy; yz += dy * dz; zz += dz * dz;
    }

    // Find the normal of the best-fit plane by finding the eigenvector
    // of the covariance matrix corresponding to the smallest eigenvalue.
    // Use the cross product of the two rows of the covariance matrix
    // as an approximation. The normal direction is the direction of
    // minimum variance.
    let candidates = [
        [xy * yz - xz * yy, xz * yz - xy * xz, xx * yy - xy * xy], // row0 × row1
        [xy * xz - xz * yz, yy * xz - yz * xz, xy * xz - xx * yz], // row1 × row2  
        [xx * yz - xz * xy, xy * yz - yz * xz, xz * yz - xz * zz], // row0 × row2
    ];

    // Find the candidate with the largest magnitude (= best normal estimate)
    let mut best_normal = [0.0_f64, 0.0, 1.0];
    let mut max_mag = 0.0_f64;
    for c in &candidates {
        let mag = (c[0] * c[0] + c[1] * c[1] + c[2] * c[2]).sqrt();
        if mag > max_mag {
            max_mag = mag;
            best_normal = [c[0] / mag, c[1] / mag, c[2] / mag];
        }
    }

    if max_mag < 1e-20 {
        // All points are coincident — trivially coplanar
        return true;
    }

    // Check max distance from the plane through centroid with the best normal
    let mut max_dist = 0.0_f64;
    for p in points {
        let dist = ((p.x - cx) * best_normal[0] + (p.y - cy) * best_normal[1] + (p.z - cz) * best_normal[2]).abs();
        if dist > max_dist {
            max_dist = dist;
        }
    }

    max_dist < tolerance
}

/// Test if a 2D point is inside a closed polygon using ray casting.
fn point_in_polygon_2d(point: &Point2d, polygon: &[Point2d]) -> bool {
    let n = polygon.len();
    if n < 3 { return false; }
    let mut inside = false;
    let px = point.u;
    let py = point.v;
    let mut j = n - 1;
    for i in 0..n {
        let xi = polygon[i].u;
        let yi = polygon[i].v;
        let xj = polygon[j].u;
        let yj = polygon[j].v;
        if ((yi > py) != (yj > py)) && (px < (xj - xi) * (py - yi) / (yj - yi) + xi) {
            inside = !inside;
        }
        j = i;
    }
    inside
}

/// Normalize UV polygon for periodic surfaces.
/// Handles wrap-around when boundary points cross the ±π seam.
pub(crate) fn normalize_uv_polygon(boundary_uv: &mut [Point2d], u_period: Option<f64>, v_period: Option<f64>) {
    // session-88: CONTIGUITY GUARD.
    //
    // The cluster-gap shift below was written for polygons whose points
    // sit on MIXED branches of the periodic axis (a real wrap tear:
    // consecutive loop points jump by ~±period). But its trigger —
    // `range > period/2` — also fires on polygons that are ALREADY
    // contiguous in one unwrapped window but simply SPAN more than half
    // a period (e.g. a 240° torus fillet band whose cached rim UVs live
    // in [1.83π, 3.16π]). For those, the gap-shift picks the largest
    // SAMPLING gap (as small as the rim step, ~0.076) and shifts half
    // the polygon by −2π, TEARING a perfectly valid polygon in two.
    // The torn form then spans ~2π and hits the proactive seam-split,
    // whose "low" walk degenerates to a zero-area v-const strip — the
    // re-projection fallback emits flipped-winding triangles (measured:
    // TRANS_HOUSING f89, 55% of 4277 tris inverted, 2137 fold pairs
    // >170°, the dominant transmission debt class).
    //
    // Fix: if every consecutive loop step (INCLUDING the closing edge)
    // is within half a period, the polygon is contiguous — leave the
    // axis untouched. Real wrap tears (full rings closing across the
    // seam, mixed-branch edges) still take the gap-shift path below,
    // so full-wrap bands keep reaching the proactive seam-split exactly
    // as before.
    fn axis_is_contiguous(uv: &[Point2d], axis: fn(&Point2d) -> f64, period: f64) -> bool {
        let n = uv.len();
        if n < 2 {
            return true;
        }
        let half = period * 0.5;
        for i in 0..n {
            let a = axis(&uv[i]);
            let b = axis(&uv[(i + 1) % n]);
            if (b - a).abs() > half {
                return false;
            }
        }
        true
    }

    // Handle u-periodicity
    if let Some(period) = u_period {
        // session-88 kill-switch: DRAPPER_NORM_CONTIG_GUARD=0 restores the
        // pre-s88 behavior (gap-shift fires on any range > period/2, even
        // for contiguous unwrapped windows — the tear that produced the
        // transmission torus windmill).
        let guard_on = std::env::var("DRAPPER_NORM_CONTIG_GUARD")
            .map(|v| v != "0")
            .unwrap_or(true);
        if !guard_on || !axis_is_contiguous(boundary_uv, |p| p.u, period) {
            // Find the largest gap and normalize
            let mut us: Vec<f64> = boundary_uv.iter().map(|p| p.u).collect();
            us.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));

            // Check for wrap-around: if the range is close to the period,
            // shift values that are far from the cluster
            let u_range = us.last().copied().unwrap_or(0.0) - us.first().copied().unwrap_or(0.0);
            if u_range > period * 0.5 {
                // Find the largest gap — points on the other side of the gap
                // should be shifted by ±period
                let mut max_gap = 0.0f64;
                let mut gap_idx = 0;
                for i in 0..us.len() - 1 {
                    let gap = us[i + 1] - us[i];
                    if gap > max_gap {
                        max_gap = gap;
                        gap_idx = i;
                    }
                }
                // Points after the gap should be shifted down by period
                // (they wrapped from +period to -period)
                let threshold = us[gap_idx];
                for p in boundary_uv.iter_mut() {
                    if p.u > threshold + max_gap * 0.5 {
                        p.u -= period;
                    }
                }
            }
        }
    }

    // Handle v-periodicity
    if let Some(period) = v_period {
        let guard_on = std::env::var("DRAPPER_NORM_CONTIG_GUARD")
            .map(|v| v != "0")
            .unwrap_or(true);
        if !guard_on || !axis_is_contiguous(boundary_uv, |p| p.v, period) {
            let mut vs: Vec<f64> = boundary_uv.iter().map(|p| p.v).collect();
            vs.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));

            let v_range = vs.last().copied().unwrap_or(0.0) - vs.first().copied().unwrap_or(0.0);
            if v_range > period * 0.5 {
                let mut max_gap = 0.0f64;
                let mut gap_idx = 0;
                for i in 0..vs.len() - 1 {
                    let gap = vs[i + 1] - vs[i];
                    if gap > max_gap {
                        max_gap = gap;
                        gap_idx = i;
                    }
                }
                let threshold = vs[gap_idx];
                for p in boundary_uv.iter_mut() {
                    if p.v > threshold + max_gap * 0.5 {
                        p.v -= period;
                    }
                }
            }
        }
    }
}

/// s127 (hole-window reseat): after `normalize_uv_polygon` runs on the
/// OUTER ring and — independently — on each hole ring, a seam gap-shift
/// applied to the outer can move the outer's axis window by ±period
/// while the hole (contiguous, never individually shifted) stays on its
/// raw branch. The hole then lies OUTSIDE the outer polygon's axis
/// window entirely (measured, Vulcan BREP#10212 f19: outer shifted to
/// u∈[−0.90, 0.00], hole rings left at u∈[5.43, 5.49] ≡ [−0.85, −0.79]),
/// and every downstream consumer (earcutr hole punching, the per-face
/// CDT's constrained rims) misplaces or drops the hole — the "legacy
/// spike-chain" garbage emissions.
///
/// Fix: shift the hole ring by k·period (integer k) so its axis MIDPOINT
/// lands inside the outer ring's [min, max] axis window. Only fires when
/// the midpoint is currently OUTSIDE that window (never-worsen: in-window
/// holes — the common case — are untouched, k = 0). Pure arithmetic on
/// periodic coordinates: surface.point_at(u ± k·period, v) is the same
/// 3D point, so index↔3D correspondence is unchanged.
///
/// Kill-switch: DRAPPER_HOLE_WINDOW_RESEAT=0 (checked by the caller).
pub(crate) fn reseat_hole_ring_window(
    hole: &mut [Point2d],
    outer: &[Point2d],
    period: f64,
    u_axis: bool,
) {
    if hole.is_empty() || outer.len() < 3 || period <= 0.0 {
        return;
    }
    let get = |p: &Point2d| -> f64 {
        if u_axis {
            p.u
        } else {
            p.v
        }
    };
    let mut omin = f64::INFINITY;
    let mut omax = f64::NEG_INFINITY;
    for p in outer {
        let x = get(p);
        omin = omin.min(x);
        omax = omax.max(x);
    }
    if !(omax > omin) {
        return;
    }
    let hmid = hole.iter().map(|p| get(p)).sum::<f64>() / hole.len() as f64;
    // Only genuinely-out-of-window holes move (never-worsen).
    if hmid >= omin && hmid <= omax {
        return;
    }
    // Nearest integer k bringing the midpoint into the window.
    let wmid = 0.5 * (omin + omax);
    let k = ((wmid - hmid) / period).round();
    if k == 0.0 {
        return;
    }
    let shift = k * period;
    for p in hole.iter_mut() {
        if u_axis {
            p.u += shift;
        } else {
            p.v += shift;
        }
    }
}

/// Get the period of the surface's u parameter, if periodic.
pub(crate) fn surface_u_period(surface: &Surface) -> Option<f64> {
    match surface {
        Surface::Cylinder(_) | Surface::Cone(_) | Surface::Sphere(_) | Surface::Torus(_) | Surface::Revolution(_) => {
            Some(2.0 * PI)
        }
        _ => None,
    }
}

/// Get the period of the surface's v parameter, if periodic.
pub(crate) fn surface_v_period(surface: &Surface) -> Option<f64> {
    match surface {
        Surface::Torus(_) => Some(2.0 * PI),
        _ => None,
    }
}

/// Project boundary 3D points to UV space using chain-based continuity.
///
/// For periodic surfaces, `surface.project_point()` may return u=0 for points
/// at u=2π (or vice versa), which collapses the UV polygon and produces
/// degenerate triangulation. This function prevents that by adjusting each
/// UV coordinate to be as close as possible to the previous one, adding or
/// subtracting periods as needed.
///
/// # Algorithm
/// 1. Project the first point normally via `surface.project_point()`
/// 2. For each subsequent point, project normally, then:
///    - If the surface is u-periodic and the u jump > period/2,
///      shift the new u by ±period to minimize the jump
///    - Same for v-periodic surfaces
/// 3. This maintains continuity along the boundary curve, even across seams
fn project_boundary_to_uv_chain(
    surface: &Surface,
    points: &[Point3d],
    u_period: Option<f64>,
    v_period: Option<f64>,
) -> Vec<Point2d> {
    if points.is_empty() {
        return Vec::new();
    }

    let mut uvs = Vec::with_capacity(points.len());

    // First point: project normally
    let (u0, v0) = surface.project_point(&points[0]);
    uvs.push(Point2d::new(u0, v0));

    // Chain projection for subsequent points
    for i in 1..points.len() {
        let (mut u, v) = surface.project_point(&points[i]);

        // Adjust u for periodicity to maintain continuity with previous point
        if let Some(period) = u_period {
            let prev_u = uvs[i - 1].u;
            u = adjust_periodic_value(u, prev_u, period);
        }

        // Adjust v for periodicity (torus has v-period)
        let mut adjusted_v = v;
        if let Some(period) = v_period {
            let prev_v = uvs[i - 1].v;
            adjusted_v = adjust_periodic_value(v, prev_v, period);
        }

        uvs.push(Point2d::new(u, adjusted_v));
    }

    uvs
}

/// Adjust a periodic parameter value to be as close as possible to a reference,
/// by adding or subtracting the period.
///
/// For example, if `value = 0.1`, `reference = 6.2`, and `period = 2π ≈ 6.283`,
/// the adjusted value would be `0.1 + 6.283 ≈ 6.383` (closer to 6.2 than 0.1).
#[inline]
fn adjust_periodic_value(value: f64, reference: f64, period: f64) -> f64 {
    let diff = value - reference;
    if diff > period * 0.5 {
        value - period
    } else if diff < -period * 0.5 {
        value + period
    } else {
        value
    }
}

/// Detect whether a boundary wraps the full u-period of a periodic surface.
///
/// A full-period boundary means the boundary points span the entire angular range
/// (0 to 2π) on a revolution-type surface (cylinder, cone, sphere, torus).
/// When this happens, the UV polygon degenerates because u=0 and u=2π map to
/// the same geometric seam, and earcutr cannot produce a valid triangulation.
///
/// # Algorithm
/// Projects all boundary points to UV space and checks if the u-range (after
/// chain normalization) spans ≥ 90% of the period. This threshold catches both
/// exact full-wrap boundaries and near-full-wrap ones that still cause problems.
fn is_full_period_boundary(
    surface: &Surface,
    boundary_points: &[Point3d],
    u_period: Option<f64>,
) -> bool {
    let period = match u_period {
        Some(p) => p,
        None => return false, // Non-periodic surface — never full-wrap
    };

    if boundary_points.len() < 4 {
        return false;
    }

    // Project all points to UV and find the u-range using chain normalization
    let mut u_min = f64::MAX;
    let mut u_max = f64::MIN;
    let mut prev_u = 0.0f64;
    let mut first = true;

    for p in boundary_points {
        let (mut u, _v) = surface.project_point(p);
        if !first {
            u = adjust_periodic_value(u, prev_u, period);
        }
        first = false;
        prev_u = u;
        u_min = u_min.min(u);
        u_max = u_max.max(u);
    }

    let u_range = u_max - u_min;

    // If the u-range covers ≥90% of the period, this is a full-wrap boundary
    u_range >= period * 0.9
}

/// Triangulate a "cap" face on a curved surface — a disc-like face where the boundary
/// projects to a degenerate UV range (e.g., a circular disc on the end of a cylinder,
/// cone, or torus). The boundary points form a closed loop on the surface, and we
/// triangulate using a fan from the centroid of the boundary points, with each triangle's
/// third vertex evaluated on the surface.
fn triangulate_cap_face(
    surface: &Surface,
    boundary_points_3d: &[Point3d],
    forward: bool,
) -> TriangleMesh {
    let mut mesh = TriangleMesh::new();

    if boundary_points_3d.len() < 3 {
        return mesh;
    }

    // Compute centroid of boundary points
    let n_pts = boundary_points_3d.len() as f64;
    let centroid = Point3d::new(
        boundary_points_3d.iter().map(|p| p.x).sum::<f64>() / n_pts,
        boundary_points_3d.iter().map(|p| p.y).sum::<f64>() / n_pts,
        boundary_points_3d.iter().map(|p| p.z).sum::<f64>() / n_pts,
    );

    // Project centroid onto the surface to get a more accurate center
    let (cu, cv) = surface.project_point(&centroid);
    let center_3d = surface.point_at(cu, cv);
    let center_normal = surface.normal_at(cu, cv);

    // Add centroid as first vertex
    let center_idx = mesh.add_vertex(center_3d);
    mesh.add_vertex_normal(center_idx, [center_normal.x, center_normal.y, center_normal.z]);

    // Add boundary vertices
    for p in boundary_points_3d {
        let (u, v) = surface.project_point(p);
        let n = surface.normal_at(u, v);
        let idx = mesh.add_vertex(*p);
        mesh.add_vertex_normal(idx, [n.x, n.y, n.z]);
    }

    // Fan triangulation: center → boundary[i] → boundary[(i+1) % n]
    let n = boundary_points_3d.len() as u32;
    for i in 0..n {
        let i_next = (i + 1) % n;
        let v1 = center_idx + 1 + i;
        let v2 = center_idx + 1 + i_next;
        if forward {
            mesh.add_triangle(center_idx, v1, v2);
        } else {
            mesh.add_triangle(center_idx, v2, v1);
        }
    }

    mesh
}

/// Triangulate a curved surface with boundary trimming in UV space.
///
/// For NURBS surfaces, delegates to `parametric_domain::triangulate_surface_consistent()`
/// which provides Newton-Raphson re-projection, UV normalization, area validation,
/// and knot-span subdivision for high-quality results.
///
/// For other curved surfaces, uses the grid-based algorithm:
/// 1. Project boundary points to UV space → UV polygon
/// 2. Normalize UV polygon for periodic surfaces
/// 3. Compute UV bounding box from the polygon
/// 4. Create a UV grid inside the bounding box
/// 5. For each grid cell, test if the center is inside the UV polygon
/// 6. Generate triangles only for inside cells
/// 7. Add boundary vertices and create boundary strip triangles
fn triangulate_surface_uv_trimmed(
    surface: &Surface,
    boundary_points_3d: &[Point3d],
    hole_polylines_3d: &[Vec<Point3d>],
    forward: bool,
    params: &TriangulationParams,
) -> TriangleMesh {
    // For NURBS surfaces, use the consistent triangulation path which provides:
    // - Newton-Raphson re-projection for accurate UV coordinates
    // - UV normalization for periodic surfaces
    // - UV polygon quality validation (area ratio check)
    // - Knot-span subdivision for interior Steiner points
    // - earcutr-based triangulation with native hole support
    // This produces much better results than the grid-based approach below.
    if matches!(surface, Surface::Nurbs(_)) {
        if boundary_points_3d.len() < 3 {
            return TriangleMesh::new();
        }

        // Project boundary to UV space using Newton-Raphson chaining
        // (much faster than calling project_point() on every point)
        let boundary_uvs = project_points_nurbs_fast(surface, boundary_points_3d);

        // Check if UV projection is valid
        if boundary_uvs.iter().any(|uv| !uv.u.is_finite() || !uv.v.is_finite()) {
            log::warn!("NURBS UV trimmed fallback: UV projection NaN/Inf");
            return TriangleMesh::new();
        }

        // Project hole polylines to UV
        let holes_uvs: Vec<Vec<Point2d>> = hole_polylines_3d.iter().map(|hole| {
            project_points_nurbs_fast(surface, hole)
        }).collect();

        // Check hole UV validity
        if holes_uvs.iter().any(|h| h.iter().any(|uv| !uv.u.is_finite() || !uv.v.is_finite())) {
            log::warn!("NURBS UV trimmed fallback: hole UV NaN/Inf");
            return TriangleMesh::new();
        }

        let result = crate::parametric_domain::triangulate_surface_consistent(
            surface,
            boundary_points_3d,
            &boundary_uvs,
            hole_polylines_3d,
            &holes_uvs,
            forward,
            params,
        );

        return result;
    }

    let mut mesh = TriangleMesh::new();

    // 1. Project boundary to UV space
    let mut boundary_uv: Vec<Point2d> = boundary_points_3d.iter()
        .map(|p| {
            let (u, v) = surface.project_point(p);
            Point2d::new(u, v)
        })
        .collect();

    if boundary_uv.len() < 3 {
        return mesh;
    }

    // Also project hole polylines to UV
    let mut hole_uv_polylines: Vec<Vec<Point2d>> = hole_polylines_3d.iter().map(|hole| {
        hole.iter().map(|p| {
            let (u, v) = surface.project_point(p);
            Point2d::new(u, v)
        }).collect()
    }).collect();

    // 2. Normalize UV polygon for periodic surfaces.
    // P3: Use PolyBoundary to bundle the polygon + periods together.
    // This is the same normalize_uv_polygon call as before, just packaged
    // so future callers don't have to thread u_period/v_period manually.
    let u_period = surface_u_period(surface);
    let v_period = surface_v_period(surface);
    let mut outer_pb = crate::poly_boundary::PolyBoundary::with_periods(boundary_uv, u_period, v_period);
    outer_pb.normalize();
    boundary_uv = outer_pb.into_polygon();
    // Also normalize hole polygons
    for hole_uv in hole_uv_polylines.iter_mut() {
        let mut hole_pb = crate::poly_boundary::PolyBoundary::with_periods(std::mem::take(hole_uv), u_period, v_period);
        hole_pb.normalize();
        *hole_uv = hole_pb.into_polygon();
    }

    // 3. Compute UV bounding box from BOTH outer and inner boundary points
    let mut u_min = f64::MAX; let mut u_max = f64::MIN;
    let mut v_min = f64::MAX; let mut v_max = f64::MIN;
    for p in &boundary_uv {
        u_min = u_min.min(p.u); u_max = u_max.max(p.u);
        v_min = v_min.min(p.v); v_max = v_max.max(p.v);
    }
    for hole_uv in &hole_uv_polylines {
        for p in hole_uv {
            u_min = u_min.min(p.u); u_max = u_max.max(p.u);
            v_min = v_min.min(p.v); v_max = v_max.max(p.v);
        }
    }

    let u_range = u_max - u_min;
    let v_range = v_max - v_min;

    // Handle degenerate UV range — this occurs when the boundary is a "cap" face
    // (a disc on a cylinder/cone/torus where all boundary points project to the
    // same v value). In this case, triangulate as a disc (fan from centroid).
    if u_range < 1e-12 && v_range < 1e-12 {
        // Both ranges degenerate — shouldn't happen
        return mesh;
    }

    // Check for cap faces: if the outer boundary projects to a degenerate UV range
    // (constant v for cylinders/cones, or constant u/v for torus), but holes provide
    // the missing range, we still need to treat this as a cap + annular ring.
    //
    // The key insight: if the outer boundary alone has a degenerate v_range (or u_range),
    // but with holes the full range becomes non-degenerate, the face is an annular band
    // (like the side of a tube between two concentric circles). We should handle this
    // with the UV grid approach.
    //
    // But if the outer boundary has a degenerate range AND holes don't help either
    // (holes are at the same v value), it's truly a flat cap disc.
    {
        let mut outer_u_min = f64::MAX; let mut outer_u_max = f64::MIN;
        let mut outer_v_min = f64::MAX; let mut outer_v_max = f64::MIN;
        for p in &boundary_uv {
            outer_u_min = outer_u_min.min(p.u); outer_u_max = outer_u_max.max(p.u);
            outer_v_min = outer_v_min.min(p.v); outer_v_max = outer_v_max.max(p.v);
        }
        let outer_u_range = outer_u_max - outer_u_min;
        let outer_v_range = outer_v_max - outer_v_min;

        if outer_u_range < 1e-8 && outer_v_range < 1e-8 {
            // Both ranges degenerate — completely degenerate face
            return mesh;
        }

        // If only one UV direction is degenerate, check if this is a truly flat
        // cap face (disc on a plane) or a curved band (cylinder/cone side face).
        // A single closed curve on a cylinder/cone that projects to constant v is
        // NOT a flat cap — it's a circular band that wraps around the surface.
        // Only treat it as a cap face if the surface is flat (a plane) or if
        // the boundary 3D points are nearly coplanar.
        if outer_u_range < 1e-8 || outer_v_range < 1e-8 {
            // Check if the 3D boundary points are approximately coplanar
            // (meaning this is a genuine flat cap disc, not a curved band)
            let is_coplanar = is_nearly_coplanar(boundary_points_3d, 1e-4);
            if is_coplanar {
                return triangulate_cap_face(surface, boundary_points_3d, forward);
            }
            // Otherwise, it's a curved band (e.g., cylinder/cone side face
            // where the outer boundary is a single circle projecting to constant v).
            // Fall through to the UV grid approach — we need to expand the UV range
            // to cover the surface region properly.
            //
            // For a cylinder/cone band: if v_range is degenerate, expand it slightly
            // using the 3D bounding box and the surface geometry.
            if outer_v_range < 1e-8 {
                // For v-periodic surfaces, a degenerate v range means the boundary
                // doesn't constrain v — use the full v period
                if let Some(period) = v_period {
                    v_min = 0.0;
                    v_max = period;
                } else {
                    // Compute a reasonable v range from the 3D bounding box
                    let mut z_min = f64::MAX; let mut z_max = f64::MIN;
                    for p in boundary_points_3d {
                        // Project onto the surface's v direction
                        let (_, v) = surface.project_point(p);
                        z_min = z_min.min(v);
                        z_max = z_max.max(v);
                    }
                    if z_max - z_min > 1e-8 {
                        v_min = z_min; v_max = z_max;
                    } else {
                        // Truly degenerate — give it a small range
                        v_min -= 0.5; v_max += 0.5;
                    }
                }
            }
            if outer_u_range < 1e-8 {
                // For periodic surfaces, a degenerate u range means the boundary
                // doesn't constrain u — use the full u period
                if let Some(period) = u_period {
                    u_min = 0.0;
                    u_max = period;
                } else {
                    let mut u_min_tmp = f64::MAX; let mut u_max_tmp = f64::MIN;
                    for p in boundary_points_3d {
                        let (u, _) = surface.project_point(p);
                        u_min_tmp = u_min_tmp.min(u);
                        u_max_tmp = u_max_tmp.max(u);
                    }
                    if u_max_tmp - u_min_tmp > 1e-8 {
                        u_min = u_min_tmp; u_max = u_max_tmp;
                    } else {
                        u_min -= 0.5; u_max += 0.5;
                    }
                }
            }
        }
    }

    // Add small margin
    // Recompute ranges (may have been modified by cap face detection)
    let u_range = u_max - u_min;
    let v_range = v_max - v_min;
    let margin_u = u_range * 0.001;
    let margin_v = v_range * 0.001;
    u_min -= margin_u; u_max += margin_u;
    v_min -= margin_v; v_max += margin_v;

    // 4. Determine grid resolution
    // For partial angular ranges, scale down n_u proportionally
    let full_circle = u_range > 1.9 * PI;
    let n_u = if full_circle {
        params.angular_samples.max(16)
    } else {
        ((params.angular_samples as f64 * u_range / (2.0 * PI)).ceil() as usize).max(8).min(params.angular_samples)
    };
    // For small v ranges, use fewer height samples
    let n_v = if v_range < 1.0 {
        ((params.height_samples as f64 * v_range).ceil() as usize).max(2)
    } else {
        params.height_samples.max(4)
    };
    let du = (u_max - u_min) / n_u as f64;
    let dv = (v_max - v_min) / n_v as f64;

    // 5. For each grid cell, check if center is inside outer polygon AND NOT inside any hole
    let mut inside = vec![vec![false; n_u]; n_v];
    let mut inside_count = 0usize;
    for j in 0..n_v {
        for i in 0..n_u {
            let cu = u_min + du * (i as f64 + 0.5);
            let cv = v_min + dv * (j as f64 + 0.5);
            let pt = Point2d::new(cu, cv);
            let in_outer = point_in_polygon_2d(&pt, &boundary_uv);
            if !in_outer {
                inside[j][i] = false;
                continue;
            }
            // Check if inside any hole — if so, exclude
            let mut in_hole = false;
            for hole_uv in &hole_uv_polylines {
                if hole_uv.len() >= 3 && point_in_polygon_2d(&pt, hole_uv) {
                    in_hole = true;
                    break;
                }
            }
            inside[j][i] = !in_hole;
            if inside[j][i] { inside_count += 1; }
        }
    }

    if inside_count == 0 {
        // No cells inside the polygon — this likely means the boundary projects
        // to a degenerate shape (a line) in UV space, or the UV polygon
        // representation doesn't match the grid (e.g., wrap-around issues).
        //
        // For periodic surfaces, the UV polygon might not correctly represent
        // the face when it wraps around. In this case, fall back to the
        // surface-type-specific triangulation which handles periodicity better.
        if u_period.is_some() || v_period.is_some() {
            // Use the Face-based triangulation path which handles periodicity
            let wire = Wire::new(vec![]);
            let mut face = Face::new(surface.clone(), wire);
            face.forward = forward;
            return triangulate_face(&face, params);
        }
        return triangulate_cap_face(surface, boundary_points_3d, forward);
    }

    // 6. Generate grid vertices (only for cells that are inside or adjacent to inside)
    // Vertex grid is (n_u+1) x (n_v+1)
    let mut vertex_index = vec![vec![None::<u32>; n_u + 1]; n_v + 1];

    for j in 0..=n_v {
        for i in 0..=n_u {
            // Check if this vertex is needed (adjacent to any inside cell)
            let mut needed = false;
            for dj in 0..2usize {
                for di in 0..2usize {
                    let ci = if di == 0 { i.checked_sub(1) } else { if i < n_u { Some(i) } else { None } };
                    let cj = if dj == 0 { j.checked_sub(1) } else { if j < n_v { Some(j) } else { None } };
                    if let (Some(ci), Some(cj)) = (ci, cj) {
                        if inside[cj][ci] { needed = true; }
                    }
                }
            }

            if needed {
                let u = u_min + du * i as f64;
                let v = v_min + dv * j as f64;
                let p3d = surface.point_at(u, v);
                let normal = surface.normal_at(u, v);
                let idx = mesh.add_vertex(p3d);
                mesh.add_vertex_normal(idx, [normal.x, normal.y, normal.z]);
                vertex_index[j][i] = Some(idx);
            }
        }
    }

    // 7. Generate triangles for inside cells
    for j in 0..n_v {
        for i in 0..n_u {
            if !inside[j][i] { continue; }

            let v00 = vertex_index[j][i];
            let v10 = vertex_index[j][i + 1];
            let v01 = vertex_index[j + 1][i];
            let v11 = vertex_index[j + 1][i + 1];

            // Need at least 3 vertices to form a triangle
            match (v00, v10, v01, v11) {
                (Some(i00), Some(i10), Some(i01), Some(i11)) => {
                    // Full quad
                    if forward {
                        mesh.add_triangle(i00, i10, i11);
                        mesh.add_triangle(i00, i11, i01);
                    } else {
                        mesh.add_triangle(i00, i11, i10);
                        mesh.add_triangle(i00, i01, i11);
                    }
                }
                (Some(i00), Some(i10), Some(i01), None) => {
                    if forward {
                        mesh.add_triangle(i00, i10, i01);
                    } else {
                        mesh.add_triangle(i00, i01, i10);
                    }
                }
                (Some(i00), Some(i10), None, Some(i11)) => {
                    if forward {
                        mesh.add_triangle(i00, i10, i11);
                    } else {
                        mesh.add_triangle(i00, i11, i10);
                    }
                }
                (Some(i00), None, Some(i01), Some(i11)) => {
                    if forward {
                        mesh.add_triangle(i00, i01, i11);
                    } else {
                        mesh.add_triangle(i00, i11, i01);
                    }
                }
                (None, Some(i10), Some(i01), Some(i11)) => {
                    if forward {
                        mesh.add_triangle(i10, i11, i01);
                    } else {
                        mesh.add_triangle(i10, i01, i11);
                    }
                }
                _ => {
                    // Fewer than 3 vertices available — skip this cell
                }
            }
        }
    }

    // 8. Add boundary vertices and create boundary strip triangles
    // For NURBS surfaces, skip the expensive boundary strip — the UV grid
    // already provides adequate coverage, and project_point is very slow for NURBS.
    // Boundary strip is mainly needed for cylinder/cone/torus where the boundary
    // constrains the face tightly.
    let is_nurbs = matches!(surface, Surface::Nurbs(_));
    if is_nurbs {
        return mesh;
    }

    let n_boundary = boundary_points_3d.len();
    if n_boundary < 3 {
        return mesh;
    }

    // Reuse the already-computed boundary_uv from step 1 instead of re-projecting.
    // This avoids the expensive project_point call (especially for NURBS/Revolution/Extrusion).
    let boundary_uv_ref = &boundary_uv;

    let boundary_start = mesh.vertices.len() as u32;
    for (idx_3d, p) in boundary_points_3d.iter().enumerate() {
        // Use the pre-computed boundary UV (already normalized)
        let (nu, nv) = if idx_3d < boundary_uv_ref.len() {
            (boundary_uv_ref[idx_3d].u, boundary_uv_ref[idx_3d].v)
        } else {
            // Fallback: project the point (shouldn't normally happen)
            let (u, v) = surface.project_point(p);
            (u, v)
        };

        let (u, v) = if idx_3d < boundary_uv_ref.len() {
            (boundary_uv_ref[idx_3d].u, boundary_uv_ref[idx_3d].v)
        } else {
            surface.project_point(p)
        };

        let normal = surface.normal_at(u, v);
        let vidx = mesh.add_vertex(*p);
        mesh.add_vertex_normal(vidx, [normal.x, normal.y, normal.z]);

        // Find nearest grid vertex that is inside the polygon
        let gi_f = ((nu - u_min) / du).round() as isize;
        let gj_f = ((nv - v_min) / dv).round() as isize;

        // Search in expanding radius for an inside grid vertex
        let mut best_grid: Option<u32> = None;
        let mut best_dist = f64::MAX;
        let search_radius = 3isize;
        for dj in -search_radius..=search_radius {
            for di in -search_radius..=search_radius {
                let gi = gi_f + di;
                let gj = gj_f + dj;
                if gi < 0 || gj < 0 { continue; }
                let gi = gi as usize;
                let gj = gj as usize;
                if gi > n_u || gj > n_v { continue; }
                if let Some(vidx_grid) = vertex_index[gj][gi] {
                    let gp = &mesh.vertices[vidx_grid as usize];
                    let dx = gp.x - p.x;
                    let dy = gp.y - p.y;
                    let dz = gp.z - p.z;
                    let dist = dx * dx + dy * dy + dz * dz;
                    if dist < best_dist {
                        best_dist = dist;
                        best_grid = Some(vidx_grid);
                    }
                }
            }
        }

        // Create triangle: boundary[idx] → boundary[idx+1] → nearest_grid
        if let Some(grid_idx) = best_grid {
            let next_boundary_idx = boundary_start + ((idx_3d as u32 + 1) % n_boundary as u32);
            let cur_boundary_idx = boundary_start + idx_3d as u32;
            if forward {
                mesh.add_triangle(cur_boundary_idx, next_boundary_idx, grid_idx);
            } else {
                mesh.add_triangle(cur_boundary_idx, grid_idx, next_boundary_idx);
            }
        }
    }

    mesh
}

/// Triangulate a plane face with boundary points — minimum triangles.
fn triangulate_plane_with_boundary(
    plane: &Plane,
    boundary_points: &[Point3d],
    forward: bool,
) -> TriangleMesh {
    let mut mesh = TriangleMesh::new();
    if boundary_points.len() < 3 {
        return mesh;
    }

    // Deduplicate boundary points — close points create degenerate triangles
    let deduped_points = deduplicate_points_3d(boundary_points, 1e-6);
    if deduped_points.len() < 3 {
        return mesh;
    }

    let points_2d: Vec<Point2d> = deduped_points.iter().map(|p| {
        let dx = p.x - plane.origin.x;
        let dy = p.y - plane.origin.y;
        let dz = p.z - plane.origin.z;
        Point2d::new(
            dx * plane.u_dir.x + dy * plane.u_dir.y + dz * plane.u_dir.z,
            dx * plane.v_dir.x + dy * plane.v_dir.y + dz * plane.v_dir.z,
        )
    }).collect();

    let is_convex = is_convex_polygon(&points_2d);

    if is_convex && deduped_points.len() >= 3 {
        // Fan triangulation — N-2 triangles (minimum for convex polygon)
        for p in &deduped_points {
            mesh.add_vertex(*p);
        }
        let n = deduped_points.len() as u32;
        for i in 1..n - 1 {
            if forward {
                mesh.add_triangle(0, i, i + 1);
            } else {
                mesh.add_triangle(0, i + 1, i);
            }
        }
    } else {
        let triangles = ear_clip(&points_2d);
        for p in &deduped_points {
            mesh.add_vertex(*p);
        }
        for tri in &triangles {
            if forward {
                mesh.add_triangle(tri[0], tri[1], tri[2]);
            } else {
                mesh.add_triangle(tri[0], tri[2], tri[1]);
            }
        }
    }

    let normal = if forward {
        plane.normal
    } else {
        Direction3d::new(-plane.normal.x, -plane.normal.y, -plane.normal.z).unwrap_or(Direction3d::Z)
    };
    mesh.face_normals = Some(vec![[normal.x, normal.y, normal.z]; mesh.triangles.len()]);
    mesh
}

/// Triangulate a planar face with boundary and holes using earcutr.
///
/// Uses the mapbox/earcut algorithm which natively handles holes
/// without bridge-edge tricks. This produces correct triangulations
/// for circular bolt holes and other complex hole shapes.
fn triangulate_plane_with_boundary_and_holes(
    plane: &Plane,
    boundary_points: &[Point3d],
    hole_polylines: &[Vec<Point3d>],
    forward: bool,
) -> TriangleMesh {
    let mut mesh = TriangleMesh::new();
    if boundary_points.len() < 3 {
        return mesh;
    }

    // Deduplicate boundary points
    let deduped_outer = deduplicate_points_3d(boundary_points, 1e-6);
    if deduped_outer.len() < 3 {
        return mesh;
    }

    // Project to 2D
    let project = |p: &Point3d| -> Point2d {
        let dx = p.x - plane.origin.x;
        let dy = p.y - plane.origin.y;
        let dz = p.z - plane.origin.z;
        Point2d::new(
            dx * plane.u_dir.x + dy * plane.u_dir.y + dz * plane.u_dir.z,
            dx * plane.v_dir.x + dy * plane.v_dir.y + dz * plane.v_dir.z,
        )
    };

    let outer_2d: Vec<Point2d> = deduped_outer.iter().map(|p| project(p)).collect();

    // Deduplicate and project hole polylines
    let mut holes_2d: Vec<Vec<Point2d>> = Vec::new();
    let mut holes_3d: Vec<Vec<Point3d>> = Vec::new();
    for hole_pts in hole_polylines {
        let deduped = deduplicate_points_3d(hole_pts, 1e-6);
        if deduped.len() < 3 { continue; }
        let h2d: Vec<Point2d> = deduped.iter().map(|p| project(p)).collect();
        holes_2d.push(h2d);
        holes_3d.push(deduped);
    }

    // Try earcutr first
    if let Some(m) = earcutr_triangulate_planar(&outer_2d, &deduped_outer, &holes_2d, &holes_3d, forward, plane.normal) {
        return m;
    }

    // Fallback to bridge-edge + ear-clip
    log::warn!("earcutr failed for planar face with holes, falling back to bridge-edge ear-clip");
    let (merged_2d, merged_3d) = merge_holes_into_polygon_planar(
        &outer_2d, &deduped_outer, &holes_2d, &holes_3d,
    );
    let triangles = ear_clip(&merged_2d);
    let filtered_triangles: Vec<[u32; 3]> = triangles.iter()
        .filter(|tri| {
            let a = merged_2d[tri[0] as usize];
            let b = merged_2d[tri[1] as usize];
            let c = merged_2d[tri[2] as usize];
            let centroid_u = (a.u + b.u + c.u) / 3.0;
            let centroid_v = (a.v + b.v + c.v) / 3.0;
            for hole in &holes_2d {
                if point_in_polygon_check(&Point2d::new(centroid_u, centroid_v), hole) {
                    return false;
                }
            }
            point_in_polygon_check(&Point2d::new(centroid_u, centroid_v), &outer_2d)
        })
        .cloned()
        .collect();
    for p in &merged_3d {
        mesh.add_vertex(*p);
    }
    for tri in &filtered_triangles {
        if forward {
            mesh.add_triangle(tri[0], tri[1], tri[2]);
        } else {
            mesh.add_triangle(tri[0], tri[2], tri[1]);
        }
    }

    let normal = if forward {
        plane.normal
    } else {
        Direction3d::new(-plane.normal.x, -plane.normal.y, -plane.normal.z).unwrap_or(Direction3d::Z)
    };
    mesh.face_normals = Some(vec![[normal.x, normal.y, normal.z]; mesh.triangles.len()]);
    mesh
}

/// Triangulate a cylinder face trimmed by boundary points.
fn triangulate_cylinder_with_boundary(
    cyl: &CylinderSurface,
    boundary_points: &[Point3d],
    forward: bool,
    params: &TriangulationParams,
) -> TriangleMesh {
    let mut mesh = TriangleMesh::new();
    let (u_min, u_max, v_min, v_max) = cylinder_uv_range(cyl, boundary_points);

    let n_u = params.angular_samples;
    let n_v = params.height_samples.max(2);

    let u_range = u_max - u_min;
    let full_circle = u_range > 1.9 * PI;
    let u_start = if full_circle { 0.0 } else { u_min };
    let u_end = if full_circle { 2.0 * PI } else { u_max };

    for j in 0..n_v {
        for i in 0..n_u {
            let u = u_start + (u_end - u_start) * i as f64 / n_u as f64;
            let v = v_min + (v_max - v_min) * j as f64 / (n_v - 1).max(1) as f64;
            let p = cyl.point_at(u, v);
            let n = orient_normal(cyl.normal_at(u, v), forward);
            let idx = mesh.add_vertex(p);
            mesh.add_vertex_normal(idx, [n.x, n.y, n.z]);
        }
    }

    let n_u_loop = if full_circle { n_u } else { n_u - 1 };
    for j in 0..n_v - 1 {
        for i in 0..n_u_loop {
            let i_next = (i + 1) % n_u;
            let v0 = (j * n_u + i) as u32;
            let v1 = (j * n_u + i_next) as u32;
            let v2 = ((j + 1) * n_u + i_next) as u32;
            let v3 = ((j + 1) * n_u + i) as u32;
            if forward {
                mesh.add_triangle(v0, v1, v2);
                mesh.add_triangle(v0, v2, v3);
            } else {
                mesh.add_triangle(v0, v2, v1);
                mesh.add_triangle(v0, v3, v2);
            }
        }
    }

    mesh
}

/// Triangulate a cone face trimmed by boundary points.
fn triangulate_cone_with_boundary(
    cone: &ConeSurface,
    boundary_points: &[Point3d],
    forward: bool,
    params: &TriangulationParams,
) -> TriangleMesh {
    let mut mesh = TriangleMesh::new();
    let (u_min, u_max, v_min, v_max) = cone_uv_range(cone, boundary_points);

    let n_u = params.angular_samples;
    let n_v = params.height_samples.max(2);

    let u_range = u_max - u_min;
    let full_circle = u_range > 1.9 * PI;
    let u_start = if full_circle { 0.0 } else { u_min };
    let u_end = if full_circle { 2.0 * PI } else { u_max };

    for j in 0..n_v {
        for i in 0..n_u {
            let u = u_start + (u_end - u_start) * i as f64 / n_u as f64;
            let v = v_min + (v_max - v_min) * j as f64 / (n_v - 1).max(1) as f64;
            let p = cone.point_at(u, v);
            let n = orient_normal(cone.normal_at(u, v), forward);
            let idx = mesh.add_vertex(p);
            mesh.add_vertex_normal(idx, [n.x, n.y, n.z]);
        }
    }

    let n_u_loop = if full_circle { n_u } else { n_u - 1 };
    for j in 0..n_v - 1 {
        for i in 0..n_u_loop {
            let i_next = (i + 1) % n_u;
            let v0 = (j * n_u + i) as u32;
            let v1 = (j * n_u + i_next) as u32;
            let v2 = ((j + 1) * n_u + i_next) as u32;
            let v3 = ((j + 1) * n_u + i) as u32;
            if forward {
                mesh.add_triangle(v0, v1, v2);
                mesh.add_triangle(v0, v2, v3);
            } else {
                mesh.add_triangle(v0, v2, v1);
                mesh.add_triangle(v0, v3, v2);
            }
        }
    }

    mesh
}

/// Triangulate a sphere face trimmed by boundary points.
fn triangulate_sphere_with_boundary(
    sphere: &SphereSurface,
    boundary_points: &[Point3d],
    forward: bool,
    params: &TriangulationParams,
) -> TriangleMesh {
    let mut mesh = TriangleMesh::new();
    let (u_min, u_max, v_min, v_max) = sphere_uv_range(sphere, boundary_points);

    let n_u = params.angular_samples;
    let n_v = (params.angular_samples / 2).max(4);

    let u_range = u_max - u_min;
    let v_range = v_max - v_min;
    let full_u = u_range > 1.9 * PI;
    let full_v = v_range > 0.9 * PI;

    let u_start = if full_u { 0.0 } else { u_min };
    let u_end = if full_u { 2.0 * PI } else { u_max };
    let v_start = if full_v { 0.0 } else { v_min };
    let v_end = if full_v { PI } else { v_max };

    for j in 0..=n_v {
        for i in 0..n_u {
            let u = u_start + (u_end - u_start) * i as f64 / n_u as f64;
            let v = v_start + (v_end - v_start) * j as f64 / n_v as f64;
            let p = sphere.point_at(u, v);
            let n = sphere.normal_at(u, v);
            let idx = mesh.add_vertex(p);
            mesh.add_vertex_normal(idx, [n.x, n.y, n.z]);
        }
    }

    for j in 0..n_v {
        for i in 0..n_u {
            let i_next = (i + 1) % n_u;
            let v0 = (j * n_u + i) as u32;
            let v1 = (j * n_u + i_next) as u32;
            let v2 = ((j + 1) * n_u + i_next) as u32;
            let v3 = ((j + 1) * n_u + i) as u32;
            if forward {
                mesh.add_triangle(v0, v1, v2);
                mesh.add_triangle(v0, v2, v3);
            } else {
                mesh.add_triangle(v0, v2, v1);
                mesh.add_triangle(v0, v3, v2);
            }
        }
    }

    mesh
}

/// Triangulate a cone face with boundary points and optional holes.
/// Handles apex degeneracy: when v_max reaches the apex height, all
/// vertices in the top row collapse to a single point. We merge them
/// into a single apex vertex to avoid degenerate (zero-area) triangles.
/// Also handles cones with near-zero height (very small half_angle) by
/// treating them as degenerate cylinders when appropriate.
fn triangulate_cone_face_with_boundary(
    cone: &ConeSurface,
    boundary_points: &[Point3d],
    hole_polylines: &[Vec<Point3d>],
    forward: bool,
    params: &TriangulationParams,
) -> TriangleMesh {
    let mut mesh = TriangleMesh::new();
    if boundary_points.len() < 3 {
        return mesh;
    }

    let apex_v = cone.apex_v();

    // Handle degenerate cone: infinite or zero height (non-expanding).
    // Expanding cones always have infinite height — that's normal for them.
    if !cone.expanding && (!apex_v.is_finite() || apex_v.abs() > 1e6) {
        // Near-cylinder: half_angle is very small, cone is essentially a cylinder.
        // Use the generic UV-trimmed path which handles cylinders.
        return triangulate_surface_uv_trimmed(
            &Surface::Cone(cone.clone()),
            boundary_points, hole_polylines, forward, params,
        );
    }

    // Project boundary to UV space
    let mut boundary_uv: Vec<Point2d> = boundary_points.iter()
        .map(|p| {
            let (u, v) = cone.project_point(p);
            Point2d::new(u, v)
        })
        .collect();

    // Normalize UV polygon for u-periodicity (2π)
    normalize_uv_polygon(&mut boundary_uv, Some(2.0 * PI), None);

    // Compute UV bounding box
    let mut u_min = f64::MAX; let mut u_max = f64::MIN;
    let mut v_min = f64::MAX; let mut v_max = f64::MIN;
    for p in &boundary_uv {
        u_min = u_min.min(p.u); u_max = u_max.max(p.u);
        v_min = v_min.min(p.v); v_max = v_max.max(p.v);
    }
    for hole in hole_polylines {
        for p in hole {
            let (u, v) = cone.project_point(p);
            u_min = u_min.min(u); u_max = u_max.max(u);
            v_min = v_min.min(v); v_max = v_max.max(v);
        }
    }

    let u_range = u_max - u_min;
    let v_range = v_max - v_min;

    if u_range < 1e-10 && v_range < 1e-10 {
        return mesh;
    }

    // Handle degenerate v range — if v range is near-zero, the cone face
    // is essentially a flat disc. Triangulate as a cap face.
    if v_range < apex_v.abs() * 0.001 + 1e-6 && !cone.expanding {
        return triangulate_cap_face(&Surface::Cone(cone.clone()), boundary_points, forward);
    }

    // Handle degenerate u range (boundary doesn't constrain u → full circle)
    let full_circle = u_range < 0.5 * PI || u_range > 1.9 * PI;
    if full_circle {
        u_min = 0.0;
        u_max = 2.0 * PI;
    }

    // Clamp v_min to apex v value (apex is at negative v for standard cones)
    if !cone.expanding && apex_v.is_finite() {
        v_min = v_min.max(apex_v);
    }
    let top_at_apex = !cone.expanding && apex_v.is_finite() && (v_min - apex_v).abs() < apex_v.abs() * 0.05 + 1e-6;

    // Add small margin
    let margin_u = (u_max - u_min) * 0.001;
    let margin_v = (v_max - v_min) * 0.001;
    u_min -= margin_u; u_max += margin_u;
    v_min -= margin_v; v_max += margin_v;

    // Clamp v range for expanding cones (v_min = 0 at apex)
    if cone.expanding {
        v_min = v_min.max(0.0);
    }
    if !cone.expanding && apex_v.is_finite() {
        v_min = v_min.max(apex_v);
    }

    // Grid resolution
    let n_u = if full_circle { params.angular_samples } else {
        ((params.angular_samples as f64 * (u_max - u_min) / (2.0 * PI)).ceil() as usize).max(8).min(params.angular_samples)
    };
    let n_v = params.height_samples.max(2);

    let du = (u_max - u_min) / n_u as f64;
    let dv = (v_max - v_min) / n_v as f64;

    // Generate vertex grid with apex degeneracy handling
    // At the apex (row n_v), all vertices collapse to a single point.
    // We generate only 1 apex vertex instead of n_u to avoid degenerate triangles.
    let mut _apex_vertex: Option<u32> = None;
    let mut row_vertex_offset: Vec<u32> = Vec::with_capacity(n_v + 1);
    let mut row_vertex_count: Vec<usize> = Vec::with_capacity(n_v + 1);
    let mut total_vertices = 0u32;

    for j in 0..=n_v {
        let v = v_min + dv * j as f64;

        if top_at_apex && j == n_v {
            // Apex row — single vertex
            let p = cone.point_at(0.0, apex_v);
            let n = orient_normal(cone.normal_at(0.0, apex_v), forward);
            let idx = mesh.add_vertex(p);
            mesh.add_vertex_normal(idx, [n.x, n.y, n.z]);
            _apex_vertex = Some(idx);
            row_vertex_offset.push(idx);
            row_vertex_count.push(1);
            total_vertices += 1;
        } else {
            // Normal ring row
            let base = total_vertices;
            row_vertex_offset.push(base);
            row_vertex_count.push(n_u);
            for i in 0..n_u {
                let u = u_min + du * i as f64;
                let p = cone.point_at(u, v);
                let n = orient_normal(cone.normal_at(u, v), forward);
                let idx = mesh.add_vertex(p);
                mesh.add_vertex_normal(idx, [n.x, n.y, n.z]);
            }
            total_vertices += n_u as u32;
        }
    }

    // Generate triangles
    for j in 0..n_v {
        let j_next = j + 1;
        let row_count = row_vertex_count[j];
        let next_row_count = row_vertex_count[j_next];
        let row_base = row_vertex_offset[j];
        let next_row_base = row_vertex_offset[j_next];

        if row_count == 1 {
            // Current row is apex — fan from apex to next row ring
            // (shouldn't normally happen as apex is the last row)
            let apex = row_base;
            for i in 0..next_row_count {
                let i_next = if full_circle { (i + 1) % next_row_count } else { (i + 1).min(next_row_count - 1) };
                let v1 = next_row_base + i as u32;
                let v2 = next_row_base + i_next as u32;
                if v1 != v2 {
                    if forward {
                        mesh.add_triangle(apex, v1, v2);
                    } else {
                        mesh.add_triangle(apex, v2, v1);
                    }
                }
            }
        } else if next_row_count == 1 {
            // Next row is apex — fan from current row ring to apex
            let apex = next_row_base;
            for i in 0..row_count {
                let i_next = if full_circle { (i + 1) % row_count } else { (i + 1).min(row_count - 1) };
                let v0 = row_base + i as u32;
                let v1 = row_base + i_next as u32;
                if v0 != v1 {
                    if forward {
                        mesh.add_triangle(v0, v1, apex);
                    } else {
                        mesh.add_triangle(v1, v0, apex);
                    }
                }
            }
        } else {
            // Normal quad strip between two ring rows
            let loop_count = if full_circle { row_count } else { row_count - 1 };
            for i in 0..loop_count {
                let i_next = if full_circle { (i + 1) % row_count } else { i + 1 };
                let v0 = row_base + i as u32;
                let v1 = row_base + i_next as u32;
                let v2 = next_row_base + i_next as u32;
                let v3 = next_row_base + i as u32;
                if forward {
                    mesh.add_triangle(v0, v1, v2);
                    mesh.add_triangle(v0, v2, v3);
                } else {
                    mesh.add_triangle(v0, v2, v1);
                    mesh.add_triangle(v0, v3, v2);
                }
            }
        }
    }

    mesh
}

/// Triangulate a sphere face with boundary points and optional holes.
/// Handles pole degeneracy: when v_start = 0 (north pole) or v_end = π (south pole),
/// all vertices in that row collapse to a single point. We merge them
/// into a single pole vertex to avoid degenerate (zero-area) triangles.
fn triangulate_sphere_face_with_boundary(
    sphere: &SphereSurface,
    boundary_points: &[Point3d],
    hole_polylines: &[Vec<Point3d>],
    forward: bool,
    params: &TriangulationParams,
) -> TriangleMesh {
    let mut mesh = TriangleMesh::new();
    if boundary_points.len() < 3 {
        return mesh;
    }

    // Project boundary to UV space
    let mut boundary_uv: Vec<Point2d> = boundary_points.iter()
        .map(|p| {
            let (u, v) = sphere.project_point(p);
            Point2d::new(u, v)
        })
        .collect();

    // Normalize UV polygon for u-periodicity (2π)
    normalize_uv_polygon(&mut boundary_uv, Some(2.0 * PI), None);

    // Compute UV bounding box
    let mut u_min = f64::MAX; let mut u_max = f64::MIN;
    let mut v_min = f64::MAX; let mut v_max = f64::MIN;
    for p in &boundary_uv {
        u_min = u_min.min(p.u); u_max = u_max.max(p.u);
        v_min = v_min.min(p.v); v_max = v_max.max(p.v);
    }
    for hole in hole_polylines {
        for p in hole {
            let (u, v) = sphere.project_point(p);
            u_min = u_min.min(u); u_max = u_max.max(u);
            v_min = v_min.min(v); v_max = v_max.max(v);
        }
    }

    let u_range = u_max - u_min;
    let v_range = v_max - v_min;

    if u_range < 1e-10 && v_range < 1e-10 {
        return mesh;
    }

    // Handle degenerate u range (boundary doesn't constrain u → full circle)
    let full_u = u_range < 0.5 * PI || u_range > 1.9 * PI;
    if full_u {
        u_min = 0.0;
        u_max = 2.0 * PI;
    }

    // Handle v range: if boundary doesn't constrain v, use full [0, π]
    let full_v = v_range < 0.2 || v_range > 0.9 * PI;
    if full_v {
        v_min = 0.0;
        v_max = PI;
    }

    // Check for pole degeneracy
    let at_north_pole = v_min.abs() < 0.05; // v ≈ 0 → north pole
    let at_south_pole = (v_max - PI).abs() < 0.05; // v ≈ π → south pole

    // Add small margin
    let margin_u = (u_max - u_min) * 0.001;
    let margin_v = (v_max - v_min) * 0.001;
    u_min -= margin_u; u_max += margin_u;
    v_min -= margin_v; v_max += margin_v;

    // Clamp v to valid range
    v_min = v_min.max(0.0);
    v_max = v_max.min(PI);

    // Grid resolution
    let full_u = (u_max - u_min) > 1.9 * PI;
    let n_u = if full_u { params.angular_samples } else {
        ((params.angular_samples as f64 * (u_max - u_min) / (2.0 * PI)).ceil() as usize).max(8).min(params.angular_samples)
    };
    let n_v = (params.angular_samples / 2).max(4);

    let du = (u_max - u_min) / n_u as f64;
    let dv = (v_max - v_min) / n_v as f64;

    // Generate vertex grid with pole degeneracy handling
    // At poles, all vertices collapse to a single point.
    // We generate only 1 pole vertex instead of n_u to avoid degenerate triangles.
    let mut _pole_vertex_north: Option<u32> = None;
    let mut _pole_vertex_south: Option<u32> = None;
    let mut row_vertex_offset: Vec<u32> = Vec::with_capacity(n_v + 1);
    let mut row_vertex_count: Vec<usize> = Vec::with_capacity(n_v + 1);
    let mut total_vertices = 0u32;

    for j in 0..=n_v {
        let v = v_min + dv * j as f64;

        if j == 0 && at_north_pole {
            // North pole — single vertex
            let p = sphere.point_at(0.0, 0.0);
            let n = sphere.normal_at(0.0, 0.0);
            let idx = mesh.add_vertex(p);
            mesh.add_vertex_normal(idx, [n.x, n.y, n.z]);
            _pole_vertex_north = Some(idx);
            row_vertex_offset.push(idx);
            row_vertex_count.push(1);
            total_vertices += 1;
        } else if j == n_v && at_south_pole {
            // South pole — single vertex
            let p = sphere.point_at(0.0, PI);
            let n = sphere.normal_at(0.0, PI);
            let idx = mesh.add_vertex(p);
            mesh.add_vertex_normal(idx, [n.x, n.y, n.z]);
            _pole_vertex_south = Some(idx);
            row_vertex_offset.push(idx);
            row_vertex_count.push(1);
            total_vertices += 1;
        } else {
            // Normal ring row
            let base = total_vertices;
            row_vertex_offset.push(base);
            row_vertex_count.push(n_u);
            for i in 0..n_u {
                let u = u_min + du * i as f64;
                let p = sphere.point_at(u, v);
                let n = sphere.normal_at(u, v);
                let idx = mesh.add_vertex(p);
                mesh.add_vertex_normal(idx, [n.x, n.y, n.z]);
            }
            total_vertices += n_u as u32;
        }
    }

    // Generate triangles
    for j in 0..n_v {
        let j_next = j + 1;
        let row_count = row_vertex_count[j];
        let next_row_count = row_vertex_count[j_next];
        let row_base = row_vertex_offset[j];
        let next_row_base = row_vertex_offset[j_next];

        if row_count == 1 && next_row_count > 1 {
            // North pole fan: pole → ring[i] → ring[i_next]
            let pole = row_base;
            for i in 0..next_row_count {
                let i_next = if full_u { (i + 1) % next_row_count } else { (i + 1).min(next_row_count - 1) };
                let v1 = next_row_base + i as u32;
                let v2 = next_row_base + i_next as u32;
                if v1 != v2 {
                    if forward {
                        mesh.add_triangle(pole, v1, v2);
                    } else {
                        mesh.add_triangle(pole, v2, v1);
                    }
                }
            }
        } else if row_count > 1 && next_row_count == 1 {
            // South pole fan: ring[i] → ring[i_next] → pole
            let pole = next_row_base;
            for i in 0..row_count {
                let i_next = if full_u { (i + 1) % row_count } else { (i + 1).min(row_count - 1) };
                let v0 = row_base + i as u32;
                let v1 = row_base + i_next as u32;
                if v0 != v1 {
                    if forward {
                        mesh.add_triangle(v0, v1, pole);
                    } else {
                        mesh.add_triangle(v1, v0, pole);
                    }
                }
            }
        } else if row_count > 1 && next_row_count > 1 {
            // Normal quad strip between two ring rows
            let loop_count = if full_u { row_count } else { row_count - 1 };
            for i in 0..loop_count {
                let i_next = if full_u { (i + 1) % row_count } else { i + 1 };
                let v0 = row_base + i as u32;
                let v1 = row_base + i_next as u32;
                let v2 = next_row_base + i_next as u32;
                let v3 = next_row_base + i as u32;
                if forward {
                    mesh.add_triangle(v0, v1, v2);
                    mesh.add_triangle(v0, v2, v3);
                } else {
                    mesh.add_triangle(v0, v2, v1);
                    mesh.add_triangle(v0, v3, v2);
                }
            }
        }
    }

    mesh
}

/// Triangulate a torus face trimmed by boundary points.
fn triangulate_torus_with_boundary(
    torus: &TorusSurface,
    boundary_points: &[Point3d],
    forward: bool,
    params: &TriangulationParams,
) -> TriangleMesh {
    let mut mesh = TriangleMesh::new();
    let (u_min, u_max, v_min, v_max) = torus_uv_range(torus, boundary_points);

    let n_u = params.angular_samples;
    let n_v = params.angular_samples;

    let u_range = u_max - u_min;
    let v_range = v_max - v_min;
    let full_u = u_range > 1.9 * PI;
    let full_v = v_range > 1.9 * PI;

    let u_start = if full_u { 0.0 } else { u_min };
    let u_end = if full_u { 2.0 * PI } else { u_max };
    let v_start = if full_v { 0.0 } else { v_min };
    let v_end = if full_v { 2.0 * PI } else { v_max };

    for j in 0..n_v {
        for i in 0..n_u {
            let u = u_start + (u_end - u_start) * i as f64 / n_u as f64;
            let v = v_start + (v_end - v_start) * j as f64 / n_v as f64;
            let p = torus.point_at(u, v);
            let n = torus.normal_at(u, v);
            let idx = mesh.add_vertex(p);
            mesh.add_vertex_normal(idx, [n.x, n.y, n.z]);
        }
    }

    let u_periodic = full_u;
    let v_periodic = full_v;

    for j in 0..n_v {
        for i in 0..n_u {
            let i_next = if u_periodic { (i + 1) % n_u } else { (i + 1).min(n_u - 1) };
            let j_next = if v_periodic { (j + 1) % n_v } else { (j + 1).min(n_v - 1) };

            if (!u_periodic && i == n_u - 1) || (!v_periodic && j == n_v - 1) {
                continue;
            }

            let v0 = (j * n_u + i) as u32;
            let v1 = (j * n_u + i_next) as u32;
            let v2 = (j_next * n_u + i_next) as u32;
            let v3 = (j_next * n_u + i) as u32;

            if forward {
                mesh.add_triangle(v0, v1, v2);
                mesh.add_triangle(v0, v2, v3);
            } else {
                mesh.add_triangle(v0, v2, v1);
                mesh.add_triangle(v0, v3, v2);
            }
        }
    }

    mesh
}

/// Generic surface triangulation with boundary points.
fn triangulate_generic_with_boundary(
    surface: &Surface,
    boundary_points: &[Point3d],
    forward: bool,
    params: &TriangulationParams,
) -> TriangleMesh {
    let mut mesh = TriangleMesh::new();

    let (base_u_min, base_u_max, base_v_min, base_v_max) = if let Surface::Nurbs(nurbs) = surface {
        let (u0, u1) = nurbs.u_range();
        let (v0, v1) = nurbs.v_range();
        (u0, u1, v0, v1)
    } else {
        (0.0, 2.0 * PI, 0.0, PI)
    };

    let mut u_min = f64::MAX;
    let mut u_max = f64::MIN;
    let mut v_min = f64::MAX;
    let mut v_max = f64::MIN;

    for p in boundary_points {
        let (u, v) = surface.project_point(p);
        u_min = u_min.min(u);
        u_max = u_max.max(u);
        v_min = v_min.min(v);
        v_max = v_max.max(v);
    }

    u_min = u_min.max(base_u_min);
    u_max = u_max.min(base_u_max);
    v_min = v_min.max(base_v_min);
    v_max = v_max.min(base_v_max);

    if u_min >= u_max || v_min >= v_max {
        u_min = base_u_min;
        u_max = base_u_max;
        v_min = base_v_min;
        v_max = base_v_max;
    }

    let u_margin = (u_max - u_min) * 0.01;
    let v_margin = (v_max - v_min) * 0.01;
    u_min = (u_min - u_margin).max(base_u_min);
    u_max = (u_max + u_margin).min(base_u_max);
    v_min = (v_min - v_margin).max(base_v_min);
    v_max = (v_max + v_margin).min(base_v_max);

    let n_u = if let Surface::Nurbs(_) = surface { params.angular_samples.max(24) } else { params.angular_samples };
    let n_v = if let Surface::Nurbs(_) = surface { params.angular_samples.max(24) } else { params.angular_samples };

    for j in 0..n_v {
        for i in 0..n_u {
            let u = u_min + (u_max - u_min) * i as f64 / (n_u - 1).max(1) as f64;
            let v = v_min + (v_max - v_min) * j as f64 / (n_v - 1).max(1) as f64;
            let p = surface.point_at(u, v);
            mesh.add_vertex(p);
        }
    }

    for j in 0..n_v - 1 {
        for i in 0..n_u - 1 {
            let v0 = (j * n_u + i) as u32;
            let v1 = (j * n_u + i + 1) as u32;
            let v2 = ((j + 1) * n_u + i + 1) as u32;
            let v3 = ((j + 1) * n_u + i) as u32;
            if forward {
                mesh.add_triangle(v0, v1, v2);
                mesh.add_triangle(v0, v2, v3);
            } else {
                mesh.add_triangle(v0, v2, v1);
                mesh.add_triangle(v0, v3, v2);
            }
        }
    }

    mesh
}

// ============================================================
// UV range computation for boundary-aware trimming
// ============================================================

/// Compute parametric (u, v) range from boundary points for a cylinder.
fn cylinder_uv_range(cyl: &CylinderSurface, boundary_points: &[Point3d]) -> (f64, f64, f64, f64) {
    let mut v_min = f64::MAX;
    let mut v_max = f64::MIN;
    let mut angles: Vec<f64> = Vec::with_capacity(boundary_points.len());
    for p in boundary_points {
        let (u, v) = cyl.project_point(p);
        angles.push(u);
        v_min = v_min.min(v);
        v_max = v_max.max(v);
    }
    let (u_min, u_max) = compute_angular_range(&angles);
    let u_margin = (u_max - u_min) * 0.001;
    let v_margin = (v_max - v_min) * 0.001;
    (u_min - u_margin, u_max + u_margin, v_min - v_margin, v_max + v_margin)
}

/// Compute parametric (u, v) range from boundary points for a cone.
fn cone_uv_range(cone: &ConeSurface, boundary_points: &[Point3d]) -> (f64, f64, f64, f64) {
    let mut v_min = f64::MAX;
    let mut v_max = f64::MIN;
    let mut angles: Vec<f64> = Vec::with_capacity(boundary_points.len());
    for p in boundary_points {
        let (u, v) = cone.project_point(p);
        angles.push(u);
        v_min = v_min.min(v);
        v_max = v_max.max(v);
    }
    let (u_min, u_max) = compute_angular_range(&angles);
    let u_margin = (u_max - u_min) * 0.001;
    let v_margin = (v_max - v_min) * 0.001;
    (u_min - u_margin, u_max + u_margin, v_min - v_margin, v_max + v_margin)
}

/// Compute parametric (u, v) range from boundary points for a sphere.
fn sphere_uv_range(sphere: &SphereSurface, boundary_points: &[Point3d]) -> (f64, f64, f64, f64) {
    let mut v_min = f64::MAX;
    let mut v_max = f64::MIN;
    let mut angles: Vec<f64> = Vec::with_capacity(boundary_points.len());
    for p in boundary_points {
        let (u, v) = sphere.project_point(p);
        angles.push(u);
        v_min = v_min.min(v);
        v_max = v_max.max(v);
    }
    let (u_min, u_max) = compute_angular_range(&angles);
    let u_margin = (u_max - u_min) * 0.001;
    let v_margin = (v_max - v_min) * 0.001;
    (u_min - u_margin, u_max + u_margin, v_min - v_margin, v_max + v_margin)
}

/// Compute parametric (u, v) range from boundary points for a torus.
fn torus_uv_range(torus: &TorusSurface, boundary_points: &[Point3d]) -> (f64, f64, f64, f64) {
    let mut u_angles: Vec<f64> = Vec::with_capacity(boundary_points.len());
    let mut v_angles: Vec<f64> = Vec::with_capacity(boundary_points.len());
    for p in boundary_points {
        let (u, v) = torus.project_point(p);
        u_angles.push(u);
        v_angles.push(v);
    }
    let (u_min, u_max) = compute_angular_range(&u_angles);
    let (v_min, v_max) = compute_angular_range(&v_angles);
    let u_margin = (u_max - u_min) * 0.001;
    let v_margin = (v_max - v_min) * 0.001;
    (u_min - u_margin, u_max + u_margin, v_min - v_margin, v_max + v_margin)
}

/// Compute the angular range from a list of angles, handling ±π wraparound.
fn compute_angular_range(angles: &[f64]) -> (f64, f64) {
    if angles.is_empty() {
        return (0.0, 2.0 * PI);
    }
    if angles.len() == 1 {
        return (angles[0], angles[0] + 2.0 * PI);
    }

    let mut normalized: Vec<f64> = angles.iter()
        .map(|a| ((a % (2.0 * PI)) + 2.0 * PI) % (2.0 * PI))
        .collect();
    normalized.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));

    let n = normalized.len();
    let mut max_gap = 0.0f64;
    let mut gap_end_idx = 0;
    for i in 0..n {
        let next = if i + 1 < n { normalized[i + 1] } else { normalized[0] + 2.0 * PI };
        let gap = next - normalized[i];
        if gap > max_gap {
            max_gap = gap;
            gap_end_idx = i + 1;
        }
    }

    let start_angle = normalized[gap_end_idx % n];
    let end_angle = if gap_end_idx == 0 {
        normalized[n - 1]
    } else if gap_end_idx < n {
        normalized[gap_end_idx - 1]
    } else {
        normalized[n - 1]
    };

    let range = if gap_end_idx == 0 {
        end_angle - start_angle + 2.0 * PI
    } else {
        end_angle - start_angle
    };

    if range > 1.99 * PI {
        (0.0, 2.0 * PI)
    } else {
        (start_angle, start_angle + range)
    }
}

// ============================================================
// V-range estimation for axis-based surfaces
// ============================================================

/// Estimate the v parameter range for a face by sampling its edges
/// and projecting sample points onto the surface's axis direction.
fn estimate_v_range(face: &StagedFace) -> Option<(f64, f64)> {
    if let Some(ref surface) = face.surface {
        match surface {
            Surface::Cylinder(cyl) => {
                let (v_min, v_max) = compute_axis_v_range(face, &cyl.origin, &cyl.axis);
                if v_min < v_max { Some((v_min, v_max)) } else { Some((0.0, 100.0)) }
            }
            Surface::Cone(cone) => {
                let (v_min, v_max) = compute_axis_v_range(face, &cone.origin, &cone.axis);
                if v_min < v_max { Some((v_min, v_max)) } else { Some((cone.apex_v(), cone.apex_v() + cone.height().min(100.0))) }
            }
            Surface::Revolution(rev) => Some(rev.profile.param_range()),
            Surface::Extrusion(ext) => Some(ext.profile.param_range()),
            _ => Some((0.0, 1.0)),
        }
    } else {
        None
    }
}

/// Compute the v parameter range from a list of 3D boundary points projected
/// onto an axis. Used by partial-tube-face detection in
/// `triangulate_face_with_boundary_and_holes_uv` to determine v_min and v_max
/// before calling `split_boundary_into_rings_with_u`.
///
/// Returns (v_min, v_max). If `points` is empty, returns (0.0, 0.0).
fn compute_axis_v_range_pts(
    points: &[Point3d],
    origin: &Point3d,
    axis: &Direction3d,
) -> (f64, f64) {
    let mut v_min = f64::MAX;
    let mut v_max = f64::MIN;
    for p in points {
        let v = (p.x - origin.x) * axis.x
              + (p.y - origin.y) * axis.y
              + (p.z - origin.z) * axis.z;
        v_min = v_min.min(v);
        v_max = v_max.max(v);
    }
    if v_min > v_max {
        (0.0, 0.0)
    } else {
        (v_min, v_max)
    }
}

/// Compute the v parameter range for axis-based surfaces (Cylinder, Cone).
/// When the face has no edges (e.g., simplified primitives), falls back
/// to surface geometry to estimate the v range.
fn compute_axis_v_range(face: &StagedFace, origin: &Point3d, axis: &Direction3d) -> (f64, f64) {
    let mut v_min = f64::MAX;
    let mut v_max = f64::MIN;

    for edge in &face.edges {
        for i in 0..64 {
            let t = i as f64 / 63.0;
            if let Some(p) = edge.point_at(t) {
                let v = (p.x - origin.x) * axis.x
                      + (p.y - origin.y) * axis.y
                      + (p.z - origin.z) * axis.z;
                v_min = v_min.min(v);
                v_max = v_max.max(v);
            }
        }
    }

    if v_min >= v_max {
        if let Some(ref wire) = face.outer_wire {
            for coedge in &wire.coedges {
                let edge = face.edge_by_id(coedge.edge);
                if let Some(edge) = edge {
                    for i in 0..64 {
                        let t = i as f64 / 63.0;
                        let t_actual = if coedge.forward { t } else { 1.0 - t };
                        if let Some(p) = edge.point_at(t_actual) {
                            let v = (p.x - origin.x) * axis.x
                                  + (p.y - origin.y) * axis.y
                                  + (p.z - origin.z) * axis.z;
                            v_min = v_min.min(v);
                            v_max = v_max.max(v);
                        }
                    }
                }
            }
        }
    }

    if v_min >= v_max {
        // No edges or wire — use surface geometry to estimate v range
        // For a cylinder/cone centered at origin along Z axis, v range
        // corresponds to the height. Use the bounding box of the surface.
        if let Some(ref surface) = face.surface {
            match surface {
                Surface::Cylinder(cyl) => {
                    // For a full cylinder with no edges, use a default height of 1.0
                    let base_pt = cyl.point_at(0.0, 0.0);
                    let top_pt = cyl.point_at(0.0, 1.0);
                    let v_base = (base_pt.x - origin.x) * axis.x
                               + (base_pt.y - origin.y) * axis.y
                               + (base_pt.z - origin.z) * axis.z;
                    let v_top = (top_pt.x - origin.x) * axis.x
                              + (top_pt.y - origin.y) * axis.y
                              + (top_pt.z - origin.z) * axis.z;
                    v_min = v_base.min(v_top);
                    v_max = v_base.max(v_top);
                }
                Surface::Cone(cone) => {
                    let apex_v = cone.apex_v();
                    let base_pt = cone.point_at(0.0, 0.0);
                    let apex_pt = cone.point_at(0.0, apex_v);
                    let v_base = (base_pt.x - origin.x) * axis.x
                               + (base_pt.y - origin.y) * axis.y
                               + (base_pt.z - origin.z) * axis.z;
                    let v_apex = (apex_pt.x - origin.x) * axis.x
                               + (apex_pt.y - origin.y) * axis.y
                               + (apex_pt.z - origin.z) * axis.z;
                    v_min = v_base.min(v_apex);
                    v_max = v_base.max(v_apex);
                }
                _ => {
                    return (0.0, 1.0);
                }
            }
        } else {
            return (0.0, 1.0);
        }
    }

    let margin = (v_max - v_min) * 0.001;
    (v_min - margin, v_max + margin)
}

/// Compute the v (extrusion) parameter range for an extrusion surface.
fn compute_extrusion_v_range(face: &StagedFace, ext: &draper_geometry::ExtrusionSurface) -> (f64, f64) {
    let mut v_min = f64::MAX;
    let mut v_max = f64::MIN;

    for edge in &face.edges {
        for i in 0..64 {
            let t = i as f64 / 63.0;
            if let Some(p) = edge.point_at(t) {
                let origin = ext.profile.point_at(0.0);
                let v = (p.x - origin.x) * ext.direction.x
                      + (p.y - origin.y) * ext.direction.y
                      + (p.z - origin.z) * ext.direction.z;
                v_min = v_min.min(v);
                v_max = v_max.max(v);
            }
        }
    }

    if v_min >= v_max {
        if let Some(ref wire) = face.outer_wire {
            for coedge in &wire.coedges {
                let edge = face.edge_by_id(coedge.edge);
                if let Some(edge) = edge {
                    for i in 0..64 {
                        let t = i as f64 / 63.0;
                        let t_actual = if coedge.forward { t } else { 1.0 - t };
                        if let Some(p) = edge.point_at(t_actual) {
                            let origin = ext.profile.point_at(0.0);
                            let v = (p.x - origin.x) * ext.direction.x
                                  + (p.y - origin.y) * ext.direction.y
                                  + (p.z - origin.z) * ext.direction.z;
                            v_min = v_min.min(v);
                            v_max = v_max.max(v);
                        }
                    }
                }
            }
        }
    }

    if v_min >= v_max { (0.0, 1.0) } else {
        let margin = (v_max - v_min) * 0.001;
        (v_min - margin, v_max + margin)
    }
}

// ============================================================
// Boundary ring snapping for curved surfaces
// ============================================================

/// Snap boundary ring vertices of a curved surface mesh to edge curve samples.
/// This is a generic helper that works for any axis-based surface (cylinder, cone).
fn snap_boundary_rings(
    mesh: &mut TriangleMesh,
    boundary_3d: &[Point3d],
    surface: &Surface,
    n_u: usize,
    n_v: usize,
    u_start: f64,
    u_end: f64,
    v_min: f64,
    v_max: f64,
    full_circle: bool,
) {
    // For each boundary ring (top and bottom rows), find edge curve points
    // at the corresponding v values and snap grid vertices to them
    for (row_j, target_v) in [(0, v_min), (n_v - 1, v_max)] {
        let v_tol = (v_max - v_min) * 0.01 + 1e-6;

        // Collect boundary points near this v value
        let mut ring_pts: Vec<(f64, Point3d)> = Vec::new();
        for p in boundary_3d {
            if let Some((u, v)) = surface.project_point_opt(p) {
                if (v - target_v).abs() < v_tol {
                    ring_pts.push((u, *p));
                }
            }
        }

        if ring_pts.is_empty() {
            continue;
        }

        // For each grid vertex in this row, find the closest boundary point
        let offset = row_j * n_u;
        for i in 0..n_u {
            let u = u_start + (u_end - u_start) * i as f64 / n_u as f64;
            let mut best_dist = f64::MAX;
            let mut best_pt = None;
            for (ru, rp) in &ring_pts {
                let du = if full_circle {
                    let diff = (u - ru).abs();
                    diff.min(2.0 * PI - diff)
                } else {
                    (u - ru).abs()
                };
                if du < best_dist {
                    best_dist = du;
                    best_pt = Some(*rp);
                }
            }
            // Only snap if the boundary point is very close in angle
            let angle_tol = (u_end - u_start) / n_u as f64 * 0.5;
            if best_dist < angle_tol {
                if let Some(pt) = best_pt {
                    mesh.vertices[offset + i] = pt;
                }
            }
        }
    }
}

/// Remove consecutive duplicate points within a tolerance, and also check
/// that the last point is not coincident with the first (for closed loops).
fn deduplicate_points_3d(points: &[Point3d], tolerance: f64) -> Vec<Point3d> {
    if points.is_empty() {
        return Vec::new();
    }

    let tol_sq = tolerance * tolerance;
    let mut unique = vec![points[0]];
    for p in &points[1..] {
        if let Some(last) = unique.last() {
            let dx = p.x - last.x;
            let dy = p.y - last.y;
            let dz = p.z - last.z;
            if dx * dx + dy * dy + dz * dz > tol_sq {
                unique.push(*p);
            }
        }
    }
    // Also check last vs first (closed loop)
    if unique.len() > 1 {
        let first = unique[0];
        if let Some(last) = unique.last() {
            let dx = first.x - last.x;
            let dy = first.y - last.y;
            let dz = first.z - last.z;
            if dx * dx + dy * dy + dz * dz <= tol_sq {
                unique.pop();
            }
        }
    }
    unique
}

// ============================================================
// Ear clipping triangulation
// ============================================================

/// Ear clipping triangulation of a 2D polygon.
/// Returns triangle indices into the original point array.
/// Produces N-2 triangles for a simple polygon with N vertices (minimum for convex).
pub fn ear_clip(points: &[Point2d]) -> Vec<[u32; 3]> {
    let n = points.len();
    if n < 3 {
        return vec![];
    }
    if n == 3 {
        return vec![[0, 1, 2]];
    }

    // Determine winding order
    let mut signed_area = 0.0;
    for i in 0..n {
        let j = (i + 1) % n;
        signed_area += points[i].u * points[j].v - points[j].u * points[i].v;
    }
    let ccw = signed_area > 0.0;

    let mut indices: Vec<u32> = (0..n as u32).collect();
    let mut triangles = Vec::new();

    let mut attempts = 0;
    let max_attempts = n * n;

    while indices.len() > 3 && attempts < max_attempts {
        attempts += 1;
        let len = indices.len();
        let mut found_ear = false;

        for i in 0..len {
            let i_prev = if i == 0 { len - 1 } else { i - 1 };
            let i_next = (i + 1) % len;

            let a = indices[i_prev];
            let b = indices[i];
            let c = indices[i_next];

            let pa = &points[a as usize];
            let pb = &points[b as usize];
            let pc = &points[c as usize];

            let cross = (pb.u - pa.u) * (pc.v - pa.v) - (pb.v - pa.v) * (pc.u - pa.u);
            let is_convex = if ccw { cross > 0.0 } else { cross < 0.0 };

            if !is_convex {
                continue;
            }

            let mut is_ear = true;
            for j in 0..len {
                if j == i_prev || j == i || j == i_next {
                    continue;
                }
                let p = &points[indices[j] as usize];
                if point_in_triangle(pa, pb, pc, p) {
                    is_ear = false;
                    break;
                }
            }

            if is_ear {
                triangles.push([a, b, c]);
                indices.remove(i);
                found_ear = true;
                break;
            }
        }

        if !found_ear {
            // Degenerate polygon remainder. The legacy fallback is a fan
            // from indices[0]; on thin strip domains (drill HM f105 wall /
            // HOUSING f224 — Plane×Nurbs fold families (105,113):52,
            // (224,247):47, (57,58):33, (49,178):37) the sparse
            // longitudinal chains are collinear (cross == 0 is not > 0, so
            // they are never ears) and the fan chords span the WHOLE strip,
            // folding 180° against the neighbor face's rim rows in 3D.
            // session-76: try a monotone strip zipper over the remainder
            // first; on any shape/verification rejection fall back to the
            // legacy fan bit-exactly. Kill-switch: DRAPPER_DEGEN_FAN_ZIPPER=0.
            let legacy_fan = || -> Vec<[u32; 3]> {
                (1..indices.len() - 1)
                    .map(|i| [indices[0], indices[i], indices[i + 1]])
                    .collect()
            };
            let ztris = if std::env::var("DRAPPER_DEGEN_FAN_ZIPPER")
                .map(|v| v == "0")
                .unwrap_or(false)
            {
                None
            } else {
                degen_strip_zipper(&indices, points)
            };
            if let Some(ztris) = ztris {
                log::debug!(
                    "ear_clip degenerate remainder: monotone strip zipper accepted ({} verts, {} tris)",
                    indices.len(),
                    ztris.len()
                );
                triangles.extend(ztris);
                indices.clear();
                break;
            }
            // Degenerate polygon — fan triangulate as fallback
            triangles.extend(legacy_fan());
            break;
        }
    }

    if indices.len() == 3 {
        triangles.push([indices[0], indices[1], indices[2]]);
    }

    triangles
}

/// session-76: thin-strip gate for planar domains (converter planar path).
///
/// ear_clip's greedy first-ear loop fans a corner vertex across a thin
/// strip domain (drill HM f105 wall, HOUSING f224 — Plane×Nurbs fold
/// families (105,113):52 / (224,247):47 / (57,58) / (49,178)); earcutr's
/// hole-bridge path is not used for hole-less planar faces. This gate
/// accepts ONLY hole-less domains that are BOTH:
///   * thin — |area| / (semi-perimeter)² < THIN_STRIP_MAX_THINNESS
///     (a rectangle qualifies from ~5:1 aspect; the drill walls sit at
///     ~0.02, an order of magnitude below the gate), and
///   * monotone — both PCA-axis chains between the extreme projections
///     are monotone (verified inside `degen_strip_zipper`, which then
///     emits an intersection-free zipper and re-verifies coverage,
///     m−2 count, total area, and single-sign orientation).
/// Any rejection returns `None` and the caller falls through to the
/// legacy convex-fan / ear_clip / earcutr chain bit-exactly.
///
/// session-78 STATUS: **default ON** (kill-switch:
/// `DRAPPER_THIN_STRIP_ZIPPER=0`). The s76 twin-fan unmasking (+18 REAL:
/// (215,216) 5→18, (117,134) 0→7, (216,233) 1→7, (26,31) 2→7) is now
/// closed on the Nurbs side by the session-78 SAIL_BAND: the f215/f224
/// sails with dropped interior lattices are rebuilt as structural 4-sided
/// band lattices (see nurbs_sail_band_strip), so the Plane zipper no
/// longer unmasks a garbage neighbor. Measured s78 (SAIL on): TSZ off →
/// drill REAL 1052, TSZ on → 1034 (−18); corpus: Z/as1/comp/transmission
/// unchanged, brick_thin_round 13→14 (+1, the known s76 sliver). Net
/// −17 → default ON per the s77 plan item 2.
pub fn thin_strip_zipper(points: &[Point2d]) -> Option<Vec<[u32; 3]>> {
    const THIN_STRIP_MAX_THINNESS: f64 = 0.12;
    let m = points.len();
    if m < 6 {
        return None;
    }
    // session-78: default ON — kill-switch only (see the doc comment
    // above; the s76 unmasking is closed by the SAIL_BAND on the twin
    // Nurbs side).
    if std::env::var("DRAPPER_THIN_STRIP_ZIPPER").as_deref() == Ok("0") {
        return None;
    }
    // thinness gate: |area| / (semi-perimeter)^2
    let mut area2 = 0.0_f64;
    let mut perim = 0.0_f64;
    for i in 0..m {
        let j = (i + 1) % m;
        let (p0, p1) = (&points[i], &points[j]);
        area2 += p0.u * p1.v - p1.u * p0.v;
        perim += ((p1.u - p0.u).powi(2) + (p1.v - p0.v).powi(2)).sqrt();
    }
    let semi = perim * 0.5;
    if !(semi > 0.0) || !semi.is_finite() {
        return None;
    }
    let thinness = (area2.abs() * 0.5) / (semi * semi);
    if !(thinness < THIN_STRIP_MAX_THINNESS) {
        return None;
    }
    let indices: Vec<u32> = (0..m as u32).collect();
    let r = degen_strip_zipper(&indices, points);
    if r.is_none() && std::env::var("DRAPPER_STRIP_DEBUG").is_ok() {
        eprintln!(
            "STRIP reject [{}] monotone-zipper stage failed (m={}, thinness={:.4})",
            crate::parametric_domain::current_face_label(),
            m,
            thinness
        );
    }
    r
}

/// session-79: planar mega-fan guard for hole-less planar faces.
///
/// `ear_clip`'s greedy first-ear loop chains ears along a convex run and
/// emits a corner fan (the s76 root cause), and the convex fast path
/// fans from vertex 0 — both leave a single pole carrying a large share
/// of the m−2 triangles. On NON-monotone domains (concave strips: drill
/// HM f57/f3/f31, HOUSING f178 — thinness 0.009..0.06 PASSES the s76
/// gate but the PCA chains double back structurally, `STRIP reject …
/// fwd non-monotone at t 3.355→2.155`) the monotone zipper cannot run,
/// so the fan survives. Its needle triangles (pole → distant rim edge)
/// then fold 180° against the G1-tangent fillet/cylinder rim slivers
/// of the neighbor face — the (57,58):43 / (49,178):37 / (3,121):30
/// Plane×Nurbs and (144,145)/(147,148) Plane×Cylinder REAL families,
/// with fold apex heights up to 4.3 (the full plane length).
///
/// The guard re-triangulates such fans through the earcut adapter
/// (earcutr + the s75 `repair_collinear_strips` + `flip_zero_area_ears`
/// — the same battle-tested chain the parametric path uses), and
/// accepts the result ONLY under a full never-worse contract:
///   1. every rim edge (i, (i+1) mod m) present in the new mesh;
///   2. every ring vertex used;
///   3. signed area equals the ring's within 1e-6 relative;
///   4. the new max vertex degree is STRICTLY below the fan's.
/// Any failure keeps the fan bit-exactly. Winding is normalized to the
/// ring's signed-area sign so the caller's `forward` swap applies
/// unchanged.
///
/// Kill-switch: `DRAPPER_PLANAR_FAN_GUARD=0` restores the legacy
/// behavior bit-exactly.
pub fn planar_fan_guard(
    points: &[Point2d],
    tri_indices: &[[u32; 3]],
) -> Option<Vec<[u32; 3]>> {
    if std::env::var("DRAPPER_PLANAR_FAN_GUARD").as_deref() == Ok("0") {
        return None;
    }
    let m = points.len();
    if m < 8 || tri_indices.is_empty() {
        return None;
    }
    // ── fan detection: max vertex degree vs gate ──
    let mut deg = vec![0u32; m];
    let mut fan_tris = 0usize;
    for t in tri_indices {
        fan_tris += 1;
        for &v in t {
            let vi = v as usize;
            if vi < m {
                deg[vi] += 1;
            } else {
                return None; // interior/extra vertices (centroid fan) — skip
            }
        }
    }
    let max_deg = *deg.iter().max()? as usize;
    let gate = std::cmp::max(8, m / 8);
    if max_deg < gate {
        return None; // not a mega-fan — leave the mesh untouched
    }
    // session-79 A/B drill: FULL wheels (deg == m−2: the convex-fan
    // fast path) and total ear_clip fans are TWIN-MASKED — the
    // neighbor's matching fan dedups against them (merge-dedup eats
    // the duplicate triangles, no fold pairs). Replacing them
    // unmasked the neighbors' fans: SLEEVE +53 REAL across ~60 faces
    // (m=58/60/66 wheels), HOUSING (3,12) +7, (85,86) +7 — the s76
    // unmasking, measured again. PARTIAL fans (f57 169/335, f3
    // 312/840, f31 143/335, f178 167/335) carry the real needle debt
    // (fold h up to 4.3 against G1-tangent neighbors). Gate: partial
    // fans only.
    if max_deg as f64 > 0.9 * (m as f64 - 2.0) {
        return None; // full wheel — keep legacy (twin dedup intact)
    }
    // Thin-domain gate: the guard is the CONCAVE complement of the
    // monotone zipper —
    //   thin + monotone     → zipper (s76);
    //   thin + non-monotone → fan guard → earcutr + repairs (s79);
    //   thick               → legacy (GEAR tooth flanks: deg 95..105
    //     of 156, thinness ≥ 0.12 — re-triangulating them measured
    //     GEAR +4 REAL for zero gain).
    // Bound 0.08 (tighter than the zipper's 0.12 — the s79 A/B
    // measured the populations: every WINNING trigger sits at
    // thinness 0.0053..0.0606 (f57/f67/f178 0.056-0.061, f3 0.009,
    // f31/f7 0.005), while the f40/f16 class (m=128, deg=39, zero
    // direct gain, HOUSING (85,86) +7 unmasking) sits at 0.1073.
    // The earcutr re-triangulation quality boundary differs from the
    // zipper's — measured separately.)
    let mut f_area2 = 0.0_f64;
    let mut f_perim = 0.0_f64;
    for i in 0..m {
        let j = (i + 1) % m;
        let (p0, p1) = (&points[i], &points[j]);
        f_area2 += p0.u * p1.v - p1.u * p0.v;
        f_perim +=
            ((p1.u - p0.u).powi(2) + (p1.v - p0.v).powi(2)).sqrt();
    }
    let f_semi = f_perim * 0.5;
    if !(f_semi > 0.0) || !f_semi.is_finite() {
        return None;
    }
    let f_thin = (f_area2.abs() * 0.5) / (f_semi * f_semi);
    if !(f_thin < 0.08) {
        return None; // thick domain — legacy
    }
    let fan_debug = std::env::var("DRAPPER_FAN_DEBUG").is_ok();
    if fan_debug {
        eprintln!(
            "FAN_GUARD trigger [{}] m={} max_deg={} thinness={:.4}",
            crate::parametric_domain::current_face_label(),
            m,
            max_deg,
            f_thin
        );
        // s81 diagnostics: dump the UV ring (and the fan tri indices) so
        // the offline forensics can replay earcutr + the area contract.
        let label: String = crate::parametric_domain::current_face_label()
            .chars()
            .map(|c| if c.is_ascii_alphanumeric() || c == '_' { c } else { '_' })
            .collect();
        let path = format!("/tmp/s81_fanring/{}.txt", label);
        if let Some(dir) = std::path::Path::new(&path).parent() {
            let _ = std::fs::create_dir_all(dir);
        }
        let mut out = String::with_capacity(m * 32);
        out.push_str(&format!(
            "m={} max_deg={} thinness={:.6}\n",
            m, max_deg, f_thin
        ));
        for p in points {
            out.push_str(&format!("p {:.9} {:.9}\n", p.u, p.v));
        }
        for t in tri_indices {
            out.push_str(&format!("t {} {} {}\n", t[0], t[1], t[2]));
        }
        let _ = std::fs::write(&path, out);
    }

    // ── re-triangulate via the earcut adapter (earcutr + repairs) ──
    let mut coords: Vec<f64> = Vec::with_capacity(m * 2);
    for p in points {
        coords.push(p.u);
        coords.push(p.v);
    }
    let flat = crate::earcut_adapter::triangulate_polygon_with_holes(&coords, &[]);
    if flat.len() < 3 || flat.len() % 3 != 0 {
        if fan_debug {
            eprintln!("FAN_GUARD reject [{}] earcut_invalid flat_len={}",
                crate::parametric_domain::current_face_label(), flat.len());
        }
        return None;
    }
    let mut alt: Vec<[u32; 3]> = flat
        .chunks_exact(3)
        .map(|c| [c[0] as u32, c[1] as u32, c[2] as u32])
        .collect();
    if alt.iter().any(|t| t.iter().any(|&v| v as usize >= m)) {
        if fan_debug {
            eprintln!("FAN_GUARD reject [{}] alt_index_oob",
                crate::parametric_domain::current_face_label());
        }
        return None;
    }

    // ── validation 1+2: rim-edge coverage and vertex usage ──
    let mut edge_set: std::collections::HashSet<(u32, u32)> =
        std::collections::HashSet::with_capacity(alt.len() * 3);
    let mut used = vec![false; m];
    for t in &alt {
        for k in 0..3 {
            let a = t[k];
            let b = t[(k + 1) % 3];
            edge_set.insert((a.min(b), a.max(b)));
        }
        for &v in t {
            used[v as usize] = true;
        }
    }
    for i in 0..m {
        let a = i as u32;
        let b = ((i + 1) % m) as u32;
        if !edge_set.contains(&(a.min(b), a.max(b))) {
            if fan_debug {
                eprintln!("FAN_GUARD reject [{}] rim_edge_missing i={}",
                    crate::parametric_domain::current_face_label(), i);
            }
            return None; // a rim edge went missing — watertightness risk
        }
        if !used[i] {
            if fan_debug {
                eprintln!("FAN_GUARD reject [{}] vertex_unused i={}",
                    crate::parametric_domain::current_face_label(), i);
            }
            return None; // a ring vertex dropped — weld-compat risk
        }
    }

    // ── validation 3: signed area (ring vs alt) ──
    let area2 = |tr: &[[u32; 3]]| -> f64 {
        let mut s = 0.0_f64;
        for t in tr {
            let (a, b, c) = (
                &points[t[0] as usize],
                &points[t[1] as usize],
                &points[t[2] as usize],
            );
            s += (b.u - a.u) * (c.v - a.v) - (b.v - a.v) * (c.u - a.u);
        }
        s
    };
    let mut ring_area2 = 0.0_f64;
    for i in 0..m {
        let j = (i + 1) % m;
        ring_area2 +=
            points[i].u * points[j].v - points[j].u * points[i].v;
    }
    let mut alt_area2 = area2(&alt);
    if ring_area2 == 0.0 || !ring_area2.is_finite() {
        return None;
    }
    // winding normalization: the alt triangles must carry the ring's
    // orientation so the caller's forward swap applies unchanged.
    if alt_area2 * ring_area2 < 0.0 {
        for t in alt.iter_mut() {
            t.swap(1, 2);
        }
        alt_area2 = area2(&alt);
    }
    let rel = ((alt_area2 - ring_area2).abs())
        / ring_area2.abs().max(1e-30);
    if !(rel <= 1e-6) {
        if fan_debug {
            eprintln!("FAN_GUARD reject [{}] area_rel={:.3e}",
                crate::parametric_domain::current_face_label(), rel);
        }
        return None;
    }

    // ── validation 4: strictly lower max degree ──
    let mut adeg = vec![0u32; m];
    for t in &alt {
        for &v in t {
            adeg[v as usize] += 1;
        }
    }
    let mut alt_max = *adeg.iter().max()? as usize;
    if alt_max >= max_deg {
        // ── s87: DEGREE SHAVING ─────────────────────────────────
        // The earcut alt on thin domains can come out ONE degree
        // worse than the fan at a single wheel vertex (HOUSING f3:
        // alt 108 at v* vs fan 107 — while the second-highest alt
        // degree is 53; the mirror twin HM f3 accepts the SAME alt
        // because its fan is looser, 158/179). The alt mesh is the
        // better triangulation (HM post-weld f3 debt = 5 REAL vs
        // the fan's 29 on HOUSING) — reject-by-one-degree throws
        // that away. Shaving: local convex edge flips on INTERIOR
        // edges incident to v* only — each flip removes one v*-tri
        // and preserves the area EXACTLY (convex quad re-split),
        // rim coverage (never touches rim edges) and vertex usage
        // (removes no vertex); replacement winding is oriented to
        // the partner's stored sign (the s81 flip_zero_area_ears
        // lesson — never assume, orient). Bounded: only the max
        // vertex, at most (alt_max - fan_max + 1) + 2 extra flips,
        // re-validated fully after; any miss = bit-exact legacy
        // fallback. Kill-switch: DRAPPER_FAN_DEG_SHAVE=0.
        if std::env::var("DRAPPER_FAN_DEG_SHAVE").as_deref() == Ok("0") {
            if fan_debug {
                eprintln!("FAN_GUARD reject [{}] alt_deg_not_lower alt_max={} fan_max={} (shave off)",
                    crate::parametric_domain::current_face_label(), alt_max, max_deg);
            }
            return None;
        }
        let need = alt_max - max_deg + 1; // flips to get strictly below
        if need > 8 {
            if fan_debug {
                eprintln!("FAN_GUARD reject [{}] alt_deg_not_lower alt_max={} fan_max={} (gap too wide)",
                    crate::parametric_domain::current_face_label(), alt_max, max_deg);
            }
            return None;
        }
        let v_star = adeg.iter().copied().position(|d| d as usize == alt_max)?;
        // second-highest degree (excluding v_star): shaving v* alone
        // cannot help if another vertex already sits at >= fan_max
        let second = adeg
            .iter()
            .enumerate()
            .filter(|(i, _)| *i != v_star)
            .map(|(_, d)| *d as usize)
            .max()
            .unwrap_or(0);
        if second >= max_deg {
            if fan_debug {
                eprintln!("FAN_GUARD reject [{}] alt_deg_not_lower alt_max={} second={} fan_max={} (multi-vertex)",
                    crate::parametric_domain::current_face_label(), alt_max, second, max_deg);
            }
            return None;
        }
        // live interior-edge map (edges shared by exactly 2 tris)
        let mut edge_tris: std::collections::HashMap<(u32, u32), Vec<usize>> =
            std::collections::HashMap::with_capacity(alt.len() * 3);
        for (ti, t) in alt.iter().enumerate() {
            for k in 0..3 {
                let a = t[k];
                let b = t[(k + 1) % 3];
                if a != b {
                    edge_tris.entry((a.min(b), a.max(b))).or_default().push(ti);
                }
            }
        }
        let is_rim = |a: u32, b: u32| -> bool {
            let (lo, hi) = (a.min(b), a.max(b));
            hi == lo + 1 || (lo == 0 && hi == m as u32 - 1)
        };
        let cr = |o: (f64, f64), a: (f64, f64), b: (f64, f64)| -> f64 {
            (a.0 - o.0) * (b.1 - o.1) - (a.1 - o.1) * (b.0 - o.0)
        };
        let pt = |i: u32| -> (f64, f64) {
            let p = &points[i as usize];
            (p.u, p.v)
        };
        let sign_of = |tri: &[u32; 3]| -> f64 {
            cr(pt(tri[0]), pt(tri[1]), pt(tri[2]))
        };
        let mut flipped = 0usize;
        let mut remaining = need;
        'shave: for _ in 0..(need + 2) {
            if remaining == 0 {
                break;
            }
            // v*-incident interior edges from the CURRENT topology
            // (SORTED — HashMap iteration order is run-random and the
            // first-valid-edge choice must be deterministic)
            let mut star: Vec<((u32, u32), usize, usize)> = edge_tris
                .iter()
                .filter(|(e, tis)| {
                    tis.len() == 2
                        && (e.0 as usize == v_star || e.1 as usize == v_star)
                        && !is_rim(e.0, e.1)
                })
                .map(|(e, tis)| (*e, tis[0], tis[1]))
                .collect();
            star.sort();
            let mut progressed = false;
            for (e, ti1, ti2) in star {
                if remaining == 0 {
                    break 'shave;
                }
                let (a, b) = e;
                let t1 = alt[ti1];
                let t2 = alt[ti2];
                let c = match t1.iter().find(|&&x| x != a && x != b) {
                    Some(&x) => x,
                    None => continue,
                };
                let d = match t2.iter().find(|&&x| x != a && x != b) {
                    Some(&x) => x,
                    None => continue,
                };
                // the flip edge (c,d) must not already exist (a
                // duplicate would create a 4-tri non-manifold edge)
                if edge_tris
                    .get(&(c.min(d), c.max(d)))
                    .map(|v| !v.is_empty())
                    .unwrap_or(false)
                {
                    continue;
                }
                // strictly convex quad (both diagonals' apexes on
                // opposite sides)
                let (pa, pb, pc, pd) = (pt(a), pt(b), pt(c), pt(d));
                let s1 = cr(pa, pc, pd);
                let s2 = cr(pb, pc, pd);
                let s3 = cr(pc, pa, pb);
                let s4 = cr(pd, pa, pb);
                let eps = 1e-12;
                if !(s1 * s2 < -eps && s3 * s4 < -eps) {
                    continue;
                }
                // replacements oriented to EACH partner's stored sign
                // (s81 lesson: never assume, orient)
                let mut n1 = [c, a, d];
                let mut n2 = [c, d, b];
                let (w1, w2) = (sign_of(&t1), sign_of(&t2));
                if sign_of(&n1) * w1 < 0.0 {
                    n1.swap(1, 2);
                }
                if sign_of(&n2) * w2 < 0.0 {
                    n2.swap(1, 2);
                }
                if sign_of(&n1).abs() < 1e-18
                    || sign_of(&n2).abs() < 1e-18
                    || sign_of(&n1) * w1 <= 0.0
                    || sign_of(&n2) * w2 <= 0.0
                {
                    continue; // degenerate / sign-mismatched replacement
                }
                // the +1 apexes must stay strictly below fan_max
                if adeg[c as usize] as usize + 1 >= max_deg
                    || adeg[d as usize] as usize + 1 >= max_deg
                {
                    continue;
                }
                // apply: replace t1/t2 with n1/n2, update edge map
                alt[ti1] = n1;
                alt[ti2] = n2;
                for t in [&t1, &t2] {
                    for k in 0..3 {
                        let x = t[k];
                        let y = t[(k + 1) % 3];
                        if x != y {
                            if let Some(v) = edge_tris.get_mut(&(x.min(y), x.max(y))) {
                                v.retain(|&ti| ti != ti1 && ti != ti2);
                            }
                        }
                        adeg[x as usize] -= 1;
                    }
                }
                for (t, slot) in [(&n1, ti1), (&n2, ti2)] {
                    for k in 0..3 {
                        let x = t[k];
                        let y = t[(k + 1) % 3];
                        if x != y {
                            edge_tris
                                .entry((x.min(y), x.max(y)))
                                .or_default()
                                .push(slot);
                        }
                        adeg[x as usize] += 1;
                    }
                }
                flipped += 1;
                remaining -= 1;
                progressed = true;
                break; // re-scan the star (topology changed)
            }
            if !progressed {
                break; // no flippable v*-edge left — cannot shave further
            }
        }
        // re-validate the shaved mesh COMPLETELY (area, rim, used, deg)
        let mut ok = remaining == 0;
        if ok {
            let a2 = area2(&alt);
            let rel2 = ((a2 - ring_area2).abs()) / ring_area2.abs().max(1e-30);
            ok = rel2 <= 1e-6;
        }
        if ok {
            let mut es: std::collections::HashSet<(u32, u32)> =
                std::collections::HashSet::with_capacity(alt.len() * 3);
            let mut us = vec![false; m];
            for t in &alt {
                for k in 0..3 {
                    let a = t[k];
                    let b = t[(k + 1) % 3];
                    es.insert((a.min(b), a.max(b)));
                }
                for &v in t {
                    us[v as usize] = true;
                }
            }
            for i in 0..m {
                let a = i as u32;
                let b = ((i + 1) % m) as u32;
                let e = (a.min(b), a.max(b));
                if !es.contains(&e) || !us[i] {
                    ok = false;
                    break;
                }
            }
        }
        if ok {
            alt_max = *adeg.iter().max().unwrap_or(&0) as usize;
            ok = alt_max < max_deg;
        }
        if !ok {
            if fan_debug {
                eprintln!("FAN_GUARD reject [{}] alt_deg_not_lower alt_max={} fan_max={} (shave failed)",
                    crate::parametric_domain::current_face_label(), alt_max, max_deg);
            }
            return None;
        }
        if fan_debug {
            eprintln!(
                "FAN_GUARD shaved [{}] {} flips: fan_deg={} alt_deg={} alt_tris={}",
                crate::parametric_domain::current_face_label(),
                flipped,
                max_deg,
                alt_max,
                alt.len()
            );
        }
    }
    if fan_debug {
        eprintln!(
            "FAN_GUARD accepted [{}] m={} fan_deg={} alt_deg={} alt_tris={}",
            crate::parametric_domain::current_face_label(),
            m,
            max_deg,
            alt_max,
            alt.len()
        );
    }
    let _ = fan_tris;
    Some(alt)
}

/// session-76: monotone strip zipper for the degenerate `ear_clip`
/// remainder (no ear found — thin strip domains whose sparse
/// longitudinal vertex chains are collinear).
///
/// Replaces the legacy "fan from indices[0]" fallback, which emits long
/// chord needles across the whole strip (the drill HM/HOUSING
/// Plane×Nurbs large-scale REAL fold families). The zipper:
///
///   1. PCA main axis over the remainder's points;
///   2. split the closed vertex cycle into two chains between the
///      extreme projections (argmin t → argmax t);
///   3. require BOTH chains to be monotone in t (the classic x-monotone
///      polygon — intersection-free zipper diagonals by construction);
///      any violation → `None` (legacy fan);
///   4. merge the chains by advancing the smaller-t head, emitting one
///      triangle per advance (skipping index-degenerate cells at the
///      shared chain ends);
///   5. verify: every remainder vertex used, exactly m−2 triangles,
///      and the total signed area matches the polygon's within a
///      1e-6 relative tolerance; any failure → `None` (legacy fan).
///
/// Triangles are emitted with the same winding as the input cycle.
/// Kill-switch: `DRAPPER_DEGEN_FAN_ZIPPER=0` restores the legacy fan
/// bit-exactly.
fn degen_strip_zipper(indices: &[u32], points: &[Point2d]) -> Option<Vec<[u32; 3]>> {
    let m = indices.len();
    if m < 4 {
        return None;
    }

    // ---- 1. PCA main axis over the remainder's points ----
    let (mut sx, mut sy) = (0.0_f64, 0.0_f64);
    for &ix in indices {
        let p = &points[ix as usize];
        sx += p.u;
        sy += p.v;
    }
    let (cx, cy) = (sx / m as f64, sy / m as f64);
    let (mut cxx, mut cxy, mut cyy) = (0.0_f64, 0.0_f64, 0.0_f64);
    for &ix in indices {
        let dx = points[ix as usize].u - cx;
        let dy = points[ix as usize].v - cy;
        cxx += dx * dx;
        cxy += dx * dy;
        cyy += dy * dy;
    }
    let theta = 0.5 * (2.0 * cxy).atan2(cxx - cyy);
    let (ax, ay) = (theta.cos(), theta.sin());

    // ---- 2. projections and extreme positions ----
    let t: Vec<f64> = indices
        .iter()
        .map(|&ix| {
            let p = &points[ix as usize];
            p.u * ax + p.v * ay
        })
        .collect();
    let mut t_min = f64::INFINITY;
    let mut t_max = f64::NEG_INFINITY;
    let mut pos_min = 0usize;
    let mut pos_max = 0usize;
    for (i, &ti) in t.iter().enumerate() {
        if ti < t_min {
            t_min = ti;
            pos_min = i;
        }
        if ti > t_max {
            t_max = ti;
            pos_max = i;
        }
    }
    if pos_min == pos_max || !(t_max - t_min).is_finite() {
        return None;
    }
    // perpendicular span (scale reference for tolerances)
    let mut perp_min = f64::INFINITY;
    let mut perp_max = f64::NEG_INFINITY;
    for &ix in indices {
        let p = &points[ix as usize];
        let s = -ay * p.u + ax * p.v;
        perp_min = perp_min.min(s);
        perp_max = perp_max.max(s);
    }
    let scale = (t_max - t_min).max(perp_max - perp_min);
    if !(scale > 0.0) || !scale.is_finite() {
        return None;
    }
    if t_max - t_min < 1e-12 * scale {
        return None;
    }

    // ---- 3. two chains along the cycle between the extremes ----
    // forward: pos_min → pos_max (in cycle order); backward: pos_max → pos_min.
    let mut fwd: Vec<usize> = Vec::with_capacity(m);
    let mut bwd: Vec<usize> = Vec::with_capacity(m);
    let mut i = pos_min;
    while {
        fwd.push(i);
        i != pos_max
    } {
        i = (i + 1) % m;
    }
    let mut i = pos_max;
    while {
        bwd.push(i);
        i != pos_min
    } {
        i = (i + 1) % m;
    }
    // Monotonicity: t non-decreasing along fwd; non-increasing along bwd.
    // eps is deliberately loose (1e-3 × t-range): densely-sampled t-flat
    // end caps carry UV sampling noise (drill f57: ~100 backtracks of
    // 1e-5) and rectangular strip noses bend back by ~1e-3 of the range
    // (f57 fwd: 1.283→1.280); genuine chain reversals (the "hump"
    // reject case, and any real overlap) run at ≥1e-2 of the range.
    // The zipper remains protected by the full verification suite
    // (coverage / m−2 / area / single-sign) below.
    let eps = 1e-3 * (t_max - t_min);
    let strip_debug = std::env::var("DRAPPER_STRIP_DEBUG").is_ok();
    let label = if strip_debug {
        crate::parametric_domain::current_face_label()
    } else {
        String::new()
    };
    for w in fwd.windows(2) {
        if t[w[1]] < t[w[0]] - eps {
            if strip_debug {
                eprintln!(
                    "STRIP reject [{}] fwd non-monotone at t {:.5}→{:.5} (eps {:.2e})",
                    label, t[w[0]], t[w[1]], eps
                );
            }
            return None;
        }
    }
    for w in bwd.windows(2) {
        if t[w[1]] > t[w[0]] + eps {
            if strip_debug {
                eprintln!(
                    "STRIP reject [{}] bwd non-monotone at t {:.5}→{:.5} (eps {:.2e})",
                    label, t[w[0]], t[w[1]], eps
                );
            }
            return None;
        }
    }

    // ---- 4. zipper merge ----
    // A: fwd (t ascending, p → q). B: bwd reversed (t ascending, p → q).
    let a: &[usize] = &fwd;
    let b: Vec<usize> = bwd.iter().rev().copied().collect();
    let (la, lb) = (a.len(), b.len());
    if std::env::var("DRAPPER_STRIP_DEBUG").is_ok() {
        if la.min(lb) <= 6 {
            let short_t: Vec<f64> = if lb <= la {
                b.iter().map(|&ix| t[ix]).collect()
            } else {
                a.iter().map(|&ix| t[ix]).collect()
            };
            eprintln!(
                "STRIP chains [{}] m={} la={} lb={} short-chain t=[{}] (t-range {:.4}..{:.4})",
                crate::parametric_domain::current_face_label(),
                m,
                la,
                lb,
                short_t
                    .iter()
                    .map(|x| format!("{:.3}", x))
                    .collect::<Vec<_>>()
                    .join(" "),
                t_min,
                t_max
            );
        } else {
            eprintln!(
                "STRIP chains [{}] m={} la={} lb={}",
                crate::parametric_domain::current_face_label(),
                m,
                la,
                lb
            );
        }
    }
    if la < 2 || lb < 2 {
        return None;
    }
    // session-77: DIGON/LUNE guard. When one PCA chain is just the two
    // shared extremes (no interior points on that side: the domain is an
    // arc + a closing chord), the two-pointer merge takes `take_a` on
    // every step — the short chain's only advance happens after the long
    // chain is exhausted — so the output is a single-apex fan spanning
    // the whole arc. Measured on drill HM f216 (THIN_STRIP_ZIPPER=1):
    // 80 of 85 triangles from one apex, replacing ear_clip's natural
    // two-fan from the arc endpoints and growing (215,216) 5→18 — the
    // verification suite (coverage/m−2/area/single-sign) cannot see it:
    // a fan IS a valid triangulation. Reject when the short side is the
    // 2-pt extremes AND the long side is ≥ 8 pts (the digon aspect);
    // small domains (the L-shape class, e.g. 2:5) keep the s76 zipper —
    // their corner fans are local and measured fine.
    // Kill-switch semantics FLIPPED to opt-in after the s77 measurement
    // matrix: the guard rejects the (2,167)-class walls whose zipper
    // mega-fan is MEASURED GOOD against clean neighbors (SLEEVE f159/
    // f369 vs the lune'd f39/f43: (39,159) 2→0, (43,369) 2→0 — the
    // s76 SLEEVE −30 dies with the guard on: REAL 185→215). The
    // (112,4)-class f216 mega-fan is bad only against garbage sail
    // neighbors — the debt lives in the SAIL side (s78). Opt-in:
    // DRAPPER_DIGON_GUARD=1.
    if (la == 2 || lb == 2)
        && la.max(lb) >= 8
        && std::env::var("DRAPPER_DIGON_GUARD").as_deref() == Ok("1")
    {
        if std::env::var("DRAPPER_STRIP_DEBUG").is_ok() {
            eprintln!(
                "STRIP digon-reject [{}] la={} lb={} — single-apex fan risk, fall back",
                crate::parametric_domain::current_face_label(),
                la,
                lb
            );
        }
        return None;
    }
    let mut tris: Vec<[u32; 3]> = Vec::with_capacity(m - 2);
    let mut used = vec![false; m];
    let mut anchor_a = 0usize;
    let mut anchor_b = 0usize;
    let mut ia = 1usize;
    let mut ib = 1usize;
    while ia < la || ib < lb {
        let take_a = if ia >= la {
            false
        } else if ib >= lb {
            true
        } else {
            t[a[ia]] <= t[b[ib]]
        };
        let (x, y, z) = if take_a {
            let r = (a[anchor_a], a[ia], b[anchor_b]);
            anchor_a = ia;
            ia += 1;
            r
        } else {
            let r = (a[anchor_a], b[ib], b[anchor_b]);
            anchor_b = ib;
            ib += 1;
            r
        };
        if x == y || y == z || x == z {
            continue; // degenerate cell at the shared chain ends
        }
        used[x] = true;
        used[y] = true;
        used[z] = true;
        tris.push([indices[x], indices[y], indices[z]]);
    }

    // ---- 5. verification ----
    let strip_debug = std::env::var("DRAPPER_STRIP_DEBUG").is_ok();
    let zlabel = if strip_debug {
        crate::parametric_domain::current_face_label()
    } else {
        String::new()
    };
    let reject = |reason: String| -> Option<Vec<[u32; 3]>> {
        if strip_debug {
            eprintln!("ZIPPER reject [{}] {}", zlabel, reason);
        }
        None
    };
    // 5a. every remainder vertex must be used.
    if !used.iter().all(|&u| u) {
        return reject(format!(
            "unused vertices (m={m}, tris={})",
            tris.len()
        ));
    }
    // 5b. exactly m−2 triangles.
    if tris.len() != m - 2 {
        return reject(format!("{} tris != m-2 = {}", tris.len(), m - 2));
    }
    // 5c/5d. winding first: if the emitted winding is opposite to the
    //     input cycle's, flip every triangle BEFORE the area check
    //     (otherwise a legitimately-CW input would be rejected).
    let mut poly_area2 = 0.0_f64;
    for k in 0..m {
        let j = (k + 1) % m;
        let (p0, p1) = (
            &points[indices[k] as usize],
            &points[indices[j] as usize],
        );
        poly_area2 += p0.u * p1.v - p1.u * p0.v;
    }
    let tri_area2 = |tri: &[u32; 3]| -> f64 {
        let (p0, p1, p2) = (
            &points[tri[0] as usize],
            &points[tri[1] as usize],
            &points[tri[2] as usize],
        );
        (p1.u - p0.u) * (p2.v - p0.v) - (p1.v - p0.v) * (p2.u - p0.u)
    };
    let mut sum_area2: f64 = tris.iter().map(|t| tri_area2(t)).sum();
    if poly_area2 != 0.0 && sum_area2 != 0.0 && poly_area2.signum() != sum_area2.signum() {
        for tri in tris.iter_mut() {
            tri.swap(1, 2);
        }
        sum_area2 = -sum_area2;
    }
    // 5e. total signed area must match the polygon's signed area.
    let tol = 1e-6 * poly_area2.abs().max(scale * scale) + 1e-12 * scale * scale;
    if (sum_area2 - poly_area2).abs() > tol {
        return reject(format!(
            "area mismatch {:.6e} vs {:.6e} (tol {:.2e})",
            sum_area2, poly_area2, tol
        ));
    }
    // 5f. no triangle may be MEANINGFULLY inverted w.r.t. the polygon's
    //     orientation — a genuinely simple x-monotone polygon triangulates
    //     with every triangle signed like the cycle; an opposite sign
    //     means the chains overlap/interleave (e.g. a "U" shape whose
    //     vertical legs are t-flat and slip past the monotonicity gate).
    //     Noise floor 1e-5·scale²: near-degenerate cells on t-flat end
    //     caps sign-flip on UV sampling noise (f105: |a2| = 1.6e-5 over
    //     scale² = 15.5) without covering meaningful area; real overlaps
    //     produce inversions ≥1e-3·scale² — two orders above this floor.
    let noise = 1e-5 * scale * scale;
    let poly_sign = poly_area2.signum();
    for tri in &tris {
        let a2 = tri_area2(tri);
        if a2.abs() > noise && a2.signum() != poly_sign {
            return reject(format!("inverted triangle ({:.3e})", a2));
        }
    }
    Some(tris)
}

#[cfg(test)]
mod degen_strip_zipper_tests {
    use super::*;

    fn p(u: f64, v: f64) -> Point2d {
        Point2d::new(u, v)
    }

    fn cycle_area2(pts: &[Point2d]) -> f64 {
        let n = pts.len();
        let mut a = 0.0;
        for i in 0..n {
            let j = (i + 1) % n;
            a += pts[i].u * pts[j].v - pts[j].u * pts[i].v;
        }
        a
    }

    fn tri_area2(pts: &[Point2d], tri: &[u32; 3]) -> f64 {
        let (p0, p1, p2) = (
            &pts[tri[0] as usize],
            &pts[tri[1] as usize],
            &pts[tri[2] as usize],
        );
        (p1.u - p0.u) * (p2.v - p0.v) - (p1.v - p0.v) * (p2.u - p0.u)
    }

    /// drill-HM-f105-like sickle strip: a thin crescent whose two chains
    /// both bow the same way (banana), the shape that drives ear_clip into
    /// its degenerate fan fallback.
    fn sickle() -> Vec<Point2d> {
        vec![
            p(0.0, 0.0),
            p(0.5, -0.02),
            p(1.0, -0.04),
            p(1.5, -0.02),
            p(2.0, 0.0),
            p(2.0, 0.4),
            p(1.5, 0.36),
            p(1.0, 0.34),
            p(0.5, 0.36),
            p(0.0, 0.4),
        ]
    }

    #[test]
    fn degen_strip_zipper_sickle_strip_full_coverage() {
        let pts = sickle();
        let m = pts.len();
        let indices: Vec<u32> = (0..m as u32).collect();
        let tris = degen_strip_zipper(&indices, &pts)
            .expect("sickle strip should zipper-triangulate");
        assert_eq!(tris.len(), m - 2, "expected exactly m-2 triangles");
        let mut used = vec![false; m];
        for t in &tris {
            for &ix in t {
                used[ix as usize] = true;
            }
        }
        assert!(used.iter().all(|&u| u), "every vertex must be used");
        let poly = cycle_area2(&pts);
        let sum: f64 = tris.iter().map(|t| tri_area2(&pts, t)).sum();
        assert!(
            (sum - poly).abs() < 1e-9 * poly.abs().max(1.0),
            "area mismatch: sum={sum:.6e} poly={poly:.6e}"
        );
        // every non-noise triangle signed like the cycle (CCW here)
        for t in &tris {
            let a2 = tri_area2(&pts, t);
            assert!(a2 >= -1e-12, "inverted triangle {t:?} a2={a2:.3e}");
        }
    }

    #[test]
    fn degen_strip_zipper_cw_input_keeps_winding() {
        let mut pts = sickle();
        pts.reverse(); // CW cycle now
        let m = pts.len();
        let indices: Vec<u32> = (0..m as u32).collect();
        let tris = degen_strip_zipper(&indices, &pts)
            .expect("CW sickle should also zipper-triangulate");
        let poly = cycle_area2(&pts);
        assert!(poly < 0.0, "reversed cycle must be CW");
        let sum: f64 = tris.iter().map(|t| tri_area2(&pts, t)).sum();
        assert!(
            (sum - poly).abs() < 1e-9 * poly.abs().max(1.0),
            "area mismatch: sum={sum:.6e} poly={poly:.6e}"
        );
        for t in &tris {
            let a2 = tri_area2(&pts, t);
            assert!(a2 <= 1e-12, "inverted triangle {t:?} a2={a2:.3e}");
        }
    }

    #[test]
    fn degen_strip_zipper_l_shape_x_monotone() {
        // L whose long base edge is the t-min→t-max chain: x-monotone,
        // must zipper cleanly.
        let pts = vec![
            p(0.0, 0.0),
            p(4.0, 0.0),
            p(4.0, 0.2),
            p(1.0, 0.2),
            p(1.0, 1.0),
            p(0.0, 1.0),
        ];
        let m = pts.len();
        let indices: Vec<u32> = (0..m as u32).collect();
        let tris = degen_strip_zipper(&indices, &pts).expect("L is x-monotone");
        assert_eq!(tris.len(), m - 2);
        let poly = cycle_area2(&pts);
        let sum: f64 = tris.iter().map(|t| tri_area2(&pts, t)).sum();
        assert!((sum - poly).abs() < 1e-9 * poly.abs().max(1.0));
    }

    #[test]
    fn degen_strip_zipper_rejects_backtracking_chain() {
        // upper chain backtracks along the main axis (t goes 5,3,4,0):
        // not monotone → None → legacy fan.
        let pts = vec![
            p(0.0, 0.0),
            p(5.0, 0.0),
            p(5.0, 1.0),
            p(3.0, 2.0),
            p(4.0, 3.0),
            p(0.0, 3.0),
        ];
        let indices: Vec<u32> = (0..pts.len() as u32).collect();
        assert!(degen_strip_zipper(&indices, &pts).is_none());
    }

    #[test]
    fn degen_strip_zipper_fully_collinear_is_never_worse_than_fan() {
        // zero-width degenerate remainder: the second chain is the single
        // closing edge, so the zipper degenerates to a fan from p over
        // the first chain — the same m-2 zero-area triangles the legacy
        // fan produced. Accept either that or None; demand full vertex
        // coverage and a zero total area either way.
        let pts = vec![p(0.0, 0.0), p(1.0, 0.0), p(2.0, 0.0), p(3.0, 0.0)];
        let m = pts.len();
        let indices: Vec<u32> = (0..m as u32).collect();
        if let Some(tris) = degen_strip_zipper(&indices, &pts) {
            assert_eq!(tris.len(), m - 2);
            let mut used = vec![false; m];
            for t in &tris {
                for &ix in t {
                    used[ix as usize] = true;
                }
            }
            assert!(used.iter().all(|&u| u));
            let sum: f64 = tris.iter().map(|t| tri_area2(&pts, t)).sum();
            assert!(sum.abs() < 1e-12, "collinear cycle must have zero area");
        }
    }

    #[test]
    fn ear_clip_fully_collinear_still_returns_m2() {
        // the degenerate fallback path must keep producing a fan (or a
        // zipper) — never zero triangles, never a panic.
        let pts = vec![p(0.0, 0.0), p(1.0, 0.0), p(2.0, 0.0), p(3.0, 0.0)];
        let tris = ear_clip(&pts);
        assert_eq!(tris.len(), 2, "m-2 fan triangles on collinear input");
    }

    // ── session-79: planar_fan_guard ─────────────────────────────

    fn max_degree(tris: &[[u32; 3]], m: usize) -> usize {
        let mut deg = vec![0usize; m];
        for t in tris {
            for &v in t {
                deg[v as usize] += 1;
            }
        }
        *deg.iter().max().unwrap()
    }

    /// A long concave strip (an L-bend — the f57/f178 class shape:
    /// monotone zipper structurally rejects it, ear_clip fans the
    /// corner). The guard must replace the fan with a lower-degree
    /// mesh that keeps every rim edge.
    #[test]
    fn planar_fan_guard_replaces_concave_corner_fan() {
        // L-shaped strip: long horizontal bar + a downward leg, densely
        // sampled along all edges (like fillet-foot sampled rims).
        let mut pts: Vec<Point2d> = Vec::new();
        // outer walk CCW: (0,0) → (10,0) → (10,1) → (1,1) → (1,3) → (0,3)
        let corner_runs: [(f64, f64); 5] = [
            (10.0, 0.0),
            (10.0, 1.0),
            (1.0, 1.0),
            (1.0, 3.0),
            (0.0, 3.0),
        ];
        let mut cur = p(0.0, 0.0);
        pts.push(cur);
        for &(tx, ty) in &corner_runs {
            let steps = 12;
            for s in 1..=steps {
                let f = s as f64 / steps as f64;
                pts.push(p(
                    cur.u + (tx - cur.u) * f,
                    cur.v + (ty - cur.v) * f,
                ));
            }
            cur = p(tx, ty);
        }
        let m = pts.len();
        assert!(m >= 8);

        let fan = ear_clip(&pts);
        assert!(!fan.is_empty());
        let fan_deg = max_degree(&fan, m);

        let alt = planar_fan_guard(&pts, &fan);
        if fan_deg >= std::cmp::max(8, m / 8)
            && (fan_deg as f64) <= 0.9 * (m as f64 - 2.0)
        {
            // a partial mega-fan MUST be improved (never-worse contract)
            let alt = alt.expect("guard must accept a mega-fan case");
            let alt_deg = max_degree(&alt, m);
            assert!(
                alt_deg < fan_deg,
                "alt max degree {} must drop below fan's {}",
                alt_deg,
                fan_deg
            );
            // every rim edge present exactly once
            let mut edges = std::collections::HashSet::new();
            for t in &alt {
                for k in 0..3 {
                    let a = t[k];
                    let b = t[(k + 1) % 3];
                    edges.insert((a.min(b), a.max(b)));
                }
            }
            for i in 0..m {
                let a = i as u32;
                let b = ((i + 1) % m) as u32;
                assert!(
                    edges.contains(&(a.min(b), a.max(b))),
                    "rim edge {} missing",
                    i
                );
            }
        } else {
            // not a mega-fan → guard must leave it alone
            assert!(alt.is_none());
        }
    }

    /// A clean mesh (max degree 3) must never be touched.
    #[test]
    fn planar_fan_guard_leaves_clean_mesh_alone() {
        let pts = vec![
            p(0.0, 0.0), p(2.0, 0.0), p(4.0, 0.0), p(4.0, 2.0),
            p(3.0, 3.0), p(1.0, 3.0), p(0.0, 2.0), p(0.0, 1.0),
        ];
        let clean: Vec<[u32; 3]> = vec![
            [0, 1, 7], [1, 2, 7], [2, 4, 7], [2, 3, 4], [4, 6, 7], [4, 5, 6],
        ];
        assert_eq!(max_degree(&clean, 8), 4);
        assert!(planar_fan_guard(&pts, &clean).is_none());
    }

    /// A FULL convex wheel (the f12/SLEEVE class: deg == m−2) is
    /// twin-masked against the neighbor's matching fan — the s79 A/B
    /// measured that replacing it unmasked the neighbors (SLEEVE +53
    /// REAL). The guard must leave full wheels alone.
    #[test]
    fn planar_fan_guard_leaves_full_wheel_alone() {
        let mut pts: Vec<Point2d> = Vec::new();
        let n = 58;
        for i in 0..n {
            let a = i as f64 * 2.0 * std::f64::consts::PI / n as f64;
            pts.push(p(5.0 + 4.0 * a.cos(), 1.0 * a.sin()));
        }
        let m = pts.len();
        let wheel: Vec<[u32; 3]> =
            (1..m as u32 - 1).map(|i| [0, i, i + 1]).collect();
        assert_eq!(max_degree(&wheel, m), m - 2);
        assert!(planar_fan_guard(&pts, &wheel).is_none());
    }

    /// A PARTIAL mega-fan (deg ≈ 50% of m−2 — the f57/f178/f3 class)
    /// must be replaced by a strictly lower-degree mesh with every rim
    /// edge kept and the area preserved.
    #[test]
    fn planar_fan_guard_replaces_partial_fan() {
        // concave L-strip, densely sampled (the f57-like domain)
        let mut pts: Vec<Point2d> = Vec::new();
        let corner_runs: [(f64, f64); 5] = [
            (10.0, 0.0),
            (10.0, 1.0),
            (1.0, 1.0),
            (1.0, 3.0),
            (0.0, 3.0),
        ];
        let mut cur = p(0.0, 0.0);
        pts.push(cur);
        for &(tx, ty) in &corner_runs {
            let steps = 14;
            for s in 1..=steps {
                let f = s as f64 / steps as f64;
                pts.push(p(cur.u + (tx - cur.u) * f, cur.v + (ty - cur.v) * f));
            }
            cur = p(tx, ty);
        }
        let m = pts.len();
        let fan = ear_clip(&pts);
        assert!(!fan.is_empty());
        let deg = max_degree(&fan, m);
        if deg >= std::cmp::max(8, m / 8)
            && (deg as f64) <= 0.9 * (m as f64 - 2.0)
        {
            // partial mega-fan → must be replaced
            let alt = planar_fan_guard(&pts, &fan)
                .expect("partial mega-fan must be replaced");
            assert!(max_degree(&alt, m) < deg);
            let ring_a = cycle_area2(&pts);
            let tri_sum: f64 =
                alt.iter().map(|t| tri_area2(&pts, t)).sum();
            assert!((tri_sum - ring_a).abs() < 1e-6 * ring_a.abs());
        }
    }

    /// s87: DEGREE SHAVING — when the earcut alt comes out ONE (or a
    /// few) degrees WORSE than the fan at a single wheel vertex (the
    /// HOUSING f3 class: alt 108 vs fan 107, second-highest 53 — the
    /// mirror twin HM f3 accepts the SAME alt because its fan is
    /// looser), the guard must shave the alt below the fan degree via
    /// local convex interior-edge flips at v* instead of rejecting.
    /// The shaved mesh must satisfy the FULL contract: strictly lower
    /// max degree, every rim edge, every vertex used, area preserved
    /// (exactly — convex quad re-splits), and the kill-switch
    /// DRAPPER_FAN_DEG_SHAVE=0 restores the strict reject.
    #[test]
    fn planar_fan_guard_degree_shaving() {
        // thin convex strip: bottom on a downward-bulging arc (the
        // strictly-convex quads the flips need), top flat. earcut's
        // alt on this ring has max degree 17 at v0 (measured via
        // earcut_replay); the hand-built partial wheel fan below has
        // degree 16 → the guard must enter the shaving branch and
        // flip 2 spokes to reach 15 < 16.
        let mut pts: Vec<Point2d> = Vec::new();
        let n_bot = 28;
        let n_top = 14;
        for i in 0..n_bot {
            let t = i as f64 / (n_bot - 1) as f64;
            pts.push(p(
                10.0 * t,
                -0.12 * (std::f64::consts::PI * t).sin(),
            ));
        }
        for i in 0..n_top {
            let t = 1.0 - i as f64 / (n_top - 1) as f64;
            pts.push(p(9.0 * t + 0.5, 0.8));
        }
        let m = pts.len();
        assert_eq!(m, 42);
        // partial wheel at v0, degree 16 (within the trigger window:
        // >= max(8, m/8) and <= 0.9*(m-2))
        let fan: Vec<[u32; 3]> = (1..=16u32)
            .map(|i| [0, i, i + 1])
            .collect();
        assert_eq!(max_degree(&fan, m), 16);
        let alt = planar_fan_guard(&pts, &fan)
            .expect("shaving must bring the alt under the fan degree");
        let alt_deg = max_degree(&alt, m);
        assert!(alt_deg < 16, "shaved alt max degree {} not < 16", alt_deg);
        // full contract
        let mut edges = std::collections::HashSet::new();
        let mut used = vec![false; m];
        for t in &alt {
            for k in 0..3 {
                let a = t[k];
                let b = t[(k + 1) % 3];
                edges.insert((a.min(b), a.max(b)));
            }
            for &v in t {
                used[v as usize] = true;
            }
        }
        for i in 0..m {
            let a = i as u32;
            let b = ((i + 1) % m) as u32;
            assert!(
                edges.contains(&(a.min(b), a.max(b))),
                "rim edge {} missing after shaving",
                i
            );
            assert!(used[i], "vertex {} unused after shaving", i);
        }
        let ring_a = cycle_area2(&pts);
        let tri_sum: f64 = alt.iter().map(|t| tri_area2(&pts, t)).sum();
        assert!(
            (tri_sum - ring_a).abs() < 1e-9 * ring_a.abs(),
            "shaved area drift {} vs {}",
            tri_sum,
            ring_a
        );
        // kill-switch: the strict reject returns
        std::env::set_var("DRAPPER_FAN_DEG_SHAVE", "0");
        let alt2 = planar_fan_guard(&pts, &fan);
        std::env::remove_var("DRAPPER_FAN_DEG_SHAVE");
        assert!(alt2.is_none(), "kill-switch must restore the strict reject");
    }
}

/// Debug assertion to verify that all per-triangle arrays in a mesh have consistent lengths.
/// This catches bugs where post-processing removes triangles but forgets to update
/// the corresponding entries in face_normals, triangle_colors, or triangle_face_ids.
fn debug_assert_mesh_consistency(mesh: &TriangleMesh) {
    let n = mesh.triangles.len();
    if let Some(ref face_normals) = mesh.face_normals {
        debug_assert_eq!(
            face_normals.len(), n,
            "face_normals length ({}) != triangles length ({})",
            face_normals.len(), n
        );
    }
    if let Some(ref colors) = mesh.triangle_colors {
        debug_assert_eq!(
            colors.len(), n,
            "triangle_colors length ({}) != triangles length ({})",
            colors.len(), n
        );
    }
    if let Some(ref ids) = mesh.triangle_face_ids {
        debug_assert_eq!(
            ids.len(), n,
            "triangle_face_ids length ({}) != triangles length ({})",
            ids.len(), n
        );
    }
}

/// Check if a 2D point is inside a triangle.
fn point_in_triangle(a: &Point2d, b: &Point2d, c: &Point2d, p: &Point2d) -> bool {
    let d1 = sign_area_2d(p, a, b);
    let d2 = sign_area_2d(p, b, c);
    let d3 = sign_area_2d(p, c, a);
    let has_neg = (d1 < 0.0) || (d2 < 0.0) || (d3 < 0.0);
    let has_pos = (d1 > 0.0) || (d2 > 0.0) || (d3 > 0.0);
    !(has_neg && has_pos)
}

/// Signed area of triangle (p, a, b) * 2.
fn sign_area_2d(p: &Point2d, a: &Point2d, b: &Point2d) -> f64 {
    (p.u - b.u) * (a.v - b.v) - (a.u - b.u) * (p.v - b.v)
}

/// Check if a 2D polygon is convex.
fn is_convex_polygon(points: &[Point2d]) -> bool {
    if points.len() < 3 {
        return false;
    }
    let n = points.len();
    let mut sign = 0i32;
    for i in 0..n {
        let a = &points[i];
        let b = &points[(i + 1) % n];
        let c = &points[(i + 2) % n];
        let cross = (b.u - a.u) * (c.v - a.v) - (b.v - a.v) * (c.u - a.u);
        if cross.abs() > 1e-10 {
            let s = if cross > 0.0 { 1 } else { -1 };
            if sign == 0 { sign = s; } else if sign != s { return false; }
        }
    }
    sign != 0
}

/// Decimate collinear boundary points in 3D.
///
/// For a closed boundary polyline, removes intermediate points that are
/// collinear with their neighbors (within `tolerance`). This reduces
/// the boundary to just the "corner" vertices where the polyline changes
/// direction.
///
/// # Algorithm
/// 1. For each triple of consecutive points (prev, curr, next), compute
///    the cross product of (curr - prev) × (next - curr).
/// 2. If the cross product magnitude is below the tolerance, `curr` is
///    collinear with `prev` and `next` and can be removed.
/// 3. Keep `curr` if it's a "corner" (cross product above tolerance).
///
/// # Why This Matters for Watertightness
/// When the edge cache discretizes a shared edge between two faces, it
/// produces many intermediate points. For STRAIGHT edges, these points
/// are collinear in 3D. Both faces receive the same points (from the
/// shared edge cache).
///
/// Without decimation:
/// - Planar face fan triangulation produces degenerate triangles for
///   collinear points, which are removed. The intermediate vertices
///   become unused.
/// - NURBS face earcutr may also leave intermediate points unused.
/// - Unused vertices in one face but not the other create boundary edges.
///
/// With decimation:
/// - Both faces decimate the same way (same edge cache input), keeping
///   only the corner vertices.
/// - Shared edges have only 2 vertices (the corners), no intermediate
///   boundary edges.
///
/// # Arguments
/// * `points_3d` — Closed boundary polyline in 3D
/// * `uvs` — Corresponding UV coordinates (same length as points_3d)
///
/// # Returns
/// Decimated (points_3d, uvs) with collinear intermediate points removed.
fn decimate_collinear_boundary(
    points_3d: &[Point3d],
    uvs: &[Point2d],
) -> (Vec<Point3d>, Vec<Point2d>) {
    if points_3d.len() <= 3 || uvs.len() != points_3d.len() {
        return (points_3d.to_vec(), uvs.to_vec());
    }

    // Step 1: Remove consecutive duplicate points (within tolerance).
    // This is critical because the edge cache may produce duplicate points
    // at edge endpoints (where two edges share a vertex). Without this step,
    // the collinear check below would trivially pass for all points
    // (since prev == curr or curr == next gives cross product = 0).
    let dedup_tol_sq = 1e-12; // 1e-6 squared
    let mut dedup_3d: Vec<Point3d> = Vec::with_capacity(points_3d.len());
    let mut dedup_uv: Vec<Point2d> = Vec::with_capacity(uvs.len());
    for i in 0..points_3d.len() {
        let p = &points_3d[i];
        let is_dup = dedup_3d.last().map_or(false, |last| {
            let dx = p.x - last.x;
            let dy = p.y - last.y;
            let dz = p.z - last.z;
            dx * dx + dy * dy + dz * dz < dedup_tol_sq
        });
        if !is_dup {
            dedup_3d.push(*p);
            dedup_uv.push(uvs[i]);
        }
    }
    // Also check last vs first (closed loop)
    if dedup_3d.len() > 1 {
        let first = dedup_3d[0];
        let last = dedup_3d[dedup_3d.len() - 1];
        let dx = first.x - last.x;
        let dy = first.y - last.y;
        let dz = first.z - last.z;
        if dx * dx + dy * dy + dz * dz < dedup_tol_sq {
            dedup_3d.pop();
            dedup_uv.pop();
        }
    }

    if dedup_3d.len() <= 3 {
        // After dedup, too few points — return as-is
        return (dedup_3d, dedup_uv);
    }

    let n = dedup_3d.len();
    // Tolerance: absolute perpendicular distance from `curr` to line (prev → next).
    // 1e-6 = 0.001 microns — well below manufacturing tolerance but above FP noise.
    let abs_tol = 1e-6;

    // Step 2: Identify collinear points to remove.
    let mut keep = vec![true; n];
    let mut removed_count = 0usize;

    for i in 0..n {
        let prev_idx = (i + n - 1) % n;
        let next_idx = (i + 1) % n;

        let prev = &dedup_3d[prev_idx];
        let curr = &dedup_3d[i];
        let next = &dedup_3d[next_idx];

        // Segment length (prev → next)
        let seg_dx = next.x - prev.x;
        let seg_dy = next.y - prev.y;
        let seg_dz = next.z - prev.z;
        let seg_len_sq = seg_dx * seg_dx + seg_dy * seg_dy + seg_dz * seg_dz;

        if seg_len_sq < 1e-20 {
            // prev and next are coincident — keep curr as a sanity check
            continue;
        }

        // Edge vectors
        let e1x = curr.x - prev.x;
        let e1y = curr.y - prev.y;
        let e1z = curr.z - prev.z;
        let e2x = next.x - curr.x;
        let e2y = next.y - curr.y;
        let e2z = next.z - curr.z;

        // Cross product e1 × e2 gives the area of the parallelogram.
        // Perpendicular distance from curr to line (prev → next) = |e1 × e2| / |seg|
        let cross_x = e1y * e2z - e1z * e2y;
        let cross_y = e1z * e2x - e1x * e2z;
        let cross_z = e1x * e2y - e1y * e2x;
        let cross_mag_sq = cross_x * cross_x + cross_y * cross_y + cross_z * cross_z;
        let perp_dist = (cross_mag_sq / seg_len_sq).sqrt();

        if perp_dist < abs_tol {
            // curr is collinear with prev and next — remove it
            keep[i] = false;
            removed_count += 1;
        }
    }

    if removed_count == 0 {
        return (dedup_3d, dedup_uv);
    }

    // Build decimated arrays
    let mut dec_3d = Vec::with_capacity(n - removed_count);
    let mut dec_uv = Vec::with_capacity(n - removed_count);
    for i in 0..n {
        if keep[i] {
            dec_3d.push(dedup_3d[i]);
            dec_uv.push(dedup_uv[i]);
        }
    }

    if removed_count > 0 {
        log::debug!(
            "decimate_collinear_boundary: removed {} of {} collinear points ({} remain)",
            removed_count, n, dec_3d.len(),
        );
    }

    (dec_3d, dec_uv)
}

// ============================================================
// Chord error refinement (placeholder)
// ============================================================

// Note: Chord error refinement is implemented in parametric_domain.rs as
// `refine_mesh_chord_error_uv()`, which operates on UV coordinates and
// is called during `triangulate_surface_consistent()`. No separate
// post-hoc refinement pass is needed here.

// ============================================================
// Vertex merging for watertight solids
// ============================================================

/// Merge coincident vertices in a mesh within the given tolerance.
/// This makes closed solids watertight by ensuring that shared edge
/// vertices between adjacent faces use the same vertex index.
///
/// # ⚠️ DEPRECATED — DO NOT USE in the main triangulation pipeline.
///
/// This function MASKS bugs in the edge cache by arbitrarily moving vertices
/// within `tolerance`. The unified edge cache should produce **bit-identical**
/// vertices on shared edges, making this function unnecessary. If boundary
/// edges exist after triangulation, fix the edge cache instead.
#[deprecated(
    since = "0.3.0",
    note = "Do not use in main pipeline. If mesh has boundary edges, fix the edge cache instead."
)]
pub fn merge_coincident_vertices(mesh: &mut TriangleMesh, tolerance: f64) {
    if mesh.vertices.is_empty() {
        return;
    }

    let tol_sq = tolerance * tolerance;
    let n = mesh.vertices.len();

    let mut remap: Vec<u32> = vec![0; n];
    let mut new_vertices: Vec<Point3d> = Vec::with_capacity(n);

    let cell_size = tolerance * 10.0;
    let mut grid: HashMap<(i64, i64, i64), Vec<u32>> = HashMap::new();

    for (i, v) in mesh.vertices.iter().enumerate() {
        let cx = (v.x / cell_size).floor() as i64;
        let cy = (v.y / cell_size).floor() as i64;
        let cz = (v.z / cell_size).floor() as i64;

        let mut found = false;
        for dx in -1i64..=1 {
            for dy in -1i64..=1 {
                for dz in -1i64..=1 {
                    let key = (cx + dx, cy + dy, cz + dz);
                    if let Some(indices) = grid.get(&key) {
                        for &j in indices {
                            let ov = &new_vertices[j as usize];
                            let ddx = v.x - ov.x;
                            let ddy = v.y - ov.y;
                            let ddz = v.z - ov.z;
                            if ddx * ddx + ddy * ddy + ddz * ddz < tol_sq {
                                remap[i] = j;
                                found = true;
                                break;
                            }
                        }
                    }
                    if found { break; }
                }
                if found { break; }
            }
            if found { break; }
        }

        if !found {
            let new_idx = new_vertices.len() as u32;
            new_vertices.push(*v);
            remap[i] = new_idx;
            grid.entry((cx, cy, cz)).or_default().push(new_idx);
        }
    }

    // Apply remap to triangles and filter degenerate ones
    // Also preserve ALL per-triangle arrays in sync with the filtered triangles
    let old_triangles = std::mem::take(&mut mesh.triangles);
    let old_face_ids = mesh.triangle_face_ids.take();
    let old_face_normals = mesh.face_normals.take();
    let old_triangle_colors = mesh.triangle_colors.take();
    for (i, tri) in old_triangles.iter().enumerate() {
        let a = remap[tri[0] as usize];
        let b = remap[tri[1] as usize];
        let c = remap[tri[2] as usize];
        if a != b && b != c && a != c {
            mesh.triangles.push([a, b, c]);
            if let Some(ref ids) = old_face_ids {
                if let Some(&fid) = ids.get(i) {
                    mesh.triangle_face_ids.get_or_insert_with(Vec::new).push(fid);
                }
            }
            if let Some(ref normals) = old_face_normals {
                if let Some(&n) = normals.get(i) {
                    mesh.face_normals.get_or_insert_with(Vec::new).push(n);
                }
            }
            if let Some(ref colors) = old_triangle_colors {
                if let Some(&col) = colors.get(i) {
                    mesh.triangle_colors.get_or_insert_with(Vec::new).push(col);
                }
            }
        }
    }

    mesh.vertices = new_vertices;

    // Rebuild vertex normals by averaging normals of merged vertices.
    // Previously, normals were simply discarded (set to None), causing
    // flat shading on merged meshes. Now we average the normals of all
    // vertices that were merged together, then renormalize.
    if let Some(old_normals) = mesh.normals.take() {
        if !old_normals.is_empty() {
            let n_new = mesh.vertices.len();
            let mut new_normals: Vec<[f64; 3]> = vec![[0.0, 0.0, 0.0]; n_new];
            let mut counts: Vec<usize> = vec![0; n_new];
            for (i, &remapped) in remap.iter().enumerate() {
                if i < old_normals.len() {
                    let n = old_normals[i];
                    new_normals[remapped as usize][0] += n[0];
                    new_normals[remapped as usize][1] += n[1];
                    new_normals[remapped as usize][2] += n[2];
                    counts[remapped as usize] += 1;
                }
            }
            // Normalize the averaged normals
            for (i, n) in new_normals.iter_mut().enumerate() {
                if counts[i] > 0 {
                    *n = [n[0] / counts[i] as f64, n[1] / counts[i] as f64, n[2] / counts[i] as f64];
                    let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
                    if len > 1e-10 {
                        *n = [n[0] / len, n[1] / len, n[2] / len];
                    }
                }
            }
            mesh.normals = Some(new_normals);
        }
    }
}

/// Filter out degenerate and invalid triangles from the mesh.
///
/// A triangle is removed if:
/// - Any of its vertices have NaN or Inf coordinates
/// - Its area is below `tolerance²` (zero-area / degenerate triangle)
/// - Two or more vertex indices are the same (collapsed triangle)
///
/// This is called after `merge_coincident_vertices` as a final cleanup step.
pub fn filter_degenerate_triangles(mesh: &mut TriangleMesh, tolerance: f64) {
    let min_area_sq = tolerance * tolerance;
    let old_triangles = std::mem::take(&mut mesh.triangles);
    let old_face_ids = mesh.triangle_face_ids.take();
    let old_face_normals = mesh.face_normals.take();
    let old_triangle_colors = mesh.triangle_colors.take();

    for (i, tri) in old_triangles.iter().enumerate() {
        let a_idx = tri[0] as usize;
        let b_idx = tri[1] as usize;
        let c_idx = tri[2] as usize;

        // Check for collapsed triangles (duplicate vertex indices)
        if a_idx == b_idx || b_idx == c_idx || a_idx == c_idx {
            if std::env::var("DRAPPER_DUMP_DEGEN").is_ok()
                && a_idx < mesh.vertices.len()
                && b_idx < mesh.vertices.len()
                && c_idx < mesh.vertices.len()
            {
                let fid = old_face_ids
                    .as_ref()
                    .and_then(|ids| ids.get(i).copied())
                    .unwrap_or(u64::MAX);
                let p = |k: usize| {
                    let v = &mesh.vertices[k];
                    format!("({:.4},{:.4},{:.4})", v.x, v.y, v.z)
                };
                eprintln!(
                    "[DEGEN drop i={} face={} dup-idx a={} b={} c={} A={} B={} C={}]",
                    i,
                    fid,
                    a_idx,
                    b_idx,
                    c_idx,
                    p(a_idx),
                    p(b_idx),
                    p(c_idx)
                );
            }
            continue;
        }

        // Bounds check
        if a_idx >= mesh.vertices.len() || b_idx >= mesh.vertices.len() || c_idx >= mesh.vertices.len() {
            continue;
        }

        let a = &mesh.vertices[a_idx];
        let b = &mesh.vertices[b_idx];
        let c = &mesh.vertices[c_idx];

        // Check for NaN/Inf vertices
        if !a.x.is_finite() || !a.y.is_finite() || !a.z.is_finite() ||
           !b.x.is_finite() || !b.y.is_finite() || !b.z.is_finite() ||
           !c.x.is_finite() || !c.y.is_finite() || !c.z.is_finite() {
            continue;
        }

        // Check for zero-area triangles using cross product magnitude
        // |cross| / 2 = area, so |cross|² / 4 = area²
        // We compare |cross|² < 4 * min_area² = (2 * tolerance)²
        let e1x = b.x - a.x;
        let e1y = b.y - a.y;
        let e1z = b.z - a.z;
        let e2x = c.x - a.x;
        let e2y = c.y - a.y;
        let e2z = c.z - a.z;
        let cx = e1y * e2z - e1z * e2y;
        let cy = e1z * e2x - e1x * e2z;
        let cz = e1x * e2y - e1y * e2x;
        let cross_mag_sq = cx * cx + cy * cy + cz * cz;

        // Skip degenerate triangles (area < tolerance²)
        if cross_mag_sq < 4.0 * min_area_sq * min_area_sq {
            if std::env::var("DRAPPER_DUMP_DEGEN").is_ok() {
                let fid = old_face_ids
                    .as_ref()
                    .and_then(|ids| ids.get(i).copied())
                    .unwrap_or(u64::MAX);
                let p = |k: usize| {
                    let v = &mesh.vertices[k];
                    format!("({:.4},{:.4},{:.4})", v.x, v.y, v.z)
                };
                eprintln!(
                    "[DEGEN drop i={} face={} zero-area a={} b={} c={} A={} B={} C={}]",
                    i,
                    fid,
                    a_idx,
                    b_idx,
                    c_idx,
                    p(a_idx),
                    p(b_idx),
                    p(c_idx)
                );
            }
            continue;
        }

        mesh.triangles.push(*tri);
        if let Some(ref ids) = old_face_ids {
            if let Some(&fid) = ids.get(i) {
                mesh.triangle_face_ids.get_or_insert_with(Vec::new).push(fid);
            }
        }
        if let Some(ref normals) = old_face_normals {
            if let Some(&n) = normals.get(i) {
                mesh.face_normals.get_or_insert_with(Vec::new).push(n);
            }
        }
        if let Some(ref colors) = old_triangle_colors {
            if let Some(&col) = colors.get(i) {
                mesh.triangle_colors.get_or_insert_with(Vec::new).push(col);
            }
        }
    }
}

#[cfg(test)]
mod intermediate_v_ring_tests {
    use super::*;
    use draper_geometry::{Point3d, Direction3d, CylinderSurface, Point2d};

    /// Genuine partial tube: quarter-cylinder r=3, axis +z, v ∈ [0,12]:
    /// bottom arc (z=0) + top arc (z=12) + 2 ruling lines (endpoint-only).
    /// Must NOT report an intermediate ring.
    #[test]
    fn test_genuine_partial_tube_no_intermediate_ring() {
        let origin = Point3d::ORIGIN;
        let axis = Direction3d::new(0.0, 0.0, 1.0).unwrap();
        let mut bnd = Vec::new();
        // bottom arc z=0, u 0..90°
        for i in 0..8 {
            let a = (i as f64) / 7.0 * std::f64::consts::FRAC_PI_2;
            bnd.push(Point3d::new(3.0 * a.cos(), 3.0 * a.sin(), 0.0));
        }
        // ruling line at u=90°: endpoints only
        bnd.push(Point3d::new(0.0, 3.0, 12.0));
        // top arc z=12, u 90..0°
        for i in 0..8 {
            let a = (7 - i) as f64 / 7.0 * std::f64::consts::FRAC_PI_2;
            bnd.push(Point3d::new(3.0 * a.cos(), 3.0 * a.sin(), 12.0));
        }
        // ruling line at u=0°: endpoints only (bottom point closes loop)
        bnd.push(Point3d::new(3.0, 0.0, 0.0));
        assert!(!has_intermediate_v_ring(&bnd, &origin, &axis, 0.0, 12.0),
            "genuine partial tube must not report an intermediate v-ring");
    }

    /// Stepped/L-shaped band (Zentralstaender TRANSPORTROLLE #1831 family):
    /// same tube PLUS an intermediate arc at z=6 (constant-v ring) — the
    /// tube-grid path would silently drop everything between the rings.
    #[test]
    fn test_stepped_band_has_intermediate_ring() {
        let origin = Point3d::ORIGIN;
        let axis = Direction3d::new(0.0, 0.0, 1.0).unwrap();
        let mut bnd = Vec::new();
        for i in 0..8 {
            let a = (i as f64) / 7.0 * std::f64::consts::FRAC_PI_2;
            bnd.push(Point3d::new(3.0 * a.cos(), 3.0 * a.sin(), 0.0));
        }
        bnd.push(Point3d::new(0.0, 3.0, 12.0));
        for i in 0..8 {
            let a = (7 - i) as f64 / 7.0 * std::f64::consts::FRAC_PI_2;
            bnd.push(Point3d::new(3.0 * a.cos(), 3.0 * a.sin(), 12.0));
        }
        bnd.push(Point3d::new(3.0, 0.0, 0.0));
        // intermediate constant-v arc at z=6 (u 0..90°, 8 points)
        for i in 0..8 {
            let a = (i as f64) / 7.0 * std::f64::consts::FRAC_PI_2;
            bnd.push(Point3d::new(3.0 * a.cos(), 3.0 * a.sin(), 6.0));
        }
        assert!(has_intermediate_v_ring(&bnd, &origin, &axis, 0.0, 12.0),
            "stepped band with intermediate arc must be reported as NOT a tube");
    }

    /// Stray intermediate points at DISTINCT v (curved seam edge samples)
    /// must NOT reject the tube path — only a 3+ cluster inside one
    /// v_tol window (a constant-v arc) does.
    #[test]
    fn test_scattered_seam_points_no_ring() {
        let origin = Point3d::ORIGIN;
        let axis = Direction3d::new(0.0, 0.0, 1.0).unwrap();
        let mut bnd = Vec::new();
        for i in 0..8 {
            let a = (i as f64) / 7.0 * std::f64::consts::FRAC_PI_2;
            bnd.push(Point3d::new(3.0 * a.cos(), 3.0 * a.sin(), 0.0));
        }
        bnd.push(Point3d::new(0.0, 3.0, 12.0));
        for i in 0..8 {
            let a = (7 - i) as f64 / 7.0 * std::f64::consts::FRAC_PI_2;
            bnd.push(Point3d::new(3.0 * a.cos(), 3.0 * a.sin(), 12.0));
        }
        bnd.push(Point3d::new(3.0, 0.0, 0.0));
        // 4 scattered seam samples, each far apart in v (>= 3 v_tol apart)
        bnd.push(Point3d::new(3.0, 0.0, 3.0));
        bnd.push(Point3d::new(3.0, 0.0, 6.0));
        bnd.push(Point3d::new(3.0, 0.0, 9.0));
        assert!(!has_intermediate_v_ring(&bnd, &origin, &axis, 0.0, 12.0),
            "scattered seam points at distinct v must not reject the tube path");
    }

    /// End-to-end: an L-shaped cylinder band (intermediate arc at z=6)
    /// must triangulate with FULL boundary coverage — every boundary
    /// vertex of the intermediate arc appears in the final mesh.
    /// Regression for TRANSPORTROLLE #1092 (208 boundary edges).
    #[test]
    fn test_stepped_band_full_coverage_end_to_end() {
        let cyl = CylinderSurface::new_z(3.0);
        let surface = Surface::Cylinder(cyl.clone());
        let mut bnd3d = Vec::new();
        let mut bnduv = Vec::new();
        let mut push = |bnd3d: &mut Vec<Point3d>, bnduv: &mut Vec<Point2d>, u: f64, v: f64| {
            bnd3d.push(Point3d::new(3.0 * u.cos(), 3.0 * u.sin(), v));
            bnduv.push(Point2d::new(u, v));
        };
        // bottom arc (z=0): u 0→π/2
        for i in 0..8 {
            let a = (i as f64) / 8.0 * std::f64::consts::FRAC_PI_2;
            push(&mut bnd3d, &mut bnduv, a, 0.0);
        }
        // ruling at u=π/2: z 0→6
        push(&mut bnd3d, &mut bnduv, std::f64::consts::FRAC_PI_2, 6.0);
        // intermediate arc (z=6): u π/2→π/4
        for i in 0..6 {
            let a = std::f64::consts::FRAC_PI_2 - (i as f64) / 5.0 * std::f64::consts::FRAC_PI_4;
            push(&mut bnd3d, &mut bnduv, a, 6.0);
        }
        // ruling at u=π/4: z 6→12
        push(&mut bnd3d, &mut bnduv, std::f64::consts::FRAC_PI_4, 12.0);
        // top arc (z=12): u π/4→0
        for i in 0..6 {
            let a = std::f64::consts::FRAC_PI_4 - (i as f64) / 5.0 * std::f64::consts::FRAC_PI_4;
            push(&mut bnd3d, &mut bnduv, a, 12.0);
        }
        // ruling at u=0: z 12→0 (closes the loop)
        push(&mut bnd3d, &mut bnduv, 0.0, 0.0);

        let params = TriangulationParams::default();
        let mesh = triangulate_face_with_boundary_and_holes_uv(
            &surface, &bnd3d, &bnduv, &[], &[], true, &params,
        );
        // session-68: the L-band now routes through CYL_RULED_BAND
        // (the stepped L rim is u-monotone; the two-pointer band between
        // the bottom arc and the L chain is watertight by construction
        // — every rim edge exactly 1×, interior edges 2×, no interior
        // Steiners). 18 triangles vs the legacy earcutr+Steiner mesh's
        // ≥20; the REAL regression guard is the full-coverage loop
        // below (the s52 bug dropped the intermediate arc entirely).
        assert!(mesh.triangles.len() >= 10, "L-shaped band must produce a real mesh, got {} tris", mesh.triangles.len());
        // FULL coverage: every boundary 3D point must appear in the mesh
        // (the old tube-grid path dropped the intermediate arc + step region).
        for p in &bnd3d {
            let found = mesh.vertices.iter().any(|v| v.distance_to(p) < 1e-9);
            assert!(found, "boundary point {:?} missing from mesh — coverage dropped", p);
        }
    }
}

#[cfg(test)]
mod wavy_rim_cone_tests {
    use super::*;
    use draper_geometry::{Point3d, Direction3d, Surface, Point2d, ConeSurface};

    fn cone_axis_z() -> ConeSurface {
        // Expanding cone: apex at origin, axis +z, half_angle 45° (r = v).
        ConeSurface::new_expanding(
            Point3d::ORIGIN,
            Direction3d::new(0.0, 0.0, 1.0).unwrap(),
            std::f64::consts::FRAC_PI_4,
            Direction3d::new(1.0, 0.0, 0.0).unwrap(),
        )
    }

    /// Scalloped rim: v(u) = 2.0 + 0.3·cos(6u), dense sampling around the
    /// full period — the Zentralstaender BNO #1736 family (6 corners at
    /// v_max + 6 valleys at v_min, smooth B-spline flanks).
    fn scalloped_rim(n: usize) -> Vec<Point3d> {
        let cone = cone_axis_z();
        (0..n)
            .map(|i| {
                let u = 2.0 * PI * i as f64 / n as f64;
                let v = 2.0 + 0.3 * (6.0 * u).cos();
                cone.point_at(u, v)
            })
            .collect()
    }

    /// The scalloped rim must be detected as wavy: its mid-v flank points
    /// spread around the whole period (has_intermediate_v_ring does NOT
    /// fire here — consecutive flank points differ in v by ~v_tol).
    #[test]
    fn test_wavy_full_wrap_rim_detected() {
        let cone = cone_axis_z();
        let bnd = scalloped_rim(120);
        let v_min = 1.7f64; // 2.0 - 0.3
        let v_max = 2.3f64; // 2.0 + 0.3
        assert!(
            wavy_full_wrap_rim(&bnd, &cone.origin, &cone.axis, &cone.x_dir, v_min, v_max),
            "scalloped full-wrap rim must be detected as wavy"
        );
        // NOTE: has_intermediate_v_ring (the s49 flat-arc detector) CAN also
        // fire on scalloped rims (v-levels repeat once per wave), but it is
        // NOT a safe discriminator here: a legitimate 2-ring tube whose
        // seam lines carry symmetric v-sampling repeats levels 4× and would
        // be hijacked. The angular-spread test is the reliable one.
    }

    /// A legitimate full-wrap tube (2 constant-v rings + 2 seam columns)
    /// must NOT be classified as wavy — seam midpoints cluster at a couple
    /// of angular positions.
    #[test]
    fn test_seamed_tube_not_wavy() {
        let cone = cone_axis_z();
        let mut bnd = Vec::new();
        for i in 0..48 {
            let u = 2.0 * PI * i as f64 / 48.0;
            bnd.push(cone.point_at(u, 1.0));
        }
        for i in 0..48 {
            let u = 2.0 * PI * i as f64 / 48.0;
            bnd.push(cone.point_at(u, 3.0));
        }
        // 2 seam columns at u=0 and u=π, 8 mid-v points each
        for k in 1..8 {
            let v = 1.0 + 2.0 * k as f64 / 8.0;
            bnd.push(cone.point_at(0.0, v));
            bnd.push(cone.point_at(PI, v));
        }
        assert!(
            !wavy_full_wrap_rim(&bnd, &cone.origin, &cone.axis, &cone.x_dir, 1.0, 3.0),
            "2-ring tube with seam columns must keep the tube path"
        );
    }

    /// End-to-end: a scalloped cone rim through the boundary_uv entry must
    /// (a) keep EVERY cached rim point, (b) include the apex vertex, and
    /// (c) produce a closed manifold fan (no boundary edges at all).
    /// Regression for Zentralstaender BNO #1086/#1088 (348 boundary edges).
    #[test]
    fn test_cone_wavy_rim_to_apex_end_to_end() {
        let cone = cone_axis_z();
        let surface = Surface::Cone(cone.clone());
        let bnd3d = scalloped_rim(120);
        let bnduv: Vec<Point2d> = (0..120)
            .map(|i| {
                let u = 2.0 * PI * i as f64 / 120.0;
                let v = 2.0 + 0.3 * (6.0 * u).cos();
                Point2d::new(u, v)
            })
            .collect();

        let params = TriangulationParams::default();
        let mesh = triangulate_face_with_boundary_and_holes_uv(
            &surface, &bnd3d, &bnduv, &[], &[], true, &params,
        );
        assert!(
            mesh.triangles.len() >= 200,
            "wavy-rim cone must produce a real mesh, got {} tris",
            mesh.triangles.len()
        );
        // (a) full rim coverage — every cached boundary point is a vertex
        for p in &bnd3d {
            let found = mesh.vertices.iter().any(|v| v.distance_to(p) < 1e-9);
            assert!(found, "rim point {:?} dropped from mesh", p);
        }
        // (b) apex vertex present
        let apex = Point3d::ORIGIN;
        assert!(
            mesh.vertices.iter().any(|v| v.distance_to(&apex) < 1e-9),
            "apex vertex missing — region not covered to the tip"
        );
        // (c) the ONLY boundary edges are the rim ring itself: exactly n_u
        // edges, each connecting two consecutive cached rim points. A
        // single-face mesh always has its outer loop as boundary (it turns
        // interior after merging with the adjacent faces); what must NOT
        // exist are STRAY boundary edges like the old path's analytic ring
        // at v_max (which had no neighbor at all).
        let mut edge_count: std::collections::HashMap<(u32, u32), usize> =
            std::collections::HashMap::new();
        for t in &mesh.triangles {
            let (a, b, c) = (t[0], t[1], t[2]);
            for (v0, v1) in [(a, b), (b, c), (c, a)] {
                let key = if v0 < v1 { (v0, v1) } else { (v1, v0) };
                *edge_count.entry(key).or_insert(0) += 1;
            }
        }
        let nonmanifold: Vec<_> = edge_count.iter().filter(|(_, n)| **n > 2).collect();
        assert!(
            nonmanifold.is_empty(),
            "wavy-rim cone must be manifold, found {} non-manifold edges",
            nonmanifold.len()
        );
        let boundary: Vec<_> = edge_count
            .iter()
            .filter(|(_, n)| **n == 1)
            .map(|(e, _)| {
                let pa = mesh.vertices[e.0 as usize];
                let pb = mesh.vertices[e.1 as usize];
                let on_rim = |p: &Point3d| bnd3d.iter().any(|q| q.distance_to(p) < 1e-9);
                (on_rim(&pa), on_rim(&pb))
            })
            .collect();
        assert_eq!(
            boundary.len(),
            bnd3d.len(),
            "boundary must be exactly the rim ring ({} edges), got {}",
            bnd3d.len(),
            boundary.len()
        );
        for (a, b) in &boundary {
            assert!(
                *a && *b,
                "stray boundary edge off the rim ring — coverage hole (old bug class: analytic ring at v_max)"
            );
        }
    }
}

#[cfg(test)]
mod ring_surface_tests {
    use super::*;
    use draper_geometry::{Point3d, Direction3d, Surface, Plane, CylinderSurface, SphereSurface, TorusSurface, ConeSurface};

    /// Helper: create a face with a surface but no boundary edges (full surface).
    fn make_full_face(surface: Surface) -> Face {
        Face::new_surface_only(surface)
    }

    #[test]
    fn test_full_cylinder_triangulation() {
        let cyl = CylinderSurface::new_z(5.0);
        let face = make_full_face(Surface::Cylinder(cyl));
        let params = TriangulationParams::default();
        let mesh = triangulate_face(&face, &params);
        assert!(mesh.triangles.len() > 0, "Cylinder should produce triangles");
        assert!(mesh.vertices.len() > 0, "Cylinder should produce vertices");
        for v in &mesh.vertices {
            assert!(v.x.is_finite() && v.y.is_finite() && v.z.is_finite(),
                "Cylinder vertex should be finite: {:?}", v);
        }
    }

    #[test]
    fn test_full_sphere_triangulation() {
        let sphere = SphereSurface::new(Point3d::ORIGIN, 5.0);
        let face = make_full_face(Surface::Sphere(sphere));
        let params = TriangulationParams::default();
        let mesh = triangulate_face(&face, &params);
        assert!(mesh.triangles.len() > 0, "Sphere should produce triangles");
        assert!(mesh.vertices.len() > 0, "Sphere should produce vertices");
        for v in &mesh.vertices {
            assert!(v.x.is_finite() && v.y.is_finite() && v.z.is_finite(),
                "Sphere vertex should be finite: {:?}", v);
        }
    }

    #[test]
    fn test_full_torus_triangulation() {
        let torus = TorusSurface::new_z(Point3d::ORIGIN, 10.0, 3.0);
        let face = make_full_face(Surface::Torus(torus));
        let params = TriangulationParams::default();
        let mesh = triangulate_face(&face, &params);
        assert!(mesh.triangles.len() > 0, "Torus should produce triangles");
        assert!(mesh.vertices.len() > 0, "Torus should produce vertices");
        for v in &mesh.vertices {
            assert!(v.x.is_finite() && v.y.is_finite() && v.z.is_finite(),
                "Torus vertex should be finite: {:?}", v);
        }
    }

    #[test]
    fn test_cone_with_apex() {
        let cone = ConeSurface::new_z(5.0, 0.3);
        let face = make_full_face(Surface::Cone(cone));
        let params = TriangulationParams::default();
        let mesh = triangulate_face(&face, &params);
        assert!(mesh.triangles.len() > 0, "Cone should produce triangles");
        assert!(mesh.vertices.len() > 0, "Cone should produce vertices");
        for v in &mesh.vertices {
            assert!(v.x.is_finite() && v.y.is_finite() && v.z.is_finite(),
                "Cone vertex should be finite: {:?}", v);
        }
    }

    // NOTE(strict): excluded under --features strict — asserts that a plane
    // face with NO boundary edges yields an empty mesh; strict mode treats
    // empty primary triangulation as an error by design.
    #[cfg(not(feature = "strict"))]
    #[test]
    fn test_plane_triangulation_minimal() {
        let plane = Plane::xy();
        // Face with no boundary edges produces empty mesh for planar faces
        let face = make_full_face(Surface::Plane(plane));
        let params = TriangulationParams::default();
        let mesh = triangulate_face(&face, &params);
        // Plane with no boundary points produces empty mesh — this is expected
        assert_eq!(mesh.triangles.len(), 0, "Plane with no boundary should produce no triangles");
    }

    // ── Session-48: inner-wire-first planar faces ──────────────────

    /// Unit test for the inversion classifier itself: concentric-circle
    /// (002402 #1722 / 002407 #1749 / #1723 analogs) and circle-inside-
    /// hexagon (B_WELLE #1591 analog) configurations.
    #[test]
    fn test_find_inverted_outer_ring_detection() {
        let plane = Plane::xy();
        let circle_ring = |r: f64| -> Vec<Point3d> {
            (0..24usize)
                .map(|i| {
                    let t = i as f64 / 24.0 * 2.0 * std::f64::consts::PI;
                    Point3d::new(r * t.cos(), r * t.sin(), 0.0)
                })
                .collect()
        };
        let small = circle_ring(2.88675134594813); // 5/√3 — face #1722
        let big = circle_ring(5.7); // face #1722 self-loop

        // Inverted (inner wire listed first): hole ring contains the outer.
        let idx = find_inverted_outer_ring(&small, &[big.clone()], &plane);
        assert_eq!(idx, Some(0), "inner-wire-first face must be detected");

        // Healthy (outer big, hole small): no swap.
        let idx2 = find_inverted_outer_ring(&big, &[small.clone()], &plane);
        assert_eq!(idx2, None, "healthy face must not trigger");

        // Identical rings: area guard rejects mutual containment.
        let idx3 = find_inverted_outer_ring(&small, &[small.clone()], &plane);
        assert_eq!(idx3, None, "identical rings must not trigger");

        // B_WELLE #1591 analog: parsed outer = circle r=6.5, hole =
        // hexagon with inradius 11 / circumradius 12.7.
        let hex: Vec<Point3d> = (0..6usize)
            .map(|i| {
                let t = i as f64 / 6.0 * 2.0 * std::f64::consts::PI;
                Point3d::new(12.7 * t.cos(), 12.7 * t.sin(), 0.0)
            })
            .collect();
        let circle65 = circle_ring(6.5);
        let idx4 = find_inverted_outer_ring(&circle65, &[hex], &plane);
        assert_eq!(idx4, Some(0), "circle-inside-hexagon inversion must be detected");
    }

    /// End-to-end regression: a planar face whose wires are staged
    /// INNER-FIRST (the reader's view of the Zentralstaender
    /// 002402/002407/B_WELLE faces) must triangulate as a clean annulus:
    /// coverage only between the two rings, no needle triangles,
    /// consistent normals.
    #[test]
    fn test_planar_face_inner_wire_first_annulus() {
        use draper_topology::{CoEdge, Edge as TopoEdge, Wire};
        use draper_geometry::Curve3d;

        let plane = Plane::xy();
        let r_inner = 2.88675134594813_f64;
        let r_outer = 5.7_f64;

        // Two full-circle edges (the 6-arc chain of #1722 is the same
        // circle split into arcs; a single full circle reproduces the
        // ring geometry).
        let edge_inner = TopoEdge::new(
            Curve3d::Circle(draper_geometry::Circle::new_xy(Point3d::ORIGIN, r_inner)),
            (0.0, 2.0 * std::f64::consts::PI),
        );
        let edge_outer = TopoEdge::new(
            Curve3d::Circle(draper_geometry::Circle::new_xy(Point3d::ORIGIN, r_outer)),
            (0.0, 2.0 * std::f64::consts::PI),
        );

        // Stage INNER-WIRE-FIRST: the small circle as the outer wire,
        // the big circle as a hole — exactly what the STEP reader
        // produces for the inner-first ADVANCED_FACE bounds.
        let wire_inner = Wire::new(vec![CoEdge::new(edge_inner.id, true)]);
        let wire_outer = Wire::new(vec![CoEdge::new(edge_outer.id, true)]);
        let mut face = draper_topology::Face::new(Surface::Plane(plane.clone()), wire_inner);
        face.add_hole(wire_outer);
        face.forward = true;

        let params = TriangulationParams::default();
        let mesh = triangulate_face_with_edges(&face, &[&edge_inner, &edge_outer], &params);

        assert!(!mesh.triangles.is_empty(), "annulus face must produce triangles");

        // Coverage: every triangle centroid must lie strictly between
        // the two rings (annulus only — the old code filled the inner
        // disk and bridged out with needles).
        for tri in &mesh.triangles {
            let (a, b, c) = (
                &mesh.vertices[tri[0] as usize],
                &mesh.vertices[tri[1] as usize],
                &mesh.vertices[tri[2] as usize],
            );
            let cx = (a.x + b.x + c.x) / 3.0;
            let cy = (a.y + b.y + c.y) / 3.0;
            let r = (cx * cx + cy * cy).sqrt();
            assert!(
                r > r_inner * 0.98 && r < r_outer * 1.02,
                "triangle centroid radius {} outside annulus [{}, {}]",
                r, r_inner, r_outer
            );
        }

        // No needles: every triangle must have a healthy area.
        let mut min_area = f64::MAX;
        for tri in &mesh.triangles {
            let (a, b, c) = (
                &mesh.vertices[tri[0] as usize],
                &mesh.vertices[tri[1] as usize],
                &mesh.vertices[tri[2] as usize],
            );
            let e1 = (b.x - a.x, b.y - a.y, b.z - a.z);
            let e2 = (c.x - a.x, c.y - a.y, c.z - a.z);
            let n = (
                e1.1 * e2.2 - e1.2 * e2.1,
                e1.2 * e2.0 - e1.0 * e2.2,
                e1.0 * e2.1 - e1.1 * e2.0,
            );
            let area = 0.5 * (n.0 * n.0 + n.1 * n.1 + n.2 * n.2).sqrt();
            min_area = min_area.min(area);
        }
        assert!(
            min_area > 0.005,
            "needle triangle detected (min area {:.6})",
            min_area
        );

        // Normals: forward face on the XY plane ⇒ all normals +Z.
        for tri in &mesh.triangles {
            let (a, b, c) = (
                &mesh.vertices[tri[0] as usize],
                &mesh.vertices[tri[1] as usize],
                &mesh.vertices[tri[2] as usize],
            );
            let e1 = (b.x - a.x, b.y - a.y, b.z - a.z);
            let e2 = (c.x - a.x, c.y - a.y, c.z - a.z);
            let n = (
                e1.1 * e2.2 - e1.2 * e2.1,
                e1.2 * e2.0 - e1.0 * e2.2,
                e1.0 * e2.1 - e1.1 * e2.0,
            );
            let l = (n.0 * n.0 + n.1 * n.1 + n.2 * n.2).sqrt();
            assert!(n.2 / l > 0.99, "triangle normal not +Z for forward face");
        }
    }

    #[test]
    fn test_ring_surface_no_degenerate_rows() {
        // Test triangulate_ring_surface directly with no degenerate rows (like a cylinder)
        let n_u = 8;
        let n_v = 4;
        let radius = 3.0;
        let mesh = triangulate_ring_surface(
            n_u, n_v, true, true,
            |i, j| {
                let u = 2.0 * std::f64::consts::PI * i as f64 / n_u as f64;
                let v = j as f64 / n_v as f64;
                Point3d::new(radius * u.cos(), radius * u.sin(), v)
            },
            |i, j| {
                let u = 2.0 * std::f64::consts::PI * i as f64 / n_u as f64;
                let _v = j as f64 / n_v as f64;
                Direction3d::new(u.cos(), u.sin(), 0.0).unwrap_or(Direction3d::Z)
            },
            |_j| false,
        );
        // Should have (n_v+1)*n_u vertices and n_v*n_u*2 triangles
        assert_eq!(mesh.vertices.len(), (n_v + 1) * n_u);
        assert_eq!(mesh.triangles.len(), n_v * n_u * 2);
    }

    #[test]
    fn test_ring_surface_with_apex() {
        // Test triangulate_ring_surface with a degenerate last row (cone apex)
        let n_u = 8;
        let n_v = 4;
        let mesh = triangulate_ring_surface(
            n_u, n_v, true, true,
            |i, j| {
                let u = 2.0 * std::f64::consts::PI * i as f64 / n_u as f64;
                let v = j as f64 / n_v as f64;
                let r = 3.0 * (1.0 - v);
                Point3d::new(r * u.cos(), r * u.sin(), v * 5.0)
            },
            |i, j| {
                let u = 2.0 * std::f64::consts::PI * i as f64 / n_u as f64;
                let v = j as f64 / n_v as f64;
                let r = 3.0 * (1.0 - v);
                if r.abs() < 1e-10 {
                    Direction3d::Z
                } else {
                    Direction3d::new(u.cos(), u.sin(), 0.0).unwrap_or(Direction3d::Z)
                }
            },
            |j| j == n_v, // Last row is degenerate (apex)
        );
        // Should have n_v*n_u + 1 vertices (n_v normal rows + 1 apex vertex)
        assert_eq!(mesh.vertices.len(), n_v * n_u + 1);
        // Triangles: (n_v-1) normal strips * n_u * 2 + 1 apex fan * n_u
        assert_eq!(mesh.triangles.len(), (n_v - 1) * n_u * 2 + n_u);
    }

    #[test]
    fn test_ring_surface_with_pole() {
        // Test triangulate_ring_surface with a degenerate first row (north pole)
        let n_u = 8;
        let n_v = 4;
        let mesh = triangulate_ring_surface(
            n_u, n_v, true, true,
            |i, j| {
                let u = 2.0 * std::f64::consts::PI * i as f64 / n_u as f64;
                let v = j as f64 / n_v as f64;
                let r = 3.0 * v.sin();
                Point3d::new(r * u.cos(), r * u.sin(), 3.0 * v.cos())
            },
            |i, j| {
                let u = 2.0 * std::f64::consts::PI * i as f64 / n_u as f64;
                let v = j as f64 / n_v as f64;
                let r = 3.0 * v.sin();
                if r.abs() < 1e-10 {
                    Direction3d::new(0.0, 0.0, v.cos().signum()).unwrap_or(Direction3d::Z)
                } else {
                    Direction3d::new(u.cos() * v.sin(), u.sin() * v.sin(), v.cos()).unwrap_or(Direction3d::Z)
                }
            },
            |j| j == 0, // First row is degenerate (north pole)
        );
        // Should have 1 + n_v*n_u vertices (1 pole + n_v normal rows)
        assert_eq!(mesh.vertices.len(), 1 + n_v * n_u);
    }
}

// ============================================================
// Parallel triangulation tests and benchmark (3.5)
// ============================================================

#[cfg(test)]
mod parallel_tests {
    use super::*;
    use draper_geometry::{Surface, CylinderSurface, SphereSurface, Plane};
    use draper_topology::{Face, Shell, Solid};
    use std::sync::{Arc, Mutex};

    /// Helper: create a Solid with multiple faces for parallel testing.
    /// Creates a solid with `n_faces` cylinder faces.
    fn make_multi_face_solid(n_faces: usize) -> Solid {
        let mut faces = Vec::with_capacity(n_faces);
        for _ in 0..n_faces {
            let cyl = CylinderSurface::new_z(5.0);
            faces.push(Face::new_surface_only(Surface::Cylinder(cyl)));
        }
        let shell = Shell::new_closed(faces);
        Solid::new(shell)
    }

    /// Helper: create a Solid with mixed surface types for parallel testing.
    fn make_mixed_solid() -> Solid {
        let mut faces = Vec::new();
        // 4 cylinders
        for _ in 0..4 {
            let cyl = CylinderSurface::new_z(5.0);
            faces.push(Face::new_surface_only(Surface::Cylinder(cyl)));
        }
        // 4 spheres
        for _ in 0..4 {
            let sphere = SphereSurface::new(Point3d::ORIGIN, 5.0);
            faces.push(Face::new_surface_only(Surface::Sphere(sphere)));
        }
        // 4 planes
        for _ in 0..4 {
            faces.push(Face::new_surface_only(Surface::Plane(Plane::xy())));
        }
        let shell = Shell::new_closed(faces);
        Solid::new(shell)
    }

    // NOTE(strict): excluded under --features strict — the synthetic mixed
    // solid contains degenerate sliver faces (e.g. Plane #80 with a collapsed
    // boundary) that strict mode correctly treats as errors; this test only
    // smoke-checks cache construction, not watertightness.
    #[cfg(not(feature = "strict"))]
    #[test]
    fn test_parallel_produces_same_vertex_count() {
        let solid = make_mixed_solid();

        let mut params_seq = TriangulationParams::default();
        params_seq.parallel = false;
        let mesh_seq = triangulate_solid(&solid, &params_seq);

        let mut params_par = TriangulationParams::default();
        params_par.parallel = true;
        let mesh_par = triangulate_solid(&solid, &params_par);

        // Both should produce the same number of vertices and triangles
        // (post-processing might differ slightly, but counts should match)
        assert_eq!(
            mesh_seq.vertices.len(),
            mesh_par.vertices.len(),
            "Sequential and parallel should produce same vertex count"
        );
        assert_eq!(
            mesh_seq.triangles.len(),
            mesh_par.triangles.len(),
            "Sequential and parallel should produce same triangle count"
        );
    }

    #[test]
    fn test_parallel_with_progress_callback() {
        let solid = make_multi_face_solid(8);

        let progress_log = Arc::new(Mutex::new(Vec::new()));
        let progress_log_clone = progress_log.clone();

        let mut params = TriangulationParams::default();
        params.parallel = true;
        params.progress_callback = Some(Arc::new(move |completed, total| {
            progress_log_clone.lock().unwrap().push((completed, total));
        }));

        let mesh = triangulate_solid(&solid, &params);

        // Should have produced some triangles
        assert!(mesh.triangles.len() > 0, "Parallel triangulation should produce triangles");

        // Progress callback should have been called
        let log = progress_log.lock().unwrap();
        assert!(log.len() > 0, "Progress callback should have been called");
        // Total should match number of faces
        assert_eq!(log[0].1, 8, "Total faces should be 8");
    }

    #[test]
    fn test_parallel_empty_solid() {
        // A solid with no faces should return empty mesh
        let faces: Vec<Face> = vec![];
        let shell = Shell::new_closed(faces);
        let solid = Solid::new(shell);

        let mut params = TriangulationParams::default();
        params.parallel = true;
        let mesh = triangulate_solid(&solid, &params);

        assert_eq!(mesh.vertices.len(), 0);
        assert_eq!(mesh.triangles.len(), 0);
    }

    #[test]
    fn test_parallel_default_is_sequential() {
        let params = TriangulationParams::default();
        assert!(!params.parallel, "Default should be sequential (parallel=false)");
        assert!(params.progress_callback.is_none(), "Default should have no progress callback");
    }

    #[test]
    fn test_merge_meshes_parallel() {
        // Test the merge function directly
        let mut m1 = TriangleMesh::new();
        m1.add_vertex(Point3d::new(0.0, 0.0, 0.0));
        m1.add_vertex(Point3d::new(1.0, 0.0, 0.0));
        m1.add_vertex(Point3d::new(0.0, 1.0, 0.0));
        m1.add_triangle(0, 1, 2);

        let mut m2 = TriangleMesh::new();
        m2.add_vertex(Point3d::new(0.0, 0.0, 1.0));
        m2.add_vertex(Point3d::new(1.0, 0.0, 1.0));
        m2.add_vertex(Point3d::new(0.0, 1.0, 1.0));
        m2.add_triangle(0, 1, 2);

        let merged = merge_meshes_sequential(&[m1, m2], 1e-10);

        assert_eq!(merged.vertices.len(), 6, "Should have 6 vertices");
        assert_eq!(merged.triangles.len(), 2, "Should have 2 triangles");
        // Second triangle's indices should be offset by 3
        assert_eq!(merged.triangles[1], [3, 4, 5], "Second triangle should have offset indices");
    }

    // NOTE(strict): excluded under --features strict — the synthetic solid
    // leaves >1% boundary after conservative weld, so strict mode refuses
    // the aggressive-weld masking layer this test tolerates.
    #[cfg(not(feature = "strict"))]
    #[test]
    fn test_benchmark_sequential_vs_parallel() {
        // Simple benchmark: time both paths and print results.
        // This is a test, not a rigorous benchmark — use criterion for proper benchmarks.
        let solid = make_multi_face_solid(50);

        // Sequential
        let mut params_seq = TriangulationParams::default();
        params_seq.parallel = false;
        let start_seq = std::time::Instant::now();
        let _mesh_seq = triangulate_solid(&solid, &params_seq);
        let elapsed_seq = start_seq.elapsed();

        // Parallel
        let mut params_par = TriangulationParams::default();
        params_par.parallel = true;
        let start_par = std::time::Instant::now();
        let _mesh_par = triangulate_solid(&solid, &params_par);
        let elapsed_par = start_par.elapsed();

        eprintln!(
            "\n[3.5 Benchmark] Sequential: {:.2}ms, Parallel: {:.2}ms ({} faces)",
            elapsed_seq.as_secs_f64() * 1000.0,
            elapsed_par.as_secs_f64() * 1000.0,
            solid.faces().len(),
        );

        // Both should produce valid results (no assertion on speed — CI may have 1 core)
    }

    // NOTE(strict): excluded under --features strict — smoke test on the
    // synthetic mixed solid (contains degenerate sliver faces).
    #[cfg(not(feature = "strict"))]
    #[test]
    fn test_edge_sample_cache_build() {
        // Smoke test: triangulate a mixed solid to ensure the edge cache
        // (formerly EdgeSampleCache, now EdgeDiscretizationCache) builds without errors.
        let solid = make_mixed_solid();
        let params = TriangulationParams::default();
        let mesh = triangulate_solid(&solid, &params);
        // The mesh should have at least some vertices and triangles.
        assert!(mesh.vertex_count() > 0, "mesh should have vertices");
        assert!(mesh.triangle_count() > 0, "mesh should have triangles");
    }
}

// ============================================================
// Phase 1.2: Chunked BREP Triangulator
//
// Incremental triangulation that respects a time budget per frame.
// This prevents the browser from freezing when loading large STEP files.
// Designed for 60/120 FPS — each frame processes as many faces as
// possible within the time budget (default: 8ms for 120 FPS).
// ============================================================

/// Result of a single frame of chunked triangulation.
#[derive(Debug, Clone)]
pub enum ChunkResult {
    /// Triangulation is still in progress. Contains the partial mesh built so far.
    InProgress {
        /// Number of faces processed so far.
        faces_completed: usize,
        /// Total number of faces to process.
        faces_total: usize,
    },
    /// Triangulation is complete. Contains the final mesh.
    Complete(TriangleMesh),
}

/// Incremental BREP triangulator that processes faces in time-bounded chunks.
///
/// # Usage
/// ```ignore
/// let mut triangulator = ChunkedBrepTriangulator::new(solid, params, Duration::from_millis(8));
/// loop {
///     match triangulator.process_frame() {
///         ChunkResult::InProgress { faces_completed, faces_total } => {
///             // Update UI progress bar
///             update_progress(faces_completed, faces_total);
///             // Yield to the browser for rendering
///         }
///         ChunkResult::Complete(mesh) => {
///             // All faces done — display the mesh
///             display_mesh(mesh);
///             break;
///         }
///     }
/// }
/// ```
///
/// # Design
/// - **Time-budgeted**: Each `process_frame()` call processes as many faces as
///   possible within the configured time budget, then returns control.
/// - **Watertight by construction**: Uses the same edge cache and dedup strategy
///   as the sequential path, ensuring shared edges produce bit-identical vertices.
/// - **Progress reporting**: Returns the number of faces completed vs total.
/// - **No locking**: The edge cache is pre-populated before chunked processing
///   begins, so it's read-only during face triangulation.
pub struct ChunkedBrepTriangulator {
    /// The solid being triangulated.
    faces: Vec<Face>,
    /// Triangulation parameters.
    params: TriangulationParams,
    /// Pre-populated edge cache (read-only during chunked processing).
    cache: EdgeDiscretizationCache,
    /// Vertex deduplication map (accumulated across chunks, bit-exact only).
    dedup_map: crate::mesh::VertexDedupMap,
    /// Accumulated mesh from all processed faces.
    partial_mesh: TriangleMesh,
    /// Index of the next face to process.
    next_face_idx: usize,
    /// Total number of faces.
    total_faces: usize,
    /// Time budget per frame.
    time_budget: std::time::Duration,
    /// Whether triangulation is complete.
    is_complete: bool,
    /// Reference solid for smooth_normals_adaptive on finalization.
    solid: Solid,
    /// Per-frame timing statistics (last frame only).
    last_frame_time_ms: f64,
}

impl ChunkedBrepTriangulator {
    /// Create a new chunked triangulator for the given solid.
    ///
    /// Pre-populates the edge cache fully (3D points + UV coordinates) so that
    /// each `process_frame()` call only performs face triangulation — no lazy UV
    /// computation can stall the frame budget. The cache is read-only after this.
    ///
    /// # Arguments
    /// * `solid` — The solid to triangulate.
    /// * `params` — Triangulation parameters (max_deviation, detail_level, etc.).
    /// * `time_budget` — Maximum time to spend per `process_frame()` call.
    ///   Recommended: 8ms for 120 FPS, 16ms for 60 FPS.
    pub fn new(solid: &Solid, params: TriangulationParams, time_budget: std::time::Duration) -> Self {
        // Compute adaptive tolerance from the solid's bounding box
        let bbox = solid_bounding_box(solid);
        let mut cache = EdgeDiscretizationCache::with_adaptive_tolerance(
            &bbox.0, &bbox.1, EDGE_SAMPLES,
        );

        // Pre-populate the edge cache FULLY (3D + UV for all faces).
        // This ensures that process_frame() only does face triangulation,
        // never lazy UV computation that could blow the frame budget.
        cache.pre_populate_for_solid_full(solid, EDGE_SAMPLES);

        // Get tolerance before moving cache into the struct
        let adaptive_tol = cache.adaptive_tolerance().merge_tolerance();

        // Collect faces and sort by estimated complexity (complex faces first).
        // This gives better progressive rendering: the viewer sees large curved
        // faces appear early, while small planar faces fill in last.
        let mut faces: Vec<Face> = solid.faces().into_iter().cloned().collect();
        faces.sort_by(|a, b| {
            let complexity_a = estimate_face_complexity(a);
            let complexity_b = estimate_face_complexity(b);
            complexity_b.cmp(&complexity_a) // Descending: complex first
        });

        let total_faces = faces.len();

        Self {
            faces,
            params,
            cache,
            dedup_map: crate::mesh::VertexDedupMap::with_tolerance(adaptive_tol),
            partial_mesh: TriangleMesh::new(),
            next_face_idx: 0,
            total_faces,
            time_budget,
            is_complete: false,
            solid: solid.clone(),
            last_frame_time_ms: 0.0,
        }
    }

    /// Create a new chunked triangulator with a pre-populated, Arc-wrapped cache.
    ///
    /// Use this when the cache has already been populated (e.g., by a previous
    /// parallel triangulation call). Avoids redundant cache population.
    pub fn with_cache(
        solid: &Solid,
        params: TriangulationParams,
        time_budget: std::time::Duration,
        cache: EdgeDiscretizationCache,
    ) -> Self {
        // Get tolerance before moving cache into the struct
        let adaptive_tol = cache.adaptive_tolerance().merge_tolerance();

        let mut faces: Vec<Face> = solid.faces().into_iter().cloned().collect();
        faces.sort_by(|a, b| {
            let complexity_a = estimate_face_complexity(a);
            let complexity_b = estimate_face_complexity(b);
            complexity_b.cmp(&complexity_a)
        });

        let total_faces = faces.len();

        Self {
            faces,
            params,
            cache,
            dedup_map: crate::mesh::VertexDedupMap::with_tolerance(adaptive_tol),
            partial_mesh: TriangleMesh::new(),
            next_face_idx: 0,
            total_faces,
            time_budget,
            is_complete: false,
            solid: solid.clone(),
            last_frame_time_ms: 0.0,
        }
    }

    /// Process one frame of triangulation, respecting the time budget.
    ///
    /// Processes as many faces as possible within the time budget, then returns.
    /// Since the edge cache is fully pre-populated (3D + UV), no lazy computation
    /// can stall the frame — each face triangulation is bounded by the face's
    /// geometric complexity alone.
    pub fn process_frame(&mut self) -> ChunkResult {
        if self.is_complete {
            return ChunkResult::Complete(self.partial_mesh.clone());
        }

        let start = Instant::now();
        let mut faces_this_frame = 0usize;

        while self.next_face_idx < self.total_faces {
            // Check time budget before processing each face
            let elapsed = start.elapsed();
            if elapsed >= self.time_budget {
                self.last_frame_time_ms = elapsed.as_secs_f64() * 1000.0;
                log::trace!(
                    "Chunked frame: {} faces in {:.1}ms (budget: {:.0}ms)",
                    faces_this_frame, self.last_frame_time_ms,
                    self.time_budget.as_secs_f64() * 1000.0,
                );
                return ChunkResult::InProgress {
                    faces_completed: self.next_face_idx,
                    faces_total: self.total_faces,
                };
            }

            let face = &self.faces[self.next_face_idx];
            // C5 Stage 7.6: stage on the explicit-edge vehicle (store-resolved
            // instance edges via `self.solid`) before entering the pipeline.
            let staged = stage_solid_face(&self.solid, face);
            let face_mesh = triangulate_face_impl(&staged, &self.params, &self.cache);
            self.partial_mesh.merge_deduplicating(&face_mesh, &mut self.dedup_map);
            self.next_face_idx += 1;
            faces_this_frame += 1;
        }

        // All faces processed — finalize
        filter_degenerate_triangles(&mut self.partial_mesh, 1e-10);

        // Smooth normals with adaptive crease angle (same as sequential/parallel paths)
        crate::watertight::smooth_normals_adaptive(&mut self.partial_mesh, &self.solid);

        // Validate watertightness
        let report = crate::watertight::validate_watertight(&self.partial_mesh, false);
        if !report.is_watertight() {
            let _adaptive_tol = self.cache.adaptive_tolerance().merge_tolerance();
            let boundary_pct = if report.edge_count > 0 {
                report.boundary_edge_count as f64 / report.edge_count as f64 * 100.0
            } else {
                0.0
            };
            log::error!(
                "BUG: Chunked triangulation not watertight: {} boundary edges ({:.2}%) (V={}, E={}, F={})",
                report.boundary_edge_count, boundary_pct,
                report.vertex_count, report.edge_count, report.triangle_count,
            );
        } else {
            log::info!(
                "Chunked triangulation watertight ✓ ({} interior edges, {} triangles)",
                report.interior_edge_count, report.triangle_count,
            );
        }

        // Log dedup stats
        let (exact_hits, _tolerance_hits, misses) = self.dedup_map.stats();
        let total_lookups = exact_hits + misses;
        if total_lookups > 0 {
            log::info!(
                "Chunked dedup: {} bit-exact [{:.1}%], {} misses",
                exact_hits, exact_hits as f64 / total_lookups as f64 * 100.0,
                misses,
            );
        }

        self.last_frame_time_ms = start.elapsed().as_secs_f64() * 1000.0;
        self.is_complete = true;
        ChunkResult::Complete(self.partial_mesh.clone())
    }

    /// Get the current progress as (faces_completed, faces_total).
    pub fn progress(&self) -> (usize, usize) {
        (self.next_face_idx, self.total_faces)
    }

    /// Check if triangulation is complete.
    pub fn is_complete(&self) -> bool {
        self.is_complete
    }

    /// Get the partial mesh built so far (for progressive rendering).
    ///
    /// Returns `None` if no faces have been processed yet.
    pub fn partial_mesh(&self) -> Option<&TriangleMesh> {
        if self.next_face_idx > 0 {
            Some(&self.partial_mesh)
        } else {
            None
        }
    }

    /// Get the time spent in the last `process_frame()` call, in milliseconds.
    ///
    /// Useful for adaptive frame budgeting: if `last_frame_time_ms` is consistently
    /// well below the budget, you can reduce the budget or process more aggressively.
    pub fn last_frame_time_ms(&self) -> f64 {
        self.last_frame_time_ms
    }

    /// Change the LOD (Level of Detail) for remaining unprocessed faces.
    ///
    /// This is useful for progressive rendering where the viewer starts at a
    /// distance (low LOD) and zooms in (high LOD). The already-processed
    /// faces keep their original LOD; only subsequent faces use the new params.
    ///
    /// # Arguments
    /// * `lod` — LOD value in [0.0, 1.0]. See [`TriangulationParams::for_lod`].
    pub fn set_lod(&mut self, lod: f64) {
        self.params = TriangulationParams::for_lod(lod);
    }

    /// Change the detail level for remaining unprocessed faces.
    ///
    /// Unlike `set_lod`, this preserves the current base parameters and only
    /// scales the `detail_level`, `angular_samples`, `height_samples`, and
    /// `max_face_triangles` proportionally. Use this when you want to keep
    /// custom `max_deviation` or other settings while adjusting detail.
    pub fn set_detail_level(&mut self, detail_level: f64) {
        self.params = self.params.with_detail_level(detail_level);
    }

    /// Get the current detail level.
    pub fn detail_level(&self) -> f64 {
        self.params.detail_level
    }

    /// Progress as a fraction in [0.0, 1.0].
    ///
    /// Useful for progress bars and adaptive quality decisions.
    /// Returns 1.0 when the triangulation is complete.
    pub fn progress_fraction(&self) -> f64 {
        if self.total_faces == 0 {
            1.0
        } else {
            self.next_face_idx as f64 / self.total_faces as f64
        }
    }

    /// Take ownership of the final mesh, consuming the triangulator.
    ///
    /// # Panics
    /// Panics if the triangulation is not yet complete.
    pub fn into_mesh(self) -> TriangleMesh {
        assert!(self.is_complete, "Triangulation not yet complete — call process_frame() until it returns ChunkResult::Complete");
        self.partial_mesh
    }

    /// Get the current time budget per frame.
    pub fn time_budget(&self) -> std::time::Duration {
        self.time_budget
    }

    /// Set a new time budget per frame.
    ///
    /// Can be called between frames to adapt to changing frame rates.
    /// For example, if the frame rate drops from 120fps to 60fps,
    /// increase the budget from 8ms to 16ms.
    pub fn set_time_budget(&mut self, budget: std::time::Duration) {
        self.time_budget = budget;
    }

    /// Get the current triangulation parameters.
    pub fn params(&self) -> &TriangulationParams {
        &self.params
    }

    /// Set new triangulation parameters for remaining faces.
    ///
    /// This is a general-purpose alternative to `set_lod()` and
    /// `set_detail_level()`. Allows changing any parameter (e.g.,
    /// `max_deviation`, `max_face_triangles`) for subsequent faces.
    pub fn set_params(&mut self, params: TriangulationParams) {
        self.params = params;
    }
}

/// Estimate the complexity of a face for sorting purposes.
///
/// Higher complexity → should be processed earlier for better progressive rendering.
/// NURBS faces are the most complex (project_point is expensive), followed by
/// curved analytic surfaces, then planes (cheapest).
fn estimate_face_complexity(face: &Face) -> u32 {
    if let Some(ref surface) = face.surface {
        match surface {
            Surface::Nurbs(_) => 100,
            Surface::Torus(_) => 60,
            Surface::Sphere(_) => 50,
            Surface::Cylinder(_) => 40,
            Surface::Cone(_) => 40,
            Surface::Revolution(_) => 70,
            Surface::Extrusion(_) => 30,
            Surface::Plane(_) => 10,
            Surface::Offset(_) => 80,
            Surface::Ruled(_) => 50,
        }
    } else {
        0
    }
}

// ============================================================
// Phase 2.2: Fallback Surface Triangulation
// ============================================================
//
// When the primary surface-specific triangulation returns an empty mesh,
// these fallback strategies provide graceful degradation. The goal is
// to always produce a visible mesh rather than silently dropping a face,
// even if the mesh is only an approximation.
//
// Three-tier strategy (in order of decreasing quality):
//
// 1. ApproximatePlane — fit a plane through boundary points and ear-clip.
//    Best quality for near-planar faces. Works for faces with holes.
//
// 2. BoundaryFan — fan-triangulate from the centroid of boundary points.
//    Works for any face shape but may produce degenerate triangles on
//    highly concave boundaries. Does not handle holes.
//
// 3. SurfacePointSample — sample surface.point_at() on a regular UV grid.
//    Only works when face.surface is present. Produces a rough grid mesh
//    without proper trimming. Last resort for curved surfaces.
//


/// 3D planar fallback for NURBS faces with bad UV projection.
///
/// This function is called when the NURBS UV projection error exceeds 1e-3,
/// meaning the UV coordinates are unreliable for earcutr triangulation.
/// Instead of using bad UVs, it:
///
/// 1. Takes the bit-identical 3D boundary points from the edge cache
/// 2. Fits a best-fit plane through the boundary points (PCA-based)
/// 3. Projects boundary points onto that plane → 2D coordinates
/// 4. Runs earcutr in 2D (handles holes natively)
/// 5. Builds triangles using the ORIGINAL 3D coordinates (not projected)
///
/// This preserves watertightness because:
/// - Boundary 3D points come from the edge cache (bit-identical across faces)
/// - earcutr preserves boundary edges (no boundary vertex skipped)
/// - No interior Steiner points are added (only boundary vertices used)
///
/// The trade-off: the mesh is flat (planar) instead of curved, but it's
/// watertight and non-manifold-free. For high-curvature NURBS where UV
/// projection fails, this is strictly better than producing garbage.
fn triangulate_face_3d_planar_fallback(
    face: &StagedFace,
    boundary_3d: &[Point3d],
    holes_3d: &[Vec<Point3d>],
    _params: &TriangulationParams,
) -> TriangleMesh {
    if boundary_3d.len() < 3 {
        return TriangleMesh::new();
    }

    // Step 1: Compute centroid
    let n = boundary_3d.len() as f64;
    let cx = boundary_3d.iter().map(|p| p.x).sum::<f64>() / n;
    let cy = boundary_3d.iter().map(|p| p.y).sum::<f64>() / n;
    let cz = boundary_3d.iter().map(|p| p.z).sum::<f64>() / n;
    let centroid = Point3d::new(cx, cy, cz);

    // Step 2: Compute best-fit plane normal via PCA
    // Find the normal as the eigenvector with smallest eigenvalue of the
    // covariance matrix. Use cross-product approach for simplicity — it
    // works well for boundary loops which are typically near-planar on
    // the surface boundary.
    let v1 = Point3d::new(
        boundary_3d[1].x - boundary_3d[0].x,
        boundary_3d[1].y - boundary_3d[0].y,
        boundary_3d[1].z - boundary_3d[0].z,
    );
    let mut normal = None;
    for i in 2..boundary_3d.len() {
        let v2 = Point3d::new(
            boundary_3d[i].x - boundary_3d[0].x,
            boundary_3d[i].y - boundary_3d[0].y,
            boundary_3d[i].z - boundary_3d[0].z,
        );
        let nx = v1.y * v2.z - v1.z * v2.y;
        let ny = v1.z * v2.x - v1.x * v2.z;
        let nz = v1.x * v2.y - v1.y * v2.x;
        let len = (nx * nx + ny * ny + nz * nz).sqrt();
        if len > 1e-10 {
            normal = Direction3d::new(nx / len, ny / len, nz / len);
            if normal.is_some() {
                break;
            }
        }
    }

    let normal = match normal {
        Some(n) => n,
        None => {
            // All points collinear — can't form a plane, use fan fallback
            log::warn!(
                "3D planar fallback: boundary points collinear (face {}) — using fan",
                face.id
            );
            return fallback_boundary_fan(face, boundary_3d)
                .unwrap_or_else(TriangleMesh::new);
        }
    };

    let plane = Plane::from_origin_and_normal(centroid, normal);

    // Step 3: Project boundary points onto plane → 2D
    let project = |p: &Point3d| -> Point2d {
        let dx = p.x - plane.origin.x;
        let dy = p.y - plane.origin.y;
        let dz = p.z - plane.origin.z;
        Point2d::new(
            dx * plane.u_dir.x + dy * plane.u_dir.y + dz * plane.u_dir.z,
            dx * plane.v_dir.x + dy * plane.v_dir.y + dz * plane.v_dir.z,
        )
    };

    let outer_2d: Vec<Point2d> = boundary_3d.iter().map(|p| project(p)).collect();
    let holes_2d: Vec<Vec<Point2d>> = holes_3d.iter()
        .map(|h| h.iter().map(|p| project(p)).collect())
        .collect();

    // Step 4: Run earcutr in 2D
    let mut mesh = TriangleMesh::new();
    let forward = face.forward;

    if holes_2d.is_empty() {
        // No holes — use earcutr for robust triangulation
        if let Some(m) = earcutr_triangulate_planar(
            &outer_2d, boundary_3d, &[], &[], forward, plane.normal,
        ) {
            mesh = m;
        } else {
            // Fallback to ear_clip
            let triangles = ear_clip(&outer_2d);
            for p in boundary_3d {
                mesh.add_vertex(*p);
            }
            for tri in &triangles {
                if forward {
                    mesh.add_triangle(tri[0], tri[1], tri[2]);
                } else {
                    mesh.add_triangle(tri[0], tri[2], tri[1]);
                }
            }
        }
    } else {
        // Has holes — use earcutr with holes
        if let Some(m) = earcutr_triangulate_planar(
            &outer_2d, boundary_3d, &holes_2d, holes_3d, forward, plane.normal,
        ) {
            mesh = m;
        } else {
            // Fallback: merge holes into polygon + ear_clip
            let (merged_2d, merged_3d) = merge_holes_into_polygon_planar(
                &outer_2d, boundary_3d, &holes_2d, holes_3d,
            );
            let triangles = ear_clip(&merged_2d);
            for p in &merged_3d {
                mesh.add_vertex(*p);
            }
            for tri in &triangles {
                if forward {
                    mesh.add_triangle(tri[0], tri[1], tri[2]);
                } else {
                    mesh.add_triangle(tri[0], tri[2], tri[1]);
                }
            }
        }
    }

    log::info!(
        "3D planar fallback: face {} → {} verts, {} tris (holes={})",
        face.id, mesh.vertex_count(), mesh.triangle_count(), holes_3d.len()
    );

    mesh
}

/// Fallback tier 2: Fan-triangulate from the centroid of boundary points.
///
/// This is the simplest possible triangulation: connect each boundary
/// edge to the centroid. It works for any face shape but produces
/// degenerate triangles on concave boundaries and does not handle holes.
/// Use only as a last resort before the empty-mesh fallback.
fn fallback_boundary_fan(face: &StagedFace, boundary_3d: &[Point3d]) -> Option<TriangleMesh> {
    if boundary_3d.len() < 3 {
        return None;
    }

    // Compute centroid
    let n = boundary_3d.len() as f64;
    let cx = boundary_3d.iter().map(|p| p.x).sum::<f64>() / n;
    let cy = boundary_3d.iter().map(|p| p.y).sum::<f64>() / n;
    let cz = boundary_3d.iter().map(|p| p.z).sum::<f64>() / n;
    let centroid = crate::edge_cache::deterministic_round_point(Point3d::new(cx, cy, cz));

    let mut mesh = TriangleMesh::new();

    // Add centroid as vertex 0
    mesh.add_vertex(centroid);

    // Add boundary vertices starting from index 1
    for p in boundary_3d {
        mesh.add_vertex(*p);
    }

    let n_pts = boundary_3d.len() as u32;
    let forward = face.forward;

    // Fan triangulation: centroid → boundary[i] → boundary[i+1]
    for i in 0..n_pts {
        let i_next = (i + 1) % n_pts;
        if forward {
            mesh.add_triangle(0, 1 + i, 1 + i_next);
        } else {
            mesh.add_triangle(0, 1 + i_next, 1 + i);
        }
    }

    // Check that we produced valid triangles (non-degenerate)
    let valid_count = mesh.triangles.iter().filter(|tri| {
        tri[0] != tri[1] && tri[1] != tri[2] && tri[0] != tri[2]
    }).count();

    if valid_count == 0 {
        None
    } else {
        Some(mesh)
    }
}


#[cfg(test)]
mod adaptive_lod_tests {
    use super::*;

    #[test]
    fn test_adaptive_lod_budget_computation() {
        // With LOD 1.0 (detail_level=1.0) and 100 faces:
        // total_budget = 1.0 * 100_000 = 100_000
        // per_face = 100_000 / 100 = 1000
        let mut params = TriangulationParams::for_lod(1.0);
        params.adaptive_lod_enabled = true;
        let budget = params.compute_target_triangles_per_face(100);
        assert_eq!(budget, Some(1000));
    }

    #[test]
    fn test_adaptive_lod_low_detail() {
        // With LOD 0.5 (detail_level=0.625) and 200 faces:
        // total_budget = 0.625 * 100_000 = 62_500
        // per_face = 62_500 / 200 = 312
        let mut params = TriangulationParams::for_lod(0.5);
        params.adaptive_lod_enabled = true;
        let budget = params.compute_target_triangles_per_face(200);
        assert_eq!(budget, Some(312));
    }

    #[test]
    fn test_adaptive_lod_minimum_floor() {
        // With very many faces, per-face budget should never go below 4
        let mut params = TriangulationParams::for_lod(0.1);
        params.adaptive_lod_enabled = true;
        let budget = params.compute_target_triangles_per_face(1_000_000);
        assert!(budget.unwrap() >= 4, "budget should be at least 4, got {:?}", budget);
    }

    #[test]
    fn test_adaptive_lod_capped_by_max_face_triangles() {
        // With very few faces, budget should not exceed max_face_triangles
        let mut params = TriangulationParams::for_lod(1.0);
        params.adaptive_lod_enabled = true;
        let max_ft = params.max_face_triangles;
        let budget = params.compute_target_triangles_per_face(5);
        // 100_000 / 5 = 20_000, but max_face_triangles at LOD 1.0 = 8000
        assert_eq!(budget, Some(max_ft));
        assert!(budget.unwrap() <= max_ft);
    }

    #[test]
    fn test_adaptive_lod_disabled_returns_none() {
        let params = TriangulationParams::for_lod(1.0);
        // adaptive_lod_enabled = false by default
        let budget = params.compute_target_triangles_per_face(100);
        assert_eq!(budget, None);
    }

    #[test]
    fn test_with_adaptive_lod_sets_fields() {
        let mut params = TriangulationParams::for_lod(0.5);
        assert!(!params.adaptive_lod_enabled);
        assert_eq!(params.target_triangles_per_face, None);

        params.with_adaptive_lod(100);

        assert!(params.adaptive_lod_enabled);
        assert!(params.target_triangles_per_face.is_some());
        assert_eq!(params.keep_ratio, 1.0); // No decimation when adaptive
        // max_face_triangles should be capped to target
        assert_eq!(params.max_face_triangles, params.target_triangles_per_face.unwrap());
    }

    #[test]
    fn test_adaptive_lod_preview_quality() {
        // Preview (LOD 0.15, detail_level ≈ 0.36) with 50 faces:
        // total_budget ≈ 36_250, per_face ≈ 725
        let mut params = TriangulationParams::for_lod(0.15);
        params.adaptive_lod_enabled = true;
        let budget = params.compute_target_triangles_per_face(50);
        let expected = ((0.3625_f64 * 100_000.0).round() as usize / 50).max(4);
        assert_eq!(budget, Some(expected.min(params.max_face_triangles)));
    }

    #[test]
    fn test_default_params_no_adaptive_lod() {
        let params = TriangulationParams::default();
        assert!(!params.adaptive_lod_enabled);
        assert_eq!(params.target_triangles_per_face, None);
        assert_eq!(params.keep_ratio, 1.0);
    }

    #[test]
    fn test_adaptive_lod_zero_face_count() {
        let mut params = TriangulationParams::for_lod(1.0);
        params.adaptive_lod_enabled = true;
        let budget = params.compute_target_triangles_per_face(0);
        assert_eq!(budget, None); // Guard against division by zero
    }

    // ── face_area_budget_multiplier tests (task 1.1.4) ─────────────

    #[test]
    fn test_face_area_budget_tiny_face() {
        // Face < 1% of bbox → 0.5× budget
        let profile = SteinerBudgetProfile::Desktop;
        let mult = profile.face_area_budget_multiplier(0.005);
        assert!((mult - 0.5).abs() < 1e-10,
            "Tiny face (<1%) should get 0.5× budget, got {}", mult);
    }

    #[test]
    fn test_face_area_budget_medium_face() {
        // Face 1%–25% of bbox → linear interpolation from 0.5× to 1.0×
        let profile = SteinerBudgetProfile::Desktop;
        let mult_at_1pct = profile.face_area_budget_multiplier(0.01);
        let mult_at_25pct = profile.face_area_budget_multiplier(0.25);
        assert!((mult_at_1pct - 0.5).abs() < 1e-10,
            "At 1% should be 0.5×, got {}", mult_at_1pct);
        assert!((mult_at_25pct - 1.0).abs() < 1e-10,
            "At 25% should be 1.0×, got {}", mult_at_25pct);
        // Midpoint (13%) should be ~0.75
        let mult_at_13pct = profile.face_area_budget_multiplier(0.13);
        assert!((mult_at_13pct - 0.75).abs() < 0.02,
            "At 13% should be ~0.75×, got {}", mult_at_13pct);
    }

    #[test]
    fn test_face_area_budget_large_face() {
        // Face > 25% of bbox → up to 2.0× budget
        let profile = SteinerBudgetProfile::Desktop;
        let mult_at_50pct = profile.face_area_budget_multiplier(0.50);
        let mult_at_100pct = profile.face_area_budget_multiplier(1.0);
        assert!(mult_at_50pct > 1.0 && mult_at_50pct < 2.0,
            "At 50% should be between 1.0 and 2.0, got {}", mult_at_50pct);
        assert!((mult_at_100pct - 2.0).abs() < 1e-10,
            "At 100% should be 2.0×, got {}", mult_at_100pct);
    }

    #[test]
    fn test_face_area_budget_zero_and_negative() {
        let profile = SteinerBudgetProfile::Desktop;
        // Zero → 0.5× (treated as tiny face)
        assert!((profile.face_area_budget_multiplier(0.0) - 0.5).abs() < 1e-10);
        // Negative → clamped to 0 → 0.5×
        assert!((profile.face_area_budget_multiplier(-0.5) - 0.5).abs() < 1e-10);
        // > 1.0 → clamped to 1.0 → 2.0×
        assert!((profile.face_area_budget_multiplier(5.0) - 2.0).abs() < 1e-10);
    }

    #[test]
    fn test_face_area_budget_consistent_across_profiles() {
        // The multiplier formula is profile-independent (same for Desktop/Tablet/Mobile)
        let desktop = SteinerBudgetProfile::Desktop;
        let tablet = SteinerBudgetProfile::Tablet;
        let mobile = SteinerBudgetProfile::Mobile;
        for fraction in [0.005, 0.01, 0.05, 0.13, 0.25, 0.5, 1.0] {
            assert!((desktop.face_area_budget_multiplier(fraction)
                     - tablet.face_area_budget_multiplier(fraction)).abs() < 1e-10,
                "Desktop/Tablet mismatch at fraction={}", fraction);
            assert!((desktop.face_area_budget_multiplier(fraction)
                     - mobile.face_area_budget_multiplier(fraction)).abs() < 1e-10,
                "Desktop/Mobile mismatch at fraction={}", fraction);
        }
    }

    #[test]
    fn test_bbox_surface_area_propagation() {
        // Verify that bbox_surface_area is None by default and Some after
        // being set, and that it flows through for_lod() correctly.
        let mut params = TriangulationParams::for_lod(1.0);
        assert_eq!(params.bbox_surface_area, None,
            "Default bbox_surface_area should be None");
        params.bbox_surface_area = Some(1000.0);
        assert_eq!(params.bbox_surface_area, Some(1000.0));
    }
}

#[cfg(test)]
mod torus_strip_tests {
    use super::*;

    /// session-66: the two-pointer zipper band must be a watertight annulus
    /// between two cyclic rings with ARBITRARY (different) angle partitions.
    /// Invariants: every ring edge appears exactly once (band boundary),
    /// every other edge exactly twice (internal), χ = 0, no degenerate tris.
    #[test]
    fn zipper_band_watertight_annulus_mismatched_partitions() {
        let n_a = 8usize;
        let n_b = 5usize; // deliberately mismatched partitions
        let lower: Vec<(f64, u32)> = (0..n_a)
            .map(|i| {
                let ang = 2.0 * PI * i as f64 / n_a as f64;
                (ang, i as u32)
            })
            .collect();
        let upper: Vec<(f64, u32)> = (0..n_b)
            .map(|i| {
                // offset phase to stress the tie handling
                let ang = (2.0 * PI * i as f64 / n_b as f64 + 0.3).rem_euclid(2.0 * PI);
                (ang, (n_a + i) as u32)
            })
            .collect();

        let mut mesh = TriangleMesh::new();
        zipper_band(&lower, &upper, true, &mut mesh);

        assert!(!mesh.triangles.is_empty(), "band must have triangles");
        for t in &mesh.triangles {
            assert!(t[0] != t[1] && t[1] != t[2] && t[0] != t[2],
                "degenerate triangle {:?}", t);
        }

        // edge census
        use std::collections::HashMap;
        let mut ec: HashMap<(u32, u32), usize> = HashMap::new();
        for t in &mesh.triangles {
            for (u, v) in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
                *ec.entry((u.min(v), u.max(v))).or_insert(0) += 1;
            }
        }
        let bnd: Vec<_> = ec.iter().filter(|(_, &n)| n == 1).collect();
        let nm: Vec<_> = ec.iter().filter(|(_, &n)| n > 2).collect();
        assert!(nm.is_empty(), "non-manifold edges in band: {:?}", nm);

        // boundary edges must be exactly the ring edges of both rings
        let mut expected: Vec<(u32, u32)> = Vec::new();
        for i in 0..n_a {
            let j = (i + 1) % n_a;
            expected.push((lower[i].1.min(lower[j].1), lower[i].1.max(lower[j].1)));
        }
        for i in 0..n_b {
            let j = (i + 1) % n_b;
            expected.push((upper[i].1.min(upper[j].1), upper[i].1.max(upper[j].1)));
        }
        expected.sort_unstable();
        let mut got: Vec<(u32, u32)> = bnd.iter().map(|(&k, _)| k).collect();
        got.sort_unstable();
        assert_eq!(got, expected,
            "band boundary must be exactly the two rings (coverage hole/overflow)");
        // χ = V - E + F = 0 for the annulus
        let v = (n_a + n_b) as i64;
        let e = ec.len() as i64;
        let f = mesh.triangles.len() as i64;
        assert_eq!(v - e + f, 0,
            "annulus χ must be 0, got V={} E={} F={} χ={}", v, e, f, v - e + f);
    }

    /// session-66: aligned partitions degenerate to the plain quad grid —
    /// 2·n triangles, same invariants.
    #[test]
    fn zipper_band_aligned_is_quad_grid() {
        let n = 12usize;
        let lower: Vec<(f64, u32)> = (0..n)
            .map(|i| (2.0 * PI * i as f64 / n as f64, i as u32))
            .collect();
        let upper: Vec<(f64, u32)> = (0..n)
            .map(|i| (2.0 * PI * i as f64 / n as f64, (n + i) as u32))
            .collect();
        let mut mesh = TriangleMesh::new();
        zipper_band(&lower, &upper, false, &mut mesh);
        assert_eq!(mesh.triangles.len(), 2 * n,
            "aligned rings must produce exactly 2·n triangles (quad grid)");
    }

    /// session-66: detect_torus_meridian_strip must REJECT non-strip shapes
    /// (no holes; partial v-wrap trimmed faces) and ACCEPT the genuine
    /// elbow signature (two full-v-wrap loops at distinct constant u).
    #[test]
    fn detect_rejects_non_strip_shapes() {
        // single loop, no holes -> reject
        let b3: Vec<draper_geometry::Point3d> = (0..8)
            .map(|i| {
                let a = 2.0 * PI * i as f64 / 8.0;
                draper_geometry::Point3d::new(a.cos(), a.sin(), 0.0)
            })
            .collect();
        let buv: Vec<draper_geometry::Point2d> = (0..8)
            .map(|i| {
                let a = 2.0 * PI * i as f64 / 8.0;
                draper_geometry::Point2d::new(0.5, a)
            })
            .collect();
        assert!(detect_torus_meridian_strip(&b3, &buv, &[], &[]).is_none(),
            "no holes -> not a strip");

        // two loops but only PARTIAL v wrap (real trimmed torus face) -> reject
        let partial: Vec<draper_geometry::Point2d> = (0..8)
            .map(|i| {
                let a = 0.1 + 0.3 * i as f64; // span ~2.2 << 1.9π
                draper_geometry::Point2d::new(0.5, a)
            })
            .collect();
        let h3 = b3.clone();
        let hu = partial.clone();
        assert!(detect_torus_meridian_strip(&b3, &partial, &[h3], &[hu]).is_none(),
            "partial wrap -> not a strip");

        // genuine meridian-strip signature -> ACCEPT
        let good_outer: Vec<draper_geometry::Point2d> = (0..12)
            .map(|i| {
                let a = 2.0 * PI * i as f64 / 12.0;
                draper_geometry::Point2d::new(3.927, a)
            })
            .collect();
        let good_hole: Vec<draper_geometry::Point2d> = (0..12)
            .map(|i| {
                let a = (2.0 * PI * i as f64 / 12.0 + 0.1).rem_euclid(2.0 * PI);
                draper_geometry::Point2d::new(4.712, a)
            })
            .collect();
        let outer3: Vec<draper_geometry::Point3d> = (0..12)
            .map(|i| {
                let a = 2.0 * PI * i as f64 / 12.0;
                draper_geometry::Point3d::new(10.0 + a.cos(), a.sin(), 0.0)
            })
            .collect();
        let hole3: Vec<draper_geometry::Point3d> = (0..12)
            .map(|i| {
                let a = (2.0 * PI * i as f64 / 12.0 + 0.1).rem_euclid(2.0 * PI);
                draper_geometry::Point3d::new(20.0 + a.cos(), a.sin(), 0.0)
            })
            .collect();
        let strip = detect_torus_meridian_strip(
            &outer3, &good_outer, &[hole3], &[good_hole],
        )
        .expect("genuine elbow signature must be accepted");
        assert!(strip.wrap_v, "loops wrap v");
        assert!((strip.a - 3.927).abs() < 1e-9 && (strip.b - 4.712).abs() < 1e-9,
            "stack endpoints");
        assert_eq!(strip.ring_a.len(), 12);
        assert_eq!(strip.ring_b.len(), 12);
    }
}

#[cfg(test)]
mod normalize_contiguity_guard_tests {
    use super::*;

    /// session-88 regression: a CONTIGUOUS periodic polygon whose window
    /// simply spans more than half a period (the transmission TRANS_HOUSING
    /// f89 class: a 240° torus fillet band whose cached rim UVs live in
    /// [1.83π, 3.16π]) must pass normalize_uv_polygon UNCHANGED. The
    /// pre-s88 gap-shift tore it at the largest SAMPLING gap and the torn
    /// form hit the proactive seam-split, whose degenerate v-const child
    /// produced a 55%-flipped-winding mesh (2137 fold pairs on f89).
    #[test]
    fn test_contiguous_over_pi_window_untouched() {
        // Band rim: bottom arc v=0.5 from u=5.76..9.90, right edge,
        // top arc v=2.5 back, left edge. All consecutive |du| <= 0.08 —
        // contiguous in the unwrapped window [5.76, 9.90] (span 4.14 > π).
        let mut poly: Vec<Point2d> = Vec::new();
        let n = 50;
        for i in 0..n {
            let u = 5.76 + 4.14 * (i as f64) / ((n - 1) as f64);
            poly.push(Point2d::new(u, 0.5));
        }
        for j in 1..6 {
            let v = 0.5 + 2.0 * (j as f64) / 6.0;
            poly.push(Point2d::new(9.90, v));
        }
        for i in 0..n {
            let u = 9.90 - 4.14 * (i as f64) / ((n - 1) as f64);
            poly.push(Point2d::new(u, 2.5));
        }
        for j in 1..6 {
            let v = 2.5 - 2.0 * (j as f64) / 6.0;
            poly.push(Point2d::new(5.76, v));
        }
        let before = poly.clone();
        normalize_uv_polygon(&mut poly, Some(2.0 * PI), Some(2.0 * PI));
        assert_eq!(
            poly, before,
            "contiguous unwrapped window (>pi span, beyond 2pi) must be \
             returned bit-unchanged by the s88 contiguity guard"
        );
    }

    /// A REAL wrap tear (mixed branches: consecutive loop points jump by
    /// ~±2π — the classic cylinder seam case) must still take the
    /// gap-shift path (the guard must not disable legitimate unwrapping).
    #[test]
    fn test_mixed_branch_tear_still_shifted() {
        // Points near u=6.27 followed by points near u=0.01 (loop order),
        // with a big jump at the transition — the seam-wrap signature.
        let mut poly: Vec<Point2d> = Vec::new();
        for i in 0..10 {
            poly.push(Point2d::new(6.27 - 0.02 * i as f64, 0.1));
        }
        for i in 0..10 {
            poly.push(Point2d::new(0.01 + 0.02 * i as f64, 0.4));
        }
        let before = poly.clone();
        normalize_uv_polygon(&mut poly, Some(2.0 * PI), None);
        assert_ne!(
            poly, before,
            "mixed-branch polygon must still be shifted by the gap path"
        );
        // Result must be contiguous: no consecutive jump over half a period.
        for w in poly.windows(2) {
            assert!(
                (w[1].u - w[0].u).abs() <= PI,
                "normalized polygon must be contiguous, got jump {} -> {}",
                w[0].u,
                w[1].u
            );
        }
        // And the total span must shrink below the period.
        let us: Vec<f64> = poly.iter().map(|p| p.u).collect();
        let span = us.iter().cloned().fold(f64::MIN, f64::max)
            - us.iter().cloned().fold(f64::MAX, f64::min);
        assert!(span < 2.0 * PI, "span must be under one period, got {}", span);
    }
}
