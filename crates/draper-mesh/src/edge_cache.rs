// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 KernelDev
//! Unified edge discretization cache for consistent triangulation.
//!
//! Ensures that shared edges between faces produce **bit-identical** 3D point
//! sequences. This is critical for watertight (gap-free) meshes where adjacent
//! faces must have exactly the same vertices on their common edges.
//!
//! # Architecture: Topology-First Meshing
//!
//! The cache is the cornerstone of the "topology-first" approach:
//! 1. The first face that references an edge triggers its discretization.
//! 2. The resulting 3D points and curve parameters are cached by a **canonical key**
//!    derived from the edge's geometry identity (step_entity_id or TopoId).
//! 3. Subsequent faces that share the same edge receive the *identical* 3D
//!    point sequence, plus UV coordinates computed for their own surface.
//!
//! This eliminates the need for post-hoc `merge_coincident_vertices` and
//! `stitch_boundary_edges`, which were symptoms of inconsistent discretization.
//!
//! # Dual-Key System
//!
//! STEP files identify edges by entity ID (`i64`), while native topology
//! uses `TopoId` (`u64`). The unified cache supports BOTH:
//! - STEP path: key via `step_entity_id` → guarantees identical points for
//!   two ORIENTED_EDGEs sharing the same EDGE_CURVE
//! - Native path: key via `TopoId` → guarantees identical points when the
//!   same Edge object is shared between faces
//!
//! # Deterministic Rounding
//!
//! All 3D points are rounded to a fixed number of significant bits before
//! storage. This ensures that floating-point arithmetic produces the same
//! bit pattern regardless of evaluation order, preventing micro-gaps from
//! accumulating at shared boundaries.

use draper_geometry::{Point3d, Point2d, Direction3d, Curve3d, Curve2d, Surface, tolerance::ToleranceContext};
use draper_topology::{Edge, EdgeStore, Solid, TopoId};
use std::collections::HashMap;

/// Number of mantissa bits to preserve during deterministic rounding.
/// 52 bits = full f64 precision (no rounding).
/// 48 bits = discard lowest 4 bits (~1e-14 relative precision).
/// 40 bits = discard lowest 12 bits (~1e-12 relative precision).
const PRECISION_BITS: u32 = 48;

/// Round an f64 value by truncating low mantissa bits for deterministic results.
/// This ensures that values computed via different floating-point paths
/// (e.g., different parameter orders) produce bit-identical results.
#[inline]
fn deterministic_round(value: f64) -> f64 {
    let bits = value.to_bits();
    let truncate = 52 - PRECISION_BITS;
    if truncate == 0 {
        return value; // Full precision, no rounding
    }
    // Mask off the lowest `truncate` mantissa bits
    let mask = !((1u64 << truncate) - 1);
    f64::from_bits(bits & mask)
}

/// Round a 3D point deterministically.
#[inline]
pub fn deterministic_round_point(p: Point3d) -> Point3d {
    Point3d::new(
        deterministic_round(p.x),
        deterministic_round(p.y),
        deterministic_round(p.z),
    )
}

/// Quantization grid (in millimetres) for axis-origin components when
/// grouping circles by axis. Two circles whose axis origins differ by
/// less than this value are treated as sharing the same axis.
const AXIS_ORIGIN_QUANT: f64 = 1e-4;

/// Quantization grid (radians, applied to direction cosines) for axis
/// direction when grouping circles by axis.
const AXIS_DIR_QUANT: f64 = 1e-4;

/// Quantization grid for NURBS control point coordinates when hashing.
/// Two surfaces whose control points differ by less than this are
/// considered the same surface (for refinement grid sharing).
const NURBS_HASH_QUANT: f64 = 1e-6;

/// Compute a stable hash of a NURBS surface for the purpose of sharing
/// a refinement grid across multiple faces that reference the same
/// underlying surface entity.
///
/// The hash incorporates: degrees, control point positions (quantized),
/// weights (quantized), and knot vectors (quantized). Two surfaces that
/// are geometrically identical (within `NURBS_HASH_QUANT`) produce the
/// same hash, ensuring that faces sharing a NURBS surface in a STEP file
/// receive the SAME interior Steiner grid — which is critical for
/// watertightness when chord-error refinement is enabled.
pub fn nurbs_surface_hash(nurbs: &draper_geometry::NurbsSurface) -> u64 {
    use std::collections::hash_map::DefaultHasher;
    use std::hash::{Hash, Hasher};

    let mut hasher = DefaultHasher::new();

    // Degrees
    nurbs.u_degree.hash(&mut hasher);
    nurbs.v_degree.hash(&mut hasher);

    // Control points (quantized)
    for row in &nurbs.control_points {
        for p in row {
            let qx = (p.x / NURBS_HASH_QUANT).round() as i64;
            let qy = (p.y / NURBS_HASH_QUANT).round() as i64;
            let qz = (p.z / NURBS_HASH_QUANT).round() as i64;
            qx.hash(&mut hasher);
            qy.hash(&mut hasher);
            qz.hash(&mut hasher);
        }
    }

    // Weights (quantized)
    for row in &nurbs.weights {
        for w in row {
            let qw = (w / NURBS_HASH_QUANT).round() as i64;
            qw.hash(&mut hasher);
        }
    }

    // Knots (quantized)
    for k in &nurbs.u_knots {
        let qk = (k / NURBS_HASH_QUANT).round() as i64;
        qk.hash(&mut hasher);
    }
    for k in &nurbs.v_knots {
        let qk = (k / NURBS_HASH_QUANT).round() as i64;
        qk.hash(&mut hasher);
    }

    // Closure flags
    nurbs.u_closed.hash(&mut hasher);
    nurbs.v_closed.hash(&mut hasher);

    hasher.finish()
}

/// Canonical key identifying a circle's axis LINE, quantized so that two
/// circles on the "same" axis (within tolerance) map to the same key.
/// Used by `pre_compute_circle_axis_n` to enforce identical sample
/// counts across all circles on a shared axis — critical for watertightness
/// of cone/cylinder tube faces where bottom and top rings come from DIFFERENT
/// CIRCLE entities with DIFFERENT radii.
///
/// C5 fix: the key identifies the axis LINE, not the (center, normal) pair.
/// Two circles of a cone tube share the axis but have DIFFERENT centers
/// (offset along the axis) and possibly OPPOSITE normals (cap planes face
/// away from each other). Keying on (center, normal) splits them into
/// separate groups, so each got its own radius-dependent sample count
/// (e.g., n=52 for R=5 vs n=36 for R=2.5) — the tube triangulation then
/// discarded the cached top ring (`use_cached_top=false`) and generated
/// analytic vertices that no longer matched the cap face's cached ring →
/// boundary-edge cracks around the shared circle (nist_cone 12.44%).
///
/// Canonicalization:
/// 1. Direction: flip `normal` so its first non-zero component is positive
///    (antiparallel normals of the two cap circles unify).
/// 2. Point: the point on the axis line closest to the coordinate origin
///    (`center - dot(center, dir)·dir`) — identical for every circle on the
///    line regardless of where along the axis its center sits.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
struct AxisKey {
    px: i64,
    py: i64,
    pz: i64,
    dx: i64,
    dy: i64,
    dz: i64,
}

impl AxisKey {
    fn from_circle(c: &draper_geometry::Circle) -> Self {
        // 1. Canonical direction: flip so the first non-zero component is > 0.
        let (nx, ny, nz) = (c.normal.x, c.normal.y, c.normal.z);
        let flip = if nx.abs() > 1e-12 {
            nx < 0.0
        } else if ny.abs() > 1e-12 {
            ny < 0.0
        } else {
            nz < 0.0
        };
        let (dx, dy, dz) = if flip { (-nx, -ny, -nz) } else { (nx, ny, nz) };

        // 2. Canonical point on the axis line: closest point to the origin.
        //    center - dot(center, dir) * dir
        let dot = c.center.x * dx + c.center.y * dy + c.center.z * dz;
        let px = c.center.x - dot * dx;
        let py = c.center.y - dot * dy;
        let pz = c.center.z - dot * dz;

        // Quantize point to 1e-4 grid, direction cosines to 1e-4 grid
        let qx = (px / AXIS_ORIGIN_QUANT).round() as i64;
        let qy = (py / AXIS_ORIGIN_QUANT).round() as i64;
        let qz = (pz / AXIS_ORIGIN_QUANT).round() as i64;
        let qdx = (dx / AXIS_DIR_QUANT).round() as i64;
        let qdy = (dy / AXIS_DIR_QUANT).round() as i64;
        let qdz = (dz / AXIS_DIR_QUANT).round() as i64;
        Self { px: qx, py: qy, pz: qz, dx: qdx, dy: qdy, dz: qdz }
    }
}

/// Compute the number of sample points for a circle of radius `R` given a
/// chord tolerance `d`. Uses the exact formula:
///   n = π / acos(1 - d/R)  when d < R
/// and the small-angle approximation π · sqrt(R / (2d)) as a fallback.
///
/// The result is rounded UP to a multiple of 4 so that two circles on the
/// same axis with similar radii (e.g., R=30.36 and R=35.22) tend to produce
/// the same n — this preserves watertightness of tube faces.
///
/// Always clamps to [8, max_samples] and to at least `8`.
fn compute_circle_n(radius: f64, chord_tol: f64, max_samples: usize) -> usize {
    // Sanity guards: degenerate circle or tolerance
    if !radius.is_finite() || radius <= 0.0 || !chord_tol.is_finite() || chord_tol <= 0.0 {
        return 8;
    }
    // If tolerance is larger than radius, the circle collapses — minimum samples
    if chord_tol >= radius {
        return 8;
    }
    // Exact: n = π / acos(1 - d/R)
    let arg = 1.0 - chord_tol / radius;
    let n_real = if arg < 1.0 {
        let acos_arg = arg.max(-1.0);
        std::f64::consts::PI / acos_arg.acos()
    } else {
        // Tolerance very close to 0 — use small-angle approximation
        std::f64::consts::PI * (radius / (2.0 * chord_tol)).sqrt()
    };
    // Round up to multiple of 4 (so 4, 8, 12, 16, ...)
    let n_rounded = ((n_real.ceil() as usize) + 3) & !3;
    // Clamp to [8, max_samples]
    n_rounded.clamp(8, max_samples.max(8))
}

/// Canonical key for edge cache lookup.
///
/// Uses step_entity_id when available (STEP path), falling back to TopoId
/// (native path). This ensures that two ORIENTED_EDGEs sharing the same
/// EDGE_CURVE resolve to the same cache entry.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum EdgeCacheKey {
    /// STEP entity ID of the EDGE_CURVE — stable across ORIENTED_EDGE instances.
    StepEntityId(i64),
    /// TopoId of the edge — for native topology where edges are properly shared.
    TopoId(TopoId),
}

impl EdgeCacheKey {
    /// Derive the canonical key for an edge.
    /// Prefers step_entity_id (when available) for maximum stability.
    pub fn from_edge(edge: &Edge) -> Self {
        if let Some(step_id) = edge.step_entity_id {
            EdgeCacheKey::StepEntityId(step_id)
        } else {
            EdgeCacheKey::TopoId(edge.id)
        }
    }
}

/// Cached discretization of a single edge.
#[derive(Clone, Debug)]
pub struct EdgeDiscretization {
    /// 3D points along the edge curve (deterministically rounded).
    pub points_3d: Vec<Point3d>,
    /// UV coordinates for each incident face.
    /// Maps face TopoId → Vec<Point2d> (same length as points_3d).
    pub uv_per_face: HashMap<TopoId, Vec<Point2d>>,
    /// Curve parameters for each sample point (normalized to [0, 1]).
    pub params: Vec<f64>,
}

/// Adaptive tolerance based on model bounding box.
///
/// Replaces hardcoded 1e-6 tolerance with a scale-aware value.
/// For a 1mm model, tolerance ≈ 1e-6 (nanometer precision).
/// For a 1m model, tolerance ≈ 1e-5.
/// For a 1km model, tolerance ≈ 1e-3.
#[derive(Clone, Debug)]
pub struct AdaptiveTolerance {
    /// Bounding box diagonal (characteristic model size).
    model_scale: f64,
    /// Relative tolerance (e.g., 1e-6 means 1 PPM of model scale).
    relative: f64,
    /// Tolerance context for reuse.
    tol_ctx: ToleranceContext,
}

impl AdaptiveTolerance {
    /// Create adaptive tolerance from a bounding box.
    pub fn from_bounding_box(min: &Point3d, max: &Point3d) -> Self {
        let dx = max.x - min.x;
        let dy = max.y - min.y;
        let dz = max.z - min.z;
        let model_scale = (dx * dx + dy * dy + dz * dz).sqrt().max(1e-10);
        Self {
            model_scale,
            relative: 1e-6,
            tol_ctx: ToleranceContext::from_bounding_box(min, max),
        }
    }

    /// Create adaptive tolerance with a specific model scale.
    pub fn from_model_scale(model_scale: f64) -> Self {
        Self {
            model_scale: model_scale.max(1e-10),
            relative: 1e-6,
            tol_ctx: ToleranceContext::from_model_scale(model_scale),
        }
    }

    /// Create with default values (model scale = 1.0).
    pub fn new() -> Self {
        Self {
            model_scale: 1.0,
            relative: 1e-6,
            tol_ctx: ToleranceContext::new(),
        }
    }

    /// Get the absolute merge tolerance (model_scale × relative).
    /// This is the tolerance for vertex merging operations.
    pub fn merge_tolerance(&self) -> f64 {
        self.model_scale * self.relative
    }

    /// Get the absolute chord deviation tolerance (10× merge tolerance).
    /// Used for adaptive edge subdivision.
    pub fn chord_tolerance(&self) -> f64 {
        self.model_scale * self.relative * 10.0
    }

    /// Get the stitch tolerance (100× merge tolerance, for extreme cases only).
    pub fn stitch_tolerance(&self) -> f64 {
        self.model_scale * self.relative * 100.0
    }

    /// Check if two points are coincident within tolerance.
    pub fn is_coincident(&self, a: &Point3d, b: &Point3d) -> bool {
        self.tol_ctx.is_coincident_3d(a, b)
    }

    /// Get the tolerance context.
    pub fn tol_ctx(&self) -> &ToleranceContext {
        &self.tol_ctx
    }

    /// Get the model scale.
    pub fn model_scale(&self) -> f64 {
        self.model_scale
    }
}

impl Default for AdaptiveTolerance {
    fn default() -> Self {
        Self::new()
    }
}

// ── s161: eff-tol-anchored bait-retry arming ────────────────────────
// The s160 bait arm reads its threshold from the environment
// (vres·FACTOR) — a per-entry view that provably CANNOT see the flap
// bite boundary: the flap pass eats ears under eff_tol (post-weld:
// merge + every weld pass, s74), while the cross-face >170° same-side
// pairs only materialize post-merge.  A GLOBAL vres·factor arm is
// model-specific (#10211: factor ≈ eff_tol/vres ≈ 6) and corpus-greedy
// (measured f6: drill — vres of the coarse sew-model covers the whole
// feature scale; trans — WATERTIGHT broken 0→1826; compr +186).
// The s161 retry leg (converter's gated structure, s160-остаток item
// 1a) LEARNS the ruler per BREP from the first pass and arms the same
// decimation pass programmatically: threshold = the picked mesh's
// eff_tol — the EXACT ruler the flap pass will apply to the retried
// emission, so the pass kills exactly the ears the flap pass would
// eat, and the converter's deterministic pick accepts the retried
// mesh only when strictly better (watertight > fewer defects > fewer
// triangles).  Watertight BREPs never reach the leg — the f6
// WATERTIGHT-break class is structurally excluded.
// Arming is call-scoped (RAII guard, never a global default); the
// corpus measures it via the converter env DRAPPER_EDGE_BAIT_RETRY=1
// (default OFF).
thread_local! {
    static BAIT_RETRY_THRESHOLD: std::cell::Cell<f64> = const { std::cell::Cell::new(0.0) };
}

/// s161: the armed bait-retry threshold (0.0 = not armed).
pub fn bait_retry_threshold() -> f64 {
    BAIT_RETRY_THRESHOLD.with(|t| t.get())
}

/// s161: RAII guard — arms the bait decimation pass at `tol` for the
/// current thread, disarms on drop (early returns and `?` in the
/// caller cannot leak the armed state into later legs).
pub struct BaitRetryGuard {
    _priv: (),
}

impl BaitRetryGuard {
    /// Arm at the learned eff_tol ruler.  A non-finite or ≤0 `tol` is
    /// a caller bug — the guard disarms immediately (the pass stays
    /// OFF rather than decimating at a garbage threshold).
    pub fn at(tol: f64) -> Self {
        let valid = tol.is_finite() && tol > 0.0;
        BAIT_RETRY_THRESHOLD.with(|t| t.set(if valid { tol } else { 0.0 }));
        Self { _priv: () }
    }
}

impl Drop for BaitRetryGuard {
    fn drop(&mut self) {
        BAIT_RETRY_THRESHOLD.with(|t| t.set(0.0));
    }
}

/// Cache that ensures each edge is discretized exactly once.
/// When multiple faces share the same edge, they receive identical
/// 3D point sequences and computed UV coordinates.
///
/// # Topology-First Architecture
///
/// This cache implements the "topology-first" meshing approach:
/// - Edges are discretized ONCE with deterministic rounding
/// - Faces use the cached boundary data for triangulation
/// - No post-hoc vertex merging or stitching is needed
#[derive(Clone, Debug)]
pub struct EdgeDiscretizationCache {
    /// Maps canonical key → edge discretization.
    entries: HashMap<EdgeCacheKey, EdgeDiscretization>,
    /// Secondary index: TopoId → canonical key (for reverse lookup).
    topo_id_to_key: HashMap<TopoId, EdgeCacheKey>,
    /// Step-entity ID aliases: maps a non-canonical step_id to the canonical one.
    ///
    /// When two different STEP EDGE_CURVE entities share the same VERTEX_POINT
    /// endpoints (i.e., they represent the same geometric boundary but with
    /// different curve representations), the first-seen step_id becomes the
    /// canonical key. Subsequent step_ids are registered as aliases, so that
    /// `discretize_step_edge()` returns the same cached 3D points for all
    /// edges sharing that boundary — ensuring watertightness by construction.
    step_id_aliases: HashMap<i64, i64>,
    /// Adaptive tolerance for sampling and coincidence checks.
    adaptive_tol: AdaptiveTolerance,
    /// Maximum number of sample points per edge.
    max_samples: usize,
    /// Optional LOD-driven chord tolerance override.
    ///
    /// When set, this REPLACES `adaptive_tol.chord_tolerance()` as the
    /// threshold for adaptive edge subdivision. This is what lets the
    /// "Quality" selector change the resolution of curved edges (arcs on
    /// the top/bottom faces of a cylinder, fillets, etc.) — without it,
    /// `adaptive_tol` is derived solely from the model's bounding box and
    /// gives a fixed, very fine subdivision regardless of LOD.
    ///
    /// Set via `set_chord_tolerance_override()` by `triangulate_solid()`
    /// from `TriangulationParams::max_deviation`.
    chord_tolerance_override: Option<f64>,

    /// Per-axis-group sample count for circles.
    ///
    /// Key: quantized axis (origin + direction). Value: the MAX n across
    /// all circles sharing that axis. This ensures that two circles on the
    /// same axis but with different radii (e.g., bottom ring R=30.36 and
    /// top ring R=35.22 of a cone tube face) get the SAME n — which is
    /// critical for watertightness (the tube face's bottom[i]→top[i]
    /// connection requires identical counts).
    ///
    /// Computed by `pre_compute_circle_axis_n()` which must be called
    /// before triangulation starts. If not pre-computed, the Circle branch
    /// in `adaptive_discretize` falls back to per-circle n computation
    /// (still LOD-aware, but may break watertightness for multi-radius
    /// tube faces).
    circle_axis_n: HashMap<AxisKey, usize>,

    /// Per-circle-GROUP sample count (C5: face-based union-find alignment).
    ///
    /// Key: the circle's cache key (step_entity_id or TopoId). Value: the MAX n
    /// across the circle's alignment GROUP. A group is the transitive closure
    /// of "co-facial same-axis" links: circles that appear in the SAME face's
    /// edge list on the SAME axis line are linked (tube rings of a cone/cylinder
    /// lateral face); circles shared between faces link their groups (stacked
    /// cones sharing a middle ring).
    ///
    /// Unlike `circle_axis_n` (which aligns ALL circles on an axis — inflating
    /// sample counts for independent features on the same axis and slowing
    /// large industrial files ~1.5×), this only aligns circles that actually
    /// need matching counts for tube-face watertightness.
    ///
    /// Computed by `pre_compute_circle_n_face_groups()` which must be called
    /// before triangulation starts.
    circle_group_n: HashMap<EdgeCacheKey, usize>,

    /// s175: per-key CAP for partial circle arcs under the v2 consumer-
    /// aware span budget (`DRAPPER_EDGE_SPAN_BUDGET=2`).
    ///
    /// Measured design (s174 refutation + s175 consumer map):
    ///  * v1 (=1) capped partial arcs by their own chord-tol span-need
    ///    with NO floor and was refuted corpus-wide (REAL 42→167): every
    ///    refutation class had caps BELOW the corpus-validated hint floor
    ///    32 — BOOT fillet bands folded at n=5/6, brick fillet walls fell
    ///    to the <3-point ring guard and leaked 44% boundary analytically,
    ///    the #31361 wire-torus lost strip detection at n=3, the razor
    ///    #10211 blade died at n=2-11 vs legacy 32 (s162 anchor).
    ///  * v2 keeps the span budget but never caps below 32 (the hint
    ///    floor every corpus status was validated at) and syncs tube
    ///    components: cap = max(own span-need, 32, component max need).
    ///    It therefore only removes the measured s174 root cause — the
    ///    axis-max inflation ABOVE 32 (foreign circles on a shared axis,
    ///    e.g. the Spit f44 wall arcs at 36/48 vs need ≤24, the micro-
    ///    joint #23971 at 76 vs need 2, 140 sub-0.3-chord edges carrying
    ///    4588 points vs ~400 needed).
    ///  * Components (C5 linking rules on Cylinder/Cone faces + shared
    ///    edges) that contain a FULL circle get NO entries: the full
    ///    circle keeps its legacy ring-contract n and the partial
    ///    partners must stay at the same n or the tube's `use_cached_top`
    ///    count check fails → analytic top row → leak (the v1 desync
    ///    class). Sync trumps reduction.
    ///  * Full circles themselves are NEVER entered (ring-contract
    ///    exemption, as v1).
    ///
    /// Empty map (native/builder path, single-face local caches) = v2 is
    /// a no-op there. Replaced wholesale by
    /// `pre_compute_span_budget_v2()` per BREP.
    span_budget_v2_caps: HashMap<EdgeCacheKey, usize>,

    /// Per-NURBS-surface shared interior refinement grid.
    ///
    /// Key: `nurbs_surface_hash()` of the surface. Value: a list of UV
    /// points that form a chord-error-compliant interior grid covering the
    /// FULL surface parameter range (not domain-filtered).
    ///
    /// When a NURBS face is triangulated, the shared grid is filtered by
    /// the face's UV domain and used as Steiner points. This ensures that
    /// all faces sharing the same NURBS surface entity get the SAME
    /// interior vertices — which is critical for watertightness when
    /// chord-error refinement is enabled (MS-2 from audit plan).
    ///
    /// Without this shared grid, per-face chord-error refinement creates
    /// different interior vertices on each face (because earcutr produces
    /// different interior edges), and these mismatched vertices appear as
    /// BREP boundary edges.
    nurbs_refinement_grids: HashMap<u64, Vec<Point2d>>,
    /// Surface-level canonical CDTs (Vision 2036 Phase 1 — session-30
    /// line): one constrained triangulation per shared NURBS surface,
    /// keyed by `nurbs_surface_hash`. Built by the converter pre-pass
    /// (`pre_compute_canonical_surface_cdts`) when
    /// `TriangulationParams::use_surface_canonical_cdt` is on; consumed
    /// by `CanonicalSurfaceCdt::extract_face_mesh` per face.
    canonical_surface_cdts: HashMap<u64, crate::surface_canonical::CanonicalSurfaceCdt>,
    /// ── Instrumentation counters ──
    /// Number of cache hits (edge already discretized).
    cache_hits: usize,
    /// Number of cache misses (edge needed discretization).
    cache_misses: usize,
    /// Number of edges that are shared by 2+ faces (computed on demand).
    shared_edges: usize,
    /// Number of step_id alias lookups that resulted in a cache hit.
    alias_hits: usize,
    /// ── s95: canonical vertex-leader map (sub-resolution unification) ──
    /// Maps a topological vertex point (bit-exact key) to its cluster
    /// LEADER point. Built once per BREP by the converter
    /// (`build_vertex_leader_map`) after merge_tol is known: clusters are
    /// the connected components of the vertex set under pairwise
    /// distance < merge_tol, leader = lexicographic (x,y,z) minimum —
    /// a canonical choice every face agrees on, so the simplified rings
    /// stay consistent across faces sharing an edge (the watertight
    /// contract). Consumed by `decimate_sub_resolution()` on every cache
    /// miss. `None` (tests, direct calls, kill-switch) → no substitution.
    vertex_leader_map: Option<HashMap<[u64; 3], Point3d>>,
}

/// Statistics from the edge discretization cache, used for debugging
/// and validation. If cache_misses is too high relative to cache_hits,
/// edges are being re-discretized, which defeats the topology-first approach.
#[derive(Clone, Debug, Default)]
pub struct EdgeCacheStats {
    /// Total number of cached edge discretizations.
    pub total_edges: usize,
    /// Number of cache hits (edge was already cached).
    pub cache_hits: usize,
    /// Number of cache misses (edge needed fresh discretization).
    pub cache_misses: usize,
    /// Number of edges shared by 2+ faces (approximation from uv_per_face).
    pub shared_edges: usize,
}

/// Statistics for STEP ID aliasing (Phase 1 + Phase 2).
///
/// Tracks how many edges were aliased in each phase, how many groups
/// were formed, and how many edges were skipped as "different curves
/// with same endpoints".
#[derive(Clone, Debug, Default)]
pub struct AliasingStatistics {
    /// Number of aliases registered in Phase 1 (vertex-pair + shape matching).
    pub phase1_aliases: usize,
    /// Number of groups in Phase 1 (vertex-pair groups with 2+ step_ids).
    pub phase1_groups: usize,
    /// Number of edges skipped in Phase 1 (same endpoints, different curves).
    pub phase1_skipped_different_curves: usize,
    /// Number of aliases registered in Phase 2 (3D coordinate matching).
    pub phase2_aliases: usize,
    /// Number of coordinate groups in Phase 2 (with 2+ step_ids).
    pub phase2_groups: usize,
    /// Number of edges skipped in Phase 2 (different curves).
    pub phase2_skipped_different_curves: usize,
    /// Total number of step_ids processed.
    pub total_step_ids: usize,
}

impl AliasingStatistics {
    /// Log a summary of aliasing statistics.
    pub fn log_summary(&self, brep_id: i64) {
        if self.phase1_aliases == 0 && self.phase2_aliases == 0
            && self.phase1_skipped_different_curves == 0
            && self.phase2_skipped_different_curves == 0
        {
            log::info!(
                "BREP #{} aliasing: {} step_ids, 0 aliases (no matching edges found)",
                brep_id, self.total_step_ids,
            );
            return;
        }
        log::info!(
            "BREP #{} aliasing: {} step_ids — Phase1: {} aliases in {} groups, {} skipped (different curves); Phase2: {} aliases in {} groups, {} skipped",
            brep_id,
            self.total_step_ids,
            self.phase1_aliases, self.phase1_groups, self.phase1_skipped_different_curves,
            self.phase2_aliases, self.phase2_groups, self.phase2_skipped_different_curves,
        );
    }

    /// Total aliases across all phases.
    pub fn total_aliases(&self) -> usize {
        self.phase1_aliases + self.phase2_aliases
    }

    /// Total skipped edges (different curves with same endpoints).
    pub fn total_skipped(&self) -> usize {
        self.phase1_skipped_different_curves + self.phase2_skipped_different_curves
    }
}

impl EdgeDiscretizationCache {
    /// Create a new cache with default tolerance.
    pub fn new() -> Self {
        Self {
            entries: HashMap::new(),
            topo_id_to_key: HashMap::new(),
            step_id_aliases: HashMap::new(),
            adaptive_tol: AdaptiveTolerance::new(),
            max_samples: 64,
            chord_tolerance_override: None,
            circle_axis_n: HashMap::new(),
            circle_group_n: HashMap::new(),
            span_budget_v2_caps: HashMap::new(),
            nurbs_refinement_grids: HashMap::new(),
            canonical_surface_cdts: HashMap::new(),
            cache_hits: 0,
            cache_misses: 0,
            shared_edges: 0,
            alias_hits: 0,
            vertex_leader_map: None,
        }
    }

    /// Create a new cache with custom tolerance and max samples.
    pub fn with_tolerance(tol_ctx: ToleranceContext, max_samples: usize) -> Self {
        Self {
            entries: HashMap::new(),
            topo_id_to_key: HashMap::new(),
            step_id_aliases: HashMap::new(),
            adaptive_tol: AdaptiveTolerance::from_model_scale(tol_ctx.model_scale),
            max_samples: max_samples.max(4),
            chord_tolerance_override: None,
            circle_axis_n: HashMap::new(),
            circle_group_n: HashMap::new(),
            span_budget_v2_caps: HashMap::new(),
            nurbs_refinement_grids: HashMap::new(),
            canonical_surface_cdts: HashMap::new(),
            cache_hits: 0,
            cache_misses: 0,
            shared_edges: 0,
            alias_hits: 0,
            vertex_leader_map: None,
        }
    }

    /// Create a new cache with adaptive tolerance from a bounding box.
    pub fn with_adaptive_tolerance(min: &Point3d, max: &Point3d, max_samples: usize) -> Self {
        Self {
            entries: HashMap::new(),
            topo_id_to_key: HashMap::new(),
            step_id_aliases: HashMap::new(),
            adaptive_tol: AdaptiveTolerance::from_bounding_box(min, max),
            max_samples: max_samples.max(4),
            chord_tolerance_override: None,
            circle_axis_n: HashMap::new(),
            circle_group_n: HashMap::new(),
            span_budget_v2_caps: HashMap::new(),
            nurbs_refinement_grids: HashMap::new(),
            canonical_surface_cdts: HashMap::new(),
            cache_hits: 0,
            cache_misses: 0,
            shared_edges: 0,
            alias_hits: 0,
            vertex_leader_map: None,
        }
    }

    /// s95: install the canonical vertex-leader map (see field docs).
    /// Must be called BEFORE any ring discretization (the converter does
    /// it in `setup_brep_edge_cache`, before the face loop). Passing
    /// `None` disables endpoint substitution (decimation still applies
    /// while the thread-local vertex resolution is set).
    pub fn set_vertex_leader_map(&mut self, map: Option<HashMap<[u64; 3], Point3d>>) {
        self.vertex_leader_map = map;
    }

    /// s95: sub-resolution decimation + canonical endpoint substitution,
    /// applied to every cache-MISS polyline (canonical direction — both
    /// faces sharing the edge get the identical result regardless of
    /// their traversal direction).
    ///
    /// Root cause (drill SLEEVE f152 spiral groove): the CAD polylined
    /// the helix into 296 micro-edges; the LOD sampler gives every
    /// B-spline 56 and every circle 32 points REGARDLESS of edge length —
    /// 0.0003-0.0024mm steps on 0.010-0.027mm edges, 6-60× finer than
    /// merge_tol (0.0153). The merge then welds the sub-tolerance
    /// vertices, collapsing 4959/5139 CDT triangles into 180 rudimentary
    /// slivers whose fold fans are the REAL audit debt. The junction
    /// vertices themselves are also sub-tolerance apart (0.010-0.014) —
    /// fixed by the leader substitution: every topological vertex is
    /// replaced by its cluster's lex-min leader, so edges fully inside a
    /// cluster contribute [L, L] (dropped as a bit-exact junction dup)
    /// and surviving ring points are ≥ vres apart — nothing collapses at
    /// merge, faces keep full coverage at the model's declared
    /// resolution.
    ///
    /// Bit-identical no-op when the thread-local vertex resolution is
    /// unset (tests, direct calls). Kill-switches: DRAPPER_EDGE_DECIM=0
    /// (skip interior decimation), DRAPPER_VERT_UNIFY=0 (converter skips
    /// building the leader map — endpoint substitution off).
    ///
    /// s160: BAIT-TRIPLE decimation — the SECOND pass, after the spacing
    /// pass above.  The s95 spacing rule is BLIND to the converging-end
    /// wheel class (Vulcan #10211, 18 bnd/instance after s159): a dense
    /// small-radius chain (the fixed-count B-spline sampler over-refines
    /// short arcs — 56 samples on a R≈0.006-0.011 curve) can have every
    /// step ≥ vres yet every CONSECUTIVE-TRIPLE ear thickness below vres
    /// (measured s160 probe: thickness ≈ 5e-6·k², reaching res_tol only at
    /// spans of 7-9 steps — the SAGITTA of a small-radius dense chain is
    /// sub-resolution even though the spacing is not).  ANY emission over
    /// such a rim — band side fans, earcutr ears, CDT rim fans — then
    /// carries sub-res_tol bait; post-merge the bait ear plus the planar
    /// partner's rim ear forms a >170° same-side cross-face pair and
    /// `remove_cross_face_fold_flaps` eats it, orphaning the shared seam
    /// segment on BOTH sides (the 18 bnd: f132 10 + f171 6 + f131 2).
    /// The s159 verdict named the owner: the SEAM LEVEL — the cross-face
    /// tessellation of the converging-ends cache chain.  The s160 rule:
    /// iteratively drop the middle of every consecutive triple whose ear
    /// thickness (2·|cross|/shortest — the EXACT flap-rule formula) is
    /// below `vres * bait_factor`, guarded by a chord-deviation budget
    /// (deviation of the dropped point from the chord of its surviving
    /// neighbors ≤ `vres * bait_dev` — the drop never degrades the seam
    /// geometry beyond the model's declared resolution), until every
    /// consecutive triple on the chain is flap-bait-free.  Per cache
    /// entry (canonical direction) — both faces sharing the edge read
    /// the identical decimated chain, so the cross-face contract holds
    /// BY CONSTRUCTION and the seam welds over bait-free ears.  The
    /// pass is self-limiting: chains without sub-tol triples (large-
    /// radius arcs, chord-tol-driven circles) are bit-identical no-ops.
    /// OPT-IN (default OFF = bit-identical legacy — measured; see the
    /// pass header): DRAPPER_EDGE_BAIT_DECIM=1.  Tunables:
    /// DRAPPER_EDGE_BAIT_FACTOR (bait threshold, default 1.0),
    /// DRAPPER_EDGE_BAIT_DEV (deviation budget, default 1.0).
    ///
    /// s161: a second arming path — the converter's eff-tol-anchored
    /// retry leg arms the same pass programmatically at the LEARNED
    /// per-BREP eff_tol (`BaitRetryGuard::at`, see the arming block
    /// near the top of this file); the armed threshold replaces the
    /// vres·FACTOR guess, DRAPPER_EDGE_BAIT_DECIM=0 disarms both.
    fn decimate_sub_resolution(
        &self,
        points_3d: &mut Vec<Point3d>,
        params: &mut Vec<f64>,
    ) {
        let vres = crate::parametric_domain::vertex_resolution_tol();
        if vres <= 0.0 {
            return;
        }
        if std::env::var("DRAPPER_EDGE_DECIM").as_deref() == Ok("0") {
            return;
        }
        let n = points_3d.len();
        if n == 0 || params.len() != n {
            // params must stay index-parallel to points; anything else is
            // a malformed discretization — leave it untouched.
            return;
        }
        let key = |p: &Point3d| [p.x.to_bits(), p.y.to_bits(), p.z.to_bits()];
        let lead = |p: &Point3d| -> Point3d {
            match &self.vertex_leader_map {
                Some(m) => m.get(&key(p)).copied().unwrap_or(*p),
                None => *p,
            }
        };
        if n == 1 {
            points_3d[0] = lead(&points_3d[0]);
            return;
        }
        let p0 = lead(&points_3d[0]);
        let pn = lead(&points_3d[n - 1]);
        if n == 2 {
            points_3d[0] = p0;
            points_3d[n - 1] = pn;
            return;
        }
        let mut new_pts: Vec<Point3d> = Vec::with_capacity(n);
        let mut new_par: Vec<f64> = Vec::with_capacity(n);
        new_pts.push(p0);
        new_par.push(params[0]);
        let mut last = p0;
        // s95 follow-up: thin threshold factor — 1.0 (thin at the full
        // vertex resolution) measured BEST on drill (REAL 46→35, HM 24
        // vs 68 at 0.5: partial thinning leaves mismatched junction
        // padding — the sub-tolerance slivers on one side of a seam
        // weld while the thinned side does not). Tunable:
        // DRAPPER_EDGE_DECIM_FACTOR (default 1.0).
        let decim_factor = std::env::var("DRAPPER_EDGE_DECIM_FACTOR")
            .ok()
            .and_then(|v| v.parse::<f64>().ok())
            .filter(|f| f.is_finite() && *f > 0.0 && *f <= 1.0)
            .unwrap_or(1.0);
        let thin = vres * decim_factor;
        for i in 1..n - 1 {
            let p = points_3d[i];
            // Keep interior points only when they survive the merge:
            // ≥ thin from the last kept point AND from the (final)
            // end leader — anything closer welds away anyway.
            if p.distance_to(&last) < thin {
                continue;
            }
            if p.distance_to(&pn) < thin {
                continue;
            }
            new_pts.push(p);
            new_par.push(params[i]);
            last = p;
        }
        new_pts.push(pn);
        new_par.push(params[n - 1]);
        *points_3d = new_pts;
        *params = new_par;

        // ── s160: BAIT-TRIPLE pass (see the method doc above) ────────
        // OPT-IN (default OFF = bit-identical legacy): the first corpus
        // leg MEASURED the default-ON variant a corpus regression
        // (drill 1403→3284 bnd + leaky + a latent empty-slice panic
        // (co-fixed separately); trans 0→1826 bnd — the WATERTIGHT
        // break; compr 39→350→225 after the chord-min budget) while the
        // TARGET class responded (#10211 18→8 bnd/instance, Vulcan
        // 4485→1479) — the s131/s159 MEASURED-AND-DEFAULTED-OFF
        // precedent.  The cache-entry view cannot discriminate which
        // sub-tol bait the flap pass actually eats (the flap threshold
        // is the BREP's eff_tol — merge + every weld pass, s74 — which
        // is only known POST-weld; the cross-face >170° same-side pair
        // condition is post-merge): a per-entry rule decimates bait
        // that never materializes as eaten flaps and shifts the
        // weld pool on weld-linked families (the s159 lesson-2 at the
        // cache level).  Opt-in: DRAPPER_EDGE_BAIT_DECIM=1.
        //
        // s161: a second arming path — the converter's eff-tol-anchored
        // retry leg (see the arming block near the top of this file)
        // arms the SAME pass programmatically with the LEARNED per-BREP
        // eff_tol (the ruler the flap pass itself will use), so the
        // threshold is no longer a vres·factor guess.  The armed state
        // takes precedence over the env arm (the converter-orchestrated
        // leg and the global env instrument are measured on separate
        // corpus legs); DRAPPER_EDGE_BAIT_DECIM=0 explicitly disarms
        // BOTH (the retry leg reads it as its kill-switch for the
        // §1.2-only A/B baseline).
        let armed_threshold = bait_retry_threshold();
        let decim_kill = std::env::var("DRAPPER_EDGE_BAIT_DECIM").as_deref() == Ok("0");
        let env_arm = std::env::var("DRAPPER_EDGE_BAIT_DECIM").as_deref() == Ok("1");
        if decim_kill {
            return;
        }
        if !env_arm && armed_threshold <= 0.0 {
            return;
        }
        let bait_factor = std::env::var("DRAPPER_EDGE_BAIT_FACTOR")
            .ok()
            .and_then(|v| v.parse::<f64>().ok())
            .filter(|f| f.is_finite() && *f > 0.0 && *f <= 10.0)
            .unwrap_or(1.0);
        let bait_dev = std::env::var("DRAPPER_EDGE_BAIT_DEV")
            .ok()
            .and_then(|v| v.parse::<f64>().ok())
            .filter(|f| f.is_finite() && *f > 0.0 && *f <= 10.0)
            .unwrap_or(1.0);
        // s161: the armed leg's threshold IS the learned eff_tol —
        // the exact ruler the flap pass applies (s160's f6 leg hit the
        // class by GUESSING factor 6 ≈ eff_tol/vres; the learned value
        // removes the guess).  The env arm keeps the vres·FACTOR form
        // (the s160 corpus protocol stays byte-compatible).
        let threshold = if armed_threshold > 0.0 {
            armed_threshold
        } else {
            vres * bait_factor
        };
        // s160 refinement (the first corpus leg MEASURED the vres-only
        // budget TOO GREEDY: trans 0→1826 bnd, compr 39→350, drill 101 —
        // vres (merge tol) is ~10-100× coarser than the edge's own chord
        // contract, so a vres-budgeted drop can coarsen a chain FAR below
        // the density the chord-driven sampler itself would have chosen,
        // and the weld-linked families pay for it in new flap pairs).  The
        // drop budget is the MIN of the two: never coarser than the
        // model's declared vertex resolution AND never beyond the edge's
        // own chord tolerance — a chain decimated under this budget is
        // indistinguishable in quality from the sampler's own contract
        // (each new segment deviates from the true curve by ≤ chord_tol,
        // exactly what adaptive refinement guarantees per segment).
        let dev_budget = (vres * bait_dev).min(self.effective_chord_tolerance());
        // 2·|cross|/shortest — the EXACT `remove_cross_face_fold_flaps`
        // thickness formula (watertight.rs `thickness_of`): the bait set
        // mirrors what the post-pipeline flap pass will eat.
        let tri_thickness = |a: &Point3d, b: &Point3d, c: &Point3d| -> f64 {
            let e1 = [b.x - a.x, b.y - a.y, b.z - a.z];
            let e2 = [c.x - a.x, c.y - a.y, c.z - a.z];
            let cx = e1[1] * e2[2] - e1[2] * e2[1];
            let cy = e1[2] * e2[0] - e1[0] * e2[2];
            let cz = e1[0] * e2[1] - e1[1] * e2[0];
            let cross = (cx * cx + cy * cy + cz * cz).sqrt();
            if cross <= 1e-30 {
                return 0.0;
            }
            let l01 = (e1[0] * e1[0] + e1[1] * e1[1] + e1[2] * e1[2]).sqrt();
            let e3 = [c.x - b.x, c.y - b.y, c.z - b.z];
            let l12 = (e3[0] * e3[0] + e3[1] * e3[1] + e3[2] * e3[2]).sqrt();
            let e4 = [a.x - c.x, a.y - c.y, a.z - c.z];
            let l20 = (e4[0] * e4[0] + e4[1] * e4[1] + e4[2] * e4[2]).sqrt();
            let shortest = l01.min(l12).min(l20);
            if shortest > 1e-15 {
                cross / shortest
            } else {
                0.0
            }
        };
        // Perpendicular distance of p from segment a→b (the chord the
        // drop introduces).  Clamped-projection, same as the probes.
        let dev_from_chord = |p: &Point3d, a: &Point3d, b: &Point3d| -> f64 {
            let abx = b.x - a.x;
            let aby = b.y - a.y;
            let abz = b.z - a.z;
            let apx = p.x - a.x;
            let apy = p.y - a.y;
            let apz = p.z - a.z;
            let len2 = abx * abx + aby * aby + abz * abz;
            if len2 < 1e-30 {
                return p.distance_to(a);
            }
            let t = ((apx * abx + apy * aby + apz * abz) / len2).clamp(0.0, 1.0);
            let cx = a.x + t * abx;
            let cy = a.y + t * aby;
            let cz = a.z + t * abz;
            ((p.x - cx).powi(2) + (p.y - cy).powi(2) + (p.z - cz).powi(2)).sqrt()
        };
        // Iterate to a fixpoint: one pass marks a NON-ADJACENT drop set
        // (both chord endpoints of every marked drop survive the pass —
        // the deviation guard stays valid for each drop), drops it,
        // then rescans.  Ascending scan → deterministic (same input,
        // same output; no RNG, no map iteration).
        loop {
            let m = points_3d.len();
            if m < 3 {
                break;
            }
            let mut drop = vec![false; m];
            let mut any = false;
            let mut last_marked: Option<usize> = None;
            for i in 1..m - 1 {
                if last_marked == Some(i - 1) {
                    // Adjacent to a drop this pass — its guard chord would
                    // not survive; let the NEXT pass re-evaluate.
                    continue;
                }
                let t = tri_thickness(
                    &points_3d[i - 1],
                    &points_3d[i],
                    &points_3d[i + 1],
                );
                if t >= threshold {
                    continue;
                }
                let dev = dev_from_chord(
                    &points_3d[i],
                    &points_3d[i - 1],
                    &points_3d[i + 1],
                );
                if dev > dev_budget {
                    // The drop would push the seam geometry beyond the
                    // model's declared resolution — keep the point.
                    continue;
                }
                drop[i] = true;
                any = true;
                last_marked = Some(i);
            }
            if !any {
                break;
            }
            let mut new_pts: Vec<Point3d> = Vec::with_capacity(m);
            let mut new_par: Vec<f64> = Vec::with_capacity(m);
            for (i, (&p, &t)) in points_3d.iter().zip(params.iter()).enumerate() {
                if !drop[i] {
                    new_pts.push(p);
                    new_par.push(t);
                }
            }
            *points_3d = new_pts;
            *params = new_par;
        }
    }

    /// Get or compute the discretization for an edge.
    ///
    /// If the edge has already been discretized (identified by its canonical key),
    /// returns the cached result and computes UV coordinates for the given
    /// face/surface if not already present.
    ///
    /// # Arguments
    /// * `edge` - The edge to discretize
    /// * `face_id` - The TopoId of the face that needs this edge
    /// * `surface` - The surface of the face (for UV computation)
    /// * `n_samples_hint` - Suggested number of samples (ignored if edge is already cached)
    /// * `curve_2d` - Optional analytical PCURVE in UV space
    pub fn discretize_edge(
        &mut self,
        edge: &Edge,
        face_id: TopoId,
        surface: &Surface,
        n_samples_hint: usize,
        curve_2d: Option<&Curve2d>,
    ) -> &EdgeDiscretization {
        let key = EdgeCacheKey::from_edge(edge);

        // Register TopoId → canonical key mapping
        self.topo_id_to_key.insert(edge.id, key);

        // If not yet cached, compute and insert the discretization
        if !self.entries.contains_key(&key) {
            self.cache_misses += 1;

            // C5 fix: canonicalize the entry direction. The edge copy may carry
            // a BAKED-REVERSED param_range (STEP ORIENTED_EDGE with .F. orientation
            // bakes the reversal into the Edge via `reversed()`). The cache entry
            // is SHARED between all copies of this edge (keyed by step_entity_id),
            // so it must not inherit an arbitrary copy's traversal direction.
            // Discretize in the canonical FORWARD direction (t: min → max) —
            // same normalization `discretize_step_edge` already applies.
            // Consumers (`collect_face_boundary_from_cache` etc.) use the XOR
            // formula `!coedge.forward != (param_range.0 > param_range.1)` which
            // is only correct when entries are canonically forward.
            let forward_edge = if edge.param_range.0 > edge.param_range.1 {
                edge.reversed()
            } else {
                edge.clone()
            };
            let (mut points_3d, params) = self.adaptive_discretize(&forward_edge, n_samples_hint);

            // Apply deterministic rounding to all 3D points
            for p in &mut points_3d {
                *p = deterministic_round_point(*p);
            }

            let uvs = Self::compute_uvs(&points_3d, &params, surface, curve_2d);

            let mut uv_per_face = HashMap::new();
            uv_per_face.insert(face_id, uvs);

            self.entries.insert(key, EdgeDiscretization {
                points_3d,
                uv_per_face,
                params,
            });
        } else {
            self.cache_hits += 1;
            // Track shared edges: if this edge already has UV for a different face
            if let Some(entry) = self.entries.get(&key) {
                if !entry.uv_per_face.contains_key(&face_id) && entry.uv_per_face.len() >= 1 {
                    self.shared_edges += 1;
                }
            }
        }

        // Entry is guaranteed to exist now — add UV for this face if missing
        if let Some(entry) = self.entries.get_mut(&key) {
            if !entry.uv_per_face.contains_key(&face_id) {
                let uvs = Self::compute_uvs(&entry.points_3d, &entry.params, surface, curve_2d);
                entry.uv_per_face.insert(face_id, uvs);
            }
        }

        // Return the entry — guaranteed to exist at this point
        &self.entries[&key]
    }

    /// Register a step_id alias: when `from_id` is used as a cache key,
    /// redirect to `to_id` instead. This ensures that two different STEP
    /// EDGE_CURVE entities sharing the same VERTEX_POINT endpoints produce
    /// identical 3D boundary points — the foundation of watertight meshes.
    ///
    /// The `to_id` should be the "canonical" step_id (typically the first
    /// one encountered for a given vertex pair). All aliases resolve to it.
    pub fn register_step_id_alias(&mut self, from_id: i64, to_id: i64) {
        if from_id != to_id {
            // Resolve transitive aliases: if to_id is itself an alias,
            // follow the chain to the true canonical id.
            let canonical = self.resolve_canonical_step_id(to_id);
            self.step_id_aliases.insert(from_id, canonical);
        }
    }

    /// Resolve a step_id through the alias chain to its canonical form.
    /// If `step_id` has been registered as an alias, returns the canonical id.
    /// Otherwise returns `step_id` itself.
    pub fn resolve_canonical_step_id(&self, step_id: i64) -> i64 {
        let mut current = step_id;
        let mut seen = std::collections::HashSet::new();
        while let Some(&alias_target) = self.step_id_aliases.get(&current) {
            if !seen.insert(current) {
                // Cycle detected — shouldn't happen, but break to avoid infinite loop
                log::warn!("Step ID alias cycle detected for step_id={}", step_id);
                break;
            }
            current = alias_target;
        }
        current
    }

    /// Discretize an edge using a STEP entity ID as the key.
    ///
    /// This is the STEP-path API that replaces the old `StepEdgeCache::discretize()`.
    /// It creates a canonical key from the STEP entity ID, ensuring that two
    /// ORIENTED_EDGEs sharing the same EDGE_CURVE resolve to the same cache entry.
    ///
    /// # Vertex-pair aliasing
    ///
    /// When two different STEP EDGE_CURVE entities share the same VERTEX_POINT
    /// endpoints (same geometric boundary, different curve representation),
    /// `register_step_id_alias()` maps the non-canonical step_id to the canonical
    /// one. This method resolves aliases before looking up the cache, so both
    /// edges produce identical 3D boundary points.
    ///
    /// # Arguments
    /// * `step_entity_id` - STEP entity ID of the EDGE_CURVE
    /// * `edge` - The topological edge (for curve geometry and param_range)
    /// * `n_samples` - Number of samples
    ///
    /// # Returns
    /// (3D points, normalized parameters) — reversed if the edge's param_range
    /// is reversed relative to the canonical direction.
    pub fn discretize_step_edge(
        &mut self,
        step_entity_id: i64,
        edge: &Edge,
        n_samples: usize,
    ) -> (Vec<Point3d>, Vec<f64>) {
        // Resolve aliases: if this step_id was aliased to a canonical one, use it
        let canonical_id = self.resolve_canonical_step_id(step_entity_id);
        let key = EdgeCacheKey::StepEntityId(canonical_id);

        // Register TopoId → canonical key mapping
        self.topo_id_to_key.insert(edge.id, key);

        if !self.entries.contains_key(&key) {
            self.cache_misses += 1;

            // Cache miss: discretize in forward direction (canonical)
            let forward_edge = if edge.param_range.0 > edge.param_range.1 {
                edge.reversed()
            } else {
                edge.clone()
            };

            let (mut points_3d, mut params) = self.adaptive_discretize(&forward_edge, n_samples.max(2));

            // Apply deterministic rounding
            for p in &mut points_3d {
                *p = deterministic_round_point(*p);
            }

            // Override first and last points with VERTEX_POINT coordinates.
            // This is critical for watertightness: two edges sharing the same
            // geometric vertex but with different curve parameterizations
            // (e.g., LINE on Plane face vs CIRCLE on Cylinder face) will
            // produce slightly different curve.point_at() values. By using
            // the authoritative VERTEX_POINT coordinates instead, we ensure
            // bit-identical start/end points across all edges sharing the
            // same geometric vertex.
            //
            // This is the OpenCascade approach: vertex positions are
            // authoritative, curve evaluation is secondary.
            if !points_3d.is_empty() {
                if let Some(ref vp) = forward_edge.start_vertex_point {
                    points_3d[0] = *vp;
                }
                if let Some(ref vp) = forward_edge.end_vertex_point {
                    let last = points_3d.len() - 1;
                    points_3d[last] = *vp;
                }
            }

            // s95: sub-resolution decimation + canonical leader
            // substitution (no-op without the thread-local vertex
            // resolution — tests and direct calls stay bit-identical).
            self.decimate_sub_resolution(&mut points_3d, &mut params);
            self.entries.insert(key, EdgeDiscretization {
                points_3d,
                uv_per_face: HashMap::new(),
                params,
            });
        } else {
            self.cache_hits += 1;
            if canonical_id != step_entity_id {
                self.alias_hits += 1;
            }
        }

        // Retrieve the cached entry
        let entry = &self.entries[&key];

        // session-80 diagnostics: trace the alias chain + entry direction
        // for the cushion-class seam edges (wrong-direction entries).
        if std::env::var("DRAPPER_DUMP_EDGE_KEYS").is_ok() {
            let ef = entry.points_3d.first();
            let el = entry.points_3d.last();
            let rf = if edge.param_range.0 > edge.param_range.1 {
                el
            } else {
                ef
            };
            let rl = if edge.param_range.0 > edge.param_range.1 {
                ef
            } else {
                el
            };
            eprintln!(
                "EDGEKEY: sid={} canon={} pr=({:.4},{:.4}) n={} entry_first=({:.3},{:.3},{:.3}) entry_last=({:.3},{:.3},{:.3}) ret_first=({:.3},{:.3},{:.3}) ret_last=({:.3},{:.3},{:.3})",
                step_entity_id, canonical_id, edge.param_range.0, edge.param_range.1,
                entry.points_3d.len(),
                ef.map(|p| p.x).unwrap_or(f64::NAN), ef.map(|p| p.y).unwrap_or(f64::NAN), ef.map(|p| p.z).unwrap_or(f64::NAN),
                el.map(|p| p.x).unwrap_or(f64::NAN), el.map(|p| p.y).unwrap_or(f64::NAN), el.map(|p| p.z).unwrap_or(f64::NAN),
                rf.map(|p| p.x).unwrap_or(f64::NAN), rf.map(|p| p.y).unwrap_or(f64::NAN), rf.map(|p| p.z).unwrap_or(f64::NAN),
                rl.map(|p| p.x).unwrap_or(f64::NAN), rl.map(|p| p.y).unwrap_or(f64::NAN), rl.map(|p| p.z).unwrap_or(f64::NAN)
            );
        }

        // If the original edge was reversed, reverse the result for the caller
        if edge.param_range.0 > edge.param_range.1 {
            let mut pts = entry.points_3d.clone();
            let mut params = entry.params.clone();
            pts.reverse();
            params = params.into_iter().map(|p| 1.0 - p).collect();
            (pts, params)
        } else {
            (entry.points_3d.clone(), entry.params.clone())
        }
    }

    /// Get the cached discretization for an edge by TopoId (if it exists).
    pub fn get(&self, edge_id: TopoId) -> Option<&EdgeDiscretization> {
        // Try direct lookup first
        if let Some(entry) = self.entries.get(&EdgeCacheKey::TopoId(edge_id)) {
            return Some(entry);
        }
        // Try via secondary index (TopoId → canonical key)
        if let Some(key) = self.topo_id_to_key.get(&edge_id) {
            return self.entries.get(key);
        }
        None
    }

    /// Get the cached discretization for an edge mutably (if it exists).
    pub fn get_mut(&mut self, edge_id: TopoId) -> Option<&mut EdgeDiscretization> {
        // Try direct lookup first
        if self.entries.contains_key(&EdgeCacheKey::TopoId(edge_id)) {
            return self.entries.get_mut(&EdgeCacheKey::TopoId(edge_id));
        }
        // Try via secondary index
        if let Some(key) = self.topo_id_to_key.get(&edge_id).copied() {
            return self.entries.get_mut(&key);
        }
        None
    }

    /// Get the cached discretization by STEP entity ID.
    pub fn get_by_step_id(&self, step_id: i64) -> Option<&EdgeDiscretization> {
        self.entries.get(&EdgeCacheKey::StepEntityId(step_id))
    }

    /// Check if an edge is already in the cache.
    pub fn contains(&self, edge_id: TopoId) -> bool {
        self.entries.contains_key(&EdgeCacheKey::TopoId(edge_id))
            || self.topo_id_to_key.contains_key(&edge_id)
    }

    /// Check if a STEP edge is already in the cache.
    pub fn contains_step_id(&self, step_id: i64) -> bool {
        self.entries.contains_key(&EdgeCacheKey::StepEntityId(step_id))
    }

    /// Number of cached edges.
    pub fn len(&self) -> usize {
        self.entries.len()
    }

    /// Whether the cache is empty.
    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    /// Get cache statistics for debugging and validation.
    ///
    /// Key metrics:
    /// - `cache_hits` / (`cache_hits` + `cache_misses`) = hit rate.
    ///   Should be >50% for well-structured B-Rep data.
    /// - `shared_edges` should equal the number of edges shared by 2+ faces.
    /// - `cache_misses` should equal `total_edges` (each edge is discretized once).
    pub fn stats(&self) -> EdgeCacheStats {
        // Recompute shared_edges from uv_per_face (more accurate than counter)
        let shared = self.entries.values()
            .filter(|e| e.uv_per_face.len() >= 2)
            .count();
        EdgeCacheStats {
            total_edges: self.entries.len(),
            cache_hits: self.cache_hits,
            cache_misses: self.cache_misses,
            shared_edges: shared,
        }
    }

    /// Get the adaptive tolerance.
    pub fn adaptive_tolerance(&self) -> &AdaptiveTolerance {
        &self.adaptive_tol
    }

    /// Update the adaptive tolerance from a bounding box.
    pub fn set_adaptive_tolerance(&mut self, min: &Point3d, max: &Point3d) {
        self.adaptive_tol = AdaptiveTolerance::from_bounding_box(min, max);
    }

    /// Override the chord tolerance used for adaptive edge subdivision.
    ///
    /// Pass `Some(tol)` to make `adaptive_discretize` use `tol` instead of
    /// `adaptive_tol.chord_tolerance()` as its deviation threshold. Pass
    /// `None` to revert to the bbox-derived default.
    ///
    /// This is what the LOD/Quality selector uses to change the resolution
    /// of curved edges (arcs on cylinder caps, fillets, etc.) —
    /// `triangulate_solid()` calls `set_chord_tolerance_override(Some(params.max_deviation))`
    /// so a coarser LOD produces fewer edge samples and a finer LOD produces more.
    pub fn set_chord_tolerance_override(&mut self, tol: Option<f64>) {
        self.chord_tolerance_override = tol.filter(|t| t.is_finite() && *t > 0.0);
    }

    /// Get the currently effective chord tolerance (override if set, else adaptive).
    pub fn effective_chord_tolerance(&self) -> f64 {
        self.chord_tolerance_override
            .unwrap_or_else(|| self.adaptive_tol.chord_tolerance())
    }

    /// Pre-compute the per-axis-group sample count for all CIRCLE curves in the
    /// given edges. For each axis (quantized origin + direction), finds the
    /// MAX n across all circles sharing that axis — and stores it.
    ///
    /// This MUST be called before triangulation starts. It ensures that two
    /// circles on the same axis but with different radii (e.g., bottom ring
    /// R=30.36 and top ring R=35.22 of a cone tube face) get the SAME n —
    /// which is critical for watertightness (the tube face's bottom[i]→top[i]
    /// connection requires identical counts on both rings).
    ///
    /// The n computation uses the LOD-driven `effective_chord_tolerance()`,
    /// so a finer LOD produces more circle samples (and a coarser LOD fewer).
    /// The geometric formula: for a circle of radius R with chord tolerance d,
    ///   n = π / acos(1 - d/R) ≈ π · sqrt(R / (2d))  for small d/R
    /// We round n up to a multiple of 4 so that two circles with similar but
    /// not identical radii (but on the same axis) produce the SAME n.
    pub fn pre_compute_circle_axis_n<'a, I>(&mut self, edges: I)
    where
        I: IntoIterator<Item = &'a Edge>,
    {
        let chord_tol = self.effective_chord_tolerance();
        let mut per_axis_max: HashMap<AxisKey, usize> = HashMap::new();

        for edge in edges {
            let circle = match &edge.curve {
                Some(Curve3d::Circle(c)) => c,
                _ => continue,
            };
            let axis_key = AxisKey::from_circle(circle);
            // Compute n from chord tolerance and radius
            let n_for_this = compute_circle_n(circle.radius, chord_tol, self.max_samples);
            let entry = per_axis_max.entry(axis_key).or_insert(0);
            if n_for_this > *entry {
                *entry = n_for_this;
            }
        }

        // Merge into the persistent map (in case pre_compute is called multiple
        // times — e.g., for multi-shell solids). Take the max.
        for (k, v) in per_axis_max {
            let entry = self.circle_axis_n.entry(k).or_insert(0);
            if v > *entry {
                *entry = v;
            }
        }
    }

    /// Look up the pre-computed n for the axis of the given circle.
    /// Returns `None` if `pre_compute_circle_axis_n` was not called or the
    /// circle's axis was not seen.
    fn circle_n_for(&self, circle: &draper_geometry::Circle) -> Option<usize> {
        let key = AxisKey::from_circle(circle);
        self.circle_axis_n.get(&key).copied()
    }

    /// C5: Pre-compute per-group circle sample counts using FACE-based
    /// union-find alignment.
    ///
    /// Two circles need IDENTICAL sample counts iff their discretizations must
    /// match for watertightness — i.e., they are the two boundary rings of the
    /// same tube face (cone/cylinder lateral). Linking rules:
    ///
    /// 1. **Co-facial same-axis**: circles appearing in the SAME face's edge
    ///    list on the SAME axis line (canonical `AxisKey`) are linked. This
    ///    covers tube rings (cone r=5 @ z=0 + r=2.5 @ z=5), including
    ///    half-arc tube faces split at a seam.
    /// 2. **Transitivity through shared edges**: circles shared between faces
    ///    (stacked cones sharing a middle ring) link their groups, so the
    ///    whole connected component converges to one n.
    ///
    /// Circles NOT in any multi-circle group keep their own per-radius n —
    /// unlike `pre_compute_circle_axis_n`, which aligns ALL circles on an
    /// axis (correct but slow: independent features on a common axis, e.g.
    /// stacked bolt shafts in industrial assemblies, get inflated to the
    /// axis max, ~1.5× runtime on 8500-02_Vulcan.STEP).
    ///
    /// Must be called before triangulation starts (from
    /// `pre_populate_for_solid` / `pre_populate_for_solid_full`).
    pub fn pre_compute_circle_n_face_groups(&mut self, solid: &Solid) {
        let chord_tol = self.effective_chord_tolerance();

        // ---------- Union-Find over circle cache keys ----------
        struct DisjointSet {
            parent: Vec<usize>,
        }
        impl DisjointSet {
            fn new(n: usize) -> Self {
                Self { parent: (0..n).collect() }
            }
            fn find(&mut self, x: usize) -> usize {
                let mut root = x;
                while self.parent[root] != root {
                    root = self.parent[root];
                }
                // Path compression
                let mut cur = x;
                while self.parent[cur] != root {
                    let next = self.parent[cur];
                    self.parent[cur] = root;
                    cur = next;
                }
                root
            }
            fn union(&mut self, a: usize, b: usize) {
                let ra = self.find(a);
                let rb = self.find(b);
                if ra != rb {
                    self.parent[rb] = ra;
                }
            }
        }

        // Collect all distinct circle edges (by cache key) with their radius + axis.
        // node_meta: (cache_key, radius, axis_key)
        // C5 Stage 5: store-resolved edge lists — circle grouping works with
        // cleared per-face mirrors (canonical store entries carry the curves).
        let mut node_index: HashMap<EdgeCacheKey, usize> = HashMap::new();
        let mut node_meta: Vec<(EdgeCacheKey, f64, AxisKey)> = Vec::new();
        for face in solid.faces() {
            for edge in solid.face_edges(face) {
                if edge.degenerate { continue; }
                let circle = match &edge.curve {
                    Some(Curve3d::Circle(c)) => c,
                    _ => continue,
                };
                let key = EdgeCacheKey::from_edge(edge);
                if !node_index.contains_key(&key) {
                    node_index.insert(key, node_meta.len());
                    node_meta.push((key, circle.radius, AxisKey::from_circle(circle)));
                }
            }
        }

        let mut dsu = DisjointSet::new(node_meta.len());

        // Rule 1: co-facial same-axis circles are linked — but ONLY for
        // surfaces whose triangulation requires ring-count matching: the
        // Cone/Cylinder tube-grid paths (`split_boundary_into_rings_with_u`
        // + `use_cached_top`). Torus faces also contain same-axis circle
        // pairs (inner/outer equator) but their grid triangulation does NOT
        // need equal counts — linking them inflates sample counts ~3× on
        // fillet-heavy industrial models (8500-02_Vulcan.STEP).
        for face in solid.faces() {
            let is_tube_surface = matches!(
                face.surface,
                Some(Surface::Cylinder(_)) | Some(Surface::Cone(_))
            );
            if !is_tube_surface {
                continue;
            }
            // (axis_key, node ids in this face on that axis)
            let mut face_axis_members: HashMap<AxisKey, Vec<usize>> = HashMap::new();
            for edge in solid.face_edges(face) {
                if edge.degenerate { continue; }
                let circle = match &edge.curve {
                    Some(Curve3d::Circle(c)) => c,
                    _ => continue,
                };
                let key = EdgeCacheKey::from_edge(edge);
                // Edges in face.edges always have an entry (inserted above)
                if let Some(&idx) = node_index.get(&key) {
                    face_axis_members
                        .entry(AxisKey::from_circle(circle))
                        .or_default()
                        .push(idx);
                }
            }
            for (_, members) in face_axis_members {
                if members.len() >= 2 {
                    for w in members.windows(2) {
                        dsu.union(w[0], w[1]);
                    }
                }
            }
        }

        // Per-component max n.
        let mut comp_n: HashMap<usize, usize> = HashMap::new();
        for (idx, (_, radius, _)) in node_meta.iter().enumerate() {
            let root = dsu.find(idx);
            let n = compute_circle_n(*radius, chord_tol, self.max_samples);
            let entry = comp_n.entry(root).or_insert(0);
            if n > *entry {
                *entry = n;
            }
        }

        // Fill the per-key map. Only circles that are actually in a
        // multi-circle group get an override — singletons fall through to
        // the per-radius computation in `adaptive_discretize`.
        let mut comp_size: HashMap<usize, usize> = HashMap::new();
        for idx in 0..node_meta.len() {
            *comp_size.entry(dsu.find(idx)).or_insert(0) += 1;
        }
        for (idx, (key, _, _)) in node_meta.iter().enumerate() {
            let root = dsu.find(idx);
            if comp_size.get(&root).copied().unwrap_or(0) >= 2 {
                if let Some(&n) = comp_n.get(&root) {
                    self.circle_group_n.insert(*key, n);
                }
            }
        }
    }

    /// Look up the face-group-aligned n for a circle edge (C5).
    /// Returns `None` if the edge's circle is not part of a multi-circle
    /// alignment group.
    fn circle_group_n_for(&self, edge: &Edge) -> Option<usize> {
        let key = EdgeCacheKey::from_edge(edge);
        self.circle_group_n.get(&key).copied()
    }

    /// s175: pre-compute the per-key CAPS for the v2 consumer-aware span
    /// budget (`DRAPPER_EDGE_SPAN_BUDGET=2`). Replaces the whole map on
    /// every call (one call per BREP — cache keys are STEP-id-scoped, so
    /// cross-BREP collisions cannot occur; the replace is the reset).
    ///
    /// Input: one `(surface, edges)` pair per face of the BREP (the
    /// converter's `face_data_list`). Rules, all MEASURED (s174 refutation
    /// legs + s175 consumer map, forensics/s175):
    ///
    /// 1. **Full circles are exempt** (span ≥ 2π − 1e-9): the axis/group
    ///    ring contracts are span-blind BY DESIGN (cone desync R=30.36/
    ///    35.22, s134-1a) — as in v1.
    /// 2. **Every partial arc gets cap = max(own span-need, 32)** where
    ///    span-need is the v1 formula at the LOD chord tolerance
    ///    (ceil(span/δ)+1, δ = 2·acos(1−tol/r), tol ≥ 2r → δ = π) and 32
    ///    is the corpus-validated hint floor (hint=32 on every circle
    ///    edge of the corpus, both legs of s174). The v1 refutation caps
    ///    were ALL below this floor (BOOT 5/6, bricks 2, wire-torus 3,
    ///    razor blade 2-11) — v2 cannot reproduce them by construction.
    /// 3. **Tube components sync** (C5 linking, STEP-path port): co-
    ///    facial same-axis circles on Cylinder/Cone faces + transitivity
    ///    through shared edges form components; all partial members share
    ///    cap = max(32, max member span-need). Without this, a cone's two
    ///    rims (different radii → different needs > 32) would desync,
    ///    fail `use_cached_top`'s count check, and leak through the
    ///    analytic top-row fallback.
    /// 4. **A component containing a full circle gets NO caps**: the full
    ///    member keeps its legacy (axis/group) n; capping only the partial
    ///    partners would desync the same `use_cached_top` count check.
    ///    Sync trumps reduction.
    ///
    /// Determinism: node order = face/edge iteration order (the caller's
    /// deterministic `face_data_list`); component maxima are computed by
    /// index loops, never by HashMap iteration.
    pub fn pre_compute_span_budget_v2<'a, I>(&mut self, faces: I)
    where
        I: IntoIterator<Item = (&'a Surface, &'a [Edge])>,
    {
        // Env gate here as well as at consume time: a plain unset run must
        // not pay the union-find cost, and the converter calls this only
        // under the same env check (belt and suspenders).
        if !matches!(
            std::env::var("DRAPPER_EDGE_SPAN_BUDGET").as_deref(),
            Ok("2")
        ) {
            return;
        }
        let chord_tol = self.effective_chord_tolerance();
        let two_pi = 2.0 * std::f64::consts::PI;

        // v1's span-need formula (edge_cache s174), factored out so v2 and
        // v1 can never drift apart mathematically.
        let span_need = |radius: f64, span: f64| -> usize {
            if !radius.is_finite() || radius <= 0.0 || !chord_tol.is_finite() || chord_tol <= 0.0
            {
                return 0; // no tolerance signal → no cap from need (floor still applies)
            }
            let dtheta = if chord_tol >= 2.0 * radius {
                std::f64::consts::PI
            } else {
                2.0 * (1.0 - chord_tol / radius).clamp(-1.0, 1.0).acos()
            };
            ((span / dtheta).ceil() as usize).saturating_add(1).max(2)
        };

        // ── Collect circle nodes (dedup by cache key, insertion order) ──
        let mut node_index: HashMap<EdgeCacheKey, usize> = HashMap::new();
        let mut node_meta: Vec<(EdgeCacheKey, f64, AxisKey, f64, bool)> = Vec::new();
        // (radius, axis, span, is_full)
        let faces: Vec<_> = faces.into_iter().collect();
        for (surface, edges) in faces.iter().map(|(s, e)| (*s, *e)) {
            let _ = surface; // rule 3 needs the face type — collected below
            for edge in edges {
                if edge.degenerate {
                    continue;
                }
                let circle = match &edge.curve {
                    Some(Curve3d::Circle(c)) => c,
                    _ => continue,
                };
                let key = EdgeCacheKey::from_edge(edge);
                if let std::collections::hash_map::Entry::Vacant(e) = node_index.entry(key) {
                    let span = (edge.param_range.1 - edge.param_range.0).abs();
                    let is_full = span >= two_pi - 1e-9;
                    e.insert(node_meta.len());
                    node_meta.push((
                        key,
                        circle.radius,
                        AxisKey::from_circle(circle),
                        span,
                        is_full,
                    ));
                }
            }
        }
        if node_meta.is_empty() {
            self.span_budget_v2_caps.clear();
            return;
        }

        // ── Union-find: C5 rules, STEP-path port ─────────────────────────
        struct Dsu {
            parent: Vec<usize>,
        }
        impl Dsu {
            fn new(n: usize) -> Self {
                Self { parent: (0..n).collect() }
            }
            fn find(&mut self, x: usize) -> usize {
                let mut root = x;
                while self.parent[root] != root {
                    root = self.parent[root];
                }
                let mut cur = x;
                while self.parent[cur] != root {
                    let next = self.parent[cur];
                    self.parent[cur] = root;
                    cur = next;
                }
                root
            }
            fn union(&mut self, a: usize, b: usize) {
                let ra = self.find(a);
                let rb = self.find(b);
                if ra != rb {
                    self.parent[rb] = ra;
                }
            }
        }
        let mut dsu = Dsu::new(node_meta.len());

        // Rule 3: co-facial same-axis circles on Cylinder/Cone faces (the
        // tube-grid ring-count consumers — split_boundary_into_rings_with_u
        // + use_cached_top). Torus/Sphere faces are NOT linked (their grids
        // are count-agnostic: zipper bands / merged partitions); a full
        // circle inside a Torus-consumed component does not force partner
        // caps off unless the component is ALSO a Cylinder/Cone component.
        for (surface, edges) in faces.iter().map(|(s, e)| (*s, *e)) {
            let is_tube_surface = matches!(
                surface,
                Surface::Cylinder(_) | Surface::Cone(_)
            );
            if !is_tube_surface {
                continue;
            }
            // (axis_key, node ids in this face on that axis)
            let mut face_axis_members: HashMap<AxisKey, Vec<usize>> = HashMap::new();
            for edge in edges {
                if edge.degenerate {
                    continue;
                }
                let circle = match &edge.curve {
                    Some(Curve3d::Circle(c)) => c,
                    _ => continue,
                };
                let key = EdgeCacheKey::from_edge(edge);
                if let Some(&idx) = node_index.get(&key) {
                    face_axis_members
                        .entry(AxisKey::from_circle(circle))
                        .or_default()
                        .push(idx);
                }
            }
            for (_, members) in face_axis_members {
                if members.len() >= 2 {
                    for w in members.windows(2) {
                        dsu.union(w[0], w[1]);
                    }
                }
            }
        }
        // (Shared-edge transitivity is structural: a shared circle IS one
        // node — the C5 rule-2 link is already encoded in the key dedup.)

        // ── Per-component caps (index loops — deterministic) ────────────
        let n_nodes = node_meta.len();
        let mut comp_cap: Vec<Option<usize>> = vec![None; n_nodes];
        let mut comp_has_full: Vec<bool> = vec![false; n_nodes]; // indexed by ROOT
        for (idx, (_, radius, _, span, is_full)) in node_meta.iter().enumerate() {
            let root = dsu.find(idx);
            if *is_full {
                comp_has_full[root] = true;
            }
            let need = span_need(*radius, *span);
            let slot = &mut comp_cap[root];
            *slot = Some(match *slot {
                None => need,
                Some(c) => c.max(need),
            });
        }

        const HINT_FLOOR: usize = 32; // corpus-validated (hint=32 on every
        // corpus circle edge; the floor every s173 status was measured at)

        // ── Fill the per-key map ─────────────────────────────────────────
        let mut caps: HashMap<EdgeCacheKey, usize> = HashMap::new();
        for (idx, (key, _, _, _, is_full)) in node_meta.iter().enumerate() {
            if *is_full {
                continue; // rule 1: full circles exempt
            }
            let root = dsu.find(idx);
            if comp_has_full[root] {
                continue; // rule 4: sync trumps reduction
            }
            let need = comp_cap[root].unwrap_or(0);
            caps.insert(*key, need.max(HINT_FLOOR));
        }
        self.span_budget_v2_caps = caps;
    }

    /// Pre-compute a shared interior refinement grid for a single NURBS surface.
    ///
    /// The grid covers the FULL surface parameter range (u_min..u_max,
    /// v_min..v_max) and is chord-error-compliant: every grid cell's chord
    /// deviation is below `effective_chord_tolerance()`.
    ///
    /// The grid is stored in the cache keyed by `nurbs_surface_hash()`.
    /// When a NURBS face is triangulated, `get_nurbs_refinement_grid()` is
    /// called to retrieve the grid, which is then filtered by the face's
    /// UV domain. This ensures all faces sharing the same NURBS surface
    /// entity get the SAME interior Steiner points — critical for
    /// watertightness (MS-2 from audit plan).
    ///
    /// # Algorithm
    /// 1. Start with knot-span midpoints (1 per span).
    /// 2. For each grid cell, compute chord error = distance from midpoint
    ///    of the 4 corners' 3D points to surface.point_at(midpoint UV).
    /// 3. If chord error > tolerance, subdivide the cell into 4 sub-cells.
    /// 4. Repeat until convergence or max_iterations.
    /// 5. Return the final grid (all cell midpoints).
    pub fn pre_compute_nurbs_refinement_grid(
        &mut self,
        nurbs: &draper_geometry::NurbsSurface,
        max_iterations: usize,
    ) {
        let hash = nurbs_surface_hash(nurbs);

        // Skip if already computed (e.g., multiple faces sharing the surface)
        if self.nurbs_refinement_grids.contains_key(&hash) {
            return;
        }

        let chord_tol = self.effective_chord_tolerance();
        let surface = Surface::Nurbs(nurbs.clone());

        // Get full parameter range from knots
        let u_min = nurbs.u_knots.first().copied().unwrap_or(0.0);
        let u_max = nurbs.u_knots.last().copied().unwrap_or(1.0);
        let v_min = nurbs.v_knots.first().copied().unwrap_or(0.0);
        let v_max = nurbs.v_knots.last().copied().unwrap_or(1.0);

        if u_max <= u_min || v_max <= v_min {
            self.nurbs_refinement_grids.insert(hash, Vec::new());
            return;
        }

        // Build initial grid from knot-span midpoints
        let mut u_coords: Vec<f64> = Vec::new();
        let mut v_coords: Vec<f64> = Vec::new();

        // Use interior knot values + midpoints between consecutive knots
        for i in 0..nurbs.u_knots.len().saturating_sub(1) {
            let k0 = nurbs.u_knots[i];
            let k1 = nurbs.u_knots[i + 1];
            if k1 > k0 {
                u_coords.push(k0 + 0.5 * (k1 - k0));
            }
        }
        for i in 0..nurbs.v_knots.len().saturating_sub(1) {
            let k0 = nurbs.v_knots[i];
            let k1 = nurbs.v_knots[i + 1];
            if k1 > k0 {
                v_coords.push(k0 + 0.5 * (k1 - k0));
            }
        }

        // Cartesian product → initial grid
        let mut grid: Vec<Point2d> = Vec::new();
        for &u in &u_coords {
            for &v in &v_coords {
                grid.push(Point2d::new(u, v));
            }
        }

        // Iterative refinement: check chord error and add midpoints where needed
        for _iter in 0..max_iterations {
            let mut new_points: Vec<Point2d> = Vec::new();
            let mut refined = false;

            // For each pair of adjacent grid points (in u and v), check chord error
            // and subdivide if needed.
            let mut sorted_u: Vec<f64> = u_coords.clone();
            sorted_u.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
            sorted_u.dedup_by(|a, b| (*a - *b).abs() < 1e-12);

            let mut sorted_v: Vec<f64> = v_coords.clone();
            sorted_v.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
            sorted_v.dedup_by(|a, b| (*a - *b).abs() < 1e-12);

            // Check each cell (u_i, v_j) → (u_{i+1}, v_{j+1})
            for i in 0..sorted_u.len().saturating_sub(1) {
                for j in 0..sorted_v.len().saturating_sub(1) {
                    let u0 = sorted_u[i];
                    let u1 = sorted_u[i + 1];
                    let v0 = sorted_v[j];
                    let v1 = sorted_v[j + 1];

                    let um = (u0 + u1) * 0.5;
                    let vm = (v0 + v1) * 0.5;

                    // 4 corners
                    let p00 = surface.point_at(u0, v0);
                    let p10 = surface.point_at(u1, v0);
                    let p01 = surface.point_at(u0, v1);
                    let p11 = surface.point_at(u1, v1);

                    // Midpoint of 4 corners (linear interpolation)
                    let p_mid_linear = Point3d::new(
                        (p00.x + p10.x + p01.x + p11.x) * 0.25,
                        (p00.y + p10.y + p01.y + p11.y) * 0.25,
                        (p00.z + p10.z + p01.z + p11.z) * 0.25,
                    );

                    // True surface point at midpoint
                    let p_mid_surface = surface.point_at(um, vm);

                    // Chord error
                    let err = p_mid_linear.distance_to(&p_mid_surface);
                    if err > chord_tol {
                        // Subdivide: add midpoint
                        new_points.push(Point2d::new(um, vm));
                        refined = true;
                    }
                }
            }

            if !refined {
                break;
            }

            // Add new points to grid and update coordinate lists
            for p in &new_points {
                if !u_coords.iter().any(|&u| (u - p.u).abs() < 1e-12) {
                    u_coords.push(p.u);
                }
                if !v_coords.iter().any(|&v| (v - p.v).abs() < 1e-12) {
                    v_coords.push(p.v);
                }
            }
            grid.extend(new_points);
        }

        // Clamp to parameter range and dedup
        let mut filtered: Vec<Point2d> = Vec::new();
        for p in &grid {
            let u = p.u.clamp(u_min, u_max);
            let v = p.v.clamp(v_min, v_max);
            let pt = Point2d::new(u, v);
            if !filtered.iter().any(|q| (q.u - pt.u).abs() < 1e-12 && (q.v - pt.v).abs() < 1e-12) {
                filtered.push(pt);
            }
        }

        log::debug!(
            "NURBS refinement grid: hash={:x}, {} points, chord_tol={:.4}, range u=[{:.3},{:.3}] v=[{:.3},{:.3}]",
            hash, filtered.len(), chord_tol, u_min, u_max, v_min, v_max
        );

        self.nurbs_refinement_grids.insert(hash, filtered);
    }

    /// Get the pre-computed NURBS refinement grid for the given surface.
    /// Returns `None` if `pre_compute_nurbs_refinement_grid` was not called
    /// for this surface.
    pub fn get_nurbs_refinement_grid(&self, nurbs: &draper_geometry::NurbsSurface) -> Option<&Vec<Point2d>> {
        let hash = nurbs_surface_hash(nurbs);
        self.nurbs_refinement_grids.get(&hash)
    }

    /// Store a surface-level canonical CDT (converter pre-pass).
    pub fn set_canonical_surface_cdt(
        &mut self,
        nurbs: &draper_geometry::NurbsSurface,
        cdt: crate::surface_canonical::CanonicalSurfaceCdt,
    ) {
        let hash = nurbs_surface_hash(nurbs);
        self.canonical_surface_cdts.insert(hash, cdt);
    }

    /// Get the surface-level canonical CDT for the given NURBS surface
    /// (`None` when the pre-pass did not build one — legacy path).
    pub fn get_canonical_surface_cdt(
        &self,
        nurbs: &draper_geometry::NurbsSurface,
    ) -> Option<&crate::surface_canonical::CanonicalSurfaceCdt> {
        let hash = nurbs_surface_hash(nurbs);
        self.canonical_surface_cdts.get(&hash)
    }

    /// session-40 surgical probe: (content hash, cdt-map len, cache address)
    /// — distinguishes hash-drift vs map-clear vs different-object.
    pub fn canonical_cdt_probe(
        &self,
        nurbs: &draper_geometry::NurbsSurface,
    ) -> (u64, usize, usize) {
        let hash = nurbs_surface_hash(nurbs);
        (hash, self.canonical_surface_cdts.len(), self as *const _ as usize)
    }

    /// Adaptively discretize an edge based on curve curvature.
    ///
    /// Starts with uniformly-spaced points based on the hint, then recursively
    /// subdivides where the chord deviation exceeds the adaptive threshold.
    fn adaptive_discretize(&self, edge: &Edge, n_samples_hint: usize) -> (Vec<Point3d>, Vec<f64>) {
        let curve = match &edge.curve {
            Some(c) => c,
            None => {
                // No curve geometry — just use start/end points
                let (p0, p1) = match (edge.start_point(), edge.end_point()) {
                    (Some(a), Some(b)) => (a, b),
                    _ => return (vec![], vec![]),
                };
                return (vec![p0, p1], vec![0.0, 1.0]);
            }
        };

        let (t_min, t_max) = edge.param_range;

        // For line edges, just return endpoints
        if matches!(curve, Curve3d::Line(_)) {
            return (
                vec![curve.point_at(t_min), curve.point_at(t_max)],
                vec![0.0, 1.0],
            );
        }

        // For composite curves, discretize segment-by-segment to ensure
        // we get proper sampling at segment boundaries (where curvature
        // changes abruptly). Then concatenate the results.
        if let Curve3d::Composite { segments, cum_lengths } = curve {
            let mut all_points: Vec<Point3d> = Vec::new();
            let mut all_params: Vec<f64> = Vec::new();

            for (i, seg) in segments.iter().enumerate() {
                let seg_start_frac = if i == 0 { 0.0 } else { cum_lengths[i - 1] };
                let seg_end_frac = cum_lengths[i];

                // Determine sample count for this segment
                let seg_n = if matches!(seg, Curve3d::Line(_)) { 2 } else { n_samples_hint.max(8) };

                // Create a sub-edge for this segment
                let (seg_t_min, seg_t_max) = seg.param_range();
                let seg_edge = Edge::new(seg.clone(), (seg_t_min, seg_t_max));
                let (mut seg_points, mut seg_params) = self.adaptive_discretize(&seg_edge, seg_n);

                // Remap local params to global composite param range [0,1]
                for p in &mut seg_params {
                    *p = seg_start_frac + *p * (seg_end_frac - seg_start_frac);
                }

                // MS-4: Robust deduplication for composite curve joints.
                // Previous code used a tight 1e-12 tolerance which could miss
                // close-but-not-identical points (FP drift from different curve
                // evaluations). Now uses a model-scale-aware tolerance and
                // snaps the joint point to the midpoint for consistency.
                if !all_points.is_empty() && !seg_points.is_empty() {
                    let last = *all_points.last().unwrap();
                    let first = seg_points[0];
                    let dx = first.x - last.x;
                    let dy = first.y - last.y;
                    let dz = first.z - last.z;
                    let dist_sq = dx * dx + dy * dy + dz * dz;

                    // Use model-scale-aware tolerance (1 PPM of model scale)
                    let dedup_tol = self.adaptive_tol.merge_tolerance();
                    let dedup_tol_sq = dedup_tol * dedup_tol;

                    if dist_sq < dedup_tol_sq {
                        // Points are close enough to deduplicate.
                        // If they're not bit-identical, snap to midpoint
                        // and apply deterministic_round_point for consistency.
                        if dist_sq > 1e-20 {
                            let mid = Point3d::new(
                                (last.x + first.x) * 0.5,
                                (last.y + first.y) * 0.5,
                                (last.z + first.z) * 0.5,
                            );
                            let rounded = deterministic_round_point(mid);
                            *all_points.last_mut().unwrap() = rounded;
                        }
                        seg_points.remove(0);
                        seg_params.remove(0);
                    } else {
                        // Points are NOT close — this indicates a gap in the
                        // composite curve. Log a warning but continue (the gap
                        // will be caught by weld_boundary_edge_vertices later).
                        if dist_sq < (dedup_tol * 10.0).powi(2) {
                            log::warn!(
                                "composite_curve: joint gap {:.2e} > tol {:.2e} — segments may not connect properly",
                                dist_sq.sqrt(), dedup_tol,
                            );
                        }
                    }
                }

                all_points.extend(seg_points);
                all_params.extend(seg_params);
            }

            return (all_points, all_params);
        }

        // Adaptive subdivision threshold: use LOD override if set, else adaptive.
        let max_deviation = self.effective_chord_tolerance();

        // For CIRCLE curves, use a UNIFORM angular grid. The number of points
        // is determined by `pre_compute_circle_axis_n` (preferred) or computed
        // from the LOD-driven chord tolerance as a fallback.
        //
        // CRITICAL for watertightness: when two circles on the same axis have
        // different radii (e.g., R=30.36 bottom ring + R=35.22 top ring of a
        // cone tube face), they MUST have the SAME number of points at the
        // SAME angular positions. The `pre_compute_circle_axis_n` method
        // ensures this by computing the MAX n across all circles sharing an
        // axis — so both rings get the same n.
        //
        // LOD response: the chord tolerance (set by `set_chord_tolerance_override`)
        // feeds into `compute_circle_n`, so a finer LOD produces more samples.
        // The fallback (no pre-compute) still uses LOD, but only per-circle —
        // which may break watertightness for multi-radius tube faces. Therefore
        // `pre_compute_circle_axis_n` MUST be called before triangulation.
        if let Curve3d::Circle(ref circle) = curve {
            // Determine n: prefer the C5 face-group-aligned value (tube rings),
            // then the legacy per-axis value, else compute from chord tolerance
            // and this circle's radius.
            let hint_floor = n_samples_hint.max(8).min(self.max_samples);
            // s174 trace: per-circle-edge n attribution (DRAPPER_EDGE_N_TRACE;
            // forensics only — zero behavior change when unset). Measured
            // motivation: the f44 wall of Spit #27977 carries ~473 boundary
            // points against 4 on the ~4.7-long far side (the s168 density
            // cliff) — WHICH of the three n sources inflates it is a
            // measurement question, not a code-reading question.
            let n_trace = std::env::var("DRAPPER_EDGE_N_TRACE").is_ok();
            let (n, n_src) = if let Some(n_group) = self.circle_group_n_for(edge) {
                // C5: aligned with the other rings of this tube face.
                // NOT scaled (see comment above).
                (n_group.max(hint_floor), 'G')
            } else if let Some(n_pre) = self.circle_n_for(circle) {
                // Use the pre-computed (axis-group max) n. Also enforce a
                // minimum based on the hint so we don't UNDER-tessellate when
                // the pre-compute was done with a stale tolerance.
                (n_pre.max(hint_floor), 'A')
            } else {
                // Fallback: per-circle n from chord tolerance
                let chord_tol = self.effective_chord_tolerance();
                let n_from_tol = compute_circle_n(circle.radius, chord_tol, self.max_samples);
                (n_from_tol.max(hint_floor), 'T')
            };
            // Final clamp to max_samples
            let mut n = n.min(self.max_samples).max(2);
            // ── s174 SPAN BUDGET v1 / s175 v2 (opt-in; unset/0 = OFF =
            //    bit-exact legacy) ──────────────────────────────────────
            // The s168 density cliff (Spit #27977 f44: ~473 wall boundary
            // points against 4 on the far side) is born HERE, in the n
            // resolution: every source is SPAN-BLIND. Measured (s174
            // DRAPPER_EDGE_N_TRACE): ALL 514 Spit circles resolve via the
            // axis pre-compute (the axis max of OTHER circles on the same
            // axis line), the wall micro-joint #23971 (span=1.3e-3 rad)
            // inherits n=76 (~1000× its own chord-tol need), the 14 r=2.25
            // wall arcs inherit 36/48 (need 2-24), and the hint floor (32)
            // is per-TYPE, not per-length.
            //
            // v1 (=1) caps n by the arc's OWN angular span at the SAME
            // chord tolerance the full-circle formula uses:
            //   δ = 2·acos(1 − chord_tol/r)  — angular step, sagitta = tol
            //       (chord_tol ≥ 2r → δ = π: any chord satisfies)
            //   n_span = ceil(span/δ) + 1   — segments + endpoints, ≥ 2
            // The cap only ever REDUCES n (never below what the tolerance
            // demands), so quality is preserved by construction.
            //
            // EXEMPTIONS (alignment contracts that are span-blind BY DESIGN):
            //  * full circles (span ≥ 2π − 1e-9): the axis/group ring
            //    contracts require equal n AND equal angular positions for
            //    welding rings of DIFFERENT radii (cone R=30.36 bottom +
            //    R=35.22 top) — a per-radius span cap would desync them;
            //  * the C5 face-group source ('G'): tube rings keep the group
            //    count for the tube grid, whatever their span.
            // Partial arcs on the axis path ('A') carry no weld-count
            // contract (interior points live inside one boundary chain;
            // the chain welds endpoint-to-endpoint) — the corpus gates
            // measure this claim.
            //
            // v1 was REFUTED corpus-wide (s174: REAL 42→167 — BOOT fillet
            // bands folded at n=5/6, brick fillet walls hit the <3-point
            // ring guard and leaked 44% boundary, the #31361 wire-torus
            // lost strip detection at n=3, razor #10211's blade died at
            // n=2-11 vs legacy 32 = the s162 anchor). Every refutation cap
            // was BELOW the hint floor 32.
            //
            // v2 (=2, s175 consumer-aware) keeps the budget but makes the
            // structural contracts explicit (measured, forensics/s175):
            //   cap = max(own span-need, 32, tube-component sync-max)
            // with full circles exempt and full-circle-containing
            // components exempt (sync trumps reduction — see
            // `pre_compute_span_budget_v2`). v2 therefore only removes
            // the axis-max inflation ABOVE the corpus-validated hint
            // floor; it cannot reproduce any v1 refutation by
            // construction. The per-key caps live in
            // `span_budget_v2_caps` (empty map = no-op: builder/native
            // paths, single-face local caches).
            let span_budget_mode = match std::env::var("DRAPPER_EDGE_SPAN_BUDGET").as_deref() {
                Ok("1") => 1,
                Ok("2") => 2,
                // s177 v3 (flip-decision leg): the v1 span-need cap with a
                // STRUCTURAL FLOOR — the measured minimum any edge CONSUMER
                // can survive on (tube grids need a partial-wrap ring ≥3,
                // planar hole loops degenerate below ~4 points on the hole
                // cycle, the s162 razor anchor dies at 2–11). The floor is
                // parameterized by DRAPPER_SPAN_FLOOR for the measurement
                // ladder; the default is the measured never-worse minimum.
                Ok("3") => 3,
                _ => 0,
            };
            let mut n_span_reported = 0usize;
            if (span_budget_mode == 1 || span_budget_mode == 3) && n_src != 'G' {
                let span = (t_max - t_min).abs();
                let two_pi = 2.0 * std::f64::consts::PI;
                if span < two_pi - 1e-9
                    && circle.radius.is_finite()
                    && circle.radius > 0.0
                {
                    let chord_tol = self.effective_chord_tolerance();
                    if chord_tol.is_finite() && chord_tol > 0.0 {
                        let dtheta = if chord_tol >= 2.0 * circle.radius {
                            std::f64::consts::PI
                        } else {
                            2.0 * (1.0 - chord_tol / circle.radius).clamp(-1.0, 1.0).acos()
                        };
                        let mut n_span = ((span / dtheta).ceil() as usize).saturating_add(1).max(2);
                        if span_budget_mode == 3 {
                            // v3 structural floor: never cap below the
                            // consumer-survivable minimum. Ladder env
                            // DRAPPER_SPAN_FLOOR; measured s177 legs
                            // (forensics/s177): 2=v1 (bricks BAD, razor
                            // destroyed), 3, 6 — the corpus REAL minimum
                            // with TSB (30 vs legacy 42; Vulcan 0), 8, 12
                            // (bricks 3/3 WATERTIGHT, SHIFTER2 0 — but
                            // TSB preempts clean Vulcan grids there, 19
                            // REAL, and without TSB the BOOT bands die,
                            // trans 96). Default = the measured corpus
                            // optimum 6; the flip is REFUSED by the
                            // ladder (no never-worse configuration:
                            // Zent/trans bnd-status + SHIFTER2 7 vs 0).
                            let floor = std::env::var("DRAPPER_SPAN_FLOOR")
                                .ok()
                                .and_then(|v| v.parse::<usize>().ok())
                                .unwrap_or(6);
                            n_span = n_span.max(floor.max(2));
                        }
                        n_span_reported = n_span;
                        if n > n_span {
                            n = n_span;
                        }
                    }
                }
            } else if span_budget_mode == 2 && n_src != 'G' {
                // Full circles carry no entry in the caps map (rule 1), so
                // the span guard below is belt-and-suspenders, not the
                // exemption itself.
                let span = (t_max - t_min).abs();
                let two_pi = 2.0 * std::f64::consts::PI;
                if span < two_pi - 1e-9 {
                    let key = EdgeCacheKey::from_edge(edge);
                    if let Some(&cap) = self.span_budget_v2_caps.get(&key) {
                        n_span_reported = cap;
                        if n > cap {
                            n = cap;
                        }
                    }
                }
            }
            if n_trace {
                // Angular span (rad) — the circle parameter IS the angle
                // (curve.rs: point_at(t) = center + r·(cos t·x̂ + sin t·ŷ)).
                let span = (t_max - t_min).abs();
                let chord_len = 2.0 * circle.radius * (span * 0.5).sin();
                eprintln!(
                    "[EDGE_N trace] step_id={:?} r={:.6} span={:.6e}rad chord={:.6e} \
                     hint={} hint_floor={} src={} n={} span_budget={} n_span={}",
                    edge.step_entity_id, circle.radius, span, chord_len,
                    n_samples_hint, hint_floor, n_src, n,
                    span_budget_mode, n_span_reported
                );
            }
            let mut points: Vec<Point3d> = Vec::with_capacity(n);
            let mut t_params: Vec<f64> = Vec::with_capacity(n);
            for i in 0..n {
                let t_norm = if n > 1 { i as f64 / (n - 1) as f64 } else { 0.0 };
                let t = t_min + t_norm * (t_max - t_min);
                points.push(curve.point_at(t));
                t_params.push(t_norm);
            }
            return (points, t_params);
        }

        // For other curve types (NURBS, etc.), keep the adaptive refinement.
        // Start with uniformly spaced points based on hint.
        //
        // C5 perf fix: scale the initial sample count by the fraction of the
        // curve's natural param range that this edge actually covers. STEP
        // files from some exporters split boundary curves into MANY tiny
        // segments (e.g., Vulcan's torus fillets: 32 arcs + 32 "connector"
        // NURBS edges spanning 0.0002 of the param range). Giving each tiny
        // segment the full hint (20) points over-samples the boundary ~10×
        // and inflates industrial meshes. The adaptive chord refinement below
        // still subdivides up when the geometry actually requires it, so
        // quality is preserved; only genuinely tiny edges stay coarse.
        let n_initial = n_samples_hint.min(self.max_samples).max(2);
        let mut t_params: Vec<f64> = vec![0.0]; // Normalized parameter [0, 1]
        let mut points: Vec<Point3d> = vec![curve.point_at(t_min)];

        for i in 1..n_initial {
            let t_norm = i as f64 / (n_initial - 1) as f64;
            let t = t_min + t_norm * (t_max - t_min);
            points.push(curve.point_at(t));
            t_params.push(t_norm);
        }

        // Refine: check chord deviation and subdivide where needed
        let mut refined = true;
        let mut refinement_passes = 0;
        let max_refinement_passes = 5;

        while refined && refinement_passes < max_refinement_passes && points.len() < self.max_samples {
            refined = false;
            refinement_passes += 1;

            let mut i = 0;
            while i < points.len() - 1 && points.len() < self.max_samples {
                let p0 = points[i];
                let p2 = points[i + 1];

                // Compute midpoint parameter
                let t_mid = (t_params[i] + t_params[i + 1]) * 0.5;
                let t_actual = t_min + t_mid * (t_max - t_min);
                let p_mid = curve.point_at(t_actual);

                // Check chord deviation: distance from midpoint to the chord
                let deviation = point_to_chord_distance(&p_mid, &p0, &p2);

                if deviation > max_deviation {
                    // Subdivide: insert midpoint
                    points.insert(i + 1, p_mid);
                    t_params.insert(i + 1, t_mid);
                    refined = true;
                    i += 2; // Skip the newly inserted point
                } else {
                    i += 1;
                }
            }
        }

        // s174 trace: the non-circle adaptive path result (initial grid +
        // chord-deviation refinement). The f44 wall B-splines route here;
        // their final density vs the far side is the second half of the
        // s168 density-cliff attribution.
        if std::env::var("DRAPPER_EDGE_N_TRACE").is_ok() {
            let span = (t_max - t_min).abs();
            let curve_tag = match curve {
                Curve3d::Nurbs(_) => 'N',
                Curve3d::Ellipse(_) => 'E',
                Curve3d::Composite { .. } => 'C',
                _ => '?',
            };
            eprintln!(
                "[EDGE_N trace] step_id={:?} type={} span={:.6e} hint={} n_initial={} \
                 refined_passes={} final_n={} max_samples={}",
                edge.step_entity_id, curve_tag, span, n_samples_hint, n_initial,
                refinement_passes, points.len(), self.max_samples
            );
        }

        (points, t_params)
    }

    /// Compute UV coordinates for a set of 3D points on a surface.
    ///
    /// If a Curve2d (analytical PCURVE) is provided, UV coordinates are computed
    /// by evaluating the curve at the corresponding parameter values. This is more
    /// accurate and faster than surface.project_point().
    ///
    /// If no Curve2d is available, falls back to surface projection.
    /// For NURBS surfaces, uses chain Newton-Raphson (bootstrap from first point,
    /// then use previous UV as initial guess for next point). This is both faster
    /// and more accurate than calling surface.project_point() for each point
    /// independently (which does a 32×32 grid search per call).
    pub(crate) fn compute_uvs(points_3d: &[Point3d], params: &[f64], surface: &Surface, curve_2d: Option<&Curve2d>) -> Vec<Point2d> {
        // ── PCURVE path with validation ──────────────────────────────────
        //
        // STEP pcurves are expressed in the parameter space of their basis
        // surface and share the parent curve's parameterization: the 2D
        // point at parameter t corresponds to the 3D curve point at t.
        //
        // The legacy code evaluated `pcurve(t_min + t·(t_max − t_min))`,
        // which assumes `params` are normalized [0,1] — but `params` are
        // the 3D EDGE_CURVE's own parameter values (e.g., B-spline knots
        // [0,30]). On as1-oc-214 this produced UVs in a foreign/normalized
        // parameter space for 2 of the 4 boundary edges of each
        // half-cylinder face (u pinned correctly at u_max, v squeezed into
        // [0,1] instead of the surface's [0,30]), scrambling the boundary
        // polygon and degrading the whole NURBS triangulation.
        //
        // We now evaluate BOTH candidate mappings and keep the one that
        // REPRODUCES the 3D points on the surface; if neither validates
        // (foreign parameter space, wrong basis surface, degenerate
        // pcurve), fall back to analytic projection below.
        if let Some(c2d) = curve_2d {
            if !params.is_empty() && params.len() == points_3d.len() {
                let (t_min, t_max) = c2d.param_range();

                // Candidate A: identity — pcurve shares the 3D curve's
                // parameterization (the STEP-correct interpretation).
                let cand_identity: Vec<Point2d> =
                    params.iter().map(|&t| c2d.point_at(t)).collect();
                // Candidate B: legacy normalized remap of [0,1] into the
                // pcurve's range (kept for files that store pcurves this
                // way).
                let cand_remapped: Vec<Point2d> = params
                    .iter()
                    .map(|&t| {
                        let curve_t = t_min + t * (t_max - t_min);
                        c2d.point_at(curve_t)
                    })
                    .collect();

                // Validation tolerance: the boundary points lie on the
                // surface to ~edge/surface precision; a foreign-parameter
                // pcurve misses by units. Scale by the polyline length.
                let mut scale: f64 = 0.0;
                for w in points_3d.windows(2) {
                    scale += w[0].distance_to(&w[1]);
                }
                let tol = (scale * 1e-6).max(1e-9);

                let sample_step = (cand_identity.len() / 8).max(1);
                let validates = |cand: &[Point2d]| {
                    cand.iter()
                        .enumerate()
                        .step_by(sample_step)
                        .all(|(i, uv)| {
                            surface
                                .point_at(uv.u, uv.v)
                                .distance_to(&points_3d[i])
                                <= tol
                        })
                };

                if validates(&cand_identity) {
                    return cand_identity;
                }
                if validates(&cand_remapped) {
                    return cand_remapped;
                }
                log::debug!(
                    "compute_uvs: PCURVE UVs inconsistent with surface (foreign parameter space?) — {} pts, falling back to projection",
                    points_3d.len()
                );
                // Fall through to the projection path below.
            }
        }

        if let Surface::Nurbs(ref nurbs) = surface {
            // NURBS UV projection strategy.
            //
            // DESIGN: Use the analytic project_point() for every point INDEPENDENTLY.
            // This is deterministic — the same 3D point always maps to the same UV
            // regardless of traversal order, which is CRITICAL for edge cache
            // consistency (shared edges between adjacent faces must produce
            // bit-identical UVs so the seam-split logic in parametric_domain.rs
            // can detect and handle periodic wraparound correctly).
            //
            // The old brute-force fallback (grid_size × grid_size evaluations per
            // point) was the #1 cause of test files hanging / "not opening":
            // 36×36 = 1296 surface evaluations per bad point, repeated for every
            // boundary point of every NURBS face, multiplied by the number of
            // faces — easily 100K+ evaluations for a moderately complex model.
            //
            // We removed the brute-force fallback because:
            // 1. Performance: brute-force is O(grid_size^2) per point — too slow.
            // 2. Quality: brute-force didn't actually fix the UV scrambling issue;
            //    the seam-split logic in parametric_domain.rs handles that now.
            // 3. Watertightness: 3D boundary points come from the edge cache
            //    (deterministic_round), so they are bit-identical regardless of
            //    UV accuracy. UV only affects triangulation QUALITY, not watertightness.
            let (u_min, u_max) = nurbs.u_range();
            let (v_min, v_max) = nurbs.v_range();

            let mut uvs = Vec::with_capacity(points_3d.len());
            let mut out_of_range_count = 0usize;

            for point in points_3d.iter() {
                let (u, v) = surface.project_point(point);

                // Clamp UVs to the valid NURBS parameter range. project_point()
                // can return values slightly outside the range due to floating-point
                // errors, especially at seam points on periodic surfaces.
                let u_clamped = u.clamp(u_min, u_max);
                let v_clamped = v.clamp(v_min, v_max);
                if u_clamped != u || v_clamped != v {
                    out_of_range_count += 1;
                }

                uvs.push(Point2d::new(
                    deterministic_round(u_clamped),
                    deterministic_round(v_clamped),
                ));
            }

            if out_of_range_count > 0 {
                log::debug!(
                    "NURBS UV: {}/{} points clamped to range u=[{:.4},{:.4}] v=[{:.4},{:.4}]",
                    out_of_range_count, points_3d.len(),
                    u_min, u_max, v_min, v_max,
                );
            }

            // 5.1.1 — Snap UV coordinates near the seam boundary for periodic NURBS.
            if nurbs.u_closed || nurbs.v_closed {
                Self::snap_seam_uvs(&mut uvs, surface);
            }

            uvs
        } else {
            // Non-NURBS surfaces: project_point() is fast, use it directly
            let mut uvs: Vec<Point2d> = points_3d
                .iter()
                .map(|p| {
                    let (u, v) = surface.project_point(p);
                    Point2d::new(u, v)
                })
                .collect();

            // 5.1.1 — Snap UV coordinates near the seam boundary to the exact value.
            // This ensures consistent UV coordinates on both sides of the seam,
            // which is critical for seam-split detection and vertex deduplication.
            Self::snap_seam_uvs(&mut uvs, surface);

            uvs
        }
    }

    /// Snap UV coordinates that are very close to the seam boundary of a periodic
    /// surface to the exact boundary value. This ensures consistent UV coordinates
    /// on both sides of the seam, which is critical for the seam-split logic and
    /// for vertex deduplication at the seam.
    ///
    /// Without snapping, two edges at u≈0 and u≈2π on a periodic surface can have
    /// UV values like u=0.0001 and u=6.2822 instead of exactly u=0 and u=2π.
    /// The seam-split logic then fails to detect the seam crossing, and vertices
    /// at the seam don't get deduplicated, leaving boundary edges.
    fn snap_seam_uvs(uvs: &mut [Point2d], surface: &Surface) {
        use std::f64::consts::PI;
        let is_u_periodic = surface.is_u_periodic();
        let is_v_periodic = surface.is_v_periodic();
        if !is_u_periodic && !is_v_periodic {
            return;
        }

        let (u_min, u_max) = match surface {
            Surface::Nurbs(n) => n.u_range(),
            Surface::Cylinder(_) | Surface::Cone(_) | Surface::Revolution(_) => (0.0, 2.0 * PI),
            Surface::Sphere(_) => (0.0, 2.0 * PI),
            Surface::Torus(_) => (0.0, 2.0 * PI),
            Surface::Plane(_) | Surface::Extrusion(_) | Surface::Offset(_) | Surface::Ruled(_) => (0.0, 1.0),
        };
        let (v_min, v_max) = match surface {
            Surface::Nurbs(n) => n.v_range(),
            Surface::Sphere(_) => (0.0, PI),
            Surface::Torus(_) => (0.0, 2.0 * PI),
            _ => (0.0, 1.0),
        };
        let u_range = u_max - u_min;
        let v_range = v_max - v_min;

        // Snap threshold: if a UV value is within 1% of the boundary, snap it.
        let u_snap_thresh = u_range * 0.01;
        let v_snap_thresh = v_range * 0.01;

        for uv in uvs.iter_mut() {
            if is_u_periodic && u_range > 0.0 {
                if (uv.u - u_min).abs() < u_snap_thresh {
                    uv.u = u_min;
                } else if (uv.u - u_max).abs() < u_snap_thresh {
                    uv.u = u_max;
                }
            }
            if is_v_periodic && v_range > 0.0 {
                if (uv.v - v_min).abs() < v_snap_thresh {
                    uv.v = v_min;
                } else if (uv.v - v_max).abs() < v_snap_thresh {
                    uv.v = v_max;
                }
            }
        }
    }

    /// Get the UV coordinates for a specific face-edge pair.
    ///
    /// Returns `None` if the edge is not in the cache, or if UV coordinates
    /// haven't been computed for the given face yet.
    pub fn get_uv_for_face(&self, edge_id: TopoId, face_id: TopoId) -> Option<&Vec<Point2d>> {
        self.get(edge_id).and_then(|e| e.uv_per_face.get(&face_id))
    }


    /// Pre-populate the cache with all edge discretizations for a solid.
    ///
    /// Uses topology-first approach:
    /// 1. Discretize all edges ONCE (3D points with deterministic rounding)
    /// 2. UV coordinates are computed lazily per face (not eagerly)
    ///
    /// This replaces the old two-pass `pre_populate_for_solid_full` which
    /// computed all UVs eagerly. Lazy UV computation saves ~30% of time for
    /// models with many faces per edge.
    pub fn pre_populate_for_solid(&mut self, solid: &Solid, default_n_samples: usize) {
        // Phase 0a (C5): Pre-compute per-GROUP n for circles using face-based
        // union-find alignment. This MUST happen before any discretization so
        // that the Circle branch in adaptive_discretize can look up the
        // pre-computed n and ensure tube-ring circles (co-facial, same axis)
        // get the same sample count — critical for watertightness of
        // cone/cylinder tube faces with multi-radius rings.
        self.pre_compute_circle_n_face_groups(solid);

        // Phase 0b: Pre-compute shared NURBS refinement grids (MS-2).
        // For each unique NURBS surface in the solid, generate a chord-error-
        // compliant interior UV grid. All faces sharing the same NURBS surface
        // will use this grid → identical interior Steiner points → watertight.
        for face in solid.faces() {
            if let Some(Surface::Nurbs(nurbs)) = &face.surface {
                self.pre_compute_nurbs_refinement_grid(nurbs, 3);
            }
        }

        // Single pass: discretize all edges (3D points only)
        // C5 Stage 5: store-resolved edge list — the pre-population loop no
        // longer reads the per-face mirrors, so it works on mirror-free
        // solids (the Stage 5 end-state) and resolves shared edges to their
        // canonical cache entries.
        for face in solid.faces() {
            for edge in solid.face_edges(face) {
                if edge.degenerate { continue; }
                let key = EdgeCacheKey::from_edge(edge);
                self.topo_id_to_key.insert(edge.id, key);
                if !self.entries.contains_key(&key) {
                    // C5 fix: canonicalize direction (see discretize_edge).
                    let forward_edge = if edge.param_range.0 > edge.param_range.1 {
                        edge.reversed()
                    } else {
                        edge.clone()
                    };
                    let (mut points_3d, params) = self.adaptive_discretize(&forward_edge, default_n_samples);
                    // Apply deterministic rounding
                    for p in &mut points_3d {
                        *p = deterministic_round_point(*p);
                    }
                    self.entries.insert(key, EdgeDiscretization {
                        points_3d,
                        uv_per_face: HashMap::new(),
                        params,
                    });
                }
            }
        }

        // C5 Stage 2: register EdgeStore alias mappings so instance TopoIds
        // resolve to their canonical edge's cache entry.
        self.register_edge_store_aliases(&solid.edge_store);
    }

    /// C5 Stage 2: register the solid's [`EdgeStore`] alias mappings.
    ///
    /// For every (instance, canonical) pair, `topo_id_to_key[instance]` is
    /// set to the canonical edge's cache key, so `get(instance_id)` resolves
    /// to the same entry as `get(canonical_id)` — the cache follows the
    /// topology-level edge identity established by `Solid::index_edges`.
    ///
    /// Idempotent and safe on stale stores: aliases whose canonical edge is
    /// missing are skipped, and callers already fall back to
    /// `sample_edge_points` for unregistered ids.
    pub fn register_edge_store_aliases(&mut self, store: &EdgeStore) {
        for (instance, canonical) in store.iter_aliases() {
            if let Some(edge) = store.get_canonical(canonical) {
                if !edge.degenerate {
                    let key = EdgeCacheKey::from_edge(edge);
                    self.topo_id_to_key.insert(instance, key);
                }
            }
        }
    }

    /// Pre-populate the cache with all edge discretizations AND UV coordinates
    /// for every face-edge pair in the solid.
    ///
    /// After calling this method, the cache is fully read-only and can be
    /// shared as `&EdgeDiscretizationCache` across threads (for parallel
    /// triangulation). No further calls to `discretize_edge` are needed.
    ///
    /// Use `pre_populate_for_solid` instead for sequential triangulation
    /// where UV can be computed lazily.
    pub fn pre_populate_for_solid_full(&mut self, solid: &Solid, default_n_samples: usize) {
        // Phase 0a (C5): Pre-compute per-GROUP n for circles (face-based
        // union-find alignment — see pre_compute_circle_n_face_groups).
        self.pre_compute_circle_n_face_groups(solid);

        // Phase 0b: Pre-compute shared NURBS refinement grids (MS-2).
        for face in solid.faces() {
            if let Some(Surface::Nurbs(nurbs)) = &face.surface {
                self.pre_compute_nurbs_refinement_grid(nurbs, 3);
            }
        }

        // First pass: discretize all edges (3D points only)
        for face in solid.faces() {
            if let Some(ref _surface) = face.surface {
                for edge in solid.face_edges(face) {
                    if edge.degenerate { continue; }
                    let key = EdgeCacheKey::from_edge(edge);
                    self.topo_id_to_key.insert(edge.id, key);
                    if !self.entries.contains_key(&key) {
                        // C5 fix: canonicalize direction (see discretize_edge).
                        let forward_edge = if edge.param_range.0 > edge.param_range.1 {
                            edge.reversed()
                        } else {
                            edge.clone()
                        };
                        let (mut points_3d, params) = self.adaptive_discretize(&forward_edge, default_n_samples);
                        // Apply deterministic rounding
                        for p in &mut points_3d {
                            *p = deterministic_round_point(*p);
                        }
                        self.entries.insert(key, EdgeDiscretization {
                            points_3d,
                            uv_per_face: HashMap::new(),
                            params,
                        });
                    }
                }
            }
        }
        // C5 Stage 2: register EdgeStore alias mappings so instance TopoIds
        // resolve to their canonical edge's cache entry.
        self.register_edge_store_aliases(&solid.edge_store);

        // Second pass: compute UVs for each face-edge pair (needed for parallel)
        // C5 Stage 7.6: edge lookups are store-first — the face's edges are
        // resolved through `Solid::resolve_face_edges` (wire-coedge-keyed
        // instances), so compacted (mirror-free) solids resolve identically
        // to mirror-bearing ones.
        for face in solid.faces() {
            if let Some(ref surface) = face.surface {
                let resolved: HashMap<TopoId, Edge> = solid
                    .resolve_face_edges(face)
                    .into_iter()
                    .map(|e| (e.id, e))
                    .collect();
                // Outer wire
                if let Some(ref wire) = face.outer_wire {
                    for coedge in &wire.coedges {
                        let edge = resolved.get(&coedge.edge);
                        if let Some(edge) = edge {
                            if edge.degenerate { continue; }
                            let key = EdgeCacheKey::from_edge(edge);
                            if let Some(entry) = self.entries.get_mut(&key) {
                                if !entry.uv_per_face.contains_key(&face.id) {
                                    let uvs = Self::compute_uvs(
                                        &entry.points_3d, &entry.params,
                                        surface, coedge.curve_2d.as_ref(),
                                    );
                                    entry.uv_per_face.insert(face.id, uvs);
                                }
                            }
                        }
                    }
                }
                // Inner wires
                for wire in &face.inner_wires {
                    for coedge in &wire.coedges {
                        let edge = resolved.get(&coedge.edge);
                        if let Some(edge) = edge {
                            if edge.degenerate { continue; }
                            let key = EdgeCacheKey::from_edge(edge);
                            if let Some(entry) = self.entries.get_mut(&key) {
                                if !entry.uv_per_face.contains_key(&face.id) {
                                    let uvs = Self::compute_uvs(
                                        &entry.points_3d, &entry.params,
                                        surface, coedge.curve_2d.as_ref(),
                                    );
                                    entry.uv_per_face.insert(face.id, uvs);
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    /// Clear the cache.
    pub fn clear(&mut self) {
        self.entries.clear();
        self.topo_id_to_key.clear();
    }

    /// Validate that all circles on the same axis have consistent sampling
    /// (same number of discretization points).
    ///
    /// This is critical for watertightness of tube faces (cylinder, cone):
    /// two circles on the same axis with different radii MUST have the same
    /// number of points in the same angular positions. Otherwise the
    /// `bottom[i] → top[i]` connection in tube grid triangulation breaks.
    ///
    /// Returns a list of inconsistencies found. Empty vec = all consistent.
    pub fn validate_circle_consistency(&self) -> Vec<CircleInconsistency> {
        use std::collections::HashMap;

        // Group cached circles by axis (origin + direction)
        // Use quantized coordinates as key since Point3d/Direction3d don't impl Hash
        let quant = 1e-4; // Quantization tolerance for axis grouping
        let mut axis_groups: HashMap<(i64, i64, i64, i64, i64, i64), Vec<(EdgeCacheKey, usize, Point3d, Direction3d)>> = HashMap::new();

        for (key, entry) in &self.entries {
            let n = entry.points_3d.len();
            if n < 8 {
                continue;
            }

            if entry.points_3d.len() < 2 {
                continue;
            }
            let first = entry.points_3d.first().unwrap();
            let last = entry.points_3d.last().unwrap();
            let axis_origin = *first;
            let dx = last.x - first.x;
            let dy = last.y - first.y;
            let dz = last.z - first.z;
            let len = (dx * dx + dy * dy + dz * dz).sqrt();
            if len < 1e-10 {
                continue;
            }
            let axis_dir = Direction3d::new(dx / len, dy / len, dz / len)
                .unwrap_or(Direction3d::Z);

            let key_q = (
                (axis_origin.x / quant).round() as i64,
                (axis_origin.y / quant).round() as i64,
                (axis_origin.z / quant).round() as i64,
                (axis_dir.x / quant).round() as i64,
                (axis_dir.y / quant).round() as i64,
                (axis_dir.z / quant).round() as i64,
            );
            axis_groups.entry(key_q).or_default().push((key.clone(), n, axis_origin, axis_dir));
        }

        let mut inconsistencies = Vec::new();
        for (_key_q, group) in &axis_groups {
            if group.len() < 2 {
                continue;
            }
            let n_values: Vec<usize> = group.iter().map(|(_, n, _, _)| *n).collect();
            let first_n = n_values[0];
            if !n_values.iter().all(|&n| n == first_n) {
                inconsistencies.push(CircleInconsistency {
                    axis_origin: group[0].2,
                    axis_dir: group[0].3,
                    edge_keys: group.iter().map(|(k, _, _, _)| k.clone()).collect(),
                    point_counts: n_values,
                });
            }
        }

        inconsistencies
    }
}

/// Report of a circle sampling inconsistency.
#[derive(Clone, Debug)]
pub struct CircleInconsistency {
    /// Approximate axis origin.
    pub axis_origin: Point3d,
    /// Approximate axis direction.
    pub axis_dir: Direction3d,
    /// Edge cache keys of circles on this axis.
    pub edge_keys: Vec<EdgeCacheKey>,
    /// Point counts for each circle (should all be equal).
    pub point_counts: Vec<usize>,
}

/// s117: THIN RULED RIBBON — chain-projection criterion.
///
/// A ruled NURBS (degree 1 in one direction) whose ruled-direction
/// range is SMALL (< 10) while the OTHER direction's range is LARGE
/// (>= 10) is a COILED RIBBON (Vulcan #10220 f25/f27/f28: Nurbs
/// deg=3/1 cps=220x2, u 551/3570 x v 1 — the ribbon self-overlaps in
/// 3D). Independent per-point projection lands on distant coils
/// (err 6.18e-2), and the brute-force fallback fails too: the 35x35
/// grid steps 15.7 in u — COARSER than the ~10-unit coil pitch, so it
/// cannot resolve the correct coil (bf err 7.14e-2). The UV polygon
/// becomes a u-jumping zigzag, self-intersects, and the face falls to
/// the 3D ear-clip best-fit-plane fallback — the s111 P3 fold debt
/// (18 REAL pairs) plus 19-29% merge loss. Chain Newton from the
/// previous point's UV (initial_uv already threads across edges in
/// compute_edge_uvs_with_points) tracks the correct coil: the first
/// point of each edge starts at the SAME 3D vertex as the previous
/// edge's last point, so its projection is a continuation, not a
/// fresh multi-valued solve.
///
/// Kill-switch semantics (s122-п.2): DEFAULT ON — kill-switch
/// DRAPPER_RIBBON_CHAIN=0. History: s117 shipped this OPT-IN (the UV
/// layer improved dramatically — f28 rims land exactly on v=0/v=1,
/// projection err 6.18e-2 → 1.04e-2, u-jumps 200-500 → 13-26 — but the
/// OVERALL Vulcan census regressed 50 → 54 REAL: with correct UV the
/// ribbons no longer fall to the 3D ear-clip — instead they hit TWO
/// downstream layers that were not ready for them: (a)
/// is_degenerate_uv's numerical step false-positives "100% boundary
/// degenerate" on coiled ribbons; (b) the NURBS_FILLET_BAND rescue
/// accepted the sub-patch ribbon with 84% merge loss. s118 fixed (a)+(b).
/// s119 added the monotone-band zipper (never-worsen gated). s121
/// re-evaluated default-ON and REJECTED it with numbers (+4 REAL on
/// #10220: 17 default vs 21 chain — the criterion was drift-blind).
/// s122-п.1 closed that blocker: the contiguous-direction chaining
/// (DRAPPER_RIBBON_CHAIN_DIR, default on) + the per-face reprojection
/// DRIFT GATE with independent-projection fallback
/// (DRAPPER_RIBBON_DRIFT_GUARD, default on) make the chain path
/// never-worse by construction — a face whose chain pass drifts is
/// recomputed with the exact chain-off behaviour. Measured (s122,
/// forensics/s122/): default-flip censuses Spit 13 → 11 REAL / Vulcan
/// 48 → 48 (identical); all_files 26/27 identical, Spit bnd 10.0% →
/// 8.4% (−2448 boundary edges — full boundary emission instead of the
/// ear-clip loss); kill-switch DRAPPER_RIBBON_CHAIN=0 restores the
/// pre-s122 default bit-exactly.
///
/// s118: (a) is fixed in is_degenerate_at (span-scaled numerical step)
/// and (b) in the NURBS_FILLET_BAND accept gate (merge-sliver share).
/// ONE ribbon sub-class stays excluded here forever: ribbons whose
/// RULING WIDTH is below the published merge tolerance
/// (parametric_domain::vertex_resolution_tol — the exact
/// vertex_merge_tolerance().max(sewing_tol) the converter welds with).
/// A sub-weld ribbon is merge-doomed by geometry: EVERY width-spanning
/// triangle has two vertices closer than the weld tolerance and dies in
/// the merge (s117 f28: width 8.9e-3 < merge_tol 2e-2 → 1866/2233 =
/// 84% loss; the surviving structure is whatever runs along the coil
/// loop). For those the legacy path (garbage UV → self-intersect → 3D
/// ear-clip along the loop) is the least-bad emission, so the chain
/// projection must NOT "fix" their UV. Measured widths (s118
/// ribbon_degen_probe, forensics/s118/): f25/f27 (u_span 551) width
/// 6.11e-2 > 2e-2 → chain-eligible; f28 (u_span 3570) width 8.9e-3 →
/// excluded.
pub fn nurbs_ribbon_chain_projection(
    nurbs: &draper_geometry::NurbsSurface,
) -> bool {
    // s122-п.2: DEFAULT ON (kill-switch DRAPPER_RIBBON_CHAIN=0) — the
    // never-worse blocker is closed by the s122 drift gate + fallback.
    if std::env::var("DRAPPER_RIBBON_CHAIN").as_deref() == Ok("0") {
        return false;
    }
    let (u0, u1) = nurbs.u_range();
    let (v0, v1) = nurbs.v_range();
    let u_range = u1 - u0;
    let v_range = v1 - v0;
    // Which direction is the (degree-1) ruling? The ribbon is LONG in the
    // other direction (range >= 10).
    let ruled_along_u =
        nurbs.u_degree == 1 && u_range < 10.0 && v_range >= 10.0;
    let ruled_along_v =
        !ruled_along_u && nurbs.v_degree == 1 && v_range < 10.0 && u_range >= 10.0;
    if !ruled_along_u && !ruled_along_v {
        return false;
    }
    // Minimum ruling width over 9 samples of the long direction.
    let n_probe = 9;
    let mut min_width = f64::INFINITY;
    for i in 0..n_probe {
        let t = (i as f64) / ((n_probe - 1) as f64);
        let (a, b) = if ruled_along_u {
            let v = v0 + (v1 - v0) * t;
            (nurbs.point_at(u0, v), nurbs.point_at(u1, v))
        } else {
            let u = u0 + (u1 - u0) * t;
            (nurbs.point_at(u, v0), nurbs.point_at(u, v1))
        };
        let d = ((a.x - b.x) * (a.x - b.x)
            + (a.y - b.y) * (a.y - b.y)
            + (a.z - b.z) * (a.z - b.z))
            .sqrt();
        if d < min_width {
            min_width = d;
        }
    }
    // Sub-weld ribbons stay on the legacy path (see doc comment).
    let merge_tol = crate::parametric_domain::vertex_resolution_tol();
    min_width > merge_tol
}

/// s122: should the chain projection walk this edge's raw point array in
/// REVERSE order?
///
/// MEASURED ROOT CAUSE (s122, forensics EDGEPTS on Vulcan #10220): every
/// drifted ribbon edge has its raw discretization REVERSED relative to the
/// face-loop traversal (raw[0] sits at the traversal END). The legacy
/// chaining seeded the first raw point from the previous edge's last UV —
/// for a reversed edge that seed is a full coil-bundle diameter (~0.73)
/// away from its target, and the 2D Newton lands on a NEIGHBOURING COIL
/// BRANCH: f25 edges 9/21 slide to v=0.0746 (rail 0.1726), f27 edges
/// 8/11/17/20/23/26 to v=0.9253 (rail 0.8276), the f25 notch walls 28/29
/// scatter across u by whole turns (err 5-6e-2) — while every
/// 3D-contiguous edge measures err ~1e-7 (the curves lie exactly ON the
/// surface). Chaining from the CONTIGUOUS end keeps every Newton step
/// local, which is the only regime where the projection is single-valued
/// on a self-adjacent coiled bundle.
///
/// The test is purely 3D-metric: `prev_point` is the traversal-end point
/// of the previous edge (whose UV is the chain seed). Returns true when
/// the raw LAST point is strictly closer to it than the raw FIRST —
/// i.e. the array must be walked back-to-front so the chain starts at
/// the contiguous end. GAP arrays (neither end close — e.g. after a
/// loop-wrap) return false and keep the legacy forward chaining.
///
/// Only called for `nurbs_ribbon_chain_projection` faces (s122-п.2:
/// DEFAULT ON; DRAPPER_RIBBON_CHAIN=0 disables the whole layer →
/// pre-s122 default bit-exactly). Kill-switch: DRAPPER_RIBBON_CHAIN_DIR=0.
pub fn ribbon_chain_reversal(prev_point: &Point3d, pts: &[Point3d]) -> bool {
    if pts.len() < 2 {
        return false;
    }
    let (first, last) = (pts.first().unwrap(), pts.last().unwrap());
    let d_fwd = first.distance_to(prev_point);
    let d_bwd = last.distance_to(prev_point);
    d_bwd < d_fwd
}

/// s122: per-face chain-projection FAILURE THRESHOLD (the s119-п.1 plan,
/// reaffirmed by s121/s122 reconnaissance: "the criterion is drift-blind
/// today — gate by reprojection error per face, fall back to the legacy
/// path for that face").
///
/// Given the sorted per-point reprojection errors |P − S(uv)| of ONE
/// face's whole outer boundary loop, decide whether the chain pass
/// drifted: p90 must be within 3× of the median (the same statistic the
/// s119 zipper uses as its drift detector — measured: clean ribbon loops
/// sit at ~1e-7 median with p90 within 2×, while a single drifted edge
/// lifts 21% of f27's points to 6× and the f25 notch walls to 5000×).
///
/// When this fires, the converter recomputes the face's UVs with the
/// independent per-point projection (the exact chain-off/default
/// behaviour), so the face falls through to the legacy emission path
/// instead of feeding drifted UVs downstream — never-worse by
/// construction. Kill-switch: DRAPPER_RIBBON_DRIFT_GUARD=0.
pub fn ribbon_drift_gate(sorted_errs: &[f64]) -> bool {
    let n = sorted_errs.len();
    if n == 0 {
        return false;
    }
    let med = sorted_errs[n / 2];
    let p90 = sorted_errs[((n as f64 * 0.9) as usize).min(n - 1)];
    p90 > 3.0 * med.max(1e-6)
}

/// Compute adaptive grid size for brute-force NURBS point projection.
///
/// Larger UV ranges need finer grids to ensure the closest UV is found.
/// However, very large grids (70-100) are extremely slow and rarely improve
/// results — they were the main cause of performance regression. The seam-split
/// strategy in parametric_domain.rs now handles closed NURBS surfaces correctly,
/// so brute-force projection is only needed as a last resort for truly bad
/// parameterizations.
pub fn adaptive_grid_size(u_range: f64, v_range: f64) -> usize {
    let max_range = u_range.max(v_range);
    if max_range < 10.0 {
        15       // Small range — coarse grid is fine
    } else if max_range < 50.0 {
        25       // Medium range
    } else {
        35       // Large range — cap at 35 to avoid extreme slowdown
    }
}

/// Brute-force NURBS point projection using multi-resolution grid search.
///
/// When `surface.project_point()` and chain Newton-Raphson both fail to
/// find a good UV (reconstructed 3D point too far from target), this
/// function performs a more exhaustive grid search followed by Newton
/// refinement from the best grid point.
///
/// This is deterministic: the same 3D point always produces the same UV
/// regardless of traversal order, which is critical for edge cache
/// consistency (shared edges between faces must have bit-identical UVs).
///
/// # Performance
/// Grid size 100 → 10,201 evaluations per point. Only used as fallback
/// when project_point() fails, and only for boundary points (typically
/// < 100 per edge). Applied once and cached by the edge cache.
///
/// # LT-1 Optimization: Cached projection grid
///
/// The grid of 3D surface points (Phase 1) is cached per-NURBS-surface
/// (keyed by `nurbs_surface_hash` + `grid_size`). This avoids recomputing
/// the (grid_size+1)² `surface.point_at()` evaluations on every call.
///
/// The cached grid produces BIT-IDENTICAL results to the uncached version
/// (same grid points, same nearest-point scan). This is critical for
/// watertightness: changing the initial guess would change Newton-Raphson
/// convergence, producing different UV coordinates → different 3D points
/// → boundary edges.
///
/// The cache is passed via thread-local `set_nurbs_projection_cache` /
/// `clear_nurbs_projection_cache` (same pattern as MS-2 shared grid).
/// When no cache is set, the function falls back to recomputing the grid
/// each call (original behavior).
pub fn brute_force_project_point(
    nurbs: &draper_geometry::NurbsSurface,
    point: &Point3d,
    grid_size: usize,
) -> (f64, f64) {
    let (u_min, u_max) = nurbs.u_range();
    let (v_min, v_max) = nurbs.v_range();
    let surface = Surface::Nurbs(nurbs.clone());

    let mut best_u = (u_min + u_max) * 0.5;
    let mut best_v = (v_min + v_max) * 0.5;
    let mut best_dist = f64::MAX;

    let u_step = (u_max - u_min) / grid_size as f64;
    let v_step = (v_max - v_min) / grid_size as f64;

    // Phase 1: Uniform grid search
    //
    // LT-1: Check if a pre-computed grid is available in the thread-local
    // cache. If so, scan it instead of recomputing surface.point_at() for
    // each grid point. The cached grid contains the SAME 3D points that
    // would be computed here, so the result is bit-identical.
    //
    // Multi-start (E.3): Collect top-N candidates from the grid for
    // multi-start Newton-Raphson. This handles high-curvature NURBS
    // surfaces where the nearest grid point may be in a different basin
    // of attraction than the true closest point.
    let hash = nurbs_surface_hash(nurbs);
    let cached_grid: Option<Vec<(f64, f64, Point3d)>> = NURBS_PROJECTION_CACHE.with(|c| {
        c.borrow().as_ref().and_then(|cache| cache.get(hash, grid_size).cloned())
    });

    const N_CANDIDATES: usize = 5;
    let mut candidates: Vec<(f64, f64, f64)> = Vec::with_capacity(N_CANDIDATES + 1);
    // Helper: insert (u, v, dist_sq) into candidates keeping top-N smallest
    let try_add_candidate = |candidates: &mut Vec<(f64, f64, f64)>, u: f64, v: f64, dist: f64| {
        if candidates.len() < N_CANDIDATES {
            candidates.push((u, v, dist));
            candidates.sort_by(|a, b| a.2.partial_cmp(&b.2).unwrap_or(std::cmp::Ordering::Equal));
        } else if dist < candidates[N_CANDIDATES - 1].2 {
            candidates[N_CANDIDATES - 1] = (u, v, dist);
            candidates.sort_by(|a, b| a.2.partial_cmp(&b.2).unwrap_or(std::cmp::Ordering::Equal));
        }
    };

    if let Some(grid_points) = cached_grid {
        // Use cached grid — scan for nearest point
        for (u, v, p) in &grid_points {
            let dist = (p.x - point.x).powi(2)
                + (p.y - point.y).powi(2)
                + (p.z - point.z).powi(2);
            if dist < best_dist {
                best_dist = dist;
                best_u = *u;
                best_v = *v;
            }
            try_add_candidate(&mut candidates, *u, *v, dist);
        }
    } else {
        // No cache — compute grid inline (original behavior)
        for i in 0..=grid_size {
            let u = u_min + u_step * i as f64;
            for j in 0..=grid_size {
                let v = v_min + v_step * j as f64;
                let p = surface.point_at(u, v);
                let dist = (p.x - point.x).powi(2)
                    + (p.y - point.y).powi(2)
                    + (p.z - point.z).powi(2);
                if dist < best_dist {
                    best_dist = dist;
                    best_u = u;
                    best_v = v;
                }
                try_add_candidate(&mut candidates, u, v, dist);
            }
        }
    }

    // Phase 2: Local refinement — 7×7 grid around the best point
    let refine = 7;
    let refine_u_start = (best_u - u_step).max(u_min);
    let refine_v_start = (best_v - v_step).max(v_min);
    let refine_u_end = (best_u + u_step).min(u_max);
    let refine_v_end = (best_v + v_step).min(v_max);
    let refine_u_range = refine_u_end - refine_u_start;
    let refine_v_range = refine_v_end - refine_v_start;

    // Also collect candidates from Phase 2 refinement grid
    try_add_candidate(&mut candidates, best_u, best_v, best_dist);

    for i in 0..=refine {
        let u = refine_u_start + refine_u_range * i as f64 / refine as f64;
        for j in 0..=refine {
            let v = refine_v_start + refine_v_range * j as f64 / refine as f64;
            let p = surface.point_at(u, v);
            let dist = (p.x - point.x).powi(2)
                + (p.y - point.y).powi(2)
                + (p.z - point.z).powi(2);
            if dist < best_dist {
                best_dist = dist;
                best_u = u;
                best_v = v;
            }
            try_add_candidate(&mut candidates, u, v, dist);
        }
    }

    // Phase 3: Multi-start Newton-Raphson refinement.
    //
    // Run Newton-Raphson from each of the top-N candidates and pick the
    // best result. This is critical for high-curvature NURBS surfaces
    // where the nearest grid point may be in a different basin of
    // attraction than the true closest point.
    //
    // The original single-start approach would get stuck in a local
    // minimum, producing large projection errors (1-2 mm). Multi-start
    // explores multiple basins and finds the global minimum.
    let mut best_result = (best_u, best_v, best_dist);

    for &(cu, cv, _cdist) in &candidates {
        let (u_refined, v_refined) = crate::parametric_domain::reproject_nurbs_point(
            nurbs, point, cu, cv,
        );
        let refined_p = surface.point_at(u_refined, v_refined);
        let refined_dist = (refined_p.x - point.x).powi(2)
            + (refined_p.y - point.y).powi(2)
            + (refined_p.z - point.z).powi(2);
        if refined_dist < best_result.2 {
            best_result = (u_refined, v_refined, refined_dist);
        }
    }

    (best_result.0, best_result.1)
}

// ── LT-1: NURBS projection grid cache ──────────────────────────────────
//
// Thread-local cache of pre-computed NURBS projection grids. Keyed by
// (nurbs_surface_hash, grid_size). Stores the full (grid_size+1)² grid
// of (u, v, 3D point) tuples.
//
// When set via `set_nurbs_projection_cache`, `brute_force_project_point`
// uses the cached grid instead of recomputing it — saving ~10,000
// surface.point_at() evaluations per call.
//
// The cached grid produces BIT-IDENTICAL results to the uncached version
// (same grid points, same nearest-point scan) → no watertightness impact.

/// A single entry in the projection grid cache: (u, v, 3D point) tuples
/// for a specific (nurbs_hash, grid_size) combination.
type ProjectionGridEntry = Vec<(f64, f64, Point3d)>;

/// Cache of projection grids, keyed by (nurbs_hash, grid_size).
#[derive(Default)]
struct NurbsProjectionCache {
    entries: HashMap<(u64, usize), ProjectionGridEntry>,
}

impl NurbsProjectionCache {
    fn get(&self, hash: u64, grid_size: usize) -> Option<&ProjectionGridEntry> {
        self.entries.get(&(hash, grid_size))
    }

    fn get_or_compute(
        &mut self,
        hash: u64,
        grid_size: usize,
        nurbs: &draper_geometry::NurbsSurface,
    ) -> &ProjectionGridEntry {
        self.entries.entry((hash, grid_size)).or_insert_with(|| {
            let (u_min, u_max) = nurbs.u_range();
            let (v_min, v_max) = nurbs.v_range();
            let surface = Surface::Nurbs(nurbs.clone());
            let u_step = (u_max - u_min) / grid_size as f64;
            let v_step = (v_max - v_min) / grid_size as f64;

            let mut grid = Vec::with_capacity((grid_size + 1) * (grid_size + 1));
            for i in 0..=grid_size {
                let u = u_min + u_step * i as f64;
                for j in 0..=grid_size {
                    let v = v_min + v_step * j as f64;
                    let p = surface.point_at(u, v);
                    grid.push((u, v, p));
                }
            }
            grid
        })
    }
}

thread_local! {
    static NURBS_PROJECTION_CACHE: std::cell::RefCell<Option<NurbsProjectionCache>> =
        const { std::cell::RefCell::new(None) };
}

/// Pre-compute and cache the projection grid for a NURBS surface.
///
/// Call this before `brute_force_project_point` to populate the cache.
/// The grid is stored in a thread-local and used by subsequent calls to
/// `brute_force_project_point` for the same (surface, grid_size) pair.
///
/// Must be paired with `clear_nurbs_projection_cache` after all
/// projections for this surface are done.
pub fn set_nurbs_projection_cache(
    nurbs: &draper_geometry::NurbsSurface,
    grid_size: usize,
) {
    let hash = nurbs_surface_hash(nurbs);
    NURBS_PROJECTION_CACHE.with(|c| {
        let mut cache = c.borrow_mut();
        if cache.is_none() {
            *cache = Some(NurbsProjectionCache::default());
        }
        if let Some(ref mut cache) = *cache {
            cache.get_or_compute(hash, grid_size, nurbs);
        }
    });
}

/// Clear the NURBS projection grid cache.
///
/// Call this after all `brute_force_project_point` calls for the current
/// NURBS surface are complete. Frees the memory used by the cached grids.
pub fn clear_nurbs_projection_cache() {
    NURBS_PROJECTION_CACHE.with(|c| *c.borrow_mut() = None);
}

impl Default for EdgeDiscretizationCache {
    fn default() -> Self {
        Self::new()
    }
}

/// Compute the distance from a point to a line segment (chord).
fn point_to_chord_distance(point: &Point3d, a: &Point3d, b: &Point3d) -> f64 {
    let abx = b.x - a.x;
    let aby = b.y - a.y;
    let abz = b.z - a.z;
    let apx = point.x - a.x;
    let apy = point.y - a.y;
    let apz = point.z - a.z;

    let ab_len_sq = abx * abx + aby * aby + abz * abz;
    if ab_len_sq < 1e-30 {
        return (apx * apx + apy * apy + apz * apz).sqrt();
    }

    let t = (apx * abx + apy * aby + apz * abz) / ab_len_sq;
    let t = t.clamp(0.0, 1.0);

    let cx = a.x + t * abx - point.x;
    let cy = a.y + t * aby - point.y;
    let cz = a.z + t * abz - point.z;
    (cx * cx + cy * cy + cz * cz).sqrt()
}

/// Compute an adaptive crease angle for normal smoothing based on surface type.
///
/// Instead of using a fixed 30° crease angle for all surfaces, this function
/// returns a surface-type-appropriate angle:
/// - Planes: 0° (sharp edges, no smoothing across face boundaries)
/// - Cylinders/Cones/Spheres/Tori: 180° (smooth everything)
/// - NURBS: based on max curvature (adaptive)
/// - Revolution/Extrusion: 90° (moderate smoothing)
pub fn compute_adaptive_crease_angle(surface: &Surface) -> f64 {
    match surface {
        Surface::Plane(_) => 0.0, // Sharp edges at face boundaries
        Surface::Cylinder(_) | Surface::Cone(_) | Surface::Sphere(_) | Surface::Torus(_) => {
            std::f64::consts::PI // 180°: smooth everything
        }
        Surface::Revolution(_) | Surface::Extrusion(_) => {
            std::f64::consts::FRAC_PI_2 // 90°: moderate smoothing
        }
        Surface::Nurbs(_) => {
            // For NURBS, use a moderate angle — the exact curvature would
            // require evaluating the surface, which is expensive.
            // 60° is a good compromise.
            std::f64::consts::PI / 3.0
        }
        Surface::Offset(_) => std::f64::consts::PI / 3.0,
        Surface::Ruled(_) => std::f64::consts::FRAC_PI_2,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use draper_geometry::{Plane, Line2d};
    use draper_topology::Edge;

    #[test]
    fn test_deterministic_round_consistency() {
        // Two values that differ only in the lowest mantissa bits
        // should round to the same value
        let v1 = 1.0000000000000002_f64; // differs in lowest bit
        let v2 = 1.0000000000000004_f64;
        let r1 = deterministic_round(v1);
        let r2 = deterministic_round(v2);
        assert_eq!(r1, r2, "Deterministic rounding should produce identical results for near-equal values");
    }

    #[test]
    fn test_deterministic_round_point() {
        let p = Point3d::new(1.0000000000000002, 2.0000000000000004, 3.0);
        let rounded = deterministic_round_point(p);
        // Should be deterministic
        let rounded2 = deterministic_round_point(p);
        assert_eq!(rounded.x.to_bits(), rounded2.x.to_bits());
        assert_eq!(rounded.y.to_bits(), rounded2.y.to_bits());
        assert_eq!(rounded.z.to_bits(), rounded2.z.to_bits());
    }

    #[test]
    fn test_line_edge_cached_once() {
        let mut cache = EdgeDiscretizationCache::new();
        let p1 = Point3d::new(0.0, 0.0, 0.0);
        let p2 = Point3d::new(1.0, 0.0, 0.0);
        let edge = Edge::new_line(p1, p2);

        let surface = Surface::Plane(Plane::xy());
        let face_id = TopoId::new();

        {
            let disc = cache.discretize_edge(&edge, face_id, &surface, 32, None);
            // Line edges should have exactly 2 points (endpoints)
            assert_eq!(disc.points_3d.len(), 2);
        }

        // Verify cache count after the borrow is released
        assert_eq!(cache.len(), 1);
    }

    #[test]
    fn test_shared_edge_same_points() {
        let mut cache = EdgeDiscretizationCache::new();
        let p1 = Point3d::new(0.0, 0.0, 0.0);
        let p2 = Point3d::new(1.0, 0.0, 0.0);
        let edge = Edge::new_line(p1, p2);

        let surface1 = Surface::Plane(Plane::xy());
        let surface2 = Surface::Plane(Plane::xy());
        let face1_id = TopoId::new();
        let face2_id = TopoId::new();

        // Discretize for face1 — clone the points to release the borrow
        let points_face1 = cache.discretize_edge(&edge, face1_id, &surface1, 32, None).points_3d.clone();

        // Discretize for face2 — should return same 3D points
        let (points_face2, has_face1_uv, has_face2_uv) = {
            let disc2 = cache.discretize_edge(&edge, face2_id, &surface2, 32, None);
            let pts = disc2.points_3d.clone();
            let h1 = disc2.uv_per_face.contains_key(&face1_id);
            let h2 = disc2.uv_per_face.contains_key(&face2_id);
            (pts, h1, h2)
        };

        assert_eq!(points_face1, points_face2, "Shared edges must produce identical 3D points");
        assert!(has_face1_uv, "UV for face1 should be present");
        assert!(has_face2_uv, "UV for face2 should be present");

        // Verify cache count after borrows are released
        assert_eq!(cache.len(), 1, "Edge should only be cached once");
    }

    #[test]
    fn test_step_entity_id_key_deduplication() {
        // Two edges with different TopoIds but same step_entity_id
        // should resolve to the same cache entry
        let mut cache = EdgeDiscretizationCache::new();
        let p1 = Point3d::new(0.0, 0.0, 0.0);
        let p2 = Point3d::new(1.0, 0.0, 0.0);

        let mut edge1 = Edge::new_line(p1, p2);
        edge1.step_entity_id = Some(42); // Same STEP entity ID

        let mut edge2 = Edge::new_line(p1, p2);
        edge2.step_entity_id = Some(42); // Same STEP entity ID, different TopoId

        // Discretize via STEP API
        let (pts1, _) = cache.discretize_step_edge(42, &edge1, 32);
        let (pts2, _) = cache.discretize_step_edge(42, &edge2, 32);

        assert_eq!(pts1, pts2, "Edges with same step_entity_id must produce identical points");
        assert_eq!(cache.len(), 1, "Should only have one cache entry");
    }

    #[test]
    fn test_curve2d_analytical_uv() {
        let mut cache = EdgeDiscretizationCache::new();
        let p1 = Point3d::new(0.0, 0.0, 0.0);
        let p2 = Point3d::new(1.0, 0.0, 0.0);
        let edge = Edge::new_line(p1, p2);

        let surface = Surface::Plane(Plane::xy());
        let face_id = TopoId::new();

        // PCURVE consistent with the 3D line on the XY plane: the 2D line
        // from (0,0) to (1,0) is exactly where the 3D edge lies.
        let curve_2d = Curve2d::Line(Line2d::new(
            Point2d::new(0.0, 0.0),
            Point2d::new(1.0, 0.0),
        ));

        let disc = cache.discretize_edge(&edge, face_id, &surface, 32, Some(&curve_2d));

        let uvs = disc.uv_per_face.get(&face_id).unwrap();
        assert!((uvs[0].u - 0.0).abs() < 1e-10, "Expected u=0.0, got {}", uvs[0].u);
        assert!((uvs[0].v - 0.0).abs() < 1e-10, "Expected v=0.0, got {}", uvs[0].v);
        assert!((uvs[1].u - 1.0).abs() < 1e-10, "Expected u=1.0, got {}", uvs[1].u);
        assert!((uvs[1].v - 0.0).abs() < 1e-10, "Expected v=0.0, got {}", uvs[1].v);
    }

    #[test]
    fn test_curve2d_inconsistent_pcurve_falls_back_to_projection() {
        // A PCURVE that does NOT reproduce the 3D edge on the surface
        // (foreign parameter space — observed on as1-oc-214 where pcurves
        // carried normalized [0,1] UVs for surfaces with [0,30] ranges)
        // must be REJECTED; the UVs fall back to surface projection.
        let mut cache = EdgeDiscretizationCache::new();
        let p1 = Point3d::new(0.0, 0.0, 0.0);
        let p2 = Point3d::new(1.0, 0.0, 0.0);
        let edge = Edge::new_line(p1, p2);

        let surface = Surface::Plane(Plane::xy());
        let face_id = TopoId::new();

        // Offset 2D line — geometrically inconsistent with the 3D edge.
        let curve_2d = Curve2d::Line(Line2d::new(
            Point2d::new(0.5, 0.5),
            Point2d::new(1.5, 0.5),
        ));

        let disc = cache.discretize_edge(&edge, face_id, &surface, 32, Some(&curve_2d));

        let uvs = disc.uv_per_face.get(&face_id).unwrap();
        // Projection of (0,0,0) and (1,0,0) onto the XY plane.
        assert!((uvs[0].u - 0.0).abs() < 1e-9, "Expected projected u=0.0, got {}", uvs[0].u);
        assert!((uvs[0].v - 0.0).abs() < 1e-9, "Expected projected v=0.0, got {}", uvs[0].v);
        assert!((uvs[1].u - 1.0).abs() < 1e-9, "Expected projected u=1.0, got {}", uvs[1].u);
        assert!((uvs[1].v - 0.0).abs() < 1e-9, "Expected projected v=0.0, got {}", uvs[1].v);
    }

    #[test]
    fn test_adaptive_tolerance() {
        let tol = AdaptiveTolerance::from_model_scale(1.0);
        assert!((tol.merge_tolerance() - 1e-6).abs() < 1e-12);
        assert!((tol.chord_tolerance() - 1e-5).abs() < 1e-12);

        let tol_big = AdaptiveTolerance::from_model_scale(1000.0);
        assert!(tol_big.merge_tolerance() > 1e-6, "Large model should have larger tolerance");
        assert!(tol_big.merge_tolerance() < 1e-2, "But not too large");
    }

    #[test]
    fn test_adaptive_crease_angle() {
        let plane = Surface::Plane(Plane::xy());
        assert_eq!(compute_adaptive_crease_angle(&plane), 0.0);

        let cyl = Surface::Cylinder(draper_geometry::CylinderSurface::new_z(5.0));
        assert!((compute_adaptive_crease_angle(&cyl) - std::f64::consts::PI).abs() < 1e-10);
    }

    #[test]
    fn test_point_to_chord_distance() {
        let a = Point3d::new(0.0, 0.0, 0.0);
        let b = Point3d::new(1.0, 0.0, 0.0);

        let on_chord = Point3d::new(0.5, 0.0, 0.0);
        assert!(point_to_chord_distance(&on_chord, &a, &b) < 1e-10);

        let perp = Point3d::new(0.5, 1.0, 0.0);
        let dist = point_to_chord_distance(&perp, &a, &b);
        assert!((dist - 1.0).abs() < 1e-10);
    }
}

// ============================================================
// Phase 1.4: Triangulation Cache
//
// LRU cache for triangulation results. When loading the same STEP
// file repeatedly (e.g., rotating a model that triggers re-meshing),
// the cache returns the previously computed mesh in < 50ms instead
// of re-triangulating from scratch.
// ============================================================

/// Cache key: hash of the face geometry + triangulation parameters.
/// Two faces produce the same key iff they have the same surface geometry,
/// the same boundary edge topology, and the same params.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct TriangulationCacheKey(u64);

impl TriangulationCacheKey {
    /// Compute a cache key for a face + params combination.
    /// Uses a fast hash of the surface type, bounding box, and key params.
    pub fn from_face_and_params(face: &draper_topology::Face, params: &crate::triangulate::TriangulationParams) -> Self {
        use std::hash::{Hash, Hasher};
        let mut hasher = std::collections::hash_map::DefaultHasher::new();

        // Hash surface type
        if let Some(ref surface) = face.surface {
            std::mem::discriminant(surface).hash(&mut hasher);
        }

        // Hash face topology (number of edges, coedge orientations)
        if let Some(ref wire) = face.outer_wire {
            wire.coedges.len().hash(&mut hasher);
            for coedge in &wire.coedges {
                coedge.edge.hash(&mut hasher);
                coedge.forward.hash(&mut hasher);
            }
        }
        face.inner_wires.len().hash(&mut hasher);
        face.forward.hash(&mut hasher);

        // Hash key triangulation params
        params.max_deviation.to_bits().hash(&mut hasher);
        params.detail_level.to_bits().hash(&mut hasher);
        params.adaptive.hash(&mut hasher);
        params.max_face_triangles.hash(&mut hasher);

        TriangulationCacheKey(hasher.finish())
    }

    /// Compute a cache key for an entire solid + params combination.
    /// Hashes all faces' geometry and topology for a more reliable key
    /// than using just the first face as a proxy.
    pub fn from_solid_and_params(solid: &draper_topology::Solid, params: &crate::triangulate::TriangulationParams) -> Self {
        use std::hash::{Hash, Hasher};
        let mut hasher = std::collections::hash_map::DefaultHasher::new();

        // Hash the solid's face count and each face's key
        let faces = solid.faces();
        faces.len().hash(&mut hasher);
        for face in &faces {
            if let Some(ref surface) = face.surface {
                std::mem::discriminant(surface).hash(&mut hasher);
            }
            if let Some(ref wire) = face.outer_wire {
                wire.coedges.len().hash(&mut hasher);
                for coedge in &wire.coedges {
                    coedge.edge.hash(&mut hasher);
                    coedge.forward.hash(&mut hasher);
                }
            }
            face.inner_wires.len().hash(&mut hasher);
            face.forward.hash(&mut hasher);
        }

        // Hash key triangulation params
        params.max_deviation.to_bits().hash(&mut hasher);
        params.detail_level.to_bits().hash(&mut hasher);
        params.adaptive.hash(&mut hasher);
        params.max_face_triangles.hash(&mut hasher);

        TriangulationCacheKey(hasher.finish())
    }
}

/// O(1) LRU cache for triangulation results using index-based doubly-linked list.
///
/// Unlike the previous Vec-based implementation (O(n) eviction via `remove(0)`),
/// this uses an index-based doubly-linked list embedded in the entry nodes,
/// providing O(1) insertion, lookup, and eviction.
///
/// # Performance
/// - Cache hit: O(1) lookup + clone — **< 1ms** for typical meshes
/// - Cache miss: Full triangulation — **50ms-5s** depending on model
/// - LRU eviction: O(1) — no shifting or reallocation
/// - Memory: ~1KB per 100 triangles (positions + normals + indices) + 24 bytes overhead per entry
///
/// # Usage
/// ```ignore
/// use draper_mesh::edge_cache::TriangulationCache;
/// use draper_mesh::triangulate::{triangulate_solid, TriangulationParams};
///
/// let mut cache = TriangulationCache::new(100); // 100 entries
/// let mesh = cache.get_or_triangulate(solid, &params);
/// ```
pub struct TriangulationCache {
    /// The cache entries: key → (mesh, linked list node)
    cache: HashMap<TriangulationCacheKey, CacheEntry>,
    /// Sentinel head of the doubly-linked list (most recently used)
    head: Option<TriangulationCacheKey>,
    /// Sentinel tail of the doubly-linked list (least recently used)
    tail: Option<TriangulationCacheKey>,
    /// Maximum number of entries
    capacity: usize,
    /// Number of cache hits
    hits: usize,
    /// Number of cache misses
    misses: usize,
}

/// A cache entry with embedded doubly-linked list pointers for O(1) LRU.
struct CacheEntry {
    mesh: crate::mesh::TriangleMesh,
    /// Key of the previous (more recently used) entry in the LRU list
    prev: Option<TriangulationCacheKey>,
    /// Key of the next (less recently used) entry in the LRU list
    next: Option<TriangulationCacheKey>,
}

impl TriangulationCache {
    /// Create a new triangulation cache with the given capacity.
    pub fn new(capacity: usize) -> Self {
        Self {
            cache: HashMap::new(),
            head: None,
            tail: None,
            capacity: capacity.max(1),
            hits: 0,
            misses: 0,
        }
    }

    /// Move an entry to the head of the LRU list (most recently used).
    fn touch(&mut self, key: &TriangulationCacheKey) {
        // Already at head — nothing to do
        if self.head.as_ref() == Some(key) {
            return;
        }

        // Get the entry and its neighbors
        let (prev, next) = {
            let entry = self.cache.get(key).expect("touch: key must exist");
            (entry.prev.clone(), entry.next.clone())
        };

        // Unlink from current position
        if let Some(ref prev_key) = prev {
            if let Some(prev_entry) = self.cache.get_mut(prev_key) {
                prev_entry.next = next.clone();
            }
        }
        if let Some(ref next_key) = next {
            if let Some(next_entry) = self.cache.get_mut(next_key) {
                next_entry.prev = prev;
            }
        }

        // Update tail if we moved the tail entry
        if self.tail.as_ref() == Some(key) {
            self.tail = prev.or_else(|| self.head.clone());
        }

        // Link at head
        if let Some(head_key) = self.head.take() {
            if let Some(head_entry) = self.cache.get_mut(&head_key) {
                head_entry.prev = Some(key.clone());
            }
            if let Some(entry) = self.cache.get_mut(key) {
                entry.next = Some(head_key);
                entry.prev = None;
            }
        } else {
            // List was empty (shouldn't happen since key exists)
            if let Some(entry) = self.cache.get_mut(key) {
                entry.prev = None;
                entry.next = None;
            }
        }
        self.head = Some(key.clone());
    }

    /// Remove the tail (least recently used) entry from the cache.
    fn evict_lru(&mut self) {
        let lru_key = match self.tail.take() {
            Some(k) => k,
            None => return,
        };

        let (prev, _) = {
            let entry = self.cache.get(&lru_key).expect("evict_lru: tail key must exist");
            (entry.prev.clone(), entry.next.clone())
        };

        // Unlink from list
        if let Some(ref prev_key) = prev {
            if let Some(prev_entry) = self.cache.get_mut(prev_key) {
                prev_entry.next = None;
            }
        } else {
            // Only one entry — list becomes empty
            self.head = None;
        }

        self.tail = prev;
        self.cache.remove(&lru_key);
    }

    /// Insert a new entry at the head of the LRU list.
    fn insert_at_head(&mut self, key: TriangulationCacheKey, mesh: crate::mesh::TriangleMesh) {
        // Link at head
        let entry = CacheEntry {
            mesh,
            prev: None,
            next: self.head.clone(),
        };

        if let Some(ref head_key) = self.head {
            if let Some(head_entry) = self.cache.get_mut(head_key) {
                head_entry.prev = Some(key.clone());
            }
        }

        self.cache.insert(key.clone(), entry);
        self.head = Some(key);

        // If this is the first entry, it's also the tail
        if self.tail.is_none() {
            self.tail = self.head.clone();
        }
    }

    /// Get a cached triangulation, or compute and cache it.
    ///
    /// If the solid+params combination is in the cache, returns the cached mesh.
    /// Otherwise, triangulates the solid, caches the result, and returns it.
    pub fn get_or_triangulate<F>(
        &mut self,
        solid: &draper_topology::Solid,
        params: &crate::triangulate::TriangulationParams,
        triangulate_fn: F,
    ) -> crate::mesh::TriangleMesh
    where
        F: FnOnce(&draper_topology::Solid, &crate::triangulate::TriangulationParams) -> crate::mesh::TriangleMesh,
    {
        let key = TriangulationCacheKey::from_solid_and_params(solid, params);

        if let Some(entry) = self.cache.get(&key) {
            self.hits += 1;
            let mesh = entry.mesh.clone();
            self.touch(&key);
            log::debug!("TriangulationCache HIT (hits={}, misses={}, entries={})", self.hits, self.misses, self.cache.len());
            return mesh;
        }

        self.misses += 1;
        let mesh = triangulate_fn(solid, params);

        // Evict LRU entry if at capacity
        if self.cache.len() >= self.capacity {
            self.evict_lru();
        }

        self.insert_at_head(key, mesh.clone());

        log::debug!("TriangulationCache MISS (hits={}, misses={}, entries={})", self.hits, self.misses, self.cache.len());
        mesh
    }

    /// Clear the cache.
    pub fn clear(&mut self) {
        self.cache.clear();
        self.head = None;
        self.tail = None;
    }

    /// Get cache statistics.
    pub fn stats(&self) -> (usize, usize, usize) {
        (self.hits, self.misses, self.cache.len())
    }

    /// Get the hit rate as a percentage.
    pub fn hit_rate(&self) -> f64 {
        let total = self.hits + self.misses;
        if total > 0 {
            self.hits as f64 / total as f64 * 100.0
        } else {
            0.0
        }
    }

    /// Get the current number of entries in the cache.
    pub fn len(&self) -> usize {
        self.cache.len()
    }

    /// Check if the cache is empty.
    pub fn is_empty(&self) -> bool {
        self.cache.is_empty()
    }
}
