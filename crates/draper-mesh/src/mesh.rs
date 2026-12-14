// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 KernelDev
//! Mesh data structures.

use draper_geometry::Point3d;
use std::cell::Cell;
use std::collections::HashMap;

/// A bit-exact hash key for a 3D point, used for vertex deduplication.
///
/// Since the edge cache applies deterministic rounding (48-bit mantissa precision),
/// shared-edge vertices produce bit-identical f64 values. Using the raw bit
/// representation as a hash key is both correct and fast — no epsilon comparison
/// is needed because the rounding already guarantees consistent bit patterns.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct VertexKey(u64, u64, u64);

impl VertexKey {
    /// Create a bit-exact key from a Point3d.
    ///
    /// Applies `deterministic_round_point` BEFORE hashing. The edge cache
    /// already applies this rounding when storing points, so cached boundary
    /// points will match. Non-cached points (interior, fallback sampling)
    /// also get rounded, ensuring bit-exact matching across paths.
    ///
    /// The 48-bit mantissa rounding (~1e-14 relative precision) does NOT
    /// collapse distinct features in normal models. For extremely small
    /// models (sub-micron), the merge_tol floor is the separate problem
    /// (fixed by removing the .max(0.005) floor).
    #[inline]
    pub fn from_point(p: &Point3d) -> Self {
        let rounded = crate::edge_cache::deterministic_round_point(*p);
        VertexKey(rounded.x.to_bits(), rounded.y.to_bits(), rounded.z.to_bits())
    }
}

/// A vertex deduplication map that tracks which 3D points have already been
/// added to a mesh, mapping them to vertex indices.
///
/// Used during the "topology-first" merge step to ensure that shared-edge
/// vertices from different faces get the same vertex index in the final mesh,
/// making it watertight by construction.
///
/// # Two-tier lookup strategy:
///
/// 1. **Bit-exact**: First tries `VertexKey` (bit-exact f64 comparison).
///    This is O(1) and handles the common case where the edge cache produces
///    bit-identical coordinates for shared edges.
///
/// 2. **Tolerance-based**: Falls back to spatial hash grid for near-miss
///    vertices that are geometrically close but not bit-identical. This
///    handles the case where adjacent faces use different STEP EDGE_CURVE
///    entities on their common geometric boundary (the edge cache can't
///    produce bit-identical points because the STEP entities differ).
pub struct VertexDedupMap {
    /// Bit-exact vertex → index mapping (fast path).
    exact: HashMap<VertexKey, u32>,
    /// Spatial hash grid for tolerance-based near-miss lookups (slow path).
    /// Maps (cell_x, cell_y, cell_z) → list of (vertex_index, Point3d).
    spatial: HashMap<(i64, i64, i64), Vec<(u32, Point3d)>>,
    /// Cell size for spatial hash (= merge tolerance).
    tolerance: f64,
    /// Whether tolerance-based fallback is enabled.
    use_tolerance: bool,
    /// Number of bit-exact matches (edge cache working correctly).
    exact_hits: Cell<usize>,
    /// Number of tolerance-based matches (near-miss from non-cached edges).
    tolerance_hits: Cell<usize>,
    /// Number of new vertex insertions.
    misses: Cell<usize>,
    /// True when the last `get()` returned via the tolerance path
    /// (diagnostic: distinguishes bit-exact reuse from near-miss welds).
    last_tol_hit: Cell<bool>,
    /// session-56: vertex index → set of face ids that use it. Populated
    /// only in face-aware mode (merge_deduplicating with
    /// DRAPPER_MERGE_SAMEFACE_GUARD=1) so the tolerance path can refuse
    /// merges between vertices of the SAME face while keeping legitimate
    /// cross-face rim near-miss welds.
    vertex_faces: HashMap<u32, std::collections::HashSet<u64>>,
    /// Incremental triangle-duplicate index (C5 follow-up #1, industrial
    /// perf): sorted vertex triple → face id of the first triangle with
    /// that key. Maintained by [`TriangleMesh::merge_deduplicating`]
    /// across calls so the per-call rebuild of the whole accumulated
    /// triangle set — O(faces × triangles) total, ~26s on Vulcan #0
    /// (1430 faces) — becomes O(triangles) total.
    tri_keys: HashMap<[u32; 3], u64>,
    /// Triangle count of the merge target at the end of the last
    /// `merge_deduplicating` call. A mismatch at the next call means the
    /// target mesh was mutated externally (or the map is used with a
    /// different target) — `merge_deduplicating` then falls back to a
    /// full rebuild, preserving the pre-optimization behavior exactly.
    tri_keys_sync_len: usize,
}

impl VertexDedupMap {
    /// Create a new dedup map with bit-exact comparison only.
    /// Use this when edge cache guarantees bit-identical 3D coordinates.
    ///
    /// Alias for [`bit_exact()`](Self::bit_exact) — prefer using `bit_exact()`
    /// for clarity in production code to make the dedup strategy explicit.
    pub fn new() -> Self {
        Self::bit_exact()
    }

    /// Create a new dedup map with **bit-exact** comparison only.
    ///
    /// This is the recommended dedup strategy when the edge cache uses
    /// deterministic rounding (48-bit mantissa), guaranteeing that shared
    /// edges between adjacent faces produce bit-identical 3D coordinates.
    /// Vertices that are not bit-exact will NOT be merged — they represent
    /// genuine geometry differences that should be caught by watertight
    /// validation, not silently merged.
    ///
    /// Use [`with_tolerance()`](Self::with_tolerance) only as a diagnostic
    /// tool to identify edges where the cache is not producing bit-identical
    /// coordinates (e.g., STEP edges without step_id).
    pub fn bit_exact() -> Self {
        Self {
            exact: HashMap::new(),
            spatial: HashMap::new(),
            tolerance: 0.0,
            use_tolerance: false,
            exact_hits: Cell::new(0),
            tolerance_hits: Cell::new(0),
            misses: Cell::new(0),
            last_tol_hit: Cell::new(false),
            vertex_faces: HashMap::new(),
            tri_keys: HashMap::new(),
            tri_keys_sync_len: 0,
        }
    }

    /// Create a new dedup map with tolerance-based fallback.
    /// Use this when some edges lack step_id (step_id==0) and their
    /// discretization may produce near-identical but not bit-identical vertices.
    /// The tolerance should be small enough to not collapse distinct features
    /// but large enough to catch edge cache near-misses.
    /// Recommended: model_scale * 1e-6 (1 PPM) for production,
    ///              model_scale * 1e-4 (100 PPM) as diagnostic.
    pub fn with_tolerance(tolerance: f64) -> Self {
        // session-57 DIAGNOSTIC override: DRAPPER_MERGE_TOL=<f64> replaces
        // the instance-computed tolerance (e.g. 0 = bit-exact-only dedup)
        // to attribute fold-over creation to the tolerance path. Default
        // (env unset): unchanged behavior.
        let tolerance = match std::env::var("DRAPPER_MERGE_TOL") {
            Ok(v) => v.parse::<f64>().unwrap_or(tolerance),
            Err(_) => tolerance,
        };
        Self {
            exact: HashMap::new(),
            spatial: HashMap::new(),
            tolerance: tolerance.max(1e-15),
            use_tolerance: tolerance > 0.0,
            exact_hits: Cell::new(0),
            tolerance_hits: Cell::new(0),
            misses: Cell::new(0),
            last_tol_hit: Cell::new(false),
            vertex_faces: HashMap::new(),
            tri_keys: HashMap::new(),
            tri_keys_sync_len: 0,
        }
    }

    /// Whether the most recent `get()` call returned through the
    /// tolerance path (a near-miss weld) rather than a bit-exact match.
    #[inline]
    pub fn last_get_was_tolerance(&self) -> bool {
        self.last_tol_hit.get()
    }

    /// The tolerance radius used by the tolerance path (session-62:
    /// needed by the merge edge-collapse guard to mirror the same
    /// neighborhood when searching for edge-connected twins).
    #[inline]
    pub fn tolerance(&self) -> f64 {
        self.tolerance
    }

    /// Look up a vertex. Returns Some(index) if found, None otherwise.
    /// First tries bit-exact match, then tolerance-based spatial lookup.
    /// Tracks hit statistics: exact_hits (bit-identical), tolerance_hits (near-miss).
    pub fn get(&self, p: &Point3d) -> Option<u32> {
        self.get_impl(p, None)
    }

    /// session-56 face-aware lookup: like [`get`](Self::get), but the
    /// tolerance path REFUSES candidates that are used by `exclude_face`
    /// (the incoming face) unless they are within the FP-drift range
    /// (1% of the tolerance, mirroring the weld pass2 exemption).
    ///
    /// Measured motivation (session-56, drill_top HOUSING_MIRROR): the
    /// instance merge_tol = max(vertex_merge_tolerance, sewing_tol) can
    /// EXCEED a face's own lattice step (f198–206 fillet tori: v-step
    /// 6.98e-3 < merge_tol 7.57e-3). The tolerance path then welded each
    /// lattice vertex into its own neighbor (~450 vertices per face,
    /// TOLWELD distance histogram peak exactly at the 6.98e-3 step),
    /// collapsing the lattice: 452 of 1259 triangles dropped, 101
    /// same-face usage>=3 edges and 206 micro-slivers per face BEFORE
    /// any repair stage — the long-sought root cause of the f198-family
    /// baseline dirt and of the layout-independent complement-fill dirt
    /// (legacy +255 / comb +255 / tower +190 NM per face).
    ///
    /// The bit-exact fast path is unaffected (bit-identical vertices are
    /// the same point by definition — seam duplicates must still unify).
    /// Cross-face tolerance welds are unaffected (rim near-misses between
    /// different faces are the legitimate purpose of the tolerance path).
    pub fn get_face_aware(&self, p: &Point3d, exclude_face: u64) -> Option<u32> {
        self.get_impl(p, Some(exclude_face))
    }

    fn get_impl(&self, p: &Point3d, exclude_face: Option<u64>) -> Option<u32> {
        self.last_tol_hit.set(false);
        // Fast path: bit-exact match — never filtered by face: bit-identical
        // positions are the same geometric point (edge-cache seam reuse).
        let key = VertexKey::from_point(p);
        if let Some(&idx) = self.exact.get(&key) {
            self.exact_hits.set(self.exact_hits.get() + 1);
            return Some(idx);
        }

        // FP-drift exemption threshold for the same-face refusal: within
        // 1% of the tolerance, a same-face match is treated as legitimate
        // floating-point drift on a seam vertex (same semantics as the
        // weld pass2_frac=0.01 exemption in watertight.rs).
        let fp_drift_sq = if exclude_face.is_some() {
            let t = 0.01 * self.tolerance;
            t * t
        } else {
            0.0
        };

        // Slow path: tolerance-based spatial lookup
        if self.use_tolerance {
            // session-56: same-face candidate test for the face-aware mode.
            // A candidate already used by the excluded (incoming) face is
            // refused unless it is within the FP-drift range — this is what
            // stops sub-tolerance lattices from collapsing into themselves.
            let same_face_refused = |idx: u32, dist_sq: f64| -> bool {
                match exclude_face {
                    Some(fid) => {
                        dist_sq > fp_drift_sq
                            && self
                                .vertex_faces
                                .get(&idx)
                                .map(|fs| fs.contains(&fid))
                                .unwrap_or(false)
                    }
                    None => false,
                }
            };
            let cell = self.cell_key(p);
            if let Some(candidates) = self.spatial.get(&cell) {
                let tol_sq = self.tolerance * self.tolerance;
                for &(idx, ref vp) in candidates {
                    let dx = p.x - vp.x;
                    let dy = p.y - vp.y;
                    let dz = p.z - vp.z;
                    let dist_sq = dx * dx + dy * dy + dz * dz;
                    if dist_sq <= tol_sq && !same_face_refused(idx, dist_sq) {
                        self.tolerance_hits.set(self.tolerance_hits.get() + 1);
                        self.last_tol_hit.set(true);
                        return Some(idx);
                    }
                }
            }
            // Also check neighboring cells (vertex may be near cell boundary)
            let cx = (p.x / self.tolerance).floor() as i64;
            let cy = (p.y / self.tolerance).floor() as i64;
            let cz = (p.z / self.tolerance).floor() as i64;
            for dx in -1i64..=1 {
                for dy in -1i64..=1 {
                    for dz in -1i64..=1 {
                        if dx == 0 && dy == 0 && dz == 0 { continue; }
                        let neighbor = (cx + dx, cy + dy, cz + dz);
                        if let Some(candidates) = self.spatial.get(&neighbor) {
                            let tol_sq = self.tolerance * self.tolerance;
                            for &(idx, ref vp) in candidates {
                                let ddx = p.x - vp.x;
                                let ddy = p.y - vp.y;
                                let ddz = p.z - vp.z;
                                let dist_sq = ddx * ddx + ddy * ddy + ddz * ddz;
                                if dist_sq <= tol_sq && !same_face_refused(idx, dist_sq) {
                                    self.tolerance_hits.set(self.tolerance_hits.get() + 1);
                                    self.last_tol_hit.set(true);
                                    return Some(idx);
                                }
                            }
                        }
                    }
                }
            }
        }

        None
    }

    /// Insert a vertex with its index (face unknown — no face tracking;
    /// face-aware lookups treat this vertex as owned by no face).
    pub fn insert(&mut self, p: &Point3d, idx: u32) {
        self.insert_impl(p, idx, u64::MAX);
    }

    /// session-56: insert a vertex with its index and the face id that
    /// owns it, enabling later [`get_face_aware`](Self::get_face_aware)
    /// refusals against this vertex for that face.
    pub fn insert_face(&mut self, p: &Point3d, idx: u32, fid: u64) {
        self.insert_impl(p, idx, fid);
    }

    /// session-56: record that `fid` now uses vertex `idx` (called on the
    /// reuse path of merge_deduplicating so shared vertices accumulate
    /// the faces that use them).
    pub fn record_face_use(&mut self, idx: u32, fid: u64) {
        if fid != u64::MAX {
            self.vertex_faces.entry(idx).or_default().insert(fid);
        }
    }

    fn insert_impl(&mut self, p: &Point3d, idx: u32, fid: u64) {
        let key = VertexKey::from_point(p);
        self.exact.insert(key, idx);
        self.misses.set(self.misses.get() + 1);

        if self.use_tolerance {
            let cell = self.cell_key(p);
            self.spatial.entry(cell).or_default().push((idx, *p));
        }
        if fid != u64::MAX {
            self.vertex_faces.entry(idx).or_default().insert(fid);
        }
    }

    /// Compute spatial hash cell key for a point.
    #[inline]
    fn cell_key(&self, p: &Point3d) -> (i64, i64, i64) {
        (
            (p.x / self.tolerance).floor() as i64,
            (p.y / self.tolerance).floor() as i64,
            (p.z / self.tolerance).floor() as i64,
        )
    }

    /// Return dedup statistics: (exact_hits, tolerance_hits, misses).
    /// - exact_hits: bit-identical matches (edge cache working correctly)
    /// - tolerance_hits: near-miss matches (non-cached edges or FP drift)
    /// - misses: new vertex insertions
    pub fn stats(&self) -> (usize, usize, usize) {
        (self.exact_hits.get(), self.tolerance_hits.get(), self.misses.get())
    }

    /// Returns the number of bit-exact entries.
    pub fn len(&self) -> usize {
        self.exact.len()
    }

    /// Returns whether the map is empty.
    pub fn is_empty(&self) -> bool {
        self.exact.is_empty()
    }
}

/// A 3D triangle mesh.
#[derive(Clone, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct TriangleMesh {
    /// Vertex positions.
    pub vertices: Vec<Point3d>,
    /// Triangle indices (3 vertex indices per triangle).
    pub triangles: Vec<[u32; 3]>,
    /// Optional vertex normals.
    pub normals: Option<Vec<[f64; 3]>>,
    /// Optional triangle normals.
    pub face_normals: Option<Vec<[f64; 3]>>,
    /// Optional per-triangle RGBA colors (0..1 range).
    pub triangle_colors: Option<Vec<[f32; 4]>>,
    /// Optional per-triangle face ID (TopoId of the source BRep face).
    /// Used for selection, highlighting, and UV grid display.
    pub triangle_face_ids: Option<Vec<u64>>,
}

impl TriangleMesh {
    pub fn new() -> Self {
        Self {
            vertices: Vec::new(),
            triangles: Vec::new(),
            normals: None,
            face_normals: None,
            triangle_colors: None,
            triangle_face_ids: None,
        }
    }

    /// Create from vertices and triangle indices.
    pub fn from_data(vertices: Vec<Point3d>, triangles: Vec<[u32; 3]>) -> Self {
        Self {
            vertices,
            triangles,
            normals: None,
            face_normals: None,
            triangle_colors: None,
            triangle_face_ids: None,
        }
    }

    /// Add a vertex and return its index.
    pub fn add_vertex(&mut self, p: Point3d) -> u32 {
        let idx = self.vertices.len() as u32;
        self.vertices.push(p);
        idx
    }

    /// Add a vertex normal. Call after add_vertex with the returned index.
    pub fn add_vertex_normal(&mut self, _idx: u32, normal: [f64; 3]) {
        if self.normals.is_none() {
            self.normals = Some(vec![[0.0, 0.0, 1.0]; self.vertices.len() - 1]);
        }
        if let Some(ref mut normals) = self.normals {
            normals.push(normal);
        }
    }

    /// Add a triangle.
    pub fn add_triangle(&mut self, i: u32, j: u32, k: u32) {
        self.triangles.push([i, j, k]);
    }

    /// Add a triangle from an array of 3 vertex indices (convenience overload).
    pub fn add_triangle_arr(&mut self, tri: [u32; 3]) {
        self.triangles.push(tri);
    }

    /// Number of vertices.
    pub fn vertex_count(&self) -> usize {
        self.vertices.len()
    }

    /// Number of triangles.
    pub fn triangle_count(&self) -> usize {
        self.triangles.len()
    }

    /// Remove duplicate triangles (triangles with the same 3 vertex indices,
    /// regardless of order). Duplicate triangles create non-manifold edges
    /// (each edge of the duplicate adds an extra face).
    ///
    /// Returns the number of duplicates removed.
    /// Also filters degenerate triangles (where two vertex indices are equal).
    pub fn remove_duplicate_triangles(&mut self) -> usize {
        use std::collections::HashMap;
        let old_len = self.triangles.len();
        let old_triangles = std::mem::take(&mut self.triangles);
        let old_face_ids = self.triangle_face_ids.take();
        let old_face_normals = self.face_normals.take();
        let old_triangle_colors = self.triangle_colors.take();

        // Face-aware dedup: track (sorted_key → face_id) so that triangles
        // from *different* faces sharing the same vertex indices are BOTH
        // kept.  Only same-face duplicates are removed.  This prevents holes
        // in the 3D view (e.g., Step#87 plane face, Step#78 cone face) that
        // were caused by aggressively removing cross-face duplicates.
        let mut seen: HashMap<[u32; 3], u64> = HashMap::with_capacity(old_len);
        let mut removed = 0usize;
        let mut cross_face_kept = 0usize;

        for (i, tri) in old_triangles.iter().enumerate() {
            // Skip degenerate triangles (two equal indices)
            if tri[0] == tri[1] || tri[1] == tri[2] || tri[0] == tri[2] {
                removed += 1;
                continue;
            }
            // Canonical sorted key so (a,b,c) and (c,b,a) match
            let mut key = [tri[0], tri[1], tri[2]];
            key.sort_unstable();
            let fid = old_face_ids.as_ref().and_then(|ids| ids.get(i)).copied().unwrap_or(u64::MAX);
            if let Some(&existing_fid) = seen.get(&key) {
                if existing_fid == fid {
                    // Same face: true duplicate, remove it
                    removed += 1;
                    continue;
                } else {
                    // Different faces: cross-face duplicate, KEEP to avoid holes
                    cross_face_kept += 1;
                }
            } else {
                seen.insert(key, fid);
            }
            self.triangles.push(*tri);
            // Move per-triangle attributes in sync (use get() to handle
            // any length mismatch from prior filter_degenerate_triangles)
            if let Some(ref src) = old_face_ids {
                if let Some(&fid) = src.get(i) {
                    self.triangle_face_ids.get_or_insert_with(Vec::new).push(fid);
                }
            }
            if let Some(ref src) = old_face_normals {
                if let Some(&n) = src.get(i) {
                    self.face_normals.get_or_insert_with(Vec::new).push(n);
                }
            }
            if let Some(ref src) = old_triangle_colors {
                if let Some(&col) = src.get(i) {
                    self.triangle_colors.get_or_insert_with(Vec::new).push(col);
                }
            }
        }
        if cross_face_kept > 0 {
            log::debug!(
                "remove_duplicate_triangles: kept {} cross-face duplicates (different faces sharing same vertices)",
                cross_face_kept
            );
        }
        let _ = old_len;
        removed
    }

    /// Fill boundary edges by adding triangles that connect boundary vertices
    /// to nearby interior vertices.
    ///
    /// After merging face meshes, some edges may have count=1 (boundary) even
    /// though they should be shared between adjacent faces. This happens when
    /// one face's triangulation doesn't create a triangle using a particular
    /// rim edge. This function finds such edges and adds fill triangles.
    ///
    /// Algorithm:
    /// 1. Find all boundary edges (count=1)
    /// 2. For each boundary edge (va, vb), find the best vertex vc:
    ///    - vc must be connected to either va or vb (share an existing edge)
    ///    - vc should be on the same side as the missing triangle
    ///    - The triangle (va, vb, vc) must not be degenerate
    /// 3. Add the fill triangle
    ///
    /// Returns the number of fill triangles added.
    pub fn fill_boundary_edges(&mut self, max_fill: usize) -> usize {
        use std::collections::HashMap;
        if self.vertices.is_empty() || self.triangles.is_empty() {
            return 0;
        }

        let mut filled = 0usize;
        for _iteration in 0..5 {
            // Build edge → list of (triangle_index, edge_orientation) map
            // edge_orientation: +1 if triangle has edge as (a, b), -1 if (b, a)
            // This tells us which side of the edge the triangle is on.
            let mut edge_info: HashMap<(u32, u32), Vec<(usize, i32)>> = HashMap::new();
            for (ti, tri) in self.triangles.iter().enumerate() {
                if tri[0] == tri[1] || tri[1] == tri[2] || tri[0] == tri[2] {
                    continue;
                }
                for k in 0..3 {
                    let a = tri[k];
                    let b = tri[(k + 1) % 3];
                    let key = (a.min(b), a.max(b));
                    // +1 if a < b (edge goes a→b in CCW order), -1 if reversed
                    let orient = if a < b { 1 } else { -1 };
                    edge_info.entry(key).or_default().push((ti, orient));
                }
            }

            // Find boundary edges (used by exactly 1 triangle)
            let boundary_edges: Vec<(u32, u32)> = edge_info.iter()
                .filter(|(_, tris)| tris.len() == 1)
                .map(|(&(a, b), _)| (a, b))
                .collect();

            if boundary_edges.is_empty() {
                break;
            }

            if filled == 0 {
                log::info!(
                    "fill_boundary_edges: iteration starting with {} boundary edges ({} tris, {} verts)",
                    boundary_edges.len(), self.triangles.len(), self.vertices.len(),
                );
            }

            // Build vertex → neighbors map
            let mut vertex_neighbors: HashMap<u32, std::collections::HashSet<u32>> = HashMap::new();
            for tri in &self.triangles {
                if tri[0] == tri[1] || tri[1] == tri[2] || tri[0] == tri[2] {
                    continue;
                }
                for k in 0..3 {
                    let a = tri[k];
                    let b = tri[(k + 1) % 3];
                    vertex_neighbors.entry(a).or_default().insert(b);
                    vertex_neighbors.entry(b).or_default().insert(a);
                }
            }

            let mut added_this_iter = 0usize;
            let mut no_common_neighbor = 0usize;
            let mut no_opposite_normal = 0usize;
            let mut already_exists = 0usize;
            let mut degenerate = 0usize;

            // Build a spatial hash for efficient nearest-vertex queries.
            // This allows the fill function to find vertices from ADJACENT faces
            // (which don't share edges with the current face) to use as fill candidates.
            //
            // The cell size is based on the model's bounding box diagonal,
            // ensuring we get a reasonable number of vertices per cell.
            let bbox_min = self.vertices.iter().fold(
                [f64::INFINITY; 3], |acc, v| [
                    acc[0].min(v.x), acc[1].min(v.y), acc[2].min(v.z),
                ]);
            let bbox_max = self.vertices.iter().fold(
                [f64::NEG_INFINITY; 3], |acc, v| [
                    acc[0].max(v.x), acc[1].max(v.y), acc[2].max(v.z),
                ]);
            let diagonal = ((bbox_max[0] - bbox_min[0]).powi(2)
                + (bbox_max[1] - bbox_min[1]).powi(2)
                + (bbox_max[2] - bbox_min[2]).powi(2)).sqrt();
            // Cell size: 5% of diagonal — small enough to find nearby vertices,
            // large enough to keep the hash table small.
            let cell_size = (diagonal * 0.05).max(1e-6);
            let mut spatial: HashMap<(i64, i64, i64), Vec<u32>> = HashMap::new();
            for (i, v) in self.vertices.iter().enumerate() {
                let key = (
                    (v.x / cell_size).floor() as i64,
                    (v.y / cell_size).floor() as i64,
                    (v.z / cell_size).floor() as i64,
                );
                spatial.entry(key).or_default().push(i as u32);
            }

            for &(va, vb) in &boundary_edges {
                if filled + added_this_iter >= max_fill {
                    break;
                }

                // Get the existing triangle that uses this edge
                let key = (va.min(vb), va.max(vb));
                let existing = match edge_info.get(&key) {
                    Some(v) if v.len() == 1 => v[0],
                    _ => continue,
                };
                let (existing_ti, existing_orient) = existing;
                let existing_tri = self.triangles[existing_ti];

                // Find the third vertex of the existing triangle
                let third = existing_tri.iter().copied().find(|&v| v != va && v != vb).unwrap_or(va);
                let p_third = self.vertices[third as usize];

                // Compute the normal of the existing triangle
                let pa = self.vertices[va as usize];
                let pb = self.vertices[vb as usize];
                let existing_normal = {
                    let e1 = (pb.x - pa.x, pb.y - pa.y, pb.z - pa.z);
                    let e2 = (p_third.x - pa.x, p_third.y - pa.y, p_third.z - pa.z);
                    (e1.1 * e2.2 - e1.2 * e2.1,
                     e1.2 * e2.0 - e1.0 * e2.2,
                     e1.0 * e2.1 - e1.1 * e2.0)
                };

                // Find candidate fill vertices.
                // Strategy: search the spatial hash for vertices near the midpoint
                // of the boundary edge. These are likely from the adjacent face.
                let mid = Point3d::new(
                    (pa.x + pb.x) * 0.5,
                    (pa.y + pb.y) * 0.5,
                    (pa.z + pb.z) * 0.5,
                );
                let mid_key = (
                    (mid.x / cell_size).floor() as i64,
                    (mid.y / cell_size).floor() as i64,
                    (mid.z / cell_size).floor() as i64,
                );

                // Search a 5x5x5 neighborhood of cells around the midpoint
                let mut candidates: Vec<u32> = Vec::new();
                for dx in -2i64..=2 {
                    for dy in -2i64..=2 {
                        for dz in -2i64..=2 {
                            let nk = (mid_key.0 + dx, mid_key.1 + dy, mid_key.2 + dz);
                            if let Some(verts) = spatial.get(&nk) {
                                candidates.extend(verts.iter().copied());
                            }
                        }
                    }
                }

                // Filter candidates: exclude va, vb, and the existing third vertex
                candidates.retain(|&v| v != va && v != vb && v != third);

                if candidates.is_empty() {
                    no_common_neighbor += 1;
                    continue;
                }

                // Choose the vc whose triangle (va, vb, vc) has normal OPPOSITE
                // to the existing triangle's normal AND is closest to the edge midpoint.
                let mut best_vc: Option<u32> = None;
                let mut best_score = f64::NEG_INFINITY; // Higher score = better

                for &vc in &candidates {
                    let pc = self.vertices[vc as usize];
                    let fill_normal = {
                        let e1 = (pb.x - pa.x, pb.y - pa.y, pb.z - pa.z);
                        let e2 = (pc.x - pa.x, pc.y - pa.y, pc.z - pa.z);
                        (e1.1 * e2.2 - e1.2 * e2.1,
                         e1.2 * e2.0 - e1.0 * e2.2,
                         e1.0 * e2.1 - e1.1 * e2.0)
                    };
                    // Dot product: if negative, normals are opposite (good)
                    let dot = existing_normal.0 * fill_normal.0
                            + existing_normal.1 * fill_normal.1
                            + existing_normal.2 * fill_normal.2;

                    // Only consider candidates with opposite normals
                    if dot >= 0.0 {
                        continue;
                    }

                    // Distance from vc to the edge midpoint (closer = better)
                    let dist_sq = (pc.x - mid.x).powi(2)
                        + (pc.y - mid.y).powi(2)
                        + (pc.z - mid.z).powi(2);

                    // Score: prefer opposite normals (more negative dot) and closer vertices
                    // Use -dot (positive) - dist_sq (normalized)
                    let score = -dot - dist_sq * 0.001; // Weight: normal direction matters more

                    if score > best_score {
                        best_score = score;
                        best_vc = Some(vc);
                    }
                }

                let vc = match best_vc {
                    Some(v) => v,
                    None => {
                        no_opposite_normal += 1;
                        continue;
                    }
                };

                // Check the triangle is not degenerate
                let pc = self.vertices[vc as usize];
                let area = ((pb.x - pa.x) * (pc.y - pa.y) - (pb.y - pa.y) * (pc.x - pa.x)).abs()
                         + ((pb.y - pa.y) * (pc.z - pa.z) - (pb.z - pa.z) * (pc.y - pa.y)).abs()
                         + ((pb.z - pa.z) * (pc.x - pa.x) - (pb.x - pa.x) * (pc.z - pa.z)).abs();
                if area < 1e-20 {
                    degenerate += 1;
                    continue;
                }

                // Check the triangle doesn't already exist
                let mut sorted = [va, vb, vc];
                sorted.sort();
                let exists = self.triangles.iter().any(|t| {
                    let mut s = [t[0], t[1], t[2]];
                    s.sort();
                    s == sorted
                });
                if exists {
                    already_exists += 1;
                    continue;
                }

                // Add the fill triangle with correct orientation.
                if existing_orient > 0 {
                    self.triangles.push([vb, va, vc]);
                } else {
                    self.triangles.push([va, vb, vc]);
                }
                // Update neighbor maps
                vertex_neighbors.entry(va).or_default().insert(vb);
                vertex_neighbors.entry(vb).or_default().insert(va);
                vertex_neighbors.entry(va).or_default().insert(vc);
                vertex_neighbors.entry(vc).or_default().insert(va);
                vertex_neighbors.entry(vb).or_default().insert(vc);
                vertex_neighbors.entry(vc).or_default().insert(vb);
                added_this_iter += 1;
            }

            log::info!(
                "fill_boundary_edges: iter added {} (no_common={}, no_opposite={}, exists={}, degen={})",
                added_this_iter, no_common_neighbor, no_opposite_normal, already_exists, degenerate,
            );

            filled += added_this_iter;
            if added_this_iter == 0 {
                break;
            }
        }

        if filled > 0 {
            log::info!(
                "fill_boundary_edges: added {} fill triangles total ({} verts, {} tris)",
                filled, self.vertices.len(), self.triangles.len(),
            );
        }
        filled
    }

    /// Compute face normals.
    pub fn compute_face_normals(&mut self) {
        // Don't overwrite existing face normals — they may have been set
        // analytically (e.g., from plane.normal) and are more accurate
        // than cross-product normals derived from possibly-inconsistent
        // winding order.
        if self.face_normals.is_some() {
            return;
        }
        let mut normals = Vec::with_capacity(self.triangles.len());
        for tri in &self.triangles {
            let v0 = self.vertices[tri[0] as usize];
            let v1 = self.vertices[tri[1] as usize];
            let v2 = self.vertices[tri[2] as usize];

            let e1 = (v1.x - v0.x, v1.y - v0.y, v1.z - v0.z);
            let e2 = (v2.x - v0.x, v2.y - v0.y, v2.z - v0.z);

            let nx = e1.1 * e2.2 - e1.2 * e2.1;
            let ny = e1.2 * e2.0 - e1.0 * e2.2;
            let nz = e1.0 * e2.1 - e1.1 * e2.0;
            let len = (nx * nx + ny * ny + nz * nz).sqrt();
            if len > 1e-15 {
                normals.push([nx / len, ny / len, nz / len]);
            } else {
                normals.push([0.0, 0.0, 1.0]);
            }
        }
        self.face_normals = Some(normals);
    }

    /// Compute face normals only for triangles that have placeholder [0,0,1]
    /// normals (set during merge when one mesh had face_normals and the other
    /// didn't).  Preserves analytically-set normals (e.g., from plane.normal).
    pub fn fill_missing_face_normals(&mut self) {
        if let Some(ref mut normals) = self.face_normals {
            // After boolean ops / mesh repair (weld_boundary_edge_vertices,
            // fill_boundary_gaps), triangles may have grown while face_normals
            // stayed at the original length. Resize in-place, filling new
            // slots with the [0,0,1] placeholder so they get recomputed below.
            if normals.len() < self.triangles.len() {
                let old_len = normals.len();
                normals.resize(self.triangles.len(), [0.0, 0.0, 1.0]);
                log::debug!(
                    "fill_missing_face_normals: extended face_normals {} → {} to match triangles",
                    old_len, normals.len()
                );
            } else if normals.len() > self.triangles.len() {
                // Truncate to match — should not happen in normal flow,
                // but be defensive.
                normals.truncate(self.triangles.len());
            }

            for (tri_idx, tri) in self.triangles.iter().enumerate() {
                let n = normals[tri_idx];
                // Skip if normal is already properly set (not the placeholder)
                if n[0].abs() > 1e-10 || n[1].abs() > 1e-10 || (n[2] - 1.0).abs() > 1e-10 {
                    continue;
                }
                // Compute from cross product
                let v0 = self.vertices[tri[0] as usize];
                let v1 = self.vertices[tri[1] as usize];
                let v2 = self.vertices[tri[2] as usize];
                let e1 = (v1.x - v0.x, v1.y - v0.y, v1.z - v0.z);
                let e2 = (v2.x - v0.x, v2.y - v0.y, v2.z - v0.z);
                let nx = e1.1 * e2.2 - e1.2 * e2.1;
                let ny = e1.2 * e2.0 - e1.0 * e2.2;
                let nz = e1.0 * e2.1 - e1.1 * e2.0;
                let len = (nx * nx + ny * ny + nz * nz).sqrt();
                if len > 1e-15 {
                    normals[tri_idx] = [nx / len, ny / len, nz / len];
                }
            }
        } else {
            // No face normals at all — compute from scratch
            self.compute_face_normals();
        }
    }

    /// Merge another mesh into this one.
    pub fn merge(&mut self, other: &TriangleMesh) {
        let offset = self.vertices.len() as u32;
        self.vertices.extend(other.vertices.iter().cloned());
        for tri in &other.triangles {
            self.triangles.push([tri[0] + offset, tri[1] + offset, tri[2] + offset]);
        }
        // Merge vertex normals
        match (&mut self.normals, &other.normals) {
            (Some(ref mut self_normals), Some(ref other_normals)) => {
                self_normals.extend(other_normals.iter().cloned());
            }
            (None, Some(ref other_normals)) => {
                // We need to fill in default normals for existing vertices
                let mut combined = vec![[0.0, 0.0, 1.0]; self.vertices.len() - other.vertices.len()];
                combined.extend(other_normals.iter().cloned());
                self.normals = Some(combined);
            }
            _ => {}
        }
        // Merge face normals (per-triangle).
        // Same three-case logic as merge_deduplicating: must keep
        // face_normals.len() == triangles.len() after the merge.
        let other_tri_count = other.triangles.len();
        if self.face_normals.is_none() && other.face_normals.is_some() {
            let existing_count = self.triangles.len().saturating_sub(other_tri_count);
            self.face_normals = Some(vec![[0.0, 0.0, 1.0]; existing_count]);
        }
        match (&mut self.face_normals, &other.face_normals) {
            (Some(ref mut dest), Some(ref src)) => {
                dest.extend(src.iter().cloned());
            }
            (Some(ref mut dest), None) => {
                for _ in 0..other_tri_count {
                    dest.push([0.0, 0.0, 1.0]);
                }
            }
            _ => {}
        }
        // Merge triangle colors (per-triangle)
        if self.triangle_colors.is_none() && other.triangle_colors.is_some() {
            let existing_count = self.triangles.len().saturating_sub(other_tri_count);
            self.triangle_colors = Some(vec![[0.62, 0.65, 0.70, 1.0]; existing_count]);
        }
        match (&mut self.triangle_colors, &other.triangle_colors) {
            (Some(ref mut dest), Some(ref src)) => {
                dest.extend(src.iter().cloned());
            }
            (Some(ref mut dest), None) => {
                for _ in 0..other_tri_count {
                    dest.push([0.62, 0.65, 0.70, 1.0]);
                }
            }
            _ => {}
        }
        // Merge face IDs
        if self.triangle_face_ids.is_none() && other.triangle_face_ids.is_some() {
            let existing_count = self.triangles.len().saturating_sub(other_tri_count);
            self.triangle_face_ids = Some(vec![0; existing_count]);
        }
        match (&mut self.triangle_face_ids, &other.triangle_face_ids) {
            (Some(ref mut ids), Some(ref other_ids)) => {
                ids.extend(other_ids.iter().cloned());
            }
            (Some(ref mut ids), None) => {
                for _ in 0..other_tri_count {
                    ids.push(0);
                }
            }
            _ => {}
        }
    }

    /// session-57 cold diagnostic helper (only called under
    /// DRAPPER_SCAN_FACE_FOLDS): exact 2D overlap area of two triangles.
    /// Projects both onto the plane of the first triangle (basis: e1 of
    /// tri A, orthonormalized), clips B by A with Sutherland-Hodgman,
    /// returns the shoelace area of the intersection polygon.
    fn tri_overlap_area(
        a: (&draper_geometry::Point3d, &draper_geometry::Point3d, &draper_geometry::Point3d),
        b: (&draper_geometry::Point3d, &draper_geometry::Point3d, &draper_geometry::Point3d),
    ) -> Option<f64> {
        let (a0, a1, a2) = a;
        let (b0, b1, b2) = b;
        // Plane basis from triangle A.
        let e1 = (a1.x - a0.x, a1.y - a0.y, a1.z - a0.z);
        let e2 = (a2.x - a0.x, a2.y - a0.y, a2.z - a0.z);
        let n = (
            e1.1 * e2.2 - e1.2 * e2.1,
            e1.2 * e2.0 - e1.0 * e2.2,
            e1.0 * e2.1 - e1.1 * e2.0,
        );
        let nl = (n.0 * n.0 + n.1 * n.1 + n.2 * n.2).sqrt();
        if nl < 1e-15 {
            return None;
        }
        let n = (n.0 / nl, n.1 / nl, n.2 / nl);
        let ul = (e1.0 * e1.0 + e1.1 * e1.1 + e1.2 * e1.2).sqrt();
        if ul < 1e-15 {
            return None;
        }
        let u = (e1.0 / ul, e1.1 / ul, e1.2 / ul);
        let v = (
            n.1 * u.2 - n.2 * u.1,
            n.2 * u.0 - n.0 * u.2,
            n.0 * u.1 - n.1 * u.0,
        );
        let to2 = |p: &draper_geometry::Point3d| {
            let d = (p.x - a0.x, p.y - a0.y, p.z - a0.z);
            (d.0 * u.0 + d.1 * u.1 + d.2 * u.2, d.0 * v.0 + d.1 * v.1 + d.2 * v.2)
        };
        let pa = [to2(a0), to2(a1), to2(a2)];
        let pb = [to2(b0), to2(b1), to2(b2)];
        // Ensure the clip polygon (A) is CCW.
        let signed = (pa[1].0 - pa[0].0) * (pa[2].1 - pa[0].1)
            - (pa[1].1 - pa[0].1) * (pa[2].0 - pa[0].0);
        let clip: Vec<(f64, f64)> = if signed >= 0.0 {
            pa.to_vec()
        } else {
            pa.iter().rev().cloned().collect()
        };
        let mut subject: Vec<(f64, f64)> = pb.to_vec();
        // Sutherland-Hodgman clip of subject by each CCW edge of clip.
        for i in 0..3 {
            if subject.is_empty() {
                break;
            }
            let ca = clip[i];
            let cb = clip[(i + 1) % 3];
            let side = |p: &(f64, f64)| {
                (cb.0 - ca.0) * (p.1 - ca.1) - (cb.1 - ca.1) * (p.0 - ca.0)
            };
            let mut out: Vec<(f64, f64)> = Vec::with_capacity(subject.len() + 1);
            let n = subject.len();
            for j in 0..n {
                let cur = subject[j];
                let nxt = subject[(j + 1) % n];
                let sc = side(&cur);
                let sn = side(&nxt);
                if sc >= 0.0 {
                    out.push(cur);
                }
                if (sc > 0.0 && sn < 0.0) || (sc < 0.0 && sn > 0.0) {
                    let t = sc / (sc - sn);
                    out.push((cur.0 + t * (nxt.0 - cur.0), cur.1 + t * (nxt.1 - cur.1)));
                }
            }
            subject = out;
        }
        if subject.len() < 3 {
            return Some(0.0);
        }
        let mut area = 0.0;
        for i in 0..subject.len() {
            let j = (i + 1) % subject.len();
            area += subject[i].0 * subject[j].1 - subject[j].0 * subject[i].1;
        }
        Some(area.abs() * 0.5)
    }

    /// Merge another mesh into this one with vertex deduplication.
    ///
    /// This is the **topology-first** merge: when two faces share an edge,
    /// their boundary vertices have identical 3D coordinates (guaranteed by
    /// the `EdgeDiscretizationCache` with deterministic rounding). Instead of
    /// blindly appending all vertices with an offset (like `merge()`), this
    /// method reuses existing vertex indices for points that are already
    /// present in the accumulated mesh.
    ///
    /// # How it works
    ///
    /// 1. For each vertex in `other`, compute a `VertexKey` from its bit-exact
    ///    coordinates.
    /// 2. If the key exists in `dedup_map`, reuse the existing vertex index.
    /// 3. Otherwise, add the vertex and store its index in `dedup_map`.
    /// 4. Remap triangle indices from `other`'s local indices to the
    ///    (deduplicated) global indices.
    ///
    /// # Arguments
    ///
    /// * `other` — The per-face mesh to merge in.
    /// * `dedup_map` — A mutable vertex deduplication map that persists
    ///   across calls. Must be created once before the first call and reused
    ///   for all subsequent face merges in the same solid.
    ///
    /// # Why this matters
    ///
    /// Without deduplication, shared-edge vertices get different indices in
    /// the final mesh, producing boundary edges. The mesh is NOT watertight
    /// even though the edge cache guarantees bit-identical 3D coordinates.
    /// With deduplication, shared vertices get the same index, making the
    /// mesh watertight **by construction** — no post-hoc repair needed.
    pub fn merge_deduplicating(&mut self, other: &TriangleMesh, dedup_map: &mut VertexDedupMap) {
        // TEMPORARY DIAGNOSTIC (session-42): scan the incoming per-face
        // mesh for same-face fold-over pairs (shared usage-2 edge, dihedral
        // > 170°, apexes on the same side) BEFORE any merge effects. This
        // attributes folds to the face triangulation path that created them.
        if std::env::var("DRAPPER_SCAN_FACE_FOLDS").is_ok() && other.triangles.len() > 1 {
            let fid = other
                .triangle_face_ids
                .as_ref()
                .and_then(|ids| ids.first().copied())
                .unwrap_or(u64::MAX);
            // session-62 diagnostic: dump the FULL incoming per-face mesh
            // for a chosen face id at FULL precision (the FACE_OBJS dump
            // rounds to 6 decimals — useless for 1e-7 forensics).
            if let Ok(want) = std::env::var("DRAPPER_DUMP_MERGE_FID") {
                let want_all = want == "all";
                if want_all || want.parse::<u64>().map(|w| w == fid).unwrap_or(false) {
                    use std::sync::atomic::{AtomicUsize, Ordering};
                    static MF_N: AtomicUsize = AtomicUsize::new(0);
                    let n = MF_N.fetch_add(1, Ordering::SeqCst);
                    let path = format!("/tmp/mergefid_{}_p{}.tsv", fid, n);
                    let mut out = String::with_capacity(1 << 16);
                    for (i, p) in other.vertices.iter().enumerate() {
                        out.push_str(&format!(
                            "v\t{}\t{:.12e}\t{:.12e}\t{:.12e}\n",
                            i, p.x, p.y, p.z
                        ));
                    }
                    for (i, t) in other.triangles.iter().enumerate() {
                        out.push_str(&format!("t\t{}\t{}\t{}\t{}\n", i, t[0], t[1], t[2]));
                    }
                    let _ = std::fs::write(&path, out);
                    log::warn!(
                        "MERGE_FID_DUMP: fid={} verts={} tris={} → {}",
                        fid,
                        other.vertices.len(),
                        other.triangles.len(),
                        path
                    );
                }
            }
            let mut edge_use: std::collections::HashMap<(u32, u32), usize> =
                std::collections::HashMap::new();
            for tri in &other.triangles {
                for k in 0..3 {
                    let a = tri[k].min(tri[(k + 1) % 3]);
                    let b = tri[k].max(tri[(k + 1) % 3]);
                    *edge_use.entry((a, b)).or_insert(0) += 1;
                }
            }
            let mut folds = 0usize;
            // session-57: split the >170° count into REAL same-side
            // overlaps (FOLD-OVER) vs proper flat fans (INVERTED) and
            // measure the 2D overlap area of every same-side pair —
            // the s56 "folds" number conflated both, leaving the
            // "residual root is in per-face triangulations" attribution
            // untested.
            let mut foldover = 0usize;
            let mut inverted = 0usize;
            let mut ov_total = 0.0f64;
            let mut ov_max = 0.0f64;
            let mut first: Option<String> = None;
            for ((&(a, b), &u)) in edge_use.iter() {
                if u != 2 {
                    continue;
                }
                // find the two triangles and their apexes
                let mut owners: Vec<(usize, u32)> = Vec::new();
                for (ti, tri) in other.triangles.iter().enumerate() {
                    let mut has_a = false;
                    let mut has_b = false;
                    let mut apex = u32::MAX;
                    for &v in tri {
                        if v == a { has_a = true } else if v == b { has_b = true } else { apex = v; }
                    }
                    if has_a && has_b {
                        owners.push((ti, apex));
                        if owners.len() == 2 { break; }
                    }
                }
                if owners.len() != 2 { continue; }
                let (t0, ap0) = owners[0];
                let (t1, ap1) = owners[1];
                let p = |vi: u32| other.vertices[vi as usize];
                let (pa, pb, p0, p1) = (p(a), p(b), p(ap0), p(ap1));
                let nrm = |x: &draper_geometry::Point3d,
                           y: &draper_geometry::Point3d,
                           z: &draper_geometry::Point3d| {
                    let e1 = (y.x - x.x, y.y - x.y, y.z - x.z);
                    let e2 = (z.x - x.x, z.y - x.y, z.z - x.z);
                    let n = (e1.1 * e2.2 - e1.2 * e2.1, e1.2 * e2.0 - e1.0 * e2.2, e1.0 * e2.1 - e1.1 * e2.0);
                    let l = (n.0 * n.0 + n.1 * n.1 + n.2 * n.2).sqrt();
                    if l > 1e-15 { Some((n.0 / l, n.1 / l, n.2 / l)) } else { None }
                };
                let (n0, n1) = (nrm(&pa, &pb, &p0), nrm(&pa, &pb, &p1));
                if let (Some(n0), Some(n1)) = (n0, n1) {
                    let cos = n0.0 * n1.0 + n0.1 * n1.1 + n0.2 * n1.2;
                    let ang = cos.clamp(-1.0, 1.0).acos().to_degrees();
                    // apex same-side test against the shared edge line
                    let e = (pb.x - pa.x, pb.y - pa.y, pb.z - pa.z);
                    let side = |q: &draper_geometry::Point3d| {
                        let d = (q.x - pa.x, q.y - pa.y, q.z - pa.z);
                        (e.1 * d.2 - e.2 * d.1, e.2 * d.0 - e.0 * d.2, e.0 * d.1 - e.1 * d.0)
                    };
                    let s0 = side(&p0);
                    let s1 = side(&p1);
                    let sdot = s0.0 * s1.0 + s0.1 * s1.1 + s0.2 * s1.2;
                    let same_side = sdot > 0.0;
                    // session-57 CONVENTION FIX: in this same-edge-direction
                    // parametrization n0 == s0 and n1 == s1, so ang>170°
                    // (anti-parallel normals) means OPPOSITE apexes — the
                    // proper-flat-fan case. REAL same-side overlaps have
                    // PARALLEL normals (ang≈0°) and were NEVER counted by
                    // the old `ang > 170` gate: the FOLD-OVER branch was
                    // dead code. The direct same-side test (sdot > 0) is
                    // the correct overlap detector.
                    if same_side {
                        folds += 1;
                        foldover += 1;
                        let t0v = other.triangles[t0];
                        let t1v = other.triangles[t1];
                        let (qa0, qa1, qa2) = (p(t0v[0]), p(t0v[1]), p(t0v[2]));
                        let (qb0, qb1, qb2) = (p(t1v[0]), p(t1v[1]), p(t1v[2]));
                        if let Some(area) =
                            Self::tri_overlap_area((&qa0, &qa1, &qa2), (&qb0, &qb1, &qb2))
                        {
                            ov_total += area;
                            if area > ov_max {
                                ov_max = area;
                            }
                        }
                        if first.is_none() {
                            first = Some(format!(
                                "FOLD-OVER: edge ({:.4},{:.4},{:.4})-({:.4},{:.4},{:.4}) apexes ({:.4},{:.4},{:.4})/({:.4},{:.4},{:.4}) ang={:.1}",
                                pa.x, pa.y, pa.z, pb.x, pb.y, pb.z,
                                p0.x, p0.y, p0.z, p1.x, p1.y, p1.z, ang
                            ));
                        }
                    } else if ang > 170.0 {
                        folds += 1;
                        inverted += 1;
                        if first.is_none() {
                            first = Some(format!(
                                "FLAT-FAN: edge ({:.4},{:.4},{:.4})-({:.4},{:.4},{:.4}) apexes ({:.4},{:.4},{:.4})/({:.4},{:.4},{:.4}) ang={:.1}",
                                pa.x, pa.y, pa.z, pb.x, pb.y, pb.z,
                                p0.x, p0.y, p0.z, p1.x, p1.y, p1.z, ang
                            ));
                        }
                    }
                }
            }
            if folds > 0 {
                eprintln!(
                    "FACEFOLD: face_id={} tris={} folds={} [FO={} ovTot={:.3e} ovMax={:.3e} | INV={}] | {}",
                    fid,
                    other.triangles.len(),
                    folds,
                    foldover,
                    ov_total,
                    ov_max,
                    inverted,
                    first.unwrap_or_default()
                );
                // session-57: dump the pre-merge per-face mesh when it has
                // real same-side overlaps, for offline localization (seam?
                // chain region? lattice-wide?).
                if foldover > 0 {
                    if let Ok(dir) = std::env::var("DRAPPER_DUMP_DIRTY_FACES") {
                        let _ = std::fs::create_dir_all(&dir);
                        let path = format!("{}/face_{}_fo{}.obj", dir, fid, foldover);
                        let mut obj = String::with_capacity(1 << 16);
                        for v in &other.vertices {
                            obj.push_str(&format!(
                                "v {:.9} {:.9} {:.9}\n",
                                v.x, v.y, v.z
                            ));
                        }
                        for t in &other.triangles {
                            obj.push_str(&format!(
                                "f {} {} {}\n",
                                t[0] + 1,
                                t[1] + 1,
                                t[2] + 1
                            ));
                        }
                        let _ = std::fs::write(&path, obj);
                    }
                }
            }
        }

        // Save pre-merge counts for correct normals/triangle-attribute sizing
        let old_vertex_count = self.vertices.len();
        let _old_triangle_count = self.triangles.len();

        // session-56: face-aware tolerance-dedup guard (default OFF —
        // bit-identical default). When DRAPPER_MERGE_SAMEFACE_GUARD=1 and
        // the incoming mesh carries per-triangle face ids, the tolerance
        // path of VertexDedupMap refuses merges into vertices that the
        // SAME face already uses (beyond the FP-drift exemption). This
        // stops the measured sub-tolerance lattice collapse (drill HM
        // f198–206: ~450 vertices/face welded into their own v-neighbors
        // at exactly the 6.98e-3 lattice step, 452 triangles/face dropped
        // at merge — the root cause of the family's baseline dirt and the
        // layout-independent complement-fill dirt). Bit-exact reuse and
        // cross-face near-miss welds are unchanged.
        let sameface_guard =
            std::env::var("DRAPPER_MERGE_SAMEFACE_GUARD").as_deref() == Ok("1");
        let incoming_fid = other
            .triangle_face_ids
            .as_ref()
            .and_then(|ids| ids.first().copied())
            .unwrap_or(u64::MAX);
        let face_aware = sameface_guard && incoming_fid != u64::MAX;

        // Build index remapping: other's local vertex index → global index
        let mut index_map: Vec<u32> = Vec::with_capacity(other.vertices.len());
        let mut reuse_count = 0usize;
        let mut new_count = 0usize;

        // TEMPORARY DIAGNOSTIC (session-42): dump tolerance welds (env
        // checked ONCE per merge call — the per-vertex loop stays clean).
        let dump_tol_welds = std::env::var("DRAPPER_DUMP_WELDS").is_ok();

        // session-62: FLIP GUARD (env DRAPPER_MERGE_FLIP_GUARD, tri-state
        // since s125). The tolerance path may weld an incoming vertex V
        // into an existing vertex E up to merge_tol away. When a triangle
        // of the incoming mesh using V is THIN (height below the weld
        // distance), the replacement V→E lands the apex on the far side
        // of the opposite edge and the triangle's normal FLIPS — measured
        // (session-62, drill_top GEAR): merge_tol 15.3e-3 exceeds the
        // 9.03e-3 ring sampling step, the weld v63→v62 flips the hair
        // (144,63,145) (height 5.6e-5) into (144,62,145) → 18 same-face
        // FOLD-OVER pairs surviving to the final mesh as the (1,1)/(12,12)
        // families. Harmless welds (shift along a dense arc, e.g. cone
        // faces f3..f8 with a 7.09e-3 step: every triangle keeps its
        // normal sign) are allowed through — refusing them (the
        // edge/self guards v2/v3) opened holes instead (GEAR 49→340/293).
        // The guard refuses a tolerance weld iff replacing V's position
        // with E's position changes the signed-normal orientation of ANY
        // incoming triangle that uses V. Bit-exact reuse is untouched.
        //
        // s125 SCOPE TRI-STATE:
        //   unset       → RIBBON scope, ON (the s125 default: refuse
        //                 self flip-welds only when the converter marked
        //                 the incoming face as a ribbon-chain face — see
        //                 parametric_domain::set_ribbon_merge_guard)
        //   "ribbon"    → same as unset (explicit)
        //   "1"         → ALL faces (the s62 broad A/B leg)
        //   "0"         → OFF (kill-switch, bit-identical pre-s125)
        // The ribbon scope exists because the broad guard is NOT a net
        // win on Vulcan: it kills the #10220 ribbon-coil manufactured
        // folds (4 REAL) but SURFACES 5 new REAL needle pairs on the
        // #10203 thin crescents, where the same welds drop needle
        // triangles as same-face duplicates (cleanup). Net 10→10. The
        // ribbon scope keeps the crescent cleanup path untouched.
        let flip_guard_all_faces =
            std::env::var("DRAPPER_MERGE_FLIP_GUARD").as_deref() == Ok("1");
        let flip_guard_off =
            std::env::var("DRAPPER_MERGE_FLIP_GUARD").as_deref() == Ok("0");
        let flip_guard = !flip_guard_off;
        let flip_guard_ribbon_only = !flip_guard_all_faces;
        // session-62 v4 refinement: apply the flip refusal ONLY to SELF
        // welds (E added by this same merge call). Cross-face tolerance
        // welds (seam chains into earlier faces) MUST stay: refusing them
        // opens boundary holes (measured: full-scope flip guard → GEAR
        // 620 pairs vs 49 baseline).
        let merge_start_vertices = self.vertices.len();
        // local vertex index → triangles using it (for the flip check)
        let mut vert_tris: std::collections::HashMap<u32, Vec<usize>> =
            std::collections::HashMap::new();
        if flip_guard {
            for (ti, tri) in other.triangles.iter().enumerate() {
                vert_tris.entry(tri[0]).or_default().push(ti);
                vert_tris.entry(tri[1]).or_default().push(ti);
                vert_tris.entry(tri[2]).or_default().push(ti);
            }
        }
        let mut flip_guard_refusals = 0usize;

        // s146-п.1 EXACT-PRIORITY GUARD — OPT-IN (env
        // DRAPPER_MERGE_EXACT_PRIORITY=1; unset / "0" = bit-identical
        // legacy — the s132 «measured and defaulted off» pattern:
        // the rule also refuses structurally identical pairs inside the
        // drill/HM chamfer-ring and Vulcan lattices the frozen baselines
        // are built on — measured collateral: drill 96407/3094 →
        // 98598/3651, Vulcan 309062/10196 → 309590/10373, Spit +18 tris,
        // compr +80 tris. The trans screw-hinge class it closes:
        // @0.50 1373→875 (−498), @0.25 249→201 (−48), default BIT-EXACT
        // 401413/762. Enabling by default requires separating the ring
        // classes first (candidate s147+).
        //
        // Root (measured on trans @LOD 0.50, MHCS screws, 21 bnd/screw):
        // two EDGE chains of ONE face meet at a hinge vertex under a
        // sharp angle (arc #57783 in plane z=−1.5, 0.0237 step; circle
        // #57858 in plane x=−1.0, 0.0709 step). At this LOD the chain
        // steps put the circle's 2nd point 0.0032 from the arc's 3rd
        // point — BELOW the merge tolerance (4.33e-3) — so the
        // tolerance path welds ACROSS the two chains even though the
        // face itself carries the arc point bit-exactly. Every wedge
        // triangle between the chains degenerates (two local indices
        // map to one global vertex), merge drops them («4 of 112
        // triangles lost»), the rim loses second users → 24 drops per
        // screw → cross-face fold-flap cleanup finishes the job → 21
        // bnd. At default LOD the chain steps differ and the pairs stay
        // outside the tolerance — which is why the debt showed up only
        // at LOD 0.50 («chain-density» family).
        //
        // RULE (surgical, exact-identity precedence): a TOLERANCE hit
        // into an existing vertex E is REFUSED when ALL of:
        //   1. E was created by a PREVIOUS face's merge call
        //      (existing_idx < merge_start_vertices — a CROSS-FACE
        //      rim weld; SELF welds into vertices this same call added
        //      are the session-56 sub-tolerance lattice collapse that
        //      the frozen drill/HM baselines are built on — untouched);
        //   2. the incoming face itself contains a DIFFERENT local
        //      vertex matching E BIT-EXACTLY (that vertex claims E
        //      through the bit-exact path — the edge-cache identity
        //      contract);
        //   3. the two local vertices share an incoming triangle — the
        //      exact predictor of the degenerate-duplicate drop (that
        //      triangle would map both indices to E).
        // Measured root (trans @LOD 0.50, MHCS screws, 21 bnd/screw):
        // two EDGE chains of ONE face meet at a hinge under a sharp
        // angle; at some LODs the chain steps put the circle's 2nd point
        // 0.0032 from the arc's 3rd point — below the merge tolerance
        // — so the tolerance path welds ACROSS the chains even though
        // the incoming face carries the arc point bit-exactly; wedge
        // triangles degenerate, merge drops them («4 of 112 triangles
        // lost»), the shared rim loses second users → 24 drops per
        // screw → flap cleanup finishes → 21 bnd (the «chain-density
        // debt» only at LODs where the steps collide). The refused
        // point becomes its own global vertex, the wedge triangles
        // stay non-degenerate, no drops, no orphan rims. Bit-exact
        // reuse untouched; cross-face near-miss welds without a
        // bit-exact claim untouched (the legitimate FP-drift seam
        // case the tolerance path exists for); sub-1e-9 drift keeps
        // welding. The session-56 same-face guard refuses ALL
        // same-face tolerance hits and regressed the corpus
        // (trans @0.50 1373→1483); this guard refuses only
        // cross-face hits colliding with the face's OWN bit-exact
        // claim inside a shared triangle.
        // s146/s147 EXACT-PRIORITY GUARD — mode selection:
        //   DRAPPER_MERGE_EXACT_PRIORITY=0  → fully OFF (bit-identical
        //     legacy, the s145 frozen baseline path);
        //   DRAPPER_MERGE_EXACT_PRIORITY=1  → the s146 rule verbatim
        //     (forensics/legacy opt-in);
        //   unset (DEFAULT)                → the s147 RING-SEPARATED rule
        //     — the s146 hinge refusal narrowed by two measured class
        //     separators so it can run by default (the s147 promotion).
        //
        // s147 ROOT (measured on the full opt-in collateral census:
        // drill 2040 pairs / Vulcan 371 / compr 59 / Spit 9 vs the
        // KEEP class trans 60+2 — see s147-п.1a):
        // the s146 conditions fire on TWO structurally different
        // families and only one of them is debt.
        //
        // (A) LATTICE/RING family (drill annuli r=0.630 tol-hitting
        //     the parallel rim r=0.645; Vulcan bands with
        //     step_i/tol≈1.06; compr tracking curves; Spit micro-drift
        //     duplicates): the conflict REPEATS along vi's own chain —
        //     vi's chain neighbours tolerance-weld into the same
        //     partner structure (the «rings are welded in a cascade
        //     along the whole length» of the s146 worklog), or the
        //     chain density sits far from the hinge band. These welds
        //     ARE the frozen lattice baselines (the session-56
        //     cooperative collapse) — refusing them is pure collateral
        //     (s146: drill +2191/+557, Vulcan +528/+177, Spit +18/+2,
        //     compr +80/+0). SUPPRESS.
        // (B) HINGE family (trans screws @LOD 0.50/0.25: the circle
        //     chain meets the shared arc chain transversally at the
        //     rim hinge; vi's chain neighbours weld EXACTLY (the
        //     circle points 336/337) — vi is the isolated
        //     missing-identity point; chain density step_i/tol
        //     ∈ [4.73, 6.31] on every measured pair): the weld
        //     collapses the wedge fan into the partner chain, the
        //     surviving fan folds double-cover the partner face,
        //     flap-cleanup removes them, the shared rim loses its
        //     second users → 24 merge drops → 21 bnd per screw.
        //     REFUSE. Measured: @0.50 1373→875 (−498), @0.25
        //     249→201 (−48), default bit-exact.
        //
        // The three s147 separators (measured gaps, no value inside
        // them on the whole 2.5k-pair census):
        //   (5) CHAIN-CASCADE: among the 6 nearest incoming points
        //       beyond vi's tolerance ball, at least one cross-face
        //       TOLERANCE weld → the conflict is chain-wide →
        //       suppress. (drill rings/compr f2/f21/Spit f23 measured
        //       cascade-positive; ALL trans pairs cascade-negative.)
        //   (6) CHAIN-DENSITY BAND: 3.5 < step_i/tol < 6.8 → refuse.
        //       trans measured [4.73, 6.31]; every non-cascade
        //       collateral pair measured ≤1.5 or ≥7.43 (compr 1.10,
        //       Spit f51 1.51, Spit f24 7.43, f14 8.03, f57 165,
        //       f70 90; Vulcan max in-band count ZERO, p90 1.84).
        //   (7) WEDGE-GAP: d/step_i < 0.20 → refuse. trans measured
        //       [0.090, 0.172]; the one in-band cascade-negative drill
        //       stray (f48: benign wedge, refusing it = +2 tris,
        //       bnd unchanged) measured 0.243; compr f11 0.65,
        //       f13 0.26, Spit f51 0.62. Physical reading: the hinge
        //       gap must be a small fraction of the chain step (two
        //       chains nearly TOUCHING — the T-junction family), not
        //       a parallel-chain offset of a quarter of the step.
        let exact_priority_env =
            std::env::var("DRAPPER_MERGE_EXACT_PRIORITY").unwrap_or_default();
        let exact_priority_s146 = exact_priority_env == "1";
        let exact_priority_off = exact_priority_env == "0";
        let exact_priority_s147 = !exact_priority_s146 && !exact_priority_off;
        let exact_priority_on = exact_priority_s146 || exact_priority_s147;
        // bit-exact local vertex index of the incoming face (built once,
        // lazily — O(V) per merge call worst case, same order as the
        // flip-guard's vert_tris).
        //
        // (4) HINGE-EXCLUSIVITY: vi's merge-tolerance ball contains
        // EXACTLY ONE other incoming point — vj. The screw hinge
        // collision is a chance meeting of two well-separated chains
        // (circle step 0.071, arc step 0.0237, tol 4.33e-3): each of
        // vi's own chain neighbours and every other arc point sit
        // OUTSIDE the tolerance ball, so vi is tol-close to vj alone.
        // The drill/HM chamfer-ring lattices are PARALLEL chains
        // (concentric rings at sub-tolerance spacing): a lattice vi is
        // tol-close to SEVERAL points of the neighbouring chain, so
        // the count distinguishes the classes without any arbitrary
        // threshold — measured on both corpus legs.
        let mut exact_priority_candidates: std::collections::HashSet<u32> =
            std::collections::HashSet::new();
        let mut incoming_exact: std::collections::HashMap<VertexKey, u32> =
            std::collections::HashMap::new();
        let mut exact_priority_refusals = 0usize;
        // s147-п.1a: extended per-pair diagnostics (env-gated, zero cost
        // when unset) — the exact geometry of every refusal candidate:
        // d(vi,E) vs merge tolerance, the chain steps on both sides of
        // the pair (nearest incoming point beyond the tolerance ball),
        // and both point coordinates at full FP precision. Built to
        // attribute the drill/Vulcan/Spit/compr collateral classes of
        // the s146 guard and design the ring/hinge discriminator.
        let dump_exact_pairs =
            std::env::var("DRAPPER_DUMP_EXACT_PAIRS").is_ok();
        if exact_priority_on && !other.vertices.is_empty() {
            let mut incoming_exact_built = false;
            for (vi, vertex) in other.vertices.iter().enumerate() {
                let vi = vi as u32;
                let lookup_probe = if face_aware {
                    dedup_map.get_face_aware(vertex, incoming_fid)
                } else {
                    dedup_map.get(vertex)
                };
                let Some(existing_idx) = lookup_probe else { continue };
                if !dedup_map.last_get_was_tolerance() {
                    continue;
                }
                // cross-face rim weld only (self welds = the legacy
                // sub-tolerance lattice collapse, untouched)
                if (existing_idx as usize) >= merge_start_vertices {
                    continue;
                }
                let e = self.vertices[existing_idx as usize];
                let d = ((vertex.x - e.x).powi(2)
                    + (vertex.y - e.y).powi(2)
                    + (vertex.z - e.z).powi(2))
                    .sqrt();
                // sub-1e-9 drift = the same point (FP noise), keep welding
                if d <= 1e-9 {
                    continue;
                }
                if !incoming_exact_built {
                    for (vj, pv) in other.vertices.iter().enumerate() {
                        incoming_exact
                            .entry(VertexKey::from_point(pv))
                            .or_insert(vj as u32);
                    }
                    incoming_exact_built = true;
                }
                let Some(&vj) = incoming_exact.get(&VertexKey::from_point(&e)) else {
                    continue;
                };
                if vj == vi {
                    continue;
                }
                // (3) shared incoming triangle — the degenerate-drop
                // predictor
                let shares_triangle = other.triangles.iter().any(|t| {
                    (t[0] == vi || t[1] == vi || t[2] == vi)
                        && (t[0] == vj || t[1] == vj || t[2] == vj)
                });
                if !shares_triangle {
                    continue;
                }
                // (4) hinge-exclusivity: vi's tolerance ball must hold
                // exactly one incoming point — vj. Count every vertex
                // of the incoming face within merge_tol of vi.
                let tol = dedup_map.tolerance();
                let vj_pos = other.vertices[vj as usize];
                let mut ball_count = 0usize;
                // s147-п.1a: the same sweep also tracks both chain
                // steps — the nearest incoming point BEYOND the ball
                // for vi (own chain) and for vj (partner chain), the
                // local geometry the ring/hinge discriminator needs.
                let mut vi_step = f64::INFINITY;
                let mut vj_step = f64::INFINITY;
                let mut six_d = [f64::INFINITY; 6];
                let mut six_idx = [u32::MAX; 6];
                for (qi, q) in other.vertices.iter().enumerate() {
                    let dq = ((vertex.x - q.x).powi(2)
                        + (vertex.y - q.y).powi(2)
                        + (vertex.z - q.z).powi(2))
                        .sqrt();
                    if dq <= tol && dq > 0.0 {
                        ball_count += 1;
                    } else if dq > tol && dq < vi_step {
                        vi_step = dq;
                    }
                    // top-6 nearest beyond the ball (insertion sort into
                    // fixed slots; vi itself never enters: d(vi,vi)=0)
                    if dq > tol && dq < six_d[5] {
                        let mut k = 5usize;
                        while k > 0 && six_d[k - 1] > dq {
                            k -= 1;
                        }
                        let mut j = 5usize;
                        while j > k {
                            six_d[j] = six_d[j - 1];
                            six_idx[j] = six_idx[j - 1];
                            j -= 1;
                        }
                        six_d[k] = dq;
                        six_idx[k] = qi as u32;
                    }
                    let dqj = ((vj_pos.x - q.x).powi(2)
                        + (vj_pos.y - q.y).powi(2)
                        + (vj_pos.z - q.z).powi(2))
                        .sqrt();
                    if dqj > tol && dqj < vj_step {
                        vj_step = dqj;
                    }
                }
                if ball_count == 1 {
                    // s147 separators (5)+(6)+(7) — applied only in the
                    // DEFAULT (s147) mode; the =1 opt-in keeps the raw
                    // s146 rule verbatim (forensics).
                    let density = if tol > 0.0 {
                        vi_step / tol
                    } else {
                        f64::INFINITY
                    };
                    let gap_ratio = if vi_step > 0.0 {
                        d / vi_step
                    } else {
                        f64::INFINITY
                    };
                    let in_band = density > 3.5 && density < 6.8 && gap_ratio < 0.20;
                    let mut cascade_hits = 0usize;
                    if exact_priority_s147 && in_band {
                        for &qi in six_idx.iter() {
                            if qi == u32::MAX {
                                break;
                            }
                            let q = &other.vertices[qi as usize];
                            let probe = if face_aware {
                                dedup_map.get_face_aware(q, incoming_fid)
                            } else {
                                dedup_map.get(q)
                            };
                            if let Some(idx) = probe {
                                if dedup_map.last_get_was_tolerance()
                                    && (idx as usize) < merge_start_vertices
                                {
                                    cascade_hits += 1;
                                    break;
                                }
                            }
                        }
                    }
                    let refused = if exact_priority_s147 {
                        in_band && cascade_hits == 0
                    } else {
                        true
                    };
                    if refused {
                        exact_priority_candidates.insert(vi);
                    }
                    if dump_exact_pairs {
                        eprintln!(
                            "EXACTPAIR fid={} vi={} vj={} E={} d={:.9e} tol={:.9e} ratio={:.4} step_i={:.9e} step_j={:.9e} density={:.4} gap={:.4} in_band={} cascade={} refused={} vi_p=({:.12},{:.12},{:.12}) vj_p=({:.12},{:.12},{:.12})",
                            incoming_fid,
                            vi,
                            vj,
                            existing_idx,
                            d,
                            tol,
                            d / tol,
                            vi_step,
                            vj_step,
                            density,
                            gap_ratio,
                            in_band as u8,
                            cascade_hits,
                            refused as u8,
                            vertex.x,
                            vertex.y,
                            vertex.z,
                            vj_pos.x,
                            vj_pos.y,
                            vj_pos.z
                        );
                    }
                }
            }
        }

        for (vi, vertex) in other.vertices.iter().enumerate() {
            let vi = vi as u32;
            let mut lookup = if face_aware {
                dedup_map.get_face_aware(vertex, incoming_fid)
            } else {
                dedup_map.get(vertex)
            };
            // s146 EXACT-PRIORITY refusal (candidates precomputed in pass 1)
            if exact_priority_candidates.contains(&vi) {
                lookup = None;
                exact_priority_refusals += 1;
                if std::env::var("DRAPPER_DUMP_EXACT_REFUSALS").is_ok() {
                    eprintln!(
                        "EXACTREFUSE fid={} v=({:.5},{:.5},{:.5})",
                        incoming_fid, vertex.x, vertex.y, vertex.z
                    );
                }
            }
            // Flip refusal: replacing V(vi) by E must not change the
            // orientation of any incoming triangle using vi.
            if let Some(existing_idx) = lookup {
                // optional per-face restriction (diagnostics): comma-list of
                // face ids to which the flip refusal applies.
                let guard_this_face = match std::env::var("DRAPPER_MERGE_FLIP_GUARD_FIDS") {
                    Ok(list) => list
                        .split(',')
                        .filter_map(|s| s.trim().parse::<u64>().ok())
                        .any(|f| f == incoming_fid),
                    Err(_) => true,
                };
                let ribbon_scoped = !flip_guard_ribbon_only
                    || crate::parametric_domain::ribbon_merge_guard_active();
                // s125 scope semantics: BOTH modes refuse SELF welds only
                // (E added by this merge call) — cross-face refusals opened
                // boundary holes on GEAR in the broad mode (s62: 620 pairs)
                // and REGRESSED the Spit junction zone in the ribbon mode
                // (s125 A/B: #31359 f(11,11)×4 + f(13,13)×2 resurfaced as
                // REAL when ribbon cross-face welds were refused — the
                // junction slide-on welds close the runout). The surviving
                // cross-face manufactured fold (Vulcan #10220 f28 FAT, late
                // point welded into the NEIGHBOR face's shared-rail slot,
                // disp 0.0176) stays a documented chronic.
                if flip_guard
                    && ribbon_scoped
                    && guard_this_face
                    && dedup_map.last_get_was_tolerance()
                    && (existing_idx as usize) >= merge_start_vertices
                {
                    let e = self.vertices[existing_idx as usize];
                    let mut flipped = false;
                    if let Some(tris_using) = vert_tris.get(&vi) {
                        for &ti in tris_using {
                            let tri = &other.triangles[ti];
                            // positions BEFORE: all local
                            let pa = other.vertices[tri[0] as usize];
                            let pb = other.vertices[tri[1] as usize];
                            let pc = other.vertices[tri[2] as usize];
                            // positions AFTER: vi replaced by E
                            let qa = if tri[0] == vi { e } else { pa };
                            let qb = if tri[1] == vi { e } else { pb };
                            let qc = if tri[2] == vi { e } else { pc };
                            let cross = |a: Point3d, b: Point3d, c: Point3d| {
                                let e1 = (b.x - a.x, b.y - a.y, b.z - a.z);
                                let e2 = (c.x - a.x, c.y - a.y, c.z - a.z);
                                (
                                    e1.1 * e2.2 - e1.2 * e2.1,
                                    e1.2 * e2.0 - e1.0 * e2.2,
                                    e1.0 * e2.1 - e1.1 * e2.0,
                                )
                            };
                            let n0 = cross(pa, pb, pc);
                            let n1 = cross(qa, qb, qc);
                            let dot = n0.0 * n1.0 + n0.1 * n1.1 + n0.2 * n1.2;
                            let l0 = (n0.0 * n0.0 + n0.1 * n0.1 + n0.2 * n0.2).sqrt();
                            let l1 = (n1.0 * n1.0 + n1.1 * n1.1 + n1.2 * n1.2).sqrt();
                            if l0 > 1e-30 && l1 > 1e-30 && dot < 0.0 {
                                flipped = true;
                                break;
                            }
                        }
                    }
                    if flipped {
                        flip_guard_refusals += 1;
                        lookup = None;
                    }
                }
            }
            // session-62 trace: per-vertex lookup result for a chosen fid
            if std::env::var("DRAPPER_TRACE_MERGE_FID")
                .ok()
                .and_then(|w| w.parse::<u64>().ok())
                .map(|w| w == incoming_fid)
                .unwrap_or(false)
            {
                let status = match &lookup {
                    Some(idx) if dedup_map.last_get_was_tolerance() => {
                        format!("TOL→{}", idx)
                    }
                    Some(idx) => format!("EXACT→{}", idx),
                    None => "NEW".to_string(),
                };
                eprintln!(
                    "MERGETRACE fid={} v=({:.12},{:.12},{:.12}) {}",
                    incoming_fid, vertex.x, vertex.y, vertex.z, status
                );
            }
            if let Some(existing_idx) = lookup {
                // TEMPORARY DIAGNOSTIC (session-42): dump tolerance welds
                if dump_tol_welds && dedup_map.last_get_was_tolerance() {
                    let q = self.vertices[existing_idx as usize];
                    let d = ((vertex.x - q.x).powi(2)
                        + (vertex.y - q.y).powi(2)
                        + (vertex.z - q.z).powi(2))
                    .sqrt();
                    eprintln!(
                        "TOLWELD[merge] ->{} d={:.6} p=({:.5},{:.5},{:.5}) q=({:.5},{:.5},{:.5})",
                        existing_idx, d, vertex.x, vertex.y, vertex.z, q.x, q.y, q.z
                    );
                }
                // Vertex already exists — reuse its index
                if face_aware {
                    dedup_map.record_face_use(existing_idx, incoming_fid);
                }
                index_map.push(existing_idx);
                reuse_count += 1;
            } else {
                // New vertex — add to mesh and record in dedup map
                let new_idx = self.vertices.len() as u32;
                self.vertices.push(*vertex);
                if face_aware {
                    dedup_map.insert_face(vertex, new_idx, incoming_fid);
                } else {
                    dedup_map.insert(vertex, new_idx);
                }
                index_map.push(new_idx);
                new_count += 1;
            }
        }
        if flip_guard_refusals > 0 {
            log::warn!(
                "MERGE_FLIP_GUARD: fid={} refused {} normal-flipping tolerance welds (of {} vertices)",
                incoming_fid, flip_guard_refusals, other.vertices.len()
            );
        }
        if exact_priority_refusals > 0 {
            log::info!(
                "MERGE_EXACT_PRIORITY: fid={} refused {} cross-chain tolerance welds colliding with the face's own bit-exact vertex claims (of {} vertices)",
                incoming_fid, exact_priority_refusals, other.vertices.len()
            );
        }

        // Add triangles with remapped indices, filtering out:
        // - Degenerate triangles (a==b or b==c or a==c) — they contribute
        //   phantom edges to the edge map.
        // - Duplicate triangles (same 3 vertex indices as an existing triangle,
        //   in any order) — they create non-manifold edges (count=3+).
        //
        // We track which source triangles are kept (via kept_src_indices) so
        // that the per-triangle attribute arrays (face_normals, triangle_colors,
        // triangle_face_ids) stay aligned with self.triangles.
        let mut became_degenerate = 0usize;
        let mut duplicate_count = 0usize;
        let mut cross_face_kept = 0usize;
        let mut kept_src_indices: Vec<usize> = Vec::with_capacity(other.triangles.len());
        {
            // Face-aware duplicate tracking: keyed by (sorted_indices → face_id).
            // Cross-face duplicates (same vertex indices, different face) are KEPT
            // because removing them creates visible holes in the 3D view
            // (e.g., Step#87 plane face, Step#78 cone face).  Only same-face
            // duplicates are removed.
            //
            // C5 follow-up #1 (industrial perf): the triangle-key map is
            // maintained INCREMENTALLY in the dedup map across merge calls
            // (rebuilding it from `self.triangles` on every call made the
            // whole merge loop O(faces × triangles) — ~26s on Vulcan solid
            // #0 with 1430 faces). The `tri_keys_sync_len` guard detects
            // external mutation of the target mesh (or a dedup map shared
            // with a different target) and falls back to a full rebuild,
            // preserving the previous behavior in every scenario.
            if dedup_map.tri_keys_sync_len != self.triangles.len() {
                dedup_map.tri_keys.clear();
                dedup_map.tri_keys.reserve(self.triangles.len());
                for (ti, tri) in self.triangles.iter().enumerate() {
                    let mut sorted = [tri[0], tri[1], tri[2]];
                    sorted.sort();
                    let fid = self.triangle_face_ids.as_ref()
                        .and_then(|ids| ids.get(ti).copied())
                        .unwrap_or(u64::MAX);
                    dedup_map.tri_keys.entry(sorted).or_insert(fid);
                }
            }
            let existing_tris = &mut dedup_map.tri_keys;
            // Get the face_id for other's triangles — per-face meshes set all
            // triangle_face_ids to the same value (the face's ID).
            let other_face_id = other.triangle_face_ids.as_ref()
                .and_then(|ids| ids.first().copied())
                .unwrap_or(u64::MAX);
            for (src_idx, tri) in other.triangles.iter().enumerate() {
                let a = index_map[tri[0] as usize];
                let b = index_map[tri[1] as usize];
                let c = index_map[tri[2] as usize];
                if a == b || b == c || a == c {
                    became_degenerate += 1;
                    if std::env::var("DRAPPER_DUMP_MERGE_DROPS").is_ok() {
                        let pp = |k: u32| {
                            let v = self.vertices[k as usize];
                            format!("v{}({:.5},{:.5},{:.5})", k, v.x, v.y, v.z)
                        };
                        eprintln!(
                            "[MERGE DROP degenerate] fid={} src={} mapped ({},{},{}) local ({},{},{}) A={} B={} C={}",
                            other_face_id,
                            src_idx,
                            a,
                            b,
                            c,
                            tri[0],
                            tri[1],
                            tri[2],
                            pp(a),
                            pp(b),
                            pp(c)
                        );
                    }
                    // s147-п.1a: the full local fan around a degenerate
                    // drop — every incoming triangle sharing a local
                    // vertex, with its mapped projection (env-gated).
                    // Built to measure which fan triangles survive the
                    // weld and which remnant edges lose their second
                    // user (the rim-tear mechanism of the s146 class).
                    if std::env::var("DRAPPER_DUMP_MERGE_FAN").is_ok() {
                        eprintln!(
                            "[MERGE FAN fid={} around src={} local ({},{},{})]",
                            other_face_id, src_idx, tri[0], tri[1], tri[2]
                        );
                        for (f_idx, f_tri) in other.triangles.iter().enumerate() {
                            if f_tri.iter().any(|lv| {
                                lv == &tri[0] || lv == &tri[1] || lv == &tri[2]
                            }) {
                                let fa = index_map[f_tri[0] as usize];
                                let fb = index_map[f_tri[1] as usize];
                                let fc = index_map[f_tri[2] as usize];
                                let degen = if fa == fb || fb == fc || fa == fc {
                                    " DEGEN"
                                } else {
                                    ""
                                };
                                eprintln!(
                                    "  FANTRI src={} local ({},{},{}) mapped ({},{},{}){}",
                                    f_idx, f_tri[0], f_tri[1], f_tri[2], fa, fb, fc, degen
                                );
                            }
                        }
                    }
                    continue;
                }
                // Face-aware duplicate check
                let mut sorted = [a, b, c];
                sorted.sort();
                if let Some(&existing_fid) = existing_tris.get(&sorted) {
                    if existing_fid == other_face_id {
                        // Same face: true duplicate, remove it
                        duplicate_count += 1;
                        continue;
                    } else {
                        // Different faces: cross-face duplicate.
                        //
                        // Two triangles with the same 3 vertex indices are
                        // geometrically the SAME triangle. Keeping both
                        // copies creates:
                        // - Non-manifold edges (3+ triangles per edge)
                        // - 180° dihedral angles (opposite winding normals)
                        //
                        // SKIP the new triangle — the existing one already
                        // covers that area. The "visible holes" concern
                        // (from the old comment) was caused by a different
                        // bug that has since been fixed.
                        cross_face_kept += 1;
                        if std::env::var("DRAPPER_DUMP_MERGE_DROPS").is_ok() {
                            let pp = |k: u32| {
                                let v = self.vertices[k as usize];
                                format!("v{}({:.5},{:.5},{:.5})", k, v.x, v.y, v.z)
                            };
                            eprintln!(
                                "[MERGE DROP cross-dup] fid={} src={} mapped ({},{},{}) local ({},{},{}) existing_fid={} A={} B={} C={}",
                                other_face_id,
                                src_idx,
                                a,
                                b,
                                c,
                                tri[0],
                                tri[1],
                                tri[2],
                                existing_fid,
                                pp(a),
                                pp(b),
                                pp(c)
                            );
                        }
                        continue;
                    }
                } else {
                    existing_tris.insert(sorted, other_face_id);
                }
                self.triangles.push([a, b, c]);
                kept_src_indices.push(src_idx);
            }
            dedup_map.tri_keys_sync_len = self.triangles.len();
        }
        if became_degenerate > 0 || duplicate_count > 0 || cross_face_kept > 0 {
            log::warn!(
                "MERGE_DEGEN: other has {} verts ({} new, {} reused), {} tris — {} degenerate, {} same-face dup skipped, {} cross-face dup skipped",
                other.vertices.len(), new_count, reuse_count, other.triangles.len(), became_degenerate, duplicate_count, cross_face_kept,
            );
        }

        // Handle vertex normals: when deduplicating, the first face's normal
        // wins for shared vertices. This is acceptable because normals are
        // later smoothed by `smooth_normals_adaptive` which computes proper
        // averaged normals across shared edges.
        //
        // When `other` lacks vertex normals, we derive them from the face
        // normals of the triangles in `other` (per-triangle normal assigned
        // to each vertex of that triangle). This avoids leaving vertices
        // with (0,0,1) defaults that cause incorrect smooth shading.
        match (&mut self.normals, &other.normals) {
            (Some(ref mut self_normals), Some(ref other_normals)) => {
                // For new vertices, add their normals. For reused vertices,
                // skip (keep the first face's normal).
                for (i, _vertex) in other.vertices.iter().enumerate() {
                    let global_idx = index_map[i] as usize;
                    // Only add normal if this is a new vertex
                    if global_idx >= self_normals.len() {
                        // Bounds check: other_normals might be shorter than
                        // other.vertices if a face mesh was built without
                        // calling add_vertex_normal for every add_vertex.
                        // Use a default normal in that case.
                        let n = other_normals.get(i).copied().unwrap_or([0.0, 0.0, 1.0]);
                        self_normals.push(n);
                    }
                }
            }
            (Some(ref mut self_normals), None) => {
                // `other` has no vertex normals — derive from face geometry.
                // Build a per-vertex normal by averaging face normals of
                // all triangles in `other` that reference that vertex.
                let mut vertex_face_normals: Vec<Vec<[f64; 3]>> = vec![Vec::new(); other.vertices.len()];
                for &src_idx in &kept_src_indices {
                    let tri = other.triangles[src_idx];
                    // Compute face normal from cross product
                    let v0 = other.vertices[tri[0] as usize];
                    let v1 = other.vertices[tri[1] as usize];
                    let v2 = other.vertices[tri[2] as usize];
                    let e1 = (v1.x - v0.x, v1.y - v0.y, v1.z - v0.z);
                    let e2 = (v2.x - v0.x, v2.y - v0.y, v2.z - v0.z);
                    let nx = e1.1 * e2.2 - e1.2 * e2.1;
                    let ny = e1.2 * e2.0 - e1.0 * e2.2;
                    let nz = e1.0 * e2.1 - e1.1 * e2.0;
                    let len = (nx * nx + ny * ny + nz * nz).sqrt();
                    let fn_normal = if len > 1e-15 {
                        [nx / len, ny / len, nz / len]
                    } else {
                        [0.0, 0.0, 1.0]
                    };
                    vertex_face_normals[tri[0] as usize].push(fn_normal);
                    vertex_face_normals[tri[1] as usize].push(fn_normal);
                    vertex_face_normals[tri[2] as usize].push(fn_normal);
                }
                for (i, _vertex) in other.vertices.iter().enumerate() {
                    let global_idx = index_map[i] as usize;
                    if global_idx >= self_normals.len() {
                        // Average face normals for this vertex
                        let fns = &vertex_face_normals[i];
                        let n = if fns.is_empty() {
                            [0.0, 0.0, 1.0]
                        } else {
                            let mut sum = [0.0_f64; 3];
                            for &f in fns {
                                sum[0] += f[0];
                                sum[1] += f[1];
                                sum[2] += f[2];
                            }
                            let len = (sum[0]*sum[0] + sum[1]*sum[1] + sum[2]*sum[2]).sqrt();
                            if len > 1e-15 {
                                [sum[0]/len, sum[1]/len, sum[2]/len]
                            } else {
                                [0.0, 0.0, 1.0]
                            }
                        };
                        self_normals.push(n);
                    }
                }
            }
            (None, Some(ref other_normals)) => {
                // Fill default normals for pre-existing vertices that don't
                // have normals yet, then add normals for new vertices.
                // Use old_vertex_count (saved before merge) to avoid underflow.
                // Derive normals from face geometry for pre-existing vertices.
                let mut combined: Vec<[f64; 3]> = Vec::with_capacity(self.vertices.len());
                // Compute per-vertex normals for existing mesh by averaging face normals
                let mut existing_vfn: Vec<Vec<[f64; 3]>> = vec![Vec::new(); old_vertex_count];
                for tri in &self.triangles {
                    let v0 = self.vertices[tri[0] as usize];
                    let v1 = self.vertices[tri[1] as usize];
                    let v2 = self.vertices[tri[2] as usize];
                    let e1 = (v1.x - v0.x, v1.y - v0.y, v1.z - v0.z);
                    let e2 = (v2.x - v0.x, v2.y - v0.y, v2.z - v0.z);
                    let nx = e1.1 * e2.2 - e1.2 * e2.1;
                    let ny = e1.2 * e2.0 - e1.0 * e2.2;
                    let nz = e1.0 * e2.1 - e1.1 * e2.0;
                    let len = (nx * nx + ny * ny + nz * nz).sqrt();
                    let fn_n = if len > 1e-15 { [nx/len, ny/len, nz/len] } else { [0.0, 0.0, 1.0] };
                    if (tri[0] as usize) < old_vertex_count { existing_vfn[tri[0] as usize].push(fn_n); }
                    if (tri[1] as usize) < old_vertex_count { existing_vfn[tri[1] as usize].push(fn_n); }
                    if (tri[2] as usize) < old_vertex_count { existing_vfn[tri[2] as usize].push(fn_n); }
                }
                for i in 0..old_vertex_count {
                    let fns = &existing_vfn[i];
                    if fns.is_empty() {
                        combined.push([0.0, 0.0, 1.0]);
                    } else {
                        let mut sum = [0.0_f64; 3];
                        for &f in fns { sum[0] += f[0]; sum[1] += f[1]; sum[2] += f[2]; }
                        let len = (sum[0]*sum[0] + sum[1]*sum[1] + sum[2]*sum[2]).sqrt();
                        if len > 1e-15 { combined.push([sum[0]/len, sum[1]/len, sum[2]/len]); }
                        else { combined.push([0.0, 0.0, 1.0]); }
                    }
                }
                for (i, _vertex) in other.vertices.iter().enumerate() {
                    let global_idx = index_map[i] as usize;
                    if global_idx >= combined.len() {
                        let n = other_normals.get(i).copied().unwrap_or([0.0, 0.0, 1.0]);
                        combined.push(n);
                    }
                }
                self.normals = Some(combined);
            }
            _ => {}
        }

        // Merge face normals (per-triangle, only for kept triangles).
        // We must keep face_normals.len() == triangles.len() after the merge.
        // Three cases:
        //   (None, Some) → seed self with defaults for pre-existing triangles,
        //                  then copy other's kept triangles.
        //   (Some, Some) → copy other's kept triangles.
        //   (Some, None) → push defaults for the new triangles from `other`
        //                  so the array stays in sync with self.triangles.
        //   (None, None) → nothing to do.
        let kept_len = kept_src_indices.len();
        if self.face_normals.is_none() && other.face_normals.is_some() {
            // Compute face normals for pre-existing triangles from geometry,
            // instead of using wrong (0,0,1) defaults.
            let existing_count = self.triangles.len().saturating_sub(kept_len);
            let mut init_normals = Vec::with_capacity(existing_count);
            for i in 0..existing_count {
                let tri = self.triangles[i];
                let v0 = self.vertices[tri[0] as usize];
                let v1 = self.vertices[tri[1] as usize];
                let v2 = self.vertices[tri[2] as usize];
                let e1 = (v1.x - v0.x, v1.y - v0.y, v1.z - v0.z);
                let e2 = (v2.x - v0.x, v2.y - v0.y, v2.z - v0.z);
                let nx = e1.1 * e2.2 - e1.2 * e2.1;
                let ny = e1.2 * e2.0 - e1.0 * e2.2;
                let nz = e1.0 * e2.1 - e1.1 * e2.0;
                let len = (nx * nx + ny * ny + nz * nz).sqrt();
                if len > 1e-15 {
                    init_normals.push([nx / len, ny / len, nz / len]);
                } else {
                    init_normals.push([0.0, 0.0, 1.0]);
                }
            }
            self.face_normals = Some(init_normals);
        } else if self.face_normals.is_none() && other.face_normals.is_none() && kept_len > 0 {
            // Both self and other lack face normals — compute from geometry
            // for ALL triangles (existing + newly-added).
            let total_count = self.triangles.len();
            let mut all_normals = Vec::with_capacity(total_count);
            for i in 0..total_count {
                let tri = self.triangles[i];
                let v0 = self.vertices[tri[0] as usize];
                let v1 = self.vertices[tri[1] as usize];
                let v2 = self.vertices[tri[2] as usize];
                let e1 = (v1.x - v0.x, v1.y - v0.y, v1.z - v0.z);
                let e2 = (v2.x - v0.x, v2.y - v0.y, v2.z - v0.z);
                let nx = e1.1 * e2.2 - e1.2 * e2.1;
                let ny = e1.2 * e2.0 - e1.0 * e2.2;
                let nz = e1.0 * e2.1 - e1.1 * e2.0;
                let len = (nx * nx + ny * ny + nz * nz).sqrt();
                if len > 1e-15 {
                    all_normals.push([nx / len, ny / len, nz / len]);
                } else {
                    all_normals.push([0.0, 0.0, 1.0]);
                }
            }
            self.face_normals = Some(all_normals);
        }
        match (&mut self.face_normals, &other.face_normals) {
            (Some(ref mut dest), Some(ref src)) => {
                for &src_idx in &kept_src_indices {
                    dest.push(src[src_idx]);
                }
            }
            (Some(ref mut dest), None) => {
                // `other` has no face normals — compute them from the
                // triangle geometry instead of using a wrong (0,0,1) default.
                // This is critical for correct lighting: structured grid
                // triangulation functions (cone tube, cylinder tube, etc.)
                // don't set face_normals, so the merge must derive them.
                for &src_idx in &kept_src_indices {
                    let tri = other.triangles[src_idx];
                    let v0 = other.vertices[tri[0] as usize];
                    let v1 = other.vertices[tri[1] as usize];
                    let v2 = other.vertices[tri[2] as usize];
                    let e1 = (v1.x - v0.x, v1.y - v0.y, v1.z - v0.z);
                    let e2 = (v2.x - v0.x, v2.y - v0.y, v2.z - v0.z);
                    let nx = e1.1 * e2.2 - e1.2 * e2.1;
                    let ny = e1.2 * e2.0 - e1.0 * e2.2;
                    let nz = e1.0 * e2.1 - e1.1 * e2.0;
                    let len = (nx * nx + ny * ny + nz * nz).sqrt();
                    if len > 1e-15 {
                        dest.push([nx / len, ny / len, nz / len]);
                    } else {
                        dest.push([0.0, 0.0, 1.0]);
                    }
                }
            }
            _ => {}
        }

        // Merge triangle colors (per-triangle, only for kept triangles)
        if self.triangle_colors.is_none() && other.triangle_colors.is_some() {
            let existing_count = self.triangles.len().saturating_sub(kept_len);
            self.triangle_colors = Some(vec![[0.62, 0.65, 0.70, 1.0]; existing_count]);
        }
        match (&mut self.triangle_colors, &other.triangle_colors) {
            (Some(ref mut dest), Some(ref src)) => {
                for &src_idx in &kept_src_indices {
                    dest.push(src[src_idx]);
                }
            }
            (Some(ref mut dest), None) => {
                for _ in 0..kept_len {
                    dest.push([0.62, 0.65, 0.70, 1.0]);
                }
            }
            _ => {}
        }

        // Merge face IDs (per-triangle, only for kept triangles)
        if self.triangle_face_ids.is_none() && other.triangle_face_ids.is_some() {
            let existing_count = self.triangles.len().saturating_sub(kept_len);
            self.triangle_face_ids = Some(vec![0; existing_count]);
        }
        match (&mut self.triangle_face_ids, &other.triangle_face_ids) {
            (Some(ref mut ids), Some(ref other_ids)) => {
                for &src_idx in &kept_src_indices {
                    ids.push(other_ids[src_idx]);
                }
            }
            (Some(ref mut ids), None) => {
                for _ in 0..kept_len {
                    ids.push(0);
                }
            }
            _ => {}
        }

        // TEMPORARY DIAGNOSTIC (session-42): after the merge call, scan the
        // accumulated mesh for fold pairs that involve at least one triangle
        // from THIS call, reporting whether the partner came from the same
        // per-face piece (SAME-PIECE) or an earlier piece (CROSS-PIECE).
        if std::env::var("DRAPPER_SCAN_MERGED_FOLDS").is_ok() {
            let base = _old_triangle_count;
            let mut edge_use: std::collections::HashMap<(u32, u32), Vec<usize>> =
                std::collections::HashMap::new();
            for (ti, tri) in self.triangles.iter().enumerate() {
                for k in 0..3 {
                    let a = tri[k].min(tri[(k + 1) % 3]);
                    let b = tri[k].max(tri[(k + 1) % 3]);
                    edge_use.entry((a, b)).or_default().push(ti);
                }
            }
            let mut reported = 0usize;
            let mut items: Vec<(&(u32, u32), &Vec<usize>)> = edge_use.iter().collect();
            items.sort_by_key(|(e, _)| **e);
            for ((_ea, _eb), owners) in items {
                if owners.len() != 2 {
                    continue;
                }
                let (t0, t1) = (owners[0], owners[1]);
                if t0 < base && t1 < base {
                    continue;
                }
                let tri0 = self.triangles[t0];
                let tri1 = self.triangles[t1];
                let mut shared: Vec<u32> = Vec::new();
                for &v in &tri0 {
                    if tri1.contains(&v) {
                        shared.push(v);
                    }
                }
                if shared.len() != 2 {
                    continue;
                }
                let (a, b) = (shared[0], shared[1]);
                let apex_of = |t: &[u32; 3]| -> u32 {
                    for &v in t {
                        if v != a && v != b {
                            return v;
                        }
                    }
                    u32::MAX
                };
                let (ap0, ap1) = (apex_of(&tri0), apex_of(&tri1));
                if ap0 == u32::MAX || ap1 == u32::MAX {
                    continue;
                }
                let p = |vi: u32| self.vertices[vi as usize];
                let (pa, pb, p0, p1) = (p(a), p(b), p(ap0), p(ap1));
                let nrm = |x: &draper_geometry::Point3d,
                           y: &draper_geometry::Point3d,
                           z: &draper_geometry::Point3d| {
                    let e1 = (y.x - x.x, y.y - x.y, y.z - x.z);
                    let e2 = (z.x - x.x, z.y - x.y, z.z - x.z);
                    let n = (e1.1 * e2.2 - e1.2 * e2.1, e1.2 * e2.0 - e1.0 * e2.2, e1.0 * e2.1 - e1.1 * e2.0);
                    let l = (n.0 * n.0 + n.1 * n.1 + n.2 * n.2).sqrt();
                    if l > 1e-15 { Some((n.0 / l, n.1 / l, n.2 / l)) } else { None }
                };
                let (n0, n1) = (nrm(&pa, &pb, &p0), nrm(&pa, &pb, &p1));
                if let (Some(n0), Some(n1)) = (n0, n1) {
                    let cos = n0.0 * n1.0 + n0.1 * n1.1 + n0.2 * n1.2;
                    let ang = cos.clamp(-1.0, 1.0).acos().to_degrees();
                    let e = (pb.x - pa.x, pb.y - pa.y, pb.z - pa.z);
                    let side = |q: &draper_geometry::Point3d| {
                        let d = (q.x - pa.x, q.y - pa.y, q.z - pa.z);
                        (e.1 * d.2 - e.2 * d.1, e.2 * d.0 - e.0 * d.2, e.0 * d.1 - e.1 * d.0)
                    };
                    let s0 = side(&p0);
                    let s1 = side(&p1);
                    let same_side = s0.0 * s1.0 + s0.1 * s1.1 + s0.2 * s1.2 > 0.0;
                    if ang > 170.0 && same_side {
                        let same_piece = t0 >= base && t1 >= base;
                        let fid_of = |ti: usize| {
                            self.triangle_face_ids
                                .as_ref()
                                .and_then(|ids| ids.get(ti).copied())
                                .unwrap_or(u64::MAX)
                        };
                        eprintln!(
                            "MERGEDFOLD: tris[{}]/[{}] face=({},{}) {} ang={:.1} edge ({:.4},{:.4},{:.4})-({:.4},{:.4},{:.4}) apexes ({:.4},{:.4},{:.4})/({:.4},{:.4},{:.4})",
                            t0, t1, fid_of(t0), fid_of(t1),
                            if same_piece { "SAME-PIECE" } else { "CROSS-PIECE" },
                            ang,
                            pa.x, pa.y, pa.z, pb.x, pb.y, pb.z,
                            p0.x, p0.y, p0.z, p1.x, p1.y, p1.z
                        );
                        reported += 1;
                        if reported > 12 {
                            break;
                        }
                    }
                }
            }
        }
    }

    /// Merge another mesh with a uniform color applied to all its triangles.
    pub fn merge_with_color(&mut self, other: &TriangleMesh, color: [f32; 4]) {
        let offset = self.vertices.len() as u32;
        self.vertices.extend(other.vertices.iter().cloned());
        for tri in &other.triangles {
            self.triangles.push([tri[0] + offset, tri[1] + offset, tri[2] + offset]);
        }
        if self.triangle_colors.is_none() {
            let existing_count = self.triangles.len() - other.triangles.len();
            self.triangle_colors = Some(vec![[0.62, 0.65, 0.70, 1.0]; existing_count]);
        }
        if let Some(ref mut colors) = self.triangle_colors {
            for _ in 0..other.triangles.len() {
                colors.push(color);
            }
        }
        // Merge vertex normals
        match (&mut self.normals, &other.normals) {
            (Some(ref mut self_normals), Some(ref other_normals)) => {
                self_normals.extend(other_normals.iter().cloned());
            }
            (None, Some(ref other_normals)) => {
                // Fill in default normals for existing vertices
                let mut combined = vec![[0.0, 0.0, 1.0]; self.vertices.len() - other.vertices.len()];
                combined.extend(other_normals.iter().cloned());
                self.normals = Some(combined);
            }
            _ => {}
        }
        // Merge face normals (per-triangle) — same three-case logic as merge()
        let other_tri_count = other.triangles.len();
        if self.face_normals.is_none() && other.face_normals.is_some() {
            let existing_count = self.triangles.len().saturating_sub(other_tri_count);
            self.face_normals = Some(vec![[0.0, 0.0, 1.0]; existing_count]);
        }
        match (&mut self.face_normals, &other.face_normals) {
            (Some(ref mut dest), Some(ref src)) => {
                dest.extend(src.iter().cloned());
            }
            (Some(ref mut dest), None) => {
                for _ in 0..other_tri_count {
                    dest.push([0.0, 0.0, 1.0]);
                }
            }
            _ => {}
        }
        // Merge face IDs
        if self.triangle_face_ids.is_none() && other.triangle_face_ids.is_some() {
            let existing_count = self.triangles.len().saturating_sub(other_tri_count);
            self.triangle_face_ids = Some(vec![0; existing_count]);
        }
        match (&mut self.triangle_face_ids, &other.triangle_face_ids) {
            (Some(ref mut ids), Some(ref other_ids)) => {
                ids.extend(other_ids.iter().cloned());
            }
            (Some(ref mut ids), None) => {
                for _ in 0..other_tri_count {
                    ids.push(0);
                }
            }
            _ => {}
        }
    }

    /// Snap boundary vertices to nearby vertices (shared or boundary).
    ///
    /// After merging face meshes with bit-exact deduplication, some vertices
    /// from different faces may be geometrically close but not bit-identical
    /// (because the STEP file uses different VERTEX_POINT entities for the
    /// same geometric boundary). This method finds such pairs and snaps the
    /// boundary vertex to the nearby vertex, effectively "welding" them
    /// together and reducing the number of boundary edges.
    ///
    /// # Algorithm
    /// 1. Build a spatial hash of ALL vertices
    /// 2. Find boundary edges (edges appearing in only one triangle)
    /// 3. For each boundary vertex, check if there's a nearby vertex
    ///    within `snap_tolerance`
    /// 4. If found, remap the boundary vertex to the nearby one
    ///
    /// Runs multiple iterations because snapping boundary vertices can
    /// create new shared vertices that enable further snapping.
    pub fn snap_boundary_vertices(&mut self, snap_tolerance: f64) -> usize {
        if snap_tolerance <= 0.0 || self.vertices.is_empty() || self.triangles.is_empty() {
            return 0;
        }

        // Diagnostic: count boundary vertices up front
        let mut edge_count_diag: HashMap<(u32, u32), u32> = HashMap::new();
        for tri in &self.triangles {
            if tri[0] == tri[1] || tri[1] == tri[2] || tri[0] == tri[2] {
                continue;
            }
            for k in 0..3 {
                let a = tri[k].min(tri[(k + 1) % 3]);
                let b = tri[k].max(tri[(k + 1) % 3]);
                *edge_count_diag.entry((a, b)).or_insert(0) += 1;
            }
        }
        let boundary_edges_diag = edge_count_diag.values().filter(|&&c| c == 1).count();
        let non_manifold_edges_diag = edge_count_diag.values().filter(|&&c| c >= 3).count();
        log::info!(
            "snap_boundary_vertices: tol={:.2e}, {} verts, {} tris, {} boundary edges, {} non-manifold edges",
            snap_tolerance, self.vertices.len(), self.triangles.len(),
            boundary_edges_diag, non_manifold_edges_diag,
        );

        let mut total_snapped = 0usize;
        // Iterate: each round may create new shared vertices that enable
        // further snapping in the next round.
        for iteration in 0..5 {
            let snapped = self.snap_boundary_vertices_once(snap_tolerance);
            total_snapped += snapped;
            log::debug!(
                "snap_boundary_vertices iteration {}: snapped {} vertices (total={})",
                iteration, snapped, total_snapped,
            );
            if snapped == 0 {
                break;
            }
            log::debug!("snap_boundary_vertices iteration {}: snapped {} vertices", iteration, snapped);
        }
        total_snapped
    }

    /// Single iteration of boundary vertex snapping.
    ///
    /// CRITICAL FIX: Only snap boundary→boundary or boundary→shared vertices.
    /// NEVER snap to interior (non-boundary, non-shared) vertices — that
    /// corrupts valid triangulations by collapsing interior structure.
    fn snap_boundary_vertices_once(&mut self, snap_tolerance: f64) -> usize {
        // Step 1: Count edge occurrences to find boundary vertices
        let mut edge_count: HashMap<(u32, u32), u32> = HashMap::new();
        for tri in &self.triangles {
            // Skip degenerate triangles — they contribute phantom edges
            if tri[0] == tri[1] || tri[1] == tri[2] || tri[0] == tri[2] {
                continue;
            }
            for k in 0..3 {
                let a = tri[k].min(tri[(k + 1) % 3]);
                let b = tri[k].max(tri[(k + 1) % 3]);
                *edge_count.entry((a, b)).or_insert(0) += 1;
            }
        }

        // Find vertices that are on boundary edges (count==1)
        let mut boundary_vertex_set: std::collections::HashSet<u32> = std::collections::HashSet::new();
        for (&(a, b), &count) in &edge_count {
            if count == 1 {
                boundary_vertex_set.insert(a);
                boundary_vertex_set.insert(b);
            }
        }

        if boundary_vertex_set.is_empty() {
            return 0;
        }

        // Count how many triangles each vertex appears in.
        // Vertices in 2+ triangles are "shared" (interior of an edge between faces).
        // Vertices in 1 triangle only are "leaf" boundary vertices (corners).
        let mut vert_tri_count = vec![0u32; self.vertices.len()];
        for tri in &self.triangles {
            // Skip degenerate triangles
            if tri[0] == tri[1] || tri[1] == tri[2] || tri[0] == tri[2] {
                continue;
            }
            for &v in tri {
                vert_tri_count[v as usize] += 1;
            }
        }

        // Step 2: Build spatial hash of BOUNDARY and SHARED vertices only.
        // We DO NOT include pure interior vertices (count >= 2 but not on
        // any boundary edge) as snap targets — that was the bug that
        // corrupted triangulations by snapping boundary vertices to
        // nearby interior vertices.
        //
        // Allowed snap targets:
        //   - Boundary vertices from OTHER faces (the desired case)
        //   - Shared vertices (interior edge junctions — count >= 2)
        // Disallowed snap targets:
        //   - Pure interior vertices that are not on any boundary edge
        let cell_size = snap_tolerance;
        let mut spatial: HashMap<(i64, i64, i64), Vec<(u32, Point3d)>> = HashMap::new();

        // Collect target candidates: boundary vertices + shared vertices
        for (idx, p) in self.vertices.iter().enumerate() {
            let is_boundary = boundary_vertex_set.contains(&(idx as u32));
            let is_shared = vert_tri_count[idx] >= 2;
            if is_boundary || is_shared {
                let cell = (
                    (p.x / cell_size).floor() as i64,
                    (p.y / cell_size).floor() as i64,
                    (p.z / cell_size).floor() as i64,
                );
                spatial.entry(cell).or_default().push((idx as u32, *p));
            }
        }

        // Step 3: For each boundary vertex, find nearby target vertices.
        // Prefer shared vertices (count >= 2) as targets, fall back to
        // other boundary vertices only if no shared vertex is in range.
        let mut remap: Vec<u32> = (0..self.vertices.len() as u32).collect();
        let mut snap_count = 0usize;
        let tol_sq = snap_tolerance * snap_tolerance;

        for &bv in boundary_vertex_set.iter() {
            let p = self.vertices[bv as usize];
            let cell = (
                (p.x / cell_size).floor() as i64,
                (p.y / cell_size).floor() as i64,
                (p.z / cell_size).floor() as i64,
            );

            let mut best_dist_sq_shared = tol_sq;
            let mut best_target_shared: Option<u32> = None;
            let mut best_dist_sq_boundary = tol_sq;
            let mut best_target_boundary: Option<u32> = None;

            // Check current cell and 26 neighbors
            for dx in -1i64..=1 {
                for dy in -1i64..=1 {
                    for dz in -1i64..=1 {
                        let neighbor = (cell.0 + dx, cell.1 + dy, cell.2 + dz);
                        if let Some(candidates) = spatial.get(&neighbor) {
                            for &(idx, ref vp) in candidates {
                                if idx == bv { continue; }
                                let ddx = p.x - vp.x;
                                let ddy = p.y - vp.y;
                                let ddz = p.z - vp.z;
                                let dist_sq = ddx * ddx + ddy * ddy + ddz * ddz;
                                if dist_sq >= tol_sq { continue; }
                                if vert_tri_count[idx as usize] >= 2 {
                                    // Shared vertex target
                                    if dist_sq < best_dist_sq_shared {
                                        best_dist_sq_shared = dist_sq;
                                        best_target_shared = Some(idx);
                                    }
                                } else {
                                    // Boundary-only target
                                    if dist_sq < best_dist_sq_boundary {
                                        best_dist_sq_boundary = dist_sq;
                                        best_target_boundary = Some(idx);
                                    }
                                }
                            }
                        }
                    }
                }
            }

            // Prefer shared target; fall back to boundary target
            let target = best_target_shared.or(best_target_boundary);
            if let Some(target) = target {
                remap[bv as usize] = target;
                snap_count += 1;
            }
        }

        // Step 4: Apply remapping to all triangles
        //
        // NOTE: We do NOT pre-check for degenerate triangles here.
        // Aggressive snapping (snapping all near-miss boundary vertices)
        // produces more watertight results than conservative snapping,
        // even though some triangles become degenerate. The degenerate
        // triangles are filtered out by `filter_degenerate_triangles`
        // in the converter after snapping completes.
        //
        // Pre-checking each remap for degeneration (the "smart snap"
        // approach) was too conservative — it skipped 98% of remaps,
        // leaving most boundary edges unwelded.
        if snap_count > 0 {
            // Resolve chains (if A→B and B→C, then A→C)
            for i in 0..remap.len() {
                let mut current = remap[i];
                let mut seen = std::collections::HashSet::new();
                while remap[current as usize] != current {
                    if !seen.insert(current) { break; } // cycle protection
                    current = remap[current as usize];
                }
                remap[i] = current;
            }

            // Apply remap and track which triangles become degenerate
            let mut degen_count = 0;
            for tri in &mut self.triangles {
                tri[0] = remap[tri[0] as usize];
                tri[1] = remap[tri[1] as usize];
                tri[2] = remap[tri[2] as usize];
                if tri[0] == tri[1] || tri[1] == tri[2] || tri[0] == tri[2] {
                    degen_count += 1;
                }
            }
            if degen_count > 0 {
                log::debug!(
                    "snap_boundary_vertices_once: {} triangles became degenerate after snapping {} vertices (will be filtered later)",
                    degen_count, snap_count,
                );
            }
        }

        snap_count
    }

    /// Ensure triangle_colors matches triangles length, filling with default color if needed.
    pub fn ensure_colors(&mut self, default: [f32; 4]) {
        if self.triangle_colors.is_none() {
            self.triangle_colors = Some(vec![default; self.triangles.len()]);
        } else if let Some(ref mut colors) = self.triangle_colors {
            while colors.len() < self.triangles.len() {
                colors.push(default);
            }
        }
    }

    /// Compute bounding box.
    pub fn bounding_box(&self) -> (Point3d, Point3d) {
        if self.vertices.is_empty() {
            return (Point3d::ORIGIN, Point3d::ORIGIN);
        }
        let mut min = self.vertices[0];
        let mut max = self.vertices[0];
        for v in &self.vertices[1..] {
            min.x = min.x.min(v.x);
            min.y = min.y.min(v.y);
            min.z = min.z.min(v.z);
            max.x = max.x.max(v.x);
            max.y = max.y.max(v.y);
            max.z = max.z.max(v.z);
        }
        (min, max)
    }

    /// Total surface area.
    pub fn surface_area(&self) -> f64 {
        let mut area = 0.0;
        for tri in &self.triangles {
            let v0 = self.vertices[tri[0] as usize];
            let v1 = self.vertices[tri[1] as usize];
            let v2 = self.vertices[tri[2] as usize];
            // Cross product of two edges / 2
            let e1x = v1.x - v0.x;
            let e1y = v1.y - v0.y;
            let e1z = v1.z - v0.z;
            let e2x = v2.x - v0.x;
            let e2y = v2.y - v0.y;
            let e2z = v2.z - v0.z;
            let cx = e1y * e2z - e1z * e2y;
            let cy = e1z * e2x - e1x * e2z;
            let cz = e1x * e2y - e1y * e2x;
            area += (cx * cx + cy * cy + cz * cz).sqrt() * 0.5;
        }
        area
    }

    /// Transform all vertices and normals.
    ///
    /// Vertices are transformed by the full 4×4 matrix (including translation).
    /// Normals are transformed by the inverse-transpose of the upper-left 3×3
    /// submatrix — this preserves correct lighting/backface-culling for
    /// non-uniform scaling and reflection transforms.
    pub fn transform(&mut self, m: &[[f64; 4]; 4]) {
        for v in &mut self.vertices {
            *v = v.transform(m);
        }
        // Transform normals by inverse-transpose of 3×3 rotation
        if let Some(ref mut normals) = self.normals {
            let inv_transpose = compute_normal_transform(m);
            for n in normals.iter_mut() {
                let nx = inv_transpose[0][0] * n[0] + inv_transpose[0][1] * n[1] + inv_transpose[0][2] * n[2];
                let ny = inv_transpose[1][0] * n[0] + inv_transpose[1][1] * n[1] + inv_transpose[1][2] * n[2];
                let nz = inv_transpose[2][0] * n[0] + inv_transpose[2][1] * n[1] + inv_transpose[2][2] * n[2];
                let len = (nx * nx + ny * ny + nz * nz).sqrt();
                if len > 1e-15 {
                    *n = [nx / len, ny / len, nz / len];
                }
            }
        }
        // Face normals also need to be transformed
        if let Some(ref mut face_normals) = self.face_normals {
            let inv_transpose = compute_normal_transform(m);
            for n in face_normals.iter_mut() {
                let nx = inv_transpose[0][0] * n[0] + inv_transpose[0][1] * n[1] + inv_transpose[0][2] * n[2];
                let ny = inv_transpose[1][0] * n[0] + inv_transpose[1][1] * n[1] + inv_transpose[1][2] * n[2];
                let nz = inv_transpose[2][0] * n[0] + inv_transpose[2][1] * n[1] + inv_transpose[2][2] * n[2];
                let len = (nx * nx + ny * ny + nz * nz).sqrt();
                if len > 1e-15 {
                    *n = [nx / len, ny / len, nz / len];
                }
            }
        }
    }
}

/// A 2D point for triangulation (in parametric space).
#[derive(Clone, Copy, Debug)]
pub struct Point2dForTriangulation {
    pub x: f64,
    pub y: f64,
    pub original_index: usize,
}

/// Edge constraint for triangulation.
#[derive(Clone, Copy, Debug)]
pub struct ConstraintEdge {
    pub start: usize,
    pub end: usize,
}

/// Compute the inverse-transpose of the upper-left 3×3 submatrix of a 4×4 matrix.
///
/// This is used for transforming normals: if vertices are transformed by M,
/// then normals must be transformed by (M⁻¹)ᵀ to remain correct under
/// non-uniform scaling and reflection transforms.
fn compute_normal_transform(m: &[[f64; 4]; 4]) -> [[f64; 3]; 3] {
    // Extract 3×3 submatrix
    let a = m[0][0]; let b = m[0][1]; let c = m[0][2];
    let d = m[1][0]; let e = m[1][1]; let f = m[1][2];
    let g = m[2][0]; let h = m[2][1]; let i = m[2][2];

    // Compute determinant of 3×3
    let det = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g);

    if det.abs() < 1e-15 {
        // Degenerate matrix — return identity
        return [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    }

    let inv_det = 1.0 / det;

    // Compute inverse of 3×3 (cofactor matrix transposed, divided by det)
    let inv = [
        [(e * i - f * h) * inv_det, (c * h - b * i) * inv_det, (b * f - c * e) * inv_det],
        [(f * g - d * i) * inv_det, (a * i - c * g) * inv_det, (c * d - a * f) * inv_det],
        [(d * h - e * g) * inv_det, (b * g - a * h) * inv_det, (a * e - b * d) * inv_det],
    ];

    // Transpose the inverse to get (M⁻¹)ᵀ
    [
        [inv[0][0], inv[1][0], inv[2][0]],
        [inv[0][1], inv[1][1], inv[2][1]],
        [inv[0][2], inv[1][2], inv[2][2]],
    ]
}
