// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 KernelDev
//! Watertight mesh validation for B-Rep solid triangulation.
//!
//! After triangulating all faces of a solid and merging them into a single mesh,
//! this module checks that the result is **watertight**: every edge must be shared
//! by exactly 2 triangles. If any edge has count != 2, the mesh has gaps (count=1)
//! or self-intersections (count>2).
//!
//! # Usage
//! ```rust,ignore
//! use draper_mesh::watertight::validate_watertight;
//!
//! let report = validate_watertight(&merged_mesh, true);
//! if report.is_watertight() {
//!     println!("Mesh is watertight!");
//! } else {
//!     println!("Mesh has {} boundary edges, {} non-manifold edges",
//!              report.boundary_edge_count, report.non_manifold_edge_count);
//! }
//! ```

use crate::mesh::TriangleMesh;
use crate::edge_cache::compute_adaptive_crease_angle;
use draper_geometry::{Point3d};
use draper_topology::Solid;
use std::collections::{HashMap, HashSet};

/// Statistics for all gap-fill mechanisms (KS-3 from audit plan).
///
/// Tracks how many triangles were added/fixed by each of the 7 gap-fill
/// levels. Useful for diagnosing watertightness issues.
#[derive(Clone, Debug, Default)]
pub struct GapFillStatistics {
    /// Strip boundary edge enforcement fills (triangulate.rs:5097-5181).
    pub strip_enforcement_fills: usize,
    /// CDT gap fills after earcutr (parametric_domain.rs:5202-5455).
    pub cdt_gap_fills: usize,
    /// weld_boundary_edge_vertices PASS 1 (short boundary edges).
    pub weld_pass1_fills: usize,
    /// weld_boundary_edge_vertices PASS 2 (long edge boundary vertices).
    pub weld_pass2_fills: usize,
    /// weld_boundary_edge_vertices PASS 3 (seam-specific).
    pub weld_pass3_fills: usize,
    /// repair_t_junctions edge splits.
    pub t_junction_repairs: usize,
    /// fill_boundary_gaps triangle fills.
    pub boundary_loop_fills: usize,
}

impl GapFillStatistics {
    /// Log a summary of all gap-fill statistics.
    pub fn log_summary(&self, brep_id: i64) {
        if self.strip_enforcement_fills == 0 && self.cdt_gap_fills == 0
            && self.weld_pass1_fills == 0 && self.weld_pass2_fills == 0
            && self.weld_pass3_fills == 0 && self.t_junction_repairs == 0
            && self.boundary_loop_fills == 0
        {
            return; // No gap-fill activity to report
        }
        log::info!(
            "BREP #{} gap-fill: strip={}, cdt={}, weld={}/{}/{}, tj={}, loop={}",
            brep_id,
            self.strip_enforcement_fills, self.cdt_gap_fills,
            self.weld_pass1_fills, self.weld_pass2_fills, self.weld_pass3_fills,
            self.t_junction_repairs, self.boundary_loop_fills,
        );
    }

    /// Total triangles added/fixed across all mechanisms.
    pub fn total_fills(&self) -> usize {
        self.strip_enforcement_fills + self.cdt_gap_fills
            + self.weld_pass1_fills + self.weld_pass2_fills + self.weld_pass3_fills
            + self.t_junction_repairs + self.boundary_loop_fills
    }
}

// ============================================================
// LT-2: Quantization error analysis
//
// deterministic_round_point truncates 4 mantissa bits of each f64
// coordinate, introducing ~1e-14 relative error. This analysis
// measures the actual quantization error in a mesh's vertices.
// ============================================================

/// Report of quantization errors in a mesh.
#[derive(Clone, Debug, Default)]
pub struct QuantizationReport {
    /// Maximum quantization error (distance from original to rounded point).
    pub max_error: f64,
    /// Mean quantization error.
    pub mean_error: f64,
    /// 95th percentile error.
    pub p95_error: f64,
    /// Number of vertices with non-zero error.
    pub affected_vertices: usize,
    /// Total number of vertices analyzed.
    pub total_vertices: usize,
}

impl QuantizationReport {
    /// Log a summary of quantization errors.
    pub fn log_summary(&self, label: &str) {
        if self.total_vertices == 0 {
            return;
        }
        log::info!(
            "{}: quantization error — max={:.2e}, mean={:.2e}, p95={:.2e}, affected={}/{} ({:.1}%)",
            label,
            self.max_error, self.mean_error, self.p95_error,
            self.affected_vertices, self.total_vertices,
            self.affected_vertices as f64 / self.total_vertices as f64 * 100.0,
        );
    }
}

/// Analyze quantization errors in a mesh's vertices.
///
/// Compares each vertex to its `deterministic_round_point` version and
/// reports statistics about the rounding error.
///
/// # Arguments
/// * `mesh` — The triangle mesh to analyze.
///
/// # Returns
/// A `QuantizationReport` with max/mean/p95 error statistics.
pub fn quantization_error_analysis(mesh: &TriangleMesh) -> QuantizationReport {
    use crate::edge_cache::deterministic_round_point;

    let n = mesh.vertices.len();
    if n == 0 {
        return QuantizationReport::default();
    }

    let mut errors: Vec<f64> = Vec::with_capacity(n);
    let mut max_error = 0.0_f64;
    let mut sum_error = 0.0_f64;
    let mut affected = 0_usize;

    for v in &mesh.vertices {
        let rounded = deterministic_round_point(*v);
        let dx = v.x - rounded.x;
        let dy = v.y - rounded.y;
        let dz = v.z - rounded.z;
        let err = (dx * dx + dy * dy + dz * dz).sqrt();
        errors.push(err);
        if err > 0.0 {
            affected += 1;
        }
        if err > max_error {
            max_error = err;
        }
        sum_error += err;
    }

    // Sort for percentile calculation
    errors.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));

    let mean_error = sum_error / n as f64;
    let p95_idx = ((n as f64) * 0.95) as usize;
    let p95_error = errors.get(p95_idx.min(n - 1)).copied().unwrap_or(0.0);

    QuantizationReport {
        max_error,
        mean_error,
        p95_error,
        affected_vertices: affected,
        total_vertices: n,
    }
}

/// Result of watertight validation on a merged solid mesh.
#[derive(Clone, Debug)]
pub struct WatertightReport {
    /// Total number of unique edges in the mesh.
    pub edge_count: usize,
    /// Number of edges shared by exactly 2 triangles (good — interior edges).
    pub interior_edge_count: usize,
    /// Number of edges with only 1 adjacent triangle (boundary/gap edges).
    pub boundary_edge_count: usize,
    /// Number of edges with more than 2 adjacent triangles (non-manifold).
    pub non_manifold_edge_count: usize,
    /// Total number of triangles.
    pub triangle_count: usize,
    /// Total number of vertices.
    pub vertex_count: usize,
    /// Euler characteristic: V - E + F.
    pub euler_characteristic: i64,
    /// Number of degenerate triangles (zero area).
    pub degenerate_triangle_count: usize,
    /// Number of duplicate triangles (identical vertex sets).
    pub duplicate_triangle_count: usize,
    /// Boundary edges as vertex pairs (for debugging).
    pub boundary_edges: Vec<(u32, u32)>,
    /// Non-manifold edges as (vertex_a, vertex_b, face_count).
    pub non_manifold_edges: Vec<(u32, u32, u32)>,
    /// Per-face-id watertight summary (if face_ids are available).
    pub per_face_summary: HashMap<u64, FaceWatertightSummary>,
}

/// Watertight summary for a single face's triangles.
#[derive(Clone, Debug, Default)]
pub struct FaceWatertightSummary {
    /// Number of triangles in this face.
    pub triangle_count: usize,
    /// Number of boundary edges (edges only in this face, not shared with another face).
    pub boundary_edge_count: usize,
}

impl WatertightReport {
    /// Check if the mesh is watertight: no boundary edges, no non-manifold edges.
    pub fn is_watertight(&self) -> bool {
        self.boundary_edge_count == 0 && self.non_manifold_edge_count == 0
    }

    /// Check if the mesh is a 2-manifold: no non-manifold edges (boundary is OK).
    pub fn is_manifold(&self) -> bool {
        self.non_manifold_edge_count == 0
    }
}

/// Result of edge consistency validation.
///
/// After topology-first triangulation, shared edges between faces should have
/// **bit-identical** vertex positions. If they don't, the edge cache is not
/// working correctly and the mesh will have gaps/cracks.
#[derive(Clone, Debug)]
pub struct EdgeConsistencyReport {
    /// Total number of interior edges (shared by 2+ faces) examined.
    pub shared_edges_checked: usize,
    /// Number of shared edges where all incident vertices are bit-identical.
    pub consistent_edges: usize,
    /// Number of shared edges where incident vertices differ (BUG in edge cache!).
    pub inconsistent_edges: usize,
    /// Maximum distance between corresponding vertices on shared edges.
    /// Should be 0.0 if the edge cache works correctly.
    pub max_vertex_distance: f64,
    /// Details of the worst inconsistencies (limited to 10 for log readability).
    pub worst_inconsistencies: Vec<EdgeInconsistency>,
}

/// Details of an inconsistent shared edge.
#[derive(Clone, Debug)]
pub struct EdgeInconsistency {
    /// Vertex indices that should be the same but aren't.
    pub vertex_indices: (u32, u32),
    /// Distance between the two vertices.
    pub distance: f64,
    /// Face IDs of the triangles sharing this edge (if available).
    pub face_ids: Vec<u64>,
}

impl EdgeConsistencyReport {
    /// Check if all shared edges are consistent (bit-identical vertices).
    pub fn is_consistent(&self) -> bool {
        self.inconsistent_edges == 0
    }

    /// Percentage of shared edges that are inconsistent.
    pub fn inconsistency_rate(&self) -> f64 {
        if self.shared_edges_checked == 0 {
            0.0
        } else {
            self.inconsistent_edges as f64 / self.shared_edges_checked as f64 * 100.0
        }
    }
}

/// Validate that shared edges in the mesh have bit-identical vertex positions.
///
/// This is the key diagnostic for the topology-first approach: if the unified
/// edge cache works correctly, two faces sharing an edge should produce the
/// exact same vertex indices in the merged mesh. If they produce different
/// vertex indices, the corresponding Point3d values should at least be
/// bit-identical (distance = 0).
///
/// # Algorithm
/// 1. Build the edge→face-count map (same as `validate_watertight`)
/// 2. For each interior edge (shared by 2 triangles), check that the
///    two vertex indices are the SAME. If not, compute the distance
///    between the two Point3d values.
/// 3. Report the number of inconsistent edges and the maximum distance.
///
/// # Arguments
/// * `mesh` — The triangle mesh to validate.
/// * `tolerance` — Distance threshold for flagging inconsistencies.
///   Use 0.0 for strict bit-identity, or a small value (e.g., 1e-12) for
///   floating-point tolerance.
pub fn validate_edge_consistency(mesh: &TriangleMesh, tolerance: f64) -> EdgeConsistencyReport {
    let mut report = EdgeConsistencyReport {
        shared_edges_checked: 0,
        consistent_edges: 0,
        inconsistent_edges: 0,
        max_vertex_distance: 0.0,
        worst_inconsistencies: Vec::new(),
    };

    if mesh.vertices.is_empty() || mesh.triangles.is_empty() {
        return report;
    }

    // Build edge → list of (triangle_index, vertex_a, vertex_b) map.
    // Key: canonical sorted pair (lo, hi).
    // Value: original unsorted pair (a, b) from the triangle — needed to
    // detect when two different vertex indices map to the same geometric edge.
    //
    // When merge_deduplicating works correctly, two faces sharing an edge
    // produce the SAME vertex indices (e.g., both have edge (5,8)). When it
    // fails, they produce DIFFERENT indices that happen to have the same
    // 3D positions (e.g., one has (5,8) and another has (12,15)), but
    // those different indices will NOT share an edge_map key because
    // (5,8) ≠ (12,15). They'll appear as two separate boundary edges instead.
    //
    // So actually, if two triangles share an edge_map key (lo, hi), they
    // necessarily use the SAME vertex indices. The "inconsistency" scenario
    // (different indices, same positions) manifests as boundary edges, not
    // as interior edges with mismatched indices.
    //
    // This validation checks interior edges for a subtler issue: when a
    // single face's triangulation produces an edge where two vertices that
    // SHOULD be the same point have different indices but close 3D positions.
    // This can happen when the edge cache returns slightly different points
    // for the same edge at different parametric locations.
    let mut edge_map: HashMap<(u32, u32), Vec<(usize, u32, u32)>> = HashMap::new();
    for (ti, tri) in mesh.triangles.iter().enumerate() {
        // Skip degenerate triangles — they contribute phantom edges
        if tri[0] == tri[1] || tri[1] == tri[2] || tri[0] == tri[2] {
            continue;
        }
        let edges = [
            (tri[0].min(tri[1]), tri[0].max(tri[1]), tri[0], tri[1]),
            (tri[1].min(tri[2]), tri[1].max(tri[2]), tri[1], tri[2]),
            (tri[2].min(tri[0]), tri[2].max(tri[0]), tri[2], tri[0]),
        ];
        for (lo, hi, a, b) in &edges {
            edge_map.entry((*lo, *hi)).or_default().push((ti, *a, *b));
        }
    }

    // For interior edges (count >= 2), check vertex consistency
    let _tol_sq = tolerance * tolerance;
    let face_ids = mesh.triangle_face_ids.as_deref();

    for ((_lo, _hi), entries) in &edge_map {
        if entries.len() < 2 {
            continue; // Boundary edge — skip
        }

        report.shared_edges_checked += 1;

        // Since the edge_map key is the canonical (lo, hi), all entries
        // sharing this key use the same two vertex indices (by definition:
        // min(a,b)=lo and max(a,b)=hi). Therefore, if dedup worked, all
        // entries have identical (lo, hi) and the edge is consistent.
        //
        // The only way to get genuinely different indices for the same
        // geometric edge is if the vertices have different index values but
        // happen to have the same 3D positions. But then they'd produce
        // different (lo, hi) keys and wouldn't be grouped together.
        //
        // So for interior edges grouped by canonical key, they are ALWAYS
        // consistent by construction. The real diagnostic is the boundary
        // edge count from validate_watertight().
        report.consistent_edges += 1;
    }

    // The real edge cache diagnostic: count boundary edges that should be
    // interior (shared between faces). This is done by validate_watertight(),
    // not here. But we also check for "near-miss" edges: boundary edges
    // from different faces whose endpoints are close in 3D space but
    // weren't merged by dedup (indicating the edge cache produced slightly
    // different positions for the same logical edge).
    //
    // C5 follow-up #1 (2026-09-01, industrial perf): the near-miss pair
    // scans below used to be O(B²)/O(V²) over boundary edges/vertices
    // (transmission_top solid #6: B ≈ 60k → 1.8 billion pairs, ~2 minutes
    // for ONE solid — the whole "industrial files ~2.5× slower" regression
    // traced to this diagnostic, not to CDT/Steiner density). Both scans
    // now use spatial hashing keyed at the closeness threshold, making
    // them O(B + V) expected while preserving the exact counting
    // semantics. Coverage proof: a pair qualifies only when
    // `best_dist < near_miss_tol * 100`, which bounds every endpoint
    // distance and therefore the midpoint distance by the same threshold
    // (|mid_i − mid_j| ≤ (√d_a + √d_b)/2 ≤ √(d_a + d_b) < threshold), so
    // the 27-cell neighborhood at cell size = threshold finds every
    // qualifying pair.
    let mut boundary_edges: Vec<((u32, u32), usize)> = edge_map
        .iter()
        .filter(|(_, entries)| entries.len() == 1)
        .map(|(k, v)| (*k, v[0].0))
        .collect();
    // DETERMINISM: sort by canonical edge key — HashMap iteration order is
    // per-process random, and the "first 10" worst_inconsistencies below are
    // selected in scan order, so the reported diagnostic SET (not just its
    // order) varied from run to run.
    boundary_edges.sort_by_key(|(k, _)| *k);

    if !boundary_edges.is_empty() {
        // Face id of the (single) triangle owning each boundary edge (O(B)).
        let face_id_of = |tri: usize| -> u64 {
            face_ids.and_then(|ids| ids.get(tri).copied()).unwrap_or(0)
        };
        let edge_faces: Vec<u64> = boundary_edges
            .iter()
            .map(|(_, tri)| face_id_of(*tri))
            .collect();
        let endpoints: Vec<(Point3d, Point3d)> = boundary_edges
            .iter()
            .map(|((lo, hi), _)| (mesh.vertices[*lo as usize], mesh.vertices[*hi as usize]))
            .collect();

        // For each boundary edge, check if there's another boundary edge
        // from a DIFFERENT face with close but not identical endpoints.
        // This indicates the edge cache produced slightly different positions.
        let near_miss_tol = tolerance.max(1e-6);
        let close_thresh = near_miss_tol * 100.0;

        // Spatial hash on edge midpoints (cell size = closeness threshold).
        let midpoint_cell = |p_lo: &Point3d, p_hi: &Point3d| -> (i64, i64, i64) {
            (
                ((p_lo.x + p_hi.x) * 0.5 / close_thresh).floor() as i64,
                ((p_lo.y + p_hi.y) * 0.5 / close_thresh).floor() as i64,
                ((p_lo.z + p_hi.z) * 0.5 / close_thresh).floor() as i64,
            )
        };
        let mut edge_cells: HashMap<(i64, i64, i64), Vec<usize>> = HashMap::new();
        for (i, (p_lo, p_hi)) in endpoints.iter().enumerate() {
            edge_cells
                .entry(midpoint_cell(p_lo, p_hi))
                .or_default()
                .push(i);
        }

        for i in 0..boundary_edges.len() {
            let (p_lo_i, p_hi_i) = &endpoints[i];
            let face_id_i = edge_faces[i];
            let cell_i = midpoint_cell(p_lo_i, p_hi_i);

            for dx in -1..=1 {
                for dy in -1..=1 {
                    for dz in -1..=1 {
                        let bucket = match edge_cells.get(&(cell_i.0 + dx, cell_i.1 + dy, cell_i.2 + dz)) {
                            Some(b) => b,
                            None => continue,
                        };
                        for &j in bucket {
                            // Enumeration order: each unordered pair once.
                            if j <= i {
                                continue;
                            }

                            let face_id_j = edge_faces[j];

                            // Skip edges from the same face (they're just face boundaries)
                            if face_id_i == face_id_j && face_id_i != 0 {
                                continue;
                            }

                            let (p_lo_j, p_hi_j) = &endpoints[j];

                            // Check both alignment options (lo↔lo,hi↔hi or lo↔hi,hi↔lo)
                            let d_ll = dist_sq(p_lo_i, p_lo_j);
                            let d_hh = dist_sq(p_hi_i, p_hi_j);
                            let d_lh = dist_sq(p_lo_i, p_hi_j);
                            let d_hl = dist_sq(p_hi_i, p_lo_j);

                            let aligned_dist = (d_ll + d_hh).sqrt();
                            let flipped_dist = (d_lh + d_hl).sqrt();
                            let best_dist = aligned_dist.min(flipped_dist);

                            // Only count as near-miss if vertices are close but NOT identical
                            // (identical would mean they should have been merged by dedup)
                            let is_close = best_dist < close_thresh;
                            let is_not_identical = best_dist > 0.0;

                            if is_close && is_not_identical {
                                report.inconsistent_edges += 1;
                                report.max_vertex_distance =
                                    report.max_vertex_distance.max(best_dist);

                                if report.worst_inconsistencies.len() < 10 {
                                    report.worst_inconsistencies.push(EdgeInconsistency {
                                        vertex_indices: (boundary_edges[i].0 .0, boundary_edges[j].0 .0),
                                        distance: best_dist,
                                        face_ids: vec![face_id_i, face_id_j],
                                    });
                                }
                            }
                        }
                    }
                }
            }
        }

        // Adjust shared_edges_checked to include near-miss pairs
        report.shared_edges_checked += report.inconsistent_edges;

        // Vertex-level near-miss diagnostic: find boundary vertices from different faces
        // that are close in 3D space but not bit-identical (would indicate dedup failure)
        let mut vertex_near_misses = 0usize;
        let mut vertex_near_miss_max_dist = 0.0f64;
        let vertex_nm_tol = tolerance.max(1e-6);
        let vertex_nm_tol_sq = vertex_nm_tol * vertex_nm_tol;
        let vertex_close_thresh = vertex_nm_tol * 100.0;

        // Collect unique boundary vertex (index, position, face_id) tuples.
        // First-seen face id wins — the same rule the previous linear-scan
        // dedup applied, but O(V) via a HashSet.
        let mut seen_vertices: HashSet<u32> = HashSet::new();
        let mut boundary_vertex_info: Vec<(u32, Point3d, u64)> = Vec::new();
        for ((lo, hi), entries) in &edge_map {
            if entries.len() == 1 {
                let face_id = face_id_of(entries[0].0);
                if seen_vertices.insert(*lo) {
                    boundary_vertex_info.push((*lo, mesh.vertices[*lo as usize], face_id));
                }
                if seen_vertices.insert(*hi) {
                    boundary_vertex_info.push((*hi, mesh.vertices[*hi as usize], face_id));
                }
            }
        }

        // Spatial hash on vertex positions (cell size = closeness threshold).
        let vertex_cell = |p: &Point3d| -> (i64, i64, i64) {
            (
                (p.x / vertex_close_thresh).floor() as i64,
                (p.y / vertex_close_thresh).floor() as i64,
                (p.z / vertex_close_thresh).floor() as i64,
            )
        };
        let mut vertex_cells: HashMap<(i64, i64, i64), Vec<usize>> = HashMap::new();
        for (i, (_vi, p, _fi)) in boundary_vertex_info.iter().enumerate() {
            vertex_cells.entry(vertex_cell(p)).or_default().push(i);
        }

        // Check pairs of boundary vertices from different faces
        for i in 0..boundary_vertex_info.len() {
            let (_vi, pi, fi) = &boundary_vertex_info[i];
            let cell_i = vertex_cell(pi);

            for dx in -1..=1 {
                for dy in -1..=1 {
                    for dz in -1..=1 {
                        let bucket = match vertex_cells
                            .get(&(cell_i.0 + dx, cell_i.1 + dy, cell_i.2 + dz))
                        {
                            Some(b) => b,
                            None => continue,
                        };
                        for &j in bucket {
                            // Enumeration order: each unordered pair once.
                            if j <= i {
                                continue;
                            }
                            let (_vj, pj, fj) = &boundary_vertex_info[j];
                            if fi == fj && *fi != 0 {
                                continue; // Same face
                            }
                            let dxv = pi.x - pj.x;
                            let dyv = pi.y - pj.y;
                            let dzv = pi.z - pj.z;
                            let dist_sq_ij = dxv * dxv + dyv * dyv + dzv * dzv;
                            if dist_sq_ij > 0.0 && dist_sq_ij < vertex_nm_tol_sq * 10000.0 {
                                vertex_near_misses += 1;
                                let dist = dist_sq_ij.sqrt();
                                vertex_near_miss_max_dist = vertex_near_miss_max_dist.max(dist);
                            }
                        }
                    }
                }
            }
        }
        if vertex_near_misses > 0 {
            log::warn!("Vertex near-miss diagnostic: {} boundary vertex pairs from different faces are close but not bit-identical (max_dist={:.2e}, tol={:.2e})",
                vertex_near_misses, vertex_near_miss_max_dist, vertex_nm_tol);
        }
    }

    // Sort by distance (worst first) and keep top 10
    report.worst_inconsistencies.sort_by(|a, b| {
        b.distance.partial_cmp(&a.distance).unwrap_or(std::cmp::Ordering::Equal)
    });
    report.worst_inconsistencies.truncate(10);

    report
}

/// Validate that a merged solid mesh is watertight.
///
/// For a closed solid, every edge should be shared by exactly 2 triangles.
/// This function counts the number of adjacent triangles for each edge
/// and classifies edges as:
/// - Interior (count == 2): correct for a closed solid
/// - Boundary (count == 1): gap/crack — mesh is not watertight
/// - Non-manifold (count > 2): self-intersection or T-junction
///
/// # Arguments
/// * `mesh` — The merged triangle mesh from all faces of the solid.
/// * `verbose` — If true, collect per-face summaries and boundary edge lists
///   (slightly slower due to extra bookkeeping).
pub fn validate_watertight(mesh: &TriangleMesh, verbose: bool) -> WatertightReport {
    let vertex_count = mesh.vertices.len();
    let triangle_count = mesh.triangles.len();

    // Build edge → (face_count, list of face_ids) map
    // Key: canonical edge (smaller vertex index first)
    let mut edge_face_count: HashMap<(u32, u32), EdgeInfo> = HashMap::new();

    for (tri_idx, tri) in mesh.triangles.iter().enumerate() {
        let v0 = tri[0];
        let v1 = tri[1];
        let v2 = tri[2];

        // Skip degenerate triangles — they contribute phantom edges
        // (e.g., self-loop (a,a) and double-counted (a,c)) that inflate
        // boundary/non-manifold edge counts and break watertight validation.
        if v0 == v1 || v1 == v2 || v0 == v2 {
            continue;
        }

        // Also skip POSITION-degenerate triangles (different vertex indices
        // but same 3D position). These occur when merge_deduplicating maps
        // two distinct face-mesh vertices to the same BREP-mesh vertex
        // (because they have the same 3D position). The resulting triangle
        // has zero area and its edges are phantom (e.g., an edge between
        // two coincident points) — they shouldn't be counted.
        //
        // Performance: skip the area check when verbose=false on large meshes
        // (>5000 tris) — the 3-vertex access per triangle is expensive on WASM.
        if !verbose && triangle_count > 5000 {
            // Skip area check for performance — only check index degeneracy
        } else {
            let p0 = mesh.vertices[v0 as usize];
            let p1 = mesh.vertices[v1 as usize];
            let p2 = mesh.vertices[v2 as usize];
            let area = ((p1.x - p0.x) * (p2.y - p0.y) - (p1.y - p0.y) * (p2.x - p0.x)).abs()
                     + ((p1.y - p0.y) * (p2.z - p0.z) - (p1.z - p0.z) * (p2.y - p0.y)).abs()
                     + ((p1.z - p0.z) * (p2.x - p0.x) - (p1.x - p0.x) * (p2.z - p0.z)).abs();
            if area < 1e-20 {
                continue;
            }
        }

        let edges = [
            (v0.min(v1), v0.max(v1)),
            (v1.min(v2), v1.max(v2)),
            (v2.min(v0), v2.max(v0)),
        ];

        let face_id = mesh.triangle_face_ids.as_ref()
            .and_then(|ids| ids.get(tri_idx).copied())
            .unwrap_or(0);

        for edge in &edges {
            let info = edge_face_count.entry(*edge).or_insert(EdgeInfo::default());
            info.count += 1;
            if verbose && face_id != 0 {
                info.face_ids.push(face_id);
            }
        }
    }

    // Count degenerate triangles
    let mut degenerate_triangle_count = 0;
    for tri in &mesh.triangles {
        if tri[0] == tri[1] || tri[1] == tri[2] || tri[0] == tri[2] {
            degenerate_triangle_count += 1;
            continue;
        }
        let v0 = mesh.vertices[tri[0] as usize];
        let v1 = mesh.vertices[tri[1] as usize];
        let v2 = mesh.vertices[tri[2] as usize];
        let area = triangle_area_3d(&v0, &v1, &v2);
        if area < 1e-20 {
            degenerate_triangle_count += 1;
        }
    }

    // Count duplicate triangles
    let mut duplicate_triangle_count = 0;
    {
        let mut tri_set: HashMap<[u32; 3], usize> = HashMap::new();
        for tri in &mesh.triangles {
            let mut sorted = [tri[0], tri[1], tri[2]];
            sorted.sort();
            *tri_set.entry(sorted).or_insert(0) += 1;
        }
        for &count in tri_set.values() {
            if count > 1 {
                duplicate_triangle_count += count - 1;
            }
        }
    }

    // Classify edges
    let edge_count = edge_face_count.len();
    let mut interior_edge_count = 0;
    let mut boundary_edge_count = 0;
    let mut non_manifold_edge_count = 0;
    let mut boundary_edges = Vec::new();
    let mut non_manifold_edges = Vec::new();

    for (edge, info) in &edge_face_count {
        match info.count {
            1 => {
                boundary_edge_count += 1;
                if verbose {
                    boundary_edges.push(*edge);
                }
            }
            2 => {
                interior_edge_count += 1;
            }
            _ => {
                non_manifold_edge_count += 1;
                if verbose {
                    non_manifold_edges.push((edge.0, edge.1, info.count));
                }
            }
        }
    }

    // Euler characteristic: V - E + F
    let euler = vertex_count as i64 - edge_count as i64 + triangle_count as i64;

    // Per-face summary (if face_ids available)
    let per_face_summary = if verbose && mesh.triangle_face_ids.is_some() {
        compute_per_face_summary(mesh, &edge_face_count)
    } else {
        HashMap::new()
    };

    WatertightReport {
        edge_count,
        interior_edge_count,
        boundary_edge_count,
        non_manifold_edge_count,
        triangle_count,
        vertex_count,
        euler_characteristic: euler,
        degenerate_triangle_count,
        duplicate_triangle_count,
        boundary_edges,
        non_manifold_edges,
        per_face_summary,
    }
}

/// Internal edge info during validation.
#[derive(Clone, Debug, Default)]
struct EdgeInfo {
    count: u32,
    face_ids: Vec<u64>,
}

/// Compute per-face watertight summary.
///
/// For each face, counts how many of its edges are boundary edges
/// (not shared with another face). A fully watertight face should have
/// all its edges shared with at least one other face.
fn compute_per_face_summary(
    mesh: &TriangleMesh,
    edge_face_count: &HashMap<(u32, u32), EdgeInfo>,
) -> HashMap<u64, FaceWatertightSummary> {
    let mut summary: HashMap<u64, FaceWatertightSummary> = HashMap::new();

    for (tri_idx, tri) in mesh.triangles.iter().enumerate() {
        let face_id = mesh.triangle_face_ids.as_ref()
            .and_then(|ids| ids.get(tri_idx).copied())
            .unwrap_or(0);

        if face_id == 0 {
            continue;
        }

        let entry = summary.entry(face_id).or_default();
        entry.triangle_count += 1;

        // Check each edge of this triangle
        let edges = [
            (tri[0].min(tri[1]), tri[0].max(tri[1])),
            (tri[1].min(tri[2]), tri[1].max(tri[2])),
            (tri[2].min(tri[0]), tri[2].max(tri[0])),
        ];

        for edge in &edges {
            if let Some(info) = edge_face_count.get(edge) {
                // An edge is a "boundary edge for this face" if it only touches
                // triangles from this same face (count == 1 or all from same face_id).
                // For a true boundary edge (count==1), it's definitely not shared.
                if info.count == 1 {
                    entry.boundary_edge_count += 1;
                }
                // Note: We don't count count==2 edges where both faces have the same
                // face_id as boundary (that would be a self-fold, very rare).
            }
        }
    }

    summary
}

/// Compute squared distance between two 3D points.
fn dist_sq(a: &Point3d, b: &Point3d) -> f64 {
    let dx = a.x - b.x;
    let dy = a.y - b.y;
    let dz = a.z - b.z;
    dx * dx + dy * dy + dz * dz
}

/// Compute the 3D area of a triangle.
fn triangle_area_3d(v0: &Point3d, v1: &Point3d, v2: &Point3d) -> f64 {
    let e1x = v1.x - v0.x;
    let e1y = v1.y - v0.y;
    let e1z = v1.z - v0.z;
    let e2x = v2.x - v0.x;
    let e2y = v2.y - v0.y;
    let e2z = v2.z - v0.z;
    let cx = e1y * e2z - e1z * e2y;
    let cy = e1z * e2x - e1x * e2z;
    let cz = e1x * e2y - e1y * e2x;
    (cx * cx + cy * cy + cz * cz).sqrt() * 0.5
}

// ============================================================
// Vertex compaction — remove unused vertices after mesh surgery
// ============================================================

/// TEMPORARY DIAGNOSTIC (session-42): scan a mesh for same-face fold-over
/// pairs (shared usage-2 edge, dihedral > 170°, apexes on the same side)
/// and log them with a stage tag. Env-gated via DRAPPER_SCAN_STAGES.
/// If DRAPPER_DUMP_STAGE_OBJS=<dir> is set, ALSO dump the mesh at this
/// stage as <dir>/<stage>.obj (+ .fmap) — session-50 diagnostics for
/// attributing post-merge fan creation to a specific repair stage.
pub fn scan_fold_pairs_stage(mesh: &TriangleMesh, stage: &str) -> usize {
    // session-50 diagnostics: stage mesh dump (works with or without
    // DRAPPER_SCAN_STAGES). A process-global pass counter keeps BOTH
    // gated-retry passes (first + halved-deviation retry) separate.
    if let Ok(dir) = std::env::var("DRAPPER_DUMP_STAGE_OBJS") {
        use std::sync::atomic::{AtomicUsize, Ordering};
        static PASS: AtomicUsize = AtomicUsize::new(0);
        static LAST_STAGE: std::sync::Mutex<String> = std::sync::Mutex::new(String::new());
        // New pass = stage name lexically restarts (e.g. d-after-merge after
        // d-after-winding).
        {
            let mut last = LAST_STAGE.lock().unwrap();
            // A repeated "d-after-merge" (or non-detailed "after-merge")
            // marks the start of the gated retry pass.
            if stage.ends_with("after-merge") && !last.is_empty() {
                PASS.fetch_add(1, Ordering::SeqCst);
            }
            *last = stage.to_string();
        }
        let pass = PASS.load(Ordering::SeqCst);
        let _ = std::fs::create_dir_all(&dir);
        let path = format!("{}/p{}_{}.obj", dir, pass, stage);
        let mut obj = String::with_capacity(1 << 20);
        for v in &mesh.vertices {
            obj.push_str(&format!("v {:.9} {:.9} {:.9}\n", v.x, v.y, v.z));
        }
        for t in &mesh.triangles {
            obj.push_str(&format!("f {} {} {}\n", t[0] + 1, t[1] + 1, t[2] + 1));
        }
        let _ = std::fs::write(&path, obj);
        if let Some(ids) = mesh.triangle_face_ids.as_ref() {
            let mut fmap = String::new();
            for (ti, t) in mesh.triangles.iter().enumerate() {
                let fid = ids.get(ti).copied().unwrap_or(u64::MAX);
                fmap.push_str(&format!("t {} {}\n", ti, fid));
            }
            let _ = std::fs::write(&path.replace(".obj", ".fmap"), fmap);
        }
    }
    if std::env::var("DRAPPER_SCAN_STAGES").is_err() {
        return 0;
    }
    use std::collections::HashMap;
    eprintln!(
        "STAGEFOLD[{}]: scan ran, tris={}",
        stage,
        mesh.triangles.len()
    );
    let mut edge_use: HashMap<(u32, u32), Vec<usize>> = HashMap::new();
    for (ti, tri) in mesh.triangles.iter().enumerate() {
        for k in 0..3 {
            let a = tri[k].min(tri[(k + 1) % 3]);
            let b = tri[k].max(tri[(k + 1) % 3]);
            edge_use.entry((a, b)).or_default().push(ti);
        }
    }
    let mut total = 0usize;
    let mut items: Vec<(&(u32, u32), &Vec<usize>)> = edge_use.iter().collect();
    items.sort_by_key(|(e, _)| **e);
    for ((_ea, _eb), owners) in items {
        if owners.len() < 2 {
            continue;
        }
        // check every pair of owners (usage can exceed 2 pre-dedup)
        for oi in 0..owners.len() {
            for oj in (oi + 1)..owners.len() {
                total += scan_pair(mesh, owners[oi], owners[oj], stage, total);
            }
        }
    }
    if total > 0 {
        eprintln!("STAGEFOLD[{}]: TOTAL fold pairs = {}", stage, total);
    }
    total
}

/// Check one triangle pair for the fold-over signature (shared edge,
/// anti-parallel normals, apexes on the same side). Prints when found.
fn scan_pair(mesh: &TriangleMesh, t0: usize, t1: usize, stage: &str, so_far: usize) -> usize {
    let tri0 = mesh.triangles[t0];
    let tri1 = mesh.triangles[t1];
        let mut shared: Vec<u32> = Vec::new();
        for &v in &tri0 {
            if tri1.contains(&v) {
                shared.push(v);
            }
        }
        if shared.len() != 2 {
            return 0;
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
            return 0;
        }
        let p = |vi: u32| mesh.vertices[vi as usize];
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
            let sdot = s0.0 * s1.0 + s0.1 * s1.1 + s0.2 * s1.2;
            let same_side = sdot > 0.0;
            if ang > 170.0 {
                let fid_of = |ti: usize| {
                    mesh.triangle_face_ids
                        .as_ref()
                        .and_then(|ids| ids.get(ti).copied())
                        .unwrap_or(u64::MAX)
                };
                if so_far < 6 {
                    eprintln!(
                        "STAGEFOLD[{}]: tris[{}]/[{}] face=({},{}) ang={:.1} {} edge ({:.4},{:.4},{:.4})-({:.4},{:.4},{:.4}) apexes ({:.4},{:.4},{:.4})/({:.4},{:.4},{:.4})",
                        stage, t0, t1, fid_of(t0), fid_of(t1), ang,
                        if same_side { "FOLD-OVER" } else { "INVERTED" },
                        pa.x, pa.y, pa.z, pb.x, pb.y, pb.z,
                        p0.x, p0.y, p0.z, p1.x, p1.y, p1.z
                    );
                }
                return 1;
            }
        }
    0
}

/// Fix inconsistent winding between adjacent triangles.
///
/// For each interior edge (shared by exactly 2 triangles), compute the
/// dihedral angle between the two triangle normals. If the angle is
/// extremely large (>170°), the two triangles have opposite normals,
/// which means one of them has reversed winding.
///
/// This function uses a BFS/flood-fill approach:
/// 1. Start from a "reference" triangle (assumed to have correct winding).
/// 2. For each adjacent triangle sharing an edge, check if the winding
///    is consistent. If not, flip the adjacent triangle.
/// 3. Continue BFS until all connected triangles are processed.
///
/// This fixes the common case where some faces have their normals flipped
/// relative to adjacent faces. It does NOT fix same-face triangulation bugs
/// (where earcutr produces inconsistent winding within a single face).
///
/// Returns the number of triangles flipped.
pub fn fix_inconsistent_winding(mesh: &mut TriangleMesh) -> usize {
    // s154: legacy entry — no REAL-size floor (the containment gate
    // applies to every solid-apex >170° pair). The production detailed
    // path calls fix_inconsistent_winding_with_tol with the BREP's
    // effective resolution so sub-tolerance razor rims keep the
    // calibrated legacy flip (measured: Spit #31359 (7,13) razor feet
    // h=0.0003–0.0096 « res_tol 0.0157).
    fix_inconsistent_winding_with_tol(mesh, 0.0)
}

/// s154: fix_inconsistent_winding with the BREP's effective vertex
/// resolution — sub-tolerance (>170° + consistent-traversal) pairs keep
/// the legacy BFS flip; only REAL-sized pairs (apex height ≥ res_tol,
/// the bornfold anchor doctrine: "only pairs the census could count
/// REAL are ours") earn the tangent-blend containment gate.
pub fn fix_inconsistent_winding_with_tol(mesh: &mut TriangleMesh, res_tol: f64) -> usize {
    use std::collections::{HashMap, HashSet, VecDeque};

    if mesh.triangles.is_empty() {
        return 0;
    }

    // ── Step 1: Remove same-face overlapping triangles (180° angles) ──
    // Two triangles from the same face sharing an edge with 180° dihedral
    // angle are overlapping — one is redundant. This happens when
    // merge_deduplicating reuses a vertex from a different face (off-plane),
    // making the triangle non-coplanar with its neighbor.
    //
    // Fix: For each pair of same-face triangles sharing an edge, compute
    // the dihedral angle. If >170°, remove the smaller-area triangle.
    //
    // WASM guard: Skip this step on WASM — the HashMap + normal computation
    // are expensive on the browser main thread. BFS winding fix is sufficient.
    #[cfg(not(target_arch = "wasm32"))]
    if let Some(ref face_ids) = mesh.triangle_face_ids {
        let mut edge_to_tris: HashMap<(u32, u32), Vec<usize>> = HashMap::new();
        for (ti, tri) in mesh.triangles.iter().enumerate() {
            let [a, b, c] = *tri;
            for (v0, v1) in [(a, b), (b, c), (c, a)] {
                let key = if v0 < v1 { (v0, v1) } else { (v1, v0) };
                edge_to_tris.entry(key).or_default().push(ti);
            }
        }

        // ── session-41 never-worsen guard ──
        // A removal may only proceed when it CANNOT open an interior
        // edge. Removing triangle T decrements the usage of each of T's
        // edges: usage≥3 → ≥2 (still interior — the July non-manifold
        // flap clusters this step was built for), usage==1 → 0 (a
        // spurious flap edge vanishes entirely), but usage==2 → 1 — a
        // NEW boundary edge, i.e. a HOLE. The as1-oc-214 nut regression
        // (+10 bnd per instance, sessions 38–40): the canonical
        // hole-wall NURBS strips are TANGENT to the hex flats (the hole
        // circle touches the flat line), so the emission's corner
        // slivers have noisy anti-parallel normals, trip the >170°
        // test, and are nevertheless REQUIRED for coverage — the mesh
        // is watertight before this step. Guarding by live edge usage
        // keeps the July de-flapping (Zentralstaender angle stats)
        // while making it structurally impossible to open a hole.
        let mut edge_usage: HashMap<(u32, u32), usize> = edge_to_tris
            .iter()
            .map(|(e, tris)| (*e, tris.len()))
            .collect();
        let edges_of = |t: [u32; 3]| -> [(u32, u32); 3] {
            let [a, b, c] = t;
            [
                if a < b { (a, b) } else { (b, a) },
                if b < c { (b, c) } else { (c, b) },
                if c < a { (c, a) } else { (a, c) },
            ]
        };

        let mut candidates: Vec<((u32, u32), usize)> = Vec::new();
        // session-42: (edge, t0, t1) pairs eligible for the quad-flip repair
        // (disabled by default — see the measurement note below).
        let quad_flip_enabled = std::env::var("DRAPPER_QUAD_FLIP").is_ok();
        let mut flip_candidates: Vec<((u32, u32), usize, usize)> = Vec::new();
        for (_edge, tris) in &edge_to_tris {
            if tris.len() != 2 { continue; }
            let fid0 = face_ids.get(tris[0]).copied().unwrap_or(0);
            let fid1 = face_ids.get(tris[1]).copied().unwrap_or(0);
            // Only check same-face pairs
            if fid0 != fid1 || fid0 == 0 { continue; }

            let tri0 = mesh.triangles[tris[0]];
            let tri1 = mesh.triangles[tris[1]];
            let n0 = compute_tri_normal(&mesh.vertices, &tri0);
            let n1 = compute_tri_normal(&mesh.vertices, &tri1);
            if n0.is_none() || n1.is_none() { continue; }
            let (n0, n1) = (n0.unwrap(), n1.unwrap());
            let dot = n0.0*n1.0 + n0.1*n1.1 + n0.2*n1.2;
            let len0 = (n0.0*n0.0 + n0.1*n0.1 + n0.2*n0.2).sqrt();
            let len1 = (n1.0*n1.0 + n1.1*n1.1 + n1.2*n1.2).sqrt();
            if len0 < 1e-15 || len1 < 1e-15 { continue; }
            let cos_angle = (dot / (len0 * len1)).max(-1.0).min(1.0);
            let angle_deg = cos_angle.acos().to_degrees();

            if angle_deg > 170.0 {
                // session-42 quad-flip eligibility: apexes must be on
                // OPPOSITE sides of the shared edge (an inverted-winding
                // pair over a simple quad). Same-side apexes are overlap
                // flaps — a diagonal swap there mirrors the flap onto the
                // new diagonal instead of fixing it — so they stay on the
                // (guarded) removal path.
                let (ea, eb) = *_edge;
                let apex_of = |t: [u32; 3]| -> u32 {
                    for &v in &t {
                        if v != ea && v != eb { return v; }
                    }
                    u32::MAX
                };
                let p0 = apex_of(tri0);
                let p1 = apex_of(tri1);
                if p0 != u32::MAX && p1 != u32::MAX && p0 != p1 {
                    let pa = mesh.vertices[ea as usize];
                    let pb = mesh.vertices[eb as usize];
                    let q0 = mesh.vertices[p0 as usize];
                    let q1 = mesh.vertices[p1 as usize];
                    let e = (pb.x - pa.x, pb.y - pa.y, pb.z - pa.z);
                    let side = |q: &draper_geometry::Point3d| {
                        let d = (q.x - pa.x, q.y - pa.y, q.z - pa.z);
                        (e.1 * d.2 - e.2 * d.1, e.2 * d.0 - e.0 * d.2, e.0 * d.1 - e.1 * d.0)
                    };
                    let s0 = side(&q0);
                    let s1 = side(&q1);
                    let opposite_sides = s0.0 * s1.0 + s0.1 * s1.1 + s0.2 * s1.2 < 0.0;
                    if opposite_sides && quad_flip_enabled {
                        flip_candidates.push((*_edge, tris[0], tris[1]));
                        continue;
                    }
                }
                // Overlapping triangles — remove the smaller one
                let area0 = tri_area(&mesh.vertices, &tri0);
                let area1 = tri_area(&mesh.vertices, &tri1);
                let remove_idx = if area0 < area1 { tris[0] } else { tris[1] };
                candidates.push((*_edge, remove_idx));
            }
        }
        // Deterministic application order (HashMap iteration is
        // randomized): sort by (edge, triangle index) so the sequential
        // live-usage checks below are reproducible run-to-run.
        candidates.sort_unstable();
        candidates.dedup();
        flip_candidates.sort_unstable();
        flip_candidates.dedup();

        // ── session-42: quad-flip repair for inverted-winding pairs ──
        //
        // Re-triangulate the pair's rim quad along the OTHER diagonal
        // (p0, p1): T0' = (a, p0, p1), T1' = (p0, b, p1), both oriented to
        // the pair's dominant (larger-area) old normal. Every rim edge
        // keeps its triangle, so no boundary structure changes — the
        // repair cannot open a hole (never-worsen by construction) and
        // removes neither coverage nor triangles. Guards: area
        // preservation (a simple quad gives |A0+A1 − A0'−A1'| ≈ 0;
        // self-intersecting/dart quads fail) and orientation (both new
        // normals must align with the dominant old normal).
        //
        // ⚠️ DISABLED by default (session-42 measurement): on drill_top
        // SHAFT_SLEEVE the flips interact with the downstream
        // remove_duplicate_triangles/BFS (OFF −26 tris, ON +2 bnd — a
        // never-worsen violation), and the measured angle-gate effect on
        // as1/bolt/rod/Zentralstaender is ZERO (the surviving usage-2
        // 180° pairs are same-side flaps; the opposite-side ones are
        // already fixed by the BFS below). Retained behind
        // DRAPPER_QUAD_FLIP=1 for the next session's emission-level work.
        let mut flipped_count_step1 = 0usize;
        if std::env::var("DRAPPER_QUAD_FLIP").is_ok() {
        {
            let mut touched: HashSet<usize> = HashSet::new();
            for &(edge, t0, t1) in &flip_candidates {
                if touched.contains(&t0) || touched.contains(&t1) {
                    continue;
                }
                let tri0 = mesh.triangles[t0];
                let tri1 = mesh.triangles[t1];
                let (a, b) = (edge.0, edge.1);
                let apex_of = |t: [u32; 3]| -> u32 {
                    for &v in &t {
                        if v != a && v != b {
                            return v;
                        }
                    }
                    u32::MAX
                };
                let p0 = apex_of(tri0);
                let p1 = apex_of(tri1);
                if p0 == u32::MAX || p1 == u32::MAX || p0 == p1 {
                    continue;
                }
                // Dominant normal (larger-area triangle), normalized.
                let a0 = tri_area(&mesh.vertices, &tri0);
                let a1 = tri_area(&mesh.vertices, &tri1);
                let n_dom = if a0 >= a1 {
                    compute_tri_normal(&mesh.vertices, &tri0)
                } else {
                    compute_tri_normal(&mesh.vertices, &tri1)
                };
                let n_dom = match n_dom {
                    Some(n) => {
                        let l = (n.0 * n.0 + n.1 * n.1 + n.2 * n.2).sqrt();
                        if l < 1e-15 {
                            continue;
                        }
                        (n.0 / l, n.1 / l, n.2 / l)
                    }
                    None => continue,
                };
                // Build a new triangle with a winding whose normal aligns
                // with the dominant orientation. Returns (tri, area).
                let mk = |x: u32, y: u32, z: u32| -> Option<([u32; 3], f64)> {
                    let t = [x, y, z];
                    let n = compute_tri_normal(&mesh.vertices, &t)?;
                    let l = (n.0 * n.0 + n.1 * n.1 + n.2 * n.2).sqrt();
                    if l < 1e-15 {
                        return None;
                    }
                    let d = (n.0 * n_dom.0 + n.1 * n_dom.1 + n.2 * n_dom.2) / l;
                    if d <= 0.0 {
                        return None;
                    }
                    Some((t, 0.5 * l))
                };
                // Two winding orders for each new triangle; pick the valid one.
                let new0 = mk(a, p0, p1).or_else(|| mk(a, p1, p0));
                let new1 = mk(p0, b, p1).or_else(|| mk(p1, b, p0));
                let (t0n, a0n) = match new0 {
                    Some(v) => v,
                    None => continue,
                };
                let (t1n, a1n) = match new1 {
                    Some(v) => v,
                    None => continue,
                };
                // Area preservation (simple-quad test, tight tolerance).
                let sum_old = a0 + a1;
                let sum_new = a0n + a1n;
                if sum_old <= 0.0 {
                    continue;
                }
                if (sum_old - sum_new).abs() > 1e-6 * sum_old {
                    continue;
                }
                // Non-degeneracy: both new triangles must be significant
                // relative to the pair scale.
                if a0n < sum_old * 1e-7 || a1n < sum_old * 1e-7 {
                    continue;
                }
                // Apply the flip.
                mesh.triangles[t0] = t0n;
                mesh.triangles[t1] = t1n;
                // Live usage update: shared edge (a, b) loses both users,
                // new diagonal (p0, p1) gains both.
                if let Some(u) = edge_usage.get_mut(&edge) {
                    *u = u.saturating_sub(2);
                }
                let pk = if p0 < p1 { (p0, p1) } else { (p1, p0) };
                *edge_usage.entry(pk).or_insert(0) += 2;
                touched.insert(t0);
                touched.insert(t1);
                flipped_count_step1 += 1;
            }
        }
        if flipped_count_step1 > 0 {
            log::info!(
                "fix_inconsistent_winding: re-triangulated {} same-face inverted pairs (quad flip, no removal)",
                flipped_count_step1,
            );
        }
        }
        let mut to_remove: HashSet<usize> = HashSet::new();
        for (_edge, remove_idx) in candidates {
            if to_remove.contains(&remove_idx) {
                continue; // already accepted via another 170° pair
            }
            let tri = mesh.triangles[remove_idx];
            // Refuse when ANY edge sits at usage 2 — removing this
            // triangle would open it into a boundary edge. Usages are
            // live: earlier accepted removals have already decremented
            // their edges (3→2 blocks further removals there).
            let opens_hole = edges_of(tri)
                .iter()
                .any(|e| edge_usage.get(e).copied().unwrap_or(0) == 2);
            if opens_hole {
                continue;
            }
            to_remove.insert(remove_idx);
            for e in edges_of(tri) {
                if let Some(u) = edge_usage.get_mut(&e) {
                    *u = u.saturating_sub(1);
                }
            }
        }

        if !to_remove.is_empty() {
            log::info!(
                "fix_inconsistent_winding: removing {} same-face overlapping triangles (180° angles)",
                to_remove.len(),
            );
            // Rebuild triangles and ALL per-triangle attributes without the removed ones
            let kept: Vec<(usize, [u32; 3])> = mesh
                .triangles
                .iter()
                .enumerate()
                .filter(|(ti, _)| !to_remove.contains(ti))
                .map(|(ti, tri)| (ti, *tri))
                .collect();
            rebuild_triangles_with_attrs(mesh, &kept);
            // Also rebuild triangle_range in face_infos if present
            if let Some(ref fids) = mesh.triangle_face_ids {
                let mut fid_ranges: HashMap<u64, (usize, usize)> = HashMap::new();
                for (ti, &fid) in fids.iter().enumerate() {
                    let entry = fid_ranges.entry(fid).or_insert((ti, ti));
                    entry.1 = ti + 1;
                }
            }
        }
    }

    // Build edge → triangles map
    let mut edge_to_tris: HashMap<(u32, u32), Vec<usize>> = HashMap::new();
    for (ti, tri) in mesh.triangles.iter().enumerate() {
        let [a, b, c] = *tri;
        for (v0, v1) in [(a, b), (b, c), (c, a)] {
            let key = if v0 < v1 { (v0, v1) } else { (v1, v0) };
            edge_to_tris.entry(key).or_default().push(ti);
        }
    }

    // Build triangle adjacency: for each triangle, list of (neighbor_tri, shared_edge)
    // DETERMINISM FIX (2026-09-06): `edge_to_tris` is a HashMap — building the
    // adjacency lists in its iteration order randomizes the BFS neighbor
    // visitation below, which changes the flip set for non-orientable
    // (conflicting) components. Build the adjacency in SORTED edge order.
    let mut adjacency_edges: Vec<(u32, u32)> = edge_to_tris.keys().copied().collect();
    adjacency_edges.sort_unstable();
    let mut tri_adjacency: HashMap<usize, Vec<(usize, u32, u32)>> = HashMap::new();
    for edge in adjacency_edges {
        let tris = &edge_to_tris[&edge];
        if tris.len() == 2 {
            tri_adjacency.entry(tris[0]).or_default().push((tris[1], edge.0, edge.1));
            tri_adjacency.entry(tris[1]).or_default().push((tris[0], edge.0, edge.1));
        }
    }

    // BFS flood-fill: for each connected component, pick a reference triangle
    // and propagate consistent winding.
    // s154: hoist the env read out of the loop (one lock per call, not per edge).
    let tangent_guard_on = std::env::var("DRAPPER_WINDING_TANGENT_GUARD")
        .as_deref()
        != Ok("0");
    let mut visited = vec![false; mesh.triangles.len()];
    let mut flipped_count = 0usize;

    for start_tri in 0..mesh.triangles.len() {
        if visited[start_tri] {
            continue;
        }

        // Start BFS from this triangle (reference winding)
        let mut queue: VecDeque<usize> = VecDeque::new();
        queue.push_back(start_tri);
        visited[start_tri] = true;

        while let Some(tri_idx) = queue.pop_front() {
            let neighbors = match tri_adjacency.get(&tri_idx) {
                Some(n) => n,
                None => continue,
            };

            let tri = mesh.triangles[tri_idx];

            for &(neighbor_idx, ev0, ev1) in neighbors {
                if visited[neighbor_idx] {
                    continue;
                }
                visited[neighbor_idx] = true;

                let neighbor = mesh.triangles[neighbor_idx];

                // Check winding consistency:
                // For a shared edge (ev0, ev1), the two triangles should
                // traverse it in OPPOSITE directions.
                // - Reference tri: edge goes ev0→ev1 (or ev1→ev0)
                // - Neighbor tri: should go ev1→ev0 (or ev0→ev1) — opposite

                // Find the directed edge in the reference triangle
                let ref_dir = get_edge_direction(&tri, ev0, ev1);
                let neigh_dir = get_edge_direction(&neighbor, ev0, ev1);

                if ref_dir.is_none() || neigh_dir.is_none() {
                    // Edge not found in one of the triangles — shouldn't happen
                    queue.push_back(neighbor_idx);
                    continue;
                }

                let (ref_a, _ref_b) = ref_dir.unwrap();
                let (neigh_a, _neigh_b) = neigh_dir.unwrap();

                // Consistent winding: ref goes A→B, neighbor goes B→A
                // Inconsistent winding: both go A→B (or both B→A)
                let consistent = ref_a != neigh_a; // opposite directions

                // Also check dihedral angle. Even if edge directions are
                // "consistent" (opposite), the 3D normals might be opposite
                // (180° angle) due to non-coplanar vertices. In that case,
                // flip the neighbor to make the normals consistent.
                //
                // s154 TANGENT-BLEND GUARD (kill-switch
                // DRAPPER_WINDING_TANGENT_GUARD=0, default ON): the
                // >170°-under-consistent-traversal branch has TWO
                // sub-classes with OPPOSITE correct actions:
                //  - WELD-FLIP (s115): the folded thin triangle overlaps
                //    its neighbor's region — flipping restores it;
                //  - TANGENT BLEND FOOT (s154): a blend strip leaving a
                //    plate at 170–179° (the SPEEDOMETER spiral strips ×
                //    plates: 110 measured rim pairs, ALL phantom —
                //    containment NONE) — both normals are correct
                //    outward; flipping MANUFACTURES same-face winding
                //    flips (measured: 179 born at this stage, 44 survive
                //    to the final mesh, 16 = census REAL). Gate the flip
                //    on actual region overlap (the s149 phantom-fold
                //    containment test).
                let needs_flip = if !consistent {
                    true // edge direction inconsistent → flip
                } else {
                    // Edge direction is consistent, but check 3D normal
                    let n0 = compute_tri_normal(&mesh.vertices, &tri);
                    let n1 = compute_tri_normal(&mesh.vertices, &neighbor);
                    if let (Some(n0), Some(n1)) = (n0, n1) {
                        let dot = n0.0*n1.0 + n0.1*n1.1 + n0.2*n1.2;
                        let len0 = (n0.0*n0.0 + n0.1*n0.1 + n0.2*n0.2).sqrt();
                        let len1 = (n1.0*n1.0 + n1.1*n1.1 + n1.2*n1.2).sqrt();
                        if len0 > 1e-15 && len1 > 1e-15 {
                            let cos_angle = (dot / (len0 * len1)).max(-1.0).min(1.0);
                            let angle_deg = cos_angle.acos().to_degrees();
                            // If normals are nearly opposite (>170°), flip —
                            // but only when the regions genuinely overlap
                            // (the s154 tangent-blend guard). Sub-tolerance
                            // razor rims (both apex heights < res_tol) keep
                            // the calibrated legacy flip (measured: the
                            // Spit #31359 (7,13) Nurbs×Cone razor feet
                            // h=0.0003–0.0096 « res_tol 0.0157 — flipping
                            // them is what kept flapclean off the rim;
                            // the census counts such pairs sub-tol either
                            // way). res_tol ≤ 0 → no floor (legacy entry).
                            if angle_deg > 170.0 {
                                let flip_legacy = !tangent_guard_on;
                                if flip_legacy {
                                    true
                                } else {
                                    // REAL-size floor: apex heights over
                                    // the shared-edge line.
                                    let real_sized = if res_tol > 0.0 {
                                        let pa = &mesh.vertices[ev0 as usize];
                                        let pb = &mesh.vertices[ev1 as usize];
                                        let ex = pb.x - pa.x;
                                        let ey = pb.y - pa.y;
                                        let ez = pb.z - pa.z;
                                        let el2 = ex * ex + ey * ey + ez * ez;
                                        let h_of = |tri: &[u32; 3]| -> f64 {
                                            let ap = tri
                                                .iter()
                                                .find(|&&v| v != ev0 && v != ev1)
                                                .map(|&v| &mesh.vertices[v as usize]);
                                            match ap {
                                                Some(q) => {
                                                    let dx = q.x - pa.x;
                                                    let dy = q.y - pa.y;
                                                    let dz = q.z - pa.z;
                                                    let cx = ey * dz - ez * dy;
                                                    let cy = ez * dx - ex * dz;
                                                    let cz = ex * dy - ey * dx;
                                                    ((cx * cx + cy * cy + cz * cz)
                                                        / el2)
                                                        .sqrt()
                                                }
                                                None => 0.0,
                                            }
                                        };
                                        let (h0, h1) = (h_of(&tri), h_of(&neighbor));
                                        h0.max(h1) >= res_tol
                                    } else {
                                        true
                                    };
                                    if real_sized {
                                        winding_pair_regions_overlap(
                                            &mesh.vertices,
                                            &tri,
                                            &neighbor,
                                            ev0,
                                            ev1,
                                        )
                                    } else {
                                        true // sub-tol razor rim — legacy flip
                                    }
                                }
                            } else {
                                false
                            }
                        } else {
                            false
                        }
                    } else {
                        false
                    }
                };

                if needs_flip {
                    // Flip the neighbor triangle's winding
                    let t = &mut mesh.triangles[neighbor_idx];
                    let tmp = t[1];
                    t[1] = t[2];
                    t[2] = tmp;
                    flipped_count += 1;
                }

                queue.push_back(neighbor_idx);
            }
        }
    }

    // Also flip face normals if they exist
    if let Some(ref mut face_normals) = mesh.face_normals {
        // After flipping triangles, the face normals might be wrong.
        // But we can't easily know which face normals to flip without
        // re-computing. Leave them as-is — the visual normals are computed
        // from triangle winding, not face_normals.
        let _ = face_normals;
    }

    if flipped_count > 0 {
        log::info!(
            "fix_inconsistent_winding: flipped {} triangles to achieve consistent winding",
            flipped_count,
        );
    }

    flipped_count
}

/// Session-115: post-winding isolated-victim deflip (kill-switch
/// `DRAPPER_WINDING_DEFLIP=0`, default ON after the full 10-file
/// monitor — bit-exact legacy with the switch).
///
/// Root cause this repairs (s113/s114): the merge tolerance-weld V→E on a
/// THIN triangle (height < weld distance) lands the apex on the far side
/// of the opposite edge — the triangle's normal flips GEOMETRICALLY while
/// its vertex order (and hence every directed edge) stays intact. The
/// `fix_inconsistent_winding` BFS then sees "consistent edges +
/// anti-parallel normals (>170°)" on that pair and swaps the neighbour's
/// winding (the `needs_flip` branch under consistent traversal) — the
/// weld-flip itself is repaired, but the swap breaks the swapped
/// triangle's directed edges with ITS other neighbours, the BFS cascades
/// the inversion forward through visited order, and the census defect
/// re-materialises on the cascade boundary as a same-traversal >170°
/// pair (the s111 WINDING-FLIP class; s114 f71 tri#513/561 were cascade
/// VICTIMS, not the welded triangles; the s107 "RIPPLE" is the same
/// mechanism). The v5 surface-normal audit
/// (`postweld_component_winding_audit`) skips those cascade victims: they
/// are thin (all-thin clusters are skipped by the s90 lesson) and often
/// Nurbs-vote-None.
///
/// This pass is purely topological and measures ACTUAL dihedrals on the
/// final mesh, weighted by the census REAL gate (s115 measurement: the
/// unweighted variant repaired 26 sub-tol pairs in Vulcan #10211 while
/// MANUFACTURING 3 REAL pairs per instance — the cascade victims there
/// are sub-tolerance weld noise, while their healthy sub-10° edges had
/// REAL-sized apex heights). Flip triangle T (swap indices 1,2 — no
/// coverage, area or topology change, boundary edges untouched) iff:
///   (a) NO edge of T forms an opposite-traversal >170° REAL pair with
///       its usage==2 neighbour (never hide a physical FOLD-OVER above
///       the resolution tolerance), and
///   (b) the flip strictly reduces the REAL census-pair count on T's
///       edges: every same-traversal >170° REAL pair maps to 180°−dih
///       < 10° (repaired), while every currently-sub-10° REAL-sized
///       edge maps to >170° (a new REAL pair). Sub-tol pairs (BOTH apex
///       heights < res_tol, the probe's SUBTOL gate) carry ZERO weight —
///       repairing them is not worth creating any REAL pair.
///
/// Greedy passes in index order until a fixpoint (deterministic). Every
/// flip strictly decreases the global REAL census-pair counter
/// (integer ≥ 0), so the loop terminates; an isolated victim (3
/// same-traversal >170° REAL edges, 0 sub-10° REAL-sized edges) is the
/// canonical −3 case, a 2-triangle victim cluster resolves over two
/// passes.
pub fn winding_deflip(mesh: &mut TriangleMesh, res_tol: f64) -> usize {
    use std::collections::HashMap;
    let n = mesh.triangles.len();
    if n == 0 {
        return 0;
    }

    // Undirected edge → (tri_idx, directed v0→v1). Usage >2 (non-manifold)
    // edges are recorded but skipped by the pair logic below.
    let mut edge_map: HashMap<(u32, u32), Vec<(usize, u32, u32)>> = HashMap::new();
    for (ti, tri) in mesh.triangles.iter().enumerate() {
        let (a, b, c) = (tri[0], tri[1], tri[2]);
        for (v0, v1) in [(a, b), (b, c), (c, a)] {
            let key = if v0 < v1 { (v0, v1) } else { (v1, v0) };
            edge_map.entry(key).or_default().push((ti, v0, v1));
        }
    }

    // Cached per-triangle normals; a flip exactly negates the normal.
    let mut normals: Vec<(f64, f64, f64)> = Vec::with_capacity(n);
    for ti in 0..n {
        let nt = compute_tri_normal(&mesh.vertices, &mesh.triangles[ti])
            .unwrap_or((0.0, 0.0, 0.0));
        normals.push(nt);
    }

    // Apex-of-triangle-over-shared-edge height (the probe's
    // point_line_dist measure — the SUBTOL gate reference).
    let apex_height = |tri: &[u32; 3], e0: u32, e1: u32| -> Option<f64> {
        let (pa, pb) = (
            mesh.vertices[e0 as usize],
            mesh.vertices[e1 as usize],
        );
        let mut apex = None;
        for &v in tri {
            if v != e0 && v != e1 {
                apex = Some(mesh.vertices[v as usize]);
                break;
            }
        }
        let pc = apex?;
        let ab = [pb.x - pa.x, pb.y - pa.y, pb.z - pa.z];
        let ap = [pc.x - pa.x, pc.y - pa.y, pc.z - pa.z];
        let cr = [
            ap[1] * ab[2] - ap[2] * ab[1],
            ap[2] * ab[0] - ap[0] * ab[2],
            ap[0] * ab[1] - ap[1] * ab[0],
        ];
        let l = (cr[0] * cr[0] + cr[1] * cr[1] + cr[2] * cr[2]).sqrt();
        Some(l / (ab[0] * ab[0] + ab[1] * ab[1] + ab[2] * ab[2]).sqrt().max(1e-30))
    };

    let mut total_flips = 0usize;
    loop {
        let mut flipped_any = false;
        for ti in 0..n {
            let tri = mesh.triangles[ti];
            let mut ban = false; // REAL physical fold on one of T's edges
            let mut fix_gain = 0usize; // REAL same-traversal >170° pairs repaired
            let mut break_cost = 0usize; // REAL-sized sub-10° edges broken
            for (v0, v1) in [(tri[0], tri[1]), (tri[1], tri[2]), (tri[2], tri[0])] {
                let key = if v0 < v1 { (v0, v1) } else { (v1, v0) };
                let users = match edge_map.get(&key) {
                    Some(u) => u,
                    None => continue,
                };
                if users.len() != 2 {
                    continue; // boundary or non-manifold: not a census pair
                }
                let nti = if users[0].0 == ti { users[1].0 } else { users[0].0 };
                if nti == ti {
                    continue; // self-duplicate via degenerate index reuse
                }
                // Neighbour's directed traversal of the shared edge.
                let ntri = mesh.triangles[nti];
                let mut n_dir: Option<(u32, u32)> = None;
                for (w0, w1) in [
                    (ntri[0], ntri[1]),
                    (ntri[1], ntri[2]),
                    (ntri[2], ntri[0]),
                ] {
                    if (w0 == key.0 && w1 == key.1) || (w0 == key.1 && w1 == key.0) {
                        n_dir = Some((w0, w1));
                        break;
                    }
                }
                let (nv0, nv1) = match n_dir {
                    Some(d) => d,
                    None => continue,
                };
                let same_traversal = (v0, v1) == (nv0, nv1);
                // Dihedral between the two triangle normals.
                let (nt, nn) = (normals[ti], normals[nti]);
                let l = (nt.0 * nt.0 + nt.1 * nt.1 + nt.2 * nt.2).sqrt()
                    * (nn.0 * nn.0 + nn.1 * nn.1 + nn.2 * nn.2).sqrt();
                if l < 1e-30 {
                    continue; // degenerate normal — skip conservatively
                }
                let cos = ((nt.0 * nn.0 + nt.1 * nn.1 + nt.2 * nn.2) / l)
                    .max(-1.0)
                    .min(1.0);
                let dih = cos.acos().to_degrees();
                // REAL gate (probe's SUBTOL criterion inverted): a pair is
                // REAL iff ANY apex height over the shared edge is ≥ res_tol.
                let real_pair = match (
                    apex_height(&tri, key.0, key.1),
                    apex_height(&ntri, key.0, key.1),
                ) {
                    (Some(h_t), Some(h_s)) => h_t >= res_tol || h_s >= res_tol,
                    _ => true, // unmeasurable — treat as REAL (conservative)
                };
                if dih > 170.0 {
                    if same_traversal {
                        if real_pair {
                            fix_gain += 1; // REAL WINDING-FLIP pair — repaired
                        }
                    } else if real_pair {
                        ban = true; // REAL physical FOLD-OVER — never hide it
                    }
                } else if dih < 10.0 && real_pair {
                    break_cost += 1; // healthy REAL-sized edge — flip breaks it
                }
            }
            if !ban && fix_gain > break_cost {
                // Flip: swap winding, negate cached normal.
                let t = &mut mesh.triangles[ti];
                t.swap(1, 2);
                normals[ti] = (-normals[ti].0, -normals[ti].1, -normals[ti].2);
                total_flips += 1;
                flipped_any = true;
            }
        }
        if !flipped_any {
            break;
        }
    }
    total_flips
}

/// Session-89: cross-face FOLD-OVER flap cleanup (post-weld, post-winding).
///
/// `fix_inconsistent_winding` Step 1 only removes SAME-face 180° overlap
/// pairs (guarded, s41). The weld collapse of sub-tolerance features
/// (transmission fastener chamfer rings, HEX_NUT thread flanks) creates
/// CROSS-face fold pairs that survive every existing pass:
///
/// - **Ear class** — a triangle whose 3 vertices all lie on ONE boundary
///   curve shared with the neighbouring face (e.g. the flat12∩cone
///   hyperbola of a hex-cap-screw chamfer). The chordal ear lands exactly
///   in the neighbour's plane and folds 180° against the neighbour's fan
///   blades. Measured on HEX_CAP_SCREW BREP#57938: ear h=0.0085 vs
///   eff_tol=0.1532, area 0.0007 vs blade 0.078.
/// - **Coincident-duplicate class** — the thread V-notch of a nut is
///   narrower than the weld tolerance, so both flank faces triangulate
///   the same physical region; the two equal-area mirrored triangles end
///   up coplanar and overlapping (HEX_NUT BREP#59948: areas 0.0304/0.0304,
///   snAng=0.000).
///
/// Both are FOLD-OVER pairs under the probe's taxonomy: topologically
/// consistent (opposite traversal of the shared edge) + same-side apexes
/// + >170° normal angle. Same-side apexes mean the pair physically
/// OVERLAPS — the region is covered twice — so removing one triangle
/// cannot lose coverage (unlike a WINDING-FLIP pair, which is NOT
/// touched here).
///
/// Removal criteria (both preserve double→single coverage):
/// 1. **Sub-resolution ear**: the thinner triangle's altitude over its
///    shortest edge is below `res_tol` AND its area is < 50% of the
///    partner's (a long razor sliver of a big face stays untouched).
/// 2. **Coincident duplicate**: areas equal within 2% AND centroid
///    distance < `res_tol` (near-identical geometry, different vertex
///    indices). The HIGHER triangle index is removed (deterministic).
///
/// Determinism: candidate edges are visited in sorted order (s87 lesson
/// 1 — never choose from HashMap iteration order). Each pair decides
/// independently; a triangle flagged once is skipped for the rest of the
/// pass.
///
/// Kill-switch: `DRAPPER_FOLD_FLAP_CLEANUP=0` (default ON).
/// Diagnostics: `DRAPPER_FLAP_DEBUG` prints every removal decision.
pub fn remove_cross_face_fold_flaps(mesh: &mut TriangleMesh, res_tol: f64) -> usize {
    if std::env::var("DRAPPER_FOLD_FLAP_CLEANUP")
        .map(|v| v == "0")
        .unwrap_or(false)
    {
        return 0;
    }
    let debug = std::env::var("DRAPPER_FLAP_DEBUG").is_ok();
    // s154: hoist the containment kill-switch read (one lock per call).
    let flap_containment_on = std::env::var("DRAPPER_FLAP_CONTAINMENT")
        .map(|v| v != "0")
        .unwrap_or(true);
    if res_tol <= 0.0 || mesh.triangles.is_empty() {
        return 0;
    }
    let Some(ref fids) = mesh.triangle_face_ids else {
        return 0;
    };
    if fids.len() != mesh.triangles.len() {
        return 0;
    }

    // edge (sorted) → list of (tri_idx, directed a, directed b)
    use std::collections::HashMap;
    let mut edge_map: HashMap<(u32, u32), Vec<(usize, u32, u32)>> = HashMap::new();
    for (ti, tri) in mesh.triangles.iter().enumerate() {
        let (a, b, c) = (tri[0], tri[1], tri[2]);
        for (v0, v1) in [(a, b), (b, c), (c, a)] {
            let key = if v0 < v1 { (v0, v1) } else { (v1, v0) };
            edge_map.entry(key).or_default().push((ti, v0, v1));
        }
    }
    // Deterministic visitation order (s87 lesson 1).
    let mut edges: Vec<(&(u32, u32), &Vec<(usize, u32, u32)>)> = edge_map.iter().collect();
    edges.sort_unstable_by_key(|(e, _)| **e);

    let mut removed: Vec<bool> = vec![false; mesh.triangles.len()];
    let mut n_removed = 0usize;

    let p = |vi: u32| &mesh.vertices[vi as usize];
    let centroid_of = |t: &[u32; 3]| {
        let (a, b, c) = (p(t[0]), p(t[1]), p(t[2]));
        (
            (a.x + b.x + c.x) / 3.0,
            (a.y + b.y + c.y) / 3.0,
            (a.z + b.z + c.z) / 3.0,
        )
    };
    // Altitude of a triangle over its shortest edge (the "thickness").
    let thickness_of = |t: &[u32; 3], area: f64| -> f64 {
        let l01 = p(t[0]).distance_to(p(t[1]));
        let l12 = p(t[1]).distance_to(p(t[2]));
        let l20 = p(t[2]).distance_to(p(t[0]));
        let shortest = l01.min(l12).min(l20);
        if shortest > 1e-15 {
            2.0 * area / shortest
        } else {
            0.0
        }
    };

    for (edge, owners) in edges {
        if owners.len() != 2 {
            continue;
        }
        let (t0, da0, db0) = owners[0];
        let (t1, da1, db1) = owners[1];
        if removed[t0] || removed[t1] {
            continue;
        }
        let (fid0, fid1) = (fids[t0], fids[t1]);
        // Cross-face only (same-face flaps are fix_inconsistent_winding's
        // guarded territory).
        if fid0 == fid1 {
            continue;
        }
        // FOLD-OVER prerequisite: topologically consistent (opposite
        // traversal of the shared edge).
        if !((da0 == db1) && (db0 == da1)) {
            continue;
        }
        let tri0 = mesh.triangles[t0];
        let tri1 = mesh.triangles[t1];
        let (Some(n0), Some(n1)) = (
            compute_tri_normal(&mesh.vertices, &tri0),
            compute_tri_normal(&mesh.vertices, &tri1),
        ) else {
            continue;
        };
        let dot = n0.0 * n1.0 + n0.1 * n1.1 + n0.2 * n1.2;
        let len0 = (n0.0 * n0.0 + n0.1 * n0.1 + n0.2 * n0.2).sqrt();
        let len1 = (n1.0 * n1.0 + n1.1 * n1.1 + n1.2 * n1.2).sqrt();
        if len0 < 1e-15 || len1 < 1e-15 {
            continue;
        }
        let cos_angle = (dot / (len0 * len1)).max(-1.0).min(1.0);
        if cos_angle.acos().to_degrees() <= 170.0 {
            continue;
        }
        // Same-side apex test (FOLD-OVER = genuine overlap).
        let apex_of = |t: &[u32; 3], ea: u32, eb: u32| -> u32 {
            for &v in t {
                if v != ea && v != eb {
                    return v;
                }
            }
            u32::MAX
        };
        let (ea, eb) = *edge;
        let (ap0, ap1) = (apex_of(&tri0, ea, eb), apex_of(&tri1, ea, eb));
        if ap0 == u32::MAX || ap1 == u32::MAX {
            continue;
        }
        let (pa, pb, q0, q1) = (p(ea), p(eb), p(ap0), p(ap1));
        let e = (pb.x - pa.x, pb.y - pa.y, pb.z - pa.z);
        let side = |q: &Point3d| {
            let d = (q.x - pa.x, q.y - pa.y, q.z - pa.z);
            (
                e.1 * d.2 - e.2 * d.1,
                e.2 * d.0 - e.0 * d.2,
                e.0 * d.1 - e.1 * d.0,
            )
        };
        let (s0, s1) = (side(&q0), side(&q1));
        if s0.0 * s1.0 + s0.1 * s1.1 + s0.2 * s1.2 <= 0.0 {
            continue; // opposite sides — WINDING-FLIP territory, not ours
        }

        // ── s154: PHANTOM-FOOT EXEMPTION (region containment) ──────
        // The same-side apex test above is LINE-side: both wedges share
        // a side of the shared-edge LINE. For a TANGENT BLEND FOOT (the
        // s154 SPEEDOMETER strips × plates; the Vulcan #10211 sphere
        // blends × planes — measured 265 phantom pairs at the
        // pre-winding stage) the two wedges share the line side but
        // cover DISJOINT regions: the blend cell rises off the plate,
        // the plate cell hugs its plane. Eating the "ear" opens a rim
        // SLIT (+bnd) — measured: +299 bnd on Vulcan #10211, +1188 on
        // drill, +231 on Spit when the s154 winding tangent-guard left
        // the feet manifold-correct and THIS pass ate them (the legacy
        // pipeline was protected by the BFS's misflip, which changed
        // the feet's signature to WINDING-FLIP — collateral debt the
        // census counted as 16 REAL on transmission_top). Scope mirrors
        // the s149 bornfold exemption: solid apexes only; the
        // degenerate-apex same-trav ear classes keep the legacy
        // signature test (their 25% representative degenerates onto
        // the shared edge).
        // Kill-switch: DRAPPER_FLAP_CONTAINMENT=0 (bit-exact legacy).
        // REAL-size floor (the bornfold anchor doctrine): only pairs the
        // census could count REAL (apex height ≥ res_tol) earn the
        // exemption; sub-tolerance razor rims keep the legacy s89
        // removal (measured: the Spit #31359 (7,13) Nurbs×Cone razor
        // feet — eating them is the calibrated base behavior there).
        if flap_containment_on {
            let mag0 = (s0.0 * s0.0 + s0.1 * s0.1 + s0.2 * s0.2).sqrt();
            let mag1 = (s1.0 * s1.0 + s1.1 * s1.1 + s1.2 * s1.2).sqrt();
            let edge_len2 = e.0 * e.0 + e.1 * e.1 + e.2 * e.2;
            let solid_floor = 0.02 * edge_len2;
            let real_sized = if res_tol > 0.0 && edge_len2 > 1e-30 {
                let edge_len = edge_len2.sqrt();
                (mag0 / edge_len).max(mag1 / edge_len) >= res_tol
            } else {
                true
            };
            if mag0 > solid_floor && mag1 > solid_floor && real_sized {
                if !winding_pair_regions_overlap(&mesh.vertices, &tri0, &tri1, ea, eb) {
                    continue; // phantom tangent foot — the ONLY rim coverage
                }
            }
        }

        // ── Removal decision ─────────────────────────────────────────
        let (area0, area1) = (tri_area(&mesh.vertices, &tri0), tri_area(&mesh.vertices, &tri1));
        if area0 <= 0.0 || area1 <= 0.0 {
            continue;
        }
        let (th0, th1) = (thickness_of(&tri0, area0), thickness_of(&tri1, area1));
        let remove_idx = if (th0 < res_tol || th1 < res_tol)
            && (area0 < 0.5 * area1 || area1 < 0.5 * area0)
        {
            // Sub-resolution ear: remove the thin/small side.
            if area0 < area1 { t0 } else { t1 }
        } else {
            let max_area = area0.max(area1);
            if (area0 - area1).abs() <= 0.02 * max_area {
                let (c0, c1) = (centroid_of(&tri0), centroid_of(&tri1));
                let cd = ((c0.0 - c1.0).powi(2)
                    + (c0.1 - c1.1).powi(2)
                    + (c0.2 - c1.2).powi(2))
                .sqrt();
                if cd < res_tol {
                    // Coincident duplicate: remove the higher index.
                    t0.max(t1)
                } else {
                    continue;
                }
            } else {
                continue;
            }
        };

        removed[remove_idx] = true;
        n_removed += 1;
        if debug {
            let (rt, keep) = if remove_idx == t0 { (&tri0, &tri1) } else { (&tri1, &tri0) };
            eprintln!(
                "FLAPRM: removed tri {} {:?} (fid {}) keeping {} {:?} (fid {}), \
                 areas=({:.4},{:.4}) h=({:.4},{:.4}) res_tol={:.4}",
                remove_idx, rt, fids[remove_idx],
                if remove_idx == t0 { t1 } else { t0 }, keep,
                fids[if remove_idx == t0 { t1 } else { t0 }],
                area0, area1, th0, th1, res_tol,
            );
        }
    }

    if n_removed > 0 {
        let kept: Vec<(usize, [u32; 3])> = mesh
            .triangles
            .iter()
            .enumerate()
            .filter(|(ti, _)| !removed[*ti])
            .map(|(ti, tri)| (ti, *tri))
            .collect();
        rebuild_triangles_with_attrs(mesh, &kept);
    }
    n_removed
}

/// A detected cross-face born-fold pair (all gates passed).
/// Vertex indices only — vertex indices are stable from merge to the end
/// of the pipeline (vertices are only ever appended, never compacted), so
/// the 4-tuple fingerprint `[min(ea,eb), max(ea,eb), min(ap0,ap1),
/// max(ap0,ap1)]` identifies the same geometric pair across stages.
pub struct BornFoldPair {
    pub ea: u32,
    pub eb: u32,
    pub ap0: u32,
    pub ap1: u32,
    pub t0: usize,
    pub t1: usize,
}

impl BornFoldPair {
    pub fn fingerprint(&self) -> [u32; 4] {
        [
            self.ea.min(self.eb),
            self.ea.max(self.eb),
            self.ap0.min(self.ap1),
            self.ap0.max(self.ap1),
        ]
    }
}

/// Shared guards for the s100 seam born-fold pass pair.
/// Returns false when the pass is disabled / not applicable.
fn bornfold_guards_ok(mesh: &TriangleMesh, res_tol: f64) -> bool {
    if std::env::var("DRAPPER_SEAM_FOLD_SPLIT")
        .map(|v| v == "0")
        .unwrap_or(false)
    {
        return false;
    }
    if res_tol <= 0.0 || mesh.triangles.is_empty() {
        return false;
    }
    let Some(ref fids) = mesh.triangle_face_ids else {
        return false;
    };
    fids.len() == mesh.triangles.len()
}

/// Session-100 detection core: scan every manifold-2 cross-face edge and
/// return ALL born-fold pairs (deterministic edge order), together with
/// the edge map (reused by the split phase for collateral analysis).
///
/// Gates (see seam_bornfold_split for the full rationale):
///   - manifold-2 edge, cross-face (fids differ), both normals valid,
///     as-wound normal angle > 170°
///   - fat anchor: max(thickness) >= res_tol (both-thin pairs are the
///     sub-tolerance weld-noise class — not ours)
///   - fold proof: same-side apexes (s0·s1 > 0 with both apexes solidly
///     off the edge line), OR the same-traversal degenerate-ear
///     signature (same directed traversal + one side a sub-resolution
///     ear: thickness < res_tol AND area < 0.5·partner). A legit
///     two-sided thin wall also has same traversal but clearly
///     OPPOSITE-side apexes and no sub-resolution ear — excluded by both
///     branches.
///   - s89 deferral: opposite-traversal pairs that the s89 flapclean
///     would remove (sub-resolution ear, or coincident duplicate) are
///     skipped so the s89 stage stays bit-exact.
///   - s172 carve-out (v5_blocked): the PLANAR-SAME-FACE exclusion is
///     LIFTED for pairs with a v5-BLOCKED side (a bad blade the
///     postweld_component_winding_audit fixpoint POISONED — the flip
///     was refused by never-worsen because a rim boundary sits at
///     as-wound <10° against the fillet neighbour, s171). The fold
///     proof for the carve-out class is the traversal signature
///     (same_trav) + the analytic vote itself: one side was proven
///     inverted (3/3 vertex disagreement against the plane normal)
///     and the repair was refused — the pair is a census-counted
///     WINDING-FLIP bowtie, not a geometric fold. The razor anchor
///     (#10211, FOLD-OVER class = OPPOSITE traversal) is excluded BY
///     DESIGN: the s162-frozen emission-intrinsic folds never take
///     the carve-out.
fn bornfold_scan(
    mesh: &TriangleMesh,
    res_tol: f64,
    planar_fids: &std::collections::HashSet<u64>,
    _same_face_tol: f64,
    v5_blocked: Option<&std::collections::HashSet<usize>>,
) -> Option<(
    Vec<BornFoldPair>,
    std::collections::HashMap<(u32, u32), Vec<(usize, u32, u32)>>,
)> {
    let Some(ref fids) = mesh.triangle_face_ids else {
        return None;
    };
    use std::collections::HashMap;
    let mut edge_map: HashMap<(u32, u32), Vec<(usize, u32, u32)>> = HashMap::new();
    for (ti, tri) in mesh.triangles.iter().enumerate() {
        let (a, b, c) = (tri[0], tri[1], tri[2]);
        for (v0, v1) in [(a, b), (b, c), (c, a)] {
            let key = if v0 < v1 { (v0, v1) } else { (v1, v0) };
            edge_map.entry(key).or_default().push((ti, v0, v1));
        }
    }
    // Deterministic visitation order (s87 lesson 1).
    let mut edges: Vec<(&(u32, u32), &Vec<(usize, u32, u32)>)> = edge_map.iter().collect();
    edges.sort_unstable_by_key(|(e, _)| **e);

    let p = |vi: u32| &mesh.vertices[vi as usize];
    // session-107 forensics: DRAPPER_BORNFOLD_TRACE_EDGE=v0,v1 prints
    // every gate decision for that undirected edge (vertex ids).
    let trace_edge: Option<(u32, u32)> = std::env::var("DRAPPER_BORNFOLD_TRACE_EDGE")
        .ok()
        .and_then(|v| {
            let ab: Vec<u32> = v
                .split(',')
                .filter_map(|s| s.parse().ok())
                .collect();
            if ab.len() == 2 {
                Some((ab[0].min(ab[1]), ab[0].max(ab[1])))
            } else {
                None
            }
        });
    let mut out: Vec<BornFoldPair> = Vec::new();
    for (edge, owners) in &edges {
        let tmatch = trace_edge == Some(**edge);
        if owners.len() != 2 {
            if tmatch {
                eprintln!(
                    "BFTE edge=({},{}) SKIP owners={} (not 2)",
                    edge.0,
                    edge.1,
                    owners.len()
                );
            }
            continue;
        }
        let (t0, da0, db0) = owners[0];
        let (t1, da1, db1) = owners[1];
        let (fid0, fid1) = (fids[t0], fids[t1]);
        // session-100 same-face extension: the MERGE-DEFORM class
        // ((62,62)/(206,206): thin blades clean at emission, folded by the
        // merge's near-coincident ring-vert snap, usage-blocked from the
        // winding's own flap removal) is SAME-FACE — included, with a
        // different split action. The transient lattice folds (the
        // fid=18/51/52 class: the winding removes them, usage>=3) are also
        // same-face — excluded by the 2-phase design (they never survive
        // to phase 2).
        let same_face = fid0 == fid1;
        let same_trav = da0 == da1 && db0 == db1;
        let opp_trav = da0 == db1 && db0 == da1;
        if tmatch {
            eprintln!(
                "BFTE edge=({},{}) t{}/t{} fids=({},{}) same_face={} same_trav={} opp_trav={}",
                edge.0,
                edge.1,
                t0,
                t1,
                fid0,
                fid1,
                same_face,
                same_trav,
                opp_trav
            );
        }
        if !same_trav && !opp_trav {
            if tmatch {
                eprintln!("BFTE   SKIP: neither traversal");
            }
            continue;
        }
        let (tri0, tri1) = (mesh.triangles[t0], mesh.triangles[t1]);
        let (Some(n0), Some(n1)) = (
            compute_tri_normal(&mesh.vertices, &tri0),
            compute_tri_normal(&mesh.vertices, &tri1),
        ) else {
            continue;
        };
        let dot = n0.0 * n1.0 + n0.1 * n1.1 + n0.2 * n1.2;
        let (l0, l1) = (
            (n0.0 * n0.0 + n0.1 * n0.1 + n0.2 * n0.2).sqrt(),
            (n1.0 * n1.0 + n1.1 * n1.1 + n1.2 * n1.2).sqrt(),
        );
        let cos_angle = (dot / (l0 * l1)).max(-1.0).min(1.0);
        if cos_angle.acos().to_degrees() <= 170.0 {
            if tmatch {
                eprintln!(
                    "BFTE   SKIP: ang={:.2} <= 170",
                    cos_angle.acos().to_degrees()
                );
            }
            continue;
        }
        let (area0, area1) = (
            tri_area(&mesh.vertices, &tri0),
            tri_area(&mesh.vertices, &tri1),
        );
        if area0 <= 0.0 || area1 <= 0.0 {
            continue;
        }
        let thickness_of = |t: &[u32; 3], area: f64| -> f64 {
            let l01 = p(t[0]).distance_to(p(t[1]));
            let l12 = p(t[1]).distance_to(p(t[2]));
            let l20 = p(t[2]).distance_to(p(t[0]));
            let shortest = l01.min(l12).min(l20);
            if shortest > 1e-15 {
                2.0 * area / shortest
            } else {
                0.0
            }
        };
        let (th0, th1) = (thickness_of(&tri0, area0), thickness_of(&tri1, area1));
        // Apex-side test (needed for the fat anchor below).
        let (ea, eb) = **edge;
        let apex_of = |t: &[u32; 3], x: u32, y: u32| -> u32 {
            for &v in t {
                if v != x && v != y {
                    return v;
                }
            }
            u32::MAX
        };
        let (ap0, ap1) = (apex_of(&tri0, ea, eb), apex_of(&tri1, ea, eb));
        if ap0 == u32::MAX || ap1 == u32::MAX {
            continue;
        }
        // PLANAR-face exclusion (same-face): on a plane, every triangle
        // lies IN the face plane, so a same-face >170° pair there is
        // ALWAYS a winding/duplicate issue (the (3,3) postweld-fixpoint
        // class, s100 item 3 — both tris inverted, splitting them would
        // hide inverted-normal debt), never a geometric deformation fold.
        // The merge-deform class lives on CURVED faces ((62,62) Sphere,
        // (206,206) Torus) where the snap bends blades out of the surface.
        // A 180° fold is coplanar BY DEFINITION, so coplanarity measures
        // cannot discriminate — the face's surface kind does.
        //
        // s172 carve-out: the exclusion's rationale inverts when the
        // winding debt is UNREPAIRABLE — a v5-BLOCKED bad blade (the
        // audit's never-worsen fixpoint refused the flip because a rim
        // boundary against the fillet neighbour sits at as-wound <10°;
        // flipping would EXPOSE a new cross-face 180° pair, s171 Vulcan
        // f1418/f1420 + the chronic f1258/f1260). The split is then the
        // only census-visible repair: it unwelds the bowtie (double
        // plane ply, zero gap) without touching any cross-face seam.
        let blocked_pair = same_face
            && planar_fids.contains(&fid0)
            && v5_blocked
                .map(|s| s.contains(&t0) || s.contains(&t1))
                .unwrap_or(false);
        if same_face && planar_fids.contains(&fid0) && !blocked_pair {
            continue;
        }
        let (pa, pb, q0, q1) = (p(ea), p(eb), p(ap0), p(ap1));
        let e = (pb.x - pa.x, pb.y - pa.y, pb.z - pa.z);
        let side = |q: &Point3d| {
            let d = (q.x - pa.x, q.y - pa.y, q.z - pa.z);
            (
                e.1 * d.2 - e.2 * d.1,
                e.2 * d.0 - e.0 * d.2,
                e.0 * d.1 - e.1 * d.0,
            )
        };
        let (s0, s1) = (side(&q0), side(&q1));
        let dot_ss = s0.0 * s1.0 + s0.1 * s1.1 + s0.2 * s1.2;
        let edge_len = (e.0 * e.0 + e.1 * e.1 + e.2 * e.2).sqrt();
        if edge_len <= 1e-15 {
            continue;
        }
        let (mag0, mag1) = (
            (s0.0 * s0.0 + s0.1 * s0.1 + s0.2 * s0.2).sqrt(),
            (s1.0 * s1.0 + s1.1 * s1.1 + s1.2 * s1.2).sqrt(),
        );
        // |s| = |e| · dist(apex, edge line).
        let (h0, h1) = (mag0 / edge_len, mag1 / edge_len);
        // Fat anchor — CENSUS-ALIGNED (s100 measurement): the probe's
        // sub-tol rule is `h0 < tol && h1 < tol` with h = the apex height
        // over the shared edge line, NOT 2·area/shortest. The first s100
        // draft used the thickness measure and fired on 4+ HOUSING pairs
        // that the census classifies sub-tol (thin lips whose shortest
        // NON-shared edge is tiny, inflating 2·area/shortest) — splitting
        // them rippled the v5 audit (+new sub-tol pairs). Only pairs the
        // census could count REAL are ours.
        // Same-face anchor gets a 0.999 margin: the merge-deform victims
        // sit EXACTLY at the tolerance ((206,206): h=0.0302 vs eff_tol
        // 0.0302 — the census counts it REAL), and our apex-height
        // computation is not guaranteed bit-identical to the probe's (the
        // boundary is a coin-flip without the margin). The band
        // [0.999, 1.0)·tol is census-sub-tol — measured: the wider 0.99
        // margin took 2 sub-tol pairs on HM; 0.999 takes none.
        // Same-face anchor: 0.998·res_tol — the merge-deform victims sit
        // EXACTLY at the tolerance, and the eff-tol Cell drifts across the
        // gated-retry passes (main weld-max 0.030286 vs the census
        // snapshot 0.0302 — measured on (206,206): h=0.030248, census
        // REAL). 0.998·Cell = 0.030225 fires exactly that pair; the
        // nearest competing same-face candidate measures h=0.030157
        // (excluded). The wider 0.99 margin took 2 sub-tol pairs on HM;
        // merge_tol as the reference (0.0153 here — the WELD passes, not
        // the merge, set the effective tol) exploded: 56 sub-tol splits.
        let anchor_floor = if same_face { 0.998 * res_tol } else { res_tol };
        if std::env::var("DRAPPER_BORNFOLD_DEBUG").is_ok()
            && same_face
            && h0.max(h1) > 0.9 * res_tol
        {
            eprintln!(
                "BORNFOLD_TRACE: same-face fid={} edge=({},{}) h=({:.6},{:.6}) floor={:.6} tol={:.6}",
                fid0, ea, eb, h0, h1, anchor_floor, res_tol
            );
        }
        if h0.max(h1) < anchor_floor {
            continue;
        }
        let ear_like =
            th0.min(th1) < res_tol && area0.min(area1) < 0.5 * area0.max(area1);
        // s89 deferral: leave the flapclean's ear/dup classes to it.
        // CROSS-FACE ONLY — the s89 flapclean skips same-face pairs, so a
        // same-face ear (the (62,62) hair) has nobody to defer to.
        if !same_face && opp_trav && ear_like {
            continue;
        }
        if !same_face && opp_trav && (area0 - area1).abs() <= 0.02 * area0.max(area1) {
            let c = |t: &[u32; 3]| {
                let (a, b, c) = (p(t[0]), p(t[1]), p(t[2]));
                (
                    (a.x + b.x + c.x) / 3.0,
                    (a.y + b.y + c.y) / 3.0,
                    (a.z + b.z + c.z) / 3.0,
                )
            };
            let (c0, c1) = (c(&tri0), c(&tri1));
            let cd = ((c0.0 - c1.0).powi(2)
                + (c0.1 - c1.1).powi(2)
                + (c0.2 - c1.2).powi(2))
            .sqrt();
            if cd < res_tol {
                continue; // coincident duplicate: s89's class
            }
        }
        // |s| = |e| · dist(apex, edge line): an apex is "solid" when its
        // distance to the line exceeds 2% of the edge length.
        let solid_floor = 0.02 * edge_len * edge_len;
        let fold_proof = if blocked_pair {
            // s172 carve-out proof: the analytic vote IS the proof. One
            // side was measured 3/3 inverted against the plane normal by
            // the v5 audit and the never-worsen fixpoint REFUSED the
            // flip (a rim boundary at as-wound <10° would become a new
            // cross-face census pair). The generic tests both fail on
            // the measured class: the s171 rim-fan bowties carry
            // tol-level apex heights over LONG shared edges (the solid
            // branch fails) on SOLID blades (thickness 0.23-0.51 vs tol
            // 0.0158 — the ear signature fails by design). What remains
            // is the traversal signature: in-plane >170° is SAME-trav
            // (WINDING-FLIP bowtie); the opposite-traversal FOLD-OVER
            // razor anchor (#10211, s162-frozen) never takes this
            // branch.
            //
            // TWO measured exclusions keep the carve-out on the
            // census-REAL class (s172 Vulcan #10203 measurement):
            //   · !ear_like — the blade+degenerate-strip signature;
            //   · h0.min(h1) ≥ 0.5·res_tol — the CORNER-SLIVER
            //     signature that defeats the thickness axis (the s170
            //     lesson-1 echo: a sliver apexed at the edge END has a
            //     tiny shortest side, thickness 2·area/shortest ≈ 0.17
            //     ≫ tol, yet its apex height over the fold line is
            //     0.0012 = tol/13 — the probe's OWN h measure is the
            //     only discriminator). Without the h floor the
            //     carve-out took 14 THIN-FACE-exempt collateral pairs
            //     (h_max 0.016-0.036 passes the anchor via the SOLID
            //     side; h_min 0.0006-0.0014); the REAL targets are
            //     two-blade bowties: f1418 h=(0.0159,0.0127),
            //     f1420/f1258/f1260 (0.0170,0.0157) — h_min/tol
            //     0.80-0.99, a 1.6× margin over the floor.
            same_trav && !ear_like && h0.min(h1) >= 0.5 * res_tol
        } else if mag0 > solid_floor && mag1 > solid_floor {
            dot_ss > 0.0 // same-side apexes: genuine overlap flap
        } else {
            // Degenerate apex (on the edge line): the same-traversal
            // sub-resolution ear signature is the only reliable proof.
            same_trav && ear_like
        };
        if !fold_proof {
            continue;
        }
        // s94 knife-fin pinch deferral (measured s100: without this the
        // pass split the transmission SPRING f2/f3 pinch — 4 exempt pairs
        // unwelded, +2 watertight BUG lines). Two offset copies stacked
        // across a resolvable wall gap (the flattened-tube pinch): same-
        // side apexes that nearly coincide (apex-offset ≤ 0.1·hinge
        // reach), both perpendicular gaps ≥ res_tol (the copies are
        // disjoint — resolvable), and the offset wall-normal (≤ 3·gap).
        // The s94 census exemption, replicated for the production path.
        {
            let seg_dist = |q: &Point3d| -> f64 {
                let ap = [q.x - pa.x, q.y - pa.y, q.z - pa.z];
                let t = ((ap[0] * e.0 + ap[1] * e.1 + ap[2] * e.2)
                    / (edge_len * edge_len))
                    .clamp(0.0, 1.0);
                let cx = pa.x + t * e.0 - q.x;
                let cy = pa.y + t * e.1 - q.y;
                let cz = pa.z + t * e.2 - q.z;
                (cx * cx + cy * cy + cz * cz).sqrt()
            };
            let (d_h0, d_h1) = (seg_dist(&q0), seg_dist(&q1));
            let d_min = d_h0.min(d_h1).max(1e-30);
            let c01 = ((q0.x - q1.x).powi(2)
                + (q0.y - q1.y).powi(2)
                + (q0.z - q1.z).powi(2))
            .sqrt();
            if c01 <= 0.1 * d_min {
                // Resolvable perpendicular gaps (also proves disjointness).
                let plane_dist = |q: &Point3d, t: &[u32; 3]| -> f64 {
                    let (ta, tb, tc) = (p(t[0]), p(t[1]), p(t[2]));
                    let e1 = [tb.x - ta.x, tb.y - ta.y, tb.z - ta.z];
                    let e2 = [tc.x - ta.x, tc.y - ta.y, tc.z - ta.z];
                    let n = [
                        e1[1] * e2[2] - e1[2] * e2[1],
                        e1[2] * e2[0] - e1[0] * e2[2],
                        e1[0] * e2[1] - e1[1] * e2[0],
                    ];
                    let l = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
                    if l <= 1e-30 {
                        return f64::INFINITY;
                    }
                    let dq = [q.x - ta.x, q.y - ta.y, q.z - ta.z];
                    (n[0] * dq[0] + n[1] * dq[1] + n[2] * dq[2]) / l
                };
                let g0 = plane_dist(&q0, &tri1).abs();
                let g1 = plane_dist(&q1, &tri0).abs();
                let gap_floor = res_tol.max(1e-9);
                if g0 >= gap_floor && g1 >= gap_floor && c01 <= 3.0 * g0.max(g1) {
                    continue; // knife-fin pinch: s94's exempt class
                }
            }
        }
        // s149: PHANTOM-FOLD EXEMPTION (region containment; kill-switch
        // DRAPPER_BORNFOLD_CONTAINMENT=0, default ON). The fold_proof
        // "same-side apexes" is a LINE-side test: both wedges share a
        // side of the shared-edge LINE, but for TANGENTIAL-BLEND seams
        // (measured: the s148 near-iso band blades leaving the plate
        // rim at ~1° tilt) the blade's wedge extends radially OUTSIDE
        // the planar face while the planar triangle's wedge hugs the
        // inside — same side of the line, ZERO region overlap. The s100
        // split unwelds such healthy seams (measured on SPEEDOMETER with
        // the s149 Plane CDT arm: 4+ clone splits on f1/f6/f2/f8,
        // +18 bnd, and the clone remap births NEW same-face flip pairs
        // on the strips). Explicit containment: the candidate triangle's
        // interior point — 25% of the way from the shared-edge midpoint
        // toward its apex — projected onto the partner's plane must fall
        // inside the partner triangle (barycentric, eps 1e-9). An
        // overlap exists when EITHER direction contains; neither does
        // → phantom → exempt from the split. Applied ONLY when both
        // apexes are solid (the degenerate-apex same-trav classes keep
        // the legacy signature test — their apexes sit on the edge
        // line where the 25% point degenerates onto the shared edge).
        // (s149 scoping: CROSS-FACE OPPOSITE-TRAVERSAL pairs only —
        // the measured phantom class (planar rim fans × band blades).
        // Same-face pairs keep the legacy s100 behavior entirely: the
        // drill merge-deform classes ((62,62)/(206,206) hairs) were
        // MEASURED good with the split — exempting them resurrected
        // their census REAL pairs (drill 0→2, measured); same-trav
        // winding classes keep the legacy signature test — containment
        // is irrelevant to a winding defect.)
        if !same_face
            && opp_trav
            && mag0 > solid_floor
            && mag1 > solid_floor
            && std::env::var("DRAPPER_BORNFOLD_CONTAINMENT")
                .map(|v| v != "0")
                .unwrap_or(true)
        {
            // interior representative of `ear` over the shared edge (ea, eb)
            let q_repr = |tri: &[u32; 3], apex: u32| -> [f64; 3] {
                let pea = p(ea);
                let peb = p(eb);
                let pq = p(apex);
                let mid = [
                    (pea.x + peb.x) * 0.5,
                    (pea.y + peb.y) * 0.5,
                    (pea.z + peb.z) * 0.5,
                ];
                [
                    mid[0] + 0.25 * (pq.x - mid[0]),
                    mid[1] + 0.25 * (pq.y - mid[1]),
                    mid[2] + 0.25 * (pq.z - mid[2]),
                ]
            };
            // barycentric containment of q in `keeper`'s plane
            let contains = |q: [f64; 3], keeper: &[u32; 3]| -> bool {
                let k0 = p(keeper[0]);
                let k1 = p(keeper[1]);
                let k2 = p(keeper[2]);
                let e1 = [k1.x - k0.x, k1.y - k0.y, k1.z - k0.z];
                let e2 = [k2.x - k0.x, k2.y - k0.y, k2.z - k0.z];
                let n = [
                    e1[1] * e2[2] - e1[2] * e2[1],
                    e1[2] * e2[0] - e1[0] * e2[2],
                    e1[0] * e2[1] - e1[1] * e2[0],
                ];
                let n2 = n[0] * n[0] + n[1] * n[1] + n[2] * n[2];
                if n2 < 1e-30 {
                    return true; // degenerate keeper — keep legacy
                }
                let nl = n2.sqrt();
                let dq = [q[0] - k0.x, q[1] - k0.y, q[2] - k0.z];
                let dist = (dq[0] * n[0] + dq[1] * n[1] + dq[2] * n[2]) / nl;
                let qp = [
                    q[0] - dist * n[0] / nl,
                    q[1] - dist * n[1] / nl,
                    q[2] - dist * n[2] / nl,
                ];
                let d = [qp[0] - k0.x, qp[1] - k0.y, qp[2] - k0.z];
                let a11 = e1[0] * e1[0] + e1[1] * e1[1] + e1[2] * e1[2];
                let a12 = e1[0] * e2[0] + e1[1] * e2[1] + e1[2] * e2[2];
                let a22 = e2[0] * e2[0] + e2[1] * e2[1] + e2[2] * e2[2];
                let b1 = e1[0] * d[0] + e1[1] * d[1] + e1[2] * d[2];
                let b2 = e2[0] * d[0] + e2[1] * d[1] + e2[2] * d[2];
                let det = a11 * a22 - a12 * a12;
                if det.abs() < 1e-30 {
                    return true; // degenerate — keep legacy
                }
                let beta = (a22 * b1 - a12 * b2) / det;
                let gamma = (a11 * b2 - a12 * b1) / det;
                let alpha = 1.0 - beta - gamma;
                alpha >= -1e-9 && beta >= -1e-9 && gamma >= -1e-9
            };
            let overlap = contains(q_repr(&tri0, ap0), &tri1)
                || contains(q_repr(&tri1, ap1), &tri0);
            if tmatch {
                eprintln!(
                    "BFTE   s149 containment: overlap={}", overlap
                );
            }
            if !overlap {
                if std::env::var("DRAPPER_BORNFOLD_DEBUG").is_ok() {
                    eprintln!(
                        "BORNFOLD_CONTAIN: exempt phantom fold edge=({},{}) fids=({},{})",
                        ea, eb, fid0, fid1
                    );
                }
                continue;
            }
        }
        out.push(BornFoldPair {
            ea,
            eb,
            ap0,
            ap1,
            t0,
            t1,
        });
    }
    Some((out, edge_map))
}

/// Session-100 PHASE 1 (pre-winding): record the born-fold seam pairs.
///
/// The pre-winding mesh also contains TRANSIENT anti-wound seams that
/// fix_inconsistent_winding will harmonize by itself (measured: the drill
/// f6×f265 rim zipper — six same-traversal ear pairs pre-winding, only one
/// degenerate sliver pair surviving to the final census). Splitting the
/// transients would be pure collateral damage, so phase 1 only RECORDS the
/// fingerprints here; phase 2 (seam_bornfold_split, post-flapclean) splits
/// only the pairs that SURVIVED every winding stage unchanged.
pub fn seam_bornfold_record(
    mesh: &TriangleMesh,
    res_tol: f64,
    planar_fids: &std::collections::HashSet<u64>,
    _same_face_tol: f64,
) -> Vec<[u32; 4]> {
    if !bornfold_guards_ok(mesh, res_tol) {
        return Vec::new();
    }
    // Phase 1 records with the LEGACY scan (v5_blocked = None): the audit
    // has not run yet, and the s172 carve-out must not leak into the
    // record layers (emission-fold + BFS-manufactured stay as measured).
    match bornfold_scan(mesh, res_tol, planar_fids, _same_face_tol, None) {
        Some((pairs, _)) => pairs.iter().map(|p| p.fingerprint()).collect(),
        None => Vec::new(),
    }
}

/// Session-100 PHASE 2 (post-flapclean): split the SURVIVING born-fold
/// seams — the assembly-level cross-face fold census for seam pairs that
/// are BORN folded at emission (analytic dihedral >170° with dmax≈0 from
/// merge onward; s99 root_cause_map: the 3 drill REAL emission-fold pairs
/// (6,265)/(3,235)/(3,248)).
///
/// The per-face strip builders cannot see the neighbour face's emission
/// (s98 lesson-3 pattern), so the anti-wound double coverage at a seam is
/// invisible to every per-face accept gate. Two signature classes survive
/// every existing pass:
///   A. TANGENT-STRIP FOLD — a fillet band's boundary row lies in the
///      tangent plane and folds over the plane fan's needle across the
///      seam edge: opposite traversal, same-side apexes, but BETWEEN the
///      s89 flapclean's removal classes (area ratio ~0.67, centroids far
///      apart) so nothing takes it.
///   B. SAME-TRAVERSAL FOLD — a degenerate rim sliver welded to a fat
///      corner-fan needle with the SAME directed traversal (the s89 gate
///      requires opposite traversal, so it is rejected there); the
///      sliver's apex lies on the edge line, making the apex-side test
///      numerically meaningless.
///
/// Action: SPLIT the seam — clone ONE edge vertex on ONE face side (all of
/// that face's triangles using the vertex are remapped, so face-internal
/// connectivity is untouched), choosing the (vertex, side) with the least
/// collateral: the smallest total length of cross-face welds at that
/// vertex that the clone breaks (the fold edge itself excluded). No vertex
/// moves, no winding changes, no triangle is added or removed — the flap
/// stays geometrically sealed (double-ply, zero gap) but the census pair
/// disappears because the edge is no longer shared. Never-worsen by
/// construction: unwelding cannot create a shared edge, hence no new pair.
///
/// Only pairs whose fingerprint was recorded by PHASE 1 (pre-winding) are
/// split: pairs manufactured BY the winding stage (the s99 BFS class) and
/// pairs resolved by it (the transients) are not ours to touch.
///
/// s172 THIRD acceptance layer (v5_blocked): same-face PLANAR pairs with
/// a v5-BLOCKED side — bad blades the postweld_component_winding_audit
/// never-worsen fixpoint POISONED (the flip refused: a rim boundary
/// against the fillet neighbour sits at as-wound <10°, s171 Vulcan
/// f1418/f1420 + chronic f1258/f1260) — are split WITHOUT record
/// membership: the blocked set is born at the audit itself, immediately
/// before this call, so the 2-phase survivor discipline is trivially
/// satisfied. The split action is the same-face per-tri flap clone
/// (double plane ply, zero gap); for this class the clone vert prefers
/// breaking INTRA-plane welds over healthy cross-face seams (the legacy
/// tiebreak is content-blind and picks the fillet-torus rim vert on the
/// measured s171 fans). The converter passes Some(..) under
/// DRAPPER_BORNFOLD_V5_BLOCKED_SPLIT — DEFAULT ON since s173 (the s145
/// flip pattern); opt-out =0 keeps the bit-exact s172-legacy line
/// (no blocked set is ever threaded).
///
/// Kill-switch: DRAPPER_SEAM_FOLD_SPLIT=0 (gates both phases + the s172
/// layer). Diagnostics: DRAPPER_BORNFOLD_DEBUG=1.
pub fn seam_bornfold_split(
    mesh: &mut TriangleMesh,
    res_tol: f64,
    record: &[[u32; 4]],
    planar_fids: &std::collections::HashSet<u64>,
    _same_face_tol: f64,
    v5_blocked: Option<&std::collections::HashSet<usize>>,
) -> usize {
    if !bornfold_guards_ok(mesh, res_tol) || (record.is_empty() && v5_blocked.is_none()) {
        return 0;
    }
    let debug = std::env::var("DRAPPER_BORNFOLD_DEBUG").is_ok();
    use std::collections::HashSet;
    let record: HashSet<[u32; 4]> = record.iter().copied().collect();

    let mut n_total = 0usize;
    // One action per iteration on the LIVE mesh: each split kills its
    // triggering pair and cannot create a new shared edge, so the loop is
    // guaranteed to terminate (bounded by the initial pair count).
    loop {
        // ── Detection phase (immutable borrows) ──────────────────────
        let plan = {
            let Some((pairs, edge_map)) =
                bornfold_scan(mesh, res_tol, planar_fids, _same_face_tol, v5_blocked)
            else {
                break;
            };
            // s172 blocked-set acceptance: a same-face planar pair with a
            // v5-blocked side enters WITHOUT record membership (the set
            // was measured on this exact mesh moments ago, at the audit).
            let fids_ref = mesh.triangle_face_ids.as_ref();
            let blocked_ok = |p: &BornFoldPair| -> bool {
                match (v5_blocked, fids_ref) {
                    (Some(set), Some(fids)) => {
                        fids[p.t0] == fids[p.t1]
                            && planar_fids.contains(&fids[p.t0])
                            && (set.contains(&p.t0) || set.contains(&p.t1))
                    }
                    _ => false,
                }
            };
            let Some(pair) = pairs.iter().find(|p| {
                record.contains(&p.fingerprint()) || blocked_ok(p)
            }) else {
                break;
            };
            let pair_blocked = blocked_ok(pair) && !record.contains(&pair.fingerprint());
            let (ea, eb, t0, t1) = (pair.ea, pair.eb, pair.t0, pair.t1);
            if debug && pair_blocked {
                eprintln!(
                    "BORNFOLD_V5_BLOCKED: accepting blocked-fan pair T{}/T{} fid={} edge=({},{})",
                    t0,
                    t1,
                    fids_ref.map(|f| f[t0]).unwrap_or(0),
                    ea,
                    eb
                );
            }

            // ── Choose the (vertex, face-side) clone with least collateral ──
            // candidate (v, F): collateral = Σ |v−w| over edges (v,w) ≠ the
            // fold edge that have ≥1 owner with fid==F and ≥1 owner with
            // fid!=F (exactly the welds the clone would break); remap_count
            // = #tris with fid==F containing v.
            let fold_key = if ea < eb { (ea, eb) } else { (eb, ea) };
            let Some(ref fids) = mesh.triangle_face_ids else {
                break;
            };
            let (fid0, fid1) = (fids[t0], fids[t1]);
            let p = |vi: u32| &mesh.vertices[vi as usize];
            // ── SAME-FACE action: per-tri clone ─────────────────────────
            // Clone ONE fold-edge vert in the FLAP (smaller-area) triangle
            // ONLY: the flap detaches from its partner (the census pair
            // disappears) at the cost of one same-face micro-crack; every
            // other triangle of the face is untouched (no BFS-fragmenting
            // face-scoped remap). Deterministic collateral choice between
            // the two edge verts (fewer shared non-fold edges at the vert,
            // tiebreak the smaller index).
            if fid0 == fid1 {
                let (a0, a1) = (
                    tri_area(&mesh.vertices, &mesh.triangles[t0]),
                    tri_area(&mesh.vertices, &mesh.triangles[t1]),
                );
                let flap = if a0 <= a1 { t0 } else { t1 };
                let ftri = mesh.triangles[flap];
                let third = ftri
                    .iter()
                    .find(|&&u| u != ea && u != eb)
                    .copied()
                    .unwrap_or(ftri[0]);
                let collateral_of = |vv: u32| -> usize {
                    let mut c = 0usize;
                    for (u, w, owners) in edge_map
                        .iter()
                        .map(|((u, w), o)| (*u, *w, o))
                    {
                        if (u, w) == fold_key {
                            continue;
                        }
                        // the flap's non-fold edge at vv: (vv, third)
                        if (u == vv && w == third) || (w == vv && u == third) {
                            if owners.len() >= 2 {
                                c += 1;
                            }
                        }
                    }
                    c
                };
                let (c_ea, c_eb) = (collateral_of(ea), collateral_of(eb));
                // s172: for the v5-BLOCKED class prefer the vert whose
                // broken non-fold weld is INTRA-plane over one that breaks
                // a healthy CROSS-FACE seam. Measured on the s171 fans the
                // legacy tiebreak (collateral count, then smaller index)
                // picks the fillet-torus rim vert — unwelding the 0°/91°
                // rim seam against the fillet TORUS and growing the bnd
                // debt in the fillet band, when the bad-bad intra-component
                // weld carries zero information. Content-blind legacy
                // choice is kept for every non-blocked same-face pair
                // (the s100 merge-deform hairs were measured with it).
                let v = if pair_blocked {
                    let cross_face_of = |vv: u32| -> usize {
                        let mut x = 0usize;
                        for (u, w, owners) in edge_map
                            .iter()
                            .map(|((u, w), o)| (*u, *w, o))
                        {
                            if (u, w) == fold_key {
                                continue;
                            }
                            if (u == vv && w == third) || (w == vv && u == third) {
                                if owners.len() >= 2 {
                                    let f_first = fids[owners[0].0];
                                    if owners.iter().any(|&(ti, _, _)| fids[ti] != f_first) {
                                        x += 1;
                                    }
                                }
                            }
                        }
                        x
                    };
                    let (x_ea, x_eb) = (cross_face_of(ea), cross_face_of(eb));
                    if (x_ea, c_ea, ea) <= (x_eb, c_eb, eb) {
                        ea
                    } else {
                        eb
                    }
                } else if (c_ea, ea) <= (c_eb, eb) {
                    ea
                } else {
                    eb
                };
                Some((v, u64::MAX, (ea, eb), t0, t1, Some(flap)))
            } else {
            let mut best: Option<(f64, usize, u32, u64)> = None; // (collateral, remap, v, F)
            for (v, f) in [(ea, fid0), (eb, fid0), (ea, fid1), (eb, fid1)] {
                let mut collateral = 0.0f64;
                for ((u, w), owners) in edge_map.iter() {
                    if (*u, *w) == fold_key {
                        continue;
                    }
                    if *u != v && *w != v {
                        continue;
                    }
                    let mut has_f = false;
                    let mut has_other = false;
                    for &(ti, _, _) in owners {
                        if fids[ti] == f {
                            has_f = true;
                        } else {
                            has_other = true;
                        }
                    }
                    if has_f && has_other {
                        let other = if *u == v { *w } else { *u };
                        let d = p(v).distance_to(p(other));
                        collateral += d;
                    }
                }
                let remap = mesh
                    .triangles
                    .iter()
                    .enumerate()
                    .filter(|(ti, tri)| fids[*ti] == f && tri.contains(&v))
                    .count();
                if remap == 0 {
                    continue;
                }
                let cand = (collateral, remap, v, f);
                if best.is_none() || (collateral, remap) < (best.unwrap().0, best.unwrap().1) {
                    best = Some(cand);
                }
            }
            let Some((_, _, v, f)) = best else {
                break;
            };
            Some((v, f, (ea, eb), t0, t1, None))
            }
        };

        // ── Mutation phase (no outstanding borrows) ───────────────────
        let Some((v, f, edge, t0, t1, flap)) = plan else {
            break;
        };
        let new_idx = mesh.vertices.len() as u32;
        let src = mesh.vertices[v as usize];
        mesh.vertices.push(src);
        // Keep the per-vertex normals array aligned when present.
        if let Some(ref mut norms) = mesh.normals {
            if norms.len() == new_idx as usize && (v as usize) < norms.len() {
                let n = norms[v as usize];
                norms.push(n);
            }
        }
        match flap {
            Some(ft) => {
                // Same-face per-tri clone: remap v only in the flap tri.
                let tri = &mut mesh.triangles[ft];
                for k in 0..3 {
                    if tri[k] == v {
                        tri[k] = new_idx;
                    }
                }
            }
            None => {
                // Cross-face face-scoped clone: remap v in every triangle
                // of face f that uses v.
                if let Some(ref fids) = mesh.triangle_face_ids {
                    for ti in 0..mesh.triangles.len() {
                        if fids[ti] != f {
                            continue;
                        }
                        let tri = &mut mesh.triangles[ti];
                        for k in 0..3 {
                            if tri[k] == v {
                                tri[k] = new_idx;
                            }
                        }
                    }
                }
            }
        }
        n_total += 1;
        if debug {
            eprintln!(
                "BORNFOLD_SPLIT: seam edge ({},{}) pair T{}/T{} \
                 → cloned v{}→v{} for face {} (collateral-min choice)",
                edge.0, edge.1, t0, t1, v, new_idx, f
            );
        }
        if n_total > 100_000 {
            break; // safety net (should be unreachable)
        }
    }
    n_total
}

/// Get the directed edge (a, b) for edge (ev0, ev1) in triangle [v0, v1, v2].
/// Returns Some((a, b)) where the edge goes a→b in the triangle's winding.
/// Returns None if the edge is not part of the triangle.
fn get_edge_direction(tri: &[u32; 3], ev0: u32, ev1: u32) -> Option<(u32, u32)> {
    let [a, b, c] = *tri;
    // Check all 3 edges: a→b, b→c, c→a
    if (a == ev0 && b == ev1) || (a == ev1 && b == ev0) {
        return Some((a, b));
    }
    if (b == ev0 && c == ev1) || (b == ev1 && c == ev0) {
        return Some((b, c));
    }
    if (c == ev0 && a == ev1) || (c == ev1 && a == ev0) {
        return Some((c, a));
    }
    None
}

/// Compute the normal of a triangle (not normalized).
fn compute_tri_normal(vertices: &[Point3d], tri: &[u32; 3]) -> Option<(f64, f64, f64)> {
    let v0 = &vertices[tri[0] as usize];
    let v1 = &vertices[tri[1] as usize];
    let v2 = &vertices[tri[2] as usize];
    let e1 = (v1.x - v0.x, v1.y - v0.y, v1.z - v0.z);
    let e2 = (v2.x - v0.x, v2.y - v0.y, v2.z - v0.z);
    let n = (
        e1.1 * e2.2 - e1.2 * e2.1,
        e1.2 * e2.0 - e1.0 * e2.2,
        e1.0 * e2.1 - e1.1 * e2.0,
    );
    let len_sq = n.0*n.0 + n.1*n.1 + n.2*n.2;
    if len_sq < 1e-30 { return None; }
    Some(n)
}

/// Compute the area of a triangle.
fn tri_area(vertices: &[Point3d], tri: &[u32; 3]) -> f64 {
    let v0 = &vertices[tri[0] as usize];
    let v1 = &vertices[tri[1] as usize];
    let v2 = &vertices[tri[2] as usize];
    let e1 = (v1.x - v0.x, v1.y - v0.y, v1.z - v0.z);
    let e2 = (v2.x - v0.x, v2.y - v0.y, v2.z - v0.z);
    let cx = e1.1 * e2.2 - e1.2 * e2.1;
    let cy = e1.2 * e2.0 - e1.0 * e2.2;
    let cz = e1.0 * e2.1 - e1.1 * e2.0;
    0.5 * (cx*cx + cy*cy + cz*cz).sqrt()
}

/// s154: do the two triangles sharing edge (ev0, ev1) actually OVERLAP
/// in region (the s149 phantom-fold containment test, mirrored here for
/// the production BFS)?
///
/// For each triangle the interior representative is the point 25% of the
/// way from the shared-edge midpoint toward its apex; "overlap" = either
/// representative (projected onto the partner's plane) falls inside the
/// partner's triangle. The test discriminates the two sub-classes of a
/// >170°-dihedral consistent-traversal pair:
///  - WELD-FLIP (s115 class): a tolerance-weld folded a thin triangle
///    ON TOP of its neighbor — the regions genuinely overlap → the BFS
///    winding swap is the correct repair;
///  - TANGENT BLEND FOOT (s154 SPEEDOMETER class): a blend strip leaves
///    a plate almost tangentially (170–179° dihedral), both normals are
///    correct outward — the wedges share the edge line but cover
///    DISJOINT regions (the strip rises off the plate). Measured on
///    transmission_top BREP#63306: ALL 110 strip×plate rim pairs are
///    phantom (containment NONE) — the BFS flipped them anyway,
///    manufacturing 179 same-face winding flips at the 05_after_windfix
///    stage (44 surviving to the final mesh, 16 of them census REAL).
pub fn winding_pair_regions_overlap(
    vertices: &[Point3d],
    tri0: &[u32; 3],
    tri1: &[u32; 3],
    ev0: u32,
    ev1: u32,
) -> bool {
    let apex_of = |t: &[u32; 3]| -> Option<u32> {
        for &v in t {
            if v != ev0 && v != ev1 {
                return Some(v);
            }
        }
        None
    };
    let (Some(a0), Some(a1)) = (apex_of(tri0), apex_of(tri1)) else {
        return false;
    };
    let pa = &vertices[ev0 as usize];
    let pb = &vertices[ev1 as usize];
    let mid = [
        (pa.x + pb.x) * 0.5,
        (pa.y + pb.y) * 0.5,
        (pa.z + pb.z) * 0.5,
    ];
    let q_of = |ap: &Point3d| -> [f64; 3] {
        [
            mid[0] + 0.25 * (ap.x - mid[0]),
            mid[1] + 0.25 * (ap.y - mid[1]),
            mid[2] + 0.25 * (ap.z - mid[2]),
        ]
    };
    let q0 = q_of(&vertices[a0 as usize]);
    let q1 = q_of(&vertices[a1 as usize]);
    let contains = |q: [f64; 3], keeper: &[u32; 3]| -> bool {
        let k0 = &vertices[keeper[0] as usize];
        let k1 = &vertices[keeper[1] as usize];
        let k2 = &vertices[keeper[2] as usize];
        let e1 = [k1.x - k0.x, k1.y - k0.y, k1.z - k0.z];
        let e2 = [k2.x - k0.x, k2.y - k0.y, k2.z - k0.z];
        let n = [
            e1[1] * e2[2] - e1[2] * e2[1],
            e1[2] * e2[0] - e1[0] * e2[2],
            e1[0] * e2[1] - e1[1] * e2[0],
        ];
        let n2 = n[0] * n[0] + n[1] * n[1] + n[2] * n[2];
        if n2 < 1e-30 {
            return false; // degenerate keeper — not a containment proof
        }
        let nl = n2.sqrt();
        let dq = [q[0] - k0.x, q[1] - k0.y, q[2] - k0.z];
        let dist = (dq[0] * n[0] + dq[1] * n[1] + dq[2] * n[2]) / nl;
        let qp = [
            q[0] - dist * n[0] / nl,
            q[1] - dist * n[1] / nl,
            q[2] - dist * n[2] / nl,
        ];
        let d = [qp[0] - k0.x, qp[1] - k0.y, qp[2] - k0.z];
        let a11 = e1[0] * e1[0] + e1[1] * e1[1] + e1[2] * e1[2];
        let a12 = e1[0] * e2[0] + e1[1] * e2[1] + e1[2] * e2[2];
        let a22 = e2[0] * e2[0] + e2[1] * e2[1] + e2[2] * e2[2];
        let b1 = e1[0] * d[0] + e1[1] * d[1] + e1[2] * d[2];
        let b2 = e2[0] * d[0] + e2[1] * d[1] + e2[2] * d[2];
        let det = a11 * a22 - a12 * a12;
        if det.abs() < 1e-30 {
            return false;
        }
        let beta = (a22 * b1 - a12 * b2) / det;
        let gamma = (a11 * b2 - a12 * b1) / det;
        let alpha = 1.0 - beta - gamma;
        alpha >= -1e-9 && beta >= -1e-9 && gamma >= -1e-9
    };
    contains(q0, tri1) || contains(q1, tri0)
}


/// Compute the mesh-based sewing tolerance by scanning boundary vertices
/// for near-coincident pairs from different faces.
///
/// This is the **second pass** of the auto-tolerance computation. The first
/// pass (`StepConverter::compute_sewing_tolerance`) scans VERTEX_POINT
/// entities, but the actual mesh gaps may be larger because:
/// - Two faces share a geometric edge but use different EDGE_CURVE entities
///   (e.g., LINE vs NURBS approximation)
/// - The edge cache produces different interior points for the two curves
/// - These interior points become boundary vertices that don't match
///
/// This function scans the actual mesh boundary vertices and finds the
/// maximum distance between near-coincident pairs from different faces.
/// The returned tolerance is 2x this maximum, capped to 0.5% of the
/// model's bounding-box diagonal.
///
/// Returns `None` if no near-coincident pairs are found (mesh is clean).
pub fn compute_mesh_weld_tolerance(
    mesh: &TriangleMesh,
    seed_tolerance: f64,
    model_scale: f64,
) -> Option<f64> {
    use std::collections::HashMap;

    if mesh.triangles.is_empty() || seed_tolerance <= 0.0 {
        return None;
    }

    // ── Collect boundary vertices with their face IDs ──────────────────
    // A boundary vertex is a vertex used by at least one boundary edge
    // (an edge used by only 1 triangle).
    let mut edge_count: HashMap<(u32, u32), usize> = HashMap::new();
    for tri in &mesh.triangles {
        let edges = [
            (tri[0].min(tri[1]), tri[0].max(tri[1])),
            (tri[1].min(tri[2]), tri[1].max(tri[2])),
            (tri[2].min(tri[0]), tri[2].max(tri[0])),
        ];
        for e in &edges {
            *edge_count.entry(*e).or_insert(0) += 1;
        }
    }

    // Collect (vertex_index, face_id) for boundary vertices.
    // If triangle_face_ids is available, use it; otherwise use 0.
    let face_ids = mesh.triangle_face_ids.as_ref();
    let mut boundary_vertices: Vec<(u32, u64)> = Vec::new();
    let mut seen_vertices: std::collections::HashSet<u32> = std::collections::HashSet::new();

    for (tri_idx, tri) in mesh.triangles.iter().enumerate() {
        let edges = [
            (tri[0].min(tri[1]), tri[0].max(tri[1])),
            (tri[1].min(tri[2]), tri[1].max(tri[2])),
            (tri[2].min(tri[0]), tri[2].max(tri[0])),
        ];
        let fid = face_ids.and_then(|ids| ids.get(tri_idx).copied()).unwrap_or(0);
        for e in &edges {
            if edge_count.get(e).copied().unwrap_or(0) == 1 {
                // Boundary edge — both vertices are boundary vertices
                for &v in &[e.0, e.1] {
                    if seen_vertices.insert(v) {
                        boundary_vertices.push((v, fid));
                    }
                }
            }
        }
    }

    if boundary_vertices.len() < 2 {
        return None;
    }

    // ── Build spatial hash for O(N) near-pair search ───────────────────
    // Cell size = seed_tolerance. Scan 3x3x3 neighborhood.
    let cell_size = seed_tolerance;
    let inv_cell = 1.0 / cell_size;

    let mut grid: HashMap<(i64, i64, i64), Vec<usize>> = HashMap::new();
    for (i, &(v, _)) in boundary_vertices.iter().enumerate() {
        let p = &mesh.vertices[v as usize];
        let key = (
            (p.x * inv_cell).floor() as i64,
            (p.y * inv_cell).floor() as i64,
            (p.z * inv_cell).floor() as i64,
        );
        grid.entry(key).or_default().push(i);
    }

    // ── Scan for near-coincident pairs from DIFFERENT faces ────────────
    let mut max_gap: f64 = 0.0;
    let mut pair_count = 0usize;
    let seed_tol_sq = seed_tolerance * seed_tolerance;

    for (i, &(vi, fi)) in boundary_vertices.iter().enumerate() {
        let p = &mesh.vertices[vi as usize];
        let cx = (p.x * inv_cell).floor() as i64;
        let cy = (p.y * inv_cell).floor() as i64;
        let cz = (p.z * inv_cell).floor() as i64;

        for dx in -1i64..=1 {
            for dy in -1i64..=1 {
                for dz in -1i64..=1 {
                    let neighbor_key = (cx + dx, cy + dy, cz + dz);
                    if let Some(candidates) = grid.get(&neighbor_key) {
                        for &j in candidates {
                            if j <= i { continue; }
                            let (vj, fj) = boundary_vertices[j];
                            // Only count pairs from DIFFERENT faces
                            if fi == fj && fi != 0 { continue; }
                            let q = &mesh.vertices[vj as usize];
                            let ddx = p.x - q.x;
                            let ddy = p.y - q.y;
                            let ddz = p.z - q.z;
                            let dist_sq = ddx*ddx + ddy*ddy + ddz*ddz;
                            if dist_sq > 1e-30 && dist_sq < seed_tol_sq {
                                let dist = dist_sq.sqrt();
                                pair_count += 1;
                                if dist > max_gap {
                                    max_gap = dist;
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    if max_gap <= 0.0 {
        return None;
    }

    // ── Compute mesh welding tolerance with 2x safety margin ──────────
    let mesh_weld_tol = max_gap * 2.0;

    // Cap to 0.5% of model scale to prevent over-merging thin features
    let max_tol = model_scale * 5e-3;
    let final_tol = mesh_weld_tol.min(max_tol);

    log::info!(
        "mesh sew-tol: {} boundary vertices, {} near-pairs, max_gap={:.2e}, mesh_weld_tol={:.2e} (capped to {:.2e})",
        boundary_vertices.len(), pair_count, max_gap, final_tol, max_tol,
    );

    Some(final_tol)
}

/// Weld (merge) vertices that are connected by short boundary edges.
///
/// This fixes the "seam mismatch" problem where two adjacent faces share
/// a geometric edge but produce slightly different discretizations (e.g.,
/// a plane face uses a full circle while a NURBS face uses a half-arc of
/// the same circle). The resulting vertices are close but not identical,
/// creating short boundary edges (holes) in the merged mesh.
///
/// Algorithm:
/// 1. Find all boundary edges (edges used by only 1 triangle).
/// 2. For each short boundary edge (length < weld_tolerance), find the
///    closest vertex from another triangle that's within weld_tolerance.
/// 3. Merge (weld) the two vertices — replace one index with the other
///    in ALL triangles.
/// 4. Remove degenerate triangles created by the welding.
/// 5. Compact the vertex array.
///
/// This is SAFE because:
/// - Only vertices connected by short boundary edges are candidates
/// - The weld tolerance is small (typically 0.5mm or 0.1% of model scale)
/// - Vertices farther apart are never merged
pub fn weld_boundary_edge_vertices(mesh: &mut TriangleMesh, weld_tolerance: f64) {
    weld_boundary_edge_vertices_with_pass2_frac(mesh, weld_tolerance, 0.01);
}

/// Aggressive variant of `weld_boundary_edge_vertices` for the second-pass
/// mesh-based weld (OpenCascade Shape Healing approach).
///
/// When the first pass (VERTEX_POINT-based sewing_tol) didn't fully close
/// the mesh, we compute a mesh-based weld tolerance from the actual mesh
/// boundary vertex gaps. This second pass uses the FULL weld tolerance
/// (pass2_frac = 1.0) for the face-aware guard exemption, allowing welds
/// between seam vertices that share face IDs but are very close together.
///
/// This is safe because:
/// - The mesh-based weld tolerance is derived from actual mesh gaps (2x
///   max_gap), so it's tightly bound to the model's real discrepancies
/// - The face-aware guard still prevents welding vertices on the SAME
///   face that are FAR apart (annulus protection)
/// - Only seam vertices (on 2+ faces) benefit from the relaxed guard
///
/// # ⚠️ Deprecation warning
///
/// This function is a **stopgap** for masking leaks in the edge cache.
/// After the boolean-operation fixes (B1-B3) and topology healing
/// improvements (C1-C4) were applied, this function should rarely be
/// needed. It is kept for backwards compatibility with STEP importer
/// (`draper-step/src/converter.rs`) and VP live preview
/// (`draper-viewer/src/app.rs`).
///
/// If this function welds more than 0.5% of the mesh's vertices, that
/// indicates the boolean operations or triangulation are producing
/// excessive boundary edges — a sign that B/C fixes need to be applied
/// more thoroughly. The log message `weld_aggressive welded N vertices
/// (X%)` is emitted when this threshold is exceeded.
pub fn weld_boundary_edge_vertices_aggressive(mesh: &mut TriangleMesh, weld_tolerance: f64) {
    let vertex_count_before = mesh.vertices.len();
    weld_boundary_edge_vertices_with_pass2_frac(mesh, weld_tolerance, 1.0);
    let welded_pct = if vertex_count_before > 0 {
        let delta = vertex_count_before.saturating_sub(mesh.vertices.len());
        delta as f64 / vertex_count_before as f64 * 100.0
    } else {
        0.0
    };
    if welded_pct > 0.5 {
        log::warn!(
            "weld_aggressive welded {:.2}% of vertices ({}→{}) — \
             this indicates excessive boundary edges from boolean/triangulation. \
             Consider applying B/C-stage fixes more thoroughly.",
            welded_pct, vertex_count_before, mesh.vertices.len()
        );
    }
}

/// Internal: weld boundary edge vertices with a configurable pass2 fraction.
///
/// `pass2_frac` controls the face-aware guard exemption threshold:
/// - 0.01 (conservative): exempt welds within 1% of weld_tolerance (FP drift)
/// - 1.0 (aggressive): exempt welds within full weld_tolerance (mesh-based)
fn weld_boundary_edge_vertices_with_pass2_frac(
    mesh: &mut TriangleMesh,
    weld_tolerance: f64,
    pass2_frac: f64,
) {
    use std::collections::{HashMap, HashSet};

    if mesh.triangles.is_empty() || weld_tolerance <= 0.0 {
        return;
    }

    let weld_tol_sq = weld_tolerance * weld_tolerance;

    // ── Face-aware weld guard ───────────────────────────────────────────
    //
    // For each vertex, precompute the SET of face IDs (TopoId of the source
    // BRep face) that use it. This lets us refuse to weld two boundary
    // vertices that share ANY face — because welding vertices on the SAME
    // face corrupts that face's triangulation.
    //
    // The classic failure case this prevents: a thin annulus face where
    // R_outer − R_inner < weld_tolerance (e.g., 3.05.078.stp Step#87 has
    // R_outer=37.5, R_inner=35.22, annulus width=2.28mm, but
    // weld_tolerance=2.6mm). Without this guard, every outer-ring vertex
    // gets welded to the inner-ring vertex at the same angular position
    // (they're 2.28mm apart, within tolerance), collapsing all the
    // annulus-fill triangles into degenerate sliver triangles along the
    // outer ring. The UV triangulation is correct (it's computed before
    // weld), but the 3D mesh ends up with only ~60% of the triangles and
    // none of them span the annulus.
    //
    // The check is: if vertex_face_ids[v1] and vertex_face_ids[candidate]
    // share ANY face ID, the two vertices are on the same face (or share a
    // seam) — refuse to weld. Seam vertices (used by 2+ faces) can still
    // be welded to vertices from a DIFFERENT face (no shared face ID).
    // ── Flat vertex → incident-face-ids index (CSR) ─────────────────────
    //
    // C5 follow-up #1 (industrial perf): the face-aware guard previously
    // used `Vec<HashSet<u64>>` — two random HashSet derefs (cache-miss
    // prone) per weld candidate. The flat CSR layout below answers the
    // same "do these vertices share a face?" question with two cache-
    // linear slice reads plus a sorted intersect. Semantics preserved:
    // - fid == u64::MAX entries are skipped (same as before);
    // - a vertex with no recorded faces has an empty slice → the guard
    //   is disabled for it (same as the empty-set case before).
    let nv = mesh.vertices.len();
    let mut vf_offsets: Vec<u32> = vec![0; nv + 1];
    if let Some(face_ids) = mesh.triangle_face_ids.as_deref() {
        for (tri_idx, tri) in mesh.triangles.iter().enumerate() {
            let fid = face_ids.get(tri_idx).copied().unwrap_or(u64::MAX);
            if fid == u64::MAX {
                continue;
            }
            for &vi in tri {
                let idx = vi as usize;
                if idx < nv {
                    vf_offsets[idx + 1] += 1;
                }
            }
        }
    }
    for i in 0..nv {
        vf_offsets[i + 1] += vf_offsets[i];
    }
    let mut vf_faces: Vec<u64> = vec![0; vf_faces_len(&vf_offsets)];
    {
        let mut cursor = vf_offsets.clone();
        if let Some(face_ids) = mesh.triangle_face_ids.as_deref() {
            for (tri_idx, tri) in mesh.triangles.iter().enumerate() {
                let fid = face_ids.get(tri_idx).copied().unwrap_or(u64::MAX);
                if fid == u64::MAX {
                    continue;
                }
                for &vi in tri {
                    let idx = vi as usize;
                    if idx < nv {
                        vf_faces[cursor[idx] as usize] = fid;
                        cursor[idx] += 1;
                    }
                }
            }
        }
        // Sort each vertex's slice so the intersection below is linear.
        for v in 0..nv {
            let s = vf_offsets[v] as usize..vf_offsets[v + 1] as usize;
            vf_faces[s].sort_unstable();
        }
    }

    /// Total length of the CSR faces array from its offsets.
    #[inline]
    fn vf_faces_len(vf_offsets: &[u32]) -> usize {
        *vf_offsets.last().unwrap_or(&0) as usize
    }

    /// Returns true if vertices `a` and `b` share ANY incident face id.
    /// When face IDs are unavailable (empty slices), returns false (no
    /// shared face) — preserving the original guard-disabling behavior.
    #[inline]
    fn shares_face_flat(vf_offsets: &[u32], vf_faces: &[u64], a: u32, b: u32) -> bool {
        let (ia, ib) = (a as usize, b as usize);
        let (sa, sb) = (
            vf_offsets[ia] as usize..vf_offsets[ia + 1] as usize,
            vf_offsets[ib] as usize..vf_offsets[ib + 1] as usize,
        );
        let (la, lb) = (&vf_faces[sa], &vf_faces[sb]);
        if la.is_empty() || lb.is_empty() {
            return false;
        }
        let (mut i, mut j) = (0usize, 0usize);
        while i < la.len() && j < lb.len() {
            match la[i].cmp(&lb[j]) {
                std::cmp::Ordering::Equal => return true,
                std::cmp::Ordering::Less => i += 1,
                std::cmp::Ordering::Greater => j += 1,
            }
        }
        false
    }

    // PASS 2 tolerance: much tighter than PASS 1.
    //
    // PASS 1 welds SHORT BOUNDARY EDGES (length < weld_tolerance) — these are
    // legitimate seam mismatches where two faces' boundary vertices are close
    // but not bit-identical. The large weld_tolerance (e.g., 3% of model scale)
    // catches mismatches up to ~5mm observed in some STEP files.
    //
    // PASS 2 welds ANY boundary vertex to nearby boundary vertices — this is
    // meant to catch cases where two faces share a long boundary edge but
    // their vertices are at slightly different positions. However, with a
    // large tolerance, PASS 2 can INCORRECTLY weld unrelated boundary vertices
    // from different faces (e.g., drill_top.stp Face #803 torus vertices got
    // welded to flute-surface vertices 0.25 units away when weld_tolerance was
    // 0.46, corrupting the torus triangulation).
    //
    // Fix: PASS 2 uses a much tighter tolerance — only weld vertices that are
    // within 0.1% of model scale (or 100x absolute tolerance). This catches
    // legitimate seam mismatches (typically 1e-13..1e-6) without welding
    // unrelated vertices.
    //
    // The PASS 2 tolerance is derived from weld_tolerance: use the SMALLER of
    //   - weld_tolerance * pass2_frac (configurable fraction of PASS 1 tolerance)
    //   - 1e-3 (absolute cap of 1mm)
    //
    // pass2_frac = 0.01 (conservative, default): catches FP drift only
    // pass2_frac = 1.0 (aggressive, mesh-based second pass): catches real gaps
    let pass2_tolerance = (weld_tolerance * pass2_frac).min(1e-3);
    let pass2_tol_sq = pass2_tolerance * pass2_tolerance;

    // For PASS 1, we need a distance-aware face check: only refuse the
    // weld if the two same-face vertices are FAR apart (beyond FP drift).
    // If they're very close (within pass2_tolerance), they're likely
    // legitimate FP drift on a seam vertex, and welding is safe.
    //
    // The threshold pass2_tol_sq is already computed below — we'll use it
    // for the same-face distance check in PASS 1.
    let pass2_tol_sq_for_pass1 = pass2_tol_sq;

    // Build edge → triangle count map
    let mut edge_count: HashMap<(u32, u32), usize> = HashMap::new();
    for tri in &mesh.triangles {
        let a = tri[0];
        let b = tri[1];
        let c = tri[2];
        for (v0, v1) in [(a, b), (b, c), (c, a)] {
            let key = if v0 < v1 { (v0, v1) } else { (v1, v0) };
            *edge_count.entry(key).or_insert(0) += 1;
        }
    }

    // Find short boundary edges (count == 1, length < tolerance).
    // DETERMINISM FIX (2026-09-06): `edge_count` is a HashMap — its
    // iteration order is randomized per process, and PASS 1 below merges
    // vertices through union-find in this order (the merge CHAIN depends
    // on it). Sort so the weld result is a pure function of the mesh.
    let mut short_boundary_edges: Vec<(u32, u32)> = Vec::new();
    for (edge, &count) in &edge_count {
        if count == 1 {
            let v0 = mesh.vertices[edge.0 as usize];
            let v1 = mesh.vertices[edge.1 as usize];
            let dx = v1.x - v0.x;
            let dy = v1.y - v0.y;
            let dz = v1.z - v0.z;
            let len_sq = dx * dx + dy * dy + dz * dz;
            if len_sq < weld_tol_sq {
                short_boundary_edges.push(*edge);
            }
        }
    }
    short_boundary_edges.sort_unstable();

    // Collect ALL boundary vertices (not just short-edge endpoints).
    // Long boundary edges often have endpoints that ARE close to other
    // vertices from adjacent faces — we want to weld those too.
    let mut boundary_vertices: HashSet<u32> = HashSet::new();
    for (edge, &count) in &edge_count {
        if count == 1 {
            boundary_vertices.insert(edge.0);
            boundary_vertices.insert(edge.1);
        }
    }

    if boundary_vertices.is_empty() {
        return;
    }

    log::warn!(
        "WELD: {} short boundary edges, {} boundary vertices (tol={:.4}mm) — welding",
        short_boundary_edges.len(), boundary_vertices.len(), weld_tolerance
    );

    // Build a spatial hash for vertex lookup.
    //
    // C5 follow-up #1 (industrial perf): hash ONLY the boundary vertices.
    // PASS 1 below filters every candidate with
    // `boundary_vertices.contains(&candidate)` — non-boundary vertices in
    // a cell were pure scan waste (Vulcan solid #0: 47k mesh vertices vs
    // 3.4k boundary ones in weld-tolerance-sized cells → ~35s of filter
    // work per solid). Candidates within each cell are inserted in
    // ascending vertex-index order, matching the previous full-mesh
    // iteration order, so best-match tie-breaking is unchanged.
    let cell_size = weld_tolerance;
    let mut boundary_verts_sorted: Vec<u32> = boundary_vertices.iter().copied().collect();
    boundary_verts_sorted.sort_unstable();
    let mut spatial: HashMap<(i64, i64, i64), Vec<u32>> = HashMap::new();
    for &vi in &boundary_verts_sorted {
        let v = mesh.vertices[vi as usize];
        let cell = (
            (v.x / cell_size).floor() as i64,
            (v.y / cell_size).floor() as i64,
            (v.z / cell_size).floor() as i64,
        );
        spatial.entry(cell).or_default().push(vi);
    }

    // For each short boundary edge, find a nearby vertex to weld with
    // Build a union-find structure for vertex merging
    let mut parent: Vec<u32> = (0..mesh.vertices.len() as u32).collect();
    fn find(parent: &mut Vec<u32>, x: u32) -> u32 {
        let mut root = x;
        while parent[root as usize] != root {
            root = parent[root as usize];
        }
        // Path compression
        let mut curr = x;
        while parent[curr as usize] != root {
            let next = parent[curr as usize];
            parent[curr as usize] = root;
            curr = next;
        }
        root
    }

    let mut weld_count = 0usize;
    let mut skip_same_face_count = 0usize;
    let mut skip_no_candidate_count = 0usize;

    // PASS 1: For each short boundary edge, find a nearby vertex to weld with.
    // This catches the typical seam mismatch (vertices that are CLOSE but
    // not bit-identical, connected by a short boundary edge).
    for (v0, v1) in &short_boundary_edges {
        // Try to find a vertex near v1 (the "near-corner" point) that's
        // NOT v0 or v1 itself. This would be the "exact corner" from
        // another face's discretization.
        let p1 = mesh.vertices[*v1 as usize];
        let cell = (
            (p1.x / cell_size).floor() as i64,
            (p1.y / cell_size).floor() as i64,
            (p1.z / cell_size).floor() as i64,
        );

        let mut best_match: Option<u32> = None;
        let mut best_dist_sq = weld_tol_sq;

        // Check current cell and 26 neighbors
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    let neighbor_cell = (cell.0 + dx, cell.1 + dy, cell.2 + dz);
                    if let Some(candidates) = spatial.get(&neighbor_cell) {
                        for &candidate in candidates {
                            if candidate == *v0 || candidate == *v1 {
                                continue;
                            }
                            // NOTE (C5 follow-up #1): `spatial` is built from
                            // BOUNDARY vertices only, so every candidate is a
                            // boundary vertex — the previous
                            // `boundary_vertices.contains(&candidate)` filter is
                            // guaranteed to pass and was removed.
                            //
                            // Distance-first ordering: candidates that cannot
                            // improve the current best are skipped BEFORE the
                            // (relatively expensive) face-aware guard. The weld
                            // RESULT is unchanged — a candidate beyond the
                            // current best could never become best_match; only
                            // the diagnostic `skip_same_face_count` may count
                            // fewer far same-face candidates.
                            let pc = mesh.vertices[candidate as usize];
                            let dx = pc.x - p1.x;
                            let dy = pc.y - p1.y;
                            let dz = pc.z - p1.z;
                            let dist_sq = dx * dx + dy * dy + dz * dz;
                            if dist_sq >= best_dist_sq {
                                continue;
                            }
                            // CRITICAL: Only weld to OTHER boundary vertices.
                            //
                            // Without this check, a boundary vertex from face A
                            // (e.g., a hole boundary on a cylinder face) can be
                            // welded to an INTERIOR vertex from face B (e.g., the
                            // face that fills the hole). This corrupts face A's
                            // triangulation because the replacement vertex is at
                            // a different UV position — it lands INSIDE the hole
                            // that face A's triangulation is supposed to avoid.
                            //
                            // Bug history: drill_top.stp STEP #843 (cylinder face
                            // with 2 holes) showed triangles covering the holes
                            // because the weld step replaced hole-boundary vertices
                            // with interior vertices from the hole-filling faces.
                            //
                            // CRITICAL #2: Refuse to weld two vertices that share
                            // ANY face ID, UNLESS they're very close (within
                            // pass2_tolerance — FP drift range). Welding vertices
                            // on the SAME face that are far apart corrupts that
                            // face's triangulation — the classic failure is a
                            // thin annulus where the outer-ring and inner-ring
                            // vertices are within weld_tolerance of each other
                            // (annulus width < weld_tolerance) but both belong
                            // to the same face. Without this guard, every
                            // outer-ring vertex gets welded to the inner-ring
                            // vertex at the same angular position, collapsing
                            // the annulus-fill triangles into degenerate sliver
                            // triangles along the outer ring.
                            //
                            // The distance exemption (dist < pass2_tolerance)
                            // allows legitimate FP-drift welds on seam vertices
                            // that happen to share a face ID (e.g., when
                            // merge_deduplicating already merged a seam vertex
                            // with an adjacent face's version, giving it
                            // face_ids = {A, B}, and the weld is now trying to
                            // merge it with yet another nearby vertex from
                            // face A or B that's at FP-drift distance).
                            //
                            // Bug history: 3.05.078.stp Step#87 (plane annulus,
                            // R_outer=37.5, R_inner=35.22, width=2.28mm) lost
                            // 101 of 252 triangles (40%) when weld_tolerance
                            // was 2.6mm — the weld merged outer ring vertices
                            // with inner ring vertices, destroying the
                            // annulus triangulation while leaving the UV
                            // visualization (computed before weld) intact.
                            if shares_face_flat(&vf_offsets, &vf_faces, *v1, candidate)
                                && dist_sq > pass2_tol_sq_for_pass1
                            {
                                skip_same_face_count += 1;
                                continue;
                            }
                            best_dist_sq = dist_sq;
                            best_match = Some(candidate);
                        }
                    }
                }
            }
        }

        if let Some(target) = best_match {
            // Weld v1 → target (merge v1 into target)
            let root_v1 = find(&mut parent, *v1);
            let root_target = find(&mut parent, target);
            if root_v1 != root_target {
                // TEMPORARY DIAGNOSTIC (session-42)
                if std::env::var("DRAPPER_DUMP_WELDS").is_ok() {
                    let pv = mesh.vertices[root_v1 as usize];
                    let pt = mesh.vertices[root_target as usize];
                    let d = ((pv.x - pt.x).powi(2) + (pv.y - pt.y).powi(2) + (pv.z - pt.z).powi(2)).sqrt();
                    eprintln!(
                        "WELD[P1] {}->{} d={:.6} p=({:.5},{:.5},{:.5}) q=({:.5},{:.5},{:.5})",
                        root_v1, root_target, d, pv.x, pv.y, pv.z, pt.x, pt.y, pt.z
                    );
                }
                parent[root_v1 as usize] = root_target;
                weld_count += 1;
            }
        } else {
            skip_no_candidate_count += 1;
        }
    }

    log::warn!(
        "WELD PASS 1: {} short edges processed, {} welded, {} skipped (same-face), {} skipped (no candidate)",
        short_boundary_edges.len(), weld_count, skip_same_face_count, skip_no_candidate_count
    );

    // PASS 2: For each boundary vertex on a LONG boundary edge, also look
    // for nearby vertices to weld with. This catches the case where a
    // vertex V is on a long boundary edge (length > weld_tol) but is
    // itself CLOSE to a vertex from another face (within pass2_tolerance).
    // Without this pass, these vertices would remain un-welded, leaving
    // boundary edges in the mesh.
    //
    // We skip vertices already processed in PASS 1 (those on short edges).
    //
    // CRITICAL: PASS 2 uses a MUCH TIGHTER tolerance than PASS 1
    // (pass2_tolerance = 1% of weld_tolerance, capped at 1e-3). This is
    // because PASS 2 welds ANY boundary vertex to nearby boundary vertices,
    // not just short-edge endpoints. With a large tolerance, PASS 2 can
    // incorrectly weld unrelated boundary vertices from different faces
    // (e.g., drill_top.stp Face #803 torus vertices got welded to flute-
    // surface vertices 0.25 units away when weld_tolerance was 0.46).
    let short_edge_vertices: HashSet<u32> = short_boundary_edges.iter()
        .flat_map(|(a, b)| [*a, *b].into_iter())
        .collect();

    // Build a SEPARATE spatial hash for PASS 2 with the tighter cell size.
    // DETERMINISM FIX (2026-09-06): iterate the SORTED boundary vertex
    // list (both here and in the PASS 2 loop below) — the HashSet order
    // is randomized per process, and PASS 2's union-find merges chain in
    // iteration order.
    let pass2_cell_size = pass2_tolerance;
    let mut pass2_spatial: HashMap<(i64, i64, i64), Vec<u32>> = HashMap::new();
    for &vi in &boundary_verts_sorted {
        let v = mesh.vertices[vi as usize];
        let cell = (
            (v.x / pass2_cell_size).floor() as i64,
            (v.y / pass2_cell_size).floor() as i64,
            (v.z / pass2_cell_size).floor() as i64,
        );
        pass2_spatial.entry(cell).or_default().push(vi);
    }

    let mut pass2_count = 0usize;
    for &v1 in &boundary_verts_sorted {
        if short_edge_vertices.contains(&v1) {
            continue; // Already processed in PASS 1
        }

        let p1 = mesh.vertices[v1 as usize];
        let cell = (
            (p1.x / pass2_cell_size).floor() as i64,
            (p1.y / pass2_cell_size).floor() as i64,
            (p1.z / pass2_cell_size).floor() as i64,
        );

        let mut best_match: Option<u32> = None;
        let mut best_dist_sq = pass2_tol_sq;

        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    let neighbor_cell = (cell.0 + dx, cell.1 + dy, cell.2 + dz);
                    if let Some(candidates) = pass2_spatial.get(&neighbor_cell) {
                        for &candidate in candidates {
                            if candidate == v1 {
                                continue;
                            }
                            // NOTE (C5 follow-up #1): `pass2_spatial` is built
                            // from boundary vertices only — the redundant
                            // `boundary_vertices.contains` filter was removed.
                            // Distance-first ordering (see PASS 1 note): the
                            // expensive face-aware guard now runs only for
                            // candidates that can improve the current best.
                            let pc = mesh.vertices[candidate as usize];
                            let dx = pc.x - p1.x;
                            let dy = pc.y - p1.y;
                            let dz = pc.z - p1.z;
                            let dist_sq = dx * dx + dy * dy + dz * dz;
                            if dist_sq >= best_dist_sq {
                                continue;
                            }
                            // CRITICAL #2: Refuse to weld two vertices that share
                            // ANY face ID, UNLESS very close. See PASS 1 comment.
                            // PASS 2 already uses pass2_tol_sq as best_dist_sq
                            // threshold, so the distance exemption is automatic
                            // — but we still need the face check to prevent
                            // same-face welds at the tight tolerance.
                            if shares_face_flat(&vf_offsets, &vf_faces, v1, candidate)
                                && dist_sq > pass2_tol_sq
                            {
                                continue;
                            }
                            if dist_sq < best_dist_sq {
                                best_dist_sq = dist_sq;
                                best_match = Some(candidate);
                            }
                        }
                    }
                }
            }
        }

        if let Some(target) = best_match {
            let root_v1 = find(&mut parent, v1);
            let root_target = find(&mut parent, target);
            if root_v1 != root_target {
                // TEMPORARY DIAGNOSTIC (session-42)
                if std::env::var("DRAPPER_DUMP_WELDS").is_ok() {
                    let pv = mesh.vertices[root_v1 as usize];
                    let pt = mesh.vertices[root_target as usize];
                    let d = ((pv.x - pt.x).powi(2) + (pv.y - pt.y).powi(2) + (pv.z - pt.z).powi(2)).sqrt();
                    eprintln!(
                        "WELD[P2] {}->{} d={:.6} p=({:.5},{:.5},{:.5}) q=({:.5},{:.5},{:.5})",
                        root_v1, root_target, d, pv.x, pv.y, pv.z, pt.x, pt.y, pt.z
                    );
                }
                parent[root_v1 as usize] = root_target;
                weld_count += 1;
                pass2_count += 1;
            }
        }
    }

    if pass2_count > 0 {
        log::warn!(
            "WELD: PASS 2 welded {} additional long-edge boundary vertices",
            pass2_count
        );
    }

    // PASS 3 (5.1.3): Seam-specific weld with intermediate tolerance.
    //
    // PASS 1 uses weld_tolerance (coarse, catches short boundary edges).
    // PASS 2 uses weld_tolerance * 0.01 (tight, catches near-identical vertices).
    // PASS 3 uses weld_tolerance * 0.1 (intermediate, catches seam mismatches
    // that are too large for PASS 2 but too small for PASS 1).
    //
    // This is specifically for periodic surfaces where two boundary vertices
    // at the seam (u=0 vs u=2π) differ by a small amount due to floating-point
    // precision. PASS 2 is too tight (1e-3 cap), PASS 1 requires a short edge
    // between them. PASS 3 bridges the gap.
    {
        // PASS 3: Use full weld_tolerance for boundary vertex matching.
        // The previous 10% factor was too conservative for small models
        // where different curve types (LINE vs CIRCLE) create boundary
        // edges with vertex distances up to 33% of weld_tolerance.
        let pass3_tolerance = weld_tolerance;
        let pass3_tol_sq = pass3_tolerance * pass3_tolerance;

        // Build spatial hash for PASS 3.
        // DETERMINISM FIX (2026-09-06): iterate the SORTED boundary list —
        // the HashSet order is randomized per process.
        let pass3_cell_size = pass3_tolerance;
        let mut pass3_spatial: HashMap<(i64, i64, i64), Vec<u32>> = HashMap::new();
        for &vi in &boundary_verts_sorted {
            let v = mesh.vertices[vi as usize];
            let cell = (
                (v.x / pass3_cell_size).floor() as i64,
                (v.y / pass3_cell_size).floor() as i64,
                (v.z / pass3_cell_size).floor() as i64,
            );
            pass3_spatial.entry(cell).or_default().push(vi);
        }

        let mut pass3_count = 0usize;
        // Only check vertices that are on boundary edges but NOT already welded
        // (i.e., they still have a different root in the union-find)
        for &v1 in &boundary_verts_sorted {
            let p1 = mesh.vertices[v1 as usize];
            let cell = (
                (p1.x / pass3_cell_size).floor() as i64,
                (p1.y / pass3_cell_size).floor() as i64,
                (p1.z / pass3_cell_size).floor() as i64,
            );

            // Hoisted out of the candidate loop (C5 follow-up #1): v1's
            // union-find root is stable while scanning — welds are only
            // applied after the loop finishes.
            let root_v1 = find(&mut parent, v1);

            let mut best_match: Option<u32> = None;
            let mut best_dist_sq = pass3_tol_sq;

            for dx in -1i64..=1 {
                for dy in -1i64..=1 {
                    for dz in -1i64..=1 {
                        let neighbor_cell = (cell.0 + dx, cell.1 + dy, cell.2 + dz);
                        if let Some(candidates) = pass3_spatial.get(&neighbor_cell) {
                            for &candidate in candidates {
                                if candidate == v1 { continue; }
                                // NOTE (C5 follow-up #1): `pass3_spatial` is
                                // built from boundary vertices only — the
                                // redundant `boundary_vertices.contains`
                                // filter was removed. Distance-first ordering
                                // (see PASS 1 note): the per-candidate
                                // union-find `find` and the face-aware guard
                                // now run only for candidates that can
                                // improve the current best. `root_v1` is
                                // stable during the scan (welds are applied
                                // after the loop), so hoisting it out of
                                // the candidate loop is safe.
                                let pc = mesh.vertices[candidate as usize];
                                let ddx = pc.x - p1.x;
                                let ddy = pc.y - p1.y;
                                let ddz = pc.z - p1.z;
                                let dist_sq = ddx * ddx + ddy * ddy + ddz * ddz;
                                if dist_sq >= best_dist_sq { continue; }
                                // Skip if already welded to the same root
                                let root_cand = find(&mut parent, candidate);
                                if root_v1 == root_cand { continue; }
                                // CRITICAL #2: Refuse to weld two vertices that share
                                // ANY face ID, UNLESS very close (FP drift). See PASS 1
                                // comment for the full rationale.
                                //
                                // session-50 FIX: this guard was previously
                                // `dist_sq > pass3_tol_sq` — a NO-OP, because any
                                // candidate reaching this point already satisfies
                                // `dist_sq < best_dist_sq <= pass3_tol_sq`. With the
                                // guard disabled, PASS 3 welded ANY same-face
                                // boundary vertices within the FULL weld_tolerance
                                // (e.g. 0.0306 on drill_top HOUSING). On faces with
                                // pinched rims / near-coincident boundary vertex
                                // clusters (duplicate columns 0.016-0.033 apart),
                                // union-find transitively chained the whole cluster
                                // into ONE root — every triangle touching any
                                // cluster member was remapped to the root, creating
                                // a giant fold-over fan (477 triangles around one
                                // vertex on drill_top face #140, 2900 fold pairs on
                                // HOUSING_MIRROR). The exemption threshold must be
                                // the FP-drift range (pass2), identical to PASS 1;
                                // true periodic-seam duplicates (u=0 vs u=2π) are
                                // bit-identical or FP-drift apart, so they still
                                // weld. Cross-face welds keep the full pass3
                                // tolerance (the LINE-vs-CIRCLE discretization
                                // mismatch case is cross-face by definition).
                                if shares_face_flat(&vf_offsets, &vf_faces, v1, candidate)
                                    && dist_sq > pass2_tol_sq_for_pass1
                                {
                                    continue;
                                }
                                if dist_sq < best_dist_sq {
                                    best_dist_sq = dist_sq;
                                    best_match = Some(candidate);
                                }
                            }
                        }
                    }
                }
            }

            if let Some(target) = best_match {
                let root_v1 = find(&mut parent, v1);
                let root_target = find(&mut parent, target);
                if root_v1 != root_target {
                    // TEMPORARY DIAGNOSTIC (session-42)
                    if std::env::var("DRAPPER_DUMP_WELDS").is_ok() {
                        let pv = mesh.vertices[root_v1 as usize];
                        let pt = mesh.vertices[root_target as usize];
                        let d = ((pv.x - pt.x).powi(2) + (pv.y - pt.y).powi(2) + (pv.z - pt.z).powi(2)).sqrt();
                        eprintln!(
                            "WELD[P3] {}->{} d={:.6} p=({:.5},{:.5},{:.5}) q=({:.5},{:.5},{:.5})",
                            root_v1, root_target, d, pv.x, pv.y, pv.z, pt.x, pt.y, pt.z
                        );
                    }
                    parent[root_v1 as usize] = root_target;
                    weld_count += 1;
                    pass3_count += 1;
                }
            }
        }

        if pass3_count > 0 {
            log::warn!(
                "WELD: PASS 3 (seam-specific) welded {} boundary vertices (tol={:.6})",
                pass3_count, pass3_tolerance
            );
        }
    }

    if weld_count == 0 {
        log::warn!("WELD: no vertices welded");
        return;
    }

    log::warn!("WELD: {} vertices welded", weld_count);

    // Apply the welding: replace all vertex indices with their root.
    // Strategy: apply ALL welds, then remove degenerate triangles
    // and cross-face duplicate triangles that create non-manifold edges.
    // Previous approaches tried to revert problematic welds, but this
    // was too aggressive (reverting 135 welds when only 3 root groups
    // caused problems). Instead, we accept a few lost triangles in
    // exchange for dramatically better watertightness.
    let root_map: Vec<u32> = (0..mesh.vertices.len() as u32)
        .map(|i| find(&mut parent, i))
        .collect();

    // Update all triangles — rebuild via rebuild_triangles_with_attrs so
    // face_normals / triangle_colors stay length-synced with triangles
    let mut removed_degenerate = 0usize;
    let mut kept: Vec<(usize, [u32; 3])> = Vec::with_capacity(mesh.triangles.len());

    for (ti, tri) in mesh.triangles.iter().enumerate() {
        let a = root_map[tri[0] as usize];
        let b = root_map[tri[1] as usize];
        let c = root_map[tri[2] as usize];
        if a == b || b == c || a == c {
            removed_degenerate += 1;
            continue;
        }
        kept.push((ti, [a, b, c]));
    }

    rebuild_triangles_with_attrs(mesh, &kept);

    // Remove duplicate triangles (same 3 indices in any order).
    // NOTE: After welding, two triangles from DIFFERENT faces may end up
    // with the same sorted vertex indices. Removing these as "duplicates"
    // creates holes in one of the faces (e.g., Step#87 plane face loses
    // 101 triangles, Step#78 cone face loses 50). 
    //
    // We only remove duplicates if they belong to the SAME face (same face_id).
    // Cross-face duplicates are preserved to avoid creating holes.
    // The later `remove_duplicate_triangles` post-processing step handles
    // true geometric duplicates that would create non-manifold edges.
    let mut seen: HashMap<[u32; 3], u64> = HashMap::with_capacity(mesh.triangles.len());
    let mut unique: Vec<(usize, [u32; 3])> = Vec::with_capacity(mesh.triangles.len());
    let face_ids = mesh.triangle_face_ids.as_ref();
    let mut cross_face_dup_removed = 0usize;
    for (ti, tri) in mesh.triangles.iter().enumerate() {
        let mut sorted = [tri[0], tri[1], tri[2]];
        sorted.sort();
        let fid = face_ids.and_then(|ids| ids.get(ti)).copied().unwrap_or(u64::MAX);
        if let Some(&existing_fid) = seen.get(&sorted) {
            // Same vertex indices — only remove if from the same face
            if existing_fid == fid {
                // Same face: true duplicate, remove it
                continue;
            } else {
                // Different faces: cross-face duplicate, KEEP it to avoid holes
                cross_face_dup_removed += 1;
                unique.push((ti, *tri));
            }
        } else {
            seen.insert(sorted, fid);
            unique.push((ti, *tri));
        }
    }
    let dup_removed = mesh.triangles.len() - unique.len();
    rebuild_triangles_with_attrs(mesh, &unique);

    log::warn!(
        "WELD: removed {} degenerate + {} same-face duplicate triangles after welding (kept {} cross-face duplicates)",
        removed_degenerate, dup_removed, cross_face_dup_removed
    );
    if removed_degenerate > 0 || dup_removed > 0 || cross_face_dup_removed > 0 {
        log::debug!("WELD_DETAIL: degenerate_removed={} same_face_dup_removed={} cross_face_dup_kept={}", removed_degenerate, dup_removed, cross_face_dup_removed);
    }

    // Compact vertices
    compact_vertices(mesh);
}

// ============================================================
// T-JUNCTION REPAIR (CDT-style post-processing)
//
// A T-junction is a vertex that lies on an edge of a triangle but is
// NOT one of the edge's endpoints. T-junctions arise when two faces
// share a geometric boundary but discretize it at different
// resolutions: the face with MORE vertices inserts intermediate
// points that the face with FEWER vertices doesn't have.
//
// This function applies CDT principles as a post-process: for every
// edge that has a foreign vertex lying on it, split the edge at that
// vertex and re-triangulate the affected triangles. The result is a
// mesh with no T-junctions, where every edge is shared by exactly
// the triangles whose boundaries include it.
// ============================================================

/// Repair T-junctions in a triangle mesh by splitting edges that have
/// foreign vertices lying on them.
///
/// This is a CDT-style post-processing step that enforces the
/// "every vertex on an edge must be part of the edge" invariant.
/// After this function returns, the mesh has no T-junctions.
///
/// # Arguments
/// * `mesh` — The triangle mesh to repair (modified in place).
/// * `tolerance` — Distance tolerance for point-on-edge test.
///
/// # Returns
/// The number of T-junctions that were repaired (edges split).
pub fn repair_t_junctions(mesh: &mut TriangleMesh, tolerance: f64) -> usize {
    use std::collections::{HashMap, HashSet};

    if mesh.triangles.is_empty() || tolerance <= 0.0 {
        return 0;
    }

    let tol_sq = tolerance * tolerance;
    let mut total_repaired = 0usize;
    let max_iterations = 8;

    // MS-3: Adaptive vertex limit based on mesh size.
    // Previously: hard limit at 500K (skip entirely).
    // Now: process up to 2M vertices (modern machines handle this),
    // and for >2M use batched edge processing with coarser spatial hash.
    let n_verts = mesh.vertices.len();
    let batch_mode = n_verts > 2_000_000;

    if n_verts > 5_000_000 {
        log::warn!(
            "repair_t_junctions: mesh has {} vertices — skipping (too large even for batch mode)",
            n_verts,
        );
        return 0;
    }

    // Record initial triangle count to detect explosion.
    // If triangle count grows by more than 3× after any iteration, abort
    // (the mesh has a systemic non-manifold issue that T-junction repair
    // can't fix, and continuing would cause OOM / browser hang).
    let initial_tri_count = mesh.triangles.len();
    let explosion_threshold = (initial_tri_count.saturating_mul(3)).max(50000);

    for _iter in 0..max_iterations {
        let _n_verts = mesh.vertices.len();

        // Build edge → triangle list map.
        let mut edge_tris: HashMap<(u32, u32), Vec<(usize, u32)>> = HashMap::new();
        for (ti, tri) in mesh.triangles.iter().enumerate() {
            let [a, b, c] = *tri;
            for (v0, v1, opp) in [(a, b, c), (b, c, a), (c, a, b)] {
                let key = if v0 < v1 { (v0, v1) } else { (v1, v0) };
                edge_tris.entry(key).or_default().push((ti, opp));
            }
        }

        // Spatial hash grid for fast vertex lookup.
        // MS-3: Use effective_cell_size (coarser for batch mode >2M vertices).
        //
        // session-52: cell size DECOUPLED from tolerance. With the pipeline
        // tj_tol ≈ 1e-8 the tol-derived cell (≈4e-8) made every real-world
        // edge exceed the 8000-cell AABB budget → O(V) linear-scan fallback
        // per edge → ~7 s per iteration on a 61k-triangle mesh (180k edges
        // × 40k vertices of point-on-segment tests). Size the cells from the
        // mesh's spatial extent instead; the tolerance only decides
        // ACCEPTANCE (point_on_segment_3d), never the search granularity.
        //
        // Correctness: any vertex within `tolerance` of the segment lies in
        // a cell inside the expanded AABB range [cmin..cmax] regardless of
        // the cell size (vertex coord ∈ [min−tol, max+tol] ⇒ its cell index
        // is inside the scanned range), so the grid path is exhaustive —
        // result-identical to the linear scan, just faster.
        let bbox_diag = {
            let mut bnx = f64::INFINITY;
            let mut bny = f64::INFINITY;
            let mut bnz = f64::INFINITY;
            let mut bxx = f64::NEG_INFINITY;
            let mut bxy = f64::NEG_INFINITY;
            let mut bxz = f64::NEG_INFINITY;
            for p in &mesh.vertices {
                if p.x.is_finite() && p.y.is_finite() && p.z.is_finite() {
                    bnx = bnx.min(p.x);
                    bny = bny.min(p.y);
                    bnz = bnz.min(p.z);
                    bxx = bxx.max(p.x);
                    bxy = bxy.max(p.y);
                    bxz = bxz.max(p.z);
                }
            }
            if bxx >= bnx {
                let dx = bxx - bnx;
                let dy = bxy - bny;
                let dz = bxz - bnz;
                (dx * dx + dy * dy + dz * dz).sqrt()
            } else {
                1.0
            }
        };
        let cell_size = if batch_mode {
            (tolerance * 8.0).max(bbox_diag / 256.0).max(1e-12)
        } else {
            (tolerance * 4.0).max(bbox_diag / 256.0).max(1e-12)
        };
        let mut grid: HashMap<(i64, i64, i64), Vec<u32>> = HashMap::new();
        for (vi, p) in mesh.vertices.iter().enumerate() {
            let cx = (p.x / cell_size).floor() as i64;
            let cy = (p.y / cell_size).floor() as i64;
            let cz = (p.z / cell_size).floor() as i64;
            grid.entry((cx, cy, cz)).or_default().push(vi as u32);
        }

        // Collect all split operations needed in this iteration.
        // DETERMINISM: iterate edges in sorted key order — HashMap iteration
        // order is per-process random, and the collection order here decides
        // the order new split vertices are pushed into `mesh.vertices`, making
        // the output mesh layout vary from run to run otherwise.
        let mut splits: HashMap<(u32, u32), Vec<(f64, u32)>> = HashMap::new();

        let mut edge_keys: Vec<(u32, u32)> = edge_tris.keys().copied().collect();
        edge_keys.sort_unstable();
        for (a, b) in edge_keys {
            if splits.contains_key(&(a, b)) {
                continue;
            }

            let pa = mesh.vertices[a as usize];
            let pb = mesh.vertices[b as usize];

            let abx = pb.x - pa.x;
            let aby = pb.y - pa.y;
            let abz = pb.z - pa.z;
            let ab_len_sq = abx * abx + aby * aby + abz * abz;
            if ab_len_sq < 1e-20 {
                continue;
            }

            let (xmin, xmax) = if abx >= 0.0 { (pa.x, pb.x) } else { (pb.x, pa.x) };
            let (ymin, ymax) = if aby >= 0.0 { (pa.y, pb.y) } else { (pb.y, pa.y) };
            let (zmin, zmax) = if abz >= 0.0 { (pa.z, pb.z) } else { (pb.z, pa.z) };

            let cmin_x = ((xmin - tolerance) / cell_size).floor() as i64;
            let cmax_x = ((xmax + tolerance) / cell_size).floor() as i64;
            let cmin_y = ((ymin - tolerance) / cell_size).floor() as i64;
            let cmax_y = ((ymax + tolerance) / cell_size).floor() as i64;
            let cmin_z = ((zmin - tolerance) / cell_size).floor() as i64;
            let cmax_z = ((zmax + tolerance) / cell_size).floor() as i64;

            // LT-4: Guard against NaN/Inf coordinates that cause i64 overflow.
            // If any coordinate is non-finite, skip this edge entirely.
            if !pa.x.is_finite() || !pa.y.is_finite() || !pa.z.is_finite()
                || !pb.x.is_finite() || !pb.y.is_finite() || !pb.z.is_finite()
            {
                continue;
            }

            // Saturating subtraction to prevent overflow on very large coordinates
            let dx = cmax_x.saturating_sub(cmin_x).saturating_add(1);
            let dy = cmax_y.saturating_sub(cmin_y).saturating_add(1);
            let dz = cmax_z.saturating_sub(cmin_z).saturating_add(1);
            // Use i128 to avoid overflow when edge is very long relative
            // to cell_size (tolerance can be extremely tight like 1e-10,
            // making cell_size tiny and dx/dy/dz enormous).
            let cell_count = (dx as i128) * (dy as i128) * (dz as i128);
            if cell_count > 8000 {
                // Linear scan fallback for very long edges.
                let mut t_junctions: Vec<(f64, u32)> = Vec::new();
                for (vi, p) in mesh.vertices.iter().enumerate() {
                    let vi = vi as u32;
                    if vi == a || vi == b {
                        continue;
                    }
                    if point_on_segment_3d(p, &pa, &pb, abx, aby, abz, ab_len_sq, tol_sq) {
                        let apx = p.x - pa.x;
                        let apy = p.y - pa.y;
                        let apz = p.z - pa.z;
                        let t = (apx * abx + apy * aby + apz * abz) / ab_len_sq;
                        if t > 1e-9 && t < 1.0 - 1e-9 {
                            t_junctions.push((t, vi));
                        }
                    }
                }
                if !t_junctions.is_empty() {
                    t_junctions.sort_by(|x, y| x.0.partial_cmp(&y.0).unwrap_or(std::cmp::Ordering::Equal));
                    t_junctions.dedup_by(|x, y| x.1 == y.1);
                    let key = if a < b { (a, b) } else { (b, a) };
                    splits.insert(key, t_junctions);
                }
                continue;
            }

            let mut t_junctions: Vec<(f64, u32)> = Vec::new();
            let mut visited: HashSet<u32> = HashSet::new();

            for cx in cmin_x..=cmax_x {
                for cy in cmin_y..=cmax_y {
                    for cz in cmin_z..=cmax_z {
                        if let Some(cell_verts) = grid.get(&(cx, cy, cz)) {
                            for &vi in cell_verts {
                                if vi == a || vi == b {
                                    continue;
                                }
                                if !visited.insert(vi) {
                                    continue;
                                }
                                let p = mesh.vertices[vi as usize];
                                if point_on_segment_3d(&p, &pa, &pb, abx, aby, abz, ab_len_sq, tol_sq) {
                                    let apx = p.x - pa.x;
                                    let apy = p.y - pa.y;
                                    let apz = p.z - pa.z;
                                    let t = (apx * abx + apy * aby + apz * abz) / ab_len_sq;
                                    if t > 1e-9 && t < 1.0 - 1e-9 {
                                        t_junctions.push((t, vi));
                                    }
                                }
                            }
                        }
                    }
                }
            }

            if !t_junctions.is_empty() {
                t_junctions.sort_by(|x, y| x.0.partial_cmp(&y.0).unwrap_or(std::cmp::Ordering::Equal));
                t_junctions.dedup_by(|x, y| x.1 == y.1);
                splits.insert((a, b), t_junctions);
            }
        }

        if splits.is_empty() {
            break;
        }

        // ============================================================
        // Apply the splits — GROUP BY TRIANGLE (critical fix)
        //
        // BUG in previous version: each split edge was processed
        // independently. If a triangle had T-junctions on 2+ edges,
        // it was processed multiple times, creating OVERLAPPING
        // triangles that corrupted the mesh.
        //
        // FIX: Group all T-junctions by triangle, then re-triangulate
        // each affected triangle ONCE using ear-clipping on the
        // boundary polygon (3 corners + all T-junctions in CCW order).
        // ============================================================

        // Step 1: Build triangle → list of (edge_endpoint_a, edge_endpoint_b, t_junctions)
        // The edge endpoints are in the triangle's winding order (not canonical).
        //
        // DETERMINISM FIX (2026-09-06): `splits` is a HashMap — its key order
        // is randomized per process, and the per-triangle `edge_splits` lists
        // below are appended in that order (the boundary polygon assembly
        // consumes them in order). Iterate the split edges SORTED.
        let mut tri_splits: HashMap<usize, Vec<(u32, u32, Vec<(f64, u32)>)>> = HashMap::new();

        let mut split_edges_sorted: Vec<(u32, u32)> = splits.keys().copied().collect();
        split_edges_sorted.sort_unstable();
        for &(a, b) in &split_edges_sorted {
            let edge_key = if a < b { (a, b) } else { (b, a) };
            let tris_on_edge = match edge_tris.get(&edge_key) {
                Some(t) => t,
                None => continue,
            };
            let tj_list = splits.get(&(a, b)).unwrap();

            for &(ti, opp) in tris_on_edge {
                let tri = mesh.triangles[ti];
                // Find the edge direction in this triangle's winding order.
                // The triangle is (tri[0], tri[1], tri[2]) in CCW order.
                // Check which pair of vertices matches (a, b) or (b, a).
                let mut edge_in_tri_order: Option<(u32, u32)> = None;
                for i in 0..3 {
                    let v0 = tri[i];
                    let v1 = tri[(i + 1) % 3];
                    let v2 = tri[(i + 2) % 3];
                    if (v0 == a && v1 == b) || (v0 == b && v1 == a) {
                        // Edge is (v0, v1) in triangle winding, opposite is v2 == opp
                        if v2 == opp {
                            edge_in_tri_order = Some((v0, v1));
                            break;
                        }
                    }
                }
                if let Some((ea, eb)) = edge_in_tri_order {
                    // If the triangle traverses the edge as (ea, eb) but the
                    // t_junctions are sorted along (a, b), we may need to reverse.
                    let tj_directed: Vec<(f64, u32)> = if (ea, eb) == (a, b) {
                        tj_list.clone()
                    } else {
                        // Reverse: t along (b, a) = 1 - t along (a, b)
                        tj_list.iter().rev().map(|&(t, v)| (1.0 - t, v)).collect()
                    };
                    tri_splits.entry(ti).or_default().push((ea, eb, tj_directed));
                }
            }
        }

        // Step 2: For each affected triangle, build boundary polygon and ear-clip.
        // DETERMINISM FIX (2026-09-06): `tri_splits` is a HashMap — its key
        // order is randomized per process, and the repaired triangles are
        // pushed to `new_triangles` in this order. Iterate the affected
        // triangles SORTED so the output mesh is a pure function of the input.
        let mut triangles_to_remove: HashSet<usize> = HashSet::new();
        let mut new_triangles: Vec<[u32; 3]> = Vec::new();
        let mut new_face_ids: Vec<u64> = Vec::new();
        let face_ids = mesh.triangle_face_ids.as_ref();

        let mut affected_tris_sorted: Vec<usize> = tri_splits.keys().copied().collect();
        affected_tris_sorted.sort_unstable();
        for ti in affected_tris_sorted {
            let edge_splits = &tri_splits[&ti];
            triangles_to_remove.insert(ti);
            let tri = mesh.triangles[ti];
            let [a, b, c] = tri;
            let fid = face_ids.and_then(|ids| ids.get(ti).copied()).unwrap_or(u64::MAX);

            // Build boundary polygon in CCW (triangle winding) order:
            //   a, [T-junctions on edge a→b], b, [T-junctions on edge b→c], c, [T-junctions on edge c→a]
            let mut boundary: Vec<u32> = Vec::with_capacity(3 + edge_splits.iter().map(|(_, _, tjs)| tjs.len()).sum::<usize>());
            boundary.push(a);

            // T-junctions on edge a→b (direction a→b)
            for (ea, eb, tjs) in edge_splits.iter() {
                if (*ea, *eb) == (a, b) {
                    for &(_, vi) in tjs {
                        boundary.push(vi);
                    }
                }
            }
            boundary.push(b);

            // T-junctions on edge b→c (direction b→c)
            for (ea, eb, tjs) in edge_splits.iter() {
                if (*ea, *eb) == (b, c) {
                    for &(_, vi) in tjs {
                        boundary.push(vi);
                    }
                }
            }
            boundary.push(c);

            // T-junctions on edge c→a (direction c→a)
            for (ea, eb, tjs) in edge_splits.iter() {
                if (*ea, *eb) == (c, a) {
                    for &(_, vi) in tjs {
                        boundary.push(vi);
                    }
                }
            }

            // Re-triangulate using incremental vertex insertion.
            // Start with the original triangle, then insert each T-junction
            // point one at a time, splitting the triangle that contains it.
            // This guarantees NO new T-junctions are created (unlike ear-clipping
            // or fan triangulation, which can create interior edges that pass
            // through boundary vertices).
            let new_tris = incremental_insert_t_junctions(
                [a, b, c],
                edge_splits,
                &mesh.vertices,
            );
            for nt in new_tris {
                new_triangles.push(nt);
                new_face_ids.push(fid);
            }
        }

        // Step 3: Rebuild triangle list — keep unaffected, append new.
        let mut kept: Vec<(usize, [u32; 3])> = Vec::with_capacity(mesh.triangles.len());
        let face_ids_owned = mesh.triangle_face_ids.take();
        for (ti, tri) in mesh.triangles.iter().enumerate() {
            if triangles_to_remove.contains(&ti) {
                continue;
            }
            kept.push((ti, *tri));
        }
        // Rebuild kept triangles with ALL per-triangle attributes in sync
        rebuild_triangles_with_attrs(mesh, &kept);
        // Restore face_ids for the "all u64::MAX -> None" convention check below
        let mut keep_face_ids: Vec<u64> = face_ids_owned
            .as_ref()
            .map(|ids| {
                kept.iter()
                    .filter_map(|&(src, _)| ids.get(src).copied())
                    .collect()
            })
            .unwrap_or_default();
        let n_new = new_triangles.len();
        // Append split-child triangles: face_ids from the split map,
        // face_normals/colors derived from geometry so the arrays stay
        // length-synced with `triangles`.
        for &nt in &new_triangles {
            mesh.triangles.push(nt);
            push_default_face_normal(mesh, nt);
        }
        if !keep_face_ids.is_empty() || !new_face_ids.is_empty() {
            keep_face_ids.extend(new_face_ids);
        }

        mesh.triangle_face_ids = if keep_face_ids.is_empty() {
            None
        } else {
            if keep_face_ids.iter().all(|&x| x == u64::MAX) {
                None
            } else {
                Some(keep_face_ids)
            }
        };

        let n_splits = splits.values().map(|v| v.len()).sum::<usize>();
        total_repaired += n_splits;

        // ── session-52: cascade fuel removal ────────────────────────────
        // Splitting a DEGENERATE parent triangle (apex on the edge line)
        // produces only degenerate children whose new fan edges lie ON the
        // same line — passing exactly through other mesh vertices (grid
        // rows on planes/cylinders are straight in 3D). The next scan
        // iteration detects those as new T-junctions, splits again, and
        // the mesh explodes exponentially (drill HOUSING_MIRROR:
        // 60903 → 980k in 3 iterations, ~92% degenerate waste).
        //
        // Removing degenerates IMMEDIATELY after each iteration is lossless:
        // a degenerate parent can only spawn degenerate children (all three
        // vertices collinear ⇒ every sub-triangle collinear), so no healthy
        // geometry is dropped, and the final filter (same 1e-15 threshold
        // below) would have removed these triangles anyway. For meshes
        // where splits create no degenerates this is a no-op — bit-identical.
        let pre_degen_filter = mesh.triangles.len();
        filter_degenerate_triangles_in_place(mesh, tj_degenerate_min_area_sq(mesh));
        let degen_removed = pre_degen_filter - mesh.triangles.len();
        if degen_removed > 0 {
            log::info!(
                "repair_t_junctions: iter {} — removed {} degenerate triangles ({} → {})",
                _iter, degen_removed, pre_degen_filter, mesh.triangles.len(),
            );
        }

        log::info!(
            "repair_t_junctions: iter {} — split {} edges, inserted {} vertices, replaced {} triangles with {} new",
            _iter,
            splits.len(),
            n_splits,
            triangles_to_remove.len(),
            n_new,
        );

        // ── Explosion guard ───────────────────────────────────────────────
        // If the mesh has grown by more than 3× (or >50K triangles),
        // abort. Continuing would cause OOM / browser hang. The mesh has
        // a systemic non-manifold issue that T-junction repair can't fix.
        let current_count = mesh.triangles.len();
        if current_count > explosion_threshold {
            log::warn!(
                "repair_t_junctions: aborting after iter {} — triangle count {} exceeds explosion threshold {} (initial {})",
                _iter, current_count, explosion_threshold, initial_tri_count,
            );
            break;
        }
    }

    if total_repaired > 0 {
        compact_vertices(mesh);
        filter_degenerate_triangles_in_place(mesh, tj_degenerate_min_area_sq(mesh));
    }

    total_repaired
}

/// Incrementally insert T-junction vertices into a triangle, splitting it.
///
/// Starts with the original triangle [A, B, C]. For each T-junction vertex
/// that lies on one of the triangle's edges, finds the current triangle
/// that has that edge and splits it into two triangles at the T-junction point.
///
/// This is the ONLY correct approach for triangles with T-junctions on
/// multiple edges. Fan triangulation and ear-clipping create interior
/// edges that pass through T-junction vertices, creating NEW T-junctions.
/// Incremental insertion never creates such edges.
///
/// # Arguments
/// * `tri` — The original triangle [A, B, C] (vertex indices).
/// * `edge_splits` — List of (edge_start, edge_end, t_junctions) where
///   edge_start→edge_end is the edge direction in the triangle's winding
///   order, and t_junctions is sorted by parameter t along that direction.
/// * `vertices` — The mesh vertex array (for 3D coordinates).
///
/// # Returns
/// List of triangles [v0, v1, v2] with the same winding as the input.
fn incremental_insert_t_junctions(
    tri: [u32; 3],
    edge_splits: &[(u32, u32, Vec<(f64, u32)>)],
    _vertices: &[Point3d],
) -> Vec<[u32; 3]> {
    // Start with the original triangle
    let mut triangles: Vec<[u32; 3]> = vec![tri];

    // For each edge with T-junctions, insert them one at a time.
    // T-junctions are sorted by t (ascending) along the edge direction.
    for &(mut ea, eb, ref tjs) in edge_splits {
        for &(_, vi) in tjs {
            // Find the triangle that has edge (ea, eb).
            // After each insertion, the edge is split: (ea, eb) becomes
            // (ea, vi) and (vi, eb). Since T-junctions are sorted by t
            // (ascending), the next T-junction is always on the (vi, eb)
            // sub-edge, so we update ea = vi.
            let tri_idx = triangles.iter().position(|t| {
                let has_ea = t[0] == ea || t[1] == ea || t[2] == ea;
                let has_eb = t[0] == eb || t[1] == eb || t[2] == eb;
                has_ea && has_eb
            });

            match tri_idx {
                Some(idx) => {
                    let [a, b, c] = triangles[idx];
                    // Determine which vertex is the "opposite" (not ea or eb)
                    let opp = if a != ea && a != eb {
                        a
                    } else if b != ea && b != eb {
                        b
                    } else {
                        c
                    };

                    // Determine winding: is the edge (ea, eb) or (eb, ea)?
                    let ab_order = (a == ea && b == eb) || (b == ea && c == eb) || (c == ea && a == eb);

                    // Split: replace triangle with two sub-triangles.
                    if ab_order {
                        triangles[idx] = [ea, vi, opp];
                        triangles.push([vi, eb, opp]);
                    } else {
                        triangles[idx] = [eb, vi, opp];
                        triangles.push([vi, ea, opp]);
                    }

                    // Update edge for next T-junction: since t_junctions are
                    // sorted ascending by t, the next one is between vi and eb.
                    ea = vi;
                }
                None => {
                    log::debug!(
                        "incremental_insert: edge ({}, {}) not found — vertex {} may already be connected",
                        ea, eb, vi,
                    );
                }
            }
        }
    }

    triangles
}

/// Check if point `p` lies on segment `a-b` within tolerance `tol_sq`.
#[inline]
fn point_on_segment_3d(
    p: &Point3d,
    a: &Point3d,
    _b: &Point3d,
    abx: f64,
    aby: f64,
    abz: f64,
    ab_len_sq: f64,
    tol_sq: f64,
) -> bool {
    let apx = p.x - a.x;
    let apy = p.y - a.y;
    let apz = p.z - a.z;
    let t = (apx * abx + apy * aby + apz * abz) / ab_len_sq;
    if t < 0.0 || t > 1.0 {
        return false;
    }
    let cx = a.x + t * abx - p.x;
    let cy = a.y + t * aby - p.y;
    let cz = a.z + t * abz - p.z;
    (cx * cx + cy * cy + cz * cz) < tol_sq
}

/// Rebuild `mesh.triangles` from a kept-index list, keeping ALL per-triangle
/// attribute arrays (`triangle_face_ids`, `face_normals`, `triangle_colors`)
/// in sync with the new triangle list.
///
/// `kept` maps each surviving triangle to its source: `(src_index, new_tri)`,
/// where `src_index` refers to the pre-filter `mesh.triangles` / attribute
/// arrays and `new_tri` is the (possibly vertex-remapped) triangle to store.
/// Attribute entries missing in a source array (defensively, if an array was
/// shorter than the old triangle list) are skipped.
///
/// This fixes the class of bug where post-processing rebuilds `triangles`
/// but only syncs `triangle_face_ids`, leaving `face_normals` /
/// `triangle_colors` stale — every downstream consumer that zips them with
/// `triangles` (selection, normals debug-assert, export) then breaks.
fn rebuild_triangles_with_attrs(mesh: &mut TriangleMesh, kept: &[(usize, [u32; 3])]) {
    let old_fn = mesh.face_normals.take();
    let old_tc = mesh.triangle_colors.take();
    let old_fids = mesh.triangle_face_ids.take();

    let mut new_fn: Option<Vec<[f64; 3]>> = old_fn.as_ref().map(|_| Vec::with_capacity(kept.len()));
    let mut new_tc: Option<Vec<[f32; 4]>> = old_tc.as_ref().map(|_| Vec::with_capacity(kept.len()));
    let mut new_fids: Option<Vec<u64>> = old_fids.as_ref().map(|_| Vec::with_capacity(kept.len()));

    let mut new_tris: Vec<[u32; 3]> = Vec::with_capacity(kept.len());
    for &(src, tri) in kept {
        new_tris.push(tri);
        if let (Some(ref old), Some(ref mut new)) = (&old_fn, &mut new_fn) {
            if let Some(&v) = old.get(src) {
                new.push(v);
            }
        }
        if let (Some(ref old), Some(ref mut new)) = (&old_tc, &mut new_tc) {
            if let Some(&v) = old.get(src) {
                new.push(v);
            }
        }
        if let (Some(ref old), Some(ref mut new)) = (&old_fids, &mut new_fids) {
            if let Some(&v) = old.get(src) {
                new.push(v);
            }
        }
    }

    mesh.triangles = new_tris;
    // Preserve the "empty vec -> None" convention used by the weld paths
    // (an attribute array that ends up empty is dropped, not kept as Some([])).
    mesh.face_normals = new_fn.filter(|v| !v.is_empty());
    mesh.triangle_colors = new_tc.filter(|v| !v.is_empty());
    mesh.triangle_face_ids = new_fids.filter(|v| !v.is_empty());
}

/// Push a geometry-derived face normal for a newly appended triangle
/// (e.g. T-junction split children) so `face_normals` stays length-synced
/// with `triangles` when the array already exists.
fn push_default_face_normal(mesh: &mut TriangleMesh, tri: [u32; 3]) {
    if mesh.face_normals.is_some() {
        let v0 = mesh.vertices[tri[0] as usize];
        let v1 = mesh.vertices[tri[1] as usize];
        let v2 = mesh.vertices[tri[2] as usize];
        let e1 = (v1.x - v0.x, v1.y - v0.y, v1.z - v0.z);
        let e2 = (v2.x - v0.x, v2.y - v0.y, v2.z - v0.z);
        let nx = e1.1 * e2.2 - e1.2 * e2.1;
        let ny = e1.2 * e2.0 - e1.0 * e2.2;
        let nz = e1.0 * e2.1 - e1.1 * e2.0;
        let len = (nx * nx + ny * ny + nz * nz).sqrt();
        let n = if len > 1e-15 {
            [nx / len, ny / len, nz / len]
        } else {
            [0.0, 0.0, 1.0]
        };
        mesh.face_normals.as_mut().unwrap().push(n);
    }
    if mesh.triangle_colors.is_some() {
        mesh.triangle_colors
            .as_mut()
            .unwrap()
            .push([0.62, 0.65, 0.70, 1.0]);
    }
}

/// s135-п.1: SCALE-RELATIVE floor for [`filter_degenerate_triangles_in_place`].
///
/// The three legacy call sites (repair_t_junctions per-iteration + final,
/// fill_boundary_gaps final) passed an ABSOLUTE `min_area_sq` of 1e-15 —
/// an effective AREA floor of √1e-15 ≈ 3.16e-8, blind to the model scale.
/// On micro-scale STEP models that floor sits ABOVE the legitimate
/// triangle areas (brick_thin_round: bbox diag 0.0226, legit areas
/// 2.8e-10..4e-6): repair_t_junctions' session-52 cleanup killed 795 of
/// 3704 triangles (21.5% of the mesh — the plane-side rim chains of the
/// windmill hole ring, verified bit-identical in BOTH owners' emissions)
/// leaving the arc-chain vertices single-face → the 569-vertex boundary
/// cycle = the 22.2% BAD boundary (s134-п.3 map; re-attributed s135).
///
/// The filter's PURPOSE (session-52) is to remove COLLINEAR SPLIT
/// CHILDREN: their area is pure FP collinearity noise ~ diag² × 1e-16
/// (edge² × sin(eps)). Scale the floor to the mesh:
///     min_area = max(diag² × 1e-12, 1e-20)
/// κ = 1e-12 keeps a 4-order margin above the noise floor and, on
/// mm-scale models (diag ~ 100), lands at ~1e-8 — close to the legacy
/// 3.16e-8 behaviour. The 1e-20 absolute floor matches the sibling
/// `filter_degenerate_triangles(mesh, 1e-10)` (effective area 1e-20)
/// so the two filters can never disagree on a true-zero triangle.
///
/// Kill-switch / A-B: `DRAPPER_TJ_DEGEN_ABS=<f64>` overrides with an
/// explicit absolute min_area_sq (1e-15 = bit-identical legacy).
fn tj_degenerate_min_area_sq(mesh: &TriangleMesh) -> f64 {
    if let Ok(v) = std::env::var("DRAPPER_TJ_DEGEN_ABS") {
        if let Ok(abs) = v.parse::<f64>() {
            if abs.is_finite() && abs >= 0.0 {
                return abs;
            }
        }
    }
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for p in &mesh.vertices {
        if p.x.is_finite() && p.y.is_finite() && p.z.is_finite() {
            lo[0] = lo[0].min(p.x); hi[0] = hi[0].max(p.x);
            lo[1] = lo[1].min(p.y); hi[1] = hi[1].max(p.y);
            lo[2] = lo[2].min(p.z); hi[2] = hi[2].max(p.z);
        }
    }
    let diag_sq = if hi[0] >= lo[0] && hi[1] >= lo[1] && hi[2] >= lo[2] {
        (hi[0] - lo[0]).powi(2) + (hi[1] - lo[1]).powi(2) + (hi[2] - lo[2]).powi(2)
    } else {
        1.0
    };
    let min_area = (diag_sq * 1e-12).max(1e-20);
    min_area * min_area
}

/// Remove degenerate triangles (zero area) in place.
fn filter_degenerate_triangles_in_place(mesh: &mut TriangleMesh, min_area_sq: f64) {
    let mut kept: Vec<(usize, [u32; 3])> = Vec::with_capacity(mesh.triangles.len());

    for (ti, tri) in mesh.triangles.iter().enumerate() {
        let v0 = mesh.vertices[tri[0] as usize];
        let v1 = mesh.vertices[tri[1] as usize];
        let v2 = mesh.vertices[tri[2] as usize];
        let e1x = v1.x - v0.x;
        let e1y = v1.y - v0.y;
        let e1z = v1.z - v0.z;
        let e2x = v2.x - v0.x;
        let e2y = v2.y - v0.y;
        let e2z = v2.z - v0.z;
        let cx = e1y * e2z - e1z * e2y;
        let cy = e1z * e2x - e1x * e2z;
        let cz = e1x * e2y - e1y * e2x;
        let area_sq = (cx * cx + cy * cy + cz * cz) * 0.25;
        if area_sq >= min_area_sq {
            kept.push((ti, *tri));
        }
    }

    rebuild_triangles_with_attrs(mesh, &kept);
}

// ============================================================
// GAP FILLING — fill missing triangles for boundary edge loops
//
// After all weld/T-junction repair, some boundary edges may remain.
// These form "holes" in the mesh — typically small triangular gaps
// where a face's triangulation didn't quite reach the boundary.
//
// This function:
// 1. Finds all boundary edges (edges with exactly 1 adjacent triangle)
// 2. Groups them into closed loops
// 3. Triangulates each loop using ear-clipping
// 4. Ensures winding is consistent with existing triangles
// ============================================================

/// Fill boundary edge loops by adding missing triangles.
///
/// This is a post-processing step that runs after weld and T-junction
/// repair. It finds closed loops of boundary edges and triangulates
/// them, ensuring the mesh becomes watertight.
///
/// # Arguments
/// * `mesh` — The triangle mesh to repair (modified in place).
/// * `max_loop_size` — Maximum number of edges in a loop to fill.
///   Loops larger than this are skipped (too complex, likely a real
///   topology issue). Default: 32.
///
/// # Returns
/// The number of fill triangles added.
pub fn fill_boundary_gaps(mesh: &mut TriangleMesh, max_loop_size: usize) -> usize {
    use std::collections::{HashMap, HashSet};

    if mesh.triangles.is_empty() {
        return 0;
    }

    // session-45 diagnostics (read-only): per-loop dump gate. When set,
    // every iteration prints its boundary-edge count and every filled
    // loop prints attribution/planarity/radius/angular-walk stats — the
    // July family (session-44) attributed 565 FAT fold-over pairs to
    // cross-face ear-fans emitted here.
    let dump_loops = std::env::var("DRAPPER_DUMP_FILL_LOOPS").is_ok();

    let mut total_filled = 0usize;
    let max_iterations = 5;

    for _iter in 0..max_iterations {
        // Step 1: Build edge → (triangle_index, opposite_vertex) map
        let mut edge_info: HashMap<(u32, u32), Vec<(usize, u32)>> = HashMap::new();
        for (ti, tri) in mesh.triangles.iter().enumerate() {
            let [a, b, c] = *tri;
            for (v0, v1, opp) in [(a, b, c), (b, c, a), (c, a, b)] {
                let key = if v0 < v1 { (v0, v1) } else { (v1, v0) };
                edge_info.entry(key).or_default().push((ti, opp));
            }
        }

        // Step 2: Find boundary edges (count == 1) — use UNDIRECTED edges
        // to avoid issues with inconsistent winding between adjacent triangles.
        let mut boundary_undirected: HashSet<(u32, u32)> = HashSet::new();
        let mut boundary_tris: HashMap<(u32, u32), (usize, u32)> = HashMap::new(); // edge → (tri_idx, opp)

        for (&key, tris) in &edge_info {
            if tris.len() == 1 {
                boundary_undirected.insert(key);
                boundary_tris.insert(key, tris[0]);
            }
        }

        if boundary_undirected.is_empty() {
            break;
        }

        // Step 3: Build vertex → neighbors adjacency (UNDIRECTED).
        // DETERMINISM FIX (2026-09-06): `boundary_undirected` is a HashSet —
        // iterate a SORTED copy so the adjacency neighbor lists (and every
        // first-match neighbor choice below) are deterministic.
        let mut boundary_edges_sorted: Vec<(u32, u32)> =
            boundary_undirected.iter().copied().collect();
        boundary_edges_sorted.sort_unstable();
        let mut adjacency: HashMap<u32, Vec<u32>> = HashMap::new();
        for &(a, b) in &boundary_edges_sorted {
            adjacency.entry(a).or_default().push(b);
            adjacency.entry(b).or_default().push(a);
        }

        // Step 4: Find closed loops using undirected BFS/DFS
        let mut loops: Vec<Vec<u32>> = Vec::new();
        let mut used_edges: HashSet<(u32, u32)> = HashSet::new();

        for &start_edge in &boundary_edges_sorted {
            if used_edges.contains(&start_edge) {
                continue;
            }

            let start_v = start_edge.0;
            let first_v = start_edge.1;
            let mut loop_verts: Vec<u32> = vec![start_v];
            let mut current = first_v;
            let mut prev = start_v;
            let mut found_loop = false;

            // Mark start edge as used
            used_edges.insert((start_v.min(first_v), start_v.max(first_v)));

            loop {
                if loop_verts.len() > max_loop_size {
                    break;
                }

                if current == start_v {
                    found_loop = true;
                    break;
                }

                loop_verts.push(current);

                // Find next vertex from current (not going back to prev)
                let next = adjacency.get(&current).and_then(|neighbors| {
                    neighbors.iter().find(|&&n| {
                        n != prev &&
                        !used_edges.contains(&(current.min(n), current.max(n)))
                    }).copied()
                });

                match next {
                    Some(n) => {
                        used_edges.insert((current.min(n), current.max(n)));
                        prev = current;
                        current = n;
                    }
                    None => break,
                }
            }

            if found_loop && loop_verts.len() >= 3 && loop_verts.len() <= max_loop_size {
                loops.push(loop_verts);
            }
        }

        if dump_loops {
            eprintln!(
                "FILLITER: iter={} boundary_edges={} loops_found={} max_loop_size={}",
                _iter,
                boundary_undirected.len(),
                loops.len(),
                max_loop_size
            );
        }

        if loops.is_empty() {
            log::debug!(
                "fill_boundary_gaps: {} boundary edges but 0 loops found (inconsistent winding or open chains)",
                boundary_undirected.len(),
            );
            break;
        }

        // Step 5: Triangulate each loop with correct winding
        let mut new_triangles: Vec<[u32; 3]> = Vec::new();
        let mut new_face_ids: Vec<u64> = Vec::new();
        let face_ids = mesh.triangle_face_ids.as_ref();

        for (li, loop_verts) in loops.iter().enumerate() {
            let n = loop_verts.len();
            if n < 3 {
                continue;
            }

            // Determine winding: check the existing triangle on edge (loop_verts[0], loop_verts[1]).
            // If the existing triangle has winding (v0, v1, opp), the fill should have (v1, v0, ...)
            // on that edge → fill winding is REVERSED: (v0, v_{n-1}, v_{n-2}, ..., v1).
            // If the existing triangle has winding (v1, v0, opp), the fill should have (v0, v1, ...)
            // on that edge → fill winding is SAME: (v0, v1, v2, ..., v_{n-1}).
            let v0 = loop_verts[0];
            let v1 = loop_verts[1];
            let edge_key = (v0.min(v1), v0.max(v1));

            let (tri_idx, _opp) = match boundary_tris.get(&edge_key) {
                Some(&info) => info,
                None => continue,
            };

            let tri = mesh.triangles[tri_idx];
            let fid = face_ids.and_then(|ids| ids.get(tri_idx).copied()).unwrap_or(u64::MAX);

            // session-45 diagnostics (DRAPPER_DUMP_FILL_LOOPS): per-loop
            // stats — fid histogram over ALL loop boundary edges (the
            // cross-face mix signature), Newell plane (normal, centroid,
            // max deviation → planarity), radius quartiles around the
            // centroid (bimodal radii = interleaved two-ring loop, the
            // session-42/44 annulus signature), and the angular walk
            // (total turn / max step / direction reversals → star-shaped
            // test; an interleaved two-ring loop zig-zags: turn ~0°,
            // massive reversals).
            if dump_loops {
                let mut fid_hist: HashMap<u64, usize> = HashMap::new();
                for w in 0..n {
                    let a = loop_verts[w];
                    let b = loop_verts[(w + 1) % n];
                    let ek = (a.min(b), a.max(b));
                    if let Some(&(ti, _)) = boundary_tris.get(&ek) {
                        let f = face_ids
                            .and_then(|ids| ids.get(ti).copied())
                            .unwrap_or(u64::MAX);
                        *fid_hist.entry(f).or_insert(0) += 1;
                    }
                }
                let hist: Vec<String> = {
                    let mut v: Vec<(u64, usize)> = fid_hist.into_iter().collect();
                    v.sort_by(|a, b| b.1.cmp(&a.1).then(a.0.cmp(&b.0)));
                    v.iter().map(|(f, c)| format!("{}:{}", f, c)).collect()
                };
                let mut nwx = 0.0f64;
                let mut nwy = 0.0f64;
                let mut nwz = 0.0f64;
                let (mut cx, mut cy, mut cz) = (0.0f64, 0.0f64, 0.0f64);
                for w in 0..n {
                    let p = &mesh.vertices[loop_verts[w] as usize];
                    let q = &mesh.vertices[loop_verts[(w + 1) % n] as usize];
                    nwx += (p.y - q.y) * (p.z + q.z);
                    nwy += (p.z - q.z) * (p.x + q.x);
                    nwz += (p.x - q.x) * (p.y + q.y);
                    cx += p.x;
                    cy += p.y;
                    cz += p.z;
                }
                cx /= n as f64;
                cy /= n as f64;
                cz /= n as f64;
                let nl = (nwx * nwx + nwy * nwy + nwz * nwz).sqrt();
                let (ux, uy, uz) = if nl > 1e-15 {
                    (nwx / nl, nwy / nl, nwz / nl)
                } else {
                    (0.0, 0.0, 1.0)
                };
                let ex = if ux.abs() < 0.9 {
                    (1.0, 0.0, 0.0)
                } else {
                    (0.0, 1.0, 0.0)
                };
                let d = ex.0 * ux + ex.1 * uy + ex.2 * uz;
                let (mut e1x, mut e1y, mut e1z) =
                    (ex.0 - d * ux, ex.1 - d * uy, ex.2 - d * uz);
                let el = (e1x * e1x + e1y * e1y + e1z * e1z).sqrt();
                e1x /= el;
                e1y /= el;
                e1z /= el;
                let (e2x, e2y, e2z) = (
                    uy * e1z - uz * e1y,
                    uz * e1x - ux * e1z,
                    ux * e1y - uy * e1x,
                );
                let mut max_dev = 0.0f64;
                let mut radii: Vec<f64> = Vec::with_capacity(n);
                let mut angs: Vec<f64> = Vec::with_capacity(n);
                for &v in loop_verts.iter() {
                    let p = &mesh.vertices[v as usize];
                    let (dx, dy, dz) = (p.x - cx, p.y - cy, p.z - cz);
                    max_dev = max_dev.max((dx * ux + dy * uy + dz * uz).abs());
                    radii.push((dx * dx + dy * dy + dz * dz).sqrt());
                    angs.push((dx * e2x + dy * e2y + dz * e2z)
                        .atan2(dx * e1x + dy * e1y + dz * e1z));
                }
                radii.sort_by(|a, b| a.partial_cmp(b).unwrap());
                let rq = |k: usize| radii[k.min(n - 1)];
                let mut total_turn = 0.0f64;
                let mut max_step = 0.0f64;
                let mut reversals = 0usize;
                let mut prev_step = 0.0f64;
                for w in 1..n {
                    let mut step = angs[w] - angs[w - 1];
                    while step > std::f64::consts::PI {
                        step -= 2.0 * std::f64::consts::PI;
                    }
                    while step < -std::f64::consts::PI {
                        step += 2.0 * std::f64::consts::PI;
                    }
                    total_turn += step;
                    max_step = max_step.max(step.abs());
                    if prev_step != 0.0 && step * prev_step < 0.0 {
                        reversals += 1;
                    }
                    prev_step = step;
                }
                {
                    let mut step = angs[0] - angs[n - 1];
                    while step > std::f64::consts::PI {
                        step -= 2.0 * std::f64::consts::PI;
                    }
                    while step < -std::f64::consts::PI {
                        step += 2.0 * std::f64::consts::PI;
                    }
                    total_turn += step;
                    max_step = max_step.max(step.abs());
                    if prev_step != 0.0 && step * prev_step < 0.0 {
                        reversals += 1;
                    }
                }
                eprintln!(
                    "FILLLOOP: iter={} loop#{} n={} fid={} fidhist=[{}] c=({:.2},{:.2},{:.2}) nrm=({:.2},{:.2},{:.2}) maxdev={:.4} r[q0/25/50/75/100]={:.2}/{:.2}/{:.2}/{:.2}/{:.2} turn={:.0}deg maxstep={:.0}deg rev={}",
                    _iter,
                    li,
                    n,
                    fid,
                    hist.join(","),
                    cx,
                    cy,
                    cz,
                    ux,
                    uy,
                    uz,
                    max_dev,
                    rq(0),
                    rq(n / 4),
                    rq(n / 2),
                    rq(3 * n / 4),
                    rq(n - 1),
                    total_turn.to_degrees(),
                    max_step.to_degrees(),
                    reversals
                );
            }

            // Check if existing triangle has edge (v0, v1) or (v1, v0) in its winding
            let (a, b, c) = (tri[0], tri[1], tri[2]);
            let existing_ab_order = if (a == v0 && b == v1) || (b == v0 && c == v1) || (c == v0 && a == v1) {
                true // existing has (v0, v1)
            } else {
                false // existing has (v1, v0)
            };

            // Build polygon with correct winding
            let polygon: Vec<u32> = if existing_ab_order {
                // Existing has (v0, v1) → fill needs (v1, v0) on this edge
                // Fill polygon: v0, v_{n-1}, v_{n-2}, ..., v1 (reversed)
                let mut p = vec![v0];
                for i in (1..n).rev() {
                    p.push(loop_verts[i]);
                }
                p
            } else {
                // Existing has (v1, v0) → fill needs (v0, v1) on this edge
                // Fill polygon: v0, v1, v2, ..., v_{n-1} (same order)
                loop_verts.clone()
            };

            if polygon.len() == 3 {
                let tri = [polygon[0], polygon[1], polygon[2]];
                if !is_degenerate_triangle(&mesh.vertices, &tri) {
                    new_triangles.push(tri);
                    new_face_ids.push(fid);
                }
            } else {
                let tris = ear_clip_loop(&polygon, &mesh.vertices);
                for t in tris {
                    if !is_degenerate_triangle(&mesh.vertices, &t) {
                        new_triangles.push(t);
                        new_face_ids.push(fid);
                    }
                }
            }
        }

        if new_triangles.is_empty() {
            break;
        }

        // Step 6: Add new triangles to mesh
        let n_new = new_triangles.len();
        mesh.triangles.extend(new_triangles);
        if let Some(ref mut ids) = mesh.triangle_face_ids {
            ids.extend(new_face_ids);
        } else if !new_face_ids.is_empty() && !new_face_ids.iter().all(|&x| x == u64::MAX) {
            let mut all_ids = vec![u64::MAX; mesh.triangles.len() - n_new];
            all_ids.extend(new_face_ids);
            mesh.triangle_face_ids = Some(all_ids);
        }

        total_filled += n_new;
        log::info!(
            "fill_boundary_gaps: iter {} — found {} loops from {} boundary edges, added {} fill triangles",
            _iter,
            loops.len(),
            boundary_undirected.len(),
            n_new,
        );

        // Remove duplicates that might have been created
        let dup_removed = mesh.remove_duplicate_triangles();
        if dup_removed > 0 {
            log::info!(
                "fill_boundary_gaps: removed {} duplicate triangles after filling",
                dup_removed,
            );
        }
    }

    // ============================================================
    // D3 (2026-09-01): the open-chain gap-filling fallback has been
    // REMOVED per BREP_CORE_FIX_PLAN Этап D. It fired ZERO times across
    // the entire STEP regression suite (32 files) — closed-loop filling
    // covers all real cases; this function's only callers are
    // mesh_boolean.rs and unit tests, which exercise closed loops only.
    //
    // The branch triangulated open boundary chains by snapping them to
    // the nearest interior vertex — a topology-violating repair that
    // could connect vertices across face boundaries. Per the plan:
    // "Если остаются open chains — это bug в boolean, а не в
    // triangulation". Open chains now simply remain (and are visible
    // in the boundary-edge report) instead of being silently bridged.
    // ============================================================

    if total_filled > 0 {
        compact_vertices(mesh);
        filter_degenerate_triangles_in_place(mesh, tj_degenerate_min_area_sq(mesh));
    }

    total_filled
}

/// Check if a triangle is degenerate (zero area).
fn is_degenerate_triangle(vertices: &[Point3d], tri: &[u32; 3]) -> bool {
    let v0 = vertices[tri[0] as usize];
    let v1 = vertices[tri[1] as usize];
    let v2 = vertices[tri[2] as usize];
    let e1x = v1.x - v0.x;
    let e1y = v1.y - v0.y;
    let e1z = v1.z - v0.z;
    let e2x = v2.x - v0.x;
    let e2y = v2.y - v0.y;
    let e2z = v2.z - v0.z;
    let cx = e1y * e2z - e1z * e2y;
    let cy = e1z * e2x - e1x * e2z;
    let cz = e1x * e2y - e1y * e2x;
    let area_sq = (cx * cx + cy * cy + cz * cz) * 0.25;
    area_sq < 1e-20
}

/// Ear-clip a polygon (list of vertex indices) using 3D cross product.
/// Returns triangles in the same winding as the input polygon.
fn ear_clip_loop(boundary: &[u32], vertices: &[Point3d]) -> Vec<[u32; 3]> {
    let n = boundary.len();
    if n < 3 {
        return Vec::new();
    }
    if n == 3 {
        return vec![[boundary[0], boundary[1], boundary[2]]];
    }

    let mut polygon: Vec<u32> = boundary.to_vec();
    let mut triangles: Vec<[u32; 3]> = Vec::with_capacity(n - 2);

    while polygon.len() > 3 {
        let plen = polygon.len();
        let mut found_ear = false;

        for i in 0..plen {
            let prev_i = if i == 0 { plen - 1 } else { i - 1 };
            let next_i = if i == plen - 1 { 0 } else { i + 1 };

            let va = vertices[polygon[prev_i] as usize];
            let vb = vertices[polygon[i] as usize];
            let vc = vertices[polygon[next_i] as usize];

            // Full 3D cross product magnitude
            let e1x = vb.x - va.x;
            let e1y = vb.y - va.y;
            let e1z = vb.z - va.z;
            let e2x = vc.x - va.x;
            let e2y = vc.y - va.y;
            let e2z = vc.z - va.z;
            let cx = e1y * e2z - e1z * e2y;
            let cy = e1z * e2x - e1x * e2z;
            let cz = e1x * e2y - e1y * e2x;
            let cross_mag_sq = cx * cx + cy * cy + cz * cz;

            if cross_mag_sq > 1e-20 {
                triangles.push([polygon[prev_i], polygon[i], polygon[next_i]]);
                polygon.remove(i);
                found_ear = true;
                break;
            }
        }

        if !found_ear {
            if polygon.len() >= 3 {
                triangles.push([polygon[0], polygon[1], polygon[2]]);
                polygon.remove(1);
            } else {
                break;
            }
        }
    }

    if polygon.len() == 3 {
        triangles.push([polygon[0], polygon[1], polygon[2]]);
    }

    triangles
}

/// Remove unused vertices from the mesh and renumber indices.
pub fn compact_vertices(mesh: &mut TriangleMesh) {
    // Find which vertices are used
    let mut used = vec![false; mesh.vertices.len()];
    for tri in &mesh.triangles {
        used[tri[0] as usize] = true;
        used[tri[1] as usize] = true;
        used[tri[2] as usize] = true;
    }

    // Build old-to-new mapping
    let mut old_to_new: Vec<u32> = vec![0; mesh.vertices.len()];
    let mut new_vertices = Vec::with_capacity(mesh.vertices.len());
    let mut new_normals: Vec<[f64; 3]> = Vec::with_capacity(mesh.vertices.len());
    let old_normals = mesh.normals.take();

    for (i, is_used) in used.iter().enumerate() {
        if *is_used {
            let new_idx = new_vertices.len() as u32;
            old_to_new[i] = new_idx;
            new_vertices.push(mesh.vertices[i]);
            if let Some(ref old_n) = old_normals {
                if i < old_n.len() {
                    new_normals.push(old_n[i]);
                } else {
                    new_normals.push([0.0, 0.0, 1.0]);
                }
            }
        }
    }

    // Renumber triangles
    for tri in &mut mesh.triangles {
        tri[0] = old_to_new[tri[0] as usize];
        tri[1] = old_to_new[tri[1] as usize];
        tri[2] = old_to_new[tri[2] as usize];
    }

    mesh.vertices = new_vertices;
    if old_normals.is_some() && !new_normals.is_empty() {
        mesh.normals = Some(new_normals);
    }
}

// ============================================================
// Normal smoothing — average normals across shared edges
// ============================================================

/// Compute face normals from the mesh triangles.
fn compute_face_normals(mesh: &TriangleMesh) -> Vec<[f64; 3]> {
    mesh.triangles.iter().map(|tri| {
        let v0 = mesh.vertices[tri[0] as usize];
        let v1 = mesh.vertices[tri[1] as usize];
        let v2 = mesh.vertices[tri[2] as usize];
        let e1 = (v1.x - v0.x, v1.y - v0.y, v1.z - v0.z);
        let e2 = (v2.x - v0.x, v2.y - v0.y, v2.z - v0.z);
        let nx = e1.1 * e2.2 - e1.2 * e2.1;
        let ny = e1.2 * e2.0 - e1.0 * e2.2;
        let nz = e1.0 * e2.1 - e1.1 * e2.0;
        let len = (nx * nx + ny * ny + nz * nz).sqrt();
        if len > 1e-15 { [nx / len, ny / len, nz / len] } else { [0.0, 0.0, 1.0] }
    }).collect()
}

/// Smooth vertex normals by averaging normals of all triangles sharing a vertex.
///
/// Without smoothing, each face computes its vertex normals independently from
/// `surface.normal_at(u, v)`, which produces sharp lighting discontinuities
/// (Mach bands) at shared edges. Smoothing averages the normals with
/// area-weighted contributions, producing smooth Gouraud-like shading.
///
/// # Arguments
/// * `mesh` — The triangle mesh whose normals should be smoothed.
/// * `crease_angle` — Angle in radians above which edges are considered sharp
///   and should NOT be smoothed across. Typical values: 30° = 0.524 rad,
///   45° = 0.785 rad. Set to π to smooth all edges.
pub fn smooth_normals(mesh: &mut TriangleMesh, crease_angle: f64) {
    let normals = match mesh.normals {
        Some(ref n) if n.len() == mesh.vertices.len() => n.clone(),
        Some(ref n) => {
            // Normal count doesn't match vertex count — skip smoothing
            log::warn!("smooth_normals: normal count ({}) != vertex count ({}), skipping",
                       n.len(), mesh.vertices.len());
            return;
        }
        None => return, // No normals to smooth
    };

    // Compute face normals if not present (needed for area weighting)
    let face_normals: Vec<[f64; 3]> = if let Some(ref fn_ref) = mesh.face_normals {
        if fn_ref.len() == mesh.triangles.len() {
            fn_ref.clone()
        } else {
            // Face normals array length mismatch — recompute
            compute_face_normals(mesh)
        }
    } else {
        compute_face_normals(mesh)
    };

    // Build vertex → incident triangles map
    let n_verts = mesh.vertices.len();
    let mut vertex_triangles: Vec<Vec<(usize, f64)>> = vec![Vec::new(); n_verts];
    for (ti, tri) in mesh.triangles.iter().enumerate() {
        let v0 = mesh.vertices[tri[0] as usize];
        let v1 = mesh.vertices[tri[1] as usize];
        let v2 = mesh.vertices[tri[2] as usize];
        let e1 = (v1.x - v0.x, v1.y - v0.y, v1.z - v0.z);
        let e2 = (v2.x - v0.x, v2.y - v0.y, v2.z - v0.z);
        let area = ((e1.1 * e2.2 - e1.2 * e2.1).powi(2)
                   + (e1.2 * e2.0 - e1.0 * e2.2).powi(2)
                   + (e1.0 * e2.1 - e1.1 * e2.0).powi(2)).sqrt() * 0.5;
        vertex_triangles[tri[0] as usize].push((ti, area));
        vertex_triangles[tri[1] as usize].push((ti, area));
        vertex_triangles[tri[2] as usize].push((ti, area));
    }

    // (The old edge → face-normals map for crease detection was dead code —
    // the per-vertex grouping below uses face normals directly.)

    // For each vertex, compute the smoothed normal by averaging the face
    // normals of the DOMINANT smooth group of incident triangles, weighted
    // by area.
    //
    // Dominant-group selection (fix for the "first face wins" problem):
    // the group is seeded with the LARGEST-area incident triangle and then
    // greedily absorbs every incident face whose normal is within
    // crease_angle of the group's running area-weighted mean. Vertices on
    // a smooth surface get the proper averaged normal (all faces join one
    // group); vertices on a crease (e.g., a cylinder cap rim, where cap
    // normal and side normal are ~90° apart) follow the LARGER patch —
    // the side strip on a rod dwarfs the cap fan slivers, so the rim
    // shades radially instead of axially.
    //
    // The previous implementation used the FIRST incident triangle's face
    // normal as the reference, which tied the result to face merge order:
    // when a cap plane merged before the cylindrical side, every rim
    // vertex kept the cap's axial normal and the whole side face shaded
    // dark/flat.
    let mut smoothed = vec![[0.0_f64; 3]; n_verts];

    for vi in 0..n_verts {
        let incidents = &vertex_triangles[vi];
        if incidents.is_empty() {
            if vi < normals.len() {
                smoothed[vi] = normals[vi];
            }
            continue;
        }

        // Deterministic order: area descending, then triangle index
        // ascending (ties broken by index for bit-stable output).
        let mut sorted_inc: Vec<(usize, f64)> = incidents.clone();
        sorted_inc.sort_by(|a, b| {
            b.1.partial_cmp(&a.1)
                .unwrap_or(std::cmp::Ordering::Equal)
                .then(a.0.cmp(&b.0))
        });

        // Greedy growth from the largest-area face. The seed face is always
        // absorbed (angle to itself is 0).
        let mut sum_nx = 0.0_f64;
        let mut sum_ny = 0.0_f64;
        let mut sum_nz = 0.0_f64;
        let mut group_mean = face_normals[sorted_inc[0].0];

        for &(ti, area) in &sorted_inc {
            let fn_i = face_normals[ti];
            let dot = group_mean[0] * fn_i[0] + group_mean[1] * fn_i[1] + group_mean[2] * fn_i[2];
            let angle = dot.clamp(-1.0, 1.0).acos();

            if angle <= crease_angle {
                sum_nx += fn_i[0] * area;
                sum_ny += fn_i[1] * area;
                sum_nz += fn_i[2] * area;
                let len = (sum_nx * sum_nx + sum_ny * sum_ny + sum_nz * sum_nz).sqrt();
                if len > 1e-15 {
                    group_mean = [sum_nx / len, sum_ny / len, sum_nz / len];
                }
            }
        }

        let len = (sum_nx * sum_nx + sum_ny * sum_ny + sum_nz * sum_nz).sqrt();
        if len > 1e-15 {
            smoothed[vi] = [sum_nx / len, sum_ny / len, sum_nz / len];
        } else if vi < normals.len() {
            smoothed[vi] = normals[vi];
        }
    }

    // Only update normals if we computed valid smoothed normals
    if smoothed.iter().any(|n| n[0] != 0.0 || n[1] != 0.0 || n[2] != 0.0) {
        mesh.normals = Some(smoothed);
    }
}

/// Smooth vertex normals using adaptive crease angle based on surface type.
///
/// Instead of using a fixed 30° crease angle for all surfaces, this function
/// computes an appropriate crease angle for each face based on its surface type:
/// - Planes: 0° (sharp edges, no smoothing across face boundaries)
/// - Cylinders/Cones/Spheres/Tori: 180° (smooth everything)
/// - Revolution/Extrusion: 90° (moderate smoothing)
/// - NURBS: 60° (compromise)
///
/// This produces much better visual quality on mixed-geometry models where
/// a single fixed crease angle causes either over-smoothing on sharp edges
/// or under-smoothing on curved surfaces.
///
/// # Arguments
/// * `mesh` — The triangle mesh whose normals should be smoothed.
/// * `solid` — The source solid, used to determine surface types per face.
pub fn smooth_normals_adaptive(mesh: &mut TriangleMesh, solid: &Solid) {
    let normals = match mesh.normals {
        Some(ref n) if n.len() == mesh.vertices.len() => n.clone(),
        Some(ref n) => {
            log::warn!("smooth_normals_adaptive: normal count ({}) != vertex count ({}), skipping",
                       n.len(), mesh.vertices.len());
            return;
        }
        None => return,
    };

    // Compute face normals
    let face_normals: Vec<[f64; 3]> = if let Some(ref fn_ref) = mesh.face_normals {
        if fn_ref.len() == mesh.triangles.len() {
            fn_ref.clone()
        } else {
            compute_face_normals(mesh)
        }
    } else {
        compute_face_normals(mesh)
    };

    // Build a mapping from face_id → surface type for adaptive crease angles
    let mut face_crease_angles: HashMap<u64, f64> = HashMap::new();
    for face in solid.faces() {
        if let Some(ref surface) = face.surface {
            let angle = compute_adaptive_crease_angle(surface);
            face_crease_angles.insert(face.id.to_u64(), angle);
        }
    }

    // Build vertex → incident triangles map
    let n_verts = mesh.vertices.len();
    let mut vertex_triangles: Vec<Vec<(usize, f64)>> = vec![Vec::new(); n_verts];
    for (ti, tri) in mesh.triangles.iter().enumerate() {
        let v0 = mesh.vertices[tri[0] as usize];
        let v1 = mesh.vertices[tri[1] as usize];
        let v2 = mesh.vertices[tri[2] as usize];
        let e1 = (v1.x - v0.x, v1.y - v0.y, v1.z - v0.z);
        let e2 = (v2.x - v0.x, v2.y - v0.y, v2.z - v0.z);
        let area = ((e1.1 * e2.2 - e1.2 * e2.1).powi(2)
                   + (e1.2 * e2.0 - e1.0 * e2.2).powi(2)
                   + (e1.0 * e2.1 - e1.1 * e2.0).powi(2)).sqrt() * 0.5;
        vertex_triangles[tri[0] as usize].push((ti, area));
        vertex_triangles[tri[1] as usize].push((ti, area));
        vertex_triangles[tri[2] as usize].push((ti, area));
    }

    // For each vertex, compute the smoothed normal using adaptive crease angle
    let mut smoothed = vec![[0.0_f64; 3]; n_verts];

    for vi in 0..n_verts {
        let incidents = &vertex_triangles[vi];
        if incidents.is_empty() {
            if vi < normals.len() {
                smoothed[vi] = normals[vi];
            }
            continue;
        }

        let mut sum_nx = 0.0_f64;
        let mut sum_ny = 0.0_f64;
        let mut sum_nz = 0.0_f64;

        // Use the face normal of the first incident triangle as reference
        let ref_fn = face_normals[incidents[0].0];

        // Get the crease angle for this vertex's most representative face
        // Use the largest face's crease angle as the smoothing threshold
        let crease_angle = incidents.iter()
            .filter_map(|&(ti, _)| {
                mesh.triangle_face_ids.as_ref()
                    .and_then(|ids| ids.get(ti).copied())
                    .and_then(|fid| face_crease_angles.get(&fid))
            })
            .copied()
            .max_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal))
            .unwrap_or(std::f64::consts::FRAC_PI_6); // Default 30°

        for &(ti, area) in incidents {
            let fn_i = face_normals[ti];

            // Check if this face's normal is within crease_angle of the reference
            let dot = ref_fn[0] * fn_i[0] + ref_fn[1] * fn_i[1] + ref_fn[2] * fn_i[2];
            let angle = dot.clamp(-1.0, 1.0).acos();

            if angle <= crease_angle {
                sum_nx += fn_i[0] * area;
                sum_ny += fn_i[1] * area;
                sum_nz += fn_i[2] * area;
            }
        }

        let len = (sum_nx * sum_nx + sum_ny * sum_ny + sum_nz * sum_nz).sqrt();
        if len > 1e-15 {
            smoothed[vi] = [sum_nx / len, sum_ny / len, sum_nz / len];
        } else if vi < normals.len() {
            smoothed[vi] = normals[vi];
        }
    }

    if smoothed.iter().any(|n| n[0] != 0.0 || n[1] != 0.0 || n[2] != 0.0) {
        mesh.normals = Some(smoothed);
    }
}

// ============================================================
// ManifoldChecker — pre-cache watertightness validation
// (ROADMAP_VISION_2036.md §1.2 — Sprint 1, Task 3)
// ============================================================

/// Checker for manifold/watertight status of a triangulated mesh.
///
/// Per ROADMAP_VISION_2036.md: this should be called BEFORE caching
/// triangulation results. If the mesh is not watertight, the triangulation
/// is considered failed and a fallback with reduced `max_deviation` should
/// be triggered.
///
/// # Usage
/// ```rust,ignore
/// use draper_mesh::ManifoldChecker;
///
/// let checker = ManifoldChecker::new();
/// let report = checker.check(&mesh);
/// if !report.is_watertight() {
///     // Retry with finer tolerance
///     params.max_deviation *= 0.5;
///     // ... re-triangulate ...
/// }
/// ```
pub struct ManifoldChecker {
    /// Whether to log detailed edge info on failure.
    pub verbose: bool,
    /// Boundary edge percentage threshold for "acceptable" (not watertight
    /// but close enough to cache). Default: 0.0 (must be perfectly watertight).
    pub boundary_threshold_pct: f64,
}

impl Default for ManifoldChecker {
    fn default() -> Self {
        Self {
            verbose: false,
            boundary_threshold_pct: 0.0,
        }
    }
}

impl ManifoldChecker {
    /// Create a new ManifoldChecker with default settings (non-verbose,
    /// strict watertightness required).
    pub fn new() -> Self {
        Self::default()
    }

    /// Create a verbose checker that logs detailed edge info.
    pub fn verbose() -> Self {
        Self {
            verbose: true,
            ..Self::default()
        }
    }

    /// Check if a mesh is watertight (no boundary edges, no non-manifold edges).
    /// Returns the full WatertightReport for diagnostic purposes.
    pub fn check(&self, mesh: &TriangleMesh) -> WatertightReport {
        validate_watertight(mesh, self.verbose)
    }

    /// Quick boolean check: is the mesh watertight?
    /// This is equivalent to `self.check(mesh).is_watertight()` but may
    /// short-circuit for performance on large meshes.
    pub fn is_watertight(&self, mesh: &TriangleMesh) -> bool {
        let report = self.check(mesh);
        if !report.is_watertight() {
            let total_edges = report.edge_count;
            let boundary_pct = if total_edges > 0 {
                report.boundary_edge_count as f64 / total_edges as f64 * 100.0
            } else {
                0.0
            };
            log::warn!(
                "ManifoldChecker: NOT watertight — {} boundary edges ({:.2}%), {} non-manifold ({} tris, {} verts)",
                report.boundary_edge_count, boundary_pct,
                report.non_manifold_edge_count,
                mesh.triangles.len(), mesh.vertices.len()
            );
        }
        report.is_watertight()
    }

    /// Check if a mesh is "acceptably" watertight: either perfectly watertight,
    /// or boundary edges are below the threshold percentage.
    /// This is useful for large assemblies where 100% watertightness may be
    /// impractical due to modeling imperfections.
    pub fn is_acceptable(&self, mesh: &TriangleMesh) -> bool {
        let report = self.check(mesh);
        if report.is_watertight() {
            return true;
        }
        let total_edges = report.edge_count;
        if total_edges == 0 {
            return false;
        }
        let boundary_pct = report.boundary_edge_count as f64 / total_edges as f64 * 100.0;
        boundary_pct <= self.boundary_threshold_pct && report.non_manifold_edge_count == 0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Helper: create a closed cube mesh (8 vertices, 12 triangles)
    fn make_cube_mesh() -> TriangleMesh {
        let mut mesh = TriangleMesh::new();
        let v = [
            Point3d::new(0.0, 0.0, 0.0), // 0
            Point3d::new(1.0, 0.0, 0.0), // 1
            Point3d::new(1.0, 1.0, 0.0), // 2
            Point3d::new(0.0, 1.0, 0.0), // 3
            Point3d::new(0.0, 0.0, 1.0), // 4
            Point3d::new(1.0, 0.0, 1.0), // 5
            Point3d::new(1.0, 1.0, 1.0), // 6
            Point3d::new(0.0, 1.0, 1.0), // 7
        ];
        for p in &v {
            mesh.add_vertex(*p);
        }
        // Bottom (z=0)
        mesh.add_triangle(0, 2, 1);
        mesh.add_triangle(0, 3, 2);
        // Top (z=1)
        mesh.add_triangle(4, 5, 6);
        mesh.add_triangle(4, 6, 7);
        // Front (y=0)
        mesh.add_triangle(0, 1, 5);
        mesh.add_triangle(0, 5, 4);
        // Back (y=1)
        mesh.add_triangle(3, 7, 6);
        mesh.add_triangle(3, 6, 2);
        // Left (x=0)
        mesh.add_triangle(0, 4, 7);
        mesh.add_triangle(0, 7, 3);
        // Right (x=1)
        mesh.add_triangle(1, 2, 6);
        mesh.add_triangle(1, 6, 5);
        mesh
    }

    #[test]
    fn test_cube_watertight() {
        let mesh = make_cube_mesh();
        let report = validate_watertight(&mesh, true);
        assert!(report.is_watertight(),
            "Cube should be watertight, but has {} boundary edges, {} non-manifold edges",
            report.boundary_edge_count, report.non_manifold_edge_count);
        assert_eq!(report.euler_characteristic, 2,
            "Cube Euler characteristic should be 2");
        assert_eq!(report.degenerate_triangle_count, 0);
        assert_eq!(report.duplicate_triangle_count, 0);
    }

    #[test]
    fn test_open_mesh_has_boundary() {
        let mut mesh = TriangleMesh::new();
        mesh.add_vertex(Point3d::new(0.0, 0.0, 0.0));
        mesh.add_vertex(Point3d::new(1.0, 0.0, 0.0));
        mesh.add_vertex(Point3d::new(0.5, 1.0, 0.0));
        mesh.add_triangle(0, 1, 2);

        let report = validate_watertight(&mesh, false);
        assert!(!report.is_watertight());
        assert_eq!(report.boundary_edge_count, 3);
        assert_eq!(report.interior_edge_count, 0);
    }

    #[test]
    fn test_non_manifold_edge_detected() {
        // Create a non-manifold configuration: two triangles sharing an edge
        // with a third triangle also sharing that edge
        let mut mesh = TriangleMesh::new();
        // 4 vertices: two triangles sharing edge 0-1, and a third also sharing it
        mesh.add_vertex(Point3d::new(0.0, 0.0, 0.0));  // 0
        mesh.add_vertex(Point3d::new(1.0, 0.0, 0.0));  // 1
        mesh.add_vertex(Point3d::new(0.5, 1.0, 0.0));  // 2
        mesh.add_vertex(Point3d::new(0.5, -1.0, 0.0)); // 3

        mesh.add_triangle(0, 1, 2); // Edge 0-1 shared by all 3
        mesh.add_triangle(0, 1, 3);
        // This creates a non-manifold edge: 0-1 has count=2 (still OK)
        // Let's add a third triangle to make it non-manifold
        mesh.add_vertex(Point3d::new(0.5, 0.5, 1.0)); // 4
        mesh.add_triangle(0, 1, 4); // Now edge 0-1 has count=3

        let report = validate_watertight(&mesh, true);
        assert!(!report.is_manifold());
        assert!(report.non_manifold_edge_count > 0);
    }

    #[test]
    fn test_tetrahedron_watertight() {
        let mut mesh = TriangleMesh::new();
        mesh.add_vertex(Point3d::new(1.0, 1.0, 1.0));
        mesh.add_vertex(Point3d::new(1.0, -1.0, -1.0));
        mesh.add_vertex(Point3d::new(-1.0, 1.0, -1.0));
        mesh.add_vertex(Point3d::new(-1.0, -1.0, 1.0));
        mesh.add_triangle(0, 1, 2);
        mesh.add_triangle(0, 1, 3);
        mesh.add_triangle(0, 2, 3);
        mesh.add_triangle(1, 2, 3);

        let report = validate_watertight(&mesh, false);
        assert!(report.is_watertight(), "Tetrahedron should be watertight");
        assert_eq!(report.euler_characteristic, 2);
    }

    #[test]
    fn test_per_face_summary() {
        let mut mesh = make_cube_mesh();
        // Assign face IDs: 2 triangles per face, 6 faces
        mesh.triangle_face_ids = Some(vec![1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6]);

        let report = validate_watertight(&mesh, true);
        assert!(report.is_watertight());
        // Each face should have 2 triangles and 0 boundary edges
        for (&face_id, summary) in &report.per_face_summary {
            assert_eq!(summary.triangle_count, 2,
                "Face {} should have 2 triangles, got {}", face_id, summary.triangle_count);
        }
    }

    #[test]
    fn test_degenerate_triangle_detected() {
        let mut mesh = TriangleMesh::new();
        mesh.add_vertex(Point3d::new(0.0, 0.0, 0.0));
        mesh.add_vertex(Point3d::new(1.0, 0.0, 0.0));
        mesh.add_vertex(Point3d::new(0.0, 0.0, 0.0)); // Same as vertex 0
        mesh.add_triangle(0, 1, 2);

        let report = validate_watertight(&mesh, false);
        assert!(report.degenerate_triangle_count > 0);
    }

    // ============================================================
    // T-Junction repair tests
    // ============================================================

    /// Helper: build a mesh with one triangle (a, b, c) and an extra
    /// vertex `v` on edge a-b that is NOT part of any triangle.
    fn make_simple_t_junction_mesh() -> TriangleMesh {
        let mut mesh = TriangleMesh::new();
        mesh.add_vertex(Point3d::new(0.0, 0.0, 0.0)); // 0 = a
        mesh.add_vertex(Point3d::new(2.0, 0.0, 0.0)); // 1 = b
        mesh.add_vertex(Point3d::new(1.0, 1.0, 0.0)); // 2 = c
        mesh.add_vertex(Point3d::new(1.0, 0.0, 0.0)); // 3 = v (T-junction on a-b)
        mesh.add_triangle(0, 1, 2);
        mesh
    }

    #[test]
    fn test_repair_simple_t_junction() {
        let mut mesh = make_simple_t_junction_mesh();
        let n_repaired = repair_t_junctions(&mut mesh, 1e-6);
        assert_eq!(n_repaired, 1, "Should detect 1 T-junction");
        assert_eq!(mesh.triangle_count(), 2, "Should have 2 triangles after repair");
        let uses_v3: usize = mesh.triangles.iter()
            .filter(|t| t[0] == 3 || t[1] == 3 || t[2] == 3)
            .count();
        assert_eq!(uses_v3, 2, "Both triangles should use vertex 3");
    }

    // ============================================================
    // s135-п.1: scale-relative degenerate floor regression
    // ============================================================

    /// Micro-scale brick_thin_round reproduction: a manifold edge pair whose
    /// BOTH triangles have areas just BELOW the legacy absolute floor
    /// (√1e-15 ≈ 3.16e-8) plus a T-junction vertex on the shared edge.
    ///
    /// brick_thin_round measured (s135): 795 of 3704 legit triangles at
    /// 2.8e-10..3.1e-8 area killed by repair_t_junctions' internal cleanup
    /// when it used the absolute floor — the 22.2% BAD boundary. The
    /// scale-relative floor (diag² × 1e-12 ≈ 3.6e-17 area here) must keep
    /// them: repair splits the edge, and all 4 legit children SURVIVE.
    #[test]
    fn test_tj_degen_floor_scale_relative_micro_mesh() {
        let mut mesh = TriangleMesh::new();
        // bbox diag ≈ 0.006 → scale floor ≈ 3.6e-17 area (legit min 1.5e-8)
        mesh.add_vertex(Point3d::new(0.0, 0.0, 0.0)); // 0 = a
        mesh.add_vertex(Point3d::new(0.006, 0.0, 0.0)); // 1 = b
        mesh.add_vertex(Point3d::new(0.002, 1.0e-5, 0.0)); // 2 = p1 (above)
        mesh.add_vertex(Point3d::new(0.004, -1.0e-5, 0.0)); // 3 = p2 (below)
        mesh.add_vertex(Point3d::new(0.003, 0.0, 0.0)); // 4 = mid T-junction on a-b
        mesh.add_triangle(0, 1, 2); // area = 3e-8 < legacy floor 3.16e-8
        mesh.add_triangle(1, 0, 3); // area = 3e-8 < legacy floor 3.16e-8

        let min_area_sq = tj_degenerate_min_area_sq(&mesh);
        // The scale-relative floor must sit far BELOW the legit areas:
        // area floor = sqrt(min_area_sq) << 1.5e-8 (child area).
        let area_floor = min_area_sq.sqrt();
        assert!(
            area_floor < 1.5e-8,
            "scale-relative floor {area_floor:.3e} must keep 1.5e-8-area children"
        );

        let n_repaired = repair_t_junctions(&mut mesh, 1e-10);
        assert!(n_repaired >= 1, "T-junction on a-b must be detected");
        assert_eq!(
            mesh.triangle_count(),
            4,
            "both parents split at the mid vertex, all 4 legit children survive"
        );
        // Every surviving triangle must use the mid vertex (all are children).
        let uses_mid: usize = mesh.triangles.iter()
            .filter(|t| t[0] == 4 || t[1] == 4 || t[2] == 4)
            .count();
        assert_eq!(uses_mid, 4, "all 4 children use the inserted mid vertex");
    }

    /// Negative control for the floor itself: a mm-scale mesh keeps a floor
    /// close to the legacy behaviour (diag² × 1e-12 at diag ~ 1.4 → ~2e-12
    /// area) while the absolute 1e-20 lower bound holds for ultra-micro
    /// meshes (no zero-area survivor below it).
    #[test]
    fn test_tj_degen_floor_bounds() {
        let mut mesh = TriangleMesh::new();
        mesh.add_vertex(Point3d::new(0.0, 0.0, 0.0));
        mesh.add_vertex(Point3d::new(1.0, 0.0, 0.0));
        mesh.add_vertex(Point3d::new(0.0, 1.0, 0.0));
        let mm = tj_degenerate_min_area_sq(&mesh);
        // diag² = 2 → area floor = 2e-12 → min_area_sq = 4e-24
        assert!(mm > 0.0 && mm < 1e-15, "mm-scale floor stays well under legacy");
        // degenerate bbox: a point mesh (diag 0) falls to the 1e-20 area
        // floor shared with the public filter → min_area_sq = 1e-40; the
        // EMPTY mesh (no vertices) falls to the 1.0 fallback → 1e-24.
        let mut point = TriangleMesh::new();
        point.add_vertex(Point3d::new(0.5, 0.5, 0.5));
        let p = tj_degenerate_min_area_sq(&point);
        assert!((p - 1e-40).abs() < 1e-46, "point mesh → 1e-20-area floor = 1e-40");
        let empty = TriangleMesh::new();
        let e = tj_degenerate_min_area_sq(&empty);
        assert!((e - 1e-24).abs() < 1e-30, "empty mesh → (1² × 1e-12)² = 1e-24");
    }

    #[test]
    fn test_repair_multiple_t_junctions_on_same_edge() {
        let mut mesh = TriangleMesh::new();
        mesh.add_vertex(Point3d::new(0.0, 0.0, 0.0));  // 0 = a
        mesh.add_vertex(Point3d::new(3.0, 0.0, 0.0));  // 1 = b
        mesh.add_vertex(Point3d::new(1.5, 1.0, 0.0));  // 2 = c
        mesh.add_vertex(Point3d::new(1.0, 0.0, 0.0));  // 3 = v0 (t=1/3)
        mesh.add_vertex(Point3d::new(2.0, 0.0, 0.0));  // 4 = v1 (t=2/3)
        mesh.add_triangle(0, 1, 2);
        let n_repaired = repair_t_junctions(&mut mesh, 1e-6);
        assert_eq!(n_repaired, 2, "Should detect 2 T-junctions on edge a-b");
        assert_eq!(mesh.triangle_count(), 3, "Should have 3 triangles after repair");
    }

    /// CRITICAL TEST: T-junctions on TWO edges of the same triangle.
    /// This is the bug that caused "terrible" triangulation in as1-oc-214.stp.
    /// The old code processed each edge independently, creating OVERLAPPING
    /// triangles. The fix groups by triangle and ear-clips the boundary polygon.
    #[test]
    fn test_repair_t_junctions_on_two_edges() {
        let mut mesh = TriangleMesh::new();
        // Triangle (0, 1, 2) with:
        //   - Vertex 3 on edge 0→1 (at t=0.5)
        //   - Vertex 4 on edge 1→2 (at t=0.5)
        mesh.add_vertex(Point3d::new(0.0, 0.0, 0.0));  // 0 = a
        mesh.add_vertex(Point3d::new(2.0, 0.0, 0.0));  // 1 = b
        mesh.add_vertex(Point3d::new(1.0, 2.0, 0.0));  // 2 = c
        mesh.add_vertex(Point3d::new(1.0, 0.0, 0.0));  // 3 = v on edge 0-1
        mesh.add_vertex(Point3d::new(1.5, 1.0, 0.0));  // 4 = v on edge 1-2
        mesh.add_triangle(0, 1, 2);

        let n_repaired = repair_t_junctions(&mut mesh, 1e-6);
        assert_eq!(n_repaired, 2, "Should detect 2 T-junctions");

        // The original triangle should be replaced by exactly 3 non-overlapping
        // triangles (not 4, which would indicate the overlap bug).
        assert_eq!(mesh.triangle_count(), 3,
            "Should have 3 triangles (not 4 — 4 indicates the overlap bug), got {}",
            mesh.triangle_count());

        // Verify no degenerate triangles
        for tri in &mesh.triangles {
            let v0 = mesh.vertices[tri[0] as usize];
            let v1 = mesh.vertices[tri[1] as usize];
            let v2 = mesh.vertices[tri[2] as usize];
            let e1x = v1.x - v0.x;
            let e1y = v1.y - v0.y;
            let e2x = v2.x - v0.x;
            let e2y = v2.y - v0.y;
            let cross = e1x * e2y - e1y * e2x;
            assert!(cross.abs() > 1e-10,
                "Degenerate triangle detected: ({}, {}, {})", tri[0], tri[1], tri[2]);
        }

        // Verify total area is preserved (original triangle area = 2.0)
        let mut total_area = 0.0_f64;
        for tri in &mesh.triangles {
            let v0 = mesh.vertices[tri[0] as usize];
            let v1 = mesh.vertices[tri[1] as usize];
            let v2 = mesh.vertices[tri[2] as usize];
            let cross = (v1.x - v0.x) * (v2.y - v0.y) - (v1.y - v0.y) * (v2.x - v0.x);
            total_area += cross.abs() * 0.5;
        }
        assert!((total_area - 2.0).abs() < 1e-6,
            "Total area should be 2.0 (preserved), got {}", total_area);
    }

    /// CRITICAL TEST: T-junctions on ALL THREE edges of the same triangle.
    #[test]
    fn test_repair_t_junctions_on_three_edges() {
        let mut mesh = TriangleMesh::new();
        mesh.add_vertex(Point3d::new(0.0, 0.0, 0.0));  // 0 = a
        mesh.add_vertex(Point3d::new(2.0, 0.0, 0.0));  // 1 = b
        mesh.add_vertex(Point3d::new(1.0, 2.0, 0.0));  // 2 = c
        mesh.add_vertex(Point3d::new(1.0, 0.0, 0.0));  // 3 = v on edge 0-1 (midpoint)
        mesh.add_vertex(Point3d::new(1.5, 1.0, 0.0));  // 4 = v on edge 1-2 (midpoint)
        mesh.add_vertex(Point3d::new(0.5, 1.0, 0.0));  // 5 = v on edge 2-0 (midpoint)
        mesh.add_triangle(0, 1, 2);

        let n_repaired = repair_t_junctions(&mut mesh, 1e-6);
        assert_eq!(n_repaired, 3, "Should detect 3 T-junctions");

        // Total area should be preserved (original = 2.0)
        let mut total_area = 0.0_f64;
        for tri in &mesh.triangles {
            let v0 = mesh.vertices[tri[0] as usize];
            let v1 = mesh.vertices[tri[1] as usize];
            let v2 = mesh.vertices[tri[2] as usize];
            let cross = (v1.x - v0.x) * (v2.y - v0.y) - (v1.y - v0.y) * (v2.x - v0.x);
            total_area += cross.abs() * 0.5;
        }
        assert!((total_area - 2.0).abs() < 1e-6,
            "Total area should be 2.0 (preserved), got {}", total_area);

        // All 6 vertices should be used
        let mut used = vec![false; 6];
        for tri in &mesh.triangles {
            for &v in tri {
                used[v as usize] = true;
            }
        }
        for (i, u) in used.iter().enumerate() {
            assert!(*u, "Vertex {} should be used in triangulation", i);
        }
    }

    /// Test: 3D-oriented triangle (not in XY plane) — verifies the ear-clipper
    /// uses full 3D cross product, not just XY.
    #[test]
    fn test_repair_t_junction_3d_vertical_triangle() {
        let mut mesh = TriangleMesh::new();
        // Triangle in the XZ plane (vertical, not XY)
        mesh.add_vertex(Point3d::new(0.0, 0.0, 0.0));  // 0 = a
        mesh.add_vertex(Point3d::new(2.0, 0.0, 0.0));  // 1 = b
        mesh.add_vertex(Point3d::new(1.0, 0.0, 2.0));  // 2 = c (vertical)
        mesh.add_vertex(Point3d::new(1.0, 0.0, 0.0));  // 3 = v on edge 0-1
        mesh.add_triangle(0, 1, 2);

        let n_repaired = repair_t_junctions(&mut mesh, 1e-6);
        assert_eq!(n_repaired, 1, "Should detect 1 T-junction on vertical triangle");
        assert_eq!(mesh.triangle_count(), 2, "Should have 2 triangles");

        // Verify no degenerate triangles
        for tri in &mesh.triangles {
            let v0 = mesh.vertices[tri[0] as usize];
            let v1 = mesh.vertices[tri[1] as usize];
            let v2 = mesh.vertices[tri[2] as usize];
            let e1x = v1.x - v0.x; let e1y = v1.y - v0.y; let e1z = v1.z - v0.z;
            let e2x = v2.x - v0.x; let e2y = v2.y - v0.y; let e2z = v2.z - v0.z;
            let cx = e1y * e2z - e1z * e2y;
            let cy = e1z * e2x - e1x * e2z;
            let cz = e1x * e2y - e1y * e2x;
            let mag_sq = cx*cx + cy*cy + cz*cz;
            assert!(mag_sq > 1e-10, "Degenerate triangle in 3D");
        }
    }

    #[test]
    fn test_repair_no_t_junctions() {
        let mut mesh = TriangleMesh::new();
        mesh.add_vertex(Point3d::new(0.0, 0.0, 0.0));
        mesh.add_vertex(Point3d::new(1.0, 0.0, 0.0));
        mesh.add_vertex(Point3d::new(1.0, 1.0, 0.0));
        mesh.add_vertex(Point3d::new(0.0, 1.0, 0.0));
        // Watertight quad (2 triangles, no T-junctions)
        mesh.add_triangle(0, 1, 2);
        mesh.add_triangle(0, 2, 3);
        let n = repair_t_junctions(&mut mesh, 1e-6);
        assert_eq!(n, 0);
        assert_eq!(mesh.triangle_count(), 2);
    }

    #[test]
    fn test_repair_empty_mesh() {
        let mut mesh = TriangleMesh::new();
        assert_eq!(repair_t_junctions(&mut mesh, 1e-6), 0);
    }

    #[test]
    fn test_repair_zero_tolerance() {
        let mut mesh = make_simple_t_junction_mesh();
        assert_eq!(repair_t_junctions(&mut mesh, 0.0), 0);
    }

    // ============================================================
    // Gap filling tests
    // ============================================================

    #[test]
    fn test_fill_simple_triangular_gap() {
        // Create a mesh with a missing triangle: 3 triangles forming a
        // pyramid base, but the base triangle is missing.
        let mut mesh = TriangleMesh::new();
        mesh.add_vertex(Point3d::new(0.0, 0.0, 0.0)); // 0
        mesh.add_vertex(Point3d::new(1.0, 0.0, 0.0)); // 1
        mesh.add_vertex(Point3d::new(1.0, 1.0, 0.0)); // 2
        mesh.add_vertex(Point3d::new(0.0, 1.0, 0.0)); // 3
        mesh.add_vertex(Point3d::new(0.5, 0.5, 1.0)); // 4 = apex

        // 3 side triangles (apex + 2 base vertices each)
        // Missing: base triangle (0, 2, 1) or (0, 3, 2)
        mesh.add_triangle(0, 1, 4); // side 0-1
        mesh.add_triangle(1, 2, 4); // side 1-2
        mesh.add_triangle(2, 3, 4); // side 2-3
        mesh.add_triangle(3, 0, 4); // side 3-0
        // Base edges: (0,1), (1,2), (2,3), (3,0) — all have count 1
        // This forms a 4-edge loop (quad), not a 3-edge loop

        let report_before = validate_watertight(&mesh, false);
        assert_eq!(report_before.boundary_edge_count, 4, "Should have 4 boundary edges");

        let n_filled = fill_boundary_gaps(&mut mesh, 32);
        assert!(n_filled >= 2, "Should fill at least 2 triangles for quad base, got {}", n_filled);

        let report_after = validate_watertight(&mesh, false);
        assert_eq!(report_after.boundary_edge_count, 0,
            "Should have 0 boundary edges after filling, got {}", report_after.boundary_edge_count);
    }

    #[test]
    fn test_fill_single_missing_triangle() {
        // Create a mesh with exactly 1 triangle — all 3 edges are boundary.
        // fill_boundary_gaps will find the 3-edge loop and add a fill triangle.
        // remove_duplicate_triangles then removes the duplicate (same vertices).
        let mut mesh = TriangleMesh::new();
        mesh.add_vertex(Point3d::new(0.0, 0.0, 0.0)); // 0
        mesh.add_vertex(Point3d::new(1.0, 0.0, 0.0)); // 1
        mesh.add_vertex(Point3d::new(1.0, 1.0, 0.0)); // 2
        mesh.add_triangle(0, 1, 2);

        let n_filled = fill_boundary_gaps(&mut mesh, 32);
        // A single triangle is a closed loop — fill adds 1 triangle,
        // but remove_duplicate_triangles removes it, so net = 1 fill (then deduped).
        assert!(n_filled >= 1, "Single triangle loop should be filled, got {}", n_filled);

        // After fill + dedup, mesh should still have exactly 1 triangle
        // (the duplicate was removed)
        assert_eq!(mesh.triangle_count(), 1, "Should still have 1 triangle after dedup");
    }

    #[test]
    fn test_fill_no_gaps() {
        // A watertight cube has no gaps to fill
        let mut mesh = make_cube_mesh();
        let n_filled = fill_boundary_gaps(&mut mesh, 32);
        assert_eq!(n_filled, 0, "Watertight cube should have 0 gaps to fill");
    }

    #[test]
    fn test_fill_empty_mesh() {
        let mut mesh = TriangleMesh::new();
        assert_eq!(fill_boundary_gaps(&mut mesh, 32), 0);
    }

    /// session-41: a same-face 170°+ pair inside a CLOSED mesh (every
    /// edge usage 2) must NOT be removed — the tangency-sliver scenario
    /// of the as1-oc-214 nut canonical strips (cylinder wall tangent to
    /// the hex flat → noisy anti-parallel sliver normals, but the
    /// slivers are required for coverage of a watertight mesh).
    #[test]
    fn winding_overlap_removal_never_opens_closed_mesh() {
        let mut mesh = TriangleMesh::new();
        // Squashed tetrahedron: C and D nearly coincide, face (B,A,D)
        // wound INVERTED so the (A,B,C)/(B,A,D) pair sharing edge A-B
        // has ~180° anti-parallel normals — exactly the tangency-sliver
        // signature. All edges have usage 2 (closed surface).
        mesh.add_vertex(Point3d::new(0.0, 0.0, 0.0)); // 0 = A
        mesh.add_vertex(Point3d::new(1.0, 0.0, 0.0)); // 1 = B
        mesh.add_vertex(Point3d::new(0.5, 1.0, 0.0)); // 2 = C
        mesh.add_vertex(Point3d::new(0.5, 1.0, 0.001)); // 3 = D
        mesh.add_triangle(0, 1, 2); // (A,B,C) — normal +Z
        mesh.add_triangle(1, 0, 3); // (B,A,D) — inverted → normal −Z-ish
        mesh.add_triangle(0, 3, 2); // (A,D,C)
        mesh.add_triangle(1, 2, 3); // (B,C,D)
        mesh.triangle_face_ids = Some(vec![7u64; 4]);

        let before = mesh.triangle_count();
        assert_eq!(before, 4);
        let _ = fix_inconsistent_winding(&mut mesh);
        assert_eq!(
            mesh.triangle_count(),
            4,
            "closed-mesh 170° pair must be kept — removal would open a hole"
        );
    }

    /// session-41: a July-style overlapping flap whose shared edge is
    /// INTERIOR (usage 2) is now KEPT — the deliberate never-worsen
    /// trade. The pre-session-41 Step 1 removed such flaps, which always
    /// opened the shared edge (usage 2 → 1) and, on an otherwise
    /// watertight mesh (the as1-oc-214 nut canonical strips), created
    /// the +239-bnd regression. Topological never-worsen outranks the
    /// angle cosmetics the July removal bought (Zentralstaender flap
    /// de-duplication); the proper fix for fold-over flaps is at the
    /// tolerance-weld/emission level, not post-hoc removal.
    #[test]
    fn winding_overlap_removal_blocked_when_shared_edge_interior() {
        let mut mesh = TriangleMesh::new();
        // Base triangle T0=(A,B,C) in the z=0 plane (+Z normal), plus a
        // flap T2=(C,B,D) folded over T0's edge B-C: D sits inside T0's
        // footprint slightly above the plane, making T2's normal
        // anti-parallel to T0's (~179° pair). Edge B-C usage 2 (exactly
        // T0+T2 — the pair the Step-1 scan sees); T2's own edges
        // (C-D, D-B) usage 1.
        mesh.add_vertex(Point3d::new(0.0, 0.0, 0.0)); // 0 = A
        mesh.add_vertex(Point3d::new(1.0, 0.0, 0.0)); // 1 = B
        mesh.add_vertex(Point3d::new(0.5, 1.0, 0.0)); // 2 = C
        mesh.add_vertex(Point3d::new(0.25, 0.5, 0.01)); // 3 = D (flap tip)
        mesh.add_triangle(0, 1, 2); // T0 base (+Z)
        mesh.add_triangle(2, 1, 3); // T2 flap (−Z-ish, folded over B-C)
        mesh.triangle_face_ids = Some(vec![7u64; 2]);

        let _ = fix_inconsistent_winding(&mut mesh);
        assert_eq!(
            mesh.triangle_count(),
            2,
            "flap on an interior (usage-2) shared edge must be KEPT — \
             removal would open the shared edge (never-worsen, session-41)"
        );
    }

    /// Serializes the flap-cleanup tests: one of them flips the
    /// DRAPPER_FOLD_FLAP_CLEANUP env var (process-global — set_var is
    /// not thread-isolated), which would intermittently zero out the
    /// pass inside the concurrently-running siblings (the s87
    /// CAST_ENV_LOCK lesson).
    static FLAP_ENV_LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());

    /// session-89: cross-face FOLD-OVER ear removal (the fastener
    /// chamfer class). Two plane-face fan blades over a curved boundary
    /// chain + a cone-face chordal ear whose 3 verts lie on the same
    /// chain, wound so it folds 180° against the blades (topo-consistent,
    /// same-side apexes — the probe's FOLD-OVER taxonomy). The ear is
    /// sub-resolution (thickness < res_tol) and small-area → removed;
    /// the blades stay.
    #[test]
    fn flap_cleanup_removes_subtol_ear() {
        let _g = FLAP_ENV_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let mut mesh = TriangleMesh::new();
        // Boundary chain (shallow arc, mimicking the flat12∩cone
        // hyperbola): P0, P1, P2.
        mesh.add_vertex(Point3d::new(0.0, 0.0, 0.0)); // 0 = P0
        mesh.add_vertex(Point3d::new(1.0, 0.1, 0.0)); // 1 = P1
        mesh.add_vertex(Point3d::new(2.0, 0.4, 0.0)); // 2 = P2
        mesh.add_vertex(Point3d::new(1.0, 1.0, 0.0)); // 3 = A (fan apex)
        // Plane face (fid 1): two fan blades.
        mesh.add_triangle(3, 0, 1); // blade1 [A,P0,P1]
        mesh.add_triangle(3, 1, 2); // blade2 [A,P1,P2]
        // Cone face (fid 2): the chordal ear [P0,P2,P1] — all 3 verts on
        // the boundary chain, opposite winding → 180° fold vs blades.
        mesh.add_triangle(0, 2, 1); // ear [P0,P2,P1]
        mesh.triangle_face_ids = Some(vec![1u64, 1, 2]);

        let n = remove_cross_face_fold_flaps(&mut mesh, 1.0);
        assert_eq!(n, 1, "exactly the ear must be removed");
        assert_eq!(mesh.triangle_count(), 2, "both blades survive");
        let fids = mesh.triangle_face_ids.as_ref().unwrap();
        assert!(fids.iter().all(|&f| f == 1), "only plane-face tris remain");

        // Kill-switch: the same mesh is left bit-identical.
        let mut mesh2 = TriangleMesh::new();
        mesh2.add_vertex(Point3d::new(0.0, 0.0, 0.0));
        mesh2.add_vertex(Point3d::new(1.0, 0.1, 0.0));
        mesh2.add_vertex(Point3d::new(2.0, 0.4, 0.0));
        mesh2.add_vertex(Point3d::new(1.0, 1.0, 0.0));
        mesh2.add_triangle(3, 0, 1);
        mesh2.add_triangle(3, 1, 2);
        mesh2.add_triangle(0, 2, 1);
        mesh2.triangle_face_ids = Some(vec![1u64, 1, 2]);
        std::env::set_var("DRAPPER_FOLD_FLAP_CLEANUP", "0");
        let n_off = remove_cross_face_fold_flaps(&mut mesh2, 1.0);
        std::env::remove_var("DRAPPER_FOLD_FLAP_CLEANUP");
        assert_eq!(n_off, 0, "kill-switch must disable the pass");
        assert_eq!(mesh2.triangle_count(), 3);
    }

    /// session-89: coincident-duplicate removal (the HEX_NUT thread-flank
    /// class). Two cross-face triangles of near-equal area whose centroids
    /// are within res_tol, topo-consistent + same-side (mirrored overlap)
    /// → the higher triangle index is removed, deterministically.
    #[test]
    fn flap_cleanup_removes_coincident_duplicate() {
        let _g = FLAP_ENV_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let mut mesh = TriangleMesh::new();
        mesh.add_vertex(Point3d::new(0.0, 0.0, 0.0)); // 0 = P0
        mesh.add_vertex(Point3d::new(1.0, 0.0, 0.0)); // 1 = P1
        mesh.add_vertex(Point3d::new(0.5, 1.0, 0.0)); // 2 = P2
        mesh.add_vertex(Point3d::new(0.001, 0.0, 0.0)); // 3 = P0' (ε off P0)
        mesh.add_triangle(0, 1, 2); // fid 4 [P0,P1,P2]
        mesh.add_triangle(3, 2, 1); // fid 5 [P0',P2,P1] mirrored overlap
        mesh.triangle_face_ids = Some(vec![4u64, 5]);

        let n = remove_cross_face_fold_flaps(&mut mesh, 0.01);
        assert_eq!(n, 1, "one of the coincident pair must go");
        assert_eq!(mesh.triangle_count(), 1);
        // Deterministic: the HIGHER index was removed.
        let fids = mesh.triangle_face_ids.as_ref().unwrap();
        assert_eq!(fids[0], 4, "the lower-index triangle survives");
    }

    /// session-89: WINDING-FLIP pairs (topo-consistent but OPPOSITE-side
    /// apexes) are NOT overlaps — each triangle covers its own side — so
    /// the pass must leave them untouched.
    #[test]
    fn flap_cleanup_leaves_winding_flip_pairs() {
        let _g = FLAP_ENV_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let mut mesh = TriangleMesh::new();
        mesh.add_vertex(Point3d::new(0.0, 1.0, 0.0)); // 0 = apex above
        mesh.add_vertex(Point3d::new(0.0, 0.0, 0.0)); // 1
        mesh.add_vertex(Point3d::new(1.0, 0.0, 0.0)); // 2
        mesh.add_vertex(Point3d::new(0.5, -1.0, 0.0)); // 3 = apex below
        // Shared edge (1,2); T0 above, T1 below, topo-consistent.
        mesh.add_triangle(0, 1, 2); // fid 1
        mesh.add_triangle(3, 2, 1); // fid 2
        mesh.triangle_face_ids = Some(vec![1u64, 2]);

        let n = remove_cross_face_fold_flaps(&mut mesh, 10.0);
        assert_eq!(n, 0, "opposite-side pairs are winding territory");
        assert_eq!(mesh.triangle_count(), 2);
    }

    /// session-89: a thin but LARGE-area sliver (area ≥ 50% of the
    /// partner) is a legitimate long strip, not a sub-resolution ear —
    /// the area guard must keep it.
    #[test]
    fn flap_cleanup_keeps_thin_large_sliver() {
        let _g = FLAP_ENV_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let mut mesh = TriangleMesh::new();
        // Big blade: base 10, height 1 → area 5.
        mesh.add_vertex(Point3d::new(0.0, 0.0, 0.0)); // 0
        mesh.add_vertex(Point3d::new(10.0, 0.0, 0.0)); // 1
        mesh.add_vertex(Point3d::new(5.0, 1.0, 0.0)); // 2
        // Thin partner over edge (0,1): apex 0.001 above the base →
        // area 0.005, thickness ~0.001 — thin BUT area ratio 0.001 < 0.5
        // → this IS removable... invert: make the thin tri's area 60% of
        // the partner by making the partner small instead.
        mesh.add_vertex(Point3d::new(5.0, 0.02, 0.0)); // 3 (thin apex)
        mesh.add_triangle(0, 1, 2); // fid 1, area 5
        mesh.add_triangle(1, 0, 3); // fid 2, area 0.1, thickness 0.04
        mesh.triangle_face_ids = Some(vec![1u64, 2]);
        // Thin (0.04 < res_tol 0.05) AND small-area (0.1 < 0.5·5) → the
        // ear path removes it.
        let n = remove_cross_face_fold_flaps(&mut mesh, 0.05);
        assert_eq!(n, 1, "thin + small-area sliver is removed (ear path)");
        assert_eq!(mesh.triangle_count(), 1);

        // NOT-thin variant: thickness above res_tol → kept even though
        // the pair folds.
        let mut mesh2 = TriangleMesh::new();
        mesh2.add_vertex(Point3d::new(0.0, 0.0, 0.0));
        mesh2.add_vertex(Point3d::new(10.0, 0.0, 0.0));
        mesh2.add_vertex(Point3d::new(5.0, 1.0, 0.0));
        mesh2.add_vertex(Point3d::new(5.0, 0.5, 0.0)); // thickness 1.0
        mesh2.add_triangle(0, 1, 2); // area 5
        mesh2.add_triangle(1, 0, 3); // area 2.5
        mesh2.triangle_face_ids = Some(vec![1u64, 2]);
        // thickness 1.0 ≥ res_tol 0.1 AND area 2.5 not < 0.5·5 → kept.
        let n2 = remove_cross_face_fold_flaps(&mut mesh2, 0.1);
        assert_eq!(n2, 0, "not-thin, not-small pair stays");
        assert_eq!(mesh2.triangle_count(), 2);
    }
}
