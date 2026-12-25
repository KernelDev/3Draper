//! s137-п.1: PARTIAL tube-grid ring-equality gate.
//!
//! MEASURED ROOT CAUSE (s137, Zentralstaender BREP#1086/#1088 @ LOD 0.15):
//! the cone "petal" faces (between a constant-v CIRCLE arc and a sagging
//! B_SPLINE arc) hit the PARTIAL tube-face detection at coarse LOD, where
//! the coarser contour no longer forms a detectable intermediate v-ring.
//! The tube emitter then re-emits the top row ANALYTICALLY at the bottom
//! ring's angles (`use_cached_top` is false when the ring sizes differ) —
//! 12 of the 17 cached top-seam vertices were dropped, opening 264
//! boundary edges at merged level (f1 96 + petals 48 + side planes 120).
//!
//! The s137 gate (`tube_ring_sizes_compatible`) routes mismatched-ring
//! faces to the consistent earcut path — the same path they take at finer
//! LOD — keeping ALL cached boundary vertices.

use draper_geometry::{ConeSurface, Direction3d, Point2d, Point3d, Surface};
use draper_mesh::{triangulate_face_with_boundary_and_holes_uv, TriangulationParams};

/// s134 lesson: env-mutating tests race in parallel cargo test — a static
/// ENV_LOCK serialises the legs.
///
/// s165 MEASURED LESSON (the in-suite flake «kept 10 of 22», 3/500
/// direct-binary loops): a lock held ONLY by the mutating leg
/// serialises NOTHING — the READING legs (any test whose code-under-test
/// consults the kill-switch) must hold the SAME lock, or the mutator's
/// process-wide `set_var` window poisons their gate read. The flake value
/// was bit-exact the legacy outcome (5 bottom + 5 coinciding analytic-top
/// points); the mesh path itself is deterministic (2000-run census → one
/// digest, tools/src/bin/s137_env_race_probe.rs). ALL legs take the lock.
static ENV_LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());

fn cone_petal_boundary(n_top: usize, n_bottom: usize) -> (Vec<Point3d>, Vec<Point2d>) {
    // Cone: axis Z, radius 4.0 at v=0, half-angle 0.1 rad.
    // r(v) = 4.0 + v * tan(0.1)  →  point_at(u, v) lives on the cone.
    let cone = ConeSurface::new_z(4.0, 0.1);
    let surface = Surface::Cone(cone);

    let v_top = 6.0;
    let v_bot = 5.2; // 0.8 of sag — >> dedup_tol (1% of v-range)

    // Top arc: constant v_top, u from -1.0 to +1.0 (the "CIRCLE" seam).
    let mut pts = Vec::new();
    let mut uvs = Vec::new();
    for i in 0..n_top {
        let u = -1.0 + 2.0 * i as f64 / (n_top - 1) as f64;
        pts.push(surface.point_at(u, v_top));
        uvs.push(Point2d::new(u, v_top));
    }
    // Bottom arc (traversed backwards to close the loop): a flat v_bot
    // band between the top arc's endpoints' u-range (the sagging "B_SPLINE"
    // seam, at coarse density). Intermediate v-band intentionally EMPTY so
    // has_intermediate_v_ring rejects (the coarse-LOD signature).
    for i in 0..n_bottom {
        let u = 0.5 - 1.0 * i as f64 / (n_bottom - 1) as f64; // 0.5 → -0.5
        pts.push(surface.point_at(u, v_bot));
        uvs.push(Point2d::new(u, v_bot));
    }
    // Close the loop back to the first top point (ruling lines).
    (pts, uvs)
}

fn count_boundary_points_in_mesh(
    mesh: &draper_mesh::TriangleMesh,
    boundary: &[Point3d],
) -> usize {
    let mut n = 0;
    for p in boundary {
        if mesh
            .vertices
            .iter()
            .any(|v| (v.x - p.x).abs() < 1e-9 && (v.y - p.y).abs() < 1e-9 && (v.z - p.z).abs() < 1e-9)
        {
            n += 1;
        }
    }
    n
}

#[test]
fn s137_mismatched_rings_keep_all_cached_seam_points() {
    // s165: mismatched rings → the gate READS DRAPPER_TUBE_RING_EQ —
    // this leg is an env READER and must share the mutator's lock.
    let _guard = ENV_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    // 17 top (CIRCLE-like) + 5 bottom (sagging band) — the measured Zent
    // petal signature at LOD 0.15. The gate must route the face to the
    // consistent path so EVERY cached boundary vertex survives emission.
    let (pts, uvs) = cone_petal_boundary(17, 5);
    let mesh = triangulate_face_with_boundary_and_holes_uv(
        &Surface::Cone(ConeSurface::new_z(4.0, 0.1)),
        &pts,
        &uvs,
        &[],
        &[],
        true,
        &TriangulationParams::default(),
    );
    assert!(!mesh.triangles.is_empty(), "mesh must not be empty");
    let kept = count_boundary_points_in_mesh(&mesh, &pts);
    assert_eq!(
        kept, pts.len(),
        "ALL cached boundary points must survive (kept {kept} of {})",
        pts.len()
    );
}

#[test]
fn s137_mismatched_rings_legacy_drops_cached_seam() {
    // Negative control: kill-switch DRAPPER_TUBE_RING_EQ=0 restores the
    // legacy tube-grid behaviour — the analytic top row DIVERGES from the
    // cached 17-point top seam, so boundary coverage is strictly below the
    // full count. Proves the test above actually catches the bug.
    let _guard = ENV_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    std::env::set_var("DRAPPER_TUBE_RING_EQ", "0");
    let (pts, uvs) = cone_petal_boundary(17, 5);
    let mesh = triangulate_face_with_boundary_and_holes_uv(
        &Surface::Cone(ConeSurface::new_z(4.0, 0.1)),
        &pts,
        &uvs,
        &[],
        &[],
        true,
        &TriangulationParams::default(),
    );
    std::env::remove_var("DRAPPER_TUBE_RING_EQ");
    assert!(!mesh.triangles.is_empty());
    let kept = count_boundary_points_in_mesh(&mesh, &pts);
    assert!(
        kept < pts.len(),
        "legacy tube-grid must drop cached top-seam points (kept {kept} of {})",
        pts.len()
    );
}

#[test]
fn s137_equal_rings_tube_grid_unchanged() {
    // s165: equal rings short-circuit the gate's env read today, but the
    // leg shares the binary with a mutator — held for uniformity (a
    // future gate edit must not silently re-open the race).
    let _guard = ENV_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    // Positive control: EQUAL ring sizes (5+5) — the classic partial-tube
    // class keeps its legacy tube-grid path with full cached coverage.
    let (pts, uvs) = cone_petal_boundary(5, 5);
    let mesh = triangulate_face_with_boundary_and_holes_uv(
        &Surface::Cone(ConeSurface::new_z(4.0, 0.1)),
        &pts,
        &uvs,
        &[],
        &[],
        true,
        &TriangulationParams::default(),
    );
    assert!(!mesh.triangles.is_empty());
    let kept = count_boundary_points_in_mesh(&mesh, &pts);
    assert_eq!(
        kept, pts.len(),
        "equal rings keep the tube grid with full coverage (kept {kept} of {})",
        pts.len()
    );
}

// Silence unused warnings for Direction3d (kept in the import list to
// document the frame; ConeSurface::new_z does not need it).
#[allow(dead_code)]
fn _frame_doc() -> Direction3d {
    Direction3d::Z
}
