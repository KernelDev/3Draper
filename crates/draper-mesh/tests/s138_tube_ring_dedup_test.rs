//! s138-п.1: tube-ring dedup-quantum (DRAPPER_TUBE_RING_DEDUP_LEGACY).
//!
//! MEASURED ROOT CAUSE (s138, transmission_top REV_GEAR_C #26907 — the
//! GEAR leaky-industrial band): the gear tip/root Cylinder faces share
//! their rim CIRCLE arcs with the Plane side faces; the edge cache holds
//! 32 points per arc (chords 0.0127..0.0174) while the cylinder v-range
//! is 4.0. The legacy ring dedup tolerance — 1% of v-range = 0.04 —
//! silently deleted every 2nd..4th cached rim point (tube rings emitted
//! with 11/8 points instead of 32), so the Plane neighbour's rim had no
//! matching cylinder vertices → 5-8k boundary edges per gear BREP
//! (26-28% of all edges; allfiles 24 ok / 3 leaky → 26 ok / 1 leaky).
//!
//! The s138 fix aligns the tube dedup with the contour collector's
//! true-duplicate quantum (ToleranceContext::default()
//! .coincidence_tolerance()), so the tube rings keep every boundary
//! point the collector kept.

use draper_geometry::{CylinderSurface, Point2d, Point3d, Surface};
use draper_mesh::{triangulate_face_with_boundary_and_holes_uv, TriangulationParams};

/// s134 lesson: env-mutating tests race in parallel cargo test — a static
/// ENV_LOCK serialises the legs.
static ENV_LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());

/// The measured gear-arc signature: partial-wrap cylinder face, r=4.579,
/// v-range [−2, +2] (height 4.0 → legacy dedup_tol = 0.04), two 32-point
/// rim arcs whose chords (r·Δu = 0.0174) are BELOW the legacy tolerance —
/// exactly the class the legacy dedup ate.
fn gear_arc_boundary(n_arc: usize, dup_at_start: bool) -> (Vec<Point3d>, Vec<Point2d>) {
    let cyl = CylinderSurface::new_z(4.579);
    let surface = Surface::Cylinder(cyl);
    let (v_bot, v_top) = (-2.0, 2.0);
    let u_lo = -0.0588; // ≈ −3.37° — measured tip-arc extent
    let u_hi = 0.0588;

    let mut pts = Vec::new();
    let mut uvs = Vec::new();
    // Bottom arc left→right.
    for i in 0..n_arc {
        let u = u_lo + (u_hi - u_lo) * i as f64 / (n_arc - 1) as f64;
        pts.push(surface.point_at(u, v_bot));
        uvs.push(Point2d::new(u, v_bot));
    }
    if dup_at_start {
        // A true duplicate (junction/seam class) at the arc start.
        pts.push(pts[0]);
        uvs.push(uvs[0]);
    }
    // Right seam line up.
    pts.push(surface.point_at(u_hi, v_top));
    uvs.push(Point2d::new(u_hi, v_top));
    // Top arc right→left.
    for i in (0..n_arc).rev() {
        let u = u_lo + (u_hi - u_lo) * i as f64 / (n_arc - 1) as f64;
        pts.push(surface.point_at(u, v_top));
        uvs.push(Point2d::new(u, v_top));
    }
    // Left seam line down closes the loop back to the first bottom point.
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

fn mesh_has_degenerate_triangle(mesh: &draper_mesh::TriangleMesh) -> bool {
    for t in &mesh.triangles {
        let (a, b, c) = (
            mesh.vertices[t[0] as usize],
            mesh.vertices[t[1] as usize],
            mesh.vertices[t[2] as usize],
        );
        let area2 = (b.x - a.x) * (c.y - a.y) - (c.x - a.x) * (b.y - a.y);
        if area2.abs() < 1e-18 && (b.z - a.z).abs() < 1e-18 && (c.z - a.z).abs() < 1e-18 {
            return true;
        }
    }
    false
}

#[test]
fn s138_fine_chain_keeps_all_cached_rim_points() {
    // 32-point arcs, chords 0.0174 << legacy tol 0.04 (1% of 4.0). The
    // quantum default must keep EVERY cached boundary vertex.
    // (ENV_LOCK: must not overlap the kill-switch leg's env window.)
    let _guard = ENV_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let (pts, uvs) = gear_arc_boundary(32, false);
    let mesh = triangulate_face_with_boundary_and_holes_uv(
        &Surface::Cylinder(CylinderSurface::new_z(4.579)),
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
fn s138_fine_chain_legacy_drops_cached_rim_points() {
    // Negative control: kill-switch DRAPPER_TUBE_RING_DEDUP_LEGACY=1
    // restores the 1%-of-v-range tolerance, which eats the fine chain
    // (chords 0.0174 < 0.04) — boundary coverage strictly below the
    // full count. Proves the test above actually catches the legacy bug.
    let _guard = ENV_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    std::env::set_var("DRAPPER_TUBE_RING_DEDUP_LEGACY", "1");
    let (pts, uvs) = gear_arc_boundary(32, false);
    let mesh = triangulate_face_with_boundary_and_holes_uv(
        &Surface::Cylinder(CylinderSurface::new_z(4.579)),
        &pts,
        &uvs,
        &[],
        &[],
        true,
        &TriangulationParams::default(),
    );
    std::env::remove_var("DRAPPER_TUBE_RING_DEDUP_LEGACY");
    assert!(!mesh.triangles.is_empty());
    let kept = count_boundary_points_in_mesh(&mesh, &pts);
    assert!(
        kept < pts.len(),
        "legacy dedup must drop fine-chain rim points (kept {kept} of {})",
        pts.len()
    );
}

#[test]
fn s138_true_duplicate_still_deduped() {
    // Positive control: the quantum still removes TRUE duplicates (the
    // seam/junction class the dedup exists for). An exact duplicate at
    // the arc start must not produce a duplicated tube column (which
    // would emit degenerate zero-area triangles).
    // (ENV_LOCK: must not overlap the kill-switch leg's env window.)
    let _guard = ENV_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let (pts, uvs) = gear_arc_boundary(32, true);
    let mesh = triangulate_face_with_boundary_and_holes_uv(
        &Surface::Cylinder(CylinderSurface::new_z(4.579)),
        &pts,
        &uvs,
        &[],
        &[],
        true,
        &TriangulationParams::default(),
    );
    assert!(!mesh.triangles.is_empty(), "mesh must not be empty");
    assert!(
        !mesh_has_degenerate_triangle(&mesh),
        "true duplicate must be merged by the quantum, not emitted as a duplicated column"
    );
    // All 65 inputs resolve to the 64 unique positions.
    let kept = count_boundary_points_in_mesh(&mesh, &pts);
    assert_eq!(kept, pts.len(), "all unique boundary positions survive");
}
