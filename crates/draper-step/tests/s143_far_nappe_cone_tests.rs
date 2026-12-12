// Copyright (c) 2026 KernelDev
//! s143 regression tests — the FAR-NAPPE CONE MIRROR repair
//! (`StepConverter::repair_far_nappe_cone`, hooked into
//! `extract_face_data`; kill-switch `DRAPPER_CONE_FAR_NAPPE_MIRROR=0`).
//!
//! Root cause (fully attributed in the s143 worklog): some exporters
//! (transmission_top: HEX_NUT ×23, SHIFT_ROD_R_L, COUNTERSHAFT,
//! REV_SHAFT — 50 cone faces) attach a face's boundary to the nappe
//! OPPOSITE the CONICAL_SURFACE placement circle: every contour point
//! projects to a NEGATIVE parametric radius (v < apex_v). `point_at()`
//! clamps radius to ≥ 0 → the whole emission collapses into the apex →
//! zero real triangles → all neighbour faces' shared edges become
//! boundary (127 bnd per HEX_NUT: Plane 62 + Cyl 33+31 + Cone 1).
//!
//! Fix: re-parameterize onto the MIRRORED cone (same apex, flipped axis:
//! origin'' = 2·apex − origin, axis'' = −axis, x_dir'' = −x_dir) — the
//! far nappe becomes the mirrored cone's positive-radius sheet, and the
//! standard emission path emits the real flank (measured: 62 tris per
//! flank, congruent to the nut's bottom chamfer ring).
//!
//! Tests:
//! 1. Default (repair ON): the HEX_NUT (BREP#59948) flank faces
//!    (STEP#59607/#59620) emit 62 triangles each and the nut's final
//!    mesh has ZERO boundary edges (pre-fix: flanks 0 tris, 127 bnd).
//! 2. Kill-switch (DRAPPER_CONE_FAR_NAPPE_MIRROR=0): the flanks emit
//!    0 triangles and the nut's boundary returns (≥ 120 of the 127).
//! 3. Surface-level: extract_face_data on the far-nappe flank returns
//!    the MIRRORED cone (origin (0,0.1,0), axis (0,−1,0), r0 1.1);
//!    on the nut's NEAR-nappe bottom chamfer (STEP#59663) the surface
//!    is returned UNCHANGED in both legs (negative control).
//! 4. SHIFT_ROD flank (STEP#10765): mirrored to origin (−26.75,0,0),
//!    axis (+1,0,0) — the repair covers the whole 50-face class, not
//!    just the nuts.

use draper_step::{parse_step, step_structure_lazy, StepConversionContext};
use std::collections::HashMap;
use std::sync::Mutex;

/// Env-var flips are process-global — serialize the kill-switch test
/// against the default-config test (the s89/s108 ENV_LOCK pattern).
static S143_ENV_LOCK: Mutex<()> = Mutex::new(());

fn load_step(file: &str) -> (draper_step::StepFile, Vec<draper_step::PendingBrepInstance>) {
    let candidates = [
        format!("test/{}", file),
        format!("../../test/{}", file),
    ];
    let path = candidates
        .iter()
        .find(|p| std::path::Path::new(p).exists())
        .unwrap_or_else(|| panic!("test file not found: {}", file));
    let content = std::fs::read_to_string(path).unwrap();
    let step = parse_step(&content).unwrap();
    let (_tree, pending) = step_structure_lazy(&step);
    (step, pending)
}

fn brep_instance(
    file: &str,
    brep_id: i64,
) -> Option<draper_step::DetailedMeshInstance> {
    let (step, pending) = load_step(file);
    let p = pending
        .iter()
        .find(|p| p.brep_id == brep_id)
        .unwrap_or_else(|| panic!("BREP #{} not found in {}", brep_id, file));
    let ctx = StepConversionContext::new(&step);
    ctx.triangulate_pending(p)
}

/// Edge census of a mesh: (boundary edges, total distinct edges) —
/// the single_file_test metric (vertex-index based).
fn count_edges(mesh: &draper_mesh::TriangleMesh) -> (usize, usize) {
    let mut edge_count: HashMap<[u32; 2], usize> = HashMap::new();
    for tri in &mesh.triangles {
        for i in 0..3 {
            let a = tri[i];
            let b = tri[(i + 1) % 3];
            let key = if a < b { [a, b] } else { [b, a] };
            *edge_count.entry(key).or_insert(0) += 1;
        }
    }
    let total = edge_count.len();
    let bnd = edge_count.values().filter(|c| **c == 1).count();
    (bnd, total)
}

/// 1. Default: the far-nappe flanks emit and the nut closes.
#[test]
fn s143_far_nappe_flanks_emit_and_nut_closes() {
    let _g = S143_ENV_LOCK.lock().unwrap();
    std::env::remove_var("DRAPPER_CONE_FAR_NAPPE_MIRROR");

    let inst = brep_instance("transmission_top.stp", 59948)
        .expect("HEX_NUT BREP#59948 triangulates");

    // The two far-nappe thread-flank faces now emit real triangles
    // (measured: 62 each — the same strip the healthy bottom chamfer
    // emits). Pre-fix they emitted only apex-collapsed degenerates.
    for fid in [59607i64, 59620] {
        let f = inst
            .faces
            .iter()
            .find(|f| f.step_face_id == fid)
            .unwrap_or_else(|| panic!("face #{} missing", fid));
        let tris = f.triangle_range.1 - f.triangle_range.0;
        assert!(
            tris >= 30,
            "far-nappe flank #{} emitted only {} triangles (expected ≥30)",
            fid,
            tris
        );
    }

    // The nut's final mesh is closed: 0 boundary edges
    // (pre-fix: 127 = Plane 62 + Cyl 33 + Cyl 31 + Cone 1).
    let (bnd, total) = count_edges(&inst.mesh);
    assert_eq!(bnd, 0, "HEX_NUT boundary edges (of {} total)", total);
}

/// 2. Kill-switch: bit-exact legacy — the flanks emit nothing and the
/// nut's boundary hole returns.
#[test]
fn s143_kill_switch_returns_degenerate_flanks() {
    let _g = S143_ENV_LOCK.lock().unwrap();
    std::env::set_var("DRAPPER_CONE_FAR_NAPPE_MIRROR", "0");

    let inst = brep_instance("transmission_top.stp", 59948)
        .expect("HEX_NUT BREP#59948 triangulates");

    let mut flank_tris = 0usize;
    for fid in [59607i64, 59620] {
        if let Some(f) = inst.faces.iter().find(|f| f.step_face_id == fid) {
            flank_tris += f.triangle_range.1 - f.triangle_range.0;
        }
    }
    assert_eq!(
        flank_tris, 0,
        "kill-switch leg must reproduce the legacy zero-triangle flanks"
    );

    let (bnd, _total) = count_edges(&inst.mesh);
    assert!(
        bnd >= 120,
        "kill-switch leg must reproduce the legacy nut hole (bnd {}, expected ≥120 of 127)",
        bnd
    );

    std::env::remove_var("DRAPPER_CONE_FAR_NAPPE_MIRROR");
}

/// 3. Surface-level: extract_face_data mirrors the far-nappe flank and
/// leaves the near-nappe chamfer untouched (negative control).
#[test]
fn s143_mirror_swaps_only_far_nappe_surface() {
    let _g = S143_ENV_LOCK.lock().unwrap();
    std::env::remove_var("DRAPPER_CONE_FAR_NAPPE_MIRROR");

    let (step, _pending) = load_step("transmission_top.stp");
    let conv = draper_step::converter::StepConverter::new(&step);

    // Far-nappe flank (STEP#59607): cone origin (0,2.3,0) axis (0,1,0)
    // r0 1.1 ha 45°, apex (0,1.2,0) → mirrored origin (0,0.1,0),
    // axis (0,−1,0), same r0/ha.
    let fd = conv.extract_face_data(59607).expect("face #59607 extracts");
    match fd.surface() {
        draper_geometry::Surface::Cone(c) => {
            assert!(
                (c.origin.y - 0.1).abs() < 1e-9,
                "mirrored origin.y = {} (expected 0.1)",
                c.origin.y
            );
            assert!(
                (c.axis.y + 1.0).abs() < 1e-9,
                "mirrored axis.y = {} (expected −1)",
                c.axis.y
            );
            assert!((c.radius - 1.1).abs() < 1e-9, "r0 preserved");
            // Round-trip: a far-nappe contour point now projects onto the
            // POSITIVE-radius sheet and point_at returns it (pre-fix the
            // projection landed behind the apex where radius clamps to 0).
            let p = draper_geometry::Point3d::new(0.0, 0.0, -1.2);
            let (u, v) = c.project_point(&p);
            let r = c.radius + v * c.half_angle.tan();
            assert!(r > 0.9, "mirrored radius = {} (expected 1.2)", r);
            let back = c.point_at(u, v);
            let err = back.distance_to(&p);
            assert!(err < 1e-9, "round-trip error = {}", err);
        }
        other => panic!("flank surface is not a Cone: {:?}", other),
    }

    // Near-nappe bottom chamfer (STEP#59663): origin (0,0.9,0) axis
    // (0,1,0) — MUST be returned unchanged.
    let fd2 = conv.extract_face_data(59663).expect("face #59663 extracts");
    match fd2.surface() {
        draper_geometry::Surface::Cone(c) => {
            assert!(
                (c.origin.y - 0.9).abs() < 1e-9,
                "near-nappe chamfer origin.y = {} (expected 0.9, unchanged)",
                c.origin.y
            );
            assert!(
                (c.axis.y - 1.0).abs() < 1e-9,
                "near-nappe chamfer axis.y = {} (expected 1.0, unchanged)",
                c.axis.y
            );
        }
        other => panic!("chamfer surface is not a Cone: {:?}", other),
    }
}

/// 4. The repair covers the whole class: the SHIFT_ROD flank
/// (STEP#10765, cone origin (−30.25,0,0) axis (−1,0,0) r0 1.75,
/// apex (−28.5,0,0)) mirrors to origin (−26.75,0,0), axis (+1,0,0).
#[test]
fn s143_shift_rod_flank_mirrored() {
    let _g = S143_ENV_LOCK.lock().unwrap();
    std::env::remove_var("DRAPPER_CONE_FAR_NAPPE_MIRROR");

    let (step, _pending) = load_step("transmission_top.stp");
    let conv = draper_step::converter::StepConverter::new(&step);
    let fd = conv.extract_face_data(10765).expect("face #10765 extracts");
    match fd.surface() {
        draper_geometry::Surface::Cone(c) => {
            assert!(
                (c.origin.x + 26.75).abs() < 1e-9,
                "SHIFT_ROD mirrored origin.x = {} (expected −26.75)",
                c.origin.x
            );
            assert!(
                (c.axis.x - 1.0).abs() < 1e-9,
                "SHIFT_ROD mirrored axis.x = {} (expected +1)",
                c.axis.x
            );
        }
        other => panic!("SHIFT_ROD flank surface is not a Cone: {:?}", other),
    }
}
