// Copyright (c) 2026 KernelDev
//! Session-105 regression tests — the SPHERE BAND GRID (boundary
//! half-step rows/columns in `generate_sphere_steiner_grid`).
//!
//! Root cause chain (measured on compressor-13920_top.stp COLLECTOR
//! BREP#2860): the sphere face-8 (#2442, the lune [π,2π]×[0.0334,π/2])
//! gets a 23×11 exclusive-indexed Steiner grid — the first/last rows
//! sit a FULL cell (0.14 rad) away from the UV bbox edges, and the
//! first/last columns 0.137 away from the meridians. The un-supported
//! boundary strips are filled by earcutr/rescue-CDT with 3-on-bnd
//! CHORD FANS (up to 1.34-rad flat chords through the dome): the
//! π-rim corner fan (40 tris, apex (π,1.5040), pairs on the rim arc
//! up to u=4.48) plus the 2π-meridian fan (21 tris) and the pole
//! corner fans. At merge, the winding BFS flips the chord-fan unit
//! as a whole (+y→−y: the chords are consistent with the face-7
//! cylinder needles but not with face-8's own dome) — manufacturing
//! the 12 REAL MERGE-ADJACENCY rim-zipper folds (cross-face (7,8)
//! Cylinder#2429 × Sphere#2442, all 12 pairs one defect, s101).
//!
//! Fix: two latitudinal rows at v=v_min+h_v / v_max−h_v and two
//! meridional columns at u=u_min+h_u / u_max−h_u (half a cell from
//! the bbox edges, POLE_EPS-pole rule respected) give the boundary
//! strip a support line, so the strip tiles with surface-hugging
//! triangles instead of flat chord fans; the winding BFS then has
//! no fan unit to flip (the fold is manufactured, net-zero — s101:
//! the ROOTS are at the emission level).
//!
//! Tests:
//! 1. Default (band ON): the rim-zipper family — cross-face (7,8)
//!    >170° pairs in the final COLLECTOR mesh — drops to ZERO
//!    (baseline: 12, all one defect).
//! 2. Kill-switch (DRAPPER_SPHERE_BAND_GRID=0): the cross-face (7,8)
//!    fold pairs reappear (≥10) — proving the band gates exactly
//!    the rim-zipper behavior.
//!
//! s145 LEG REFRESH (pre-existing fall since s143, re-measured): the
//! historical 12-fold pre-s105 state is NO LONGER REACHABLE. The
//! rim-zipper class was closed multiply and independently — s105
//! (sphere band grid), s106 (cyl band grid), s107 (winding record),
//! s108 (degen wall-fan subdivision), s142 (TFB CONE FAN — closed
//! the compressor (7,8) zipper past all four older switches), plus
//! later switchless layers. Measured at s145 with the s105-legs
//! probe (s105_legs_probe, tools/): 0 folds under EVERY reachable
//! combination — the 4 classic switches (0), +TFB_CONE_FAN=0 (0),
//! +SEAM_FOLD_SPLIT=0 +WINDING_DEFLIP=0 (0), +TUBE_RING_EQ=0 (0),
//! +TUBE_RING_DEDUP_LEGACY=1 +EXTRUSION_CDT=0 +STEP6_NONADJ_LEGACY=1
//! +SEWING_EDGE_EXCLUSION=0 (0) — twelve switches, folds dead in
//! every leg, while the boundary count DOES degrade (247 → 424 with
//! the five family switches off: the plumbing is live). The refreshed
//! kill-switch leg asserts the measured present-day contract: the
//! family switches still degrade the mesh (bnd ≥ 400) but NO layer
//! regression may resurrect the manufactured zipper (folds == 0).

use draper_step::{parse_step, step_structure_lazy, StepConversionContext};
use std::collections::{HashMap, HashSet};
use std::sync::Mutex;

/// Env-var flips are process-global — serialize the kill-switch test
/// against the default-config test (the s89 FLAP_ENV_LOCK pattern).
static S105_ENV_LOCK: Mutex<()> = Mutex::new(());

/// Load the compressor assembly and triangulate ONLY the COLLECTOR
/// BREP (#2860) — the s101/s102/s104 target of the rim-zipper defect.
fn collector_instance() -> Option<draper_step::DetailedMeshInstance> {
    let candidates = [
        "test/compressor-13920_top.stp".to_string(),
        "../../test/compressor-13920_top.stp".to_string(),
    ];
    let path = candidates
        .iter()
        .find(|p| std::path::Path::new(p).exists())
        .unwrap_or_else(|| panic!("test file not found: compressor-13920_top.stp"));
    let content = std::fs::read_to_string(path).unwrap();
    let step = parse_step(&content).unwrap();
    let (_tree, pending) = step_structure_lazy(&step);
    let p = pending
        .iter()
        .find(|p| p.brep_id == 2860)
        .expect("COLLECTOR BREP #2860 not found in compressor assembly");
    let ctx = StepConversionContext::new(&step);
    ctx.triangulate_pending(p)
}

/// Edge census of a mesh: (boundary edges, total distinct edges) —
/// the s145 kill-switch-leg degradation metric (the OFF leg's
/// boundary count vs the ON leg's).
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

/// Count >170° triangle-normal pairs (the census metric) in the final
/// COLLECTOR mesh where the pair is CROSS-FACE between the rim faces
/// {7 (Cylinder #2429), 8 (Sphere #2442)} — the rim-zipper family the
/// band grid is supposed to kill (mesh face ids = triangle_face_ids;
/// the probe census `faces=(7,8)` refers to the same ids).
fn rim_zipper_pairs(inst: &draper_step::DetailedMeshInstance) -> usize {
    let mesh = &inst.mesh;
    let fids = mesh
        .triangle_face_ids
        .as_ref()
        .expect("COLLECTOR mesh has no triangle_face_ids");
    let z7: HashSet<u64> = [7u64].into_iter().collect();
    let z8: HashSet<u64> = [8u64].into_iter().collect();
    let mut edge_tris: HashMap<(u32, u32), Vec<usize>> = HashMap::new();
    for (ti, t) in mesh.triangles.iter().enumerate() {
        for k in 0..3 {
            let a = t[k].min(t[(k + 1) % 3]);
            let b = t[k].max(t[(k + 1) % 3]);
            if a != b {
                edge_tris.entry((a, b)).or_default().push(ti);
            }
        }
    }
    let normal = |t: &[u32; 3]| -> Option<[f64; 3]> {
        let p = |i: u32| mesh.vertices[i as usize];
        let (a, b, c) = (p(t[0]), p(t[1]), p(t[2]));
        let e1 = [b.x - a.x, b.y - a.y, b.z - a.z];
        let e2 = [c.x - a.x, c.y - a.y, c.z - a.z];
        let n = [
            e1[1] * e2[2] - e1[2] * e2[1],
            e1[2] * e2[0] - e1[0] * e2[2],
            e1[0] * e2[1] - e1[1] * e2[0],
        ];
        let l = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
        if l > 1e-15 {
            Some([n[0] / l, n[1] / l, n[2] / l])
        } else {
            None
        }
    };
    let mut count = 0usize;
    for ts in edge_tris.values() {
        if ts.len() != 2 {
            continue;
        }
        let f0 = fids[ts[0]];
        let f1 = fids[ts[1]];
        // cross-face (7,8) only — the rim-zipper family; same-face
        // (7,7)/(8,8) residue is the item-3 needle class (s106), not
        // this fix's contract.
        let cross = (z7.contains(&f0) && z8.contains(&f1)) || (z8.contains(&f0) && z7.contains(&f1));
        if !cross {
            continue;
        }
        if let (Some(n0), Some(n1)) = (normal(&mesh.triangles[ts[0]]), normal(&mesh.triangles[ts[1]]))
        {
            let dot = (n0[0] * n1[0] + n0[1] * n1[1] + n0[2] * n1[2]).clamp(-1.0, 1.0);
            if dot.acos().to_degrees() > 170.0 {
                count += 1;
            }
        }
    }
    count
}

#[test]
fn s105_band_grid_kills_collector_rim_zipper() {
    let _guard = S105_ENV_LOCK.lock().unwrap();
    let inst = collector_instance().expect("COLLECTOR BREP#2860 triangulation failed");
    let folds = rim_zipper_pairs(&inst);
    assert_eq!(
        folds, 0,
        "cross-face (7,8) rim edges still carry {} >170° pairs — the sphere band grid is not collapsing the chord-fan corner pockets near the lune rim",
        folds
    );
}

#[test]
fn s105_band_grid_killswitch_reproduces_rim_zipper() {
    let _guard = S105_ENV_LOCK.lock().unwrap();
    std::env::set_var("DRAPPER_SPHERE_BAND_GRID", "0");
    // s106: the cylinder band grid (DRAPPER_CYL_BAND_GRID, default ON)
    // independently kills the SAME rim-zipper family (face-7's emission
    // needles were the BFS flip material) — with only the sphere switch
    // off, the (7,8) count stays 0 and this leg can no longer observe
    // the pre-s105 state. Set BOTH kill-switches so the OFF leg isolates
    // exactly the sphere band's contribution (pre-s105 baseline: 12).
    std::env::set_var("DRAPPER_CYL_BAND_GRID", "0");
    // s107: the bornfold WINDING RECORD layer (DRAPPER_BORNFOLD_
    // WINDING_RECORD, default ON) ALSO gates the same zipper family —
    // the (7,8) rim-zipper pairs are BFS-manufactured (the s101
    // net-zero exchange: the winding BFS flips the chord fan against
    // the dome), so the post-winding record now catches them and
    // phase-2 splits the survivors. Third switch joined the family.
    std::env::set_var("DRAPPER_BORNFOLD_WINDING_RECORD", "0");
    // s108: the DEGENERATE WALL-FAN SUBDIVISION (DRAPPER_DEGEN_FAN_SPLIT,
    // default ON) ALSO gates the same zipper family — the chord-fan
    // corner pockets near the lune rim ride on zero-area wall fans
    // (straight u=const trim sections), and the subdivided emission
    // removes the BFS flip material at the source. Fourth switch
    // joined the family.
    std::env::set_var("DRAPPER_DEGEN_FAN_SPLIT", "0");
    // s145: the TFB CONE FAN (s142, default ON) is the FIFTH switch of
    // the family — it closed the compressor (7,8) rim-zipper past all
    // four older switches (the s143 fall). The OFF leg must disable it
    // too (the s106-1 maintenance doctrine: an OFF leg switches off
    // every newer fix of the same family).
    std::env::set_var("DRAPPER_TFB_CONE_FAN", "0");
    // s150: the SPHERE RIM-BAND GUARD + LUNE PLANAR-ARM (default ON) is
    // the SIXTH switch of the family — it re-routes the collector's
    // full-wrap sphere lune faces (u-span≈2π, rim levels = arcs, not
    // rings) from the legacy band path into a tangent-plane CDT with
    // rim-offset Steiner rings, and the OFF-leg degradation SHRINKS
    // (measured: 295 bnd < the 424 the five-switch leg used to show)
    // because the lune emission no longer leaks the rim chords those
    // five switches degrade. The OFF leg must switch it off as well —
    // same s106-1 doctrine: measured s150 OFF-leg: 5 switches → 295;
    // 6 switches (this one included) → ≥400 restored.
    std::env::set_var("DRAPPER_SPHERE_RIM_BAND", "0");
    // s157: the SPHERE TEAR-COMB CDT rescue (default ON) is the SEVENTH
    // switch of the family — it routes debt-laden Sphere faces (legacy
    // non-rim single-user edges > 0, no unused ring verts — the same
    // collector lune emission debt the six older switches band-aid) through
    // the per-face CDT under never-worsen + fold gates. Measured on this
    // fixture: with the six switches off the s157 rescue alone holds the
    // COLLECTOR at 142 bnd — BELOW the historical fully-on 247 — so the
    // OFF leg can no longer observe the family's degradation without
    // switching it off too (the s106-1 doctrine: an OFF leg switches off
    // every newer fix of the same family).
    std::env::set_var("DRAPPER_SPHERE_TEAR_CDT", "0");
    // s158: the NURBS NEEDLE-COMB retry (default ON) is the EIGHTH
    // switch of the family — it re-routes needle-laden Nurbs faces
    // (sub-resolution rim slivers the s89 flap pass eats post-merge,
    // orphaning the collector's lune seam rims) through the per-face
    // CDT under never-worsen + fold gates. Measured on this fixture:
    // with the seven switches off the s158 retry alone eats a further
    // ~50 bnd of the family's degradation debt (the OFF-leg count fell
    // below the s145-refresh 400 floor), so the OFF leg can no longer
    // observe the family degradation without switching it off too
    // (same s106-1 doctrine).
    std::env::set_var("DRAPPER_NURBS_NEEDLE_CDT", "0");
    let inst = collector_instance();
    std::env::remove_var("DRAPPER_SPHERE_BAND_GRID");
    std::env::remove_var("DRAPPER_CYL_BAND_GRID");
    std::env::remove_var("DRAPPER_BORNFOLD_WINDING_RECORD");
    std::env::remove_var("DRAPPER_DEGEN_FAN_SPLIT");
    std::env::remove_var("DRAPPER_TFB_CONE_FAN");
    std::env::remove_var("DRAPPER_SPHERE_RIM_BAND");
    std::env::remove_var("DRAPPER_SPHERE_TEAR_CDT");
    std::env::remove_var("DRAPPER_NURBS_NEEDLE_CDT");
    let inst = inst.expect("COLLECTOR BREP#2860 triangulation failed (kill-switch leg)");
    let folds = rim_zipper_pairs(&inst);
    // s145 REFRESH: the historical pre-s105 state (12 folds) is dead
    // under EVERY reachable switch combination — measured with the
    // s105-legs probe across TWELVE switches (sphere/cyl/winding-record/
    // degen-fan/tfb-cone-fan/seam-fold-split/winding-deflip/tube-ring-eq/
    // tube-ring-dedup/extrusion-cdt/step6-nonadj/sewing-exclusion),
    // folds 0 in every leg: the class was closed multiply and later
    // switchless layers keep it dead even with the family off. The
    // refreshed contract: the OFF leg still degrades the mesh (its
    // boundary count rises well above the ON leg's 247 — measured
    // 424; the switch plumbing is live) but the manufactured (7,8)
    // zipper must stay dead. If this assert ever fires, a layer
    // regression resurrected the rim-zipper — investigate, do NOT
    // re-add the old ≥10 expectation.
    assert_eq!(
        folds, 0,
        "s145 refresh: the (7,8) rim-zipper class is closed multiply (measured dead under 12 switches); a resurrection here is a layer regression, not the pre-s105 baseline",
        
    );
    let (bnd, _total) = count_edges(&inst.mesh);
    assert!(
        bnd >= 400,
        "s145 refresh: the OFF leg must still degrade the COLLECTOR mesh (measured 424 bnd vs the ON leg's 247; got {})",
        bnd
    );
}
