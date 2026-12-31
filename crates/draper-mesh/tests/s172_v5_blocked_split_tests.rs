// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 KernelDev
//! Session-172 regression tests — the v5-BLOCKED planar same-face
//! bornfold carve-out (`seam_bornfold_split` third acceptance layer).
//!
//! The s171 root cause: bad rim-fan blades on PLANAR faces that the v5
//! postweld audit voted BAD (3/3 analytic disagreement) but the
//! never-worsen fixpoint REFUSED to flip (a rim boundary against the
//! fillet neighbour sits at as-wound <10° — the flip would expose a NEW
//! cross-face census pair). The pair survives as a census-counted
//! same-face WINDING-FLIP bowtie (180° as-wound, SAME directed
//! traversal, tol-level apex heights over a LONG shared edge, SOLID
//! blades). The s100 planar-same-face exclusion hides it forever; the
//! s172 carve-out unwelds it (per-tri flap clone — double plane ply,
//! zero gap).
//!
//! Positive: the carve-out fires exactly on the blocked bowtie, prefers
//! breaking INTRA-plane welds over healthy cross-face seams.
//! Negative: legacy legs (no blocked set / wrong tri), the FOLD-OVER
//! razor anchor signature (opposite traversal — s162-frozen, excluded
//! BY DESIGN), the sub-tol fat anchor, cross-face pairs without record
//! membership, and the master kill-switch.

use draper_geometry::Point3d;
use draper_mesh::{seam_bornfold_split, TriangleMesh};
use std::collections::HashSet;

/// Serializes env-var mutation (cargo test runs threads in-process).
static S172_ENV_LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());

fn v(x: f64, y: f64, z: f64) -> Point3d {
    Point3d { x, y, z }
}

fn build(verts: Vec<Point3d>, tris: Vec<[u32; 3]>, fids: Vec<u64>) -> TriangleMesh {
    let mut m = TriangleMesh::from_data(verts, tris);
    m.triangle_face_ids = Some(fids);
    m
}

fn planar(fids: &[u64]) -> HashSet<u64> {
    fids.iter().copied().collect()
}

fn blocked_set(idxs: &[usize]) -> HashSet<usize> {
    idxs.iter().copied().collect()
}

/// The measured s171 bowtie signature, minimal form:
///   v0=(0,0,0) — v1=(1,0,0)   the shared rim edge (LONG, len 1.0)
///   t_good = [0,1,2], v2=(0.5,+0.015,0)  → normal +z (forward plane)
///   t_bad  = [0,1,3], v3=(0.5,-0.015,0)  → SAME directed edge v0→v1,
///                                          apex on the opposite side →
///                                          normal −z (analytically BAD)
/// res_tol = 0.01: the fat anchor passes (h=0.015 ≥ 0.998·tol) while
/// BOTH legacy fold proofs fail by construction — the solid-apex branch
/// (0.015 < 0.02·edge_len) and the ear signature (thickness
/// 2·0.0075/0.5002 = 0.03 ≥ tol on a solid blade). Only the s172
/// carve-out proof (same_trav + the analytic vote) can accept it.
fn bowtie_mesh() -> TriangleMesh {
    build(
        vec![v(0.0, 0.0, 0.0), v(1.0, 0.0, 0.0), v(0.5, 0.015, 0.0), v(0.5, -0.015, 0.0)],
        vec![[0, 1, 2], [0, 1, 3]],
        vec![1, 1],
    )
}

fn edge_owners(mesh: &TriangleMesh, a: u32, b: u32) -> usize {
    let k = if a < b { (a, b) } else { (b, a) };
    let mut c = 0;
    for t in &mesh.triangles {
        for (x, y) in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
            let kk = if x < y { (x, y) } else { (y, x) };
            if kk == k {
                c += 1;
            }
        }
    }
    c
}

// ── 1. THE CARVE-OUT FIRES on the blocked bowtie ─────────────────────
#[test]
fn s172_blocked_bowtie_splits() {
    let _g = S172_ENV_LOCK.lock().unwrap();
    std::env::remove_var("DRAPPER_SEAM_FOLD_SPLIT");
    let mut mesh = bowtie_mesh();
    // Make the BAD blade the smaller-area flap (the production shape):
    // v3 at h=0.010 < v2 at h=0.015 — the fat anchor still passes
    // (max h = 0.015 ≥ 0.998·res_tol).
    mesh.vertices[3].y = -0.010;
    let mut m = mesh.clone();
    let n_tris_before = m.triangles.len();
    let n_verts_before = m.vertices.len();
    let blocked = blocked_set(&[1]); // t_bad
    let n = seam_bornfold_split(
        &mut m, 0.01, &[], &planar(&[1]), 1e-9, Some(&blocked),
    );
    assert_eq!(n, 1, "the blocked bowtie must be split");
    assert_eq!(m.triangles.len(), n_tris_before, "no triangle added/removed");
    assert_eq!(m.vertices.len(), n_verts_before + 1, "one cloned vertex");
    // The pair edge (0,1) is no longer shared.
    assert_eq!(edge_owners(&m, 0, 1), 1, "fold edge unwelded");
    // Winding untouched: no swap(1,2). The good blade keeps its exact
    // indices; the bad flap keeps its cyclic order with ONE vert
    // replaced by the clone (v0 — the legacy (collateral, index)
    // tiebreak: both non-fold edges are single-owner).
    assert_eq!(m.triangles[0], [0, 1, 2], "good blade winding untouched");
    assert_eq!(
        m.triangles[1],
        [n_verts_before as u32, 1, 3],
        "bad flap remapped in place, cyclic order preserved"
    );
}

// ── 2. LEGACY BIT-EXACT: no blocked set → the planar same-face
//    exclusion holds (even with a fabricated record fingerprint —
//    the scan never lists the pair). ─────────────────────────────────
#[test]
fn s172_legacy_leg_excludes_the_pair() {
    let _g = S172_ENV_LOCK.lock().unwrap();
    std::env::remove_var("DRAPPER_SEAM_FOLD_SPLIT");
    let mesh = bowtie_mesh();
    // The fingerprint the pair WOULD have: edge (0,1), apexes (2,3).
    let fp = [0u32, 1, 2, 3];
    for blocked in [None, Some(blocked_set(&[9]))] {
        let mut m = mesh.clone();
        let n = seam_bornfold_split(
            &mut m, 0.01, &[fp], &planar(&[1]), 1e-9, blocked.as_ref(),
        );
        assert_eq!(n, 0, "no split without a blocked side (blocked={:?})", blocked);
        assert_eq!(m.vertices.len(), mesh.vertices.len(), "no clone");
        assert_eq!(edge_owners(&m, 0, 1), 2, "fold edge still shared");
    }
}

// ── 3. THE RAZOR ANCHOR CONTRACT (#10211, s162-frozen): the FOLD-OVER
//    signature (opposite traversal) never takes the carve-out — the
//    proof is same_trav BY DESIGN, even with a blocked side. ─────────
#[test]
fn s172_rejects_the_fold_over_razor_signature() {
    let _g = S172_ENV_LOCK.lock().unwrap();
    std::env::remove_var("DRAPPER_SEAM_FOLD_SPLIT");
    // t_good = [0,1,2] (+z). t_razor = [1,0,3]: walks 1→0 (OPPOSITE
    // traversal) with the apex v3 on the SAME +y side as v2 → normal
    // −z (a folded-over inverted ply, the razor geometry).
    let mesh = build(
        vec![v(0.0, 0.0, 0.0), v(1.0, 0.0, 0.0), v(0.5, 0.5, 0.0), v(0.5, 0.005, 0.0)],
        vec![[0, 1, 2], [1, 0, 3]],
        vec![1, 1],
    );
    let mut m = mesh.clone();
    let blocked = blocked_set(&[1]); // the folded ply IS "blocked"
    let n = seam_bornfold_split(
        &mut m, 0.004, &[], &planar(&[1]), 1e-9, Some(&blocked),
    );
    assert_eq!(n, 0, "opp-trav FOLD-OVER pairs are excluded by design");
    assert_eq!(edge_owners(&m, 0, 1), 2, "the anchor pair stays welded");
}

// ── 4. THE FAT ANCHOR still governs the carve-out class: a sub-tol
//    blocked bowtie is never split (census-aligned never-worsen). ────
#[test]
fn s172_subtol_blocked_bowtie_is_not_split() {
    let _g = S172_ENV_LOCK.lock().unwrap();
    std::env::remove_var("DRAPPER_SEAM_FOLD_SPLIT");
    // h = 0.008 < 0.998·res_tol(0.01) — the pair the census counts
    // SUBTOL: splitting it would be pure collateral.
    let mesh = build(
        vec![v(0.0, 0.0, 0.0), v(1.0, 0.0, 0.0), v(0.5, 0.008, 0.0), v(0.5, -0.008, 0.0)],
        vec![[0, 1, 2], [0, 1, 3]],
        vec![1, 1],
    );
    let mut m = mesh.clone();
    let blocked = blocked_set(&[1]);
    let n = seam_bornfold_split(
        &mut m, 0.01, &[], &planar(&[1]), 1e-9, Some(&blocked),
    );
    assert_eq!(n, 0, "sub-tol blocked pair is not ours to touch");
}

// ── 5. CROSS-FACE blocked pairs stay record-gated (the blocked rule
//    is same-face-planar ONLY). ──────────────────────────────────────
#[test]
fn s172_cross_face_blocked_pair_needs_record() {
    let _g = S172_ENV_LOCK.lock().unwrap();
    std::env::remove_var("DRAPPER_SEAM_FOLD_SPLIT");
    // A cross-face fold: plane fan (fid 1, planar) vs a band blade
    // (fid 2, non-planar in planar_fids terms), opposite traversal,
    // same-side apexes — the classic s100 tangent-strip class, with
    // the plane side analytically BAD (blocked).
    let mesh = build(
        vec![v(0.0, 0.0, 0.0), v(1.0, 0.0, 0.0), v(0.5, -0.5, 0.0), v(0.5, -0.05, 0.0)],
        vec![[0, 1, 2], [3, 1, 0]],
        vec![1, 2],
    );
    let mut m = mesh.clone();
    let blocked = blocked_set(&[0]);
    let n = seam_bornfold_split(
        &mut m, 0.01, &[], &planar(&[1]), 1e-9, Some(&blocked),
    );
    assert_eq!(n, 0, "cross-face pairs are not accepted via the blocked rule");
    // …but the record path still fires with the blocked set present
    // (the third layer must not disturb the s100 layers).
    let rec = [[0u32, 1, 2, 3]]; // edge (0,1), apexes 2/3
    let mut m2 = mesh.clone();
    let n2 = seam_bornfold_split(
        &mut m2, 0.01, &rec, &planar(&[1]), 1e-9, Some(&blocked),
    );
    assert_eq!(n2, 1, "the record-gated cross-face split still fires");
}

// ── 6. THE VERT PENALTY: on a blocked flap with a cross-face weld at
//    one fold-edge vert and an intra-plane weld at the other, the
//    clone breaks the INTRA-plane weld — the healthy cross-face seam
//    survives (the legacy tiebreak picks the smaller index = the
//    cross-face breaker on the measured s171 fans). ──────────────────
#[test]
fn s172_blocked_flap_prefers_intra_plane_weld_break() {
    let _g = S172_ENV_LOCK.lock().unwrap();
    std::env::remove_var("DRAPPER_SEAM_FOLD_SPLIT");
    // f1418-like topology:
    //   t0=[0,1,2] good plane blade (h=0.015, fid 1)
    //   t1=[0,1,3] BAD plane blade (h=0.010 — the smaller flap, fid 1)
    //   t2=[3,1,4] bad partner (fid 1, wound −z: v4 sits BELOW the
    //              v3→v1 line): shares edge (1,3) with t1 — the
    //              INTRA-plane weld at v1 (bad-bad, dihedral 0°)
    //   t3=[0,3,5] fillet "torus" tri (fid 2, out of plane): shares
    //              edge (0,3) with t1 — the CROSS-FACE weld at v0
    // The fold pair is (t0,t1) over edge (0,1); blocked = {1, 2}.
    let mesh = build(
        vec![
            v(0.0, 0.0, 0.0),
            v(1.0, 0.0, 0.0),
            v(0.5, 0.015, 0.0),
            v(0.5, -0.010, 0.0),
            v(0.70, -0.05, 0.0), // t2 apex: below the v3→v1 line → −z
            v(0.25, -0.05, 0.05), // t3 apex: out of plane (the "torus")
        ],
        vec![[0, 1, 2], [0, 1, 3], [3, 1, 4], [0, 3, 5]],
        vec![1, 1, 1, 2],
    );
    let mut m = mesh.clone();
    let blocked = blocked_set(&[1, 2]);
    let n = seam_bornfold_split(
        &mut m, 0.008, &[], &planar(&[1]), 1e-9, Some(&blocked),
    );
    assert_eq!(n, 1, "the blocked bowtie splits");
    // The cross-face weld (0,3) against the fillet tri SURVIVES…
    assert_eq!(
        edge_owners(&m, 0, 3),
        2,
        "the cross-face seam (0,3) must stay welded"
    );
    // …and the intra-plane weld (1,3) is the one broken.
    assert_eq!(
        edge_owners(&m, 1, 3),
        1,
        "the intra-plane weld (1,3) takes the break"
    );
    assert_eq!(edge_owners(&m, 0, 1), 1, "the fold edge is unwelded");
    // The flap was t1 (smaller area): its clone replaced v1 (not v0).
    let t1 = m.triangles[1];
    assert_eq!(
        t1, [0, 6, 3],
        "flap t1 remapped at v1 only (the penalty choice)"
    );
}

// ── 7. MASTER KILL-SWITCH gates the new layer too. ──────────────────
#[test]
fn s172_kill_switch_gates_the_carve_out() {
    let _g = S172_ENV_LOCK.lock().unwrap();
    std::env::set_var("DRAPPER_SEAM_FOLD_SPLIT", "0");
    let mesh = bowtie_mesh();
    let mut m = mesh.clone();
    let blocked = blocked_set(&[1]);
    let n = seam_bornfold_split(
        &mut m, 0.01, &[], &planar(&[1]), 1e-9, Some(&blocked),
    );
    std::env::remove_var("DRAPPER_SEAM_FOLD_SPLIT");
    assert_eq!(n, 0, "DRAPPER_SEAM_FOLD_SPLIT=0 gates every layer");
    assert_eq!(m.vertices.len(), mesh.vertices.len(), "no clone");
}

// ── 9. THE CORNER-SLIVER EXCLUSION: a solid blade bowtied with a
//    sliver apexed at the fold-edge END (the s124 THIN-FACE class;
//    measured s172: 14 such collateral pairs on Vulcan #10203). The
//    sliver's thickness is LARGE (tiny shortest side — the s170
//    lesson-1 echo: thickness cannot discriminate), its apex HEIGHT
//    over the fold line is tol/13 — the h floor rejects it. ────────
#[test]
fn s172_rejects_corner_sliver_side() {
    let _g = S172_ENV_LOCK.lock().unwrap();
    std::env::remove_var("DRAPPER_SEAM_FOLD_SPLIT");
    // The solid bad blade [0,1,2] (apex v2 at h=0.015, normal −z)
    // bowtied with a corner sliver [0,1,3]: apex v3 at h=0.0012 right
    // by the edge END v1 — shortest side 0.0015 → thickness
    // 2·0.0006/0.0015 = 0.8 ≫ res_tol (the ear test passes it
    // through); the h floor must reject.
    let mesh = build(
        vec![
            v(0.0, 0.0, 0.0),
            v(1.0, 0.0, 0.0),
            v(0.5, -0.015, 0.0),  // bad blade apex (h=0.015, −z)
            v(0.99, 0.0012, 0.0), // corner sliver apex (+z, h=0.0012)
        ],
        vec![[0, 1, 2], [0, 1, 3]],
        vec![1, 1],
    );
    let mut m = mesh.clone();
    let blocked = blocked_set(&[0, 1]);
    let n = seam_bornfold_split(
        &mut m, 0.01, &[], &planar(&[1]), 1e-9, Some(&blocked),
    );
    assert_eq!(n, 0, "blade + corner-sliver pairs are collateral");
    assert_eq!(edge_owners(&m, 0, 1), 2, "the pair stays welded");
}

#[test]
fn s172_multi_pair_blocked_fan_fully_unwinds() {
    let _g = S172_ENV_LOCK.lock().unwrap();
    std::env::remove_var("DRAPPER_SEAM_FOLD_SPLIT");
    // Two independent bowties on the same planar face:
    //   pair A over edge (0,1): t0=[0,1,2] good / t1=[0,1,3] bad
    //   pair B over edge (4,5): t2=[4,5,6] good / t3=[4,5,7] bad
    let mesh = build(
        vec![
            v(0.0, 0.0, 0.0), v(1.0, 0.0, 0.0),
            v(0.5, 0.015, 0.0), v(0.5, -0.015, 0.0),
            v(2.0, 0.0, 0.0), v(3.0, 0.0, 0.0),
            v(2.5, 0.015, 0.0), v(2.5, -0.015, 0.0),
        ],
        vec![[0, 1, 2], [0, 1, 3], [4, 5, 6], [4, 5, 7]],
        vec![1, 1, 1, 1],
    );
    let mut m = mesh.clone();
    let blocked = blocked_set(&[1, 3]);
    let n = seam_bornfold_split(
        &mut m, 0.01, &[], &planar(&[1]), 1e-9, Some(&blocked),
    );
    assert_eq!(n, 2, "both blocked pairs unwind");
    assert_eq!(edge_owners(&m, 0, 1), 1, "pair A edge unwelded");
    assert_eq!(edge_owners(&m, 4, 5), 1, "pair B edge unwelded");
    assert_eq!(m.vertices.len(), mesh.vertices.len() + 2, "two clones");
    assert_eq!(m.triangles.len(), 4, "no triangle added/removed");
}
