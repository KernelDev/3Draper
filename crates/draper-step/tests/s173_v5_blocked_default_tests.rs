// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 KernelDev
//! s173 regression tests — the v5-BLOCKED bornfold carve-out becomes
//! the DEFAULT (the s145 flip pattern applied to the s172 switch).
//!
//! s172 shipped the carve-out opt-in
//! (`DRAPPER_BORNFOLD_V5_BLOCKED_SPLIT=1`, default OFF = the bit-exact
//! s162-line legacy) with the full corpus measured in BOTH legs: only
//! Vulcan moves in the probe path (chronic f1258/f1260 12→10 REAL,
//! #10203 0 REAL under the switch), the razor anchor #10211 keeps
//! 2 REAL/instance in all 4 legs, allfiles 27/0/0 in both legs,
//! determinism 2×679 byte-identical in both legs. s173 flips the
//! DEFAULT ON: unset and `=1` = the carve-out fires; `=0` = the
//! bit-exact legacy (the committed s172 OFF baselines reproduce
//! under it).
//!
//! Measured target (drill_top.stp — the lightest corpus file with
//! accepted blocked-set splits): BREP#47598 exports 563 blocked
//! vote-BAD tris on the shipped pass (its pass-1 audit listed 5082),
//! and the s172 acceptance layers (same-face PLANAR + same_trav +
//! the h-floor + the ear/corner-sliver exclusions) admit exactly 2
//! bowtie pairs — the unwelds cost +8 bnd (2 × 4: the fold edge and
//! the clone's broken weld each go shared → boundary ×2) at an
//! IDENTICAL triangle count.
//!
//! Tests:
//! 1. Default (unset): the 2 blocked bowties unwind — bnd 312
//!    (= legacy 304 + 8), tris bit-identical 38776.
//! 2. Opt-out (=0): bit-exact legacy — bnd 304, tris 38776.
//! 3. Negative control: BREP#62542 (the drill census-REAL holder of
//!    the default leg) exports a 632-tri blocked set but NONE of its
//!    pairs passes the acceptance layers — identical in both legs
//!    (39596 tris / 316 bnd): a blocked set alone never splits.

use draper_step::{
    parse_step, step_structure_lazy, OwnedStepConversionContext, StepFile,
};
use std::collections::HashMap;
use std::sync::Mutex;

/// Serializes env-var mutation (the s144 ENV_LOCK pattern; cargo test
/// runs test threads in-process — the s165 lesson: every file-mutant
/// reader holds the shared lock).
static S173_ENV_LOCK: Mutex<()> = Mutex::new(());

fn load_step(file: &str) -> (StepFile, Vec<draper_step::PendingBrepInstance>) {
    let candidates = [format!("test/{}", file), format!("../../test/{}", file)];
    let path = candidates
        .iter()
        .find(|p| std::path::Path::new(p).exists())
        .unwrap_or_else(|| panic!("test file not found: {}", file));
    let content = std::fs::read_to_string(path).unwrap();
    let step = parse_step(&content).unwrap();
    let (_tree, pending) = step_structure_lazy(&step);
    (step, pending)
}

/// The CORPUS path (the s155_brep_census mirror of all_files_test):
/// `OwnedStepConversionContext::new` = LOD 1.0 + adaptive_lod — the
/// configuration whose per-BREP baselines the s173 corpus re-fixation
/// freezes. (The borrowed `StepConversionContext::new` runs
/// non-adaptive default params and emits 52039 tris on this BREP —
/// a different pipeline, not the shipped one.)
fn brep_instance(file: &str, brep_id: i64) -> draper_step::DetailedMeshInstance {
    let (step, pending) = load_step(file);
    let p = pending
        .iter()
        .find(|p| p.brep_id == brep_id)
        .unwrap_or_else(|| panic!("BREP #{} not found in {}", brep_id, file));
    let mut ctx = OwnedStepConversionContext::new(step);
    ctx.triangulate_pending(p)
        .unwrap_or_else(|| panic!("BREP #{} failed to triangulate", brep_id))
}

/// Edge census: (boundary edges, total distinct edges) — the
/// all_files_test metric (vertex-index based).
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
    let bnd = edge_count.values().filter(|c| **c == 1).count();
    (bnd, edge_count.len())
}

// ── 1. DEFAULT (unset) — the s173 flip: the blocked bowties unwind ──
#[test]
fn s173_default_unwinds_the_blocked_bowties() {
    let _g = S173_ENV_LOCK.lock().unwrap();
    std::env::remove_var("DRAPPER_BORNFOLD_V5_BLOCKED_SPLIT");

    let inst = brep_instance("drill_top.stp", 47598);

    // Triangle count is INVARIANT under the carve-out (the split is a
    // per-tri flap clone: vertices only, no triangle is added/removed).
    assert_eq!(
        inst.mesh.triangle_count(),
        38776,
        "tris must be bit-identical to the legacy leg"
    );

    // The 2 accepted blocked bowties cost +8 bnd (2 × 4: the fold edge
    // and the clone's broken weld each go shared → boundary ×2).
    let (bnd, total) = count_edges(&inst.mesh);
    assert_eq!(
        bnd, 312,
        "default leg bnd (of {} edges) = legacy 304 + 8",
        total
    );
}

// ── 2. OPT-OUT (=0) — the bit-exact s172-legacy line ────────────────
#[test]
fn s173_optout_keeps_legacy_bit_exact() {
    let _g = S173_ENV_LOCK.lock().unwrap();
    std::env::set_var("DRAPPER_BORNFOLD_V5_BLOCKED_SPLIT", "0");

    let inst = brep_instance("drill_top.stp", 47598);
    std::env::remove_var("DRAPPER_BORNFOLD_V5_BLOCKED_SPLIT");

    assert_eq!(inst.mesh.triangle_count(), 38776, "legacy leg tris");
    let (bnd, total) = count_edges(&inst.mesh);
    assert_eq!(
        bnd, 304,
        "opt-out leg keeps the committed s172 OFF baseline (of {} edges)",
        total
    );
}

// ── 3. NEGATIVE CONTROL — a blocked set alone never splits ──────────
#[test]
fn s173_blocked_set_without_acceptance_stays_welded() {
    let _g = S173_ENV_LOCK.lock().unwrap();
    // #62542 exports 632 blocked vote-BAD tris (the pass-1 audit) —
    // none of its pairs passes the acceptance layers; the legs are
    // identical. This is also the drill census-REAL holder of the
    // default leg: the carve-out must NOT touch what it cannot prove.
    std::env::remove_var("DRAPPER_BORNFOLD_V5_BLOCKED_SPLIT");
    let on = brep_instance("drill_top.stp", 62542);
    std::env::set_var("DRAPPER_BORNFOLD_V5_BLOCKED_SPLIT", "0");
    let off = brep_instance("drill_top.stp", 62542);
    std::env::remove_var("DRAPPER_BORNFOLD_V5_BLOCKED_SPLIT");

    assert_eq!(
        on.mesh.triangle_count(),
        off.mesh.triangle_count(),
        "tris both legs"
    );
    assert_eq!(on.mesh.triangle_count(), 39596, "measured #62542 tris");
    let (bnd_on, total_on) = count_edges(&on.mesh);
    let (bnd_off, _) = count_edges(&off.mesh);
    assert_eq!(bnd_on, bnd_off, "the unaccepted blocked set never splits");
    assert_eq!(bnd_on, 316, "both legs keep the measured 316 (of {})", total_on);
}
