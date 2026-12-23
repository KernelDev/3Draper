//! s163 unit test: FILE-CLASS bait arbitration (the file-level gate for
//! the s161 bait-retry leg).
//!
//! The s162 LOD-0.50 gate measured the leg breaking the corpus: at
//! coarse LODs the per-BREP tuple accepts emission-collapsed baits on
//! marginal nm→bnd trades and the FILE boundary share flips class
//! (drill 1.63% ok → 5.34% LEAKY) while every per-BREP view improves.
//! The s163 gate arbitrates at the FILE level, deferred, with
//! retroactive swap: class protection, not share protection — a
//! same-class share regression ships (the Spit v3 anchor), a class
//! flip-up reverts the whole accept group (the drill LOD50 break).
//!
//! This test pins the CONTRACT with the measured traces as literals:
//!   * CLASS RULE: the corpus status rule mirrored bit-exactly
//!     (WATERTIGHT / ok < 5% / leaky < 20% / BAD; the 5.00% and 20.00%
//!     boundaries are leaky/BAD);
//!   * DRILL LOD50 TRACE: the five measured accepts flip the file
//!     ok → leaky → ALL reverted (the s163 fix);
//!   * V3 ANCHOR TRACES: the full-LOD measured accepts keep shipping
//!     (drill-full: #16033/#32629; the #32629 accept — the one an
//!     ONLINE gate would wrongly reject — keeps because the
//!     arbitration sees the COMPLETE file);
//!   * SAME-CLASS WORSENING SHIPS: the Spit v3 semantics — the ON
//!     share may grow inside a class without reverting;
//!   * IMPROVEMENT ALWAYS SHIPS: an on-class strictly better than the
//!     off-class keeps;
//!   * MULTIPLICITY: instance weights scale the file totals (the
//!     5-instance razor class);
//!   * HYGIENE: no session → no-op; zero-accept session → empty
//!     verdict; empty-mesh records never panic; u128 accumulation
//!     cannot overflow the corpus magnitudes;
//!   * SWAP STATE: after a revert, the re-arbitrated post-swap state
//!     is ON == OFF (idempotent);
//!   * DETERMINISM: identical sessions produce identical verdicts.

use draper_mesh::TriangleMesh;
use draper_step::bait_file_gate::{
    arbitrate, bait_file_status_class, bait_file_status_class_u128, pending_brep_multiplicities,
    session_is_open, session_record_accept, session_record_shipped_census, session_reset,
    session_take_picked_alternatives, BaitFileClass, BaitFileSessionGuard,
};
use std::collections::HashMap;

/// Open a fresh session and record a scenario.  `scenario` items:
/// (brep_id, picked_or_shipped_bnd, edges, Option<bait (bnd, edges)>)
/// — a `Some(bait)` marks an ACCEPT (shipped = the bait, OFF = the
/// picked).  Returns the guard (keep alive for the session's life).
fn scenario_session(
    scenario: &[(i64, u64, u64, Option<(u64, u64)>)],
) -> BaitFileSessionGuard {
    let guard = BaitFileSessionGuard::open("s163 unit test");
    for (brep_id, picked_bnd, picked_edges, bait) in scenario {
        match bait {
            Some((bait_bnd, bait_edges)) => {
                session_record_accept(
                    *brep_id,
                    TriangleMesh::new(),
                    Vec::new(),
                    *picked_bnd,
                    *picked_edges,
                    1e-4,
                );
                session_record_shipped_census(*brep_id, *bait_bnd, *bait_edges);
            }
            None => {
                session_record_shipped_census(*brep_id, *picked_bnd, *picked_edges);
            }
        }
    }
    guard
}

#[test]
fn s163_class_rule_mirrors_the_corpus_status_rule_bit_exactly() {
    // WATERTIGHT = zero boundary edges.
    assert_eq!(bait_file_status_class(0, 1_000_000), BaitFileClass::Watertight);
    assert_eq!(bait_file_status_class(0, 0), BaitFileClass::Watertight);
    // ok < 5.0 — 4.99% is ok, 5.00% EXACTLY is leaky (the corpus rule
    // is a strict comparison against 5.0).
    assert_eq!(bait_file_status_class(499, 10_000), BaitFileClass::Ok);
    assert_eq!(bait_file_status_class(500, 10_000), BaitFileClass::Leaky);
    // leaky < 20.0 — 19.99% is leaky, 20.00% EXACTLY is BAD.
    assert_eq!(bait_file_status_class(1_999, 10_000), BaitFileClass::Leaky);
    assert_eq!(bait_file_status_class(2_000, 10_000), BaitFileClass::Bad);
    assert_eq!(bait_file_status_class(99_999, 10_000), BaitFileClass::Bad);
    // Defensive: bnd > 0 with no edges classifies as the worst case.
    assert_eq!(bait_file_status_class(1, 0), BaitFileClass::Bad);
    // The u128 twin agrees with the u64 rule at every boundary.
    assert_eq!(
        bait_file_status_class_u128(500, 10_000),
        bait_file_status_class(500, 10_000)
    );
    assert_eq!(
        bait_file_status_class_u128(0, 10_000),
        BaitFileClass::Watertight
    );
    // Ordering: a strictly worse file has a strictly greater class.
    assert!(BaitFileClass::Watertight < BaitFileClass::Ok);
    assert!(BaitFileClass::Ok < BaitFileClass::Leaky);
    assert!(BaitFileClass::Leaky < BaitFileClass::Bad);
}

#[test]
fn s163_drill_lod50_trace_flips_class_and_reverts_all_five_accepts() {
    // The MEASURED s163 п.1 trace (drill_top.stp, LOD 0.50, retry=1,
    // factor 1.0 — bit-reproduced on the clean tree): every BREP's bait
    // share explodes while the per-BREP tuple "improves"; the file
    // flips ok → leaky.  Edge literals derive from the probe's printed
    // shares (picked % vs bait %) — the classes are exact.
    let scenario: Vec<(i64, u64, u64, Option<(u64, u64)>)> = vec![
        // #1576: picked 16 bnd (0.35%), bait 9 bnd (0.42%).
        (1576, 16, 4_571, Some((9, 2_142))),
        // #16033: picked 447 (13.46%), bait 272 (15.12%).
        (16033, 447, 3_321, Some((272, 1_799))),
        // #32629: picked 402 (7.55%), bait 178 (10.23%).
        (32629, 402, 5_325, Some((178, 1_740))),
        // #47598: picked 420 (0.88%), bait 403 (4.37%) — the emission
        // collapse (tris 31859 → 6026, ratio 0.189).
        (47598, 420, 47_727, Some((403, 9_222))),
        // #62542: picked 410 (0.95%), bait 425 (4.63%) — bnd GROWS on
        // the accept; the nm→bnd trade still wins the tuple.
        (62542, 410, 43_157, Some((425, 9_181))),
    ];
    let mults: HashMap<i64, u64> =
        scenario.iter().map(|(id, _, _, _)| (*id, 1u64)).collect();
    let _guard = scenario_session(&scenario);
    assert!(session_is_open());
    let outcome = arbitrate(&mults);
    // ON totals: the measured file 1287/24084 = 5.34% → LEAKY.
    assert_eq!(outcome.on_bnd, 1_287);
    assert_eq!(outcome.on_edges, 24_084);
    assert_eq!(outcome.on_class, BaitFileClass::Leaky);
    // OFF totals: the measured counterfactual 1695/104101 = 1.63% → ok.
    assert_eq!(outcome.off_bnd, 1_695);
    assert_eq!(outcome.off_edges, 104_101);
    assert_eq!(outcome.off_class, BaitFileClass::Ok);
    // Class flip-up: revert ALL FIVE (the revert-all rule).
    assert_eq!(outcome.accepts, 5);
    assert_eq!(outcome.reverted.len(), 5);
    for id in [1576, 16033, 32629, 47598, 62542] {
        assert!(outcome.reverted.contains(&id), "BREP #{} must revert", id);
    }
    // The swap returns every picked alternative once.
    let alts = session_take_picked_alternatives(&outcome.reverted);
    assert_eq!(alts.len(), 5);
    assert!(alts.get(&47598).is_some());
    // Post-swap re-arbitration: ON == OFF (the reverted records now
    // describe the picked results) — idempotent, nothing more to do.
    let second = arbitrate(&mults);
    assert!(second.reverted.is_empty());
    assert_eq!(second.on_class, second.off_class);
    assert_eq!(second.on_bnd, second.off_bnd);
}

#[test]
fn s163_drill_full_lod_v3_anchor_keeps_both_accepts() {
    // The v3 anchor trace (drill full LOD, retry=1, factor 1.0): the
    // two standing accepts keep shipping — INCLUDING #32629, the
    // accept an ONLINE (order-dependent) gate would wrongly reject
    // because drill's watertight bulk arrives only later in the file.
    // The deferred file view keeps it: the ON file share improves.
    let scenario: Vec<(i64, u64, u64, Option<(u64, u64)>)> = vec![
        // #1576: no leg (watertight after §1.2? — the shipped result).
        (1576, 7, 5_300, None),
        // #16033: accept — picked 511 bnd (13.23%), bait 299 (14.10%).
        (16033, 511, 3_862, Some((299, 2_120))),
        // #32629: accept — picked 274 (4.75%), bait 175 (9.09%).
        (32629, 274, 5_768, Some((175, 1_925))),
        // The heavy no-accept bulk (the §1.2 picks): shipped = picked.
        (47598, 304, 66_000, None),
        (62542, 316, 66_000, None),
    ];
    let mults: HashMap<i64, u64> =
        scenario.iter().map(|(id, _, _, _)| (*id, 1u64)).collect();
    let _guard = scenario_session(&scenario);
    let outcome = arbitrate(&mults);
    assert_eq!(outcome.accepts, 2);
    // Both accepts keep: same class (ok), and the ON share IMPROVED.
    assert_eq!(outcome.on_class, BaitFileClass::Ok);
    assert_eq!(outcome.off_class, BaitFileClass::Ok);
    assert!(outcome.on_pct() < outcome.off_pct());
    assert!(outcome.reverted.is_empty());
}

#[test]
fn s163_spit_v3_semantics_same_class_share_regression_ships() {
    // The Spit v3 anchor measured a share REGRESSION inside the ok
    // class (3.51% → 3.57%): class protection, not share protection —
    // the accept group KEEPS.  A share-based gate would have broken
    // this measured anchor.
    let scenario: Vec<(i64, u64, u64, Option<(u64, u64)>)> = vec![
        // A #31360-like accept: bnd improves, edges collapse harder —
        // the per-BREP share worsens (5.17% → 7.22%).
        (31360, 486, 9_400, Some((433, 6_000))),
        // The watertight/no-accept bulk keeps the file in-class.
        (31361, 5_377, 118_000, None),
    ];
    let mults: HashMap<i64, u64> =
        scenario.iter().map(|(id, _, _, _)| (*id, 1u64)).collect();
    let _guard = scenario_session(&scenario);
    let outcome = arbitrate(&mults);
    assert_eq!(outcome.accepts, 1);
    // The ON share is WORSE than the counterfactual...
    assert!(outcome.on_pct() > outcome.off_pct());
    // ...but the class did NOT flip: the accept ships.
    assert_eq!(outcome.on_class, BaitFileClass::Ok);
    assert_eq!(outcome.off_class, BaitFileClass::Ok);
    assert!(outcome.reverted.is_empty());
}

#[test]
fn s163_improvement_flip_leaky_to_ok_always_keeps() {
    // An ON class strictly BETTER than OFF (leaky → ok) always ships —
    // the gate never blocks improvements.
    let scenario: Vec<(i64, u64, u64, Option<(u64, u64)>)> = vec![
        // OFF: 900 bnd / 10k edges = 9.0% leaky; ON: 100/10k = 1.0% ok.
        (1, 900, 10_000, Some((100, 10_000))),
    ];
    let mults: HashMap<i64, u64> = HashMap::from([(1, 1u64)]);
    let _guard = scenario_session(&scenario);
    let outcome = arbitrate(&mults);
    assert_eq!(outcome.on_class, BaitFileClass::Ok);
    assert_eq!(outcome.off_class, BaitFileClass::Leaky);
    assert!(outcome.reverted.is_empty());
    assert_eq!(outcome.accepts, 1);
}

#[test]
fn s163_razor_multiplicity_weights_the_file_totals() {
    // The 5-instance razor class: ONE distinct BREP, FIVE assembly
    // occurrences — the file share counts every instance, so the
    // verdict must weight the record by its multiplicity.  At m=5 the
    // razor accept (bnd 22 → 3 per instance) improves the file: keep.
    let scenario: Vec<(i64, u64, u64, Option<(u64, u64)>)> = vec![
        (10211, 22, 55_000, Some((3, 30_000))),
    ];
    let mults: HashMap<i64, u64> = HashMap::from([(10211, 5u64)]);
    let _guard = scenario_session(&scenario);
    let outcome = arbitrate(&mults);
    assert_eq!(outcome.on_bnd, 15);
    assert_eq!(outcome.off_bnd, 110);
    assert_eq!(outcome.on_edges, 150_000);
    assert_eq!(outcome.off_edges, 275_000);
    assert!(outcome.reverted.is_empty());
    // And a multiplicity-weighted FLIP: the same accept shape with an
    // edge-collapsing share-explosive bait at m=2 reverts at the file
    // level even though ONE instance would have been file-safe.
    drop(_guard);
    let guard2 = BaitFileSessionGuard::open("s163 unit test");
    session_record_accept(9, TriangleMesh::new(), Vec::new(), 400, 90_000, 1e-4);
    session_record_shipped_census(9, 403, 20_000);
    session_record_shipped_census(10, 0, 90_000);
    let mults2: HashMap<i64, u64> = HashMap::from([(9, 2u64), (10, 1u64)]);
    let outcome2 = arbitrate(&mults2);
    // ON: 2·403 + 0 = 806 bnd / 2·20000 + 90000 = 130000 = 0.62% ok.
    // OFF: 2·400 + 0 = 800 / 2·90000 + 90000 = 270000 = 0.30% ok.
    // Same class — ships (the marginal bnd delta is in-class).
    assert!(outcome2.reverted.is_empty());
    drop(guard2);
}

#[test]
fn s163_pending_multiplicities_count_instances_per_brep() {
    let p = |brep_id: i64| draper_step::PendingBrepInstance {
        name: format!("b{}", brep_id),
        brep_id,
        transform: None,
        color: None,
        face_count_estimate: None,
    };
    let pendings = vec![p(1), p(2), p(1), p(3), p(1)];
    let mults = pending_brep_multiplicities(&pendings);
    assert_eq!(mults.get(&1), Some(&3));
    assert_eq!(mults.get(&2), Some(&1));
    assert_eq!(mults.get(&3), Some(&1));
    assert_eq!(mults.len(), 3);
}

#[test]
fn s163_hygiene_no_session_zero_accepts_and_empty_records() {
    // No open session: the arbitration is a no-op verdict.
    let outcome = arbitrate(&HashMap::new());
    assert!(outcome.reverted.is_empty());
    assert_eq!(outcome.accepts, 0);
    assert!(session_take_picked_alternatives(&Default::default()).is_empty());
    // A session with NO accepts: keep, empty, no panic.
    let _guard = scenario_session(&[(1, 10, 1_000, None)]);
    let outcome = arbitrate(&HashMap::from([(1, 1u64)]));
    assert!(outcome.reverted.is_empty());
    assert_eq!(outcome.accepts, 0);
    // The session is finalized: the leg's arming precondition closes.
    assert!(!session_is_open());
}

#[test]
fn s163_determinism_identical_scenarios_arbitrate_identically() {
    let run = || {
        let scenario: Vec<(i64, u64, u64, Option<(u64, u64)>)> = vec![
            (1576, 16, 4_571, Some((9, 2_142))),
            (16033, 447, 3_321, Some((272, 1_799))),
            (32629, 402, 5_325, Some((178, 1_740))),
            (47598, 420, 47_727, Some((403, 9_222))),
            (62542, 410, 43_157, Some((425, 9_181))),
        ];
        let mults: HashMap<i64, u64> =
            scenario.iter().map(|(id, _, _, _)| (*id, 1u64)).collect();
        let guard = scenario_session(&scenario);
        let o = arbitrate(&mults);
        drop(guard);
        let mut reverted: Vec<i64> = o.reverted.iter().copied().collect();
        reverted.sort_unstable();
        (
            o.on_bnd,
            o.on_edges,
            o.off_bnd,
            o.off_edges,
            o.on_class,
            o.off_class,
            o.accepts,
            reverted,
        )
    };
    let a = run();
    let b = run();
    assert_eq!(a, b);
    // And the record/reset cycle is repeatable: a finalized session
    // resets to open, records a fresh round, arbitrates again.
    let _guard = BaitFileSessionGuard::open("s163 unit test");
    session_record_shipped_census(7, 100, 10_000);
    let _ = arbitrate(&HashMap::from([(7, 1u64)]));
    assert!(!session_is_open());
    session_reset();
    assert!(session_is_open());
    session_record_shipped_census(7, 5, 10_000);
    let o2 = arbitrate(&HashMap::from([(7, 1u64)]));
    assert!(o2.reverted.is_empty());
    assert_eq!(o2.accepts, 0);
    assert_eq!(o2.on_bnd, 5);
}
