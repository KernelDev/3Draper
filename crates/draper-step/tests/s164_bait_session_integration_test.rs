//! s164 unit test: the SESSION-INTEGRATION contract (the s163
//! remainder-1) — the bait leg's file-class accountability extended to
//! the whole-file APIs and the PARALLEL path.
//!
//! The s163 gate made the leg a PRIVILEGE OF ACCOUNTABILITY: it fires
//! only where an open file session exists.  Three surfaces had none:
//! `StepConverter::convert_instances` / `convert_detailed_instances`
//! (whole-file) and `triangulate_breps_parallel`'s rayon workers
//! (thread-local sessions do not cross threads).  The s164 integration:
//! the whole-file surfaces open their own session and RE-WALK on a
//! retro-reject; the parallel workers open per-thread sessions, DRAIN
//! them, and the calling thread MERGES the records into its own session
//! — the one the caller's `finalize_bait_file_arbitration` arbitrates.
//!
//! This test pins the NEW handoff contract with the measured s163 drill
//! LOD50 trace as literals (the 5-accept ok→leaky flip):
//!   * WORKER HANDOFF: records recorded + drained on a SPAWNED thread,
//!     sent over a channel, merged on the "main" thread — the verdict
//!     is bit-identical to the natively-recorded one (the handoff is
//!     verdict-transparent, Send end to end);
//!   * MERGE SEMANTICS: an accept transfer overwrites; a no-accept
//!     refresh PRESERVES an existing alternative (never silently lose
//!     an accept's accountability);
//!   * HYGIENE: drain finalizes the frame (no drop warning, no
//!     double-count); merging without a receiver session DROPS the
//!     records and reports zero merged (the never-silent guard);
//!     merging into a finalized session LANDS the records (a
//!     re-arbitration sees them) while the shipped verdict stands;
//!   * WHOLE-FILE MULTIPLICITIES: the result-row twin of the pending
//!     multiplicities (the whole-file surfaces weigh their verdicts by
//!     the walked rows).

use draper_mesh::TriangleMesh;
use draper_step::bait_file_gate::{
    arbitrate, instance_brep_multiplicities, session_drain_records, session_is_open,
    session_merge_records, session_record_accept, session_record_shipped_census,
    BaitFileClass, BaitFileSessionGuard, BaitSessionRecord,
};
use std::collections::HashMap;

/// The MEASURED s163 drill LOD50 break trace (bit-reproduced in the
/// s163 unit test — reused as the handoff payload): five accepts whose
/// per-BREP tuples "improve" while the file flips ok → leaky.
/// (brep_id, picked_bnd, picked_edges, bait_bnd, bait_edges).
const DRILL_LOD50_TRACE: [(i64, u64, u64, u64, u64); 5] = [
    (1576, 16, 4_571, 9, 2_142),
    (16033, 447, 3_321, 272, 1_799),
    (32629, 402, 5_325, 178, 1_740),
    (47598, 420, 47_727, 403, 9_222),
    (62542, 410, 43_157, 425, 9_181),
];

/// Multiplicities of the drill trace (one instance per distinct BREP).
fn drill_mults() -> HashMap<i64, u64> {
    DRILL_LOD50_TRACE
        .iter()
        .map(|(id, ..)| (*id, 1u64))
        .collect()
}

/// Record the drill trace into the innermost session (the s163 style:
/// accept first — the shipped-census upsert follows).
fn record_drill_trace() {
    for (brep_id, picked_bnd, picked_edges, bait_bnd, bait_edges) in DRILL_LOD50_TRACE {
        session_record_accept(
            brep_id,
            TriangleMesh::new(),
            Vec::new(),
            picked_bnd,
            picked_edges,
            1e-4,
        );
        session_record_shipped_census(brep_id, bait_bnd, bait_edges);
    }
}

/// One hand-built drained record (the worker handoff unit).
fn record(bnd: u64, edges: u64, alt: Option<(u64, u64)>) -> BaitSessionRecord {
    BaitSessionRecord {
        shipped_bnd: bnd,
        shipped_edges: edges,
        picked_alt: alt.map(|(a_bnd, a_edges)| draper_step::bait_file_gate::BaitPickedAlternative {
            mesh: TriangleMesh::new(),
            faces: Vec::new(),
            bnd: a_bnd,
            edges: a_edges,
            eff_tol: 1e-4,
        }),
    }
}

#[test]
fn s164_worker_handoff_reproduces_the_native_verdict_bit_exactly() {
    // The full cross-thread round trip: a SPAWNED worker thread opens
    // its own session, converts (records the measured trace), DRAINS
    // the frame, and sends the records over a channel; the "main"
    // thread merges them into ITS open session and arbitrates.  The
    // verdict must be BIT-IDENTICAL to a natively-recorded session of
    // the same data — the handoff is verdict-transparent (this is the
    // rayon path's contract: worker threads have no shared state, the
    // records are their entire output side-channel).
    let (tx, rx) = std::sync::mpsc::channel::<HashMap<i64, BaitSessionRecord>>();
    let worker = std::thread::spawn(move || {
        let _worker_session = BaitFileSessionGuard::open("s164 unit worker");
        record_drill_trace();
        // The drain: takes the records, marks the frame finalized (the
        // RAII drop must stay silent — the records were MOVED, not
        // lost).
        let drained = session_drain_records();
        assert_eq!(drained.len(), 5);
        assert!(!session_is_open(), "the drained frame is finalized");
        // A send failure surfaces below: merged == 5 would fail.
        let _ = tx.send(drained);
    });
    // A panicked worker must fail the test, not hang it.
    if worker.join().is_err() {
        panic!("the s164 handoff worker panicked");
    }
    let drained = match rx.recv() {
        Ok(d) => d,
        Err(_) => panic!("the s164 handoff channel closed before the records arrived"),
    };

    // The main thread's session (the conversion context's own).
    let _main_session = BaitFileSessionGuard::open("s164 unit main");
    let merged = session_merge_records(drained);
    assert_eq!(merged, 5, "all five worker records must land");

    // The verdict: the drill LOD50 flip — ON leaky vs OFF ok, revert
    // ALL five (the s163 measured outcome, now through the handoff).
    let outcome = arbitrate(&drill_mults());
    assert_eq!(outcome.accepts, 5);
    assert_eq!(outcome.on_class, BaitFileClass::Leaky);
    assert_eq!(outcome.off_class, BaitFileClass::Ok);
    assert_eq!(outcome.on_bnd, 1_287);
    assert_eq!(outcome.on_edges, 24_084);
    assert_eq!(outcome.off_bnd, 1_695);
    assert_eq!(outcome.off_edges, 104_101);
    assert_eq!(outcome.reverted.len(), 5);

    // Native twin: the identical scenario recorded on THIS thread
    // arbitrates identically (the handoff changed nothing).
    drop(_main_session);
    let _native = BaitFileSessionGuard::open("s164 unit native twin");
    record_drill_trace();
    let native = arbitrate(&drill_mults());
    assert_eq!(native.on_bnd, outcome.on_bnd);
    assert_eq!(native.on_edges, outcome.on_edges);
    assert_eq!(native.off_bnd, outcome.off_bnd);
    assert_eq!(native.off_edges, outcome.off_edges);
    assert_eq!(native.on_class, outcome.on_class);
    assert_eq!(native.off_class, outcome.off_class);
    assert_eq!(native.reverted, outcome.reverted);
}

#[test]
fn s164_merge_none_incoming_preserves_an_existing_accept() {
    // A no-accept incoming record refreshes the shipped census but
    // PRESERVES an existing picked alternative: silently losing an
    // accept's counterfactual would un-account a shipped bait.  The
    // scenario: the main session accepted BREP #7; a worker's None
    // record for #7 (a stale/duplicate census view) must NOT erase the
    // alt — the OFF counterfactual still weighs the alt's numbers.
    let _session = BaitFileSessionGuard::open("s164 merge none");
    session_record_accept(7, TriangleMesh::new(), Vec::new(), 400, 90_000, 1e-4);
    session_record_shipped_census(7, 403, 20_000);
    let incoming: HashMap<i64, BaitSessionRecord> =
        HashMap::from([(7, record(999, 50_000, None))]);
    let merged = session_merge_records(incoming);
    assert_eq!(merged, 1);
    let outcome = arbitrate(&HashMap::from([(7, 1u64)]));
    // The alt survived: the OFF state is the picked (400/90000), not
    // the shipped census of the None record.
    assert_eq!(outcome.accepts, 1);
    assert_eq!(outcome.off_bnd, 400);
    assert_eq!(outcome.off_edges, 90_000);
    // The shipped census WAS refreshed (the newest conversion's view):
    assert_eq!(outcome.on_bnd, 999);
    assert_eq!(outcome.on_edges, 50_000);
}

#[test]
fn s164_merge_accept_incoming_overwrites_the_alternative() {
    // An incoming ACCEPT (Some alt) overwrites both the census and the
    // alternative — the newest conversion wins (by construction each
    // BREP goes to exactly one worker; the overwrite rule makes the
    // merge deterministic under any collision).
    let _session = BaitFileSessionGuard::open("s164 merge accept");
    session_record_shipped_census(9, 100, 10_000);
    let incoming: HashMap<i64, BaitSessionRecord> =
        HashMap::from([(9, record(50, 8_000, Some((200, 12_000))))]);
    let merged = session_merge_records(incoming);
    assert_eq!(merged, 1);
    let outcome = arbitrate(&HashMap::from([(9, 1u64)]));
    assert_eq!(outcome.accepts, 1);
    // ON = the incoming shipped census; OFF = the incoming alt.
    assert_eq!(outcome.on_bnd, 50);
    assert_eq!(outcome.on_edges, 8_000);
    assert_eq!(outcome.off_bnd, 200);
    assert_eq!(outcome.off_edges, 12_000);
}

#[test]
fn s164_merge_without_a_session_drops_every_record_and_reports() {
    // No open receiver session: the drained records have nowhere
    // accountable to land.  The merge DROPS them and returns 0 — the
    // caller-side never-silent guard (the log warns; the return pins
    // that nothing landed).
    let incoming: HashMap<i64, BaitSessionRecord> = HashMap::from([
        (1, record(10, 1_000, Some((20, 2_000)))),
        (2, record(30, 3_000, None)),
    ]);
    let merged = session_merge_records(incoming);
    assert_eq!(merged, 0);
    // And a NO-session drain is an empty map (a worker that never
    // opened one cannot fabricate records).
    assert!(session_drain_records().is_empty());
}

#[test]
fn s164_drain_finalizes_and_a_second_drain_is_empty() {
    // The drain is a MOVE: after it the frame is finalized (no drop
    // warning — the records were handed off) and holds nothing; a
    // second drain returns an empty map; the re-arbitration of the
    // drained frame is the empty no-op verdict.
    let session = BaitFileSessionGuard::open("s164 drain hygiene");
    session_record_shipped_census(3, 5, 1_000);
    assert!(session_is_open());
    let first = session_drain_records();
    assert_eq!(first.len(), 1);
    assert!(!session_is_open());
    assert!(session_drain_records().is_empty());
    let outcome = arbitrate(&HashMap::from([(3, 1u64)]));
    assert_eq!(outcome.accepts, 0);
    assert!(outcome.reverted.is_empty());
    assert_eq!(outcome.on_bnd, 0);
    assert_eq!(outcome.on_edges, 0);
    drop(session);
}

#[test]
fn s164_merge_into_a_finalized_session_lands_the_late_records() {
    // Merging into a FINALIZED session (its verdict already shipped):
    // the late records LAND (a re-arbitration re-evaluates the full
    // post-merge state — idempotent semantics) but the shipped verdict
    // stands; the log warns.  The return counts them.
    let _session = BaitFileSessionGuard::open("s164 late merge");
    session_record_shipped_census(5, 100, 10_000);
    let first = arbitrate(&HashMap::from([(5, 1u64)]));
    assert!(first.reverted.is_empty());
    assert!(!session_is_open());
    let late: HashMap<i64, BaitSessionRecord> =
        HashMap::from([(6, record(50, 5_000, Some((10, 5_000))))]);
    let merged = session_merge_records(late);
    assert_eq!(merged, 1, "the late record lands in the ledger");
    // The re-arbitration (the idempotent second finalize) sees BOTH
    // records now — the post-merge state.
    let second = arbitrate(&HashMap::from([(5, 1u64), (6, 1u64)]));
    assert_eq!(second.accepts, 1);
    assert_eq!(second.on_bnd, 150);
    assert_eq!(second.on_edges, 15_000);
    assert_eq!(second.off_bnd, 110);
    // OFF: 100 + 10 = 110 / 10k + 5k = 15k — same class both ways,
    // nothing to revert.
    assert!(second.reverted.is_empty());
}

#[test]
fn s164_instance_multiplicities_count_the_result_rows() {
    // The whole-file twin of `pending_brep_multiplicities`: the
    // walked result rows ARE the pendings-equivalent (one row per
    // assembly occurrence; the whole-file surfaces weigh their verdict
    // by these counts).  A razor-like 5-occurrence single BREP weighs
    // 5; the rows of unrelated surface fallbacks (id 0) count too.
    let mults = instance_brep_multiplicities(&[10211, 10211, 10211, 10211, 10211, 0]);
    assert_eq!(mults.get(&10211), Some(&5));
    assert_eq!(mults.get(&0), Some(&1));
    assert_eq!(mults.len(), 2);
    assert!(instance_brep_multiplicities(&[]).is_empty());
}
