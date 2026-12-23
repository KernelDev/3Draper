//! s163: FILE-CLASS bait arbitration — the file-level gate for the s161
//! bait-retry leg (the "файловая нога" candidate of the s161/s162
//! remainders, measured into a design in the s163 session).
//!
//! ## The measured break (s162's LOD-0.50 gate, drill_top.stp)
//!
//! The s161 leg (opt-in `DRAPPER_EDGE_BAIT_RETRY=1`) re-emits a
//! non-watertight BREP at the §1.2 retry's halved params with the bait
//! decimation armed, and accepts the bait on the per-BREP tuple
//! (watertight > fewer defects > fewer tris) conjoined with the s161
//! RESOLUTION GUARD (the accepted mesh's weld ruler `eff_tol` must not
//! be coarser than the replaced mesh's).  At FULL LOD this tuple+guard
//! rejected the collapsed baits of drill's heavy BREPs (#47598:
//! 10727 tris vs picked 38776, defects 1667 vs 448 — the tuple lost;
//! eff_tol 2.61e-2 vs 7.99e-3 — the guard lost).  At LOD 0.50 the SAME
//! collapsed baits WIN both checks: the tuple trades non-manifold for
//! boundary edges (net defects −9..−266 per BREP) and the weld ruler
//! does not escalate beyond the picked's already-coarse ruler.  All
//! five drill BREPs accept baits whose tris ratios are 0.189–0.532 and
//! whose boundary-edge SHARES explode (picked 0.35%/0.88%/0.95% → bait
//! 0.42%/4.37%/4.63% on #1576/#47598/#62542).  The FILE-level boundary
//! share (the corpus classification metric) flips class:
//!
//! ```text
//!   drill LOD50 OFF 1695/104101 = 1.63%  → ok
//!   drill LOD50 ON  1287/ 24084 = 5.34%  → LEAKY   (25/2/0 vs 26/1/0)
//! ```
//!
//! ## Why no per-BREP gate can fix it (measured, s163 п.1)
//!
//! * The bad LOD50 accept ratios (0.189, 0.209, 0.326, 0.467, 0.532)
//!   OVERLAP the legitimate full-LOD accept ratios measured in the s162
//!   probes (#32629 full-LOD accept = 0.300, #10220 = 0.407,
//!   #10203 = 0.421, razor #10211 = 0.554): any tri-ratio floor that
//!   blocks the bad accepts also blocks v3-anchor accepts, and any
//!   floor below 0.300 is a razor-thin magic constant.
//! * A per-BREP boundary-SHARE gate rejects legitimate anchors
//!   (#10220: picked share 39.60% → bait 41.35%; #32629: 4.75% →
//!   9.09%; both accepts stand in the bit-measured v3 state).
//! * A per-BREP bnd-count gate passes four of the five bad LOD50
//!   accepts (their bnd counts IMPROVE; only #62542 grows 410 → 425).
//! * An ONLINE cumulative gate (decide at each accept) rejects the
//!   legitimate #32629 full-LOD accept, because drill's watertight
//!   bulk arrives AFTER the defect-heavy small BREPs (order-dependent
//!   blindness — the #32629 accept is file-healthy only in the FULL
//!   file view).
//!
//! The file share is a RATIO: per-BREP views are additive in numerator
//! and denominator separately and blind to their quotient (the s162
//! lesson-5 blindness, fifth level).  The only sound arbitration point
//! is the COMPLETE file — deferred, with retroactive swap.
//!
//! ## The s163 contract
//!
//! * The leg fires ONLY where its file-level accountability exists: an
//!   open file session (RAII, thread-local — the s161 `BaitRetryGuard`
//!   pattern).  The lazy conversion contexts open one per context; the
//!   parallel path and any unsessioned caller get NO leg (the collapsed
//!   baits they would ship are exactly the measured break).
//! * After all pendings are converted, the caller finalizes:
//!   [`arbitrate`] weighs every distinct BREP by its instance
//!   multiplicity, computes the ON file share (with the accepted baits)
//!   and the OFF counterfactual (every accepted BREP swapped back to
//!   its picked §1.2 result), classifies BOTH with the corpus rule
//!   (WATERTIGHT / ok <5% / leaky <20% / BAD — the `all_files_test`
//!   status rule, mirrored bit-exactly), and if the ON class is WORSE
//!   the accepts are retro-rejected as a GROUP (revert-all: the
//!   minimal deterministic rule — a minimal-subset search would be a
//!   nondeterministic knapsack).  The caller swaps its per-BREP cache
//!   entries to the stored picked alternatives and re-fetches the
//!   affected instances.
//! * Class protection, NOT share protection: a same-class share
//!   regression ships (the measured Spit v3 anchor 3.51% → 3.57% — both
//!   ok — is preserved bit-exactly), an improvement always ships, only
//!   a class FLIP-UP reverts (the measured drill LOD50 1.63% ok →
//!   5.34% leaky reverts to the OFF state bit-exactly).
//! * Kill-switch `DRAPPER_EDGE_BAIT_FILE_GATE=0`: the leg reverts to
//!   the s162 behavior (fires without a session, no arbitration — the
//!   A/B baseline).
//!
//! Integer arithmetic everywhere (u128 accumulators): the arbitration
//! is deterministic — same records, same pendings, same verdict.

use crate::converter::FaceInfo;
use draper_mesh::{check_manifold, TriangleMesh};
use std::cell::RefCell;
use std::collections::{HashMap, HashSet};

/// The corpus classification boundary: boundary-edge share strictly
/// below this is "ok" (mirrors `all_files_test`'s status rule).
pub const BAIT_FILE_OK_PCT: f64 = 5.0;
/// The corpus classification boundary: below this is "leaky", at or
/// above is "BAD".
pub const BAIT_FILE_LEAKY_PCT: f64 = 20.0;

/// The file-level status class (the `all_files_test` rule, mirrored
/// bit-exactly: WATERTIGHT = zero boundary edges; else pct = 100·bnd/edges,
/// ok < 5.0, leaky < 20.0, BAD ≥ 20.0).  Ordered: a strictly higher
/// value is a strictly worse file.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum BaitFileClass {
    /// bnd == 0 — the corpus "WATERTIGHT" status.
    Watertight,
    /// pct < 5.0 — the corpus "ok" status.
    Ok,
    /// 5.0 ≤ pct < 20.0 — the corpus "leaky" status.
    Leaky,
    /// pct ≥ 20.0 — the corpus "BAD" status.
    Bad,
}

/// Classify a file state with the corpus rule (bit-exact mirror of
/// `all_files_test`: `100.0 * bnd as f64 / total as f64`, `bnd == 0`
/// short-circuits to WATERTIGHT).
pub fn bait_file_status_class(bnd: u64, total_edges: u64) -> BaitFileClass {
    if bnd == 0 {
        return BaitFileClass::Watertight;
    }
    if total_edges == 0 {
        // bnd > 0 with no edges cannot happen (a boundary edge IS an
        // edge); treat defensively as the worst class.
        return BaitFileClass::Bad;
    }
    let pct = 100.0 * bnd as f64 / total_edges as f64;
    if pct < BAIT_FILE_OK_PCT {
        BaitFileClass::Ok
    } else if pct < BAIT_FILE_LEAKY_PCT {
        BaitFileClass::Leaky
    } else {
        BaitFileClass::Bad
    }
}

/// The §1.2 picked result stored when the bait leg ACCEPTS — the
/// counterfactual the arbitration may swap back in.
pub struct BaitPickedAlternative {
    /// The picked mesh (BREP-local space) that the bait replaced.
    pub mesh: TriangleMesh,
    /// Its per-face info.
    pub faces: Vec<FaceInfo>,
    /// Its boundary-edge count (from the accept-time report).
    pub bnd: u64,
    /// Its distinct undirected edge count.
    pub edges: u64,
    /// Its effective vertex-resolution ruler (the s107 discipline: the
    /// swapped-back mesh must be judged by its OWN ruler — the
    /// per-BREP eff-tol cache is restored with it).
    pub eff_tol: f64,
}

/// Per-distinct-BREP ledger record: the SHIPPED variant's edge census
/// plus the picked alternative when the leg accepted.
struct BaitBrepRecord {
    shipped_bnd: u64,
    shipped_edges: u64,
    /// `Some` ⇔ the leg ACCEPTED a bait for this BREP.
    picked_alt: Option<BaitPickedAlternative>,
}

/// Interior session state (one per open file session).
struct SessionState {
    /// Attribution id for the un-finalized warning (the ctx's first
    /// BREP or a session label).
    label: &'static str,
    records: HashMap<i64, BaitBrepRecord>,
    finalized: bool,
}

thread_local! {
    /// The open file-session stack (innermost = current).  Sessions are
    /// opened per conversion context (RAII, the `BaitRetryGuard`
    /// pattern) — nesting is supported (the innermost frame records)
    /// and a context drop pops its own frame.
    static SESSIONS: RefCell<Vec<SessionState>> = const { RefCell::new(Vec::new()) };
}

/// RAII file-session guard.  Opened by the conversion contexts (one per
/// file); `Drop` pops the frame and warns when accepts shipped without
/// a finalization (the s161 lesson-4 discipline: accountability may
/// not be silent).
pub struct BaitFileSessionGuard {
    _priv: (),
}

impl BaitFileSessionGuard {
    /// Open a fresh session frame.  `label` attributes the
    /// un-finalized warning.
    pub fn open(label: &'static str) -> Self {
        SESSIONS.with(|s| {
            s.borrow_mut().push(SessionState {
                label,
                records: HashMap::new(),
                finalized: false,
            });
        });
        Self { _priv: () }
    }
}

impl Drop for BaitFileSessionGuard {
    fn drop(&mut self) {
        SESSIONS.with(|s| {
            let mut stack = s.borrow_mut();
            if let Some(state) = stack.pop() {
                let accepts = state
                    .records
                    .values()
                    .filter(|r| r.picked_alt.is_some())
                    .count();
                if accepts > 0 && !state.finalized {
                    log::warn!(
                        "s163: {} bait accept(s) shipped from the {} conversion without finalize_bait_file_arbitration — file-class protection was skipped (call the finalizer after the last pending, or set DRAPPER_EDGE_BAIT_FILE_GATE=0 to arm the unaccountable s162 A/B leg)",
                        accepts,
                        state.label
                    );
                }
            }
        });
    }
}

/// The s163 gate env read (default ON; `0` = the s162 A/B leg — the
/// leg fires without a session AND the finalizers return the
/// keep-everything verdict: the A/B state is UN-arbitrated end to end,
/// bit-identical to the s162 measured behavior).
pub fn file_gate_enabled() -> bool {
    std::env::var("DRAPPER_EDGE_BAIT_FILE_GATE")
        .map(|v| v != "0")
        .unwrap_or(true)
}

/// The killed finalize: marks the innermost session finalized (no drop
/// warning — the user EXPLICITLY armed the unaccountable A/B leg) and
/// returns the keep-everything verdict (empty revert set).
pub fn arbitrate_killed() -> BaitArbitrationOutcome {
    SESSIONS.with(|s| {
        if let Some(state) = s.borrow_mut().last_mut() {
            state.finalized = true;
        }
    });
    log::info!(
        "s163 bait file arbitration: KILLED (DRAPPER_EDGE_BAIT_FILE_GATE=0) — the s162 A/B leg ships un-arbitrated"
    );
    BaitArbitrationOutcome {
        on_bnd: 0,
        on_edges: 0,
        off_bnd: 0,
        off_edges: 0,
        on_class: BaitFileClass::Watertight,
        off_class: BaitFileClass::Watertight,
        reverted: HashSet::new(),
        accepts: 0,
    }
}

/// Whether a live (not-yet-finalized) file session is open on this
/// thread — the leg's arming precondition (the s163 contract: no
/// session, no leg).
pub fn session_is_open() -> bool {
    SESSIONS.with(|s| {
        s.borrow()
            .last()
            .map(|state| !state.finalized)
            .unwrap_or(false)
    })
}

/// Reset the innermost session to a fresh conversion round — pairs the
/// cache-clearing parameter changes
/// (`OwnedStepConversionContext::set_params`) with a clean ledger: the
/// next conversion round records its own accepts and gets its own
/// arbitration verdict (the previous round's verdict has already
/// shipped; its records are stale after the cache clear).
pub fn session_reset() {
    SESSIONS.with(|s| {
        if let Some(state) = s.borrow_mut().last_mut() {
            state.records.clear();
            state.finalized = false;
        }
    });
}

/// Record the SHIPPED variant's edge census for a distinct BREP (the
/// gated conversion wrapper calls this exactly once per conversion).
/// Upsert semantics: an existing picked alternative (recorded by the
/// accept branch, which runs BEFORE the wrapper) is PRESERVED — the
/// shipped census is the bait's, the alternative stays the picked's.
/// No-op without an open session.
pub fn session_record_shipped(brep_id: i64, mesh: &TriangleMesh) {
    let report = check_manifold(mesh);
    session_record_shipped_census(
        brep_id,
        report.boundary_edge_count as u64,
        report.edge_count as u64,
    );
}

/// Census-only variant of [`session_record_shipped`] for callers that
/// already hold the manifold report.
pub fn session_record_shipped_census(brep_id: i64, bnd: u64, edges: u64) {
    SESSIONS.with(|s| {
        if let Some(state) = s.borrow_mut().last_mut() {
            let entry = state.records.entry(brep_id).or_insert(BaitBrepRecord {
                shipped_bnd: 0,
                shipped_edges: 0,
                picked_alt: None,
            });
            entry.shipped_bnd = bnd;
            entry.shipped_edges = edges;
        }
    });
}

/// Record the picked alternative for an ACCEPTED BREP (the leg's accept
/// branch — runs BEFORE the wrapper's shipped-census record; upsert
/// keeps the shipped census, which the wrapper fills right after).
/// Takes ownership: on accept the picked mesh/faces are dead in the
/// converter (the bait ships) — moving avoids the clone.
/// No-op without an open session.
pub fn session_record_accept(
    brep_id: i64,
    picked_mesh: TriangleMesh,
    picked_faces: Vec<FaceInfo>,
    picked_bnd: u64,
    picked_edges: u64,
    picked_eff_tol: f64,
) {
    SESSIONS.with(|s| {
        if let Some(state) = s.borrow_mut().last_mut() {
            let entry = state.records.entry(brep_id).or_insert(BaitBrepRecord {
                shipped_bnd: 0,
                shipped_edges: 0,
                picked_alt: None,
            });
            entry.picked_alt = Some(BaitPickedAlternative {
                mesh: picked_mesh,
                faces: picked_faces,
                bnd: picked_bnd,
                edges: picked_edges,
                eff_tol: picked_eff_tol,
            });
        }
    });
}

/// Instance multiplicity per distinct BREP from a pending list (how
/// many assembly occurrences share the BREP — the file share counts
/// every instance, so the arbitration must weight every record by its
/// multiplicity; missing ids default to 1).
pub fn pending_brep_multiplicities(pendings: &[crate::PendingBrepInstance]) -> HashMap<i64, u64> {
    let mut mults: HashMap<i64, u64> = HashMap::new();
    for p in pendings {
        *mults.entry(p.brep_id).or_insert(0) += 1;
    }
    mults
}

/// The file-class arbitration verdict.
pub struct BaitArbitrationOutcome {
    /// The ON-state file totals (bnd, distinct edges) with the accepted
    /// baits shipping, weighted by instance multiplicity.
    pub on_bnd: u128,
    pub on_edges: u128,
    /// The OFF counterfactual file totals (every accepted BREP swapped
    /// back to its picked §1.2 result).
    pub off_bnd: u128,
    pub off_edges: u128,
    /// The ON-state class (bnd/edges with the baits).
    pub on_class: BaitFileClass,
    /// The OFF-state class (the §1.2-only counterfactual).
    pub off_class: BaitFileClass,
    /// Accepted BREP ids that must be swapped back to their picked
    /// results (empty when the verdict keeps everything — the common
    /// case; ALL accepts on a class flip-up: the revert-all rule).
    pub reverted: HashSet<i64>,
    /// How many accepts shipped (kept + reverted).
    pub accepts: usize,
}

impl BaitArbitrationOutcome {
    /// The ON-state boundary share, percent (0.0 when no edges).
    pub fn on_pct(&self) -> f64 {
        if self.on_edges == 0 {
            0.0
        } else {
            100.0 * self.on_bnd as f64 / self.on_edges as f64
        }
    }

    /// The OFF-counterfactual boundary share, percent.
    pub fn off_pct(&self) -> f64 {
        if self.off_edges == 0 {
            0.0
        } else {
            100.0 * self.off_bnd as f64 / self.off_edges as f64
        }
    }

    /// One info line per arbitration — the observable accountability of
    /// the s163 gate (kept and reverted both log; the corpus A/B legs
    /// read these lines in the logs).
    pub fn log_summary(&self) {
        if self.reverted.is_empty() {
            log::info!(
                "s163 bait file arbitration: ON {:?} ({:.2}%, {}/{} edges) vs OFF {:?} ({:.2}%) — kept {} accept(s)",
                self.on_class,
                self.on_pct(),
                self.on_bnd,
                self.on_edges,
                self.off_class,
                self.off_pct(),
                self.accepts
            );
        } else {
            log::info!(
                "s163 bait file arbitration: ON {:?} ({:.2}%, {}/{} edges) is WORSE than OFF {:?} ({:.2}%) — RETRO-REJECTED {} of {} accept(s) (file-class protection)",
                self.on_class,
                self.on_pct(),
                self.on_bnd,
                self.on_edges,
                self.off_class,
                self.off_pct(),
                self.reverted.len(),
                self.accepts
            );
        }
    }
}

/// Run the file-class arbitration on the innermost open session and
/// mark it finalized.  Deterministic: pure integer accumulation over
/// the recorded census, weighted by `mults` (pending multiplicities).
///
/// Verdict rule (class protection, not share protection):
/// * ON class strictly WORSE than OFF class → revert ALL accepts;
/// * otherwise (equal or better) → keep everything.
///
/// With no open session the verdict is a no-op (reverted empty).
pub fn arbitrate(mults: &HashMap<i64, u64>) -> BaitArbitrationOutcome {
    let mut outcome = BaitArbitrationOutcome {
        on_bnd: 0,
        on_edges: 0,
        off_bnd: 0,
        off_edges: 0,
        on_class: BaitFileClass::Watertight,
        off_class: BaitFileClass::Watertight,
        reverted: HashSet::new(),
        accepts: 0,
    };
    SESSIONS.with(|s| {
        let mut stack = s.borrow_mut();
        let Some(state) = stack.last_mut() else {
            return;
        };
        state.finalized = true;
        let mult = |brep_id: i64| -> u128 {
            mults.get(&brep_id).copied().unwrap_or(1) as u128
        };
        let mut accepted_ids: Vec<i64> = Vec::new();
        for (brep_id, record) in state.records.iter() {
            let m = mult(*brep_id);
            outcome.on_bnd += record.shipped_bnd as u128 * m;
            outcome.on_edges += record.shipped_edges as u128 * m;
            match &record.picked_alt {
                Some(alt) => {
                    outcome.accepts += 1;
                    accepted_ids.push(*brep_id);
                    outcome.off_bnd += alt.bnd as u128 * m;
                    outcome.off_edges += alt.edges as u128 * m;
                }
                None => {
                    // The no-leg counterfactual: the shipped §1.2 result
                    // IS the OFF state for this BREP.
                    outcome.off_bnd += record.shipped_bnd as u128 * m;
                    outcome.off_edges += record.shipped_edges as u128 * m;
                }
            }
        }
        outcome.on_class =
            bait_file_status_class_u128(outcome.on_bnd, outcome.on_edges);
        outcome.off_class =
            bait_file_status_class_u128(outcome.off_bnd, outcome.off_edges);
        if outcome.on_class > outcome.off_class {
            // Class flip-up: the leg made the FILE worse at the corpus
            // granularity — revert ALL accepts (the minimal
            // deterministic rule; a minimal-subset search would be a
            // nondeterministic knapsack).
            outcome.reverted.extend(accepted_ids.iter().copied());
        }
    });
    outcome
}

/// Classify from the u128 accumulators (same rule as
/// [`bait_file_status_class`]; the totals exceed u64 when many
/// instances of large BREPs accumulate — 152-instance transmission at
/// ~600k edges each approaches u64's 1.8e19 only via multiplication
/// by counts, but u128 keeps every intermediate exact).
pub fn bait_file_status_class_u128(bnd: u128, total_edges: u128) -> BaitFileClass {
    if bnd == 0 {
        return BaitFileClass::Watertight;
    }
    if total_edges == 0 {
        return BaitFileClass::Bad;
    }
    let pct = 100.0 * bnd as f64 / total_edges as f64;
    if pct < BAIT_FILE_OK_PCT {
        BaitFileClass::Ok
    } else if pct < BAIT_FILE_LEAKY_PCT {
        BaitFileClass::Leaky
    } else {
        BaitFileClass::Bad
    }
}

/// The cross-thread handoff unit (s164): one drained per-BREP record —
/// the shipped census plus the picked alternative when the leg accepted
/// on a WORKER thread (the parallel path).  Plain owned data (mesh,
/// faces, integers) — `Send` by construction, so a rayon worker can
/// drain its thread-local session and hand the records back to the
/// calling thread, where [`session_merge_records`] upserts them into
/// the context's own session — the one the caller's
/// `finalize_bait_file_arbitration` arbitrates.
///
/// Accountability is preserved END TO END: a worker session is never
/// silently discarded — drain + merge is a MOVE (no clone, no drop);
/// merging without an open receiver session WARNs (never-silent, the
/// s163 lesson-4 discipline).
pub struct BaitSessionRecord {
    /// The SHIPPED variant's boundary-edge census (the bait's, when the
    /// leg accepted).
    pub shipped_bnd: u64,
    /// The shipped variant's distinct undirected edge count.
    pub shipped_edges: u64,
    /// `Some` ⇔ the leg ACCEPTED a bait for this BREP on the worker.
    pub picked_alt: Option<BaitPickedAlternative>,
}

/// Drain the INNERMOST session's records (s164 worker handoff): takes
/// every record out (moves, no clone), marks the session finalized (the
/// records were handed to an accountable merger — the RAII drop must
/// NOT warn), and returns the drained map.  No-op without an open
/// session (empty map).
pub fn session_drain_records() -> HashMap<i64, BaitSessionRecord> {
    let mut out: HashMap<i64, BaitSessionRecord> = HashMap::new();
    SESSIONS.with(|s| {
        let mut stack = s.borrow_mut();
        let Some(state) = stack.last_mut() else {
            return;
        };
        state.finalized = true;
        for (brep_id, record) in std::mem::take(&mut state.records) {
            out.insert(
                brep_id,
                BaitSessionRecord {
                    shipped_bnd: record.shipped_bnd,
                    shipped_edges: record.shipped_edges,
                    picked_alt: record.picked_alt,
                },
            );
        }
    });
    out
}

/// Merge drained worker records into the INNERMOST session of the
/// calling thread (s164: the conversion context's own session — the
/// one the caller's finalizer arbitrates).  Upsert semantics per
/// distinct BREP:
/// * an incoming record with a picked alternative (a worker ACCEPT)
///   overwrites both the census and the alternative — the newest
///   conversion wins;
/// * an incoming no-accept record refreshes the shipped census but
///   PRESERVES an existing picked alternative — never silently lose an
///   accept's accountability.
///
/// Returns how many records landed in an open session.  Warns when
/// records are dropped (no open session, or the innermost session is
/// already finalized — its verdict has shipped) — the never-silent
/// discipline.
pub fn session_merge_records(records: HashMap<i64, BaitSessionRecord>) -> usize {
    let n = records.len();
    if n == 0 {
        return 0;
    }
    let accepts = records.values().filter(|r| r.picked_alt.is_some()).count();
    let mut merged = 0usize;
    SESSIONS.with(|s| {
        let mut stack = s.borrow_mut();
        let Some(state) = stack.last_mut() else {
            return;
        };
        if state.finalized {
            log::warn!(
                "s164: {} drained worker record(s) ({} accept(s)) merged into a FINALIZED bait session — the file verdict already shipped; the late records were recorded but the shipped verdict stands",
                n,
                accepts
            );
        }
        for (brep_id, rec) in records {
            let entry = state.records.entry(brep_id).or_insert(BaitBrepRecord {
                shipped_bnd: 0,
                shipped_edges: 0,
                picked_alt: None,
            });
            entry.shipped_bnd = rec.shipped_bnd;
            entry.shipped_edges = rec.shipped_edges;
            if rec.picked_alt.is_some() {
                entry.picked_alt = rec.picked_alt;
            }
            merged += 1;
        }
    });
    if merged < n {
        log::warn!(
            "s164: {} drained worker record(s) ({} accept(s)) had NO open bait session to merge into — the accepts shipped without file-class accountability (open the session before the conversion, or set DRAPPER_EDGE_BAIT_FILE_GATE=0 for the unaccountable s162 A/B leg)",
            n - merged,
            accepts
        );
    }
    merged
}

/// Instance multiplicity per distinct BREP from a shipped instance list
/// (s164 whole-file twin of [`pending_brep_multiplicities`]): the
/// whole-file APIs walk the assembly tree and produce one result row
/// per occurrence — the ROWS are the pendings-equivalent for the
/// arbitration weights (missing ids default to 1 inside `arbitrate`).
pub fn instance_brep_multiplicities(brep_ids: &[i64]) -> HashMap<i64, u64> {
    let mut mults: HashMap<i64, u64> = HashMap::new();
    for id in brep_ids {
        *mults.entry(*id).or_insert(0) += 1;
    }
    mults
}

/// Take (drain) the picked alternatives for the reverted BREP set —
/// the caller swaps its per-BREP cache entries with them and re-fetches
/// the affected instances.  No-op without an open session (the
/// alternatives stay recorded; a second finalization is idempotent
/// because `arbitrate` marks the session finalized).
pub fn session_take_picked_alternatives(
    reverted: &HashSet<i64>,
) -> HashMap<i64, BaitPickedAlternative> {
    let mut out: HashMap<i64, BaitPickedAlternative> = HashMap::new();
    SESSIONS.with(|s| {
        let mut stack = s.borrow_mut();
        let Some(state) = stack.last_mut() else {
            return;
        };
        for (brep_id, record) in state.records.iter_mut() {
            if reverted.contains(brep_id) {
                if let Some(alt) = record.picked_alt.take() {
                    // The record's shipped census is now the SWAPPED-BACK
                    // picked result: re-point it so a re-arbitration (a
                    // second finalization) evaluates the post-swap state.
                    record.shipped_bnd = alt.bnd;
                    record.shipped_edges = alt.edges;
                    record.picked_alt = None;
                    out.insert(*brep_id, alt);
                }
            }
        }
    });
    out
}
