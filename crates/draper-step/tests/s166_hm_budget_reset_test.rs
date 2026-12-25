//! s166: GLOBAL_STEPS long-lived-process contract — the integration test
//! the s115 remainder item asked for ("two conversions in one process,
//! the second must get the full budget"), plus the s166 finding.
//!
//! MEASURED GAP (s166 budget probe): the s115 reset lived ONLY in
//! `OwnedStepConversionContext::new_with_params` (the viewer path);
//! every whole-file API constructed the borrowed `StepConverter` — no
//! reset. Compressor ×2 in one process: round 2 saw `pool=0` and
//! produced a DIFFERENT mesh (10092/81 fresh vs 9763/84 drained,
//! digests 4f523c7d261fe123 vs c36a04f6f703fe0b) — the s110
//! order-dependence was LIVE on the whole-file surface for a decade of
//! sessions. The fix: the kill-switched reset at every OWNING whole-file
//! entry (see `reset_hm_step_pool_if_enabled` in converter.rs).
//!
//! The contract leg (one #[test], three rounds, compressor-13920_top.stp
//! — the smallest pool-consuming corpus model: 152K, 2 instances, one HM
//! face burns the whole 80M pool):
//!
//! * round 1 (default) — fresh process, full pool. WITNESS: the pool is
//!   LIVE and fully drained by the conversion (`remaining == 0` after)
//!   — without this, a broken pool (never consumed) would make the
//!   later equality assertions vacuous.
//! * round 2 (kill DRAPPER_HM_BUDGET_RESET=0) — the pre-s115 state: the
//!   caller-visible leftover is 0, no entry restores it → the drained
//!   mesh. WITNESS: digest MUST DIVERGE from round 1 (sensitivity —
//!   the test races the real bug, not a tautology).
//! * round 3 (kill removed) — dirty history (pool 0 from rounds 1-2),
//!   the owning entry MUST restore the full pool internally → round 3
//!   bit-exact round 1. WITNESS: only the reset explains the recovery
//!   from a 0 pool.
//!
//! The digest is the s164 unit (FNV-1a-64 over brep_id + counts +
//! vertex bit patterns + triangle index triples, position-in-list) —
//! measured identical across release/debug builds and across sandbox
//! epochs (the s165 free cross-build digest-stability lesson).

use draper_step::{parse_step, step_to_detailed_instances};
use std::sync::Mutex;

/// s165 rule: a test file that mutates env vars takes the file lock in
/// EVERY #[test] (the s137 env-race lesson; single-test files are
/// exempt by construction, but the lock stays for uniformity — a future
/// leg must not silently re-open the race).
static S166_ENV_LOCK: Mutex<()> = Mutex::new(());

fn fnv64(bytes: &[u8]) -> u64 {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for b in bytes {
        h ^= *b as u64;
        h = h.wrapping_mul(0x0000_0100_0000_01b3);
    }
    h
}

fn feed_u64(buf: &mut Vec<u8>, v: u64) {
    buf.extend_from_slice(&v.to_le_bytes());
}

/// The s164 instance-list digest (position-in-list, so ordering is part
/// of the unit).
fn instances_digest(instances: &[draper_step::DetailedMeshInstance]) -> u64 {
    let mut agg: Vec<u8> = Vec::new();
    feed_u64(&mut agg, instances.len() as u64);
    for inst in instances {
        feed_u64(&mut agg, inst.brep_id as u64);
        feed_u64(&mut agg, inst.mesh.vertex_count() as u64);
        feed_u64(&mut agg, inst.mesh.triangle_count() as u64);
        for v in &inst.mesh.vertices {
            feed_u64(&mut agg, v.x.to_bits());
            feed_u64(&mut agg, v.y.to_bits());
            feed_u64(&mut agg, v.z.to_bits());
        }
        for t in &inst.mesh.triangles {
            feed_u64(&mut agg, t[0] as u64);
            feed_u64(&mut agg, t[1] as u64);
            feed_u64(&mut agg, t[2] as u64);
        }
    }
    fnv64(&agg)
}

fn read_test_file(name: &str) -> String {
    let candidates = [format!("test/{name}"), format!("../../test/{name}")];
    let path = candidates
        .iter()
        .find(|p| std::path::Path::new(p).exists())
        .unwrap_or_else(|| panic!("test file not found: {name}"));
    std::fs::read_to_string(path).unwrap()
}

#[test]
fn s166_whole_file_budget_reset_contract() {
    let _guard = S166_ENV_LOCK.lock().unwrap_or_else(|e| e.into_inner());

    let content = read_test_file("compressor-13920_top.stp");
    let step_file = parse_step(&content).expect("parse compressor");

    // ── round 1 (default): fresh pool, must be LIVE and fully drained ──
    let leftover_before_r1 = draper_mesh::hamiltonian_step_budget_remaining();
    let r1 = step_to_detailed_instances(&step_file).expect("convert round 1");
    let leftover_after_r1 = draper_mesh::hamiltonian_step_budget_remaining();
    assert_eq!(
        leftover_before_r1, 80_000_000,
        "s166 precondition: fresh process must start with the full 80M pool"
    );
    assert_eq!(
        leftover_after_r1, 0,
        "s166 pool liveness: the compressor conversion must CONSUME the pool \
         (one HM face burns 80M) — without this drain, every later equality \
         assertion would be vacuous"
    );
    let d1 = instances_digest(&r1);
    assert_eq!(r1.len(), 2, "compressor has 2 instances");
    let tris1: usize = r1.iter().map(|i| i.mesh.triangle_count()).sum();
    assert_eq!(tris1, 10092, "the measured fresh compressor census (s166 probe)");

    // ── round 2 (kill): the pre-s115 drained state must DIVERGE ──
    std::env::set_var("DRAPPER_HM_BUDGET_RESET", "0");
    let leftover_before_r2 = draper_mesh::hamiltonian_step_budget_remaining();
    let r2 = step_to_detailed_instances(&step_file).expect("convert round 2 (kill)");
    let leftover_after_r2 = draper_mesh::hamiltonian_step_budget_remaining();
    std::env::remove_var("DRAPPER_HM_BUDGET_RESET");
    assert_eq!(
        leftover_before_r2, 0,
        "kill leg: the caller-visible leftover after round 1 is 0 (the drain)"
    );
    assert_eq!(
        leftover_after_r2, 0,
        "kill leg: no entry restored the pool (the pre-s115 state)"
    );
    let d2 = instances_digest(&r2);
    assert_ne!(
        d2, d1,
        "kill sensitivity: the drained round 2 MUST diverge from the fresh \
         round 1 (measured: 9763/84 vs 10092/81) — if this fires as EQUAL, \
         the pool stopped influencing the mesh and this gate went vacuous"
    );
    let tris2: usize = r2.iter().map(|i| i.mesh.triangle_count()).sum();
    assert_eq!(tris2, 9763, "the measured drained compressor census (s166 probe)");

    // ── round 3 (default again): dirty history, the entry MUST recover ──
    let leftover_before_r3 = draper_mesh::hamiltonian_step_budget_remaining();
    let r3 = step_to_detailed_instances(&step_file).expect("convert round 3");
    let leftover_after_r3 = draper_mesh::hamiltonian_step_budget_remaining();
    assert_eq!(
        leftover_before_r3, 0,
        "round 3 precondition: caller-visible leftover is 0 — only the \
         owning-entry reset can explain a full-budget conversion now"
    );
    assert_eq!(leftover_after_r3, 0, "round 3 spent a full pool again");
    let d3 = instances_digest(&r3);
    assert_eq!(
        d3, d1,
        "LONG-LIVED CONTRACT: round 3 is bit-exact round 1 — every owning \
         whole-file conversion gets the full 80M pool, regardless of the \
         drained history before it"
    );
}
