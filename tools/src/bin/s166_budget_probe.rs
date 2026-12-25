// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 KernelDev
//! s166 probe: the GLOBAL_STEPS long-lived-process contract, measured.
//!
//! The per-conversion Hamiltonian step-pool reset (s115, s110 item-2)
//! has NEVER had an integration gate: no test converts a model twice in
//! ONE process and asserts the second conversion sees the FULL 80M
//! budget. This probe measures the contract end-to-end through the
//! owning whole-file surface (`step_to_detailed_instances` →
//! `StepConverter::new_with_params` → reset).
//!
//! ```text
//! s166_budget_probe --file <path> [--file2 <path>] [--kill] [--expect2 <hex>]
//! ```
//!
//! * Round 1: convert `--file` fully; record the pool state before/after
//!   and the FNV-1a-64 instance digest (the s164 unit: brep_id + counts
//!   + vertex bit patterns + triangle index triples, position-in-list).
//! * Round 2: convert `--file2` (default: `--file` again — the long-lived
//!   same-model-twice scenario) and record the same.
//!
//! VERDICTS:
//!  * same-model pair (no `--expect2`): default — round 2 must be
//!    bit-identical to round 1: the reset is LIVE end-to-end.
//!  * cross-model pair (`--expect2 <hex>`, the isolated census round-1
//!    digest of `--file2`): default — round 2 must equal the ISOLATED
//!    fresh-model digest (no contamination from round 1's drain);
//!    `--kill` — round 2 must DIVERGE from it (the drained state).
//!  * `--kill` (DRAPPER_HM_BUDGET_RESET=0, set before round 1) — round 1
//!    is unchanged (fresh process starts full), round 2 runs on the
//!    REMAINDER: the pre-s115 drained state. If the round-1 consumption
//!    is large enough (compressor: a single HM face burns the whole
//!    pool), digest2 must DIVERGE — proving the default-mode test races
//!    a real bug, not a vacuous tautology.
//!
//! The pool states come from `hamiltonian_step_budget_remaining()`
//! (the s166 measurement hook; advisory Relaxed loads).

use std::collections::HashMap;

use draper_mesh::TriangleMesh;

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

/// Per-instance digest (the s164 unit — position-in-list, so ordering is
/// part of the digest).
fn instance_digest(brep_id: i64, mesh: &TriangleMesh) -> u64 {
    let mut buf: Vec<u8> = Vec::with_capacity(64);
    feed_u64(&mut buf, brep_id as u64);
    feed_u64(&mut buf, mesh.vertex_count() as u64);
    feed_u64(&mut buf, mesh.triangle_count() as u64);
    for v in &mesh.vertices {
        feed_u64(&mut buf, v.x.to_bits());
        feed_u64(&mut buf, v.y.to_bits());
        feed_u64(&mut buf, v.z.to_bits());
    }
    for t in &mesh.triangles {
        feed_u64(&mut buf, t[0] as u64);
        feed_u64(&mut buf, t[1] as u64);
        feed_u64(&mut buf, t[2] as u64);
    }
    fnv64(&buf)
}

struct Round {
    /// Pool state as the CALLER sees it just before the entry — the
    /// LEFTOVER from prior history (the owning entry resets to 80M
    /// INSIDE the call, so this is not the conversion's own budget).
    leftover_before: u64,
    /// Pool state right after the call returns (post-drain).
    after: u64,
    digest: u64,
    tris: usize,
    bnd: usize,
    instances: usize,
}

fn convert_round(path: &str) -> Round {
    let leftover_before = draper_mesh::hamiltonian_step_budget_remaining();
    let content = std::fs::read_to_string(path).unwrap_or_else(|e| {
        eprintln!("PROBE_ERR read {path}: {e}");
        std::process::exit(1);
    });
    let step_file = draper_step::parser::parse_step(&content).unwrap_or_else(|e| {
        eprintln!("PROBE_ERR parse {path}: {e}");
        std::process::exit(1);
    });
    let instances = draper_step::step_to_detailed_instances(&step_file).unwrap_or_else(|e| {
        eprintln!("PROBE_ERR convert {path}: {e}");
        std::process::exit(1);
    });
    let after = draper_mesh::hamiltonian_step_budget_remaining();

    let mut agg: Vec<u8> = Vec::new();
    feed_u64(&mut agg, instances.len() as u64);
    let mut total_tris = 0usize;
    let mut edge_count: HashMap<(u32, u32), usize> = HashMap::new();
    for inst in &instances {
        feed_u64(&mut agg, instance_digest(inst.brep_id, &inst.mesh));
        total_tris += inst.mesh.triangle_count();
        for tri in &inst.mesh.triangles {
            for i in 0..3 {
                let a = tri[i].min(tri[(i + 1) % 3]);
                let b = tri[i].max(tri[(i + 1) % 3]);
                *edge_count.entry((a, b)).or_insert(0) += 1;
            }
        }
    }
    let bnd = edge_count.values().filter(|c| **c == 1).count();
    Round {
        leftover_before,
        after,
        digest: fnv64(&agg),
        tris: total_tris,
        bnd,
        instances: instances.len(),
    }
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let mut file = String::new();
    let mut file2: Option<String> = None;
    let mut kill = false;
    let mut expect2: Option<u64> = None;
    let mut i = 1usize;
    while i < args.len() {
        match args[i].as_str() {
            "--file" => {
                file = args.get(i + 1).cloned().unwrap_or_default();
                i += 1;
            }
            "--file2" => {
                file2 = args.get(i + 1).cloned();
                i += 1;
            }
            "--expect2" => {
                expect2 = args
                    .get(i + 1)
                    .and_then(|s| u64::from_str_radix(s.trim_start_matches("0x"), 16).ok());
                i += 1;
            }
            "--kill" => kill = true,
            _ => {}
        }
        i += 1;
    }
    if file.is_empty() {
        eprintln!(
            "usage: s166_budget_probe --file <path> [--file2 <path>] [--kill] [--expect2 <hex>]"
        );
        std::process::exit(2);
    }
    let file2 = file2.unwrap_or_else(|| file.clone());

    // The kill must be in place BEFORE round 1's converter construction
    // (the end-to-end pre-s115 state: NO owning entry resets, ever).
    if kill {
        std::env::set_var("DRAPPER_HM_BUDGET_RESET", "0");
    }

    let r1 = convert_round(&file);
    println!(
        "RESULT round=1 file={file} pool_leftover_before_entry={} pool_after={} digest={:016x} instances={} tris={} bnd={}",
        r1.leftover_before, r1.after, r1.digest, r1.instances, r1.tris, r1.bnd
    );
    let r2 = convert_round(&file2);
    println!(
        "RESULT round=2 file={file2} pool_leftover_before_entry={} pool_after={} digest={:016x} instances={} tris={} bnd={}",
        r2.leftover_before, r2.after, r2.digest, r2.instances, r2.tris, r2.bnd
    );

    let identical_digests = r1.digest == r2.digest;
    if kill {
        // Sensitivity leg: round 2 runs on the leftover — must diverge
        // from the ISOLATED fresh-model digest (expect2) or from
        // round 1 (same-model pair).
        let leftover = r2.leftover_before;
        let target = expect2.unwrap_or(r1.digest);
        let diverged = r2.digest != target;
        println!(
            "VERDICT mode=kill pool_leftover_before_r2={leftover} r2_diverged_from_fresh={diverged} => {}",
            if diverged {
                "SENSITIVE: the drained pool VISIBLY degrades round 2 — the default-mode gate races a real bug"
            } else if leftover == 0 {
                "EXHAUSTED but round 2 matches fresh (spike-chain fallback happens to coincide — pick a heavier model)"
            } else {
                "NOT SENSITIVE (leftover covers round 2's need) — pick a heavier model or a contamining pair"
            }
        );
    } else if let Some(expected) = expect2 {
        // Cross-model pair: the witness is the ISOLATED fresh-model
        // digest (round 1 of a fresh process, i.e. the census number).
        let matches = r2.digest == expected;
        println!(
            "VERDICT mode=default cross-model r2_matches_isolated_fresh={matches} pool_leftover_before_r2={} => {}",
            r2.leftover_before,
            if matches {
                "LONG-LIVED CONTRACT LIVE: round 2 is bit-exact the ISOLATED fresh conversion — round 1's drain did NOT contaminate it (the s105 «+255» class is closed on this surface)"
            } else {
                "CONTRACT BROKEN: round 2 diverged from the isolated fresh digest — cross-model contamination"
            }
        );
    } else {
        // Same-model pair: the reset fires INSIDE the owning entry, so
        // the caller-visible leftover may be 0 — the contract witness is
        // the DIGEST: a starved round 2 cannot reproduce a
        // budget-consuming round 1 (measured pre-fix: 10092/81 fresh vs
        // 9763/84 drained).
        println!(
            "VERDICT mode=default same-model pool_leftover_before_r2={} digests_identical={identical_digests} => {}",
            r2.leftover_before,
            if identical_digests {
                "LONG-LIVED CONTRACT LIVE: round 2 is bit-exact round 1 — the owning-entry reset fired (a starved round 2 measurably diverges, see the kill leg)"
            } else {
                "CONTRACT BROKEN: round 2 diverged from round 1 — the entry did NOT restore the full pool"
            }
        );
    }
}
