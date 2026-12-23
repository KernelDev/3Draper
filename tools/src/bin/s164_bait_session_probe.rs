//! s164 probe: the s163 file-class bait arbitration measured across the
//! THREE conversion surfaces (the s163 remainder-1 integration targets).
//!
//! ```text
//! s164_bait_session_probe --mode seq|par|whole --file <path> [--lod <f64>]
//! ```
//!
//! * `seq`  — the all_files_test reference flow: pendings → per-pending
//!   `triangulate_pending` → `finalize_bait_file_arbitration` → re-fetch
//!   the retro-rejected pendings (the s163-integrated lazy surface).
//! * `par`  — the viewer's native >4-BREP flow: pendings →
//!   `triangulate_breps_parallel` → `finalize_bait_file_arbitration` →
//!   re-fetch the retro-rejected pendings (the s164-integrated parallel
//!   surface; on pre-s164 code this measures the UN-integrated state).
//! * `whole`— the whole-file API: `step_to_detailed_instances` (its own
//!   default-LOD params; `--lod` is ignored — the s164-integrated
//!   whole-file surface).
//!
//! Output (one RESULT line, the corpus census rule — per-instance meshes
//! merged, boundary = edge seen once, mirrors `all_files_test`):
//!
//! ```text
//! RESULT mode=<m> instances=<n> tris=<t> bnd=<b> edges=<e> pct=<p> class=<c> digest=<fnv-64hex>
//! ```
//!
//! The digest is FNV-1a-64 over the instance list in output order (per
//! instance: brep_id, vertex/triangle counts, vertex xyz bit patterns,
//! triangle index triples) — the A/B bit-exactness unit for cross-mode /
//! cross-env / determinism comparisons.  Per-instance digests are printed
//! as INST lines for the divergent-BREP forensics.

use draper_mesh::TriangleMesh;
use draper_step::{parse_step, OwnedStepConversionContext};
use std::collections::HashMap;
use std::io::Write as _;

fn main() {
    let mut mode = String::new();
    let mut file = String::new();
    let mut lod: Option<f64> = None;
    let args: Vec<String> = std::env::args().collect();
    let mut i = 1;
    while i < args.len() {
        match args[i].as_str() {
            "--mode" => {
                mode = args.get(i + 1).cloned().unwrap_or_default();
                i += 2;
            }
            "--file" => {
                file = args.get(i + 1).cloned().unwrap_or_default();
                i += 2;
            }
            "--lod" => {
                lod = args
                    .get(i + 1)
                    .and_then(|v| v.parse::<f64>().ok())
                    .filter(|l| (0.0..=1.0).contains(l));
                i += 2;
            }
            _ => i += 1,
        }
    }
    if mode.is_empty() || file.is_empty() {
        eprintln!("usage: s164_bait_session_probe --mode seq|par|whole --file <path> [--lod <f64>]");
        std::process::exit(2);
    }
    let content = match std::fs::read_to_string(&file) {
        Ok(c) => c,
        Err(e) => {
            eprintln!("PROBE_ERR read {}: {}", file, e);
            std::process::exit(1);
        }
    };
    let step_file = match parse_step(&content) {
        Ok(f) => f,
        Err(e) => {
            eprintln!("PROBE_ERR parse: {}", e);
            std::process::exit(1);
        }
    };
    let instances: Vec<draper_step::DetailedMeshInstance> = match mode.as_str() {
        "seq" => run_seq(&step_file, lod),
        "par" => run_par(&step_file, lod),
        "whole" => run_whole(&step_file),
        _ => {
            eprintln!("PROBE_ERR unknown mode '{}'", mode);
            std::process::exit(2);
        }
    };
    report(&mode, &instances);
}

/// The s163 reference flow (the all_files_test body, isolated): collect →
/// finalize → re-fetch.
fn run_seq(step_file: &draper_step::StepFile, lod: Option<f64>) -> Vec<draper_step::DetailedMeshInstance> {
    let (_tree, pending) = draper_step::step_structure_lazy(step_file);
    let mut ctx = ctx_for(step_file, lod);
    let mut insts: Vec<Option<draper_step::DetailedMeshInstance>> =
        pending.iter().map(|p| ctx.triangulate_pending(p)).collect();
    let reverted = ctx.finalize_bait_file_arbitration(&pending);
    for (i, p) in pending.iter().enumerate() {
        if reverted.contains(&p.brep_id) {
            insts[i] = ctx.triangulate_pending(p);
        }
    }
    insts.into_iter().flatten().collect()
}

/// The viewer's native parallel flow: triangulate_breps_parallel →
/// finalize → re-fetch the retro-rejected instances (the s164 contract:
/// the parallel results are replaced IN PLACE, mirroring the viewer).
fn run_par(step_file: &draper_step::StepFile, lod: Option<f64>) -> Vec<draper_step::DetailedMeshInstance> {
    let (_tree, pending) = draper_step::step_structure_lazy(step_file);
    let mut ctx = ctx_for(step_file, lod);
    let mut results = ctx.triangulate_breps_parallel(&pending, || false, |_, _| {});
    let reverted = ctx.finalize_bait_file_arbitration(&pending);
    if !reverted.is_empty() {
        for (i, p) in pending.iter().enumerate() {
            if reverted.contains(&p.brep_id) && results[i].is_some() {
                results[i] = ctx.triangulate_pending(p);
            }
        }
    }
    results.into_iter().flatten().collect()
}

/// The whole-file API surface (its own default-LOD params).
fn run_whole(step_file: &draper_step::StepFile) -> Vec<draper_step::DetailedMeshInstance> {
    match draper_step::step_to_detailed_instances(step_file) {
        Ok(v) => v,
        Err(e) => {
            eprintln!("PROBE_ERR whole: {}", e);
            std::process::exit(1);
        }
    }
}

fn ctx_for(step_file: &draper_step::StepFile, lod: Option<f64>) -> OwnedStepConversionContext {
    match lod {
        Some(l) => OwnedStepConversionContext::new_with_lod(step_file.clone(), l),
        None => OwnedStepConversionContext::new(step_file.clone()),
    }
}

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

/// Per-instance digest: brep_id + counts + vertex bit patterns + triangle
/// index triples (position-in-list, so ordering is part of the digest).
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

/// The corpus census (mirrors `all_files_test::count_edges`): merge every
/// instance mesh, then boundary = edges seen once.
fn count_edges(mesh: &TriangleMesh) -> (usize, usize) {
    let mut edge_count: HashMap<(u32, u32), usize> = HashMap::new();
    for tri in &mesh.triangles {
        for i in 0..3 {
            let a = tri[i].min(tri[(i + 1) % 3]);
            let b = tri[i].max(tri[(i + 1) % 3]);
            *edge_count.entry((a, b)).or_insert(0) += 1;
        }
    }
    let boundary = edge_count.values().filter(|c| **c == 1).count();
    let total = edge_count.len();
    (boundary, total)
}

fn report(mode: &str, instances: &[draper_step::DetailedMeshInstance]) {
    let mut total_tris = 0usize;
    let mut merged = TriangleMesh::new();
    let mut agg: Vec<u8> = Vec::new();
    feed_u64(&mut agg, instances.len() as u64);
    for inst in instances {
        total_tris += inst.mesh.triangle_count();
        merged.merge(&inst.mesh);
        let d = instance_digest(inst.brep_id, &inst.mesh);
        println!("INST mode={} brep={} tris={} digest={:016x}", mode, inst.brep_id, inst.mesh.triangle_count(), d);
        feed_u64(&mut agg, d);
    }
    let (bnd, total) = count_edges(&merged);
    let pct = if total == 0 { 0.0 } else { 100.0 * bnd as f64 / total as f64 };
    let class = if bnd == 0 {
        "WATERTIGHT"
    } else if pct < 5.0 {
        "ok"
    } else if pct < 20.0 {
        "leaky"
    } else {
        "BAD"
    };
    let digest = fnv64(&agg);
    println!(
        "RESULT mode={} instances={} tris={} bnd={} edges={} pct={:.4} class={} digest={:016x}",
        mode,
        instances.len(),
        total_tris,
        bnd,
        total,
        pct,
        class,
        digest
    );
    let _ = std::io::stdout().flush();
}
