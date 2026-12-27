//! s167 probe: the s164-remainder non-adaptive PARALLEL decimation
//! asymmetry, MEASURED on its only reachable surface — custom
//! non-adaptive params via `new_with_params` (`adaptive_lod_enabled =
//! false`, `keep_ratio < 1.0`; the viewer/corpus LOD path forces
//! `adaptive_lod_enabled = true` on every entry, so this surface is
//! invisible to every existing gate — the s164/s166 lesson: a gate that
//! races only its own surface).
//!
//! ```text
//! s167_par_decimation_probe --mode seq|par --file <path> [--lod <f64>] [--keep <f64>]
//! ```
//!
//! `--keep` overrides `keep_ratio` AFTER `for_lod` — `--keep 1.0`
//! disarms decimation while keeping the lod-scaled triangulation
//! surface (the pre-decimation-mesh equality control).
//!
//! * `seq` — the all_files_test reference flow: pendings → per-pending
//!   `triangulate_pending` (ALWAYS `safe_decimate`: pre/post boundary
//!   snapshot, +10 revert guard, `fill_boundary_gaps` cleanup) →
//!   `finalize_bait_file_arbitration` → re-fetch the retro-rejected.
//! * `par` — the viewer's native >4-BREP flow on the SAME params:
//!   `triangulate_breps_parallel` (uncached worker = RAW `decimate_mesh`
//!   + inline cleanup WITHOUT `fill_boundary_gaps` + t-junction REPAIR
//!   instead of the revert; cache hits STILL go through
//!   `safe_decimate`) → `finalize_bait_file_arbitration` → re-fetch.
//!
//! Both legs run on `TriangulationParams::for_lod(lod)` with
//! `adaptive_lod_enabled = false` (exactly what `for_lod` produces) —
//! the lod→keep_ratio mapping: 0.0→0.05, 0.1→0.25, 0.3→0.60, 0.5→0.85.
//!
//! Output (the corpus census rule — per-instance meshes merged,
//! boundary = edge seen once, mirrors `all_files_test`):
//!
//! ```text
//! INST  mode=<m> brep=<id> tris=<t> bnd=<b> digest=<fnv-64hex>
//! RESULT mode=<m> instances=<n> tris=<t> bnd=<b> edges=<e> pct=<p> class=<c> keep=<k> digest=<fnv-64hex>
//! ```
//!
//! The digest is FNV-1a-64 over the instance list in output order (per
//! instance: brep_id, vertex/triangle counts, vertex xyz bit patterns,
//! triangle index triples) — the A/B unit.  Per-instance digests are
//! printed for the divergent-BREP forensics: on an assembly with a
//! repeated brep_id, the par leg's FIRST instance goes through the raw
//! worker path while its cache-hit twins go through `safe_decimate` —
//! same BREP, two different meshes in one run (the intra-run
//! asymmetry witness).

use draper_mesh::{TriangleMesh, TriangulationParams};
use draper_step::{parse_step, OwnedStepConversionContext};
use std::collections::HashMap;
use std::io::Write as _;

fn main() {
    let mut mode = String::new();
    let mut file = String::new();
    let mut lod: f64 = 0.3;
    let mut keep: Option<f64> = None;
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
                if let Some(v) = args.get(i + 1).and_then(|v| v.parse::<f64>().ok()) {
                    if (0.0..=1.0).contains(&v) {
                        lod = v;
                    }
                }
                i += 2;
            }
            "--keep" => {
                keep = args
                    .get(i + 1)
                    .and_then(|v| v.parse::<f64>().ok())
                    .filter(|k| (0.0..=1.0).contains(k));
                i += 2;
            }
            _ => i += 1,
        }
    }
    if mode.is_empty() || file.is_empty() {
        eprintln!("usage: s167_par_decimation_probe --mode seq|par --file <path> [--lod <f64>] [--keep <f64>]");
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
        "seq" => run_seq(&step_file, lod, keep),
        "par" => run_par(&step_file, lod, keep),
        _ => {
            eprintln!("PROBE_ERR unknown mode '{}'", mode);
            std::process::exit(2);
        }
    };
    report(&mode, lod, keep, &instances);
}

/// The non-adaptive custom-params context — the ONLY reachable surface of
/// the raw worker decimation: `for_lod` keeps `adaptive_lod_enabled =
/// false` (unlike `new_with_lod`, which forces it on), and `lod < 0.75`
/// sets `keep_ratio < 1.0`, arming the `!adaptive && keep_ratio < 1.0 &&
/// tris >= 100` branch.
fn ctx_for(step_file: &draper_step::StepFile, lod: f64, keep: Option<f64>) -> OwnedStepConversionContext {
    let mut params = TriangulationParams::for_lod(lod);
    assert!(!params.adaptive_lod_enabled, "for_lod must keep adaptive off");
    if let Some(k) = keep {
        params.keep_ratio = k;
    }
    OwnedStepConversionContext::new_with_params(step_file.clone(), params)
}

/// The all_files_test reference flow (safe_decimate everywhere).
fn run_seq(
    step_file: &draper_step::StepFile,
    lod: f64,
    keep: Option<f64>,
) -> Vec<draper_step::DetailedMeshInstance> {
    let (_tree, pending) = draper_step::step_structure_lazy(step_file);
    let mut ctx = ctx_for(step_file, lod, keep);
    let mut insts: Vec<Option<draper_step::DetailedMeshInstance>> =
        pending.iter().map(|p| ctx.triangulate_pending(p)).collect();
    let reverted = ctx.finalize_bait_file_arbitration(&pending);
    eprintln!("ARBITRATION reverted={:?}", reverted);
    for (i, p) in pending.iter().enumerate() {
        if reverted.contains(&p.brep_id) {
            insts[i] = ctx.triangulate_pending(p);
        }
    }
    insts.into_iter().flatten().collect()
}

/// The viewer's native parallel flow on the same custom non-adaptive params.
fn run_par(
    step_file: &draper_step::StepFile,
    lod: f64,
    keep: Option<f64>,
) -> Vec<draper_step::DetailedMeshInstance> {
    let (_tree, pending) = draper_step::step_structure_lazy(step_file);
    let mut ctx = ctx_for(step_file, lod, keep);
    let mut results = ctx.triangulate_breps_parallel(&pending, || false, |_, _| {});
    let reverted = ctx.finalize_bait_file_arbitration(&pending);
    eprintln!("ARBITRATION reverted={:?}", reverted);
    if !reverted.is_empty() {
        for (i, p) in pending.iter().enumerate() {
            if reverted.contains(&p.brep_id) && results[i].is_some() {
                results[i] = ctx.triangulate_pending(p);
            }
        }
    }
    results.into_iter().flatten().collect()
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

/// The corpus census (mirrors `all_files_test::count_edges`).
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

fn report(mode: &str, lod: f64, keep: Option<f64>, instances: &[draper_step::DetailedMeshInstance]) {
    let keep = keep.unwrap_or(TriangulationParams::for_lod(lod).keep_ratio);
    let mut total_tris = 0usize;
    let mut merged = TriangleMesh::new();
    let mut agg: Vec<u8> = Vec::new();
    feed_u64(&mut agg, instances.len() as u64);
    for inst in instances {
        total_tris += inst.mesh.triangle_count();
        merged.merge(&inst.mesh);
        let (ibnd, _itot) = count_edges(&inst.mesh);
        let d = instance_digest(inst.brep_id, &inst.mesh);
        println!(
            "INST mode={} brep={} tris={} bnd={} digest={:016x}",
            mode, inst.brep_id, inst.mesh.triangle_count(), ibnd, d
        );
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
        "RESULT mode={} instances={} tris={} bnd={} edges={} pct={:.4} class={} keep={:.2} lod={:.2} digest={:016x}",
        mode,
        instances.len(),
        total_tris,
        bnd,
        total,
        pct,
        class,
        keep,
        lod,
        digest
    );
    let _ = std::io::stdout().flush();
}
