//! s165 probe: root-cause isolation for the s137 in-suite flake
//! («kept 10 of 22» in `s137_mismatched_rings_keep_all_cached_seam_points`,
//!  1-in-N under the full mesh suite, green in isolation ×26).
//!
//! Two hypotheses:
//!  (H1) mesh nondeterminism — the tube-grid emission itself is
//!       order/seed-dependent and drops cached seam points stochastically;
//!  (H2) env race — the sibling negative control
//!       (`s137_mismatched_rings_legacy_drops_cached_seam`) mutates the
//!       process-wide `DRAPPER_TUBE_RING_EQ=0` while the positive test's
//!       gate read lands inside the window → legacy tube-grid path →
//!       exactly 5 bottom + 5 coinciding analytic-top points = 10 of 22.
//!
//! ```text
//! s137_env_race_probe --mode census [--iters <n>]     # H1: determinism census
//! s137_env_race_probe --mode race  [--iters <n>]     # H2: race demonstration
//! s137_env_race_probe --mode legacy                  # the static legacy signature
//! ```
//!
//! * `census` — runs the EXACT positive-test triangulation (cone petal
//!   17 top + 5 bottom, gate default) N times in ONE process, FNV-1a-64
//!   over (vertex xyz bit patterns, triangle index triples) per run.
//!   H1 predicts >1 distinct digest; determinism predicts exactly 1.
//! * `race` — replicates the test-binary scheduling: a reader thread
//!   loops the positive-test triangulation counting `kept` outcomes,
//!   while a mutator thread loops the negative-control body
//!   (set_var("0") → triangulate → remove_var). H2 predicts a mix of
//!   kept=22 and kept=10 (10 ONLY from the poisoned window, bit-exact
//!   the legacy outcome) and NOTHING else; H1 would show other values.
//! * `legacy` — env statically set: the negative control's own
//!   expectation, and the exact flake signature value.

use draper_geometry::{ConeSurface, Point2d, Point3d, Surface};
use draper_mesh::{triangulate_face_with_boundary_and_holes_uv, TriangulationParams, TriangleMesh};
use std::collections::HashSet;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::Arc;

const ENV_VAR: &str = "DRAPPER_TUBE_RING_EQ";

/// The s137 positive-test petal boundary, verbatim (17 top + 5 bottom).
fn cone_petal_boundary() -> (Vec<Point3d>, Vec<Point2d>) {
    let cone = ConeSurface::new_z(4.0, 0.1);
    let surface = Surface::Cone(cone);
    let (n_top, n_bottom) = (17usize, 5usize);
    let v_top = 6.0;
    let v_bot = 5.2;
    let mut pts = Vec::new();
    let mut uvs = Vec::new();
    for i in 0..n_top {
        let u = -1.0 + 2.0 * i as f64 / (n_top - 1) as f64;
        pts.push(surface.point_at(u, v_top));
        uvs.push(Point2d::new(u, v_top));
    }
    for i in 0..n_bottom {
        let u = 0.5 - 1.0 * i as f64 / (n_bottom - 1) as f64;
        pts.push(surface.point_at(u, v_bot));
        uvs.push(Point2d::new(u, v_bot));
    }
    (pts, uvs)
}

fn run_positive_triangulation() -> TriangleMesh {
    let (pts, uvs) = cone_petal_boundary();
    triangulate_face_with_boundary_and_holes_uv(
        &Surface::Cone(ConeSurface::new_z(4.0, 0.1)),
        &pts,
        &uvs,
        &[],
        &[],
        true,
        &TriangulationParams::default(),
    )
}

fn count_kept(mesh: &TriangleMesh, boundary: &[Point3d]) -> usize {
    let mut n = 0;
    for p in boundary {
        if mesh.vertices.iter().any(|v| {
            (v.x - p.x).abs() < 1e-9
                && (v.y - p.y).abs() < 1e-9
                && (v.z - p.z).abs() < 1e-9
        }) {
            n += 1;
        }
    }
    n
}

/// FNV-1a-64 over the mesh geometry — the bit-exactness unit.
fn mesh_digest(mesh: &TriangleMesh) -> u64 {
    let mut h: u64 = 0xcbf29ce484222325;
    let mut mix = |h: &mut u64, bytes: &[u8]| {
        for &b in bytes {
            *h ^= b as u64;
            *h = h.wrapping_mul(0x100000001b3);
        }
    };
    for v in &mesh.vertices {
        mix(&mut h, &v.x.to_bits().to_le_bytes());
        mix(&mut h, &v.y.to_bits().to_le_bytes());
        mix(&mut h, &v.z.to_bits().to_le_bytes());
    }
    for t in &mesh.triangles {
        mix(&mut h, &t[0].to_le_bytes());
        mix(&mut h, &t[1].to_le_bytes());
        mix(&mut h, &t[2].to_le_bytes());
    }
    h
}

fn main() {
    let mut mode = String::new();
    let mut iters: u64 = 2000;
    let args: Vec<String> = std::env::args().collect();
    let mut i = 1;
    while i < args.len() {
        match args[i].as_str() {
            "--mode" => {
                mode = args.get(i + 1).cloned().unwrap_or_default();
                i += 1;
            }
            "--iters" => {
                iters = args
                    .get(i + 1)
                    .and_then(|s| s.parse().ok())
                    .unwrap_or(2000);
                i += 1;
            }
            _ => {}
        }
        i += 1;
    }
    // The probe must run with a CLEAN env of its own kill-switch.
    std::env::remove_var(ENV_VAR);

    match mode.as_str() {
        "census" => {
            let (pts, _) = cone_petal_boundary();
            let mut digests: HashSet<u64> = HashSet::new();
            let mut kept_values: HashSet<usize> = HashSet::new();
            for _ in 0..iters {
                let mesh = run_positive_triangulation();
                digests.insert(mesh_digest(&mesh));
                kept_values.insert(count_kept(&mesh, &pts));
            }
            println!(
                "RESULT mode=census iters={iters} distinct_digests={} kept_values={:?} verdict={}",
                digests.len(),
                kept_values,
                if digests.len() == 1 && kept_values == [22].into() {
                    "DETERMINISTIC (H1 mesh-nondeterminism REFUTED)"
                } else {
                    "NONDETERMINISTIC (H1 alive — investigate)"
                }
            );
            for d in &digests {
                println!("  digest={d:016x}");
            }
        }
        "race" => {
            let (pts, _) = cone_petal_boundary();
            let stop = Arc::new(AtomicBool::new(false));
            let kept22 = Arc::new(AtomicU64::new(0));
            let kept10 = Arc::new(AtomicU64::new(0));
            let kept_other = Arc::new(std::sync::Mutex::new(Vec::<usize>::new()));

            // Reader: the positive test body, flat out.
            {
                let stop = Arc::clone(&stop);
                let kept22 = Arc::clone(&kept22);
                let kept10 = Arc::clone(&kept10);
                let kept_other = Arc::clone(&kept_other);
                let pts = pts.clone();
                std::thread::spawn(move || {
                    while !stop.load(Ordering::Relaxed) {
                        let mesh = run_positive_triangulation();
                        let k = count_kept(&mesh, &pts);
                        match k {
                            22 => {
                                kept22.fetch_add(1, Ordering::Relaxed);
                            }
                            10 => {
                                kept10.fetch_add(1, Ordering::Relaxed);
                            }
                            other => kept_other.lock().unwrap_or_else(|e| e.into_inner()).push(other),
                        }
                    }
                });
            }
            // Mutator: the negative-control body, flat out.
            let mut races = 0u64;
            while races < iters {
                std::env::set_var(ENV_VAR, "0");
                let _ = run_positive_triangulation();
                std::env::remove_var(ENV_VAR);
                races += 1;
            }
            stop.store(true, Ordering::Relaxed);
            std::thread::sleep(std::time::Duration::from_millis(50));
            let other = kept_other.lock().unwrap_or_else(|e| e.into_inner()).clone();
            println!(
                "RESULT mode=race mutator_cycles={races} kept22={} kept10={} kept_other={:?} verdict={}",
                kept22.load(Ordering::Relaxed),
                kept10.load(Ordering::Relaxed),
                other,
                if kept10.load(Ordering::Relaxed) > 0 && other.is_empty() {
                    "ENV-RACE PROVEN (H2): the ONLY deviation is kept=10, bit-exact the legacy outcome"
                } else if kept10.load(Ordering::Relaxed) == 0 {
                    "race not caught this run — raise --iters"
                } else {
                    "UNEXPECTED values beyond 10/22 — H1 alive, investigate"
                }
            );
        }
        "legacy" => {
            std::env::set_var(ENV_VAR, "0");
            let mesh = run_positive_triangulation();
            std::env::remove_var(ENV_VAR);
            let (pts, _) = cone_petal_boundary();
            let k = count_kept(&mesh, &pts);
            println!(
                "RESULT mode=legacy kept={k} digest={:016x} verdict={}",
                mesh_digest(&mesh),
                if k == 10 {
                    "legacy signature = kept 10 of 22 (the EXACT flake value)"
                } else {
                    "unexpected legacy signature"
                }
            );
        }
        _ => {
            eprintln!("usage: s137_env_race_probe --mode census|race|legacy [--iters <n>]");
            std::process::exit(2);
        }
    }
}
