//! Test single STEP file for watertightness — used for quick iteration.
//!
//! s136-п.1: optional `--lod <f64>` (triangulate at a non-default LOD via
//! `OwnedStepConversionContext::new_with_lod`), per-BREP internal-boundary
//! report (discriminates intra-BREP holes from inter-BREP merge seams),
//! and a merged boundary-edge length spectrum (sub-tol sliver signature:
//! the s135 fix made the degenerate floor scale-relative, so resurrected
//! slivers are expected in the p50 1e-9..1e-13 band, NOT model-scale).

use std::time::Instant;

fn main() {
    env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("error")).init();

    let args: Vec<String> = std::env::args().collect();
    // s136-п.1: optional --lod <f64> (0.0..=1.0). Absent = default LOD.
    let lod: Option<f64> = args
        .iter()
        .position(|a| a == "--lod")
        .and_then(|pos| args.get(pos + 1))
        .and_then(|v| v.parse::<f64>().ok());
    let path = args
        .iter()
        .skip(1)
        .find(|a| !a.starts_with('-'))
        .cloned();
    let Some(path) = path else {
        eprintln!("Usage: {} <step_file> [--lod <f64>]", args[0]);
        std::process::exit(1);
    };

    let t0 = Instant::now();
    let content = match std::fs::read_to_string(&path) {
        Ok(c) => c,
        Err(e) => {
            eprintln!("ERROR: cannot read {}: {}", path, e);
            std::process::exit(2);
        }
    };

    let step_file = match draper_step::parser::parse_step(&content) {
        Ok(s) => s,
        Err(e) => {
            eprintln!("ERROR: parse failed: {}", e);
            std::process::exit(3);
        }
    };

    let (_tree, pending) = draper_step::step_structure_lazy(&step_file);
    let breps = pending.len();
    if breps == 0 {
        println!("{}: 0 BREP, 0 tris, 0.0s", path);
        return;
    }

    // s136-п.1: --lod switches to new_with_lod; NO flag = default path
    // (byte-identical to the legacy single_file_test behaviour).
    let mut ctx = match lod {
        Some(l) => draper_step::OwnedStepConversionContext::new_with_lod(step_file, l),
        None => draper_step::OwnedStepConversionContext::new(step_file),
    };
    let mut total_tris = 0;
    let mut merged = draper_mesh::TriangleMesh::new();
    let mut internal_bnd_sum = 0usize;
    let mut n_dirty_breps = 0usize;
    for (i, p) in pending.iter().enumerate() {
        if let Some(inst) = ctx.triangulate_pending(p) {
            total_tris += inst.mesh.triangle_count();
            let (ib, it) = count_edges(&inst.mesh);
            if ib > 0 {
                n_dirty_breps += 1;
                internal_bnd_sum += ib;
                println!(
                    "  BREP[{}] '{}' tris={} internal bnd={}/{} ({:.2}%)",
                    i,
                    inst.name,
                    inst.mesh.triangle_count(),
                    ib,
                    it,
                    100.0 * ib as f64 / it.max(1) as f64
                );
            }
            merged.merge(&inst.mesh);
        }
    }

    let elapsed = t0.elapsed().as_secs_f64();
    let (bnd, total) = count_edges(&merged);
    let pct = if total > 0 { 100.0 * bnd as f64 / total as f64 } else { 0.0 };
    let status = if bnd == 0 { "WATERTIGHT" } else if pct < 5.0 { "ok" } else if pct < 20.0 { "leaky" } else { "BAD" };

    let lod_note = lod.map(|l| format!(" [LOD {:.2}]", l)).unwrap_or_default();
    println!(
        "{:<50} {:>4} BREP {:>8} tris {:>6}/{:<6} ({:.2}%) {} in {:.2}s{}",
        path, breps, total_tris, bnd, total, pct, status, elapsed, lod_note
    );
    if bnd > 0 {
        // Discriminator: intra-BREP holes (sum of internal boundary edges)
        // vs inter-BREP merge seams (merged bnd minus internal sum).
        let inter = bnd.saturating_sub(internal_bnd_sum);
        println!(
            "  boundary split: intra-BREP={} ({} dirty BREP(s)), inter-BREP merge seams={}",
            internal_bnd_sum, n_dirty_breps, inter
        );
        print_boundary_length_spectrum(&merged);
    }
}

/// Edge census of a mesh: (boundary edges, total distinct edges).
fn count_edges(mesh: &draper_mesh::TriangleMesh) -> (usize, usize) {
    use std::collections::HashMap;
    let mut edge_count: HashMap<[u32; 2], usize> = HashMap::new();
    for tri in &mesh.triangles {
        for i in 0..3 {
            let a = tri[i];
            let b = tri[(i + 1) % 3];
            let key = if a < b { [a, b] } else { [b, a] };
            *edge_count.entry(key).or_insert(0) += 1;
        }
    }
    let total = edge_count.len();
    let bnd = edge_count.values().filter(|c| **c == 1).count();
    (bnd, total)
}

/// s136-п.1: length spectrum of the merged mesh's boundary edges.
/// Sub-tol weld noise lives at p50 1e-9..1e-13; model-scale lengths
/// mean structural holes (missing faces / failed emission).
fn print_boundary_length_spectrum(mesh: &draper_mesh::TriangleMesh) {
    use std::collections::HashMap;
    let mut edge_count: HashMap<[u32; 2], usize> = HashMap::new();
    for tri in &mesh.triangles {
        for i in 0..3 {
            let a = tri[i];
            let b = tri[(i + 1) % 3];
            let key = if a < b { [a, b] } else { [b, a] };
            *edge_count.entry(key).or_insert(0) += 1;
        }
    }
    let mut lengths: Vec<f64> = edge_count
        .iter()
        .filter(|(_, c)| **c == 1)
        .filter_map(|(k, _)| {
            let [a, b] = *k;
            let va = mesh.vertices.get(a as usize)?;
            let vb = mesh.vertices.get(b as usize)?;
            let dx = va.x - vb.x;
            let dy = va.y - vb.y;
            let dz = va.z - vb.z;
            Some((dx * dx + dy * dy + dz * dz).sqrt())
        })
        .collect();
    if lengths.is_empty() {
        return;
    }
    lengths.sort_by(|x, y| x.partial_cmp(y).unwrap());
    let q = |f: f64| lengths[(f * (lengths.len() - 1) as f64).round() as usize];
    let n_subtol = lengths.iter().filter(|l| **l < 1e-6).count();
    println!(
        "  boundary edge lengths: n={} min={:.3e} p10={:.3e} p50={:.3e} p90={:.3e} max={:.3e} | <1e-6: {} ({:.1}%)",
        lengths.len(),
        lengths[0],
        q(0.10),
        q(0.50),
        q(0.90),
        lengths[lengths.len() - 1],
        n_subtol,
        100.0 * n_subtol as f64 / lengths.len() as f64
    );
}
