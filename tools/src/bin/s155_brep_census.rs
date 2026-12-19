//! s155-п.1 diagnostic: per-BREP / per-instance census of the corpus path.
//!
//! Mirrors `all_files_test --single` exactly (parse → step_structure_lazy →
//! `OwnedStepConversionContext::new_with_lod` → `triangulate_pending` per
//! pending instance) and prints, per instance: brep_id, tris, bnd; plus the
//! per-distinct-BREP totals and the instance multiplicities. Read-only:
//! no behavior change; used to decompose the trans @0.50 ON−OFF = −528/+4
//! divergence across the 35 distinct BREPs / 152 instances.
//!
//! Usage: s155_brep_census <step_file> [--lod <f64>]

use draper_step::{parse_step, step_structure_lazy, OwnedStepConversionContext};

fn count_edges(mesh: &draper_mesh::TriangleMesh) -> (usize, usize) {
    use std::collections::HashMap;
    let mut edge_count: HashMap<(u32, u32), usize> = HashMap::new();
    for tri in &mesh.triangles {
        for i in 0..3 {
            let a = tri[i].min(tri[(i + 1) % 3]);
            let b = tri[i].max(tri[(i + 1) % 3]);
            *edge_count.entry((a, b)).or_insert(0) += 1;
        }
    }
    let boundary = edge_count.values().filter(|c| **c == 1).count();
    let nonmanifold = edge_count.values().filter(|c| **c > 2).count();
    (boundary, nonmanifold)
}

fn main() {
    env_logger::builder()
        .filter_level(log::LevelFilter::Error)
        .init();

    let args: Vec<String> = std::env::args().collect();
    let path = args.get(1).map(|s| s.as_str()).unwrap_or("test/transmission_top.stp");
    let lod: Option<f64> = args
        .iter()
        .position(|a| a == "--lod")
        .and_then(|i| args.get(i + 1))
        .and_then(|s| s.parse().ok());

    let content = std::fs::read_to_string(path).expect("read step file");
    let step_file = parse_step(&content).expect("parse step");
    let (_tree, pending) = step_structure_lazy(&step_file);
    eprintln!("instances: {}", pending.len());

    let mut ctx = match lod {
        Some(l) => OwnedStepConversionContext::new_with_lod(step_file, l),
        None => OwnedStepConversionContext::new(step_file),
    };

    let mut total_tris = 0usize;
    let mut total_bnd = 0usize;
    // per-BREP accumulated over instances: (tris, bnd, multiplicity)
    let mut per_brep: std::collections::BTreeMap<i64, (usize, usize, usize)> =
        std::collections::BTreeMap::new();

    for (i, p) in pending.iter().enumerate() {
        let Some(inst) = ctx.triangulate_pending(p) else {
            eprintln!("INST {} brep {} FAILED", i, p.brep_id);
            continue;
        };
        let (bnd, nm) = count_edges(&inst.mesh);
        let tris = inst.mesh.triangle_count();
        total_tris += tris;
        total_bnd += bnd;
        let e = per_brep.entry(p.brep_id).or_insert((0, 0, 0));
        e.0 += tris;
        e.1 += bnd;
        e.2 += 1;
        println!(
            "BREPCEN inst={} brep={} tris={} bnd={} nm={}",
            i, p.brep_id, tris, bnd, nm
        );
    }

    eprintln!("TOTAL tris={} bnd={}", total_tris, total_bnd);
    println!("== per-distinct-BREP (tris summed over instances, bnd ditto, mult) ==");
    for (brep, (tris, bnd, mult)) in &per_brep {
        println!("BREPSUM brep={} tris={} bnd={} mult={}", brep, tris, bnd, mult);
    }
    println!(
        "BREPTOTAL tris={} bnd={}",
        total_tris, total_bnd
    );
}
