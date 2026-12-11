// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 KernelDev
//! s140-п.1: census of the SURVIVING intra-BREP boundary edges.
//!
//! After the s137/s138/s139 stack (ring-equality gate + true-duplicate
//! dedup quantum + equal-rim clean-interior CDT arm) transmission
//! still carries 8646 intra-BREP boundary edges spread over 66 dirty
//! BREP. This tool attributes every boundary edge to its OWNING face
//! (the single triangle that uses the edge, mapped through
//! `FaceInfo::triangle_range`) and rolls the census up per surface
//! type — the surviving-class map for the s140 triage.
//!
//! Output:
//!   - per dirty BREP: name, brep_id, bnd/total, top faces (facing
//!     bnd count >= 2), surface-type roll-up for that BREP;
//!   - file summary: surface_type -> (BREP count, face count, bnd sum,
//!     tri sum), sorted by bnd sum desc.
//!
//! Usage: s140_face_census <file.stp> [--top N]  (default top=8)

use std::collections::HashMap;

fn main() {
    env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("error")).init();

    let args: Vec<String> = std::env::args().collect();
    let path = args
        .iter()
        .skip(1)
        .find(|a| !a.starts_with('-'))
        .cloned()
        .unwrap_or_else(|| "test/transmission_top.stp".to_string());
    let top: usize = args
        .iter()
        .position(|a| a == "--top")
        .and_then(|pos| args.get(pos + 1))
        .and_then(|v| v.parse().ok())
        .unwrap_or(8);

    let t0 = std::time::Instant::now();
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
    let mut ctx = draper_step::OwnedStepConversionContext::new(step_file);

    // File-level roll-up: surface_type -> stats.
    // (n_brep_with_bnd, n_faces_with_bnd, bnd_sum, tri_sum_of_dirty_faces)
    let mut class: HashMap<String, (usize, usize, usize, usize)> = HashMap::new();
    let mut class_brep_seen: HashMap<String, std::collections::HashSet<usize>> = HashMap::new();
    let mut n_dirty = 0usize;
    let mut internal_bnd_sum = 0usize;

    for (bi, p) in pending.iter().enumerate() {
        let Some(inst) = ctx.triangulate_pending(p) else {
            continue;
        };
        let mesh = &inst.mesh;
        let n_tris = mesh.triangle_count();

        // Edge census with owning triangle.
        // key = sorted vertex pair, value = (use count, first owner tri)
        let mut edges: HashMap<(u32, u32), (usize, usize)> = HashMap::new();
        for (ti, tri) in mesh.triangles.iter().enumerate() {
            for k in 0..3 {
                let a = tri[k];
                let b = tri[(k + 1) % 3];
                let key = if a < b { (a, b) } else { (b, a) };
                let e = edges.entry(key).or_insert((0, ti));
                e.0 += 1;
            }
        }

        // Boundary edges: exactly one use. Attribute to owning face via
        // triangle_range (faces are laid out contiguously in the mesh).
        let tri_face: Vec<usize> = {
            let mut m = vec![usize::MAX; n_tris];
            for (fi, f) in inst.faces.iter().enumerate() {
                for ti in f.triangle_range.0..f.triangle_range.1.min(n_tris) {
                    m[ti] = fi;
                }
            }
            m
        };

        let mut face_bnd: HashMap<usize, usize> = HashMap::new();
        let mut brep_bnd = 0usize;
        for ((_, _), (cnt, ti)) in &edges {
            if *cnt != 1 {
                continue;
            }
            brep_bnd += 1;
            if let Some(&fi) = tri_face.get(*ti) {
                if fi != usize::MAX {
                    *face_bnd.entry(fi).or_insert(0) += 1;
                }
            }
        }
        let total_edges = edges.len();
        if brep_bnd == 0 {
            continue;
        }
        n_dirty += 1;
        internal_bnd_sum += brep_bnd;

        println!(
            "\nBREP[{}] '{}' #{}: internal bnd={}/{} ({:.2}%), dirty faces={}",
            bi,
            inst.name,
            p.brep_id,
            brep_bnd,
            total_edges,
            100.0 * brep_bnd as f64 / total_edges.max(1) as f64,
            face_bnd.len()
        );

        // Top faces by bnd.
        let mut by_face: Vec<(usize, &usize)> = face_bnd.iter().map(|(k, v)| (*k, v)).collect();
        by_face.sort_by(|x, y| y.1.cmp(x.1).then(x.0.cmp(&y.0)));
        for &(fi, b) in by_face.iter().take(top) {
            if let Some(f) = inst.faces.get(fi) {
                let tris = f.triangle_range.1.saturating_sub(f.triangle_range.0);
                println!(
                    "    f{} STEP#{} {:<24} bnd={} tris={} ({:.1}% of face tris) void={}",
                    fi + 1,
                    f.step_face_id,
                    f.surface_type,
                    b,
                    tris,
                    100.0 * *b as f64 / tris.max(1) as f64,
                    f.is_void
                );
            }
        }
        if by_face.len() > top {
            println!("    ... +{} more dirty faces", by_face.len() - top);
        }

        // BREP roll-up by class.
        let mut brep_class: HashMap<&str, (usize, usize)> = HashMap::new();
        for &fi in face_bnd.keys() {
            if let Some(f) = inst.faces.get(fi) {
                let e = brep_class.entry(f.surface_type.as_str()).or_insert((0, 0));
                e.0 += face_bnd[&fi];
                e.1 += 1;
            }
        }
        let mut rc: Vec<_> = brep_class.iter().collect();
        rc.sort_by(|x, y| y.1 .0.cmp(&x.1 .0));
        let parts: Vec<String> = rc
            .iter()
            .map(|(k, (b, nf))| format!("{}={}/{}f", k, b, nf))
            .collect();
        println!("    class roll-up: {}", parts.join(", "));

        // File-level accumulation.
        for (fi, b) in &face_bnd {
            if let Some(f) = inst.faces.get(*fi) {
                let st = f.surface_type.clone();
                let tris = f.triangle_range.1.saturating_sub(f.triangle_range.0);
                let e = class.entry(st).or_insert((0, 0, 0, 0));
                e.2 += *b;
                e.3 += tris;
                e.1 += 1;
                class_brep_seen
                    .entry(f.surface_type.clone())
                    .or_default()
                    .insert(bi);
            }
        }
        for (st, _) in brep_class {
            if let Some(s) = class_brep_seen.get_mut(st) {
                s.insert(bi);
            }
        }
    }

    // Final summary.
    let mut v: Vec<(String, (usize, usize, usize, usize))> = class
        .into_iter()
        .map(|(k, mut e)| {
            e.0 = class_brep_seen
                .get(&k)
                .map(|s| s.len())
                .unwrap_or(0);
            (k, e)
        })
        .collect();
    v.sort_by(|x, y| y.1 .2.cmp(&x.1 .2).then(x.0.cmp(&y.0)));

    println!("\n=== {} SUMMARY ===", path);
    println!(
        "dirty BREP: {}, intra-BREP bnd total: {} (elapsed {:.1}s)",
        n_dirty,
        internal_bnd_sum,
        t0.elapsed().as_secs_f64()
    );
    println!("{:<28} {:>6} {:>7} {:>9} {:>9}", "surface_type", "BREP", "faces", "bnd_sum", "face_tris");
    for (k, (nb, nf, b, t)) in &v {
        println!(
            "{:<28} {:>6} {:>7} {:>9} {:>9} ({:.1}% of bnd)",
            k, nb, nf, b, t,
            100.0 * *b as f64 / internal_bnd_sum.max(1) as f64
        );
    }
}
