// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 KernelDev
//! s144-п.1c: per-face bnd census of one BREP at an optional LOD
//! (the census tool has no --lod). Usage: s144_face_bnd <file> <brep_id> [--lod F]
use std::collections::HashMap;

fn main() {
    env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("error")).init();
    let args: Vec<String> = std::env::args().collect();
    let path = args.get(1).cloned().unwrap_or_else(|| "test/transmission_top.stp".to_string());
    let brep_id: i64 = args.get(2).and_then(|s| s.parse().ok()).unwrap_or(57938);
    let lod: Option<f64> = args.iter().position(|a| a == "--lod")
        .and_then(|pos| args.get(pos + 1)).and_then(|v| v.parse().ok());

    let content = std::fs::read_to_string(&path).expect("read");
    let step_file = draper_step::parser::parse_step(&content).expect("parse");
    let (_tree, pending) = draper_step::step_structure_lazy(&step_file);
    let mut ctx = match lod {
        Some(l) => draper_step::OwnedStepConversionContext::new_with_lod(step_file, l),
        None => draper_step::OwnedStepConversionContext::new(step_file),
    };

    for p in &pending {
        if p.brep_id != brep_id { continue; }
        let Some(inst) = ctx.triangulate_pending(p) else { break };
        let mesh = &inst.mesh;
        let n_tris = mesh.triangle_count();
        let mut edges: HashMap<(u32, u32), (usize, usize)> = HashMap::new();
        for (ti, tri) in mesh.triangles.iter().enumerate() {
            for k in 0..3 {
                let a = tri[k]; let b = tri[(k + 1) % 3];
                let key = if a < b { (a, b) } else { (b, a) };
                let e = edges.entry(key).or_insert((0, ti));
                e.0 += 1;
            }
        }
        let tri_face: Vec<usize> = {
            let mut m = vec![usize::MAX; n_tris];
            for (fi, f) in inst.faces.iter().enumerate() {
                for ti in f.triangle_range.0..f.triangle_range.1.min(n_tris) { m[ti] = fi; }
            }
            m
        };
        let mut face_bnd: HashMap<usize, usize> = HashMap::new();
        let mut total = 0usize;
        for ((_, _), (cnt, ti)) in &edges {
            if *cnt == 1 {
                total += 1;
                if let Some(&fi) = tri_face.get(*ti) {
                    if fi != usize::MAX { *face_bnd.entry(fi).or_insert(0) += 1; }
                }
            }
        }
        println!("BREP #{} '{}' — {} faces, {} tris, bnd total = {}", p.brep_id, inst.name, inst.faces.len(), n_tris, total);
        let mut v: Vec<(usize, usize)> = face_bnd.into_iter().collect();
        v.sort_by(|x, y| y.1.cmp(&x.1).then(x.0.cmp(&y.0)));
        for (fi, b) in &v {
            let f = &inst.faces[*fi];
            let tris = f.triangle_range.1 - f.triangle_range.0;
            println!("  f{} STEP#{} {:<10} bnd={} tris={}", fi + 1, f.step_face_id, f.surface_type, b, tris);
        }
        // rim-pair: nearest other-face edge distance per bnd edge (mid-point prefilter)
        let seg_point_dist = |a: [f64; 3], b: [f64; 3], p: [f64; 3]| -> f64 {
            let ab = [b[0]-a[0], b[1]-a[1], b[2]-a[2]];
            let ap = [p[0]-a[0], p[1]-a[1], p[2]-a[2]];
            let ab2 = ab[0]*ab[0]+ab[1]*ab[1]+ab[2]*ab[2];
            let t = if ab2 < 1e-24 { 0.0 } else { ((ap[0]*ab[0]+ap[1]*ab[1]+ap[2]*ab[2]) / ab2).clamp(0.0, 1.0) };
            let q = [a[0]+t*ab[0], a[1]+t*ab[1], a[2]+t*ab[2]];
            let d = [p[0]-q[0], p[1]-q[1], p[2]-q[2]];
            (d[0]*d[0]+d[1]*d[1]+d[2]*d[2]).sqrt()
        };
        for (fi, _) in v.iter().take(6) {
            let fi_target = *fi;
            let mut bnd_edges: Vec<([f64;3],[f64;3])> = Vec::new();
            let mut cand: Vec<([f64;3],[f64;3],usize)> = Vec::new();
            for ((a, b), (cnt, ti)) in &edges {
                let fo = tri_face.get(*ti).copied().unwrap_or(usize::MAX);
                let va = mesh.vertices[*a as usize];
                let vb = mesh.vertices[*b as usize];
                if *cnt == 1 && fo == fi_target {
                    bnd_edges.push(([va.x,va.y,va.z],[vb.x,vb.y,vb.z]));
                } else if fo != fi_target {
                    cand.push(([va.x,va.y,va.z],[vb.x,vb.y,vb.z],fo));
                }
            }
            let mut dists: Vec<f64> = Vec::new();
            for (ta, tb) in &bnd_edges {
                let mut best = f64::MAX;
                for (ca, cb, _) in &cand {
                    let d = seg_point_dist(*ca, *cb, *ta).min(seg_point_dist(*ca, *cb, *tb));
                    if d < best { best = d; }
                }
                dists.push(best);
            }
            if dists.is_empty() { continue; }
            dists.sort_by(|x, y| x.partial_cmp(y).unwrap());
            let f = &inst.faces[fi_target];
            println!("  f{} STEP#{} {}: nearest-partner dist over {} bnd: min={:.3e} p50={:.3e} max={:.3e}",
                fi_target+1, f.step_face_id, f.surface_type, dists.len(), dists[0],
                dists[dists.len()/2], dists[dists.len()-1]);
            for (ta, tb) in bnd_edges.iter().take(4) {
                println!("    bnd edge: ({:+.3},{:+.3},{:+.3})-({:+.3},{:+.3},{:+.3}) len={:.4}",
                    ta[0], ta[1], ta[2], tb[0], tb[1], tb[2],
                    ((ta[0]-tb[0]).powi(2)+(ta[1]-tb[1]).powi(2)+(ta[2]-tb[2]).powi(2)).sqrt());
            }
        }
        break;
    }
}
