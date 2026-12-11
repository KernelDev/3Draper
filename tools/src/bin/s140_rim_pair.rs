// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 KernelDev
//! s140 forensics: who lives across the surviving boundary edges?
//!
//! For every boundary edge of a dirty face, find the CLOSEST edge of a
//! DIFFERENT face (point-to-segment distance in 3D) and report the
//! partner face + distance histogram. This attributes the hole class to
//! its cross-face contract partner (or shows there is NONE nearby —
//! open-shell / missing-face class).
//!
//! Usage: s140_rim_pair <file.stp> <brep_id> <face_idx_1based> [--max-dist D]

use std::collections::HashMap;

fn seg_point_dist(a: [f64; 3], b: [f64; 3], p: [f64; 3]) -> f64 {
    let ab = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    let ap = [p[0] - a[0], p[1] - a[1], p[2] - a[2]];
    let ab2 = ab[0]*ab[0] + ab[1]*ab[1] + ab[2]*ab[2];
    let t = if ab2 < 1e-24 { 0.0 } else { (ap[0]*ab[0] + ap[1]*ab[1] + ap[2]*ab[2]) / ab2 };
    let t = t.clamp(0.0, 1.0);
    let q = [a[0] + t*ab[0], a[1] + t*ab[1], a[2] + t*ab[2]];
    let d = [p[0]-q[0], p[1]-q[1], p[2]-q[2]];
    (d[0]*d[0] + d[1]*d[1] + d[2]*d[2]).sqrt()
}

fn main() {
    env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("error")).init();

    let args: Vec<String> = std::env::args().collect();
    let path = args.get(1).cloned().unwrap_or_else(|| "test/transmission_top.stp".to_string());
    let brep_id: i64 = args.get(2).and_then(|s| s.parse().ok()).unwrap_or(7617);
    let face1: usize = args.get(3).and_then(|s| s.parse().ok()).unwrap_or(39);
    let max_dist: f64 = args
        .iter()
        .position(|a| a == "--max-dist")
        .and_then(|pos| args.get(pos + 1))
        .and_then(|v| v.parse().ok())
        .unwrap_or(2.0);

    let content = std::fs::read_to_string(&path).expect("read");
    let step_file = draper_step::parser::parse_step(&content).expect("parse");
    let (_tree, pending) = draper_step::step_structure_lazy(&step_file);
    let mut ctx = draper_step::OwnedStepConversionContext::new(step_file);

    for p in &pending {
        if p.brep_id != brep_id {
            continue;
        }
        let Some(inst) = ctx.triangulate_pending(p) else { break };
        let mesh = &inst.mesh;
        let n_tris = mesh.triangle_count();

        // edge -> (use count, one owning triangle)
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
        let tri_face: Vec<usize> = {
            let mut m = vec![usize::MAX; n_tris];
            for (fi, f) in inst.faces.iter().enumerate() {
                for ti in f.triangle_range.0..f.triangle_range.1.min(n_tris) {
                    m[ti] = fi;
                }
            }
            m
        };

        let fi_target = face1 - 1;
        let Some(f) = inst.faces.get(fi_target) else { eprintln!("no face {}", face1); return; };
        println!(
            "target f{} STEP#{} {} (tris={})",
            face1, f.step_face_id, f.surface_type,
            f.triangle_range.1 - f.triangle_range.0
        );

        // target boundary edges (owner = target face)
        let mut bnd_edges: Vec<([f64;3],[f64;3])> = Vec::new();
        // candidate edges: EVERY edge whose owner face != target
        let mut cand: Vec<([f64;3],[f64;3],usize)> = Vec::new();
        for ((a, b), (cnt, ti)) in &edges {
            let fi_o = tri_face.get(*ti).copied().unwrap_or(usize::MAX);
            let va = mesh.vertices[*a as usize];
            let vb = mesh.vertices[*b as usize];
            if *cnt == 1 && fi_o == fi_target {
                bnd_edges.push(([va.x, va.y, va.z], [vb.x, vb.y, vb.z]));
            } else if fi_o != fi_target {
                cand.push(([va.x, va.y, va.z], [vb.x, vb.y, vb.z], fi_o));
            }
        }
        println!("target bnd edges: {}, candidate other-face edges: {}", bnd_edges.len(), cand.len());

        // for each target bnd edge: nearest candidate edge distance + partner
        let mut partner_count: HashMap<usize, usize> = HashMap::new();
        let mut dists: Vec<f64> = Vec::new();
        for (ta, tb) in &bnd_edges {
            let mid_t = [(ta[0]+tb[0])*0.5, (ta[1]+tb[1])*0.5, (ta[2]+tb[2])*0.5];
            let mut best = f64::MAX;
            let mut best_fi = usize::MAX;
            for (ca, cb, fi) in &cand {
                let mid_c = [(ca[0]+cb[0])*0.5, (ca[1]+cb[1])*0.5, (ca[2]+cb[2])*0.5];
                let dx = mid_c[0]-mid_t[0];
                let dy = mid_c[1]-mid_t[1];
                let dz = mid_c[2]-mid_t[2];
                let m2 = (dx*dx + dy*dy + dz*dz).sqrt();
                // both edge half-lengths bounded by 2*max_dist skip
                if m2 > best + 8.0*max_dist { continue; }
                let d = seg_point_dist(*ca, *cb, *ta).min(seg_point_dist(*ca, *cb, *tb));
                if d < best { best = d; best_fi = *fi; }
            }
            dists.push(best);
            if best <= max_dist && best_fi != usize::MAX {
                *partner_count.entry(best_fi).or_insert(0) += 1;
            }
        }
        dists.sort_by(|x, y| x.partial_cmp(y).unwrap());
        let q = |fr: f64| dists[(fr * (dists.len()-1) as f64).round() as usize];
        println!(
            "nearest-other-face-edge distance: min={:.3e} p10={:.3e} p50={:.3e} p90={:.3e} max={:.3e}",
            dists[0], q(0.1), q(0.5), q(0.9), dists[dists.len()-1]
        );
        let mut pcs: Vec<(usize, usize)> = partner_count.into_iter().collect();
        pcs.sort_by(|x, y| y.1.cmp(&x.1));
        println!("partners within {:.2} ({} of {} bnd edges attributed):", max_dist,
            pcs.iter().map(|(_, n)| n).sum::<usize>(), bnd_edges.len());
        for (fi, n) in pcs.iter().take(10) {
            if let Some(f) = inst.faces.get(*fi) {
                println!(
                    "  f{} STEP#{} {:<20} {} bnd edges",
                    fi + 1, f.step_face_id, f.surface_type, n
                );
            }
        }
        break;
    }
}
