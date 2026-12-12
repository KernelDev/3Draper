// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 KernelDev
//! s142 forensics: emission UV domains of ALL faces of a BREP + pair-level
//! vertex audit for the "coincident arcs not welded" class (BOOT GROUP B).
//!
//! 1. Default mode: for every face print surface, tris, bnd count and the
//!    EMISSION UV domain (min/max over uv_triangles) — reveals which faces
//!    overlap (duplicate patches) vs tile (complementary patches).
//! 2. --pair A B: for every boundary-edge endpoint of face A, distance to
//!    the nearest VERTEX of face B (not edge!), plus exact-match count —
//!    separates "bit-identical vertices not deduped" (cache bug) from
//!    "vertices at different parameters" (divergent tessellation) from
//!    "no partner vertices at all" (missing-face class).
//!
//! Usage: s142_face_domain <file> <brep_id> [--pair <faceA> <faceB>]

use std::collections::HashMap;

fn main() {
    env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("error")).init();

    let args: Vec<String> = std::env::args().collect();
    let path = args
        .get(1)
        .cloned()
        .unwrap_or_else(|| "test/transmission_top.stp".to_string());
    let brep_id: i64 = args.get(2).and_then(|s| s.parse().ok()).unwrap_or(7617);
    let pair: Option<(usize, usize)> = args
        .iter()
        .position(|a| a == "--pair")
        .and_then(|pos| {
            let a = args.get(pos + 1)?.parse::<usize>().ok()?;
            let b = args.get(pos + 2)?.parse::<usize>().ok()?;
            Some((a, b))
        });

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

        // edge -> use count (+ one owner tri)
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

        if let Some((fa, fb)) = pair {
            // ── pair mode: bnd endpoints of A vs vertices of B ──
            let fi_a = fa - 1;
            let fi_b = fb - 1;
            let (Some(_), Some(_)) = (inst.faces.get(fi_a), inst.faces.get(fi_b)) else {
                eprintln!("no face {} or {}", fa, fb);
                return;
            };
            // face B vertex set (mesh indices)
            let mut bverts: Vec<u32> = Vec::new();
            let mut bseen = std::collections::HashSet::new();
            for ti in inst.faces[fi_b].triangle_range.0..inst.faces[fi_b].triangle_range.1.min(n_tris) {
                for &v in &mesh.triangles[ti] {
                    if bseen.insert(v) {
                        bverts.push(v);
                    }
                }
            }
            // face A bnd edges (owner = A, cnt == 1)
            let mut bnd_pts: Vec<(u32, u32)> = Vec::new(); // (endpoint, edge key)
            for ((a, b), (cnt, ti)) in &edges {
                if *cnt != 1 || tri_face.get(*ti).copied().unwrap_or(usize::MAX) != fi_a {
                    continue;
                }
                bnd_pts.push((*a, *b));
                bnd_pts.push((*b, *a));
            }
            println!(
                "pair: f{} bnd edges={} endpoints={} | f{} verts={}",
                fa,
                bnd_pts.len() / 2,
                bnd_pts.len(),
                fb,
                bverts.len()
            );
            // emission domains
            for (fl, fi) in [(fa, fi_a), (fb, fi_b)] {
                let f = &inst.faces[fi];
                let (mut umin, mut umax, mut vmin, mut vmax) = (f64::MAX, f64::MIN, f64::MAX, f64::MIN);
                for t in &f.uv_triangles {
                    for p in t {
                        umin = umin.min(p.u);
                        umax = umax.max(p.u);
                        vmin = vmin.min(p.v);
                        vmax = vmax.max(p.v);
                    }
                }
                println!(
                    "  f{} STEP#{} {} tris={} emission UV: u=[{:.4},{:.4}] v=[{:.4},{:.4}]",
                    fl,
                    f.step_face_id,
                    f.surface_type,
                    f.triangle_range.1.min(n_tris) - f.triangle_range.0,
                    umin,
                    umax,
                    vmin,
                    vmax
                );
            }
            // nearest B vertex per A endpoint + exact count
            let mut dists: Vec<f64> = Vec::new();
            let mut exact = 0usize;
            let mut near: Vec<(u32, f64, f64)> = Vec::new(); // (mesh vertex, dist, spare)
            for &(pt, _ek) in &bnd_pts {
                let vp = mesh.vertices[pt as usize];
                let mut best = f64::MAX;
                let mut best_bv = u32::MAX;
                for &bv in &bverts {
                    let w = mesh.vertices[bv as usize];
                    let dx = w.x - vp.x;
                    let dy = w.y - vp.y;
                    let dz = w.z - vp.z;
                    let d = (dx * dx + dy * dy + dz * dz).sqrt();
                    if d < best {
                        best = d;
                        best_bv = bv;
                    }
                }
                if best == 0.0 {
                    exact += 1;
                }
                dists.push(best);
                near.push((pt, best, 0.0));
            }
            dists.sort_by(|x, y| x.partial_cmp(y).unwrap());
            let q = |fr: f64| dists[(fr * (dists.len() - 1) as f64).round() as usize];
            println!(
                "  A-endpoint -> nearest B-VERTEX distance: exact={} min={:.3e} p10={:.3e} p50={:.3e} p90={:.3e} max={:.3e}",
                exact,
                dists[0],
                q(0.1),
                q(0.5),
                q(0.9),
                dists[dists.len() - 1]
            );
            // dump the 8 smallest and 8 largest (vertex idx, dist)
            dists.clear();
            let mut indexed: Vec<(u32, f64)> = near.iter().map(|(p, d, _)| (*p, *d)).collect();
            indexed.sort_by(|x, y| x.1.partial_cmp(&y.1).unwrap());
            println!("  closest 8 (mesh_vtx, dist):");
            for (p, d) in indexed.iter().take(8) {
                let v = mesh.vertices[*p as usize];
                println!("    v{} ({:.4},{:.4},{:.4}) d={:.3e}", p, v.x, v.y, v.z, d);
            }
            println!("  farthest 4:");
            for (p, d) in indexed.iter().rev().take(4) {
                let v = mesh.vertices[*p as usize];
                println!("    v{} ({:.4},{:.4},{:.4}) d={:.3e}", p, v.x, v.y, v.z, d);
            }
            // ── wall chain diff (TOPOLOGY-ONLY, no uv alignment): for each
            // A-bnd edge, its endpoints are wall points; collect B's face
            // vertices near them; print both chains sorted along the arc.
            {
                // A's distinct bnd endpoints + their positions
                let mut a_pts: Vec<(u32, [f64; 3])> = Vec::new();
                {
                    let mut seen = std::collections::HashSet::new();
                    for &(pt, _ek) in &bnd_pts {
                        if seen.insert(pt) {
                            let v = mesh.vertices[pt as usize];
                            a_pts.push((pt, [v.x, v.y, v.z]));
                        }
                    }
                }
                // split A's pts into 2 arcs by proximity to the two corner
                // vertices: use the farthest pair among a_pts as arc anchors
                // (simpler: cluster by the direction from the arc — here we
                // know arcs lie in z=0 plane; cluster by (x,y) quadrant sign
                // relative to the arc center = average).
                // Instead: per-A-point nearest-B-vertex pairs -> dump chain.
                // B's face vertices (topology only)
                let mut b_pos: Vec<(u32, [f64; 3])> = Vec::new();
                {
                    let f = &inst.faces[fi_b];
                    let mut seen = std::collections::HashSet::new();
                    for ti in f.triangle_range.0..f.triangle_range.1.min(n_tris) {
                        for &v in &mesh.triangles[ti] {
                            if seen.insert(v) {
                                let p = mesh.vertices[v as usize];
                                b_pos.push((v, [p.x, p.y, p.z]));
                            }
                        }
                    }
                }
                // for each A point: the nearest B point; dump (A idx, A pos, B idx, B pos, dist)
                let mut rows: Vec<(u32, [f64; 3], u32, [f64; 3], f64)> = Vec::new();
                for &(ai, ap) in &a_pts {
                    let mut best = f64::MAX;
                    let mut bj = u32::MAX;
                    for &(biv, bp) in &b_pos {
                        let d = (bp[0] - ap[0]).powi(2) + (bp[1] - ap[1]).powi(2) + (bp[2] - ap[2]).powi(2);
                        if d < best {
                            best = d;
                            bj = biv;
                        }
                    }
                    let bp = b_pos.iter().find(|(v, _)| *v == bj).unwrap().1;
                    rows.push((ai, ap, bj, bp, best.sqrt()));
                }
                rows.sort_by(|x, y| {
                    x.1[2]
                        .partial_cmp(&y.1[2])
                        .unwrap_or(std::cmp::Ordering::Equal)
                        .then(x.1[1].partial_cmp(&y.1[1]).unwrap_or(std::cmp::Ordering::Equal))
                        .then(x.1[0].partial_cmp(&y.1[0]).unwrap_or(std::cmp::Ordering::Equal))
                });
                println!("  A wall points ({} distinct) with nearest B vertex:", rows.len());
                for (ai, ap, bj, bp, d) in rows.iter() {
                    println!(
                        "    A v{} ({:8.4},{:8.4},{:8.4}) <- B v{} ({:8.4},{:8.4},{:8.4}) d={:.3e}",
                        ai, ap[0], ap[1], ap[2], bj, bp[0], bp[1], bp[2], d
                    );
                }
            }
            // u/v histograms (24 bins over emission domain) of ALL uv tris
            for (fl, fi) in [(fa, fi_a), (fb, fi_b)] {
                let f = &inst.faces[fi];
                let (mut umin, mut umax, mut vmin, mut vmax) = (f64::MAX, f64::MIN, f64::MAX, f64::MIN);
                for t in &f.uv_triangles {
                    for p in t {
                        umin = umin.min(p.u);
                        umax = umax.max(p.u);
                        vmin = vmin.min(p.v);
                        vmax = vmax.max(p.v);
                    }
                }
                let nb = 24usize;
                let span = |lo: f64, hi: f64, x: f64| -> usize {
                    (((x - lo) / (hi - lo) * nb as f64).floor() as usize).min(nb - 1)
                };
                let mut uh = vec![0usize; nb];
                let mut vh = vec![0usize; nb];
                for t in &f.uv_triangles {
                    for p in t {
                        uh[span(umin, umax, p.u)] += 1;
                        vh[span(vmin, vmax, p.v)] += 1;
                    }
                }
                println!(
                    "  f{} STEP#{} u-histo ({} bins over [{:.4},{:.4}]):",
                    fl, f.step_face_id, nb, umin, umax
                );
                println!("    {}", uh.iter().map(|c| c.to_string()).collect::<Vec<_>>().join(" "));
                println!(
                    "  f{} STEP#{} v-histo ({} bins over [{:.4},{:.4}]):",
                    fl, f.step_face_id, nb, vmin, vmax
                );
                println!("    {}", vh.iter().map(|c| c.to_string()).collect::<Vec<_>>().join(" "));
            }
            break;
        }

        // ── default mode: all-face domain table ──
        println!(
            "BREP {} '{}': {} faces, {} tris",
            brep_id,
            inst.name,
            inst.faces.len(),
            n_tris
        );
        let mut per_face_bnd: HashMap<usize, usize> = HashMap::new();
        for ((_a, _b), (cnt, ti)) in &edges {
            if *cnt == 1 {
                let fi = tri_face.get(*ti).copied().unwrap_or(usize::MAX);
                if fi != usize::MAX {
                    *per_face_bnd.entry(fi).or_insert(0) += 1;
                }
            }
        }
        println!(
            "{:>3} {:>8} {:<10} {:>6} {:>5} {:>24}",
            "f", "STEP#", "surf", "tris", "bnd", "emission UV domain"
        );
        for (fi, f) in inst.faces.iter().enumerate() {
            let (mut umin, mut umax, mut vmin, mut vmax) = (f64::MAX, f64::MIN, f64::MAX, f64::MIN);
            for t in &f.uv_triangles {
                for p in t {
                    umin = umin.min(p.u);
                    umax = umax.max(p.u);
                    vmin = vmin.min(p.v);
                    vmax = vmax.max(p.v);
                }
            }
            let dom = if f.uv_triangles.is_empty() {
                "-".to_string()
            } else {
                format!("u=[{:.4},{:.4}] v=[{:.4},{:.4}]", umin, umax, vmin, vmax)
            };
            println!(
                "{:>3} {:>8} {:<10} {:>6} {:>5} {}",
                fi + 1,
                f.step_face_id,
                f.surface_type,
                f.triangle_range.1.min(n_tris) - f.triangle_range.0,
                per_face_bnd.get(&fi).copied().unwrap_or(0),
                dom
            );
        }
        break;
    }
}
