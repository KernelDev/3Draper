// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 KernelDev
//! s149-п.1a: T-junction forensics for the SPEEDOMETER plate class.
//! For every bnd edge of a target face: dump vertex indices/positions,
//! the partner-face edges coincident with it, any partner VERTICES lying
//! on the open segment (T-intruder), and the local chain interleaving.
//! Usage: s149_tj_probe <file> <brep_id> <face_idx_1based> [--tol D] [--max N]
use std::collections::HashMap;

fn main() {
    env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("error")).init();
    let args: Vec<String> = std::env::args().collect();
    let path = args.get(1).cloned().unwrap_or_else(|| "test/transmission_top.stp".to_string());
    let brep_id: i64 = args.get(2).and_then(|s| s.parse().ok()).unwrap_or(63306);
    let face1: usize = args.get(3).and_then(|s| s.parse().ok()).unwrap_or(1);
    let tol: f64 = args.iter().position(|a| a == "--tol")
        .and_then(|p| args.get(p + 1)).and_then(|v| v.parse().ok()).unwrap_or(1e-3);
    let maxn: usize = args.iter().position(|a| a == "--max")
        .and_then(|p| args.get(p + 1)).and_then(|v| v.parse().ok()).unwrap_or(12);

    let content = std::fs::read_to_string(&path).expect("read");
    let step_file = draper_step::parser::parse_step(&content).expect("parse");
    let (_tree, pending) = draper_step::step_structure_lazy(&step_file);
    let mut ctx = draper_step::OwnedStepConversionContext::new(step_file);

    for p in &pending {
        if p.brep_id != brep_id { continue; }
        let Some(inst) = ctx.triangulate_pending(p) else { break };
        let mesh = &inst.mesh;
        let n_tris = mesh.triangle_count();
        let fi_target = face1 - 1;

        // global edge map: key -> (count, first tri, second tri)
        let mut edges: HashMap<(u32, u32), (usize, usize, usize)> = HashMap::new();
        for (ti, tri) in mesh.triangles.iter().enumerate() {
            for k in 0..3 {
                let a = tri[k]; let b = tri[(k + 1) % 3];
                let key = if a < b { (a, b) } else { (b, a) };
                let e = edges.entry(key).or_insert((0, usize::MAX, usize::MAX));
                e.0 += 1;
                if e.1 == usize::MAX { e.1 = ti; } else if e.2 == usize::MAX { e.2 = ti; }
            }
        }
        let tri_face: Vec<usize> = {
            let mut m = vec![usize::MAX; n_tris];
            for (fi, f) in inst.faces.iter().enumerate() {
                for ti in f.triangle_range.0..f.triangle_range.1.min(n_tris) { m[ti] = fi; }
            }
            m
        };
        let pos = |v: u32| -> [f64; 3] {
            let q = mesh.vertices[v as usize];
            [q.x, q.y, q.z]
        };
        let seg_point_dist = |a: [f64; 3], b: [f64; 3], pt: [f64; 3]| -> f64 {
            let ab = [b[0]-a[0], b[1]-a[1], b[2]-a[2]];
            let ap = [pt[0]-a[0], pt[1]-a[1], pt[2]-a[2]];
            let ab2 = ab[0]*ab[0]+ab[1]*ab[1]+ab[2]*ab[2];
            let t = if ab2 < 1e-24 { 0.0 } else { ((ap[0]*ab[0]+ap[1]*ab[1]+ap[2]*ab[2]) / ab2).clamp(0.0, 1.0) };
            let q = [a[0]+t*ab[0], a[1]+t*ab[1], a[2]+t*ab[2]];
            let d = [pt[0]-q[0], pt[1]-q[1], pt[2]-q[2]];
            (d[0]*d[0]+d[1]*d[1]+d[2]*d[2]).sqrt()
        };

        // bnd edges of the target face
        let mut bnd: Vec<((u32, u32), usize)> = Vec::new(); // (key, tri)
        for (key, &(cnt, t1, _)) in edges.iter() {
            if cnt != 1 { continue; }
            if tri_face.get(t1) == Some(&fi_target) { bnd.push((*key, t1)); }
        }
        bnd.sort_by_key(|e| e.0);
        let f = &inst.faces[fi_target];
        println!("target f{} STEP#{} {} tris={} bnd_edges={}",
            fi_target + 1, f.step_face_id, f.surface_type,
            f.triangle_range.1 - f.triangle_range.0, bnd.len());

        // all edges of OTHER faces (candidates)
        let mut cand: Vec<((u32, u32), usize)> = Vec::new();
        for (key, &(cnt, t1, t2)) in edges.iter() {
            let fo = tri_face.get(t1).copied().unwrap_or(usize::MAX);
            if fo != fi_target {
                cand.push((*key, t1));
                if cnt == 2 && t2 != usize::MAX {
                    // interior edge of another face — already counted once
                    // (we only need each edge once for containment tests)
                }
            }
        }

        let mut shown = 0usize;
        // --tris mode: all triangles of a face with vertex positions
        if let Some(post) = args.iter().position(|a| a == "--tris") {
            let fi: usize = args[post + 1].parse().unwrap_or(1);
            let f = &inst.faces[fi - 1];
            let (t0, t1) = f.triangle_range;
            println!("=== face f{} STEP#{} {} tris={} range=({},{}) ===",
                fi, f.step_face_id, f.surface_type, t1 - t0, t0, t1);
            for ti in t0..t1.min(n_tris) {
                let tri = &mesh.triangles[ti];
                let pa = pos(tri[0]); let pb = pos(tri[1]); let pc = pos(tri[2]);
                println!("  tri[{}] = (v{},v{},v{}) ({:+.6},{:+.6},{:+.6})({:+.6},{:+.6},{:+.6})({:+.6},{:+.6},{:+.6})",
                    ti, tri[0], tri[1], tri[2],
                    pa[0], pa[1], pa[2], pb[0], pb[1], pb[2], pc[0], pc[1], pc[2]);
            }
            break;
        }

        // --dump-loops mode: full 3D + UV loops + uv_triangles of a face
        if let Some(posl) = args.iter().position(|a| a == "--dump-loops") {
            let fi: usize = args[posl + 1].parse().unwrap_or(1);
            let f = &inst.faces[fi - 1];
            println!("=== face f{} STEP#{} {} ===", fi, f.step_face_id, f.surface_type);
            for (li, poly) in f.outer_boundary.iter().enumerate() {
                println!("outer_3d_loop[{}] n={}", li, poly.len());
                for (i, p) in poly.iter().enumerate() {
                    println!("  3d[{}][{:>3}] = ({:+.6},{:+.6},{:+.6})", li, i, p.x, p.y, p.z);
                }
            }
            for (li, poly) in f.inner_boundaries.iter().enumerate() {
                println!("inner_3d_loop[{}] n={}", li, poly.len());
                for (i, p) in poly.iter().enumerate() {
                    println!("  i3d[{}][{:>3}] = ({:+.6},{:+.6},{:+.6})", li, i, p.x, p.y, p.z);
                }
            }
            for (li, poly) in f.outer_uv_boundary.iter().enumerate() {
                println!("outer_uv_loop[{}] n={}", li, poly.len());
                for (i, p) in poly.iter().enumerate() {
                    println!("  uv[{}][{:>3}] = ({:+.6},{:+.6})", li, i, p.u, p.v);
                }
            }
            println!("uv_triangles n={}", f.uv_triangles.len());
            for (i, t) in f.uv_triangles.iter().enumerate() {
                println!("  tri[{:>3}] = ({:+.6},{:+.6})({:+.6},{:+.6})({:+.6},{:+.6})",
                    i, t[0].u, t[0].v, t[1].u, t[1].v, t[2].u, t[2].v);
            }
            break;
        }

        // --verts v1,v2,.. mode: dump all edges + triangles touching these
        // vertices with counts and owner faces.
        if let Some(posv) = args.iter().position(|a| a == "--verts") {
            let wanted: Vec<u32> = args[posv + 1..]
                .iter()
                .take_while(|s| !s.starts_with("--"))
                .filter_map(|s| s.parse().ok())
                .collect();
            println!("=== vertex neighborhood dump ===");
            for &wv in &wanted {
                let pw = pos(wv);
                println!("\nVERTEX v{} = ({:+.6},{:+.6},{:+.6})", wv, pw[0], pw[1], pw[2]);
                let mut es: Vec<((u32, u32), usize)> = Vec::new();
                for ((ca, cb), &(cnt, t1, _t2)) in edges.iter() {
                    if *ca == wv || *cb == wv {
                        let fo1 = tri_face.get(t1).copied().unwrap_or(usize::MAX);
                        es.push(((*ca, *cb), cnt));
                        let _ = fo1;
                    }
                }
                es.sort_by_key(|(k, _)| *k);
                for ((ca, cb), cnt) in es.iter() {
                    let t1 = edges[&(*ca, *cb)].1;
                    let o1 = tri_face.get(t1).copied().unwrap_or(usize::MAX);
                    let l = {
                        let pca = pos(*ca); let pcb = pos(*cb);
                        ((pca[0]-pcb[0]).powi(2)+(pca[1]-pcb[1]).powi(2)+(pca[2]-pcb[2]).powi(2)).sqrt()
                    };
                    println!("  edge v{}-v{} count={} owner_f{} len={:.5} [{}{}]",
                        ca, cb, cnt, o1 + 1, l,
                        if *cnt == 1 { "BND" } else { "" },
                        if *cnt > 2 { "OVER" } else { "" });
                }
                // triangles touching wv
                for (ti, tri) in mesh.triangles.iter().enumerate() {
                    if tri.contains(&wv) {
                        let fo = tri_face.get(ti).copied().unwrap_or(usize::MAX);
                        let (a, b, c) = (tri[0], tri[1], tri[2]);
                        let pa = pos(a); let pb = pos(b); let pc = pos(c);
                        println!("  tri[{}] f{} = (v{},v{},v{}) ({:+.3},{:+.3},{:+.3})({:+.3},{:+.3},{:+.3})({:+.3},{:+.3},{:+.3})",
                            ti, fo + 1, a, b, c, pa[0], pa[1], pa[2], pb[0], pb[1], pb[2], pc[0], pc[1], pc[2]);
                    }
                }
            }
            break;
        }

        for ((a, b), _) in bnd.iter() {
            if shown >= maxn { break; }
            shown += 1;
            let pa = pos(*a); let pb = pos(*b);
            let len = ((pa[0]-pb[0]).powi(2) + (pa[1]-pb[1]).powi(2) + (pa[2]-pb[2]).powi(2)).sqrt();
            // partner edges whose SEGMENT comes within tol of both endpoints
            // (coincident chains) — group by face
            let mut hits: HashMap<usize, Vec<(u32, u32, f64, f64)>> = HashMap::new();
            for ((ca, cb), t) in cand.iter() {
                let fo = tri_face.get(*t).copied().unwrap_or(usize::MAX);
                let pca = pos(*ca); let pcb = pos(*cb);
                let d1 = seg_point_dist(pca, pcb, pa);
                let d2 = seg_point_dist(pca, pcb, pb);
                if d1.max(d2) < tol * 10.0 {
                    hits.entry(fo).or_default().push((*ca, *cb, d1, d2));
                }
            }
            // partner VERTICES on the OPEN segment (T-intruders)
            let mut intruders: Vec<(usize, u32, f64)> = Vec::new();
            for (key2, &(_, t1, _)) in edges.iter() {
                let fo = tri_face.get(t1).copied().unwrap_or(usize::MAX);
                if fo == fi_target { continue; }
                for &v in [key2.0, key2.1].iter() {
                    let pv = pos(v);
                    let d = seg_point_dist(pa, pb, pv);
                    if d < tol {
                        // strictly inside? endpoints distance > tol
                        let da = ((pv[0]-pa[0]).powi(2)+(pv[1]-pa[1]).powi(2)+(pv[2]-pa[2]).powi(2)).sqrt();
                        let db = ((pv[0]-pb[0]).powi(2)+(pv[1]-pb[1]).powi(2)+(pv[2]-pb[2]).powi(2)).sqrt();
                        if da > tol && db > tol {
                            if !intruders.iter().any(|(_, iv, _)| *iv == v) {
                                intruders.push((fo, v, d));
                            }
                        }
                    }
                }
            }
            println!("\nbnd[{}] v{}({:+.6},{:+.6},{:+.6}) - v{}({:+.6},{:+.6},{:+.6}) len={:.5}",
                shown - 1, a, pa[0], pa[1], pa[2], b, pb[0], pb[1], pb[2], len);
            let mut fos: Vec<usize> = hits.keys().copied().collect();
            fos.sort();
            for fo in fos {
                let hf = &inst.faces[fo];
                let hs = &hits[&fo];
                hs.iter().for_each(|(ca, cb, d1, d2)| {
                    let pca = pos(*ca); let pcb = pos(*cb);
                    let l2 = ((pca[0]-pcb[0]).powi(2)+(pca[1]-pcb[1]).powi(2)+(pca[2]-pcb[2]).powi(2)).sqrt();
                    println!("  partner f{} STEP#{} edge v{}-v{} len={:.5} d_ends=({:.2e},{:.2e}){}{}",
                        fo + 1, hf.step_face_id, ca, cb, l2, d1, d2,
                        if *ca == *a || *ca == *b { " [SHARES-A/B]" } else { "" },
                        if *cb == *a || *cb == *b { " [SHARES-A/B]" } else { "" });
                });
            }
            for (fo, v, d) in intruders.iter() {
                let pv = pos(*v);
                let hf = &inst.faces[*fo];
                println!("  T-INTRUDER on open segment: f{} STEP#{} v{}({:+.6},{:+.6},{:+.6}) dist={:.2e}",
                    fo + 1, hf.step_face_id, v, pv[0], pv[1], pv[2], d);
            }
        }
        break;
    }
}
