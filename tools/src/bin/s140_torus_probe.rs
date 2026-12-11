// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 KernelDev
//! s140-п.1 forensics: UV structure of the surviving Torus-class boundary
//! edges (BOOT #7617 family). For each dirty face of a target BREP:
//!   - dump surface params (torus radii / UV domain),
//!   - map every boundary edge to its UV segment (via FaceInfo::uv_triangles
//!     aligned with the owning triangle's vertex order),
//!   - histogram the boundary-edge endpoint UVs by u and by v (binned) to
//!     reveal ring-ladder strips (holes at constant u/v rows) vs seam
//!     columns vs scattered noise.
//! Usage: s140_torus_probe <file.stp> <brep_id> [face_idx_1based ...]

use std::collections::HashMap;

use draper_geometry::Surface;

fn main() {
    env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("error")).init();

    let args: Vec<String> = std::env::args().collect();
    let path = args.get(1).cloned().unwrap_or_else(|| "test/transmission_top.stp".to_string());
    let brep_id: i64 = args.get(2).and_then(|s| s.parse().ok()).unwrap_or(7617);
    let face_filter: Vec<usize> = args
        .iter()
        .skip(3)
        .filter(|s| s.parse::<usize>().is_ok())
        .filter_map(|s| s.parse().ok())
        .collect();
    let dump_edges = args.iter().any(|a| a == "--dump-edges");

    let content = std::fs::read_to_string(&path).expect("read");
    let step_file = draper_step::parser::parse_step(&content).expect("parse");
    let (_tree, pending) = draper_step::step_structure_lazy(&step_file);
    let mut ctx = draper_step::OwnedStepConversionContext::new(step_file);

    let mut shown = 0;
    for p in &pending {
        if p.brep_id != brep_id {
            continue;
        }
        let Some(inst) = ctx.triangulate_pending(p) else {
            eprintln!("BREP {} failed to triangulate", brep_id);
            continue;
        };
        let mesh = &inst.mesh;
        let n_tris = mesh.triangle_count();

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

        // face lookup table
        let tri_face: Vec<usize> = {
            let mut m = vec![usize::MAX; n_tris];
            for (fi, f) in inst.faces.iter().enumerate() {
                for ti in f.triangle_range.0..f.triangle_range.1.min(n_tris) {
                    m[ti] = fi;
                }
            }
            m
        };

        // collect per-face bnd (edge, uv-segment)
        let mut face_bnd: HashMap<usize, Vec<([f64; 2], [f64; 2], f64)>> = HashMap::new();
        for ((a, b), (cnt, ti)) in &edges {
            if *cnt != 1 {
                continue;
            }
            let fi = *tri_face.get(*ti).unwrap_or(&usize::MAX);
            if fi == usize::MAX {
                continue;
            }
            let Some(f) = inst.faces.get(fi) else { continue };
            let local = ti.saturating_sub(f.triangle_range.0);
            let Some(uvt) = f.uv_triangles.get(local) else { continue };
            // find edge position in the triangle (ordered both ways)
            let tri = &mesh.triangles[*ti];
            let mut uvseg = None;
            for k in 0..3 {
                let va = tri[k];
                let vb = tri[(k + 1) % 3];
                if (va == *a && vb == *b) || (va == *b && vb == *a) {
                    uvseg = Some(([uvt[k].u, uvt[k].v], [uvt[(k + 1) % 3].u, uvt[(k + 1) % 3].v]));
                    break;
                }
            }
            if let Some((p0, p1)) = uvseg {
                let dx = p0[0] - p1[0];
                let dy = p0[1] - p1[1];
                face_bnd.entry(fi).or_default().push((p0, p1, (dx * dx + dy * dy).sqrt()));
            }
        }

        let mut fis: Vec<usize> = face_bnd.keys().copied().collect();
        fis.sort_by_key(|fi| std::cmp::Reverse(face_bnd[fi].len()));
        for fi in fis {
            let f = &inst.faces[fi];
            if !face_filter.is_empty() && !face_filter.contains(&(fi + 1)) {
                continue;
            }
            let bnd = &face_bnd[&fi];
            println!(
                "\n=== f{} STEP#{} {} bnd={} uv_tris={}",
                fi + 1,
                f.step_face_id,
                f.surface_type,
                bnd.len(),
                f.uv_triangles.len()
            );
            // s139 lesson-1 N-2 forensics on the FINAL face mesh:
            // used_verts - 2 == tris  <=>  face collapsed to ONE simple
            // polygon (all lattice points absorbed into the earcutr rim).
            {
                let mut used: std::collections::HashSet<u32> = std::collections::HashSet::new();
                for ti in f.triangle_range.0..f.triangle_range.1.min(n_tris) {
                    for &v in &mesh.triangles[ti] {
                        used.insert(v);
                    }
                }
                let nv = used.len();
                let nt = f.triangle_range.1.saturating_sub(f.triangle_range.0);
                if nv >= 3 {
                    println!(
                        "  N-2 check: used_verts={} tris={} verts-2={} delta={}{}",
                        nv, nt, nv - 2, (nv as i64 - 2) - nt as i64,
                        if nv - 2 == nt { "  <== ONE SIMPLE POLYGON (spike-chain absorbed the lattice)" } else { "" }
                    );
                }
            }
            match &f.surface {
                Surface::Torus(t) => println!(
                    "  torus: major={:.4} minor={:.4} center=({:.3},{:.3},{:.3}) axis=({:.3},{:.3},{:.3})",
                    t.major_radius, t.minor_radius,
                    t.center.x, t.center.y, t.center.z,
                    t.axis.x, t.axis.y, t.axis.z
                ),
                Surface::Plane(_) => println!("  plane"),
                Surface::Cylinder(c) => println!(
                    "  cylinder r={:.4} center=({:.3},{:.3},{:.3})",
                    c.radius, c.origin.x, c.origin.y, c.origin.z
                ),
                _ => println!("  (surface params skipped)"),
            }
            // 3D bbox of the boundary vertices of this face
            {
                let mut lo = [f64::MAX; 3];
                let mut hi = [f64::MIN; 3];
                let mut cnt = 0usize;
                let bnd_keys: Vec<&(u32, u32)> = edges
                    .iter()
                    .filter(|(_, (c, ti))| *c == 1 && tri_face.get(*ti) == Some(&fi))
                    .map(|(k, _)| k)
                    .collect();
                for k in bnd_keys {
                    for vi in [k.0, k.1] {
                        if let Some(v) = mesh.vertices.get(vi as usize) {
                            lo[0] = lo[0].min(v.x); hi[0] = hi[0].max(v.x);
                            lo[1] = lo[1].min(v.y); hi[1] = hi[1].max(v.y);
                            lo[2] = lo[2].min(v.z); hi[2] = hi[2].max(v.z);
                            cnt += 1;
                        }
                    }
                }
                if cnt > 0 {
                    println!(
                        "  bnd 3D bbox: [{:.3},{:.3},{:.3}] .. [{:.3},{:.3},{:.3}] ({} edge endpoints)",
                        lo[0], lo[1], lo[2], hi[0], hi[1], hi[2], cnt
                    );
                }
            }
            // domain extent
            let mut umin = f64::MAX; let mut umax = f64::MIN;
            let mut vmin = f64::MAX; let mut vmax = f64::MIN;
            for t in &f.uv_triangles {
                for p in t {
                    umin = umin.min(p.u); umax = umax.max(p.u);
                    vmin = vmin.min(p.v); vmax = vmax.max(p.v);
                }
            }
            println!("  emission UV domain: u=[{:.4},{:.4}] v=[{:.4},{:.4}]", umin, umax, vmin, vmax);

            // Histogram of bnd endpoints by u and v (24 bins over the domain).
            let span_u = (umax - umin).max(1e-9);
            let span_v = (vmax - vmin).max(1e-9);
            let nb = 24;
            let mut hu = vec![0usize; nb];
            let mut hv = vec![0usize; nb];
            let mut u_samples = Vec::new();
            let mut v_samples = Vec::new();
            for (p0, p1, _) in bnd {
                for p in [p0, p1] {
                    let bu = (((p[0] - umin) / span_u * nb as f64).floor() as isize).clamp(0, nb as isize - 1) as usize;
                    let bv = (((p[1] - vmin) / span_v * nb as f64).floor() as isize).clamp(0, nb as isize - 1) as usize;
                    hu[bu] += 1;
                    hv[bv] += 1;
                    u_samples.push(p[0]);
                    v_samples.push(p[1]);
                }
            }
            println!("  u-histogram ({} bins over domain):", nb);
            println!("    {}", hu.iter().map(|c| c.to_string()).collect::<Vec<_>>().join(" "));
            println!("  v-histogram:");
            println!("    {}", hv.iter().map(|c| c.to_string()).collect::<Vec<_>>().join(" "));
            u_samples.sort_by(|x, y| x.partial_cmp(y).unwrap());
            v_samples.sort_by(|x, y| y.partial_cmp(x).unwrap());
            let q = |s: &[f64], f: f64| s[(f * (s.len() - 1) as f64).round() as usize];
            if !u_samples.is_empty() {
                println!(
                    "  u-samples: n={} min={:.4} p50={:.4} max={:.4} | v-samples: p50={:.4}",
                    u_samples.len(), u_samples[0], q(&u_samples, 0.5), u_samples[u_samples.len()-1], q(&v_samples, 0.5)
                );
            }
            // UV length spectrum of the bnd segments
            let mut lens: Vec<f64> = bnd.iter().map(|(_, _, l)| *l).collect();
            lens.sort_by(|x, y| x.partial_cmp(y).unwrap());
            if !lens.is_empty() {
                println!(
                    "  bnd UV segment length: min={:.4e} p50={:.4e} max={:.4e}",
                    lens[0], q(&lens, 0.5), lens[lens.len()-1]
                );
            }
            // Orientation split: |du| vs |dv| of each bnd segment
            let mut n_u_dir = 0usize;
            let mut n_v_dir = 0usize;
            let mut n_diag = 0usize;
            for (p0, p1, _) in bnd {
                let du = (p0[0] - p1[0]).abs();
                let dv = (p0[1] - p1[1]).abs();
                if du > 3.0 * dv { n_u_dir += 1; }
                else if dv > 3.0 * du { n_v_dir += 1; }
                else { n_diag += 1; }
            }
            println!(
                "  bnd orientation: along-u={} along-v={} diagonal/short={}",
                n_u_dir, n_v_dir, n_diag
            );
            // sample bnd vertices at each v-extreme (first 6 by v order)
            let mut pts: Vec<[f64; 2]> = bnd
                .iter()
                .flat_map(|(p0, p1, _)| [*p0, *p1])
                .collect();
            pts.sort_by(|x, y| x[1].partial_cmp(&y[1]).unwrap());
            let mut low_s: Vec<String> = Vec::new();
            for p in pts.iter().take(4) {
                low_s.push(format!("({:.3},{:.3})", p[0], p[1]));
            }
            let mut high_s: Vec<String> = Vec::new();
            for p in pts.iter().rev().take(4) {
                high_s.push(format!("({:.3},{:.3})", p[0], p[1]));
            }
            println!("  lowest-v bnd pts: {} | highest-v: {}",
                low_s.join(" "), high_s.join(" "));
            // dump all bnd edges in UV if requested
            if dump_edges {
                println!("  --- bnd edges (u0,v0)-(u1,v1) sorted by v0 ---");
                let mut segs: Vec<([f64; 2], [f64; 2])> = bnd.iter().map(|(a, b, _)| (*a, *b)).collect();
                segs.sort_by(|x, y| x.0[1].partial_cmp(&y.0[1]).unwrap());
                for (p0, p1) in segs.iter().take(400) {
                    println!("    ({:.4},{:.4})-({:.4},{:.4})", p0[0], p0[1], p1[0], p1[1]);
                }
            }
            shown += 1;
            if shown >= 24 {
                break;
            }
        }
        break;
    }
    if shown == 0 {
        println!("no dirty faces found (filter?)");
    }
}
// (kept minimal: see main tool above)
