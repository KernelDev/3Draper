// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 KernelDev
//! s146-п.1a: chain-density mismatch probe on coincident rims.
//!
//! For one BREP at one LOD: finds per-face bnd edges of the FINAL mesh,
//! groups them into face-pairs whose rims coincide (partner dist ~0.0),
//! then reconstructs BOTH vertex chains on the shared rim from the final
//! mesh (per-face edge ownership via triangle_range):
//!   - chain A = vertices of face-A edges inside the rim box;
//!   - chain B = vertices of face-B edges inside the rim box;
//!   - exact (dist<1e-9) shared vertices vs side-only vertices
//!     (merge orphans -> the bnd segments);
//!   - per-point UV on both surfaces (via project_point) to see which
//!     tessellation stage each chain point comes from.
//!
//! Run at LOD 1.0 and 0.50 to see the density contract flip.
//! Usage: s146_chain_probe <file> <brep_id> [--lod F] [--verbose]
use std::collections::HashMap;

fn main() {
    env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("error")).init();
    let args: Vec<String> = std::env::args().collect();
    let path = args.get(1).cloned().unwrap_or_else(|| "test/transmission_top.stp".to_string());
    let brep_id: i64 = args.get(2).and_then(|s| s.parse().ok()).unwrap_or(57938);
    let lod: Option<f64> = args
        .iter()
        .position(|a| a == "--lod")
        .and_then(|pos| args.get(pos + 1))
        .and_then(|v| v.parse().ok());
    let verbose = args.iter().any(|a| a == "--verbose");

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
        println!(
            "BREP #{} '{}' — {} faces, {} tris (lod={})",
            p.brep_id, inst.name, inst.faces.len(), n_tris,
            lod.map(|l| format!("{:.2}", l)).unwrap_or_else(|| "default".into())
        );

        // ── final-mesh edge census ──
        // (key, count, first-owner-tri, all-owner-faces bitset via small vec)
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

        let seg_point_dist = |a: [f64; 3], b: [f64; 3], p: [f64; 3]| -> f64 {
            let ab = [b[0]-a[0], b[1]-a[1], b[2]-a[2]];
            let ap = [p[0]-a[0], p[1]-a[1], p[2]-a[2]];
            let ab2 = ab[0]*ab[0]+ab[1]*ab[1]+ab[2]*ab[2];
            let t = if ab2 < 1e-24 { 0.0 } else { ((ap[0]*ab[0]+ap[1]*ab[1]+ap[2]*ab[2]) / ab2).clamp(0.0, 1.0) };
            let q = [a[0]+t*ab[0], a[1]+t*ab[1], a[2]+t*ab[2]];
            let d = [p[0]-q[0], p[1]-q[1], p[2]-q[2]];
            (d[0]*d[0]+d[1]*d[1]+d[2]*d[2]).sqrt()
        };
        let pv = |i: u32| -> [f64; 3] {
            let v = mesh.vertices[i as usize];
            [v.x, v.y, v.z]
        };

        // face ownership of every edge (an edge can touch 2 faces)
        let mut edge_faces: HashMap<(u32, u32), Vec<usize>> = HashMap::new();
        for (ti, tri) in mesh.triangles.iter().enumerate() {
            let fo = tri_face[ti];
            if fo == usize::MAX { continue; }
            for k in 0..3 {
                let a = tri[k]; let b = tri[(k + 1) % 3];
                let key = if a < b { (a, b) } else { (b, a) };
                let v = edge_faces.entry(key).or_default();
                if !v.contains(&fo) { v.push(fo); }
            }
        }

        struct PairRim {
            a: usize,
            b: usize,
            segs: Vec<([f64; 3], [f64; 3])>,
        }
        let mut pairs: Vec<PairRim> = Vec::new();
        let mut pair_index: HashMap<(usize, usize), usize> = HashMap::new();

        for ((ia, ib), (cnt, ti)) in &edges {
            let fo = tri_face.get(*ti).copied().unwrap_or(usize::MAX);
            if *cnt != 1 || fo == usize::MAX { continue; }
            let pa = pv(*ia); let pb = pv(*ib);
            // nearest edge of ANOTHER face
            let mut best_d = f64::MAX;
            let mut best_face = usize::MAX;
            for ((ja, jb), (jc, jt)) in &edges {
                let jfo = tri_face.get(*jt).copied().unwrap_or(usize::MAX);
                if jfo == fo || jfo == usize::MAX { continue; }
                let _ = jc;
                let qa = pv(*ja); let qb = pv(*jb);
                let d = seg_point_dist(qa, qb, pa)
                    .min(seg_point_dist(qa, qb, pb))
                    .min(seg_point_dist(pa, pb, qa))
                    .min(seg_point_dist(pa, pb, qb));
                if d < best_d { best_d = d; best_face = jfo; }
            }
            if best_d < 1e-6 {
                let key = if fo < best_face { (fo, best_face) } else { (best_face, fo) };
                let idx = *pair_index.entry(key).or_insert_with(|| {
                    pairs.push(PairRim { a: key.0, b: key.1, segs: Vec::new() });
                    pairs.len() - 1
                });
                pairs[idx].segs.push((pa, pb));
            }
        }

        println!("coincident-rim face pairs: {}", pairs.len());
        for rim in &pairs {
            let fa = &inst.faces[rim.a];
            let fb = &inst.faces[rim.b];
            // bbox of the rim segments, padded
            let pad = 5e-3;
            let (mut lo, mut hi) = ([f64::MAX; 3], [f64::MIN; 3]);
            for (ta, tb) in &rim.segs {
                for k in 0..3 {
                    lo[k] = lo[k].min(ta[k]).min(tb[k]);
                    hi[k] = hi[k].max(ta[k]).max(tb[k]);
                }
            }
            let near_rim = |p: &[f64; 3]| -> bool {
                // inside padded box AND close to one of the rim segments
                if !(0..3).all(|k| p[k] >= lo[k] - pad && p[k] <= hi[k] + pad) { return false; }
                rim.segs.iter().any(|(ta, tb)| seg_point_dist(*ta, *tb, *p) < 1e-4)
            };
            // per-face chains: vertices of this face's edges near the rim
            let collect = |fid: usize| -> Vec<[f64; 3]> {
                let mut v: Vec<[f64; 3]> = Vec::new();
                for ((ja, jb), fs) in &edge_faces {
                    if !fs.contains(&fid) { continue; }
                    for &vi in [*ja, *jb].iter() {
                        let c = pv(vi);
                        if near_rim(&c) && !v.iter().any(|r| (r[0]-c[0]).abs() < 1e-12 && (r[1]-c[1]).abs() < 1e-12 && (r[2]-c[2]).abs() < 1e-12) {
                            v.push(c);
                        }
                    }
                }
                v
            };
            let chain_a = collect(rim.a);
            let chain_b = collect(rim.b);
            let min_dist = |c: &[f64; 3], chain: &[[f64; 3]]| -> f64 {
                let mut best = f64::MAX;
                for q in chain {
                    let d = ((q[0]-c[0]).powi(2) + (q[1]-c[1]).powi(2) + (q[2]-c[2]).powi(2)).sqrt();
                    if d < best { best = d; }
                }
                best
            };
            let mut exact_a = 0usize;
            for c in &chain_a { if min_dist(c, &chain_b) < 1e-9 { exact_a += 1; } }
            let mut exact_b = 0usize;
            for c in &chain_b { if min_dist(c, &chain_a) < 1e-9 { exact_b += 1; } }
            println!(
                "\nrim f{}(STEP#{}, {}) <-> f{}(STEP#{}, {}): bnd_segs={}, n_A={}, n_B={}, shared A/B={}/{}, ONLY-A={} ONLY-B={}",
                rim.a + 1, fa.step_face_id, fa.surface_type,
                rim.b + 1, fb.step_face_id, fb.surface_type,
                rim.segs.len(), chain_a.len(), chain_b.len(),
                exact_a, exact_b,
                chain_a.len() - exact_a, chain_b.len() - exact_b,
            );
            if verbose {
                let prj = |f: &draper_step::converter::FaceInfo, c: &[f64; 3]| -> (f64, f64) {
                    let (u, v) = f.surface.project_point(&draper_geometry::Point3d::new(c[0], c[1], c[2]));
                    (u, v)
                };
                println!("  chain A ({}):", chain_a.len());
                for c in &chain_a {
                    let (u, v) = prj(fa, c);
                    println!("    ({:+.4},{:+.4},{:+.4}) d_to_B={:.3e} uv_A=({:+.4},{:+.4})", c[0], c[1], c[2], min_dist(c, &chain_b), u, v);
                }
                println!("  chain B ({}):", chain_b.len());
                for c in &chain_b {
                    let (u, v) = prj(fb, c);
                    println!("    ({:+.4},{:+.4},{:+.4}) d_to_A={:.3e} uv_B=({:+.4},{:+.4})", c[0], c[1], c[2], min_dist(c, &chain_a), u, v);
                }
            }
        }
        break;
    }
}
