//! s156-п.1 diagnostic: anatomize the boundary edges ("razor-плии") of a
//! single BREP instance — per-edge length, adjacent-triangle apex height,
//! face attribution, razor classification and ply pairing (nearly-coincident
//! parallel boundary edges = the two wings of an eaten/collapsed ply).
//!
//! Mirrors the corpus path exactly (all_files_test --single): parse →
//! step_structure_lazy → OwnedStepConversionContext::new_with_lod →
//! triangulate_pending per pending instance. Read-only.
//!
//! Usage: s156_razor_probe <step_file> <brep_id> [--first]

use draper_step::{parse_step, step_structure_lazy, OwnedStepConversionContext};
use std::collections::HashMap;

fn main() {
    env_logger::builder()
        .filter_level(log::LevelFilter::Error)
        .init();

    let args: Vec<String> = std::env::args().collect();
    let path = args
        .get(1)
        .cloned()
        .unwrap_or_else(|| "test/8500-02_Vulcan.STEP".to_string());
    let target: i64 = args
        .get(2)
        .and_then(|s| s.parse().ok())
        .unwrap_or(10211);
    let first_only = args.iter().any(|a| a == "--first");

    let content = std::fs::read_to_string(&path).expect("read");
    let step_file = parse_step(&content).expect("parse");
    let (_tree, pending) = step_structure_lazy(&step_file);

    let mut ctx = OwnedStepConversionContext::new_with_lod(step_file, 1.0);

    for (idx, p) in pending.iter().enumerate() {
        let Some(inst) = ctx.triangulate_pending(p) else { continue };
        if p.brep_id != target {
            continue;
        };
        println!(
            "=== inst={} brep={} name={}: V={} T={} ===",
            idx,
            p.brep_id,
            inst.name,
            inst.mesh.vertex_count(),
            inst.mesh.triangle_count()
        );

        let mesh = &inst.mesh;
        let fids = mesh.triangle_face_ids.as_ref();

        // edge -> (count, [(tri_idx, opposite_vertex)])
        let mut edge_use: HashMap<(u32, u32), Vec<(usize, u32)>> = HashMap::new();
        for (ti, tri) in mesh.triangles.iter().enumerate() {
            let [a, b, c] = *tri;
            for (v0, v1, opp) in [(a, b, c), (b, c, a), (c, a, b)] {
                let key = (v0.min(v1), v0.max(v1));
                edge_use.entry(key).or_default().push((ti, opp));
            }
        }

        let mut bnd: Vec<((u32, u32), (usize, u32))> = Vec::new();
        for (&key, users) in edge_use.iter() {
            if users.len() == 1 {
                bnd.push((key, users[0]));
            }
        }
        bnd.sort_by_key(|e| e.0);
        println!("boundary edges: {}", bnd.len());

        // vertex -> faces
        let mut vert_faces: HashMap<u32, Vec<u64>> = HashMap::new();
        for (ti, tri) in mesh.triangles.iter().enumerate() {
            let fid = fids.and_then(|f| f.get(ti)).copied().unwrap_or(u64::MAX);
            for &v in &[tri[0], tri[1], tri[2]] {
                let e = vert_faces.entry(v).or_default();
                if !e.contains(&fid) {
                    e.push(fid);
                }
            }
        }

        // per-edge stats
        let pt = |v: u32| -> &draper_geometry::Point3d { &mesh.vertices[v as usize] };
        let dist = |a: &draper_geometry::Point3d, b: &draper_geometry::Point3d| -> f64 {
            ((a.x - b.x).powi(2) + (a.y - b.y).powi(2) + (a.z - b.z).powi(2)).sqrt()
        };
        // distance from p to segment ab
        let dist_seg = |p: &draper_geometry::Point3d,
                        a: &draper_geometry::Point3d,
                        b: &draper_geometry::Point3d|
         -> f64 {
            let abx = b.x - a.x;
            let aby = b.y - a.y;
            let abz = b.z - a.z;
            let apx = p.x - a.x;
            let apy = p.y - a.y;
            let apz = p.z - a.z;
            let len2 = abx * abx + aby * aby + abz * abz;
            if len2 < 1e-30 {
                return dist(p, a);
            }
            let t = (apx * abx + apy * aby + apz * abz) / len2;
            let t = t.clamp(0.0, 1.0);
            let cx = a.x + t * abx;
            let cy = a.y + t * aby;
            let cz = a.z + t * abz;
            ((p.x - cx).powi(2) + (p.y - cy).powi(2) + (p.z - cz).powi(2)).sqrt()
        };

        struct EdgeStat {
            key: (u32, u32),
            len: f64,
            apex_h: f64,
            faces: Vec<u64>,
            mid: [f64; 3],
        }
        let mut stats: Vec<EdgeStat> = Vec::with_capacity(bnd.len());
        for &(key, (ti, opp)) in &bnd {
            let (a, b) = (pt(key.0), pt(key.1));
            let len = dist(a, b);
            let apex = pt(opp);
            let apex_h = dist_seg(apex, a, b);
            let mut faces: Vec<u64> = Vec::new();
            for v in [key.0, key.1] {
                if let Some(fs) = vert_faces.get(&v) {
                    for f in fs {
                        if !faces.contains(f) {
                            faces.push(*f);
                        }
                    }
                }
            }
            let mid = [(a.x + b.x) * 0.5, (a.y + b.y) * 0.5, (a.z + b.z) * 0.5];
            stats.push(EdgeStat { key, len, apex_h, faces, mid });
        }

        // histograms
        let mut n_razor_1e4 = 0;
        let mut n_razor_1e3 = 0;
        let mut n_razor_1e2 = 0;
        let mut len_sum = 0.0;
        for s in &stats {
            len_sum += s.len;
            if s.apex_h < 1e-4 {
                n_razor_1e4 += 1;
            }
            if s.apex_h < 1e-3 {
                n_razor_1e3 += 1;
            }
            if s.apex_h < 1e-2 {
                n_razor_1e2 += 1;
            }
        }
        println!(
            "apex_h < 1e-4: {} | < 1e-3: {} | < 1e-2: {} | mean edge len: {:.5}",
            n_razor_1e4,
            n_razor_1e3,
            n_razor_1e2,
            len_sum / stats.len().max(1) as f64
        );

        // face-pair histogram of bnd edges
        let mut by_faces: HashMap<Vec<u64>, usize> = HashMap::new();
        for s in &stats {
            *by_faces.entry(s.faces.clone()).or_default() += 1;
        }
        let mut pairs: Vec<(&Vec<u64>, &usize)> = by_faces.iter().collect();
        pairs.sort_by_key(|(_, n)| **n);
        println!("bnd edges grouped by vertex-face-set (top 15):");
        for (fs, n) in pairs.iter().rev().take(15) {
            println!("  faces {:?}: {}", fs, n);
        }

        // ply pairing: bnd edges whose segments are nearly coincident
        // (parallel, lateral distance below 1e-2, overlapping extents)
        let tol_lat = 1e-2_f64;
        let mut ply_pairs = 0usize;
        let mut ply_examples: Vec<String> = Vec::new();
        for i in 0..stats.len() {
            for j in (i + 1)..stats.len() {
                let sa = &stats[i];
                let sb = &stats[j];
                // quick reject on midpoint distance
                let md = ((sa.mid[0] - sb.mid[0]).powi(2)
                    + (sa.mid[1] - sb.mid[1]).powi(2)
                    + (sa.mid[2] - sb.mid[2]).powi(2))
                .sqrt();
                if md > (sa.len + sb.len).max(0.05) {
                    continue;
                }
                let (a, b) = (pt(sa.key.0), pt(sa.key.1));
                let (c, d) = (pt(sb.key.0), pt(sb.key.1));
                // lateral distances both ways
                let d1 = dist_seg(c, a, b);
                let d2 = dist_seg(d, a, b);
                if d1.max(d2) > tol_lat {
                    continue;
                }
                let d3 = dist_seg(a, c, d);
                let d4 = dist_seg(b, c, d);
                if d3.max(d4) > tol_lat {
                    continue;
                }
                ply_pairs += 1;
                if ply_examples.len() < 12 {
                    ply_examples.push(format!(
                        "  ply: e{}({:?}-{:?} len {:.4}, h {:.5}, f{:?}) ~ e{}(len {:.4}, h {:.5}, f{:?}) lat {:.5}",
                        i, sa.key.0, sa.key.1, sa.len, sa.apex_h, sa.faces,
                        j, sb.len, sb.apex_h, sb.faces,
                        d1.max(d2).min(d3.max(d4))
                    ));
                }
            }
        }
        println!("near-coincident bnd-edge PAIRS (ply signature, lat<{tol_lat}): {}", ply_pairs);
        for e in &ply_examples {
            println!("{}", e);
        }

        // detail dump: first 25 bnd edges
        println!("detail (first 25):");
        for s in stats.iter().take(25) {
            let (a, b) = (pt(s.key.0), pt(s.key.1));
            println!(
                "  {}-{} len={:.5} apex_h={:.6} mid=({:.3},{:.3},{:.3}) faces={:?}",
                s.key.0, s.key.1, s.len, s.apex_h, s.mid[0], s.mid[1], s.mid[2], s.faces
            );
            let _ = (a, b);
        }

        if first_only {
            break;
        }
    }
}
