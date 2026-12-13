// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 KernelDev
//! s145 diagnostic — COLLECTOR (7,8) rim-zipper legs probe.
//!
//! The s105 kill-switch leg (`s105_band_grid_killswitch_reproduces_rim_zipper`)
//! expects the pre-s105 baseline (12 cross-face (7,8) >170° folds) when the
//! s105-family switches are OFF. s142 (TFB CONE FAN) joined the family and
//! closed the class even under the four older switches — the leg fell (0
//! folds, pre-existing since s143). This probe measures the fold count
//! under ARBITRARY combinations of family switches so the refreshed leg
//! can be built on measurement, not guesswork.
//!
//! Usage:
//!   s105_legs_probe [file] [brep_id] [ENV=VAL ...]
//! Each ENV=VAL argument is applied (set_var) before triangulation;
//! pass `ENV=` (empty value after =) to REMOVE the variable.
//! Prints exactly one line: `FOLDS <n>`.

use std::collections::{HashMap, HashSet};

fn main() {
    env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("error")).init();
    let args: Vec<String> = std::env::args().collect();
    let path = args
        .get(1)
        .cloned()
        .unwrap_or_else(|| "test/compressor-13920_top.stp".to_string());
    let brep_id: i64 = args
        .get(2)
        .and_then(|s| s.parse().ok())
        .unwrap_or(2860);

    for spec in args.iter().skip(3) {
        if let Some((k, v)) = spec.split_once('=') {
            if v.is_empty() {
                std::env::remove_var(k);
            } else {
                std::env::set_var(k, v);
            }
        }
    }

    let content = std::fs::read_to_string(&path).expect("read");
    let step_file = draper_step::parser::parse_step(&content).expect("parse");
    let (_tree, pending) = draper_step::step_structure_lazy(&step_file);
    let mut ctx = draper_step::StepConversionContext::new(&step_file);

    let mut folds = 0usize;
    let mut tris = 0usize;
    let mut bnd = 0usize;
    for p in &pending {
        if p.brep_id != brep_id {
            continue;
        }
        let Some(inst) = ctx.triangulate_pending(p) else { break };
        let mesh = &inst.mesh;
        tris = mesh.triangle_count();
        let fids = mesh
            .triangle_face_ids
            .as_ref()
            .expect("mesh has no triangle_face_ids");
        let z7: HashSet<u64> = [7u64].into_iter().collect();
        let z8: HashSet<u64> = [8u64].into_iter().collect();
        let mut edge_tris: HashMap<(u32, u32), Vec<usize>> = HashMap::new();
        for (ti, t) in mesh.triangles.iter().enumerate() {
            for k in 0..3 {
                let a = t[k].min(t[(k + 1) % 3]);
                let b = t[k].max(t[(k + 1) % 3]);
                if a != b {
                    edge_tris.entry((a, b)).or_default().push(ti);
                }
            }
        }
        let normal = |t: &[u32; 3]| -> Option<[f64; 3]> {
            let p = |i: u32| mesh.vertices[i as usize];
            let (a, b, c) = (p(t[0]), p(t[1]), p(t[2]));
            let e1 = [b.x - a.x, b.y - a.y, b.z - a.z];
            let e2 = [c.x - a.x, c.y - a.y, c.z - a.z];
            let n = [
                e1[1] * e2[2] - e1[2] * e2[1],
                e1[2] * e2[0] - e1[0] * e2[2],
                e1[0] * e2[1] - e1[1] * e2[0],
            ];
            let l = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
            if l > 1e-15 {
                Some([n[0] / l, n[1] / l, n[2] / l])
            } else {
                None
            }
        };
        for ts in edge_tris.values() {
            if ts.len() == 1 {
                bnd += 1;
            }
            if ts.len() != 2 {
                continue;
            }
            let f0 = fids[ts[0]];
            let f1 = fids[ts[1]];
            let cross = (z7.contains(&f0) && z8.contains(&f1))
                || (z8.contains(&f0) && z7.contains(&f1));
            if !cross {
                continue;
            }
            if let (Some(n0), Some(n1)) =
                (normal(&mesh.triangles[ts[0]]), normal(&mesh.triangles[ts[1]]))
            {
                let dot = (n0[0] * n1[0] + n0[1] * n1[1] + n0[2] * n1[2]).clamp(-1.0, 1.0);
                if dot.acos().to_degrees() > 170.0 {
                    folds += 1;
                }
            }
        }
        break;
    }
    println!("FOLDS {} TRIS {} BND {}", folds, tris, bnd);
}
