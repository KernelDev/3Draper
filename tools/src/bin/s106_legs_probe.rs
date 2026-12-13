// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 KernelDev
//! s145 diagnostic — same-face needle-pair legs probe (the s106
//! kill-switch leg metric). Counts >170° pairs where BOTH triangles
//! sit on the given mesh face id, under arbitrary ENV=VAL overrides.
//!
//! Usage: s106_legs_probe <file> <brep_id> <face_id> [ENV=VAL ...]
//! `ENV=` (empty value) removes the variable.
//! With `--warm <file> <brep_id>` FIRST triangulates another BREP
//! (replicating the s106 test's compressor-then-drill order — the
//! process-global GLOBAL_STEPS budget is order-dependent, s110).
//! Prints: `NEEDLES <n> TRIS <n> BND <n>`

use std::collections::{HashMap, HashSet};

fn main() {
    env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("error")).init();
    let args: Vec<String> = std::env::args().collect();
    let warm = args.iter().position(|a| a == "--warm");
    let mut rest: Vec<&String> = Vec::new();
    let mut warm_spec: Option<(&str, i64)> = None;
    let mut i = 1usize;
    while i < args.len() {
        if warm == Some(i) {
            warm_spec = Some((
                args.get(i + 1).map(|s| s.as_str()).unwrap_or("test/compressor-13920_top.stp"),
                args.get(i + 2).and_then(|s| s.parse().ok()).unwrap_or(2860),
            ));
            i += 3;
        } else {
            rest.push(&args[i]);
            i += 1;
        }
    }
    let path = rest.first().map(|s| s.as_str()).unwrap_or("test/drill_top.stp").to_string();
    let brep_id: i64 = rest.get(1).and_then(|s| s.parse().ok()).unwrap_or(47598);
    let face_id: u64 = rest.get(2).and_then(|s| s.parse().ok()).unwrap_or(37);
    // s98 mode: comma-separated face-id SET (pairs counted when BOTH
    // triangles sit inside the set — the s98 groove-fold metric).
    let zone: HashSet<u64> = if rest.get(2).map(|s| s.contains(',')).unwrap_or(false) {
        rest.get(2).unwrap().split(',').filter_map(|s| s.parse().ok()).collect()
    } else {
        [face_id].into_iter().collect()
    };

    for spec in rest.iter().skip(3) {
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

    // The s106 test triangulates the compressor FIRST (GLOBAL_STEPS
    // order-dependence, s110) — replicate via --warm.
    if let Some((wpath, wbrep)) = warm_spec {
        let wcontent = std::fs::read_to_string(wpath).expect("read warm");
        let wstep = draper_step::parser::parse_step(&wcontent).expect("parse warm");
        let (_wt, wpend) = draper_step::step_structure_lazy(&wstep);
        let mut wctx = draper_step::StepConversionContext::new(&wstep);
        for p in &wpend {
            if p.brep_id == wbrep {
                wctx.triangulate_pending(p);
                break;
            }
        }
    }

    let mut ctx = draper_step::StepConversionContext::new(&step_file);

    let mut needles = 0usize;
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
            if !(zone.contains(&f0) && zone.contains(&f1)) {
                continue;
            }
            if let (Some(n0), Some(n1)) =
                (normal(&mesh.triangles[ts[0]]), normal(&mesh.triangles[ts[1]]))
            {
                let dot = (n0[0] * n1[0] + n0[1] * n1[1] + n0[2] * n1[2]).clamp(-1.0, 1.0);
                if dot.acos().to_degrees() > 170.0 {
                    needles += 1;
                }
            }
        }
        break;
    }
    println!("NEEDLES {} TRIS {} BND {}", needles, tris, bnd);
}
