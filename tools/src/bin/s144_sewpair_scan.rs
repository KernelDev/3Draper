// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 KernelDev
//! s144-п.1a: sewing-pair gap distribution per BREP — replicates
//! compute_sewing_tolerance's near-pair scan (Step 1-3) and prints
//! the SORTED gap histogram so the cluster structure is visible
//! (true sewing pairs = tight cluster at FP-noise scale vs feature
//! pairs like the MHCS thread pitch 0.1 that poison max_gap×2).
//! Usage: s144_sewpair_scan <file.stp> [brep_id ...]
use draper_step::parser::parse_step;
use draper_step::schema::{StepFile, StepValue};
use std::collections::HashMap;

fn entity_ref(v: &StepValue) -> Option<i64> {
    if let StepValue::Ref(r) = v { Some(*r) } else { None }
}

fn point_of(step: &StepFile, v: &StepValue) -> Option<[f64; 3]> {
    let id = entity_ref(v)?;
    let ent = step.find_entity(id)?;
    if ent.type_name != "VERTEX_POINT" { return None; }
    // VERTEX_POINT(name, cartesian_ref) — ref is params[1]
    let cp = entity_ref(&ent.params[1])?;
    let cpe = step.find_entity(cp)?;
    if cpe.type_name != "CARTESIAN_POINT" { return None; }
    // CARTESIAN_POINT(name, (x, y, z)) — coords are params[1]
    if let StepValue::List(coords) = &cpe.params[1] {
        let mut p = [0.0f64; 3];
        for (i, c) in coords.iter().take(3).enumerate() {
            if let StepValue::Float(f) = c { p[i] = *f; }
        }
        Some(p)
    } else { None }
}

fn main() {
    env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("error")).init();
    let args: Vec<String> = std::env::args().collect();
    let path = args.get(1).cloned().unwrap_or_else(|| "test/transmission_top.stp".to_string());
    let wanted: Vec<i64> = args.iter().skip(2).filter_map(|s| s.parse().ok()).collect();

    let content = std::fs::read_to_string(&path).expect("read");
    let step_file = parse_step(&content).expect("parse");
    let (_tree, pending) = draper_step::step_structure_lazy(&step_file);

    // file-level bbox diagonal (approximate: over all CARTESIAN_POINTs)
    let (mut lo, mut hi) = ([f64::MAX; 3], [f64::MIN; 3]);
    for e in &step_file.entities {
        if e.type_name == "CARTESIAN_POINT" {
            // CARTESIAN_POINT(name, (x, y, z)) — coords are params[1]
            if let Some(StepValue::List(coords)) = e.params.get(1) {
                let mut p = [0.0f64; 3];
                let mut ok = coords.len() >= 3;
                for (i, c) in coords.iter().take(3).enumerate() {
                    if let StepValue::Float(f) = c { p[i] = *f; if !f.is_finite() { ok = false; } } else { ok = false; }
                }
                if !ok { continue; }
                for i in 0..3 { lo[i] = lo[i].min(p[i]); hi[i] = hi[i].max(p[i]); }
            }
        }
    }
    let model_scale = {
        let d = [hi[0]-lo[0], hi[1]-lo[1], hi[2]-lo[2]];
        (d[0]*d[0] + d[1]*d[1] + d[2]*d[2]).sqrt()
    };
    // STEP uncertainty: first UNCERTAINTY_MEASURE_WITH_UNIT — use the
    // production extractor (min over all contexts) for exactness.
    let uncertainty = draper_step::converter::extract_step_tolerance(&step_file);
    println!("file bbox diag (model_scale≈) = {:.4}, uncertainty = {:?}", model_scale, uncertainty);

    let seed_tol = match uncertainty {
        Some(u) if u > 0.0 && u.is_finite() => {
            (u * 1000.0).max(model_scale * 1e-5).min(model_scale * 1e-3)
        }
        _ => (model_scale * 1e-4).max(1e-10),
    };
    let max_tol_cap = model_scale * 1e-3;
    println!("seed_tol = {:.4e}, max_tol cap = {:.4e}", seed_tol, max_tol_cap);

    for p in &pending {
        if !wanted.is_empty() && !wanted.contains(&p.brep_id) { continue; }
        // Walk brep -> shell -> faces -> bounds -> edge loops -> edge curves
        let Some(brep_ent) = step_file.find_entity(p.brep_id) else { continue };
        if brep_ent.type_name != "MANIFOLD_SOLID_BREP" { continue; }
        // MANIFOLD_SOLID_BREP(name, shell_ref)
        let Some(shell_id) = entity_ref(&brep_ent.params[1]) else { continue };
        let Some(shell) = step_file.find_entity(shell_id) else { continue };

        // unique EDGE_CURVE ids via the face bounds of the shell
        let mut edge_ids: Vec<i64> = Vec::new();
        let mut seen = std::collections::HashSet::new();
        // CLOSED_SHELL(name, (faces)) — face list is params[1]
        if let Some(StepValue::List(face_refs)) = shell.params.get(1) {
            for fr in face_refs {
                let Some(fid) = entity_ref(fr) else { continue };
                let Some(face) = step_file.find_entity(fid) else { continue };
                // ADVANCED_FACE(name, (bounds), surface, sense) — bounds = params[1]
                for b in face.params.iter().skip(1).take(1) {
                    let StepValue::List(bound_refs) = b else { continue };
                    for br in bound_refs {
                        let Some(bid) = entity_ref(br) else { continue };
                        let Some(bound) = step_file.find_entity(bid) else { continue };
                        // FACE_OUTER_BOUND/FACE_BOUND(name, loop_ref, orient) — loop = params[1]
                        let Some(loop_id) = bound.params.get(1).and_then(entity_ref) else { continue };
                        let Some(lp) = step_file.find_entity(loop_id) else { continue };
                        // EDGE_LOOP(name, (oriented_edges)) — edges = params[1]
                        if let Some(StepValue::List(oe_refs)) = lp.params.get(1) {
                            for oe in oe_refs {
                                let Some(oeid) = entity_ref(oe) else { continue };
                                let Some(oent) = step_file.find_entity(oeid) else { continue };
                                // ORIENTED_EDGE(name, *, *, edge_ref, sense) — edge = params[3]
                                let Some(ec) = oent.params.get(3).and_then(entity_ref) else { continue };
                                if seen.insert(ec) { edge_ids.push(ec); }
                            }
                        }
                    }
                }
            }
        }

        // vertex points + topology classification:
        //   cls 0 (EDGE)  = the two endpoints of ONE EDGE_CURVE (the edge's
        //                   own length — never a sewing candidate)
        //   cls 1 (FACE)  = both vertices live on edges of a common face
        //   cls 2 (CROSS) = across different faces (the sewing case)
        let mut vertex_points: Vec<[f64; 3]> = Vec::new();
        let mut vid_of: Vec<i64> = Vec::new();
        let mut same_edge: std::collections::HashSet<(i64, i64)> = std::collections::HashSet::new();
        for &ec in &edge_ids {
            let Some(ent) = step_file.find_entity(ec) else { continue };
            if ent.type_name != "EDGE_CURVE" { continue; }
            // EDGE_CURVE(name, start, end, curve, sense) — endpoints params[1],[2]
            let (Some(sv), Some(ev)) = (entity_ref(&ent.params[1]), entity_ref(&ent.params[2])) else { continue };
            let ekey = if sv < ev { (sv, ev) } else { (ev, sv) };
            same_edge.insert(ekey);
            for pv in ent.params.iter().skip(1).take(2) {
                let vid = entity_ref(pv).unwrap_or(0);
                if let Some(pt) = point_of(&step_file, pv) {
                    vertex_points.push(pt);
                    vid_of.push(vid);
                }
            }
        }
        // vertex -> faces containing it (via the shell's face edge lists)
        let mut vfaces: HashMap<i64, Vec<usize>> = HashMap::new();
        let mut face_edge_ids: Vec<Vec<i64>> = Vec::new();
        if let Some(StepValue::List(face_refs)) = shell.params.get(1) {
            for (fi, fr) in face_refs.iter().enumerate() {
                let Some(fid) = entity_ref(fr) else { continue };
                let Some(face) = step_file.find_entity(fid) else { continue };
                for b in face.params.iter().skip(1).take(1) {
                    let StepValue::List(bound_refs) = b else { continue };
                    for br in bound_refs {
                        let Some(bid) = entity_ref(br) else { continue };
                        let Some(bound) = step_file.find_entity(bid) else { continue };
                        let Some(loop_id) = bound.params.get(1).and_then(entity_ref) else { continue };
                        let Some(lp) = step_file.find_entity(loop_id) else { continue };
                        if let Some(StepValue::List(oe_refs)) = lp.params.get(1) {
                            for oe in oe_refs {
                                let Some(oeid) = entity_ref(oe) else { continue };
                                let Some(oent) = step_file.find_entity(oeid) else { continue };
                                let Some(ec) = oent.params.get(3).and_then(entity_ref) else { continue };
                                let Some(ece) = step_file.find_entity(ec) else { continue };
                                if ece.type_name != "EDGE_CURVE" { continue; }
                                for pv in ece.params.iter().skip(1).take(2) {
                                    if let Some(vid) = entity_ref(pv) {
                                        vfaces.entry(vid).or_default().push(fi);
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }

        // near-pair scan with classification
        // per-BREP own bbox diagonal (from its topological vertices)
        let mut blo = [f64::MAX; 3];
        let mut bhi = [f64::MIN; 3];
        for pt in &vertex_points {
            blo[0] = blo[0].min(pt[0]); bhi[0] = bhi[0].max(pt[0]);
            blo[1] = blo[1].min(pt[1]); bhi[1] = bhi[1].max(pt[1]);
            blo[2] = blo[2].min(pt[2]); bhi[2] = bhi[2].max(pt[2]);
        }
        let brep_scale = ((bhi[0]-blo[0]).powi(2) + (bhi[1]-blo[1]).powi(2) + (bhi[2]-blo[2]).powi(2)).sqrt();

        let n = vertex_points.len();
        let mut gaps: Vec<(f64, u8)> = Vec::new();
        for i in 0..n {
            for j in (i+1)..n {
                let a = vertex_points[i];
                let b = vertex_points[j];
                let d2 = (a[0]-b[0]).powi(2) + (a[1]-b[1]).powi(2) + (a[2]-b[2]).powi(2);
                if d2 > 1e-30 && d2 < seed_tol * seed_tol {
                    let (vi, vj) = (vid_of[i], vid_of[j]);
                    let ekey = if vi < vj { (vi, vj) } else { (vj, vi) };
                    let cofacial = vfaces.get(&vi).map_or(false, |fs| fs.iter().any(|f|
                        vfaces.get(&vj).map_or(false, |gs| gs.contains(f))));
                    let cls = if same_edge.contains(&ekey) && cofacial { 0u8 }
                        else if same_edge.contains(&ekey) { 3u8 }
                        else if cofacial { 1u8 }
                        else { 2u8 };
                    gaps.push((d2.sqrt(), cls));
                }
            }
        }
        gaps.sort_by(|x, y| x.0.partial_cmp(&y.0).unwrap());

        let max_gap = gaps.last().map(|g| g.0).unwrap_or(0.0);
        let legacy = if max_gap > 0.0 { max_gap * 2.0 } else {
            uncertainty.map(|u| u * 10.0).unwrap_or(model_scale * 1e-4)
        };
        let legacy_final = legacy.min(max_tol_cap).max(model_scale * 1e-7);
        // s144 candidate: exclude EDGE-class pairs (an edge's own length)
        // whose gap exceeds 100x the file's stated uncertainty — beyond
        // 100x the declared precision a gap is a real FEATURE (the MHCS
        // thread pitch 0.1 = 231x u=4.33e-4), not export sloppiness.
        // EDGE pairs within 100x (drill HOUSING 9.5x, compressor 9.9x)
        // keep driving the tol exactly as legacy.
        let u_val = uncertainty.unwrap_or(0.0);
        let feature_cutoff = 100.0 * u_val;
        let mut max_gap_s144 = 0.0f64;
        let mut n_excluded = 0usize;
        let (mut n_edge, mut n_edge_x, mut n_face, mut n_cross) = (0usize, 0usize, 0usize, 0usize);
        for &(g, cls) in &gaps {
            match cls {
                0 => {
                    n_edge += 1;
                    if g > feature_cutoff { n_excluded += 1; }
                    else { max_gap_s144 = max_gap_s144.max(g); }
                }
                3 => { n_edge_x += 1; max_gap_s144 = max_gap_s144.max(g); }
                1 => { n_face += 1; max_gap_s144 = max_gap_s144.max(g); }
                _ => { n_cross += 1; max_gap_s144 = max_gap_s144.max(g); }
            }
        }
        let fixed = if max_gap_s144 > 0.0 { max_gap_s144 * 2.0 } else {
            uncertainty.map(|u| u * 10.0).unwrap_or(model_scale * 1e-4)
        };
        let fixed_final = fixed.min(max_tol_cap).max(model_scale * 1e-7);

        // candidate scope-2: cap the sewing tol at 0.1% of the BREP's OWN
        // bbox diagonal (the assembly scale is irrelevant for intra-BREP
        // sewing)
        let brep_cap = brep_scale * 1e-3;
        let scope2_final = legacy.min(brep_cap).max(model_scale * 1e-7);
        let scope2_changed = scope2_final != legacy_final;

        println!("\nBREP #{} '{}' ({} '{}'):", p.brep_id, p.name, edge_ids.len(), "edges");
        println!("  vertex_points = {}, brep_scale = {:.4}, near-pairs = {} (EDGE-COFACE={} EDGE-X={} FACE={} CROSS={}), max_gap = {:.4e}, legacy sewing_tol = {:.4e}",
            n, brep_scale, gaps.len(), n_edge, n_edge_x, n_face, n_cross, max_gap, legacy_final);
        println!("  s144 max_gap (edge-feature pairs excluded: {}) = {:.4e} -> fixed sewing_tol = {:.4e}",
            n_excluded, max_gap_s144, fixed_final);
        println!("  scope2 (cap at brep_scale 0.1% = {:.4e}): final = {:.4e}{}", brep_cap, scope2_final,
            if scope2_changed { " *** CHANGES" } else { "" });
        if legacy_final != fixed_final { println!("  *** SEWING TOL CHANGES under s144 rule"); }
        if gaps.is_empty() { continue; }
        // gap histogram: log-decade buckets by class
        let mut buckets: HashMap<(i32, u8), usize> = HashMap::new();
        for (g, cls) in &gaps {
            let dec = g.log10().floor() as i32;
            *buckets.entry((dec, *cls)).or_insert(0) += 1;
        }
        let mut keys: Vec<(i32, u8)> = buckets.keys().copied().collect();
        keys.sort();
        let cls_name = |c: u8| if c == 0 { "EDGE" } else if c == 1 { "FACE" } else { "CROSS" };
        for (d, c) in keys {
            println!("    1e{} {}: {} pairs", d, cls_name(c), buckets[&(d, c)]);
        }
        // sorted gap list (top 12) with class
        let show = gaps.len().min(12);
        println!("  largest {} gaps: {}",
            show,
            gaps.iter().rev().take(show).rev().map(|(g, c)| format!("{:.3e}/{}", g, cls_name(*c))).collect::<Vec<_>>().join(" "));
    }
}
