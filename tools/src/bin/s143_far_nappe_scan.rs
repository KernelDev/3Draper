// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 KernelDev
//! s143-п.1a: scan every Cone face of every BREP for the FAR-NAPPE class:
//! all contour points project to v < apex_v (parametric radius < 0),
//! i.e. the face lives on the cone's opposite sheet and point_at() clamps
//! every vertex into the apex (degenerate emission).
//! Usage: s143_far_nappe_scan <file.stp>
use draper_geometry::Surface;

fn main() {
    env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("error")).init();
    let args: Vec<String> = std::env::args().collect();
    let path = args.get(1).cloned().unwrap_or_else(|| "test/transmission_top.stp".to_string());

    let content = std::fs::read_to_string(&path).expect("read");
    let step_file = draper_step::parser::parse_step(&content).expect("parse");
    let (_tree, pending) = draper_step::step_structure_lazy(&step_file);
    let mut ctx = draper_step::OwnedStepConversionContext::new(step_file);

    let (mut n_cone, mut n_far, mut n_mixed) = (0usize, 0usize, 0usize);
    let mut far_list: Vec<String> = Vec::new();

    for p in &pending {
        let Some(inst) = ctx.triangulate_pending(p) else { continue };
        for f in inst.faces.iter() {
            let Surface::Cone(c) = &f.surface else { continue };
            n_cone += 1;
            // project every 3D contour point; count negative-radius hits
            let (mut n_neg, mut n_pos, mut n_tot) = (0usize, 0usize, 0usize);
            let mut min_r = f64::MAX;
            let mut max_r = f64::MIN;
            for poly in f.outer_boundary.iter().chain(f.inner_boundaries.iter()) {
                for q in poly.iter() {
                    let (u, v) = c.project_point(q);
                    let _ = u;
                    let r = c.radius + v * c.half_angle.tan();
                    n_tot += 1;
                    if r < 0.0 { n_neg += 1; } else { n_pos += 1; }
                    min_r = min_r.min(r);
                    max_r = max_r.max(r);
                }
            }
            if n_tot == 0 { continue; }
            let tris = f.triangle_range.1 - f.triangle_range.0;
            if n_neg == n_tot {
                n_far += 1;
                far_list.push(format!(
                    "  BREP#{} '{}' f{} STEP#{} tris={} pts={} r=[{:+.3},{:+.3}] v_dom_far",
                    p.brep_id, inst.name, f.face_id + 1, f.step_face_id, tris, n_tot, min_r, max_r
                ));
            } else if n_neg > 0 {
                n_mixed += 1;
                far_list.push(format!(
                    "  MIXED BREP#{} '{}' f{} STEP#{} tris={} neg={}/{} r=[{:+.3},{:+.3}]",
                    p.brep_id, inst.name, f.face_id + 1, f.step_face_id, tris, n_neg, n_tot, min_r, max_r
                ));
            }
        }
    }
    println!("=== {} ===", path);
    println!("cone faces: {} | far-nappe (ALL r<0): {} | mixed: {}", n_cone, n_far, n_mixed);
    for l in &far_list { println!("{}", l); }
}
