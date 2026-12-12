// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 KernelDev
//! s143-п.1a: dump the emission-side data of the HEX_NUT hole faces
//! (contour UV polylines + uv_triangles + surface params).
//! Usage: s143_nut_probe <file.stp> <brep_id> [step_face_id ...]
use draper_geometry::Surface;

fn main() {
    env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("error")).init();
    let args: Vec<String> = std::env::args().collect();
    let path = args.get(1).cloned().unwrap_or_else(|| "test/transmission_top.stp".to_string());
    let brep_id: i64 = args.get(2).and_then(|s| s.parse().ok()).unwrap_or(59948);
    let wanted: Vec<i64> = args.iter().skip(3).filter_map(|s| s.parse().ok()).collect();

    let content = std::fs::read_to_string(&path).expect("read");
    let step_file = draper_step::parser::parse_step(&content).expect("parse");

    // Direct FaceData mode (brep_id == 0): inspect extract_face_data output
    // for the given STEP face ids (s143 repair-path forensics).
    if brep_id == 0 {
        let conv = draper_step::converter::StepConverter::new(&step_file);
        for fid in &wanted {
            match conv.extract_face_data(*fid) {
                Some(fd) => {
                    println!("face #{}: {} edges, fwd={}", fid, fd.edges.len(), fd.forward);
                    if let Surface::Cone(c) = fd.surface() {
                        println!("  repaired surface: origin=({:.3},{:.3},{:.3}) axis=({:.3},{:.3},{:.3}) r0={:.4} expanding={}",
                            c.origin.x, c.origin.y, c.origin.z, c.axis.x, c.axis.y, c.axis.z, c.radius, c.expanding);
                        for (i, e) in fd.edges.iter().enumerate() {
                            let mut msgs = Vec::new();
                            for k in 0..=4usize {
                                let t = k as f64 / 4.0;
                                if let Some(p) = e.point_at(t) {
                                    let (_u, v) = c.project_point(&p);
                                    let r = c.radius + v * c.half_angle.tan();
                                    msgs.push(format!("t{}: p=({:+.2},{:+.2},{:+.2}) v={:+.3} r={:+.3}", k, p.x, p.y, p.z, v, r));
                                } else {
                                    msgs.push(format!("t{}: None", k));
                                }
                            }
                            println!("  edge[{}]: {}", i, msgs.join(" | "));
                        }
                    }
                }
                None => println!("face #{}: extract_face_data -> None", fid),
            }
        }
        return;
    }

    let (_tree, pending) = draper_step::step_structure_lazy(&step_file);
    let mut ctx = draper_step::OwnedStepConversionContext::new(step_file);

    for p in &pending {
        if p.brep_id != brep_id { continue; }
        let Some(inst) = ctx.triangulate_pending(p) else { break };
        println!("BREP #{} '{}' — {} faces", p.brep_id, inst.name, inst.faces.len());
        for f in inst.faces.iter() {
            if !wanted.is_empty() && !wanted.contains(&f.step_face_id) { continue; }
            let tris = f.triangle_range.1 - f.triangle_range.0;
            println!("\n=== f{} STEP#{} {} tris={} fwd={}", f.face_id + 1, f.step_face_id, f.surface_type, tris, f.forward);
            if let Surface::Cone(c) = &f.surface {
                println!("  cone: origin=({:.3},{:.3},{:.3}) axis=({:.3},{:.3},{:.3}) r0={:.4} ha={:.5} expanding={} x_dir=({:.3},{:.3},{:.3})",
                    c.origin.x, c.origin.y, c.origin.z, c.axis.x, c.axis.y, c.axis.z,
                    c.radius, c.half_angle, c.expanding, c.x_dir.x, c.x_dir.y, c.x_dir.z);
                println!("  cone: apex_v={:.4} height={:.4}", c.apex_v(), c.height());
            }
            if let Surface::Cylinder(c) = &f.surface {
                println!("  cyl: origin=({:.3},{:.3},{:.3}) axis=({:.3},{:.3},{:.3}) r={:.4} x_dir=({:.3},{:.3},{:.3})",
                    c.origin.x, c.origin.y, c.origin.z, c.axis.x, c.axis.y, c.axis.z, c.radius, c.x_dir.x, c.x_dir.y, c.x_dir.z);
            }
            for (li, poly) in f.outer_uv_boundary.iter().enumerate() {
                println!("  outer_uv_loop[{}] n={}", li, poly.len());
                for (i, p) in poly.iter().take(12).enumerate() {
                    println!("    uv[{:>2}] = ({:+.4}, {:+.4})", i, p.u, p.v);
                }
                if poly.len() > 12 { println!("    ... ({} more)", poly.len() - 12); }
                // uv domain of the loop
                let (mut u0, mut u1, mut v0, mut v1) = (f64::MAX, f64::MIN, f64::MAX, f64::MIN);
                for p in poly { u0=u0.min(p.u); u1=u1.max(p.u); v0=v0.min(p.v); v1=v1.max(p.v); }
                println!("    loop domain u=[{:+.4},{:+.4}] v=[{:+.4},{:+.4}]", u0, u1, v0, v1);
            }
            for (li, hole) in f.inner_uv_boundaries.iter().flatten().enumerate() {
                let (mut u0, mut u1, mut v0, mut v1) = (f64::MAX, f64::MIN, f64::MAX, f64::MIN);
                for p in hole.iter() { u0=u0.min(p.u); u1=u1.max(p.u); v0=v0.min(p.v); v1=v1.max(p.v); }
                println!("  inner_uv_loop[{}] n={} u=[{:+.4},{:+.4}] v=[{:+.4},{:+.4}]", li, hole.len(), u0, u1, v0, v1);
            }
            // 3D boundary
            for (li, poly) in f.outer_boundary.iter().enumerate() {
                if let Some(first) = poly.first() {
                    println!("  outer_3d_loop[{}] n={} first=({:+.4},{:+.4},{:+.4})", li, poly.len(), first.x, first.y, first.z);
                }
            }
            println!("  uv_triangles: {}", f.uv_triangles.len());
            for (i, t) in f.uv_triangles.iter().take(4).enumerate() {
                println!("    t[{}]=({:+.4},{:+.4})({:+.4},{:+.4})({:+.4},{:+.4})",
                    i, t[0].u, t[0].v, t[1].u, t[1].v, t[2].u, t[2].v);
            }
            if f.uv_triangles.len() > 4 { println!("    ... ({} more)", f.uv_triangles.len() - 4); }
        }
        break;
    }
}
