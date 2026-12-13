// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 KernelDev
//! s144-п.1a: full emission dump for the MHCS screw class —
//! complete UV loops (every point), all uv_triangles, surface
//! passports, plus per-edge STEP ids so shared-edge contracts are
//! visible. Mode `0 <face_ids...>` = direct extract_face_data audit.
//! Usage: s144_mhcs_probe <file.stp> <brep_id> [step_face_id ...] [--full]
use draper_geometry::Surface;

fn main() {
    env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("error")).init();
    let args: Vec<String> = std::env::args().collect();
    let path = args.get(1).cloned().unwrap_or_else(|| "test/transmission_top.stp".to_string());
    let brep_id: i64 = args.get(2).and_then(|s| s.parse().ok()).unwrap_or(57938);
    let wanted: Vec<i64> = args.iter().skip(3).filter(|s| !s.starts_with('-')).filter_map(|s| s.parse().ok()).collect();
    let full = args.iter().any(|a| a == "--full");
    let lod: Option<f64> = args
        .iter()
        .position(|a| a == "--lod")
        .and_then(|pos| args.get(pos + 1))
        .and_then(|v| v.parse().ok());

    let content = std::fs::read_to_string(&path).expect("read");
    let step_file = draper_step::parser::parse_step(&content).expect("parse");

    // FaceData mode: raw extract audit
    if brep_id == 0 {
        let conv = draper_step::converter::StepConverter::new(&step_file);
        for fid in &wanted {
            match conv.extract_face_data(*fid) {
                Some(fd) => {
                    println!("face #{}: {} edges, fwd={}", fid, fd.edges.len(), fd.forward);
                    println!("  edge STEP ids: {:?}", fd.edge_step_ids);
                    if let Surface::Cone(c) = fd.surface() {
                        println!("  cone: origin=({:.4},{:.4},{:.4}) axis=({:.4},{:.4},{:.4}) r0={:.4} ha={:.5} x_dir=({:.4},{:.4},{:.4})",
                            c.origin.x, c.origin.y, c.origin.z, c.axis.x, c.axis.y, c.axis.z,
                            c.radius, c.half_angle, c.x_dir.x, c.x_dir.y, c.x_dir.z);
                    }
                    if let Surface::Cylinder(c) = fd.surface() {
                        println!("  cyl: origin=({:.4},{:.4},{:.4}) axis=({:.4},{:.4},{:.4}) r={:.4} x_dir=({:.4},{:.4},{:.4})",
                            c.origin.x, c.origin.y, c.origin.z, c.axis.x, c.axis.y, c.axis.z,
                            c.radius, c.x_dir.x, c.x_dir.y, c.x_dir.z);
                    }
                    for (i, e) in fd.edges.iter().enumerate() {
                        let sid = fd.edge_step_ids.get(i).copied().unwrap_or(0);
                        let mut pts = Vec::new();
                        for k in 0..=3usize {
                            let t = k as f64 / 3.0;
                            if let Some(p) = e.point_at(t) {
                                pts.push(format!("({:+.3},{:+.3},{:+.3})", p.x, p.y, p.z));
                            }
                        }
                        let ckind = match e.curve.as_ref() {
                            Some(draper_geometry::Curve3d::Line(_)) => "Line",
                            Some(draper_geometry::Curve3d::Circle(_)) => "Circle",
                            Some(draper_geometry::Curve3d::Ellipse(_)) => "Ellipse",
                            Some(draper_geometry::Curve3d::Arc(_)) => "Arc",
                            Some(draper_geometry::Curve3d::Hyperbola(_)) => "Hyperbola",
                            Some(draper_geometry::Curve3d::Parabola(_)) => "Parabola",
                            Some(draper_geometry::Curve3d::Nurbs(_)) => "Nurbs",
                            _ => "?",
                        };
                        println!("  e[{}] STEP#{} fwd={:?} curve={} {}", i, sid, e.forward, ckind, pts.join(" "));
                    }
                }
                None => println!("face #{}: extract_face_data -> None", fid),
            }
        }
        return;
    }

    let (_tree, pending) = draper_step::step_structure_lazy(&step_file);
    let mut ctx = match lod {
        Some(l) => draper_step::OwnedStepConversionContext::new_with_lod(step_file, l),
        None => draper_step::OwnedStepConversionContext::new(step_file),
    };

    for p in &pending {
        if p.brep_id != brep_id { continue; }
        let Some(inst) = ctx.triangulate_pending(p) else { break };
        println!("BREP #{} '{}' — {} faces", p.brep_id, inst.name, inst.faces.len());
        for f in inst.faces.iter() {
            if !wanted.is_empty() && !wanted.contains(&f.step_face_id) { continue; }
            let tris = f.triangle_range.1 - f.triangle_range.0;
            println!("\n=== f{} STEP#{} {} tris={} fwd={}", f.face_id + 1, f.step_face_id, f.surface_type, tris, f.forward);
            if let Surface::Cone(c) = &f.surface {
                println!("  cone: origin=({:.4},{:.4},{:.4}) axis=({:.4},{:.4},{:.4}) r0={:.4} ha={:.5} x_dir=({:.4},{:.4},{:.4})",
                    c.origin.x, c.origin.y, c.origin.z, c.axis.x, c.axis.y, c.axis.z,
                    c.radius, c.half_angle, c.x_dir.x, c.x_dir.y, c.x_dir.z);
            }
            if let Surface::Cylinder(c) = &f.surface {
                println!("  cyl: origin=({:.4},{:.4},{:.4}) axis=({:.4},{:.4},{:.4}) r={:.4} x_dir=({:.4},{:.4},{:.4})",
                    c.origin.x, c.origin.y, c.origin.z, c.axis.x, c.axis.y, c.axis.z,
                    c.radius, c.x_dir.x, c.x_dir.y, c.x_dir.z);
            }
            for (li, poly) in f.outer_uv_boundary.iter().enumerate() {
                let (mut u0, mut u1, mut v0, mut v1) = (f64::MAX, f64::MIN, f64::MAX, f64::MIN);
                for q in poly { u0=u0.min(q.u); u1=u1.max(q.u); v0=v0.min(q.v); v1=v1.max(q.v); }
                println!("  outer_uv_loop[{}] n={} u=[{:+.4},{:+.4}] v=[{:+.4},{:+.4}]", li, poly.len(), u0, u1, v0, v1);
                let lim = if full { poly.len() } else { 40.min(poly.len()) };
                for (i, q) in poly.iter().take(lim).enumerate() {
                    println!("    uv[{:>3}] = ({:+.4}, {:+.4})", i, q.u, q.v);
                }
                if poly.len() > lim { println!("    ... ({} more)", poly.len() - lim); }
            }
            for (li, hole) in f.inner_uv_boundaries.iter().flatten().enumerate() {
                let (mut u0, mut u1, mut v0, mut v1) = (f64::MAX, f64::MIN, f64::MAX, f64::MIN);
                for q in hole.iter() { u0=u0.min(q.u); u1=u1.max(q.u); v0=v0.min(q.v); v1=v1.max(q.v); }
                println!("  inner_uv_loop[{}] n={} u=[{:+.4},{:+.4}] v=[{:+.4},{:+.4}]", li, hole.len(), u0, u1, v0, v1);
            }
            // 3D boundary loops (emission ring, LOD-sampled)
            for (li, poly) in f.outer_boundary.iter().enumerate() {
                let (mut x0, mut x1) = (f64::MAX, f64::MIN);
                for q in poly { x0 = x0.min(q.x); x1 = x1.max(q.x); }
                println!("  outer_3d_loop[{}] n={} x=[{:+.4},{:+.4}]", li, poly.len(), x0, x1);
                let lim = if full { poly.len() } else { 34.min(poly.len()) };
                for (i, q) in poly.iter().take(lim).enumerate() {
                    println!("    p[{:>3}] = ({:+.4},{:+.4},{:+.4})", i, q.x, q.y, q.z);
                }
                if poly.len() > lim { println!("    ... ({} more)", poly.len() - lim); }
            }
            println!("  uv_triangles: {}", f.uv_triangles.len());
            let tlim = if full { f.uv_triangles.len() } else { 12.min(f.uv_triangles.len()) };
            for (i, t) in f.uv_triangles.iter().take(tlim).enumerate() {
                println!("    t[{:>3}]=({:+.4},{:+.4})({:+.4},{:+.4})({:+.4},{:+.4})",
                    i, t[0].u, t[0].v, t[1].u, t[1].v, t[2].u, t[2].v);
            }
            if f.uv_triangles.len() > tlim { println!("    ... ({} more)", f.uv_triangles.len() - tlim); }
        }
        break;
    }
}
