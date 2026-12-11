// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 KernelDev
//! List every face of a BREP with surface params + tri counts.
//! Usage: s140_brep_faces <file.stp> <brep_id>
use draper_geometry::Surface;

fn main() {
    env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("error")).init();
    let args: Vec<String> = std::env::args().collect();
    let path = args.get(1).cloned().unwrap_or_else(|| "test/transmission_top.stp".to_string());
    let brep_id: i64 = args.get(2).and_then(|s| s.parse().ok()).unwrap_or(7617);

    let content = std::fs::read_to_string(&path).expect("read");
    let step_file = draper_step::parser::parse_step(&content).expect("parse");
    let (_tree, pending) = draper_step::step_structure_lazy(&step_file);
    let mut ctx = draper_step::OwnedStepConversionContext::new(step_file);

    for p in &pending {
        if p.brep_id != brep_id { continue; }
        let Some(inst) = ctx.triangulate_pending(p) else { break };
        println!("BREP #{} '{}' — {} faces", p.brep_id, inst.name, inst.faces.len());
        for (fi, f) in inst.faces.iter().enumerate() {
            let tris = f.triangle_range.1 - f.triangle_range.0;
            let params = match &f.surface {
                Surface::Torus(t) => format!("R={:.3} r={:.3} c=({:.2},{:.2},{:.2})",
                    t.major_radius, t.minor_radius, t.center.x, t.center.y, t.center.z),
                Surface::Cylinder(c) => format!("r={:.3} c=({:.2},{:.2},{:.2})",
                    c.radius, c.origin.x, c.origin.y, c.origin.z),
                Surface::Cone(c) => format!("r={:.3}", c.half_angle),
                Surface::Sphere(s) => format!("r={:.3}", s.radius),
                Surface::Plane(_) => "plane".into(),
                _ => String::new(),
            };
            // UV domain extent from uv triangles
            let (mut u0, mut u1, mut v0, mut v1) = (f64::MAX, f64::MIN, f64::MAX, f64::MIN);
            for t in &f.uv_triangles {
                for p in t {
                    u0 = u0.min(p.u); u1 = u1.max(p.u);
                    v0 = v0.min(p.v); v1 = v1.max(p.v);
                }
            }
            println!(
                "f{:>3} STEP#{:<6} {:<10} {:<44} tris={:<5} u=[{:.3},{:.3}] v=[{:.3},{:.3}] void={}",
                fi + 1, f.step_face_id, f.surface_type.split('(').next().unwrap_or("?"), params,
                tris, u0, u1, v0, v1, f.is_void
            );
        }
        break;
    }
}
