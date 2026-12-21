//! s157-п.1 diagnostic: EMISSION anatomy of the razor-band faces on a single
//! BREP instance — per-face surface/UV-domain structure, strip-eligibility
//! (full-range corners vs face-bbox corners, ruling-side collinearity),
//! shared-polyline census between faces, and the T-interleaving metric of
//! the emitted boundary chains.
//!
//! Mirrors the corpus path exactly (all_files_test --single): parse →
//! step_structure_lazy → OwnedStepConversionContext::new_with_lod →
//! triangulate_pending per pending instance. Read-only.
//!
//! Usage:
//!   s157_emission_probe <step_file> <brep_id> [--faces 82,96]
//!   --faces optional; without it, faces are AUTO-DETECTED as the top
//!   boundary-edge owners of the instance mesh (the razor-band faces).

use draper_geometry::{Point2d, Point3d, Surface};
use draper_step::{parse_step, step_structure_lazy, OwnedStepConversionContext};
use std::collections::{HashMap, HashSet};

fn dist(a: &Point3d, b: &Point3d) -> f64 {
    ((a.x - b.x).powi(2) + (a.y - b.y).powi(2) + (a.z - b.z).powi(2)).sqrt()
}

/// distance from p to segment ab
fn dist_seg(p: &Point3d, a: &Point3d, b: &Point3d) -> f64 {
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
    let t = ((apx * abx + apy * aby + apz * abz) / len2).clamp(0.0, 1.0);
    let cx = a.x + t * abx;
    let cy = a.y + t * aby;
    let cz = a.z + t * abz;
    ((p.x - cx).powi(2) + (p.y - cy).powi(2) + (p.z - cz).powi(2)).sqrt()
}

/// polyline point-to-segment distance
fn poly_dist(p: &Point3d, poly: &[Point3d]) -> f64 {
    let mut best = f64::INFINITY;
    if poly.len() == 1 {
        return dist(p, &poly[0]);
    }
    for w in 0..poly.len() - 1 {
        let d = dist_seg(p, &poly[w], &poly[w + 1]);
        if d < best {
            best = d;
        }
    }
    best
}

/// canonical polyline key for bit-identity comparison (either direction)
fn poly_key(poly: &[Point3d]) -> Vec<(u64, u64, u64)> {
    let norm = |x: f64| (if x == 0.0 { 0.0 } else { x }).to_bits();
    let fwd: Vec<(u64, u64, u64)> =
        poly.iter().map(|p| (norm(p.x), norm(p.y), norm(p.z))).collect();
    let mut rev = fwd.clone();
    rev.reverse();
    if fwd <= rev {
        fwd
    } else {
        rev
    }
}

fn median(mut v: Vec<f64>) -> f64 {
    if v.is_empty() {
        return f64::NAN;
    }
    v.sort_by(|a, b| a.partial_cmp(b).unwrap());
    v[v.len() / 2]
}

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
    let faces_arg: Option<Vec<u64>> = args.iter().position(|a| a == "--faces").map(|i| {
        args.get(i + 1)
            .map(|s| {
                s.split(',')
                    .filter_map(|x| x.parse().ok())
                    .collect::<Vec<u64>>()
            })
            .unwrap_or_default()
    });

    let content = std::fs::read_to_string(&path).expect("read");
    let step_file = parse_step(&content).expect("parse");
    let (_tree, pending) = step_structure_lazy(&step_file);

    let mut ctx = OwnedStepConversionContext::new_with_lod(step_file, 1.0);

    let mut processed = 0usize;
    for p in pending.iter() {
        if p.brep_id != target {
            continue;
        }
        let Some(inst) = ctx.triangulate_pending(p) else {
            continue;
        };
        processed += 1;

        println!(
            "=== inst#{} brep={} name={}: V={} T={} faces={} ===",
            processed - 1,
            p.brep_id,
            inst.name,
            inst.mesh.vertex_count(),
            inst.mesh.triangle_count(),
            inst.faces.len()
        );

        let mesh = &inst.mesh;
        let fids = mesh.triangle_face_ids.as_ref();

        // ── mesh-wide edge census: boundary edges per owner fid ──
        let mut edge_use: HashMap<(u32, u32), Vec<(usize, u64)>> = HashMap::new();
        for (ti, tri) in mesh.triangles.iter().enumerate() {
            let [a, b, c] = *tri;
            let fid = fids.and_then(|f| f.get(ti)).copied().unwrap_or(u64::MAX);
            for (v0, v1) in [(a, b), (b, c), (c, a)] {
                edge_use
                    .entry((v0.min(v1), v0.max(v1)))
                    .or_default()
                    .push((ti, fid));
            }
        }
        let mut bnd_by_fid: HashMap<u64, usize> = HashMap::new();
        let mut tot_bnd = 0usize;
        for (_key, users) in edge_use.iter() {
            if users.len() == 1 {
                tot_bnd += 1;
                *bnd_by_fid.entry(users[0].1).or_default() += 1;
            }
        }
        println!("total boundary edges: {}", tot_bnd);

        // ── face selection ──
        let wanted: Vec<u64> = match &faces_arg {
            Some(v) => v.clone(),
            None => {
                let mut by_n: Vec<(u64, usize)> =
                    bnd_by_fid.iter().map(|(f, e)| (*f, *e)).collect();
                by_n.sort_by_key(|(_, n)| std::cmp::Reverse(*n));
                println!("top boundary-edge owner faces:");
                for (f, n) in by_n.iter().take(12) {
                    println!("  fid {}: {} bnd", f, n);
                }
                by_n.iter().take(12).map(|(f, _)| *f).collect()
            }
        };

        // ── per-face vertex sets (for interleaving metrics) ──
        let mut fid_verts: HashMap<u64, HashSet<u32>> = HashMap::new();
        for (ti, tri) in mesh.triangles.iter().enumerate() {
            let fid = fids.and_then(|f| f.get(ti)).copied().unwrap_or(u64::MAX);
            for &v in tri.iter() {
                fid_verts.entry(fid).or_default().insert(v);
            }
        }

        // ── shared-polyline census between faces (bit-identity) ──
        let mut shared_map: HashMap<Vec<(u64, u64, u64)>, Vec<(u64, usize)>> = HashMap::new();
        for fi in inst.faces.iter() {
            for (ei, poly) in fi.outer_boundary.iter().enumerate() {
                if poly.len() >= 2 {
                    shared_map
                        .entry(poly_key(poly))
                        .or_default()
                        .push((fi.face_id, ei));
                }
            }
        }

        for fid in &wanted {
            let Some(fi) = inst.faces.iter().find(|f| f.face_id == *fid) else {
                println!("-- fid {}: NOT FOUND in FaceInfo", fid);
                continue;
            };
            println!(
                "\n-- fid {} (step_face_id={}, type={}, forward={}) --",
                fi.face_id, fi.step_face_id, fi.surface_type, fi.forward
            );
            let pts_per_edge: Vec<usize> = fi.outer_boundary.iter().map(|p| p.len()).collect();
            println!(
                "  outer edges: {} (pts each: {:?}), inner: {}",
                fi.outer_boundary.len(),
                pts_per_edge,
                fi.inner_boundaries.len()
            );

            // Nurbs specifics: degrees, full range, face UV bbox, strip checks
            let mut ub = (f64::INFINITY, f64::NEG_INFINITY);
            let mut vb = (f64::INFINITY, f64::NEG_INFINITY);
            for poly in fi.outer_uv_boundary.iter() {
                for uv in poly.iter() {
                    ub.0 = ub.0.min(uv.u);
                    ub.1 = ub.1.max(uv.u);
                    vb.0 = vb.0.min(uv.v);
                    vb.1 = vb.1.max(uv.v);
                }
            }
            if !fi.outer_uv_boundary.iter().flatten().any(|_| true) {
                println!("  (no UV boundary available)");
            } else {
                println!(
                    "  face UV bbox: u[{:.4},{:.4}] v[{:.4},{:.4}]",
                    ub.0, ub.1, vb.0, vb.1
                );
                // closure + uv spans of each boundary polyline
                for (ei, (poly3, polyuv)) in fi
                    .outer_boundary
                    .iter()
                    .zip(fi.outer_uv_boundary.iter())
                    .enumerate()
                {
                    let closed = poly3.len() > 2
                        && dist(&poly3[0], &poly3[poly3.len() - 1]) < 1e-9;
                    let us: Vec<f64> = polyuv.iter().map(|uv| uv.u).collect();
                    let vs: Vec<f64> = polyuv.iter().map(|uv| uv.v).collect();
                    let u_span = us.iter().cloned().fold(f64::NEG_INFINITY, f64::max)
                        - us.iter().cloned().fold(f64::INFINITY, f64::min);
                    let v_span = vs.iter().cloned().fold(f64::NEG_INFINITY, f64::max)
                        - vs.iter().cloned().fold(f64::INFINITY, f64::min);
                    // spacing stats
                    let mut spacings = Vec::new();
                    for w in 1..poly3.len() {
                        spacings.push(dist(&poly3[w - 1], &poly3[w]));
                    }
                    println!(
                        "    edge {}: {} pts, closed={}, uv u-span={:.4} v-span={:.4}, step med={:.5}",
                        ei,
                        poly3.len(),
                        closed,
                        u_span,
                        v_span,
                        median(spacings)
                    );
                }
            }
            if let Surface::Nurbs(n) = &fi.surface {
                let (u0, u1) = n.u_range();
                let (v0, v1) = n.v_range();
                println!(
                    "  nurbs deg={}/{} ctrl={}x{} full_range u[{:.4},{:.4}] v[{:.4},{:.4}]",
                    n.u_degree,
                    n.v_degree,
                    n.control_points.len(),
                    n.control_points.first().map(|r| r.len()).unwrap_or(0),
                    u0, u1, v0, v1
                );
                let flat: Vec<Point2d> = fi.outer_uv_boundary.iter().flatten().copied().collect();
                if flat.len() >= 4 {
                    let ur = u1 - u0;
                    let vr = v1 - v0;
                    let mut ok_full = true;
                    for &(uc, vc) in &[(u0, v0), (u0, v1), (u1, v0), (u1, v1)] {
                        if flat.iter().map(|uv| (uv.u - uc).abs()).fold(f64::INFINITY, f64::min) > 0.02 * ur
                            || flat.iter().map(|uv| (uv.v - vc).abs()).fold(f64::INFINITY, f64::min)
                                > 0.02 * vr
                        {
                            ok_full = false;
                        }
                    }
                    let fur = (ub.1 - ub.0).max(1e-12);
                    let fvr = (vb.1 - vb.0).max(1e-12);
                    let mut ok_bbox = true;
                    for &(uc, vc) in &[(ub.0, vb.0), (ub.0, vb.1), (ub.1, vb.0), (ub.1, vb.1)] {
                        if flat.iter().map(|uv| (uv.u - uc).abs()).fold(f64::INFINITY, f64::min) > 0.02 * fur
                            || flat.iter().map(|uv| (uv.v - vc).abs()).fold(f64::INFINITY, f64::min)
                                > 0.02 * fvr
                        {
                            ok_bbox = false;
                        }
                    }
                    println!(
                        "  strip corner check: full-range={} face-bbox={}",
                        ok_full, ok_bbox
                    );
                    // per-edge: 3D straightness + uv spans
                    for (ei, (poly3, polyuv)) in fi
                        .outer_boundary
                        .iter()
                        .zip(fi.outer_uv_boundary.iter())
                        .enumerate()
                    {
                        if poly3.len() < 2 {
                            continue;
                        }
                        let mut straight = true;
                        let p0 = &poly3[0];
                        let p1 = &poly3[poly3.len() - 1];
                        for q in poly3.iter().take(poly3.len() - 1).skip(1) {
                            if dist_seg(q, p0, p1) > 1e-9 {
                                straight = false;
                                break;
                            }
                        }
                        let us: Vec<f64> = polyuv.iter().map(|uv| uv.u).collect();
                        let vs: Vec<f64> = polyuv.iter().map(|uv| uv.v).collect();
                        let u_span = us.iter().cloned().fold(f64::NEG_INFINITY, f64::max)
                            - us.iter().cloned().fold(f64::INFINITY, f64::min);
                        let v_span = vs.iter().cloned().fold(f64::NEG_INFINITY, f64::max)
                            - vs.iter().cloned().fold(f64::INFINITY, f64::min);
                        println!(
                            "    edge {}: {} pts, 3D-straight={}, uv u-span={:.4} v-span={:.4}",
                            ei, poly3.len(), straight, u_span, v_span
                        );
                    }
                }
            }

            // ── shared edges with other faces ──
            let mut shared_with: HashMap<u64, usize> = HashMap::new();
            for (ei, poly) in fi.outer_boundary.iter().enumerate() {
                if let Some(users) = shared_map.get(&poly_key(poly)) {
                    if users.len() >= 2 {
                        for (of, oe) in users.iter() {
                            if *of != fi.face_id || *oe != ei {
                                *shared_with.entry(*of).or_default() += 1;
                            }
                        }
                    }
                }
            }
            let mut sw: Vec<_> = shared_with.iter().collect();
            sw.sort_by_key(|(_, n)| std::cmp::Reverse(**n));
            println!(
                "  shared polylines with faces: {:?}",
                sw.iter()
                    .take(6)
                    .map(|(f, n)| format!("fid {} x{}", f, n))
                    .collect::<Vec<_>>()
            );

            // ── exact dump of the face's own polyline (for offline
            // bit-matching against the pre-merge emission dump) ──
            if std::env::var("DRAPPER_S157_DUMP_POLY").is_ok() {
                for (ei, poly) in fi.outer_boundary.iter().enumerate() {
                    for (wi, p) in poly.iter().enumerate() {
                        println!(
                            "POLY fid {} edge {} pt {} {:.12} {:.12} {:.12}",
                            fi.face_id, ei, wi, p.x, p.y, p.z
                        );
                    }
                }
                if let Surface::Sphere(sph) = &fi.surface {
                    println!(
                        "SPHERE fid {} center {:.12} {:.12} {:.12} r {:.12}",
                        fi.face_id, sph.center.x, sph.center.y, sph.center.z, sph.radius
                    );
                }
            }

            // ── emission anatomy: chain structure of this face's triangles ──
            let tris_f: Vec<usize> = (0..mesh.triangles.len())
                .filter(|ti| fids.and_then(|f| f.get(*ti)).copied() == Some(*fid))
                .collect();
            let mut vtri: HashMap<u32, usize> = HashMap::new();
            for &ti in tris_f.iter() {
                for &v in mesh.triangles[ti].iter() {
                    *vtri.entry(v).or_default() += 1;
                }
            }
            let deg2: Vec<u32> = vtri
                .iter()
                .filter(|(_, c)| **c == 2)
                .map(|(v, _)| *v)
                .collect();
            let bnd_edges = bnd_by_fid.get(fid).copied().unwrap_or(0);
            println!(
                "  emitted: {} tris, {} verts (deg2: {}), mesh-bnd edges owned: {}",
                tris_f.len(),
                vtri.len(),
                deg2.len(),
                bnd_edges
            );

            // ── polyline-level T-interleaving (PRE-emission): for each of
            // this face's own polyline points, distance to the nearest point
            // of ANY other face's outer_boundary polylines ──
            {
                let own: Vec<&Point3d> = fi
                    .outer_boundary
                    .iter()
                    .flatten()
                    .collect();
                let mut best_d = Vec::new();
                let mut best_fid = 0u64;
                let mut hist = HashMap::new();
                for op in own.iter() {
                    let mut bd = f64::INFINITY;
                    let mut bf = 0u64;
                    for ofi in inst.faces.iter() {
                        if ofi.face_id == fi.face_id {
                            continue;
                        }
                        for p in ofi.outer_boundary.iter().flatten() {
                            let d = dist(op, p);
                            if d < bd {
                                bd = d;
                                bf = ofi.face_id;
                            }
                            if bd < 1e-9 {
                                break;
                            }
                        }
                        if bd < 1e-9 {
                            break;
                        }
                    }
                    best_d.push(bd);
                    *hist.entry(bf).or_default() += 1;
                    if bf != 0 && bf != best_fid {
                        let _ = best_fid;
                        best_fid = bf;
                    }
                }
                let n_zero = best_d.iter().filter(|d| **d < 1e-9).count();
                let n_sub = best_d.iter().filter(|d| **d < 1e-3).count();
                let mut top_n: Vec<(&u64, &usize)> = hist.iter().collect();
                top_n.sort_by_key(|(_, n)| std::cmp::Reverse(**n));
                println!(
                    "  own polyline pts vs OTHER faces' polylines: min={:.6} med={:.5} max={:.5} | bit-identical {}/{} sub-1e-3 {}/{}",
                    best_d.iter().cloned().fold(f64::INFINITY, f64::min),
                    median(best_d.clone()),
                    best_d.iter().cloned().fold(f64::NEG_INFINITY, f64::max),
                    n_zero,
                    best_d.len(),
                    n_sub,
                    best_d.len()
                );
                println!(
                    "  nearest-face attribution: {:?}",
                    top_n
                        .iter()
                        .take(4)
                        .map(|(f, n)| format!("fid {} x{}", f, n))
                        .collect::<Vec<_>>()
                );
            }

            // ── TEAR ANATOMY: the int-int bnd edges = tears; dump the
            // deg2 zigzag chain, radial distances, razor-tri census ──
            if let Surface::Sphere(sph) = &fi.surface {
                println!(
                    "  sphere center=({:.4},{:.4},{:.4}) r={:.4}",
                    sph.center.x, sph.center.y, sph.center.z, sph.radius
                );
                let radial = |p: &Point3d| -> f64 { dist(p, &sph.center) };
                // deg2 chain radial census
                let mut rads: Vec<f64> = deg2
                    .iter()
                    .take(300)
                    .map(|v| radial(&mesh.vertices[*v as usize]))
                    .collect();
                if !rads.is_empty() {
                    rads.sort_by(|a, b| a.partial_cmp(b).unwrap());
                    println!(
                        "  deg2 radial dist from sphere center: min={:.4} p25={:.4} med={:.4} max={:.4} (r={:.4})",
                        rads[0],
                        rads[rads.len() / 4],
                        rads[rads.len() / 2],
                        rads[rads.len() - 1],
                        sph.radius
                    );
                    // dump first 12 chain vertices
                    for (i, &v) in deg2.iter().take(12).enumerate() {
                        let p = &mesh.vertices[v as usize];
                        println!(
                            "    chain[{}] v{} ({:.4},{:.4},{:.4}) radial={:.4}",
                            i, v, p.x, p.y, p.z, radial(p)
                        );
                    }
                }
                // razor census of this face's triangles
                let mut n_1e4 = 0;
                let mut n_1e3 = 0;
                let mut n_1e2 = 0;
                let mut n_tris = 0;
                for &ti in tris_f.iter() {
                    let [a, b, c] = mesh.triangles[ti];
                    let (pa, pb, pc) = (
                        &mesh.vertices[a as usize],
                        &mesh.vertices[b as usize],
                        &mesh.vertices[c as usize],
                    );
                    // min altitude of the triangle
                    let h_ab = dist_seg(pc, pa, pb);
                    let h_bc = dist_seg(pa, pb, pc);
                    let h_ca = dist_seg(pb, pc, pa);
                    let hmin = h_ab.min(h_bc).min(h_ca);
                    n_tris += 1;
                    if hmin < 1e-4 {
                        n_1e4 += 1;
                    }
                    if hmin < 1e-3 {
                        n_1e3 += 1;
                    }
                    if hmin < 1e-2 {
                        n_1e2 += 1;
                    }
                }
                println!(
                    "  tri razor census (min altitude): <1e-4: {}, <1e-3: {}, <1e-2: {} of {}",
                    n_1e4, n_1e3, n_1e2, n_tris
                );
                // UV polygon dump (every 10th point)
                let flatuv: Vec<Point2d> =
                    fi.outer_uv_boundary.iter().flatten().copied().collect();
                let mut s = String::new();
                for (i, uv) in flatuv.iter().enumerate() {
                    if i % 10 == 0 {
                        s.push_str(&format!("({:.3},{:.3}) ", uv.u, uv.v));
                    }
                }
                println!("  UV polygon (every 10th): {}", s);
            }

            // ── bnd-edge classification: rim-rim / interior-rim / interior ──
            {
                // edges owned (single user) by this face
                let mut edges_f: Vec<(u32, u32)> = Vec::new();
                for (&key, users) in edge_use.iter() {
                    if users.len() == 1 && users[0].1 == *fid {
                        edges_f.push(key);
                    }
                }
                // own polyline points as a flat vec
                let own: Vec<&Point3d> =
                    fi.outer_boundary.iter().flatten().collect();
                let on_own = |v: u32| -> bool {
                    let p = &mesh.vertices[v as usize];
                    own.iter().any(|q| dist(p, q) < 1e-9)
                };
                let (mut rim_rim, mut rim_int, mut int_int) = (0usize, 0usize, 0usize);
                let mut examples: Vec<String> = Vec::new();
                for (a, b) in edges_f.iter() {
                    let (oa, ob) = (on_own(*a), on_own(*b));
                    if oa && ob {
                        rim_rim += 1;
                    } else if oa || ob {
                        rim_int += 1;
                    } else {
                        int_int += 1;
                    }
                    if examples.len() < 8 {
                        let pa = &mesh.vertices[*a as usize];
                        let pb = &mesh.vertices[*b as usize];
                        examples.push(format!(
                            "  bnd {}-{} len={:.5} ({:.3},{:.3},{:.3})-({:.3},{:.3},{:.3}) rim={}/{}",
                            a, b, dist(pa, pb), pa.x, pa.y, pa.z, pb.x, pb.y, pb.z, oa, ob
                        ));
                    }
                }
                println!(
                    "  bnd edge classes: rim-rim={} rim-int={} int-int={} (of {})",
                    rim_rim, rim_int, int_int, edges_f.len()
                );
                for e in examples.iter() {
                    println!("{}", e);
                }
                // s158 FINAL rulers: the fi polylines are BREP-LOCAL while
                // inst.mesh is WORLD — every earlier mesh-vs-polyline ruler
                // was frame-blind.  Inverse-apply the instance transform,
                // project through the face's plane basis, and classify
                // every single-user edge of the face against the TRUE rings
                // (outer + each hole).  For unwelded rim segments also
                // measure the partner side: nearest OTHER-face polyline
                // point (are partners near-but-different — a chain-density
                // / tessellation divergence — or entirely absent).
                {
                    // inst.transform is LOCAL→WORLD; invert it (rigid or
                    // affine placement: invert the upper-left 3×3, apply
                    // to the translation column).
                    let tr_inv: Option<[[f64; 4]; 4]> = inst.transform.and_then(|m| {
                        let det = m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
                            - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
                            + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
                        if det.abs() < 1e-12 {
                            return None;
                        }
                        let inv_det = 1.0 / det;
                        let mut r = [[0.0; 4]; 4];
                        r[0][0] = (m[1][1] * m[2][2] - m[1][2] * m[2][1]) * inv_det;
                        r[0][1] = (m[0][2] * m[2][1] - m[0][1] * m[2][2]) * inv_det;
                        r[0][2] = (m[0][1] * m[1][2] - m[0][2] * m[1][1]) * inv_det;
                        r[1][0] = (m[1][2] * m[2][0] - m[1][0] * m[2][2]) * inv_det;
                        r[1][1] = (m[0][0] * m[2][2] - m[0][2] * m[2][0]) * inv_det;
                        r[1][2] = (m[0][2] * m[1][0] - m[0][0] * m[1][2]) * inv_det;
                        r[2][0] = (m[1][0] * m[2][1] - m[1][1] * m[2][0]) * inv_det;
                        r[2][1] = (m[0][1] * m[2][0] - m[0][0] * m[2][1]) * inv_det;
                        r[2][2] = (m[0][0] * m[1][1] - m[0][1] * m[1][0]) * inv_det;
                        for k in 0..3 {
                            r[k][3] = -(r[k][0] * m[0][3] + r[k][1] * m[1][3] + r[k][2] * m[2][3]);
                            r[3][k] = 0.0;
                        }
                        r[3][3] = 1.0;
                        Some(r)
                    });
                    let to_local = |p: &Point3d| -> Point3d {
                        match &tr_inv {
                            Some(m) => {
                                let x = m[0][0] * p.x + m[0][1] * p.y + m[0][2] * p.z + m[0][3];
                                let y = m[1][0] * p.x + m[1][1] * p.y + m[1][2] * p.z + m[1][3];
                                let z = m[2][0] * p.x + m[2][1] * p.y + m[2][2] * p.z + m[2][3];
                                Point3d::new(x, y, z)
                            }
                            None => p.clone(),
                        }
                    };
                    // plane basis (local frame)
                    let (org, ux, uy, uz, vx, vy, vz) = if let Surface::Plane(pl) =
                        &fi.surface
                    {
                        (
                            [pl.origin.x, pl.origin.y, pl.origin.z],
                            pl.u_dir.x, pl.u_dir.y, pl.u_dir.z,
                            pl.v_dir.x, pl.v_dir.y, pl.v_dir.z,
                        )
                    } else {
                        ([0.0, 0.0, 0.0], 1.0, 0.0, 0.0, 0.0, 1.0, 0.0)
                    };
                    let to2 = |p: &Point3d| -> [f64; 2] {
                        let d = [p.x - org[0], p.y - org[1], p.z - org[2]];
                        [d[0] * ux + d[1] * uy + d[2] * uz, d[0] * vx + d[1] * vy + d[2] * vz]
                    };
                    let d_seg2 = |p: [f64; 2], a: [f64; 2], b: [f64; 2]| -> f64 {
                        let ab = [b[0] - a[0], b[1] - a[1]];
                        let ap = [p[0] - a[0], p[1] - a[1]];
                        let dd = ab[0] * ab[0] + ab[1] * ab[1];
                        if dd <= 1e-30 {
                            return (ap[0] * ap[0] + ap[1] * ap[1]).sqrt();
                        }
                        let t = ((ap[0] * ab[0] + ap[1] * ab[1]) / dd).clamp(0.0, 1.0);
                        ((p[0] - a[0] - t * ab[0]).powi(2) + (p[1] - a[1] - t * ab[1]).powi(2))
                            .sqrt()
                    };
                    // 2D ring polylines: outer + each hole (local frame)
                    let ring2: Vec<(usize, Vec<[f64; 2]>)> = {
                        let mut v = vec![(0usize, fi.outer_boundary.iter().flatten().map(|p| to2(p)).collect::<Vec<_>>())];
                        for (k, h) in fi.inner_boundaries.iter().enumerate() {
                            v.push((k + 1, h.iter().map(|p| to2(p)).collect::<Vec<_>>()));
                        }
                        v
                    };
                    let ring_d =
                        |q: [f64; 2]| -> (usize, f64) {
                            let mut best = (usize::MAX, f64::INFINITY);
                            for (k, r) in ring2.iter() {
                                let n = r.len();
                                if n < 2 {
                                    continue;
                                }
                                let d = (0..n)
                                    .map(|i| d_seg2(q, r[i], r[(i + 1) % n]))
                                    .fold(f64::INFINITY, f64::min);
                                if d < best.1 {
                                    best = (*k, d);
                                }
                            }
                            best
                        };
                    // other faces' polyline points (LOCAL frame, 3D)
                    let other_pts: Vec<&Point3d> = inst
                        .faces
                        .iter()
                        .filter(|f| f.face_id != *fid)
                        .flat_map(|f| {
                            f.outer_boundary.iter().chain(f.inner_boundaries.iter()).flatten()
                        })
                        .collect();
                    let mut per_ring: HashMap<usize, usize> = HashMap::new();
                    let mut examples: Vec<String> = Vec::new();
                    for &(a, b) in edges_f.iter() {
                        let pa = to_local(&mesh.vertices[a as usize]);
                        let pb = to_local(&mesh.vertices[b as usize]);
                        let (ra, da) = ring_d(to2(&pa));
                        let (rb, db) = ring_d(to2(&pb));
                        let ring = if da <= db { ra } else { rb };
                        *per_ring.entry(ring).or_default() += 1;
                        // partner-side distance (3D, local)
                        let near_a = other_pts
                            .iter()
                            .map(|q| dist(&pa, q))
                            .fold(f64::INFINITY, f64::min);
                        let near_b = other_pts
                            .iter()
                            .map(|q| dist(&pb, q))
                            .fold(f64::INFINITY, f64::min);
                        if examples.len() < 12 {
                            examples.push(format!(
                                "  unwelded ring{} seg {}-{} d_ring=({:.2e},{:.2e}) partner_min_d=({:.2e},{:.2e})",
                                ring, a, b, da, db, near_a, near_b
                            ));
                        }
                    }
                    println!("  s158 unwelded rim segments per ring (0=outer, k=hole k-1):");
                    let mut rings_sorted: Vec<(usize, usize)> =
                        per_ring.iter().map(|(k, v)| (*k, *v)).collect();
                    rings_sorted.sort();
                    for (k, v) in rings_sorted {
                        println!("    ring {}: {} bnd", k, v);
                    }
                    for e in examples.iter() {
                        println!("{}", e);
                    }
                }
            }
        }
        break;
    }
    println!("done ({} instance(s) of brep {} processed)", processed, target);
}
