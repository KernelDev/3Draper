//! s160-п.1 diagnostic: SEAM-LEVEL anatomy of the #10211 converging-end
//! wheels — the s159 verdict ("уровень ШВА: кросс-фейс тесселяция
//! кэш-цепочки сходящихся концов — s160-кандидат №1") turned into a
//! measurement: per razor face (auto: top boundary-edge owners), per
//! ring, EVERY consecutive ear (v_i, v_{i+k}, v_{i+k+1}) over spans
//! k = 1..MAX_SPAN in both ring directions with thickness (2·area /
//! shortest edge — the EXACT s158/`remove_cross_face_fold_flaps`
//! formula) below `res_tol` is logged as WHEEL BAIT, grouped by apex
//! vertex.  Per wheel: growth profile (thickness vs span), the
//! minimal skip-set (points whose removal kills every remaining
//! same-side bait ear), and the CHORD DEVIATION of each dropped point
//! from the post-skip chord (the seam-geometry budget).  Plus the
//! seam-ownership map: which other faces carry the same bait points
//! bit-identically (the cross-face contract side).
//!
//! Mirrors the corpus path exactly (all_files_test --single): parse →
//! step_structure_lazy → OwnedStepConversionContext::new_with_lod →
//! triangulate_pending per pending instance. Read-only.
//!
//! Usage:
//!   s160_seam_chain_probe <step_file> <brep_id> [--res <f64>] [--span <n>]

use draper_geometry::{Point2d, Point3d, Surface};
use draper_step::{parse_step, step_structure_lazy, OwnedStepConversionContext};
use std::collections::{HashMap, HashSet};

const MAX_SPAN: usize = 16;

fn dist(a: &Point3d, b: &Point3d) -> f64 {
    ((a.x - b.x).powi(2) + (a.y - b.y).powi(2) + (a.z - b.z).powi(2)).sqrt()
}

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

/// EXACT production thickness formula (s158_count_rim_needles /
/// remove_cross_face_fold_flaps): 2·|cross| / shortest edge.
fn ear_thickness(a: &Point3d, b: &Point3d, c: &Point3d) -> f64 {
    let e1 = [b.x - a.x, b.y - a.y, b.z - a.z];
    let e2 = [c.x - a.x, c.y - a.y, c.z - a.z];
    let cx = e1[1] * e2[2] - e1[2] * e2[1];
    let cy = e1[2] * e2[0] - e1[0] * e2[2];
    let cz = e1[0] * e2[1] - e1[1] * e2[0];
    let cross = (cx * cx + cy * cy + cz * cz).sqrt();
    if cross <= 1e-30 {
        return 0.0;
    }
    let l01 = (e1[0] * e1[0] + e1[1] * e1[1] + e1[2] * e1[2]).sqrt();
    let e3 = [c.x - b.x, c.y - b.y, c.z - b.z];
    let l12 = (e3[0] * e3[0] + e3[1] * e3[1] + e3[2] * e3[2]).sqrt();
    let e4 = [a.x - c.x, a.y - c.y, a.z - c.z];
    let l20 = (e4[0] * e4[0] + e4[1] * e4[1] + e4[2] * e4[2]).sqrt();
    let shortest = l01.min(l12).min(l20);
    if shortest > 1e-15 {
        cross / shortest
    } else {
        0.0
    }
}

/// point bits key
fn key(p: &Point3d) -> (u64, u64, u64) {
    let norm = |x: f64| (if x == 0.0 { 0.0 } else { x }).to_bits();
    (norm(p.x), norm(p.y), norm(p.z))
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
    let res_tol: f64 = args
        .iter()
        .position(|a| a == "--res")
        .and_then(|i| args.get(i + 1))
        .and_then(|s| s.parse().ok())
        .unwrap_or(2.0e-4);

    let content = std::fs::read_to_string(&path).expect("read");
    let step_file = parse_step(&content).expect("parse");
    let (_tree, pending) = step_structure_lazy(&step_file);

    let mut ctx = OwnedStepConversionContext::new_with_lod(step_file, 1.0);

    for p in pending.iter() {
        if p.brep_id != target {
            continue;
        }
        let Some(inst) = ctx.triangulate_pending(p) else {
            continue;
        };

        let mesh = &inst.mesh;
        let fids = mesh.triangle_face_ids.as_ref();

        // ── boundary edges per owner fid (auto face selection) ──
        let mut edge_use: HashMap<(u32, u32), Vec<(usize, u64)>> = HashMap::new();
        for (ti, tri) in mesh.triangles.iter().enumerate() {
            let fid = fids.and_then(|f| f.get(ti)).copied().unwrap_or(u64::MAX);
            let [a, b, c] = *tri;
            for (v0, v1) in [(a, b), (b, c), (c, a)] {
                edge_use
                    .entry((v0.min(v1), v0.max(v1)))
                    .or_default()
                    .push((ti, fid));
            }
        }
        let mut bnd_by_fid: HashMap<u64, usize> = HashMap::new();
        let mut tot_bnd = 0usize;
        for (_k, users) in edge_use.iter() {
            if users.len() == 1 {
                tot_bnd += 1;
                *bnd_by_fid.entry(users[0].1).or_default() += 1;
            }
        }
        println!(
            "=== brep={} inst V={} T={} faces={} bnd={} ===",
            p.brep_id,
            mesh.vertex_count(),
            mesh.triangle_count(),
            inst.faces.len(),
            tot_bnd
        );
        let mut by_n: Vec<(u64, usize)> = bnd_by_fid.iter().map(|(f, e)| (*f, *e)).collect();
        by_n.sort_by_key(|(_, n)| std::cmp::Reverse(*n));
        println!("bnd owners: {:?}", by_n);

        // ── global point ownership: bits-key → set of (fid, ring-idx) ──
        let mut pt_owners: HashMap<(u64, u64, u64), HashSet<u64>> = HashMap::new();
        for fi in inst.faces.iter() {
            for poly in fi.outer_boundary.iter() {
                for q in poly.iter() {
                    pt_owners.entry(key(q)).or_default().insert(fi.face_id);
                }
            }
            for hole in fi.inner_boundaries.iter() {
                for q in hole.iter() {
                    pt_owners.entry(key(q)).or_default().insert(fi.face_id);
                }
            }
        }

        // ── per selected face: ring wheel census ──
        let wanted: Vec<u64> = by_n.iter().take(3).map(|(f, _)| *f).collect();
        println!("res_tol={:.3e} MAX_SPAN={}", res_tol, MAX_SPAN);

        for fid in &wanted {
            let Some(fi) = inst.faces.iter().find(|f| f.face_id == *fid) else {
                continue;
            };
            let mut rings: Vec<(usize, &Vec<Point3d>)> = Vec::new();
            for (i, poly) in fi.outer_boundary.iter().enumerate() {
                rings.push((i, poly));
            }
            for (i, hole) in fi.inner_boundaries.iter().enumerate() {
                rings.push((100 + i, hole));
            }
            println!(
                "\n########## fid {} (type={}, outer edges {}, holes {}) ##########",
                fid,
                fi.surface_type,
                fi.outer_boundary.len(),
                fi.inner_boundaries.len()
            );
            for (rid, ring) in rings.iter() {
                if ring.len() < 8 {
                    continue;
                }
                // closed?
                let closed = dist(&ring[0], &ring[ring.len() - 1]) < 1e-12;
                let n = if closed { ring.len() - 1 } else { ring.len() };
                // step stats
                let mut steps = Vec::new();
                for i in 1..ring.len() {
                    steps.push(dist(&ring[i - 1], &ring[i]));
                }
                steps.sort_by(|a, b| a.partial_cmp(b).unwrap());
                println!(
                    "-- ring {} ({} pts, closed={}): step min={:.3e} p25={:.3e} med={:.3e} max={:.3e}",
                    rid,
                    ring.len(),
                    closed,
                    steps.first().copied().unwrap_or(0.0),
                    steps[steps.len() / 4],
                    steps[steps.len() / 2],
                    steps.last().copied().unwrap_or(0.0)
                );

                // WHEEL CENSUS: apex i, span k, direction +1/-1
                let at = |i: usize| -> Point3d { ring[i % n] };
                let mut wheels: HashMap<usize, Vec<(isize, usize, f64)>> = HashMap::new();
                for i in 0..n {
                    for dir in [1isize, -1isize] {
                        for k in 1..=MAX_SPAN.min(n / 2) {
                            let ia = ((i as isize + dir * k as isize).rem_euclid(n as isize)) as usize;
                            let ib = ((i as isize + dir * (k as isize + 1)).rem_euclid(n as isize)) as usize;
                            if ia == ib || ia == i || ib == i {
                                continue;
                            }
                            let th = ear_thickness(&at(i), &at(ia), &at(ib));
                            if th < res_tol {
                                wheels.entry(i).or_default().push((dir, k, th));
                            }
                        }
                    }
                }
                if wheels.is_empty() {
                    println!("   no rim-bait ears (thickness < res_tol) anywhere");
                    continue;
                }
                // report per wheel, sorted by bait count
                let mut wl: Vec<(usize, &Vec<(isize, usize, f64)>)> =
                    wheels.iter().map(|(k, v)| (*k, v)).collect();
                wl.sort_by_key(|(_, v)| std::cmp::Reverse(v.len()));
                println!("   WHEELS: {} apex vertices with bait ears", wl.len());
                for (apex, rows) in wl.iter().take(12) {
                    let p = &at(*apex);
                    let plus: Vec<(usize, f64)> = rows
                        .iter()
                        .filter(|r| r.0 == 1)
                        .map(|r| (r.1, r.2))
                        .collect();
                    let minus: Vec<(usize, f64)> = rows
                        .iter()
                        .filter(|r| r.0 == -1)
                        .map(|r| (r.1, r.2))
                        .collect();
                    println!(
                        "   apex #{} ({:.4},{:.4},{:.4}) owners={:?}",
                        apex,
                        p.x,
                        p.y,
                        p.z,
                        pt_owners.get(&key(p)).cloned().unwrap_or_default()
                    );
                    let fmt = |v: &Vec<(usize, f64)>| -> String {
                        v.iter()
                            .map(|(k, t)| format!("k{}:{:.2e}", k, t))
                            .collect::<Vec<_>>()
                            .join(" ")
                    };
                    println!("      dir+ : {}", fmt(&plus));
                    println!("      dir- : {}", fmt(&minus));

                    // ── skip-set candidate: minimal j so that every ear
                    // (apex, v_{j+1}, v_{j+2}) has thickness >= res_tol,
                    // per direction; chord deviation of dropped points
                    // from chord apex→v_{j+1}.
                    for dir in [1isize, -1isize] {
                        let rows_d: Vec<usize> = rows
                            .iter()
                            .filter(|r| r.0 == dir)
                            .map(|r| r.1)
                            .collect();
                        if rows_d.is_empty() {
                            continue;
                        }
                        let j = rows_d.iter().max().copied().unwrap(); // drop k=1..j on this side
                        let keep = ((*apex as isize + dir * (j as isize + 1)).rem_euclid(n as isize)) as usize;
                        let mut devs = Vec::new();
                        for k in 1..=j {
                            let q = ((*apex as isize + dir * k as isize).rem_euclid(n as isize)) as usize;
                            devs.push((k, dist_seg(&at(q), &at(*apex), &at(keep))));
                        }
                        let dmax = devs.iter().map(|d| d.1).fold(f64::NEG_INFINITY, f64::max);
                        println!(
                            "      dir{} skip j={} (drop {}..{}), chord apex->#{} len={:.5}, drop-dev max={:.3e} [{:?}]",
                            if dir == 1 { '+' } else { '-' },
                            j,
                            1,
                            j,
                            keep,
                            dist(&at(*apex), &at(keep)),
                            dmax,
                            devs.iter().map(|(k, d)| format!("k{}:{:.2e}", k, d)).collect::<Vec<_>>()
                        );
                    }
                }
                // UV ring dump around the worst apex for emission context
                if let Some((apex, _)) = wl.first() {
                    if let Some(uvring) = fi.outer_uv_boundary.iter().nth(*rid % fi.outer_uv_boundary.len()) {
                        let un = if closed { uvring.len() - 1 } else { uvring.len() };
                        let mut line = format!("   UV around apex #{}:", apex);
                        for k in -4i32..=6 {
                            let idx = (*apex as i32 + k).rem_euclid(un as i32) as usize;
                            line.push_str(&format!(
                                " [{:.4},{:.4}]",
                                uvring[idx].u, uvring[idx].v
                            ));
                        }
                        println!("{}", line);
                    }
                }
            }
        }
        break; // first matching instance only
    }
}
