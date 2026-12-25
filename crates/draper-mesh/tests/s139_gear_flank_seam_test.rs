//! s139-п.1 stage replay: reproduce the Extrusion-flank interior seam of
//! BREP#26907 f19 (transmission REV_GEAR_C) through the CDT stages.
//!
//! Input captured via DRAPPER_DUMP_TRI_INPUT (tri_0237): ring 112 pts
//! (two collinear rows at v=-4.544 / v=-0.544, identical u tessellation),
//! interior 75 pts (5 u-cols x 15 v-rows, step 0.25). The full CDT
//! leaves a 75-point one-sided zigzag seam (86.5% area coverage).
//! This test replays stage-by-stage to attribute the seam.

use std::collections::HashMap;

use draper_mesh::custom_cdt::{lawson_flip, repair_unused_ring_vertices, triangulate_polygon_cdt};
use draper_mesh::earcut_adapter::triangulate_polygon_with_holes;

/// s134 lesson: env-mutating tests race in parallel cargo test — a
/// static ENV_LOCK serialises the legs.
///
/// s165: the static USED to live inside `s139_end_to_end_route_and_kill_switch`
/// (a fn-LOCAL static) — a private lock the reading legs could not even
/// name, i.e. the mutator was effectively unlocked at file scope. Moved
/// to file scope; every leg of this binary takes it (the s137 rule: a
/// lock held only by the mutating leg serialises NOTHING).
static ENV_LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());

    const RING: [[f64; 2]; 112] = [
        [0.020312500,-4.544000000], [0.035937500,-4.544000000], [0.053125000,-4.544000000], [0.071875000,-4.544000000],
        [0.089062500,-4.544000000], [0.107812500,-4.544000000], [0.125000000,-4.544000000], [0.142187500,-4.544000000],
        [0.160937500,-4.544000000], [0.176562500,-4.544000000], [0.195312500,-4.544000000], [0.215625000,-4.544000000],
        [0.231250000,-4.544000000], [0.250000000,-4.544000000], [0.267187500,-4.544000000], [0.285937500,-4.544000000],
        [0.301562500,-4.544000000], [0.318750000,-4.544000000], [0.337500000,-4.544000000], [0.354687500,-4.544000000],
        [0.373437500,-4.544000000], [0.390625000,-4.544000000], [0.407812500,-4.544000000], [0.426562500,-4.544000000],
        [0.442187500,-4.544000000], [0.460937500,-4.544000000], [0.481250000,-4.544000000], [0.496875000,-4.544000000],
        [0.515625000,-4.544000000], [0.532812500,-4.544000000], [0.551562500,-4.544000000], [0.567187500,-4.544000000],
        [0.584375000,-4.544000000], [0.603125000,-4.544000000], [0.620312500,-4.544000000], [0.639062500,-4.544000000],
        [0.656250000,-4.544000000], [0.673437500,-4.544000000], [0.692187500,-4.544000000], [0.707812500,-4.544000000],
        [0.726562500,-4.544000000], [0.745312500,-4.544000000], [0.762500000,-4.544000000], [0.781250000,-4.544000000],
        [0.798437500,-4.544000000], [0.817187500,-4.544000000], [0.832812500,-4.544000000], [0.853125000,-4.544000000],
        [0.868750000,-4.544000000], [0.885937500,-4.544000000], [0.904687500,-4.544000000], [0.921875000,-4.544000000],
        [0.939062500,-4.544000000], [0.957812500,-4.544000000], [0.973437500,-4.544000000], [0.992187500,-4.544000000],
        [0.992187500,-0.544000000], [0.973437500,-0.544000000], [0.957812500,-0.544000000], [0.939062500,-0.544000000],
        [0.921875000,-0.544000000], [0.904687500,-0.544000000], [0.885937500,-0.544000000], [0.868750000,-0.544000000],
        [0.853125000,-0.544000000], [0.832812500,-0.544000000], [0.817187500,-0.544000000], [0.798437500,-0.544000000],
        [0.781250000,-0.544000000], [0.762500000,-0.544000000], [0.745312500,-0.544000000], [0.726562500,-0.544000000],
        [0.707812500,-0.544000000], [0.692187500,-0.544000000], [0.673437500,-0.544000000], [0.656250000,-0.544000000],
        [0.639062500,-0.544000000], [0.620312500,-0.544000000], [0.603125000,-0.544000000], [0.584375000,-0.544000000],
        [0.567187500,-0.544000000], [0.551562500,-0.544000000], [0.532812500,-0.544000000], [0.515625000,-0.544000000],
        [0.496875000,-0.544000000], [0.481250000,-0.544000000], [0.460937500,-0.544000000], [0.442187500,-0.544000000],
        [0.426562500,-0.544000000], [0.407812500,-0.544000000], [0.390625000,-0.544000000], [0.373437500,-0.544000000],
        [0.354687500,-0.544000000], [0.337500000,-0.544000000], [0.318750000,-0.544000000], [0.301562500,-0.544000000],
        [0.285937500,-0.544000000], [0.267187500,-0.544000000], [0.250000000,-0.544000000], [0.231250000,-0.544000000],
        [0.215625000,-0.544000000], [0.195312500,-0.544000000], [0.176562500,-0.544000000], [0.160937500,-0.544000000],
        [0.142187500,-0.544000000], [0.125000000,-0.544000000], [0.107812500,-0.544000000], [0.089062500,-0.544000000],
        [0.071875000,-0.544000000], [0.053125000,-0.544000000], [0.035937500,-0.544000000], [0.020312500,-0.544000000],
    ];
    const INTERIOR: [[f64; 2]; 75] = [
        [0.182291667,-2.544000000], [0.182291667,-2.294000000], [0.182291667,-2.044000000], [0.182291667,-1.794000000],
        [0.182291667,-1.544000000], [0.182291667,-1.294000000], [0.182291667,-1.044000000], [0.182291667,-0.794000000],
        [0.344270833,-0.794000000], [0.344270833,-1.044000000], [0.506250000,-0.794000000], [0.668229167,-0.794000000],
        [0.830208333,-0.794000000], [0.830208333,-1.044000000], [0.668229167,-1.044000000], [0.830208333,-1.294000000],
        [0.830208333,-1.544000000], [0.668229167,-1.294000000], [0.506250000,-1.044000000], [0.344270833,-1.294000000],
        [0.506250000,-1.294000000], [0.344270833,-1.544000000], [0.344270833,-1.794000000], [0.506250000,-1.544000000],
        [0.668229167,-1.544000000], [0.830208333,-1.794000000], [0.830208333,-2.044000000], [0.668229167,-1.794000000],
        [0.506250000,-1.794000000], [0.344270833,-2.044000000], [0.344270833,-2.294000000], [0.506250000,-2.044000000],
        [0.668229167,-2.044000000], [0.830208333,-2.294000000], [0.830208333,-2.544000000], [0.668229167,-2.294000000],
        [0.506250000,-2.294000000], [0.344270833,-2.544000000], [0.182291667,-2.794000000], [0.182291667,-3.044000000],
        [0.182291667,-3.294000000], [0.182291667,-3.544000000], [0.182291667,-3.794000000], [0.182291667,-4.044000000],
        [0.182291667,-4.294000000], [0.344270833,-4.294000000], [0.506250000,-4.294000000], [0.344270833,-4.044000000],
        [0.344270833,-3.794000000], [0.506250000,-4.044000000], [0.668229167,-4.294000000], [0.830208333,-4.294000000],
        [0.830208333,-4.044000000], [0.668229167,-4.044000000], [0.830208333,-3.794000000], [0.668229167,-3.794000000],
        [0.506250000,-3.794000000], [0.344270833,-3.544000000], [0.506250000,-3.544000000], [0.344270833,-3.294000000],
        [0.344270833,-3.044000000], [0.506250000,-3.294000000], [0.668229167,-3.544000000], [0.830208333,-3.544000000],
        [0.830208333,-3.294000000], [0.668229167,-3.294000000], [0.830208333,-3.044000000], [0.830208333,-2.794000000],
        [0.668229167,-3.044000000], [0.506250000,-3.044000000], [0.668229167,-2.794000000], [0.668229167,-2.544000000],
        [0.506250000,-2.544000000], [0.506250000,-2.794000000], [0.344270833,-2.794000000],
    ];

fn area2(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> f64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1])
}

fn tri_area(v: &[[f64; 2]], t: [u32; 3]) -> f64 {
    area2(v[t[0] as usize], v[t[1] as usize], v[t[2] as usize]).abs() / 2.0
}

fn poly_area(v: &[[f64; 2]]) -> f64 {
    let mut s = 0.0;
    let n = v.len();
    for i in 0..n {
        let j = (i + 1) % n;
        s += v[i][0] * v[j][1] - v[j][0] * v[i][1];
    }
    (s / 2.0).abs()
}

struct Census {
    n_tris: usize,
    one_sided_total: usize,
    one_sided_nonring: usize,
    nonmanifold: usize, // edges used >2
    area_ratio: f64,
}

fn census(v: &[[f64; 2]], tris: &[[u32; 3]], n_boundary: usize) -> Census {
    let mut ec: HashMap<(u32, u32), usize> = HashMap::new();
    for t in tris {
        for (x, y) in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
            *ec.entry((x.min(y), x.max(y))).or_insert(0) += 1;
        }
    }
    let ring: std::collections::HashSet<(u32, u32)> = (0..n_boundary)
        .map(|i| {
            let j = (i + 1) % n_boundary;
            ((i as u32).min(j as u32), (i as u32).max(j as u32))
        })
        .collect();
    let (mut one_sided_total, mut one_sided_nonring, mut nonmanifold) = (0, 0, 0);
    for (e, cnt) in &ec {
        match cnt {
            1 => {
                one_sided_total += 1;
                if !ring.contains(e) {
                    one_sided_nonring += 1;
                }
            }
            c if *c > 2 => nonmanifold += 1,
            _ => {}
        }
    }
    let tri_sum: f64 = tris.iter().map(|t| tri_area(v, *t)).sum();
    Census {
        n_tris: tris.len(),
        one_sided_total,
        one_sided_nonring,
        nonmanifold,
        area_ratio: tri_sum / poly_area(&v[..n_boundary]),
    }
}

fn stage_a_earcut() -> Vec<[u32; 3]> {
    let coords: Vec<f64> = RING.iter().flat_map(|p| [p[0], p[1]]).collect();
    triangulate_polygon_with_holes(&coords, &[])
        .chunks(3)
        .filter_map(|c| {
            if c.len() < 3 {
                None
            } else {
                Some([c[0] as u32, c[1] as u32, c[2] as u32])
            }
        })
        .collect()
}

#[test]
fn s139_stage_replay_f19() {
    let _guard = ENV_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    // Stage A: earcut only
    let tris_a = stage_a_earcut();
    let ca = census(&RING, &tris_a, 112);
    println!(
        "A earcut:        tris={} 1s={} 1s_nonring={} nm={} area={:.4}",
        ca.n_tris, ca.one_sided_total, ca.one_sided_nonring, ca.nonmanifold, ca.area_ratio
    );

    // Stage B: + repair_unused_ring_vertices
    let mut tris_b = stage_a_earcut();
    repair_unused_ring_vertices(&RING, &mut tris_b, 112, &[]);
    let cb = census(&RING, &tris_b, 112);
    println!(
        "B repair:        tris={} 1s={} 1s_nonring={} nm={} area={:.4}",
        cb.n_tris, cb.one_sided_total, cb.one_sided_nonring, cb.nonmanifold, cb.area_ratio
    );

    // Stage C: + lawson_flip
    let mut tris_c = stage_a_earcut();
    repair_unused_ring_vertices(&RING, &mut tris_c, 112, &[]);
    lawson_flip(&RING, &mut tris_c, 112, &[]);
    let cc = census(&RING, &tris_c, 112);
    println!(
        "C lawson:        tris={} 1s={} 1s_nonring={} nm={} area={:.4}",
        cc.n_tris, cc.one_sided_total, cc.one_sided_nonring, cc.nonmanifold, cc.area_ratio
    );

    // Stage D: full CDT (interior insertion + rescue)
    let tris_d = triangulate_polygon_cdt(&RING, &[], &INTERIOR);
    let mut all: Vec<[f64; 2]> = RING.to_vec();
    all.extend_from_slice(&INTERIOR);
    let cd = census(&all, &tris_d, 112);
    println!(
        "D full CDT:      tris={} 1s={} 1s_nonring={} nm={} area={:.4}",
        cd.n_tris, cd.one_sided_total, cd.one_sided_nonring, cd.nonmanifold, cd.area_ratio
    );
}

#[test]
fn s139_prefix_scan_f19() {
    let _guard = ENV_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    // Insert interior points one prefix at a time; report the first
    // prefix length where the result develops a one-sided non-ring edge.
    for k in (0..=INTERIOR.len()).step_by(5) {
        let tris = triangulate_polygon_cdt(&RING, &[], &INTERIOR[..k]);
        let mut all: Vec<[f64; 2]> = RING.to_vec();
        all.extend_from_slice(&INTERIOR[..k]);
        let c = census(&all, &tris, 112);
        assert_eq!(c.one_sided_nonring, 0, "CDT must be seam-free at k={}", k);
        assert!(c.area_ratio > 0.9999, "CDT must cover at k={}", k);
    }
}

#[test]
fn s139_spkike_chain_reproduces_production() {
    let _guard = ENV_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    // Stage E: legacy spike-chain — interior points appended after the
    // ring (what use_cdt_steiner=false does in production). Expect the
    // EXACT production result: 185 tris, 75 one-sided non-ring edges.
    let mut all: Vec<f64> = Vec::new();
    for p in RING.iter() {
        all.push(p[0]);
        all.push(p[1]);
    }
    for p in INTERIOR.iter() {
        all.push(p[0]);
        all.push(p[1]);
    }
    let flat = triangulate_polygon_with_holes(&all, &[]);
    let tris: Vec<[u32; 3]> = flat
        .chunks(3)
        .filter_map(|c| {
            if c.len() < 3 {
                None
            } else {
                Some([c[0] as u32, c[1] as u32, c[2] as u32])
            }
        })
        .collect();
    let mut v: Vec<[f64; 2]> = RING.to_vec();
    v.extend_from_slice(&INTERIOR);
    let ce = census(&v, &tris, 112);
    println!(
        "E spike-chain:   tris={} 1s={} 1s_nonring={} nm={} area={:.4}",
        ce.n_tris, ce.one_sided_total, ce.one_sided_nonring, ce.nonmanifold, ce.area_ratio
    );
    assert_eq!(ce.n_tris, 185, "spike-chain triangle count must match production");
    assert_eq!(ce.one_sided_nonring, 76, "spike-chain must leave the 76-edge seam (75 interior pts + rim junction)");
    assert!((ce.area_ratio - 0.8646).abs() < 0.001, "area hole 13.5%");

    // Stage F: the CDT re-route (the s139 fix candidate) must be
    // seam-free on this input.
    let tris_f = triangulate_polygon_cdt(&RING, &[], &INTERIOR);
    let cf = census(&v, &tris_f, 112);
    println!(
        "F cdt re-route:  tris={} 1s={} 1s_nonring={} nm={} area={:.4}",
        cf.n_tris, cf.one_sided_total, cf.one_sided_nonring, cf.nonmanifold, cf.area_ratio
    );
    assert_eq!(cf.one_sided_nonring, 0, "CDT re-route must kill the seam");
    assert!(cf.area_ratio > 0.9999, "CDT re-route must cover 100%");
}

#[test]
fn s139_end_to_end_route_and_kill_switch() {
    use draper_geometry::{Circle, Curve3d, Direction3d, Point3d, Surface};

    // s165: the lock is now file-scoped (see the static above) — this
    // mutating leg and every reading leg share it.
    let _guard = ENV_LOCK.lock().unwrap_or_else(|e| e.into_inner());

    // Synthetic Extrusion with the gear-flank geometry: Circle profile
    // (r = 2.13 → chord-error n_u near 5 columns), extrusion along Z,
    // boundary = the f19 UV rectangle (two 56-point rows at
    // v = -4.544 / -0.544, identical u tessellation — the captured
    // BREP#26907 ring). The internal Step-3 grid generator builds the
    // interior lattice; the legacy spike-chain pass appends it to the
    // earcutr ring and clips it — the same one-sided zigzag seam class
    // (measured pre-fix on this synthetic: 85 non-rim one-sided edges).
    let circle = Circle::new(
        Point3d::new(0.0, 0.0, 0.0),
        Direction3d::new(0.0, 1.0, 0.0).expect("dir"),
        2.13,
    );
    let profile = Curve3d::Circle(circle);
    let ext = draper_geometry::ExtrusionSurface::new(
        profile,
        Direction3d::new(0.0, 0.0, 1.0).expect("dz"),
    );
    let surface = Surface::Extrusion(ext);

    let b3: Vec<Point3d> = RING
        .iter()
        .map(|p| {
            let q = surface.point_at(p[0], p[1]);
            Point3d::new(q.x, q.y, q.z)
        })
        .collect();
    let buv: Vec<draper_geometry::Point2d> = RING
        .iter()
        .map(|p| draper_geometry::Point2d::new(p[0], p[1]))
        .collect();

    let seam_census = |mesh: &draper_mesh::TriangleMesh| -> (usize, usize) {
        use std::collections::HashMap;
        let mut ec: HashMap<(usize, usize), usize> = HashMap::new();
        for t in &mesh.triangles {
            for (x, y) in [
                (t[0] as usize, t[1] as usize),
                (t[1] as usize, t[2] as usize),
                (t[2] as usize, t[0] as usize),
            ] {
                *ec.entry((x.min(y), x.max(y))).or_insert(0) += 1;
            }
        }
        // A ring edge joins two CONSECUTIVE ring points (by 3D position,
        // 1e-9 tolerance — the boundary contract). Every other one-sided
        // edge is the interior seam debt.
        let ring_edge = |a: usize, b: usize| -> bool {
            for i in 0..b3.len() {
                let j = (i + 1) % b3.len();
                // (a,b) consecutive ring pair: a==i, b==j or a==j, b==i
                let (pi, pj) = (&b3[i], &b3[j]);
                let p = mesh.vertices[a];
                let q = mesh.vertices[b];
                let a_i = (p.x - pi.x).abs() < 1e-9
                    && (p.y - pi.y).abs() < 1e-9
                    && (p.z - pi.z).abs() < 1e-9;
                let a_j = (p.x - pj.x).abs() < 1e-9
                    && (p.y - pj.y).abs() < 1e-9
                    && (p.z - pj.z).abs() < 1e-9;
                let b_j = (q.x - pj.x).abs() < 1e-9
                    && (q.y - pj.y).abs() < 1e-9
                    && (q.z - pj.z).abs() < 1e-9;
                let b_i = (q.x - pi.x).abs() < 1e-9
                    && (q.y - pi.y).abs() < 1e-9
                    && (q.z - pi.z).abs() < 1e-9;
                if (a_i && b_j) || (a_j && b_i) {
                    return true;
                }
            }
            false
        };
        let one_sided = ec.values().filter(|c| **c == 1).count();
        let seam = ec
            .iter()
            .filter(|(e, c)| **c == 1 && !ring_edge(e.0, e.1))
            .count();
        (one_sided, seam)
    };

    let run = || -> (usize, usize, usize, usize) {
        let params = draper_mesh::TriangulationParams::default();
        let mesh = draper_mesh::parametric_domain::triangulate_surface_consistent(
            &surface, &b3, &buv, &[], &[], false, &params,
        );
        let (one_sided, seam) = seam_census(&mesh);
        // every ring point must be a mesh vertex (the boundary contract)
        let used = mesh
            .vertices
            .iter()
            .filter(|v| {
                b3.iter().any(|p| {
                    (v.x - p.x).abs() < 1e-9
                        && (v.y - p.y).abs() < 1e-9
                        && (v.z - p.z).abs() < 1e-9
                })
            })
            .count();
        (one_sided, seam, used, mesh.triangles.len())
    };

    // Leg 1 — kill-switch ON (legacy): the seam debt must be present
    // (the pre-fix behavior, bit-identical legacy path).
    std::env::set_var("DRAPPER_EXTRUSION_CDT", "0");
    let (os_leg, seam_leg, used_leg, tris_leg) = run();
    std::env::remove_var("DRAPPER_EXTRUSION_CDT");
    println!("legacy: one_sided={} seam={} ring_used={}/{} tris={}",
             os_leg, seam_leg, used_leg, b3.len(), tris_leg);
    assert!(seam_leg > 0, "kill-switch leg must keep the spike-chain seam");

    // Leg 2 — default (the s139 fix): the route fires, the seam is gone,
    // every ring point still present, one-sided edges == ring edges only.
    let (os_fix, seam_fix, used_fix, tris_fix) = run();
    println!("fixed:  one_sided={} seam={} ring_used={}/{} tris={}",
             os_fix, seam_fix, used_fix, b3.len(), tris_fix);
    assert_eq!(seam_fix, 0, "the s139 CDT re-route must kill the seam");
    assert_eq!(used_fix, b3.len(), "every ring point must stay a mesh vertex");
    assert!(tris_fix > 0);
}
