// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 KernelDev
//! Session-176 regression tests — the STARVED-RIM BAND GRID
//! (`DRAPPER_TORUS_STARVED_BAND=1`, opt-in; unset/0 = OFF = the
//! bit-exact default line).
//!
//! Mechanism (measured, forensics/s176): the s69 TORUS_FILLET_BAND
//! machinery is the right consumer for the earcutr torus band class
//! (the BOOT fillet bands, the #31361 wire-torus), but its rescue
//! trigger only fires on legacy DEBT (n_unused/extra_bnd) and its
//! frozen knobs (K cap 8, conservative R+r chord guards, bit-flat
//! eps 1e-7) reject the starved class:
//!   * the K-cap trap: 9 wall segments need K=9; at kk=8 the FORCED
//!     last anchor (av[k]=p-1) skips wall point 8 and the final band
//!     spans TWO steps (0.698 > dv_max·1.05 = 0.403) — every kk ≤ 8
//!     fails (measured: 22 BOOT faces);
//!   * the u-chord sag guard at the conservative R+r rejects corner
//!     diagonals that span exactly ONE rim step of an inner-half
//!     band whose R+r the band never reaches (measured: sag 0.0431
//!     at R+r=3.5 vs 0.0278 at the band's own max radius 2.25);
//!   * the v1 budget only caps n DOWN, so arcs whose legacy axis-n
//!     sat BELOW their chord-tol need keep contract-fixed steps
//!     ABOVE dv_max / max_dev (measured: walls 13 vs need 18, flats
//!     34 vs need 37) — new edges paralleling them inherit exactly
//!     one such step, so the starved-mode guards are INPUT-BOUNDED
//!     (never more deviation than the rim's own worst chord);
//!   * the bit-flat eps (1e-7·vspan) misclassifies seam-split flats
//!     with atan2 v-noise (~1e-4·vspan) into the walls (measured:
//!     wire-torus f2/f60 — bottom=1, walls 58/3, K exploding to 18
//!     in the u-refinement) — the starved mode uses 1e-3·vspan.
//!
//! Corpus verdict under v1+TSB (this session): transmission REAL
//! 90 → 7 (BOOT 75 → 0; the residual 7 = SHIFTER2, a v1-leg class
//! outside the band mechanism), Spit 30 → 18 (#31361 19 → 8; the
//! residual f60-class undulating-flat face falls at the internal
//! fold guard = today's CDT rescue, never worse). The razor #10211
//! blade is a Nurbs face — surface-disjoint from the torus path;
//! the default line is bit-exact (OFF leg: allfiles 3/3 + census
//! pairs-md5 10/10 + wt tables 6/6 IDENTICAL to the committed s175
//! base).

use draper_geometry::{Point3d, TorusSurface};
use draper_mesh::parametric_domain::{
    torus_fillet_band_strip, TorusBandOpts,
};

/// Serializes env-var mutation (cargo test runs threads in-process).
static S176_ENV_LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());

/// The measured transmission BREP#8818 max_deviation (s176 recon:
/// v1 caps 11/7 on r=2.25/r=1.0 arcs back-solve to md = 0.0285).
const BOOT_MD: f64 = 0.0285;

/// The measured Spit max_deviation (s176 recon: the #31361 wire-torus
/// du_ok 0.1623 at band_max 3.039 back-solves to md = 0.01).
const SPIT_MD: f64 = 0.01;

/// Shared invariant checker (the s69 form): every ring edge exactly
/// once, every other edge exactly twice, all vertices used, metric
/// area within 1%.
fn assert_band_invariants(
    torus: &TorusSurface,
    ring: &[[f64; 2]],
    tris: &[usize],
    new_pts: &[[f64; 2]],
) {
    let n = ring.len();
    use std::collections::{HashMap, HashSet};
    let mut ecount: HashMap<(usize, usize), usize> = HashMap::new();
    let mut used: HashSet<usize> = HashSet::new();
    for c in tris.chunks_exact(3) {
        used.insert(c[0]);
        used.insert(c[1]);
        used.insert(c[2]);
        for k in 0..3 {
            let a = c[k];
            let b = c[(k + 1) % 3];
            if a != b {
                *ecount.entry((a.min(b), a.max(b))).or_default() += 1;
            }
        }
    }
    for k in 0..n {
        let j = (k + 1) % n;
        assert_eq!(
            ecount.get(&(k.min(j), k.max(j))).copied(),
            Some(1),
            "rim edge ({}, {}) must be used exactly once",
            k,
            j
        );
    }
    for (e, c) in &ecount {
        let is_rim = (e.0 + 1) % n == e.1 || (e.1 + 1) % n == e.0;
        assert!(
            is_rim || *c == 2,
            "non-rim edge {:?} used {} times (must be 2)",
            e,
            c
        );
    }
    for k in 0..n {
        assert!(used.contains(&k), "ring vertex {} unused", k);
    }
    for k in 0..new_pts.len() {
        assert!(used.contains(&(n + k)), "new vertex {} unused", k);
    }
    let (minor, major) = (torus.minor_radius, torus.major_radius);
    let h_of = |v: f64| -> f64 { minor * major * v + minor * minor * v.sin() };
    let gauss = [
        -0.8611363115940526,
        -0.3399810435848563,
        0.3399810435848563,
        0.8611363115940526,
    ];
    let metric_area = |pts: &[[f64; 2]]| -> f64 {
        let mut sum = 0.0;
        for w in pts.windows(2) {
            let du = w[1][0] - w[0][0];
            if du.abs() <= 1e-15 {
                continue;
            }
            for &t in &gauss {
                let vt = w[0][1] + (w[1][1] - w[0][1]) * (t * 0.5 + 0.5);
                sum += h_of(vt) * du * 0.5;
            }
        }
        sum
    };
    let uv_of = |idx: usize| -> [f64; 2] {
        if idx < n {
            ring[idx]
        } else {
            new_pts[idx - n]
        }
    };
    let mut poly = ring.to_vec();
    poly.push(ring[0]);
    let poly_a = metric_area(&poly).abs();
    assert!(poly_a > 1e-12, "polygon metric area must be positive");
    let mut strip_a = 0.0f64;
    for c in tris.chunks_exact(3) {
        let tri = [uv_of(c[0]), uv_of(c[1]), uv_of(c[2])];
        let mut closed = tri.to_vec();
        closed.push(tri[0]);
        strip_a += metric_area(&closed);
    }
    let ratio = strip_a.abs() / poly_a;
    assert!(
        (0.99..=1.01).contains(&ratio),
        "metric area ratio {} out of [0.99, 1.01]",
        ratio
    );
}

/// Build a QUAD band ring: bottom flat (n_btm pts, v = v_lo), right
/// wall (n_rw pts, u = u_hi), top flat (n_top pts, v = v_hi), left
/// wall (n_lw pts, u = u_lo). Optional v-noise on the bottom flat
/// (the seam-split atan2 class). No duplicated closing point.
fn quad_band_ring(
    (u_lo, u_hi): (f64, f64),
    (v_lo, v_hi): (f64, f64),
    n_btm: usize,
    n_top: usize,
    n_rw: usize,
    n_lw: usize,
    btm_v_noise: f64,
) -> Vec<[f64; 2]> {
    let mut ring: Vec<[f64; 2]> = Vec::new();
    assert!(n_btm >= 2 && n_top >= 2 && n_rw >= 2 && n_lw >= 2);
    // bottom flat, u ascending, v = v_lo (+ noise), no end dup
    for k in 0..n_btm {
        let t = k as f64 / (n_btm - 1) as f64;
        let noise = if btm_v_noise > 0.0 && k > 0 && k + 1 < n_btm {
            // irregular per-point offsets (the atan2 projection class —
            // NOT periodic-zero: |sin(πk)| vanishes at integers)
            btm_v_noise * (((k * 7) % 13) as f64 + 1.0) / 13.0
        } else {
            0.0
        };
        ring.push([u_lo + (u_hi - u_lo) * t, v_lo + noise]);
    }
    // right wall, v ascending
    for k in 1..n_rw {
        let t = k as f64 / (n_rw - 1) as f64;
        ring.push([u_hi, v_lo + (v_hi - v_lo) * t]);
    }
    // top flat, u descending
    for k in (0..n_top - 1).rev() {
        let t = k as f64 / (n_top - 1) as f64;
        ring.push([u_lo + (u_hi - u_lo) * t, v_hi]);
    }
    // left wall, v descending
    for k in (1..n_lw - 1).rev() {
        let t = k as f64 / (n_lw - 1) as f64;
        ring.push([u_lo, v_lo + (v_hi - v_lo) * t]);
    }
    ring
}

/// BOOT-fillet band family (the s176 recon witness, BREP#8818): torus
/// R=2.5, r=1.0, inner-half band v ∈ [1.823, 4.459] (the band never
/// reaches R+r = 3.5; its own max radius is 2.251 at the flats), rims
/// at the measured v1 caps (flats 11, walls 7).
fn boot_band() -> (TorusSurface, Vec<[f64; 2]>) {
    let torus = TorusSurface::new_z(Point3d::new(0.0, 0.0, 0.0), 2.5, 1.0);
    let v_lo = 1.823f64;
    let v_hi = v_lo + 2.636_232;
    let ring = quad_band_ring((0.0, std::f64::consts::PI), (v_lo, v_hi), 11, 11, 7, 7, 0.0);
    (torus, ring)
}

/// s176: the BOOT band at v1 caps is STARVED (flats 11 < 32, walls
/// 7 < 32) and the starved-mode strip ACCEPTS it. The exact-radius
/// separation is measured on the corpus (the real faces' interleaved
/// multi-count flats emit corner/mid-run diagonals spanning one full
/// rim step: sag 0.0431 at the conservative R+r = 3.5 vs 0.0278 at
/// the band's own max radius 2.251 — the s176 recon, 12 BOOT-class
/// sag rejections); on this SYNTHETIC ring the aligned grids keep
/// every rescue diagonal under du_ok, so the rescue-vs-starved
/// separation here is asserted through the K-cap / gap-bound / eps
/// tests below (each deterministic), while this test pins the
/// starved flag and the starved-mode build + invariants.
#[test]
fn s176_boot_band_starved_accepts() {
    let (torus, ring) = boot_band();
    let (tris_s, new_s, starved_s) =
        torus_fillet_band_strip(&torus, &ring, BOOT_MD, TorusBandOpts::starved_grid());
    assert!(starved_s, "BOOT band at v1 caps (11/7 rims) is starved");
    assert!(
        !tris_s.is_empty(),
        "starved mode must accept the BOOT band (band's own max radius \
         2.251: corner sag 0.0278 ≤ tol 0.0299)"
    );
    assert_band_invariants(&torus, &ring, &tris_s, &new_s);
}

/// s176: the same BOOT band at hint=32 rims is NOT starved (the 32
/// contract — the default line never fires the mechanism).
#[test]
fn s176_boot_band_32_rims_not_starved() {
    let (torus, _) = boot_band();
    let v_lo = 1.823f64;
    let v_hi = v_lo + 2.636_232;
    let ring = quad_band_ring((0.0, std::f64::consts::PI), (v_lo, v_hi), 32, 32, 32, 32, 0.0);
    let (tris, new, starved) =
        torus_fillet_band_strip(&torus, &ring, BOOT_MD, TorusBandOpts::starved_grid());
    assert!(!starved, "32-point rims never starve (the corpus contract)");
    // the strip itself may still build (it is up to the acceptance
    // gate to ignore a non-starved candidate) — but the flag, the
    // gate's input, must be false.
    let _ = (tris, new);
}

/// s176: the K-cap trap (measured BOOT f11 class): vspan π, walls of
/// 10 points (steps 0.3491), dv_max 0.3836 → want_k = 9. At the
/// frozen k_max=8 the FORCED last anchor (av[k] = p−1) skips wall
/// point 8 and the final band spans two steps (0.698 > 0.403) —
/// every kk ≤ 8 fails. The starved mode caps K at min(k_max, p, q)
/// = 10 and succeeds at kk=9 (one wall step per band).
#[test]
fn s176_kcap_lift_f11_class() {
    // minor 1.51, md 0.0277 → dv_max 0.3836 (the measured f11 values)
    let torus = TorusSurface::new_z(Point3d::new(0.0, 0.0, 0.0), 13.18, 1.51);
    let v_lo = 0.1745f64;
    let v_hi = v_lo + std::f64::consts::PI;
    // walls 10 points (steps 0.3491), flats 34/27 (the measured
    // below-need legacy counts: 34 vs need 37 at radius 14.67)
    let ring = quad_band_ring((0.0, std::f64::consts::PI), (v_lo, v_hi), 34, 27, 10, 10, 0.0);
    let (tris_r, _, _) = torus_fillet_band_strip(&torus, &ring, 0.0277, TorusBandOpts::rescue());
    assert!(
        tris_r.is_empty(),
        "rescue mode must hit the K-cap trap (want_k=9 > 8, the \
         forced-anchor two-step band)"
    );
    let (tris_s, new_s, starved_s) =
        torus_fillet_band_strip(&torus, &ring, 0.0277, TorusBandOpts::starved_grid());
    assert!(starved_s, "walls 10 < 32: starved");
    assert!(
        !tris_s.is_empty(),
        "starved mode must lift K to 9 (one wall step per band)"
    );
    assert_band_invariants(&torus, &ring, &tris_s, &new_s);
}

/// s176: the input-bounded v-gap (measured wire-torus f44 class):
/// walls of 3 points over vspan π/2 (steps 0.785) with dv_max 0.555
/// (md 0.005, minor 0.131) — every band must span one 0.785 step
/// even though 0.785 > dv_max·1.05: the rim step is the finest
/// achievable partition and the input contract already carries its
/// sag. The rescue mode rejects; the starved mode accepts.
#[test]
fn s176_gap_bound_wall_step_wire_class() {
    let torus = TorusSurface::new_z(Point3d::new(0.0, 0.0, 0.0), 3.2815, 0.131);
    let v_lo = std::f64::consts::PI;
    let v_hi = v_lo + std::f64::consts::FRAC_PI_2;
    // the measured f44 ring: flats 5/4, walls 3/3
    let ring = quad_band_ring((0.0, std::f64::consts::PI), (v_lo, v_hi), 5, 4, 3, 3, 0.0);
    let (tris_r, _, _) = torus_fillet_band_strip(&torus, &ring, 0.005, TorusBandOpts::rescue());
    assert!(
        tris_r.is_empty(),
        "rescue mode must reject (wall step 0.785 > dv_max·1.05 = 0.582)"
    );
    let (tris_s, new_s, starved_s) =
        torus_fillet_band_strip(&torus, &ring, 0.005, TorusBandOpts::starved_grid());
    assert!(starved_s, "walls 3 < 32: starved");
    assert!(
        !tris_s.is_empty(),
        "starved mode must accept (gap bound = max(dv_max·1.05, wall step))"
    );
    assert_band_invariants(&torus, &ring, &tris_s, &new_s);
}

/// s176: the noise-tolerant flat eps (measured wire-torus f2 class):
/// the seam-split bottom flat carries atan2 v-noise ~1e-4·vspan —
/// the frozen 1e-7·vspan eps loses the whole flat into the wall
/// (bottom=1, walls 58/3, K explodes in the u-refinement and the
/// new-pts cap rejects); the starved 1e-3·vspan eps keeps the quad
/// and the strip builds. Real sag arcs (~1e-2·vspan) stay in the
/// wall either way.
#[test]
fn s176_flat_eps_noise_wire_class() {
    // the measured f2 torus: R 3.0466, minor 0.062, md 0.01
    let torus = TorusSurface::new_z(Point3d::new(0.0, 0.0, 0.0), 3.0466, 0.062);
    let v_lo = 1.6921f64;
    let v_hi = v_lo + 1.449_532;
    let vspan = v_hi - v_lo;
    // noise ~1e-4·vspan on the bottom flat interior points
    let noise = 1.2e-4 * vspan;
    let ring = quad_band_ring(
        (0.0, std::f64::consts::PI),
        (v_lo, v_hi),
        34,
        29,
        3,
        3,
        noise,
    );
    let (tris_r, _, _) = torus_fillet_band_strip(&torus, &ring, SPIT_MD, TorusBandOpts::rescue());
    assert!(
        tris_r.is_empty(),
        "rescue mode must reject (the noisy flat falls into the wall, \
         K explodes, the new-pts cap rejects — the measured f2 class)"
    );
    let (tris_s, new_s, starved_s) =
        torus_fillet_band_strip(&torus, &ring, SPIT_MD, TorusBandOpts::starved_grid());
    assert!(starved_s, "walls 3 < 32: starved");
    assert!(
        !tris_s.is_empty(),
        "starved mode must keep the noisy flat in the bottom run \
         (eps 1e-3·vspan > noise 1.2e-4·vspan)"
    );
    assert_band_invariants(&torus, &ring, &tris_s, &new_s);
}

/// s176: the LUNE pinch corners (degenerate single-point flats) never
/// starve — only non-degenerate runs count (the f159-like lune with
/// 33-point walls is not starved even though its flats are pinch
/// points).
#[test]
fn s176_lune_degenerate_flats_never_starve() {
    let torus = TorusSurface::new_z(Point3d::new(0.0, 0.0, 0.0), 4.0, 0.15);
    let u_m = std::f64::consts::PI;
    let (au, av) = (0.4488f64, 0.68949096f64);
    let m = 32usize;
    // the classic f159 form: a circle-arc wall + the meridian wall,
    // both from the bottom pinch to the top pinch
    let mut ring: Vec<[f64; 2]> = Vec::new();
    for k in 0..=m {
        let th = std::f64::consts::PI * k as f64 / m as f64;
        ring.push([u_m + au * th.sin(), -av * th.cos()]);
    }
    for k in (1..m).rev() {
        let th = std::f64::consts::PI * k as f64 / m as f64;
        ring.push([u_m, -av * th.cos()]);
    }
    let (tris, _, starved) =
        torus_fillet_band_strip(&torus, &ring, 0.01, TorusBandOpts::starved_grid());
    assert!(
        !starved,
        "lune with 33-point walls and degenerate pinch flats is not starved"
    );
    assert!(!tris.is_empty(), "the lune strip itself must still build");
}

/// s176: starved-mode determinism — two runs on the same starved
/// input produce byte-identical triangles and analytic points.
#[test]
fn s176_starved_mode_deterministic() {
    let (torus, ring) = boot_band();
    let (t1, n1, s1) = torus_fillet_band_strip(&torus, &ring, BOOT_MD, TorusBandOpts::starved_grid());
    let (t2, n2, s2) = torus_fillet_band_strip(&torus, &ring, BOOT_MD, TorusBandOpts::starved_grid());
    assert_eq!(s1, s2);
    assert_eq!(t1, t2, "triangles must be deterministic");
    assert_eq!(n1, n2, "analytic level points must be deterministic");
}

/// s176: the ENV GATE (integration) — `triangulate_surface_consistent`
/// on a starved coarse BOOT band produces a DIFFERENT mesh with
/// DRAPPER_TORUS_STARVED_BAND=1 + DRAPPER_EDGE_SPAN_BUDGET=1 (the
/// mechanism is budget-coupled: it repairs only what the caps
/// coarsened — without the budget env the corpus is validated as-is
/// and the block never fires, even with the switch on), while the
/// unset env replays bit-identically (the default line).
#[test]
fn s176_env_gate_engages_on_starved_band() {
    let _lock = S176_ENV_LOCK.lock().unwrap();
    let (torus, ring) = boot_band();
    let surface = draper_geometry::Surface::Torus(torus.clone());
    let b3d: Vec<Point3d> = ring
        .iter()
        .map(|uv| torus.point_at(uv[0], uv[1]))
        .collect();
    let buvs: Vec<draper_geometry::Point2d> = ring
        .iter()
        .map(|uv| draper_geometry::Point2d::new(uv[0], uv[1]))
        .collect();
    let params = draper_mesh::TriangulationParams::default();
    let params = draper_mesh::TriangulationParams {
        max_deviation: BOOT_MD,
        ..params
    };

    std::env::remove_var("DRAPPER_TORUS_STARVED_BAND");
    std::env::remove_var("DRAPPER_EDGE_SPAN_BUDGET");
    let m_off_1 = draper_mesh::parametric_domain::triangulate_surface_consistent(
        &surface, &b3d, &buvs, &[], &[], true, &params,
    );
    let m_off_2 = draper_mesh::parametric_domain::triangulate_surface_consistent(
        &surface, &b3d, &buvs, &[], &[], true, &params,
    );
    assert_eq!(
        m_off_1.triangle_count(),
        m_off_2.triangle_count(),
        "the unset-env default must replay identically"
    );
    assert_eq!(
        m_off_1.vertex_count(),
        m_off_2.vertex_count(),
        "the unset-env default must replay identically (vertices)"
    );

    // the switch alone (no budget) must NOT fire — the budget coupling
    std::env::set_var("DRAPPER_TORUS_STARVED_BAND", "1");
    let m_switch_only = draper_mesh::parametric_domain::triangulate_surface_consistent(
        &surface, &b3d, &buvs, &[], &[], true, &params,
    );
    assert_eq!(
        m_switch_only.triangle_count(),
        m_off_1.triangle_count(),
        "the switch without the budget env must be inert (the \
         mechanism repairs only cap-coarsened rims)"
    );

    std::env::set_var("DRAPPER_EDGE_SPAN_BUDGET", "1");
    let m_on = draper_mesh::parametric_domain::triangulate_surface_consistent(
        &surface, &b3d, &buvs, &[], &[], true, &params,
    );
    std::env::remove_var("DRAPPER_TORUS_STARVED_BAND");
    std::env::remove_var("DRAPPER_EDGE_SPAN_BUDGET");

    assert_ne!(
        m_on.triangle_count(),
        m_off_1.triangle_count(),
        "the env=1 + budget leg must engage the starved band grid on the \
         starved coarse BOOT band (different triangle count than the legacy line)"
    );
    assert!(
        m_on.triangle_count() > 0 && m_off_1.triangle_count() > 0,
        "both legs must produce a non-empty mesh"
    );
}

/// s176: a TWO-POINT WALL is a straight side LINE (the drill s69 QUAD
/// flavor) — its density is tolerance-true at every budget setting
/// and it must NEVER starve (measured: the drill brep1576 f4/f5/f20/f23
/// walls w=2/2 fired the < 32 flag at default rims and the acceptance
/// preempted the s64 CDT rescue → + 29 bnd on drill).
#[test]
fn s176_two_point_line_walls_never_starve() {
    let torus = TorusSurface::new_z(Point3d::new(0.0, 0.0, 0.0), 2.5, 1.0);
    let v_lo = 1.823f64;
    let v_hi = v_lo + 2.636_232;
    // the measured drill brep1576 shape: flats at 32 (circle arcs at
    // the hint), walls at 2 (side LINES) — must not starve
    let ring = quad_band_ring((0.0, std::f64::consts::PI), (v_lo, v_hi), 32, 32, 2, 2, 0.0);
    let (tris, _, starved) =
        torus_fillet_band_strip(&torus, &ring, BOOT_MD, TorusBandOpts::starved_grid());
    assert!(
        !starved,
        "2-point walls are side LINES (not circle rims) — never starved; \
         32-point circle flats at the hint are the validated contract"
    );
    let _ = tris;
}
