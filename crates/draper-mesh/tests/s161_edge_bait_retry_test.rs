//! s161 unit test: EFF-TOL-ANCHORED BAIT-RETRY arming of the s160
//! bait-triple decimation pass.
//!
//! The s160 global arm (DRAPPER_EDGE_BAIT_DECIM=1 + vres·FACTOR) proved
//! the seam-level decimation closes the converging-end wheel class
//! (#10211: 18→0 bnd/instance at FACTOR ≈ eff_tol/vres ≈ 6) but a
//! GLOBAL vres·factor threshold is model-specific and corpus-greedy
//! (drill leaky, trans WATERTIGHT-broken, compr +186) — the per-entry
//! cache view cannot see the flap bite boundary (eff_tol is post-weld;
//! the eaten >170° same-side pairs are post-merge).
//!
//! The s161 retry leg (converter's gated structure) learns the ruler
//! per BREP and arms the SAME pass programmatically at the learned
//! eff_tol (`BaitRetryGuard::at`).  This test pins the arming
//! mechanics on the razor-signature chain (the s160 test geometry):
//!   * EQUIVALENCE: armed(T) == env FACTOR=T/vres leg, bit-identical
//!     (the learned-threshold path reproduces the measured s160 f6
//!     pipeline exactly — same threshold math, same deviation budget);
//!   * PRECEDENCE: the armed threshold overrides the env FACTOR;
//!   * KILL-SWITCH: DRAPPER_EDGE_BAIT_DECIM=0 disarms the armed pass;
//!   * GUARD HYGINE: drop clears the thread-local (no leaked state
//!     into later discretizations), invalid thresholds arm nothing;
//!   * OFF CONTRACT: unarmed + unset env = bit-identical legacy.

use draper_geometry::{Curve3d, NurbsCurve, Point3d};
use draper_mesh::edge_cache::{bait_retry_threshold, BaitRetryGuard, EdgeDiscretizationCache};
use draper_mesh::parametric_domain::set_vertex_resolution_tol;

/// Rational quadratic quarter-arc: from (R,0,0) to (0,R,0), degree 2,
/// weights [1, √2/2, 1], knots [0,0,0,1,1,1] — the s160 test geometry
/// (the s157 razor-sphere class, the #10211 signature).
fn quarter_arc(radius: f64) -> Curve3d {
    Curve3d::Nurbs(NurbsCurve {
        degree: 2,
        control_points: vec![
            Point3d::new(radius, 0.0, 0.0),
            Point3d::new(radius, radius, 0.0),
            Point3d::new(0.0, radius, 0.0),
        ],
        weights: vec![1.0, std::f64::consts::FRAC_1_SQRT_2, 1.0],
        knots: vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
    })
}

/// 2·|cross|/shortest — the EXACT flap-rule thickness formula
/// (remove_cross_face_fold_flaps' thickness_of).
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

/// Distance from p to segment a→b (clamped projection).
fn dev_from_chord(p: &Point3d, a: &Point3d, b: &Point3d) -> f64 {
    let abx = b.x - a.x;
    let aby = b.y - a.y;
    let len2 = abx * abx + aby * aby;
    if len2 < 1e-30 {
        return ((p.x - a.x).powi(2) + (p.y - a.y).powi(2)).sqrt();
    }
    let t = (((p.x - a.x) * abx + (p.y - a.y) * aby) / len2).clamp(0.0, 1.0);
    let cx = a.x + t * abx;
    let cy = a.y + t * aby;
    ((p.x - cx).powi(2) + (p.y - cy).powi(2)).sqrt()
}

/// The env var flips process-global state — serialize the legs
/// (the s87 CAST_ENV_LOCK lesson; each tests/ FILE is its own test
/// binary, so this lock is file-local as in the s160 test).
static BAIT_ENV_LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());

/// Discretize a fresh 56-sample razor chain under the CURRENT
/// thread/env state.  Bounding box mirrors the production BREP scale
/// (the s160 measured hard way: a toy box drives the chord tolerance
/// to ~2e-7 and the min(vres, chord) budget would forbid every drop).
fn fresh_chain(id: i64, radius: f64, vres: f64) -> (Vec<Point3d>, f64) {
    let bbox_min = Point3d::new(-10.0, -10.0, -10.0);
    let bbox_max = Point3d::new(10.0, 10.0, 10.0);
    let mut cache = EdgeDiscretizationCache::with_adaptive_tolerance(&bbox_min, &bbox_max, 4096);
    let mut edge = draper_topology::Edge::new(quarter_arc(radius), (0.0, 1.0));
    edge.step_entity_id = Some(id);
    set_vertex_resolution_tol(vres);
    let (pts, _) = cache.discretize_step_edge(id, &edge, 56);
    let chord_tol = cache.effective_chord_tolerance();
    (pts, chord_tol)
}

fn bits_of(pts: &[Point3d]) -> Vec<[u64; 3]> {
    pts.iter()
        .map(|p| [p.x.to_bits(), p.y.to_bits(), p.z.to_bits()])
        .collect()
}

#[test]
fn s161_bait_retry_arming_equivalence_precedence_and_hygiene() {
    let _g = BAIT_ENV_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    const R: f64 = 0.006;
    const VRES: f64 = 2.0e-4;
    const LEARNED: f64 = 6.0 * VRES; // eff_tol ≈ 6·vres on #10211 (s160 f6)

    // ── OFF leg: bit-identical legacy (unarmed, env unset) ──────────
    let (pts_off, chord_tol) = fresh_chain(911_001, R, VRES);
    let n_off = pts_off.len();
    assert!(n_off >= 20, "sampler+s95 must keep a dense arc (got {} pts)", n_off);
    let bait_off: usize = (1..n_off - 1)
        .filter(|&i| ear_thickness(&pts_off[i - 1], &pts_off[i], &pts_off[i + 1]) < LEARNED)
        .count();
    assert!(
        bait_off >= 10,
        "the razor signature must be bait-dense at the learned ruler (got {} triples)",
        bait_off
    );

    // ── ARMED leg: guard at the learned eff_tol ────────────────────
    assert_eq!(bait_retry_threshold(), 0.0, "unarmed baseline");
    let _arm = BaitRetryGuard::at(LEARNED);
    assert_eq!(bait_retry_threshold(), LEARNED, "guard arms the ruler");
    let (pts_armed, _) = fresh_chain(911_002, R, VRES);
    drop(_arm);
    assert_eq!(bait_retry_threshold(), 0.0, "guard drop disarms");
    let n_armed = pts_armed.len();

    // (1) Decimated — the armed ruler thins the chain, an arc remains.
    assert!(
        n_armed < n_off,
        "armed decimation must thin the chain ({} -> {})",
        n_off,
        n_armed
    );
    assert!(n_armed >= 4, "the arc must keep resolving shape (got {} pts)", n_armed);

    // (2) BAIT-FREE-OR-GUARDED contract: every surviving triple below
    //     the armed ruler must have been REFUSED by the deviation
    //     budget (the pass's own keep-condition, not an oversight).
    let budget = (VRES).min(chord_tol);
    for i in 1..n_armed - 1 {
        let t = ear_thickness(&pts_armed[i - 1], &pts_armed[i], &pts_armed[i + 1]);
        if t < LEARNED {
            let dev = dev_from_chord(&pts_armed[i], &pts_armed[i - 1], &pts_armed[i + 1]);
            assert!(
                dev > budget,
                "sub-ruler triple at i={} was neither dropped nor dev-guarded \
                 (t={:.2e} < {:.2e}, dev={:.2e} <= budget {:.2e})",
                i,
                t,
                LEARNED,
                dev,
                budget
            );
        }
    }

    // (3) ENDPOINTS preserved bit-exact (the cross-face junction
    //     contract).
    assert_eq!(pts_armed[0].x.to_bits(), pts_off[0].x.to_bits());
    assert_eq!(pts_armed[0].y.to_bits(), pts_off[0].y.to_bits());
    let last = pts_armed.len() - 1;
    assert_eq!(pts_armed[last].x.to_bits(), pts_off[n_off - 1].x.to_bits());
    assert_eq!(pts_armed[last].y.to_bits(), pts_off[n_off - 1].y.to_bits());

    // ── EQUIVALENCE leg: armed(LEARNED) == env FACTOR=6, bit-identical
    //     (the learned-threshold path reproduces the measured s160 f6
    //     pipeline — same threshold math, same budget).
    std::env::set_var("DRAPPER_EDGE_BAIT_DECIM", "1");
    std::env::set_var("DRAPPER_EDGE_BAIT_FACTOR", "6");
    let (pts_env6, _) = fresh_chain(911_003, R, VRES);
    std::env::remove_var("DRAPPER_EDGE_BAIT_FACTOR");
    std::env::remove_var("DRAPPER_EDGE_BAIT_DECIM");
    assert_eq!(
        bits_of(&pts_env6),
        bits_of(&pts_armed),
        "armed(6·vres) must be bit-identical to the env FACTOR=6 leg"
    );

    // ── PRECEDENCE leg: the armed ruler overrides the env FACTOR ──
    std::env::set_var("DRAPPER_EDGE_BAIT_DECIM", "1");
    std::env::set_var("DRAPPER_EDGE_BAIT_FACTOR", "1");
    let _arm2 = BaitRetryGuard::at(LEARNED);
    let (pts_prec, _) = fresh_chain(911_004, R, VRES);
    drop(_arm2);
    std::env::remove_var("DRAPPER_EDGE_BAIT_FACTOR");
    std::env::remove_var("DRAPPER_EDGE_BAIT_DECIM");
    assert_eq!(
        bits_of(&pts_prec),
        bits_of(&pts_armed),
        "the armed threshold must take precedence over DRAPPER_EDGE_BAIT_FACTOR"
    );

    // ── KILL-SWITCH leg: DRAPPER_EDGE_BAIT_DECIM=0 disarms the armed
    //     pass too (the §1.2-only A/B baseline).
    std::env::set_var("DRAPPER_EDGE_BAIT_DECIM", "0");
    let _arm3 = BaitRetryGuard::at(LEARNED);
    let (pts_kill, _) = fresh_chain(911_005, R, VRES);
    drop(_arm3);
    std::env::remove_var("DRAPPER_EDGE_BAIT_DECIM");
    assert_eq!(
        bits_of(&pts_kill),
        bits_of(&pts_off),
        "DECIM=0 must disarm the armed pass (bit-identical legacy)"
    );

    // ── HYGIENE legs: invalid thresholds arm nothing; a dropped
    //     guard leaves no residue in later discretizations.
    let _arm_bad = BaitRetryGuard::at(0.0);
    assert_eq!(bait_retry_threshold(), 0.0, "a zero ruler must not arm");
    let _arm_nan = BaitRetryGuard::at(f64::NAN);
    assert_eq!(bait_retry_threshold(), 0.0, "a NaN ruler must not arm");
    drop(_arm_bad);
    drop(_arm_nan);
    let (pts_after, _) = fresh_chain(911_006, R, VRES);
    assert_eq!(
        bits_of(&pts_after),
        bits_of(&pts_off),
        "no armed-state residue may survive the guard drop"
    );

    // ── DETERMINISM leg: armed ×2 bit-identical ─────────────────────
    let _arm4 = BaitRetryGuard::at(LEARNED);
    let (pts_rep, _) = fresh_chain(911_007, R, VRES);
    drop(_arm4);
    assert_eq!(
        bits_of(&pts_rep),
        bits_of(&pts_armed),
        "armed decimation must be deterministic (bit-identical ×2)"
    );
}
