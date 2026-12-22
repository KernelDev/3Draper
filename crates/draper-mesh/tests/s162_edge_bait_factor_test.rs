//! s162 unit test: FACTOR-SCALED bait-retry arming (the s162 characterize
//! knob on the s161 retry leg).
//!
//! The s161 retry leg arms the bait-triple decimation at the LEARNED
//! per-BREP eff_tol (`BaitRetryGuard::at(picked_eff_tol)` in the
//! converter's gated structure).  The s162 knob scales that ruler
//! multiplicatively: the converter arms at
//! `picked_eff_tol × DRAPPER_EDGE_BAIT_FACTOR` (default 1.0 = the s161
//! anchor, bit-identical — IEEE-754 x·1.0 == x).  The razor corpus
//! characterization (s162) measured the razor class (#10211) flip CLOSED
//! on a razor-thin cliff in (1.004, 1.005] and stay closed on a wide
//! plateau 1.005..6.0 — a discrete weld-pool regime change, so the
//! factor is an INSTRUMENT (characterize per-BREP closing windows), not
//! a corpus default.  This test pins the FACTOR BAND contract on the
//! razor-signature chain (the s160/s161 test geometry):
//!   * BAND: every triple the F-leg drops but the 1.0-leg keeps has
//!     thickness in [ruler, F·ruler) — the factor may never reach BELOW
//!     the ruler (that band was already decimated) and every drop is
//!     still deviation-budget-guarded;
//!   * EQUIVALENCE: factor 1.0 == the s161 anchor, bit-identical;
//!   * PRECEDENCE: the armed ×F ruler still overrides the env vres·FACTOR
//!     arm (DRAPPER_EDGE_BAIT_DECIM=1) — the retry leg is the
//!     converter-orchestrated instrument;
//!   * KILL-SWITCH: DRAPPER_EDGE_BAIT_DECIM=0 disarms the scaled pass
//!     (the §1.2-only A/B baseline);
//!   * HYGIENE: guard drop clears the thread-local; invalid rulers
//!     (0/NaN) arm nothing;
//!   * DETERMINISM: the scaled pass is bit-identical ×2.

use draper_geometry::{Curve3d, NurbsCurve, Point3d};
use draper_mesh::edge_cache::{bait_retry_threshold, BaitRetryGuard, EdgeDiscretizationCache};
use draper_mesh::parametric_domain::set_vertex_resolution_tol;

/// Rational quadratic quarter-arc: from (R,0,0) to (0,R,0), degree 2,
/// weights [1, √2/2, 1], knots [0,0,0,1,1,1] — the s160/s161 test
/// geometry (the s157 razor-sphere class, the #10211 signature).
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
/// binary, so this lock is file-local as in the s160/s161 tests).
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
fn s162_factor_band_equivalence_precedence_kill_and_determinism() {
    let _g = BAIT_ENV_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    const R: f64 = 0.006;
    const VRES: f64 = 2.0e-4;
    const LEARNED: f64 = 6.0 * VRES; // eff_tol ≈ 6·vres on #10211 (s160 f6)
    const F: f64 = 1.05; // a small characterize step (the s162 cliff window
                         // (1.004, 1.005] is BELOW the test's band; any
                         // F > 1.0 pins the same band contract)
    let scaled = LEARNED * F;

    // ── OFF leg: bit-identical legacy (unarmed, env unset) ──────────
    let (pts_off, chord_tol) = fresh_chain(912_001, R, VRES);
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

    // ── FACTOR 1.0 EQUIVALENCE: armed(LEARNED·1.0) == armed(LEARNED),
    //     bit-identical (the s161 anchor is the factor-1.0 special
    //     case; IEEE-754 x·1.0 == x).
    let _arm10 = BaitRetryGuard::at(LEARNED * 1.0);
    let (pts_f10, _) = fresh_chain(912_002, R, VRES);
    drop(_arm10);
    let _arm_a = BaitRetryGuard::at(LEARNED);
    let (pts_anchor, _) = fresh_chain(912_003, R, VRES);
    drop(_arm_a);
    assert_eq!(
        bits_of(&pts_f10),
        bits_of(&pts_anchor),
        "factor 1.0 must be the bit-identical s161 anchor"
    );

    // ── FACTOR BAND leg: armed(LEARNED·F) — every additionally-dropped
    //     triple sits in [LEARNED, LEARNED·F) ────────────────────────
    assert_eq!(bait_retry_threshold(), 0.0, "unarmed between legs");
    let _arm = BaitRetryGuard::at(scaled);
    assert_eq!(bait_retry_threshold(), scaled, "guard arms the scaled ruler");
    let (pts_f, _) = fresh_chain(912_004, R, VRES);
    drop(_arm);
    assert_eq!(bait_retry_threshold(), 0.0, "guard drop disarms");
    let n_f = pts_f.len();

    // The scaled leg may decimate MORE than the anchor leg, never less:
    // the anchor's ruler is a subset of the scaled band.
    assert!(
        n_f <= pts_anchor.len(),
        "the F·ruler band may only add drops (got {} vs {} pts)",
        n_f,
        pts_anchor.len()
    );
    // BAIT-FREE-OR-GUARDED contract at the SCALED ruler: every surviving
    // sub-scaled triple was refused by the deviation budget (the pass's
    // own keep-condition, not an oversight).
    let budget = (VRES).min(chord_tol);
    for i in 1..n_f - 1 {
        let t = ear_thickness(&pts_f[i - 1], &pts_f[i], &pts_f[i + 1]);
        if t < scaled {
            let dev = dev_from_chord(&pts_f[i], &pts_f[i - 1], &pts_f[i + 1]);
            assert!(
                dev > budget,
                "sub-scaled triple at i={} was neither dropped nor dev-guarded \
                 (t={:.2e} < {:.2e}, dev={:.2e} <= budget {:.2e})",
                i,
                t,
                scaled,
                dev,
                budget
            );
        }
    }
    // BAND upper reach: no surviving ADJACENT triple may sit below the
    // ruler the anchor leg itself would have dropped — the scaled pass
    // subsumes the anchor pass exactly (drops are monotone in the band).
    for i in 1..n_f - 1 {
        let t = ear_thickness(&pts_f[i - 1], &pts_f[i], &pts_f[i + 1]);
        assert!(
            t >= LEARNED || dev_from_chord(&pts_f[i], &pts_f[i - 1], &pts_f[i + 1]) > budget,
            "the scaled leg must not keep a cheap anchor-band triple (i={}, t={:.2e})",
            i,
            t
        );
    }

    // ENDPOINTS preserved bit-exact (the cross-face junction contract).
    assert_eq!(pts_f[0].x.to_bits(), pts_off[0].x.to_bits());
    assert_eq!(pts_f[0].y.to_bits(), pts_off[0].y.to_bits());
    let last = pts_f.len() - 1;
    assert_eq!(pts_f[last].x.to_bits(), pts_off[n_off - 1].x.to_bits());
    assert_eq!(pts_f[last].y.to_bits(), pts_off[n_off - 1].y.to_bits());

    // ── PRECEDENCE leg: the armed ×F ruler overrides the env vres·FACTOR
    //     arm (DRAPPER_EDGE_BAIT_DECIM=1 + a vres-scaled FACTOR) — the
    //     retry leg is the converter-orchestrated instrument.
    std::env::set_var("DRAPPER_EDGE_BAIT_DECIM", "1");
    std::env::set_var("DRAPPER_EDGE_BAIT_FACTOR", "1");
    let _arm2 = BaitRetryGuard::at(scaled);
    let (pts_prec, _) = fresh_chain(912_005, R, VRES);
    drop(_arm2);
    std::env::remove_var("DRAPPER_EDGE_BAIT_FACTOR");
    std::env::remove_var("DRAPPER_EDGE_BAIT_DECIM");
    assert_eq!(
        bits_of(&pts_prec),
        bits_of(&pts_f),
        "the armed scaled ruler must take precedence over the env FACTOR arm"
    );

    // ── KILL-SWITCH leg: DRAPPER_EDGE_BAIT_DECIM=0 disarms the scaled
    //     pass too (the §1.2-only A/B baseline).
    std::env::set_var("DRAPPER_EDGE_BAIT_DECIM", "0");
    let _arm3 = BaitRetryGuard::at(scaled);
    let (pts_kill, _) = fresh_chain(912_006, R, VRES);
    drop(_arm3);
    std::env::remove_var("DRAPPER_EDGE_BAIT_DECIM");
    assert_eq!(
        bits_of(&pts_kill),
        bits_of(&pts_off),
        "DECIM=0 must disarm the scaled pass (bit-identical legacy)"
    );

    // ── HYGIENE legs: invalid scaled rulers arm nothing; a dropped
    //     guard leaves no residue in later discretizations.
    let _arm_bad = BaitRetryGuard::at(0.0 * scaled);
    assert_eq!(bait_retry_threshold(), 0.0, "a zero scaled ruler must not arm");
    let _arm_nan = BaitRetryGuard::at(f64::NAN * scaled);
    assert_eq!(bait_retry_threshold(), 0.0, "a NaN scaled ruler must not arm");
    drop(_arm_bad);
    drop(_arm_nan);
    let (pts_after, _) = fresh_chain(912_007, R, VRES);
    assert_eq!(
        bits_of(&pts_after),
        bits_of(&pts_off),
        "no armed-state residue may survive the guard drop"
    );

    // ── DETERMINISM leg: scaled arming ×2 bit-identical ─────────────
    let _arm4 = BaitRetryGuard::at(scaled);
    let (pts_rep, _) = fresh_chain(912_008, R, VRES);
    drop(_arm4);
    assert_eq!(
        bits_of(&pts_rep),
        bits_of(&pts_f),
        "scaled decimation must be deterministic (bit-identical ×2)"
    );
}
