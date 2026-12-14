//! s148: NURBS_FILLET_BAND NEAR-ISO WIGGLE RETRY + WELD-CLUSTER FILTER
//! (the SPEEDOMETER spiral-blend class, trans BREP#63306).
//!
//! Class root (measured, s148-п.1а): the strip trim rims are GENERAL
//! space curves, not iso-lines — the cylinder-side rim wiggles
//! ±0.16% of vspan around v_min. The s70 flat gate (1e-7·vspan)
//! swallowed the whole wiggly run into a "wall" (f2: 114/328 wall
//! split), the flat side degenerated to a 1-point pinch, the band
//! build rejected, and the face fell to the legacy spike-chain
//! soup — 528 unsown edges (443 Nurbs strips + 85 plates sharing
//! their rims).
//!
//! s148 fix A — NEAR-ISO RETRY (kill-switch DRAPPER_NFB_NEAR_ISO):
//! on a pinched side with a LONG near-flat absorbed foot (≥8 pts,
//! u-span ≥10% uspan), re-walk that side on BOTH chains with a
//! 2%·vspan band under a u-monotone guard. Lunes rise immediately
//! off the pinch and never qualify — bit-identical legacy.
//!
//! s148 fix B — WELD-CLUSTER FILTER (kill-switch
//! DRAPPER_NFB_CLUSTER_FILTER): the union-u grid inherits rim-u
//! clusters (measured 2.3e-5); the connector emits both samples,
//! they land 2.3e-3 apart in 3D — under the 4.33e-3 sewing tol the
//! merge welds them, every zipper triangle touching both degenerates
//! and drops, and the band opens (the 12-edge residue after fix A).
//! Skip a slice sample within 5% of the connector's median 3D step
//! of the previously kept one.
//!
//! Scenario geometry: a flattened-drum analog — u = wrap (long),
//! v = profile (short, single Bezier span), the bottom rim wiggles
//! ±0.016 around v=0 (inside the 2% retry band), the top rim sits
//! at exactly v=1, both walls slant like the SPEEDOMETER climbs.

use draper_geometry::Point3d;
use draper_mesh::parametric_domain::nurbs_fillet_band_strip;
use draper_geometry::NurbsSurface;
use std::sync::Mutex;

/// Env-var flips are process-global — serialize the env-manipulating
/// scenarios (the s98/s125/s146/s147 pattern).
static S148_ENV_LOCK: Mutex<()> = Mutex::new(());

/// Build the test surface: 16×4 clamped bicubic patch, u ∈ [0,1] the
/// long (wrap) direction mapped to x ∈ [0,10], v ∈ [0,1] the short
/// (profile) direction mapped to y ∈ [0,1], z = a mild bulge so the
/// chord-audit sees real curvature.
fn drum_surface() -> NurbsSurface {
    let nu = 16usize;
    let mut control_points = Vec::with_capacity(nu);
    for i in 0..nu {
        let t = i as f64 / (nu - 1) as f64;
        let x = 10.0 * t;
        let bulge = 0.05 * (std::f64::consts::PI * t).sin();
        let mut row = Vec::with_capacity(4);
        for j in 0..4 {
            let v = j as f64 / 3.0;
            // profile from (x, 0, bulge) to (x, 1, bulge·1.1): keeps
            // dS/dv bounded away from zero — no degenerate corridors.
            let z = bulge * (1.0 + 0.1 * v);
            row.push(Point3d::new(x, v, z));
        }
        control_points.push(row);
    }
    // clamped degree-3 knots in u (nu ctrl ⇒ nu+4 knots) and v (4 ctrl
    // ⇒ 8 knots, single Bezier span)
    let mut u_knots = vec![0.0; 4];
    for k in 1..=nu - 4 {
        u_knots.push(k as f64 / (nu - 3) as f64);
    }
    u_knots.extend(std::iter::repeat(1.0).take(4));
    let v_knots = vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
    let weights = vec![vec![1.0; 4]; nu];
    NurbsSurface {
        u_degree: 3,
        v_degree: 3,
        control_points,
        weights,
        u_knots,
        v_knots,
        u_closed: false,
        v_closed: false,
    }
}

/// The SPEEDOMETER-analog band polygon (CCW): bottom rim = a wiggly
/// near-iso run (v = 0.02 + 0.008·sin(7πt) — 0.8% of vspan, inside
/// the 2% retry band, all-positive so the run's v-extent fits the
/// relaxed walk), right wall slants (u 0.95→0.97), top rim = exactly
/// v=1, left wall slants back. Wall INTERIORS only — the rim runs own
/// the corner points (no consecutive duplicates, no zero ring edges).
/// `cluster` inserts the measured u-cluster pair (Δu 2.3e-5) into
/// the bottom run for the fix-B scenarios.
fn speedometer_band(cluster: bool) -> Vec<[f64; 2]> {
    let mut pts: Vec<[f64; 2]> = Vec::new();
    // bottom run: u 0.15→0.95 (both endpoints included), 31 samples
    let n_bottom = 31;
    for k in 0..n_bottom {
        let t = k as f64 / (n_bottom - 1) as f64;
        let u = 0.15 + 0.80 * t;
        let v = 0.02 + 0.008 * (7.0 * std::f64::consts::PI * t).sin();
        pts.push([u, v]);
        if cluster && k == 10 {
            // the measured weld-cluster analog: a rim-u pair 2.3e-5
            // apart (x = 10u ⇒ 2.3e-4 in 3D — far under the merge weld
            // tol, ~0.1% of the median connector step 0.27). Placed at
            // k=10 — AWAY from the wiggle minimum (k=15) so the pair
            // does not create a second strict vmin point.
            pts.push([u + 2.3e-5, v]);
        }
    }
    // right wall INTERIOR: u 0.95→0.97, v 0.02→1.0 (endpoints belong
    // to the bottom run's last point and the top run's first)
    for k in 1..14 {
        let t = k as f64 / 14.0;
        pts.push([0.95 + 0.02 * t, 0.02 + 0.98 * t]);
    }
    // top run: u 0.97→0.17 at exactly v = 1 (first point included —
    // the right wall's ceiling corner; last excluded — the left wall's)
    let n_top = 31;
    for k in 0..n_top - 1 {
        let t = k as f64 / (n_top - 1) as f64;
        pts.push([0.97 - 0.80 * t, 1.0]);
    }
    // left wall INTERIOR: u 0.17→0.15, v 1.0→0.02 (the bottom run's
    // first point closes the ring — no duplicate)
    for k in 1..14 {
        let t = k as f64 / 14.0;
        pts.push([0.17 - 0.02 * t, 1.0 - 0.98 * t]);
    }
    pts
}

/// Edge-accounting audit: every ring edge exactly once, every other
/// edge exactly twice (the s69/s70 watertight-by-construction proof).
fn edge_accounting_ok(n: usize, tris: &[usize], new_pts: &[ [f64; 2] ]) -> bool {
    let total = n + new_pts.len();
    let mut count = std::collections::HashMap::<(usize, usize), usize>::new();
    for c in tris.chunks_exact(3) {
        let (a, b, c3) = (c[0], c[1], c[2]);
        if a >= total || b >= total || c3 >= total || a == b || b == c3 || a == c3 {
            return false;
        }
        for (x, y) in [(a, b), (b, c3), (c3, a)] {
            *count.entry((x.min(y), x.max(y))).or_insert(0) += 1;
        }
    }
    let mut ring_set = std::collections::HashSet::new();
    for i in 0..n {
        let j = (i + 1) % n;
        ring_set.insert((i.min(j), i.max(j)));
    }
    // ring edges: exactly once
    for e in &ring_set {
        if count.get(e).copied().unwrap_or(0) != 1 {
            return false;
        }
    }
    // every other edge exactly twice
    for (e, &c) in &count {
        if !ring_set.contains(e) && c != 2 {
            return false;
        }
    }
    true
}

/// (1) FORCED PASS accepts the wiggly band: non-empty tris + exact
/// edge accounting; the DEFAULT (unset) call of the same function is
/// bit-compat with the pre-s148 strict behavior and rejects the same
/// polygon (1-point bottom pinch → empty strip) — the retry only runs
/// in the 4th-candidate pass at the rescue dispatcher (or forced via
/// DRAPPER_NFB_NEAR_ISO=1 for tests/probes).
#[test]
fn s148_near_iso_retry_accepts_wiggle_band() {
    let _g = S148_ENV_LOCK.lock().unwrap();
    std::env::remove_var("DRAPPER_NFB_NEAR_ISO");
    std::env::remove_var("DRAPPER_NFB_CLUSTER_FILTER");
    let nurbs = drum_surface();
    let ring = speedometer_band(false);
    let n = ring.len();

    // DEFAULT (unset): the strict 1e-7 flat gate pinches the bottom to
    // a single point → the strip build rejects (pre-s148 behavior,
    // bit-compat for every face the 4th candidate does not reach).
    let (tris_default, _) = nurbs_fillet_band_strip(&nurbs, &ring, 0.05);
    assert!(tris_default.is_empty(), "default (unset) must stay strict-off");

    // Hard kill-switch: same as default.
    std::env::set_var("DRAPPER_NFB_NEAR_ISO", "0");
    let (tris_off, _) = nurbs_fillet_band_strip(&nurbs, &ring, 0.05);
    std::env::remove_var("DRAPPER_NFB_NEAR_ISO");
    assert!(tris_off.is_empty(), "kill-switch leg must reject the pinch");

    // Forced pass (the 4th-candidate analog): accepts + accounting.
    std::env::set_var("DRAPPER_NFB_NEAR_ISO", "1");
    let (tris, new_pts) = nurbs_fillet_band_strip(&nurbs, &ring, 0.05);
    std::env::remove_var("DRAPPER_NFB_NEAR_ISO");
    assert!(!tris.is_empty(), "near-iso pass must accept the wiggle band");
    assert!(edge_accounting_ok(n, &tris, &new_pts), "every ring edge once, all others twice");
}

/// (2) LUNE CONTROL — walls rising immediately off the pinch: even
/// with the pass FORCED ON the relaxed walk absorbs <8 points and
/// never qualifies, so forced-on, default and kill-switch produce
/// byte-identical results (the frozen lune baselines stay
/// bit-stable under the retry).
#[test]
fn s148_near_iso_retry_never_fires_on_lunes() {
    let _g = S148_ENV_LOCK.lock().unwrap();
    std::env::remove_var("DRAPPER_NFB_NEAR_ISO");
    let nurbs = drum_surface();
    // lune: two walls meeting at both pinch corners (the s70 f240
    // shape) — no flat runs at all; points rise immediately in v.
    let mut ring: Vec<[f64; 2]> = Vec::new();
    for k in 0..20 {
        let t = k as f64 / 19.0;
        ring.push([0.30 + 0.35 * t, 0.5 * t]); // wall A rising v 0→0.5
    }
    for k in 0..20 {
        let t = k as f64 / 19.0;
        ring.push([0.65 + 0.35 * t, 0.5 + 0.5 * t]); // apex turn
    }
    for k in 0..20 {
        let t = k as f64 / 19.0;
        ring.push([1.00 - 0.35 * t, 1.0 - 0.5 * t]); // wall B descending
    }
    for k in 0..20 {
        let t = k as f64 / 19.0;
        ring.push([0.65 - 0.35 * t, 0.5 - 0.5 * t]); // bottom turn
    }
    let (tris_default, pts_default) = nurbs_fillet_band_strip(&nurbs, &ring, 0.05);
    std::env::set_var("DRAPPER_NFB_NEAR_ISO", "1");
    let (tris_on, pts_on) = nurbs_fillet_band_strip(&nurbs, &ring, 0.05);
    std::env::set_var("DRAPPER_NFB_NEAR_ISO", "0");
    let (tris_off, pts_off) = nurbs_fillet_band_strip(&nurbs, &ring, 0.05);
    std::env::remove_var("DRAPPER_NFB_NEAR_ISO");
    assert_eq!(tris_default, tris_off, "lune triangles must be identical (default == kill)");
    assert_eq!(pts_default, pts_off, "lune interior points must be identical (default == kill)");
    assert_eq!(tris_on, tris_off, "lune triangles must be identical (forced-on == kill)");
    assert_eq!(pts_on, pts_off, "lune interior points must be identical (forced-on == kill)");
}

/// (3) WELD-CLUSTER FILTER — a rim-u pair 2.3e-5 apart (the measured
/// SPEEDOMETER cluster) makes every connector emit two samples 2.3e-4
/// apart in 3D; the near-iso pass drops the duplicate, the hard
/// kill-switch DRAPPER_NFB_CLUSTER_FILTER=0 keeps both.
#[test]
fn s148_weld_cluster_filter_drops_submedian_duplicates() {
    let _g = S148_ENV_LOCK.lock().unwrap();
    std::env::remove_var("DRAPPER_NFB_CLUSTER_FILTER");
    std::env::set_var("DRAPPER_NFB_NEAR_ISO", "1");
    let nurbs = drum_surface();
    let ring = speedometer_band(true);
    let u_cluster = 0.15 + 0.80 * (10.0 / 30.0) + 2.3e-5;
    let count_cluster = |pts: &[[f64; 2]]| -> usize {
        pts.iter().filter(|p| (p[0] - u_cluster).abs() < 1e-4).count()
    };
    let (tris, new_pts) = nurbs_fillet_band_strip(&nurbs, &ring, 0.05);
    assert!(!tris.is_empty(), "cluster scenario must still accept");
    let n_default = count_cluster(&new_pts);

    std::env::set_var("DRAPPER_NFB_CLUSTER_FILTER", "0");
    let (tris_off, new_pts_off) = nurbs_fillet_band_strip(&nurbs, &ring, 0.05);
    std::env::remove_var("DRAPPER_NFB_CLUSTER_FILTER");
    std::env::remove_var("DRAPPER_NFB_NEAR_ISO");
    let n_legacy = count_cluster(&new_pts_off);

    assert!(
        n_legacy > n_default,
        "legacy keeps both cluster samples per connector ({n_legacy}) — filtered keeps fewer ({n_default})"
    );
    assert!(n_default >= 1, "the cluster u survives once per connector");
}
