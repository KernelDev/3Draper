//! s169 unit test: NEEDLE-CARVE-OUT + POST-INSERTION FLIP — the
//! #27977 f44 density-cliff insertion deadlock (the s168 atlas's
//! measured mechanism, third sighting of the s82 f26 chord-deadlock
//! class).
//!
//! MEASURED ROOT (forensics/s168/cdtpoly_f44, committed replay dumps):
//! the f44 arm-1 rescue-CDT input is a 690-gon (471-point wiggle-spline
//! wall chain at u∈[0.832,0.836] vs 154 far-side points) plus a FULL
//! 23-column × 24-row interior Steiner lattice (u 0.2515..0.8104 — the
//! s168 atlas's "far half-band empty" claim was the USED-set, not the
//! input: 290 of 434 lattice points are DROPPED, not absent). earcut
//! starts the triangulation with wall-pair→far NEEDLE FANS; the
//! pre-insertion Lawson round cannot touch them (every quad over a
//! fan chord is reflex + the wall-pair edges are ring constraints),
//! and the s64 sliver guards then refuse EVERY interior point inside
//! a needle (thin parent ⇒ every 3-fan child trips the 5%-relative /
//! 0.5%-aspect floor): the output keeps 509 full-width (Δu>0.4)
//! needles, and ALL 271 wall-pair needles carry 59-60 unused lattice
//! points inside their circumcircles. The census fold pairs
//! (h to 0.75 = 3750× eff_tol) are the adjacent needles hinged over a
//! shared wall-pair edge.
//!
//! The s169 mechanism (both halves env-gated, measured default OFF):
//!   * CARVE-OUT (DRAPPER_CDT_NEEDLE_CARVE=1): when the guards would
//!     fire but the parent is NOT healthy — sub-floor aspect, or the
//!     density-cliff MACRO-WITNESS: ≥2 other interior points inside
//!     the parent's circumcircle (measured 59-60 for every f44 needle,
//!     0-1 for the sparse-tent class) AND a sub-lattice SHORTEST edge
//!     (the cliff signature — f44 wall-pairs 0.002-0.009 vs lattice
//!     step 0.0254; the s64 plane tents carry long edges only —
//!     aspect alone CANNOT separate the classes, the Z #1092 tents at
//!     3.3e-3 are THINNER than the f44 needles at 0.005-0.14, and the
//!     sub-floor carve fires 0 of 288 skips in the n37 replay) —
//!     insert anyway. The 3-fan keeps the long chords (subdivided
//!     needles still span: 509→668, MORE of them) — the carve ALONE
//!     is not the fix; it UNLOCKS the points.
//!   * POST-INSERTION FLIP (DRAPPER_CDT_POST_FLIP=1, carve-COUPLED;
//!     mode 2 = the unconditional s64 round, MEASURED-AND-REJECTED —
//!     Vulcan flip-only manufactured +2 WINDING-FLIP REAL on #10203
//!     planes f1418/f1420 and +1 REAL on #10204, a BREP with ZERO
//!     baseline pairs): the s64-disabled second Lawson round, now
//!     with the s82 stale-state / non-manifold / convexity /
//!     duplicate-diagonal guards in place, fired ONLY where the
//!     carve fired. With the points unlocked, adjacent fan children
//!     sit on OPPOSITE sides of the long chords (convex quads,
//!     flip-legal), and Lawson replaces the wall→far chords by
//!     row-to-row edges: full-width needles 668 → 0.
//!
//! This test replays the EXACT committed production dumps through
//! triangulate_polygon_cdt (no surface, no converter — the CDT
//! contract is pure UV):
//!   * NEGATIVE CONTROL: default OFF reproduces the committed
//!     `_out.txt` triangle lists BIT-EXACTLY (the replay is faithful
//!     AND the default stays the s64 line);
//!   * CARVE+FLIP: full-width needle census collapses to ZERO, the
//!     dropped lattice mass is used, the ring-edge census is not
//!     worse than OFF (the dump itself carries one uncovered ring
//!     edge — the near-duplicate UV pair 54/55), the winding stays
//!     uniform, and the covered area is preserved;
//!   * DETERMINISM: the carve+flip result is bit-identical ×2.

use draper_mesh::custom_cdt::triangulate_polygon_cdt;
use std::collections::HashSet;

/// File-local env lock (the s87 CAST_ENV_LOCK lesson; each tests/ FILE
/// is its own test binary, so this lock is file-local as in s160+).
static S169_ENV_LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());

/// Parse an s153-forensics CDT poly dump: `O <i> <u> <v>` outer,
/// `H <h> <i> <u> <v>` hole, `I <i> <u> <v>` interior; leading
/// `n_outer=`/`n_holes=` header lines ignored.
fn parse_poly(s: &str) -> (Vec<[f64; 2]>, Vec<Vec<[f64; 2]>>, Vec<[f64; 2]>) {
    let mut outer: Vec<[f64; 2]> = Vec::new();
    let mut holes: Vec<Vec<[f64; 2]>> = Vec::new();
    let mut interior: Vec<[f64; 2]> = Vec::new();
    for line in s.lines() {
        let t: Vec<&str> = line.split_whitespace().collect();
        match t.as_slice() {
            ["O", _i, u, v] => {
                outer.push([u.parse().unwrap(), v.parse().unwrap()]);
            }
            ["H", h, _i, u, v] => {
                let hi: usize = h.parse().unwrap();
                while holes.len() <= hi {
                    holes.push(Vec::new());
                }
                holes[hi].push([u.parse().unwrap(), v.parse().unwrap()]);
            }
            ["I", _i, u, v] => {
                interior.push([u.parse().unwrap(), v.parse().unwrap()]);
            }
            _ => {}
        }
    }
    (outer, holes, interior)
}

/// Parse a CDT output dump: `T <a> <b> <c>` per line.
fn parse_tris(s: &str) -> Vec<[u32; 3]> {
    s.lines()
        .filter_map(|line| {
            let t: Vec<&str> = line.split_whitespace().collect();
            match t.as_slice() {
                ["T", a, b, c] => Some([
                    a.parse().unwrap(),
                    b.parse().unwrap(),
                    c.parse().unwrap(),
                ]),
                _ => None,
            }
        })
        .collect()
}

fn orient2d(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> f64 {
    (a[0] - c[0]) * (b[1] - c[1]) - (a[1] - c[1]) * (b[0] - c[0])
}

/// Full-width needle census: triangles spanning more than
/// `min_u_span` in u (the s168 f44 atlas metric — the wall→far
/// full-span needles; the u-axis carries the 0.6-wide density cliff).
fn needle_census(all: &[[f64; 2]], tris: &[[u32; 3]], min_u_span: f64) -> usize {
    tris.iter()
        .filter(|t| {
            let us = [
                all[t[0] as usize][0],
                all[t[1] as usize][0],
                all[t[2] as usize][0],
            ];
            us[0].max(us[1]).max(us[2]) - us[0].min(us[1]).min(us[2]) > min_u_span
        })
        .count()
}

/// Ring-edge census: each consecutive outer pair (i, i+1 mod n) that
/// appears in the triangulation (the cross-face edge-cache contract;
/// the earcut base can legitimately leave a near-duplicate pair
/// uncovered — the OFF count is the reference).
fn ring_edges_present(outer: &[[f64; 2]], tris: &[[u32; 3]]) -> usize {
    let n = outer.len();
    let mut edges: HashSet<(u32, u32)> = HashSet::new();
    for t in tris {
        for k in 0..3 {
            let a = t[k];
            let b = t[(k + 1) % 3];
            edges.insert((a.min(b), a.max(b)));
        }
    }
    (0..n)
        .filter(|&i| edges.contains(&(i as u32, ((i + 1) % n) as u32)))
        .count()
}

/// Winding uniformity: every non-degenerate triangle carries the same
/// orientation sign. Returns Some(sign) or None on mixed winding.
fn winding_sign(all: &[[f64; 2]], tris: &[[u32; 3]]) -> Option<f64> {
    let mut sign = 0.0f64;
    for t in tris {
        let o = orient2d(
            all[t[0] as usize],
            all[t[1] as usize],
            all[t[2] as usize],
        );
        if o == 0.0 {
            continue;
        }
        if sign == 0.0 {
            sign = o.signum();
        } else if o.signum() != sign {
            return None;
        }
    }
    Some(sign)
}

fn replay_case(
    poly: &str,
    out: &str,
    expect_needles_off: usize,
    expect_interior_used_off: usize,
) {
    let (outer, holes, interior) = parse_poly(poly);
    let committed = parse_tris(out);
    assert!(!outer.is_empty() && !interior.is_empty(), "dump parse");
    let n_outer = outer.len();
    let mut all: Vec<[f64; 2]> = outer.clone();
    all.extend_from_slice(&interior);

    // ── NEGATIVE CONTROL: default OFF == committed output, bit-exact.
    let off = triangulate_polygon_cdt(&outer, &holes, &interior);
    assert_eq!(
        off.len(),
        committed.len(),
        "OFF replay must return the committed tri count"
    );
    for (i, (a, b)) in off.iter().zip(committed.iter()).enumerate() {
        assert_eq!(a, b, "OFF replay tri {} differs from committed", i);
    }
    assert_eq!(
        needle_census(&all, &off, 0.4),
        expect_needles_off,
        "OFF needle census"
    );
    let ring_off = ring_edges_present(&outer, &off);
    let used_off: HashSet<u32> = off.iter().flat_map(|t| t.iter().copied()).collect();
    let interior_used_off = (n_outer..all.len())
        .filter(|&i| used_off.contains(&(i as u32)))
        .count();
    assert_eq!(
        interior_used_off, expect_interior_used_off,
        "OFF interior usage (the measured s64 deadlock)"
    );

    // ── CARVE ALONE (measured intermediate, no gate): the 3-fan keeps
    // the long chords — subdivided needles still span the cliff
    // (509→668 on n37). The carve UNLOCKS the points; it is not the
    // fix by itself.
    std::env::set_var("DRAPPER_CDT_NEEDLE_CARVE", "1");
    let on = triangulate_polygon_cdt(&outer, &holes, &interior);
    let used_carve: HashSet<u32> = on.iter().flat_map(|t| t.iter().copied()).collect();
    let interior_used_carve = (n_outer..all.len())
        .filter(|&i| used_carve.contains(&(i as u32)))
        .count();

    // ── CARVE + POST-FLIP: the structural half — with the points
    // unlocked, adjacent fan children sit on OPPOSITE sides of the
    // long chords (convex quads), so Lawson replaces the wall→far
    // chord by a row-to-row edge.
    std::env::set_var("DRAPPER_CDT_POST_FLIP", "1");
    let onf = triangulate_polygon_cdt(&outer, &holes, &interior);
    // Determinism ×2 under the same env.
    let onf2 = triangulate_polygon_cdt(&outer, &holes, &interior);
    std::env::remove_var("DRAPPER_CDT_POST_FLIP");
    std::env::remove_var("DRAPPER_CDT_NEEDLE_CARVE");
    assert_eq!(
        onf, onf2,
        "carve+flip must be deterministic (bit-identical ×2)"
    );
    assert!(!onf.is_empty(), "carve+flip must produce a triangulation");

    // Full-width needle census collapses to ZERO.
    let needles_on = needle_census(&all, &onf, 0.4);
    assert_eq!(
        needles_on, 0,
        "carve+flip must collapse the full-width needle census"
    );
    // The dropped lattice mass is used (carve leg already unlocks it;
    // the flip preserves every vertex).
    let used_onf: HashSet<u32> = onf.iter().flat_map(|t| t.iter().copied()).collect();
    let interior_used_onf = (n_outer..all.len())
        .filter(|&i| used_onf.contains(&(i as u32)))
        .count();
    assert_eq!(
        interior_used_onf, interior_used_carve,
        "carve+flip must keep every vertex the carve leg inserted"
    );
    assert!(
        interior_used_onf > interior_used_off,
        "carve+flip must use the dropped lattice mass: {} > {}",
        interior_used_onf,
        interior_used_off
    );
    // Ring census: not worse than the OFF line (the dump itself
    // carries one uncovered near-duplicate pair).
    let ring_on = ring_edges_present(&outer, &onf);
    assert!(
        ring_on >= ring_off,
        "carve+flip ring census {} must not regress OFF {}",
        ring_on,
        ring_off
    );
    // Winding stays uniform (the s64 disable reason — re-measured
    // here on the real f44 fan).
    assert!(
        winding_sign(&all, &onf).is_some(),
        "carve+flip winding must stay uniform"
    );
    // Area preserved (sum of signed areas, same magnitude within 0.5%).
    let area = |tris: &[[u32; 3]]| -> f64 {
        tris.iter()
            .map(|t| {
                0.5
                    * orient2d(
                        all[t[0] as usize],
                        all[t[1] as usize],
                        all[t[2] as usize],
                    )
            })
            .sum()
    };
    let (a_off, a_on) = (area(&off).abs(), area(&onf).abs());
    assert!(
        a_off > 0.0 && (a_on - a_off).abs() / a_off < 0.005,
        "carve+flip area {:.6} must preserve OFF {:.6}",
        a_on,
        a_off
    );
}

/// f44 attempt n37 (ring 620 → 690, 1041 → 976 tris, the rescue that
/// shipped): OFF keeps 509 full-width needles with only 144/434
/// interior points used (290 dropped by the guards); carve fires 345,
/// carve+flip collapses the census to 0 with 428 used.
#[test]
fn s169_f44_carve_replay_n37() {
    let _g = S169_ENV_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    replay_case(
        include_str!("../../../forensics/s168/cdtpoly_f44/brep27977_f44_Torus_n37.txt"),
        include_str!("../../../forensics/s168/cdtpoly_f44/brep27977_f44_Torus_n37_out.txt"),
        509,
        144,
    );
}

/// f44 attempt n51 (the retry leg's finer discretization: 720-gon,
/// 623 interior): OFF keeps 583 needles with 208/623 used (415
/// dropped) — the deadlock is discretization-invariant.
#[test]
fn s169_f44_carve_replay_n51() {
    let _g = S169_ENV_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    replay_case(
        include_str!("../../../forensics/s168/cdtpoly_f44/brep27977_f44_Torus_n51.txt"),
        include_str!("../../../forensics/s168/cdtpoly_f44/brep27977_f44_Torus_n51_out.txt"),
        583,
        208,
    );
}
