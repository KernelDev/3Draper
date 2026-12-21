//! s160 unit test: OPT-IN BAIT-TRIPLE decimation of edge-cache chains —
//! the converging-end wheel class of the razor seams (Vulcan #10211).
//!
//! The s95 spacing rule is blind to the class: a dense small-radius
//! chain (fixed-count B-spline sampler over-refining a short arc) has
//! every step ≥ vres yet every consecutive-triple ear thickness below
//! vres (thickness ≈ t(1)·k² over spans k — the sagitta of a
//! small-radius dense chain).  ANY emission over such a rim carries
//! flap bait; post-merge the bait ear + the planar partner's rim ear
//! form a >170° same-side pair and `remove_cross_face_fold_flaps`
//! eats it, orphaning the shared seam segment on BOTH sides.
//!
//! The s160 rule (opt-in DRAPPER_EDGE_BAIT_DECIM=1, default OFF =
//! bit-identical legacy — the corpus leg measured default-ON a
//! regression, see the edge_cache.rs pass header): iteratively drop
//! the middle of every consecutive triple whose ear thickness
//! (2·|cross|/shortest — the EXACT flap formula) is below vres·factor,
//! guarded by a chord-deviation budget ≤ min(vres·bait_dev, effective
//! chord tolerance).  Per cache entry → cross-face by construction.
//!
//! Production-polygon scale (the probe-measured razor ring): a
//! rational quadratic quarter-arc of R = 0.006 (the s157 razor sphere
//! class), 56 fixed-count samples (the s95 root-cause sampler), steps
//! ≈ 1.7e-4, triple thickness ≈ 4.9e-6 vs vres = 2e-4 — the EXACT
//! measured #10211 signature (thickness ≈ 5e-6 at k = 1, reaching
//! res_tol at spans of 7-9 steps).

use draper_geometry::{Curve3d, NurbsCurve, Point3d};
use draper_mesh::edge_cache::EdgeDiscretizationCache;
use draper_mesh::parametric_domain::set_vertex_resolution_tol;

/// Rational quadratic quarter-arc: from (R,0,0) to (0,R,0), degree 2,
/// weights [1, √2/2, 1], knots [0,0,0,1,1,1] — the textbook NURBS circle
/// segment.  point_at(0) = (R,0,0), point_at(1) = (0,R,0) bit-exact.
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
/// (remove_cross_face_fold_flaps' thickness_of / s158_count_rim_needles).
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
/// (the s87 CAST_ENV_LOCK lesson).
static BAIT_ENV_LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());

#[test]
fn s160_bait_decim_opt_in_cleans_razor_signature_chain() {
    let _g = BAIT_ENV_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    const R: f64 = 0.006;
    const VRES: f64 = 2.0e-4;
    let curve = quarter_arc(R);

    // ── DEFAULT leg (OFF): bit-identical legacy density ────────────
    // Bounding box mirrors the production BREP scale (the razor's
    // instance-local box is ~2-10 units — a toy box would drive the
    // chord tolerance to ~2e-7 and the min(vres, chord) drop budget
    // would forbid every drop: measured the hard way).
    let bbox_min = Point3d::new(-10.0, -10.0, -10.0);
    let bbox_max = Point3d::new(10.0, 10.0, 10.0);
    let mut cache_off =
        EdgeDiscretizationCache::with_adaptive_tolerance(&bbox_min, &bbox_max, 4096);
    let mut edge = draper_topology::Edge::new(curve.clone(), (0.0, 1.0));
    edge.step_entity_id = Some(910_001);
    set_vertex_resolution_tol(VRES);
    let (pts_off, _) = cache_off.discretize_step_edge(910_001, &edge, 56);
    let n_off = pts_off.len();
    assert!(n_off >= 20, "sampler+s95 must keep a dense arc (got {} pts)", n_off);
    let bait_off: usize = (1..n_off - 1)
        .filter(|&i| ear_thickness(&pts_off[i - 1], &pts_off[i], &pts_off[i + 1]) < VRES)
        .count();
    assert!(bait_off >= 10, "the razor signature must be bait-dense (got {} triples)", bait_off);

    // ── OPT-IN leg (ON): the pass must decimate to bait-free ───────
    std::env::set_var("DRAPPER_EDGE_BAIT_DECIM", "1");
    let mut cache_on =
        EdgeDiscretizationCache::with_adaptive_tolerance(&bbox_min, &bbox_max, 4096);
    let mut edge2 = draper_topology::Edge::new(curve.clone(), (0.0, 1.0));
    edge2.step_entity_id = Some(910_002);
    let (pts_on, _) = cache_on.discretize_step_edge(910_002, &edge2, 56);
    std::env::remove_var("DRAPPER_EDGE_BAIT_DECIM");
    let n_on = pts_on.len();

    // (1) decimated — substantially sparser, but a real arc remains
    //     (not collapsed to the 2 endpoints).
    assert!(
        n_on < n_off,
        "opt-in must decimate the bait-dense chain ({} -> {})",
        n_off,
        n_on
    );
    assert!(n_on >= 6, "the arc must keep resolving shape (got {} pts)", n_on);

    // (2) BAIT-FREE contract: every consecutive triple ≥ vres.
    for i in 1..n_on - 1 {
        let t = ear_thickness(&pts_on[i - 1], &pts_on[i], &pts_on[i + 1]);
        assert!(
            t >= VRES,
            "bait triple survived at i={} (thickness {:.2e} < {:.2e})",
            i,
            t,
            VRES
        );
    }

    // (3) ENDPOINTS preserved bit-exact (the cross-face junction
    //     contract: edges sharing the vertex emit identical ends).
    assert_eq!(pts_on[0].x.to_bits(), pts_off[0].x.to_bits());
    assert_eq!(pts_on[0].y.to_bits(), pts_off[0].y.to_bits());
    assert_eq!(pts_on[n_on - 1].x.to_bits(), pts_off[n_off - 1].x.to_bits());
    assert_eq!(pts_on[n_on - 1].y.to_bits(), pts_off[n_off - 1].y.to_bits());
    // ... and they are the true arc ends.
    assert!((pts_on[0].x - R).abs() < 1e-12 && pts_on[0].y.abs() < 1e-12);
    assert!(pts_on[n_on - 1].x.abs() < 1e-12 && (pts_on[n_on - 1].y - R).abs() < 1e-12);

    // (4) DEVIATION BUDGET: every ORIGINAL (default-leg) point lies
    //     within the budget of the decimated polyline — the drop never
    //     degrades the seam geometry beyond min(vres, chord tol).
    let chord_tol = cache_on.effective_chord_tolerance();
    let budget = VRES.min(chord_tol);
    for p in pts_off.iter() {
        let d = pts_on
            .windows(2)
            .map(|w| dev_from_chord(p, &w[0], &w[1]))
            .fold(f64::INFINITY, f64::min);
        assert!(
            d <= budget * 1.05 + 1e-15,
            "dropped point drifted beyond budget: d={:.3e} > {:.3e}",
            d,
            budget
        );
    }

    // (5) DETERMINISM: same entry construction → bit-identical chain.
    std::env::set_var("DRAPPER_EDGE_BAIT_DECIM", "1");
    let mut cache_rep =
        EdgeDiscretizationCache::with_adaptive_tolerance(&bbox_min, &bbox_max, 4096);
    let mut edge3 = draper_topology::Edge::new(curve.clone(), (0.0, 1.0));
    edge3.step_entity_id = Some(910_003);
    let (pts_rep, _) = cache_rep.discretize_step_edge(910_003, &edge3, 56);
    std::env::remove_var("DRAPPER_EDGE_BAIT_DECIM");
    assert_eq!(pts_rep.len(), pts_on.len());
    for (a, b) in pts_rep.iter().zip(pts_on.iter()) {
        assert_eq!(a.x.to_bits(), b.x.to_bits());
        assert_eq!(a.y.to_bits(), b.y.to_bits());
        assert_eq!(a.z.to_bits(), b.z.to_bits());
    }

    // (6) LARGE-RADIUS NO-OP: a chain without sub-tol triples is
    //     bit-identical under the opt-in (self-limiting rule).
    let big = quarter_arc(50.0);
    std::env::set_var("DRAPPER_EDGE_BAIT_DECIM", "1");
    let mut cache_big_on = EdgeDiscretizationCache::with_adaptive_tolerance(
        &Point3d::new(-50.0, -50.0, -1.0),
        &Point3d::new(50.0, 50.0, 1.0),
        4096,
    );
    let mut edge_big_on = draper_topology::Edge::new(big.clone(), (0.0, 1.0));
    edge_big_on.step_entity_id = Some(910_004);
    set_vertex_resolution_tol(VRES);
    let (pts_big_on, _) = cache_big_on.discretize_step_edge(910_004, &edge_big_on, 56);
    std::env::remove_var("DRAPPER_EDGE_BAIT_DECIM");
    let mut cache_big_off = EdgeDiscretizationCache::with_adaptive_tolerance(
        &Point3d::new(-50.0, -50.0, -1.0),
        &Point3d::new(50.0, 50.0, 1.0),
        4096,
    );
    let mut edge_big_off = draper_topology::Edge::new(big, (0.0, 1.0));
    edge_big_off.step_entity_id = Some(910_005);
    let (pts_big_off, _) = cache_big_off.discretize_step_edge(910_005, &edge_big_off, 56);
    assert_eq!(pts_big_on.len(), pts_big_off.len());
    for (a, b) in pts_big_on.iter().zip(pts_big_off.iter()) {
        assert_eq!(a.x.to_bits(), b.x.to_bits());
        assert_eq!(a.y.to_bits(), b.y.to_bits());
    }
}
