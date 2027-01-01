// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 KernelDev
//! Session-175 regression tests — the v2 CONSUMER-AWARE span budget
//! (`DRAPPER_EDGE_SPAN_BUDGET=2`, opt-in; unset/0 = OFF = bit-exact
//! legacy; `1` = the s174 v1, unchanged).
//!
//! v1 (s174) capped partial circle arcs by their own chord-tol span-need
//! with NO floor and was refuted corpus-wide (REAL 42→167): every
//! refutation cap sat BELOW the corpus-validated hint floor 32 — BOOT
//! fillet bands folded at n=5/6, brick fillet walls hit the <3-point
//! `split_boundary_into_rings` guard and leaked 44% boundary through
//! the analytic fallback, the #31361 wire-torus lost strip detection at
//! n=3, and the s162-frozen razor #10211 blade died at n=2-11 vs
//! legacy 32.
//!
//! v2 keeps the budget but makes the structural contracts explicit
//! (all measured, forensics/s175 consumer map):
//!   cap = max(own span-need, 32, tube-component sync-max)
//! with full circles exempt and full-circle-containing components
//! exempt (sync trumps reduction: a capped partial partner would
//! desync `use_cached_top`'s count check → analytic top row → leak).
//! v2 therefore only removes the axis-max inflation ABOVE the hint
//! floor (the measured s168 root cause: the Spit f44 wall arcs at
//! 36/48 vs need ≤24, the micro-joint #23971 at 56/76 vs need 2).
//!
//! Corpus verdict under v2 (this session): razor #10211 2 REAL/inst
//! preserved (20 pairs, legacy-identical), Vulcan REAL 10=OFF (v1: 40),
//! #10203 0 real, #31361 wire-torus 0 real (v1: 19), Spit #27977
//! 25→18 (partial witness; v1's 25→7 is locked behind sub-32 caps the
//! corpus refuted — the sub-32 territory needs consumer-side interior
//! refinement, not edge-cache capping).

use draper_geometry::{Curve3d, Point3d, Surface};
use draper_mesh::EdgeDiscretizationCache;
use draper_topology::Edge;

/// Serializes env-var mutation (cargo test runs threads in-process).
static S175_ENV_LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());

/// The measured Spit pass-1 chord tolerance (s174 calibration).
const SPIT_PASS1_TOL: f64 = 9.34e-3;

fn bbox_cache() -> EdgeDiscretizationCache {
    let min = Point3d::new(-10.0, -10.0, -10.0);
    let max = Point3d::new(10.0, 10.0, 10.0);
    let mut cache = EdgeDiscretizationCache::with_adaptive_tolerance(&min, &max, 256);
    cache.set_chord_tolerance_override(Some(SPIT_PASS1_TOL));
    cache
}

/// A circle-family edge: radius `r`, angular span `span` (rad), on the
/// z-axis at height `z` (matching circles share the AxisKey).
fn circle_edge(id: i64, r: f64, span: f64, z: f64) -> Edge {
    let circle = draper_geometry::Circle {
        center: Point3d::new(0.0, 0.0, z),
        normal: draper_geometry::Direction3d::Z,
        radius: r,
        x_axis: draper_geometry::Direction3d::X,
    };
    let mut edge = Edge::new(Curve3d::Circle(circle), (0.0, span));
    edge.step_entity_id = Some(id);
    edge
}

fn n_of(cache: &mut EdgeDiscretizationCache, edge: &Edge, hint: usize) -> usize {
    let id = edge.step_entity_id.unwrap();
    let (pts, _) = cache.discretize_step_edge(id, edge, hint);
    pts.len()
}

/// The measured micro-joint #23971 shape (r=5.6766, span=1.304e-3):
/// OFF legacy n=56 (span-blind full-circle formula); v1 → 2 (s174);
/// v2 → max(need 2, floor 32) = 32 — the inflation above the hint floor
/// is removed, the floor itself is NOT crossed. Without the v2
/// pre-compute (empty caps map: builder/native/local-cache paths) the
/// env is a NO-OP.
#[test]
fn s175_micro_joint_v2_cap_math() {
    let _g = S175_ENV_LOCK.lock().unwrap();
    let hint = 32;
    let edge = circle_edge(239_171, 5.6766, 1.304e-3, 0.0);

    // OFF: measured legacy n = 56
    std::env::remove_var("DRAPPER_EDGE_SPAN_BUDGET");
    let mut cache_off = bbox_cache();
    assert_eq!(n_of(&mut cache_off, &edge, hint), 56, "legacy (s174 pin)");

    // v1: unchanged, still the pure span cap (s174 instrument kept)
    std::env::set_var("DRAPPER_EDGE_SPAN_BUDGET", "1");
    let mut cache_v1 = bbox_cache();
    assert_eq!(n_of(&mut cache_v1, &edge, hint), 2, "v1 cap (s174 pin)");

    // v2 WITHOUT the pre-compute: empty caps map = no-op
    std::env::set_var("DRAPPER_EDGE_SPAN_BUDGET", "2");
    let mut cache_v2_bare = bbox_cache();
    assert_eq!(n_of(&mut cache_v2_bare, &edge, hint), 56, "v2 no-op without caps");

    // v2 WITH the pre-compute (a lone plane face carries the arc):
    // singleton cap = max(need 2, 32) = 32
    std::env::set_var("DRAPPER_EDGE_SPAN_BUDGET", "2");
    let mut cache_v2 = bbox_cache();
    let plane = Surface::Plane(draper_geometry::Plane::xy());
    let owned = vec![edge.clone()];
    cache_v2.pre_compute_span_budget_v2(vec![(&plane, &owned[..])]);
    assert_eq!(
        n_of(&mut cache_v2, &edge, hint),
        32,
        "v2: floor 32 dominates the micro-joint's need of 2"
    );
    std::env::remove_var("DRAPPER_EDGE_SPAN_BUDGET");
}

/// The measured razor/brick class (brick fillet r=0.002451, span π,
/// tol 4.9022e-3 ≥ 2r — v1 capped it to 2 and the wall fell through
/// the <3-point ring guard): v2 is BIT-IDENTICAL to OFF — the cap
/// equals the legacy hint floor, the class never moves.
#[test]
fn s175_brick_fillet_class_bit_exact_noop() {
    let _g = S175_ENV_LOCK.lock().unwrap();
    let hint = 32;
    let edge = circle_edge(303_001, 0.002451, std::f64::consts::PI, 0.0);
    let plane = Surface::Plane(draper_geometry::Plane::xy());

    std::env::remove_var("DRAPPER_EDGE_SPAN_BUDGET");
    let mut cache_off = bbox_cache();
    let (pts_off, _) = cache_off.discretize_step_edge(303_001, &edge, hint);

    std::env::set_var("DRAPPER_EDGE_SPAN_BUDGET", "2");
    let mut cache_v2 = bbox_cache();
    let owned = vec![edge.clone()];
    cache_v2.pre_compute_span_budget_v2(vec![(&plane, &owned[..])]);
    let (pts_v2, _) = cache_v2.discretize_step_edge(303_002, &edge, hint);
    std::env::remove_var("DRAPPER_EDGE_SPAN_BUDGET");

    assert_eq!(pts_off.len(), pts_v2.len(), "brick class: same n under v2");
    assert!(pts_v2.len() >= 32, "never below the corpus-validated floor");
    for (a, b) in pts_off.iter().zip(pts_v2.iter()) {
        assert_eq!(a.x.to_bits(), b.x.to_bits());
        assert_eq!(a.y.to_bits(), b.y.to_bits());
        assert_eq!(a.z.to_bits(), b.z.to_bits());
    }
}

/// Tube-component SYNC: two co-facial same-axis partial arcs on a
/// Cylinder face (the C5 linking rule — `split_boundary_into_rings` +
/// `use_cached_top` consumers) whose span-needs EXCEED the floor and
/// differ (r=5 need 36 vs r=2.25 need 24 at the measured tolerance).
/// Both must share the component max (36) under v2 — without the sync
/// the r=2.25 ring would cap to 24, desync the count check, and leak
/// through the analytic top-row fallback (the v1 desync class).
#[test]
fn s175_tube_component_sync() {
    let _g = S175_ENV_LOCK.lock().unwrap();
    let hint = 32;
    let big_arc = circle_edge(400_001, 5.0, 4.19, 0.0); // need 36
    let small_arc = circle_edge(400_002, 2.25, 4.19, 5.0); // need 25
    let cyl = Surface::Cylinder(draper_geometry::CylinderSurface::new_z(5.0));

    // Sanity: the needs straddle the floor differently (else the test
    // pins nothing).
    std::env::set_var("DRAPPER_EDGE_SPAN_BUDGET", "1");
    let mut cache_v1 = bbox_cache();
    let n_big_v1 = n_of(&mut cache_v1, &big_arc, hint);
    let n_small_v1 = n_of(&mut cache_v1, &small_arc, hint);
    std::env::remove_var("DRAPPER_EDGE_SPAN_BUDGET");
    assert_eq!(n_big_v1, 36, "v1 need of the r=5 arc (calibration)");
    assert_eq!(n_small_v1, 24, "v1 need of the r=2.25 arc (calibration)");

    // OFF with the axis pre-compute: both rings at the axis max (52) —
    // the legacy sync the corpus was validated at.
    let mut cache_off = bbox_cache();
    cache_off.pre_compute_circle_axis_n([&big_arc, &small_arc]);
    assert_eq!(n_of(&mut cache_off, &big_arc, hint), 52, "axis-max legacy");
    assert_eq!(n_of(&mut cache_off, &small_arc, hint), 52, "axis-max legacy");

    // v2: both capped to the component max-need — SYNCED at 36.
    std::env::set_var("DRAPPER_EDGE_SPAN_BUDGET", "2");
    let mut cache_v2 = bbox_cache();
    cache_v2.pre_compute_circle_axis_n([&big_arc, &small_arc]);
    let owned = vec![big_arc.clone(), small_arc.clone()];
    cache_v2.pre_compute_span_budget_v2(vec![(&cyl, &owned[..])]);
    let n_big = n_of(&mut cache_v2, &big_arc, hint);
    let n_small = n_of(&mut cache_v2, &small_arc, hint);
    std::env::remove_var("DRAPPER_EDGE_SPAN_BUDGET");
    assert_eq!(n_big, 36, "r=5 arc: own need = component max");
    assert_eq!(n_small, 36, "r=2.25 arc: synced UP to the component max");
    assert_eq!(n_big, n_small, "ring-count sync contract (use_cached_top)");
}

/// A tube component containing a FULL circle gets NO caps at all
/// (rule 4: sync trumps reduction): the full member keeps its legacy
/// ring-contract n; capping only the partial partner would desync the
/// count check and leak.
#[test]
fn s175_full_circle_component_exempt() {
    let _g = S175_ENV_LOCK.lock().unwrap();
    let hint = 32;
    let full = circle_edge(410_001, 5.0, 2.0 * std::f64::consts::PI, 0.0);
    let partial = circle_edge(410_002, 2.25, 4.19, 5.0);
    let cyl = Surface::Cylinder(draper_geometry::CylinderSurface::new_z(5.0));

    std::env::remove_var("DRAPPER_EDGE_SPAN_BUDGET");
    let mut cache_off = bbox_cache();
    cache_off.pre_compute_circle_axis_n([&full, &partial]);
    let n_full_off = n_of(&mut cache_off, &full, hint);
    let n_partial_off = n_of(&mut cache_off, &partial, hint);
    assert_eq!(n_full_off, n_partial_off, "legacy axis sync");

    std::env::set_var("DRAPPER_EDGE_SPAN_BUDGET", "2");
    let mut cache_v2 = bbox_cache();
    cache_v2.pre_compute_circle_axis_n([&full, &partial]);
    let owned = vec![full.clone(), partial.clone()];
    cache_v2.pre_compute_span_budget_v2(vec![(&cyl, &owned[..])]);
    let n_full = n_of(&mut cache_v2, &full, hint);
    let n_partial = n_of(&mut cache_v2, &partial, hint);
    std::env::remove_var("DRAPPER_EDGE_SPAN_BUDGET");
    assert_eq!(n_full, n_full_off, "full circle exempt under v2");
    assert_eq!(
        n_partial, n_partial_off,
        "full-circle-containing component: partial partner uncapped (sync trumps reduction)"
    );
}

/// Full circles are exempt under v2 as under v1/off (ring contracts are
/// span-blind BY DESIGN — the cone desync R=30.36/35.22 class).
#[test]
fn s175_full_circle_alone_exempt() {
    let _g = S175_ENV_LOCK.lock().unwrap();
    let hint = 32;
    let two_pi = 2.0 * std::f64::consts::PI;
    let plane = Surface::Plane(draper_geometry::Plane::xy());

    for (id, span) in [(420_001, two_pi), (420_002, two_pi - 1e-6)] {
        let edge = circle_edge(id, 5.0, span, 0.0);
        std::env::remove_var("DRAPPER_EDGE_SPAN_BUDGET");
        let mut cache_off = bbox_cache();
        let n_off = n_of(&mut cache_off, &edge, hint);
        std::env::set_var("DRAPPER_EDGE_SPAN_BUDGET", "2");
        let mut cache_v2 = bbox_cache();
        let owned = vec![edge.clone()];
        cache_v2.pre_compute_span_budget_v2(vec![(&plane, &owned[..])]);
        let n_v2 = n_of(&mut cache_v2, &edge, hint);
        std::env::remove_var("DRAPPER_EDGE_SPAN_BUDGET");
        assert_eq!(n_v2, n_off, "full circle (span={span}) exempt under v2");
    }
}

/// Kill-switch semantics: unset and ="0" are the SAME legacy leg,
/// bit-identical point-for-point (the contract every default-OFF switch
/// ships with).
#[test]
fn s175_default_off_bit_exact() {
    let _g = S175_ENV_LOCK.lock().unwrap();
    let hint = 32;
    let edge = circle_edge(430_001, 2.25, 0.6, 0.0);

    std::env::remove_var("DRAPPER_EDGE_SPAN_BUDGET");
    let mut cache_unset = bbox_cache();
    let (pts_unset, _) = cache_unset.discretize_step_edge(430_001, &edge, hint);

    std::env::set_var("DRAPPER_EDGE_SPAN_BUDGET", "0");
    let mut cache_zero = bbox_cache();
    let (pts_zero, _) = cache_zero.discretize_step_edge(430_002, &edge, hint);
    std::env::remove_var("DRAPPER_EDGE_SPAN_BUDGET");

    assert_eq!(pts_unset.len(), pts_zero.len());
    for (a, b) in pts_unset.iter().zip(pts_zero.iter()) {
        assert_eq!(a.x.to_bits(), b.x.to_bits());
        assert_eq!(a.y.to_bits(), b.y.to_bits());
        assert_eq!(a.z.to_bits(), b.z.to_bits());
    }
}

/// v2 determinism: two independent caches + pre-computes under the
/// budget produce bit-identical discretizations (index-ordered
/// component maxima — never HashMap iteration).
#[test]
fn s175_v2_deterministic() {
    let _g = S175_ENV_LOCK.lock().unwrap();
    let hint = 32;
    let a1 = circle_edge(440_001, 5.0, 4.19, 0.0);
    let a2 = circle_edge(440_002, 2.25, 4.19, 5.0);
    let a3 = circle_edge(440_003, 5.6766, 1.304e-3, 9.0);
    let cyl = Surface::Cylinder(draper_geometry::CylinderSurface::new_z(5.0));
    let plane = Surface::Plane(draper_geometry::Plane::xy());

    std::env::set_var("DRAPPER_EDGE_SPAN_BUDGET", "2");
    let mut c1 = bbox_cache();
    c1.pre_compute_circle_axis_n([&a1, &a2, &a3]);
    let tube = vec![a1.clone(), a2.clone()];
    let lone = vec![a3.clone()];
    c1.pre_compute_span_budget_v2(vec![(&cyl, &tube[..]), (&plane, &lone[..])]);
    let (p1a, _) = c1.discretize_step_edge(440_001, &a1, hint);
    let (p1b, _) = c1.discretize_step_edge(440_002, &a2, hint);
    let (p1c, _) = c1.discretize_step_edge(440_003, &a3, hint);

    let mut c2 = bbox_cache();
    c2.pre_compute_circle_axis_n([&a1, &a2, &a3]);
    let tube = vec![a1.clone(), a2.clone()];
    let lone = vec![a3.clone()];
    c2.pre_compute_span_budget_v2(vec![(&cyl, &tube[..]), (&plane, &lone[..])]);
    let (p2a, _) = c2.discretize_step_edge(441_001, &a1, hint);
    let (p2b, _) = c2.discretize_step_edge(441_002, &a2, hint);
    let (p2c, _) = c2.discretize_step_edge(441_003, &a3, hint);
    std::env::remove_var("DRAPPER_EDGE_SPAN_BUDGET");

    for (xs, ys) in [(p1a, p2a), (p1b, p2b), (p1c, p2c)] {
        assert_eq!(xs.len(), ys.len());
        for (a, b) in xs.iter().zip(ys.iter()) {
            assert_eq!(a.x.to_bits(), b.x.to_bits());
            assert_eq!(a.y.to_bits(), b.y.to_bits());
            assert_eq!(a.z.to_bits(), b.z.to_bits());
        }
    }
}

/// The builder-solids grid class is a NO-OP under v2: the native path
/// never registers caps (the pre-compute is STEP-converter-only), so
/// the ON mesh must be BIT-IDENTICAL to the OFF mesh.
#[test]
fn s175_builder_solids_v2_noop() {
    let _g = S175_ENV_LOCK.lock().unwrap();
    use draper_mesh::{TriangulationParams, triangulate_solid};
    use draper_topology::ShapeBuilder;

    let params = TriangulationParams::for_lod(1.0);
    let solids: Vec<(&str, draper_topology::Solid)> = vec![
        ("cylinder", ShapeBuilder::make_cylinder(5.0, 10.0)),
        ("sphere", ShapeBuilder::make_sphere(5.0)),
        ("torus", ShapeBuilder::make_torus(5.0, 1.0)),
    ];

    for (name, solid) in solids {
        std::env::remove_var("DRAPPER_EDGE_SPAN_BUDGET");
        let mesh_off = triangulate_solid(&solid, &params);
        std::env::set_var("DRAPPER_EDGE_SPAN_BUDGET", "2");
        let mesh_on = triangulate_solid(&solid, &params);
        std::env::remove_var("DRAPPER_EDGE_SPAN_BUDGET");

        assert_eq!(
            mesh_off.vertex_count(),
            mesh_on.vertex_count(),
            "{name}: vertex count moved under v2"
        );
        assert_eq!(
            mesh_off.triangle_count(),
            mesh_on.triangle_count(),
            "{name}: triangle count moved under v2"
        );
        let (v_off, v_on) = (&mesh_off.vertices, &mesh_on.vertices);
        for (a, b) in v_off.iter().zip(v_on.iter()) {
            assert_eq!(a.x.to_bits(), b.x.to_bits(), "{name}: vertex drift");
            assert_eq!(a.y.to_bits(), b.y.to_bits(), "{name}: vertex drift");
            assert_eq!(a.z.to_bits(), b.z.to_bits(), "{name}: vertex drift");
        }
    }
}
