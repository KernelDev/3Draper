// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 KernelDev
//! Session-174 regression tests — the edge-cache SPAN BUDGET
//! (`DRAPPER_EDGE_SPAN_BUDGET`, opt-in; unset/0 = OFF = bit-exact legacy).
//!
//! The s168 density cliff (Spit #27977 f44: ~473 wall boundary points
//! against 4 on the far side) was attributed in s174 to the SPAN-BLIND
//! n resolution in `adaptive_discretize`'s circle branch: every source
//! (axis pre-compute max, hint floor, full-circle tolerance formula)
//! ignores the arc's own angular span — a 1.3e-3-rad micro-joint
//! inherits the n of the biggest circle on its axis (measured: n=76,
//! ~1000× its chord-tol need). The budget caps n by the arc's OWN span
//! at the same chord tolerance (n_span = ceil(span/δ) + 1,
//! δ = 2·acos(1 − tol/r)).
//!
//! MEASURED s174 CORPUS VERDICT (the switch ships default-OFF and is
//! NOT a flip candidate): the cap wins the 15-session #27977 needle
//! class (25 → 7 REAL — the first INPUT-level mechanism to move it)
//! but REFUTES corpus-wide: grid consumers (tube rings, fillet arcs,
//! brick hole rims, the #31361 wire-torus r=0.062 rims 32→3) depend on
//! the span-blind density — corpus REAL 42 → 167, bricks to BAD/leaky,
//! and the s162-frozen razor anchor #10211 (2 REAL/inst) DESTROYED.
//! The consumer split (CDT chain vs analytic grid) is not knowable at
//! edge-cache level — the s175 remainder is consumer-aware rim
//! refinement in the grid paths.
//!
//! These tests pin: (1) the cap math on the measured witness numbers,
//! (2) the full-circle exemption, (3) the span-blind axis-max
//! inheritance (the legacy mechanism, kept OFF), (4) unset/0 kill-switch
//! bit-exactness, (5) ON determinism, (6) the builder-solids grid class
//! as a NO-OP (all rims are full circles there — the corpus-refutation
//! encoded as a unit contract).

use draper_geometry::{Curve3d, Point3d};
use draper_mesh::EdgeDiscretizationCache;
use draper_topology::{Edge, ShapeBuilder};

/// Serializes env-var mutation (cargo test runs threads in-process).
static S174_ENV_LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());

/// The measured Spit pass-1 chord tolerance (derived from the measured
/// axis values: r=2.25 → n=36 ⇒ tol ≈ 9.34e-3; r=5.6766 → n=56 ⇒ same).
const SPIT_PASS1_TOL: f64 = 9.34e-3;

fn bbox_cache() -> EdgeDiscretizationCache {
    // Bounding box mirrors the production BREP scale (the s160 lesson:
    // a toy box drives the adaptive tolerance to ~1e-7 and the cap
    // math degenerates). The chord override pins the measured value.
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

/// The measured micro-joint #23971 shape: r=5.6766, span=1.304e-3 rad
/// (chord 7.4e-3) — the densest point of the f44 wall.
///
/// OFF: the full-circle tolerance formula gives n=56 (span-blind — the
/// formula prices the WHOLE circle, the arc gets it all). This is the
/// measured pass-1 value, reproduced to the digit.
/// ON: n_span = ceil(1.304e-3/0.11474)+1 = 2 — the arc's own need.
#[test]
fn s174_micro_joint_cap_math() {
    let _g = S174_ENV_LOCK.lock().unwrap();
    let hint = 32; // Circle at LOD 1.0 (edge_sample_count_lod)

    let edge = circle_edge(239_171, 5.6766, 1.304e-3, 0.0);

    // OFF (env unset): measured legacy n = 56
    std::env::remove_var("DRAPPER_EDGE_SPAN_BUDGET");
    let mut cache_off = bbox_cache();
    let n_off = n_of(&mut cache_off, &edge, hint);
    assert_eq!(n_off, 56, "legacy full-circle formula on r=5.6766: measured 56");

    // ON: capped to the arc's own span need
    std::env::set_var("DRAPPER_EDGE_SPAN_BUDGET", "1");
    let mut cache_on = bbox_cache();
    let n_on = n_of(&mut cache_on, &edge, hint);
    std::env::remove_var("DRAPPER_EDGE_SPAN_BUDGET");
    assert_eq!(n_on, 2, "micro-joint span need: 2 (endpoints)");

    // Endpoints preserved bit-exactly (the chain weld contract):
    // a capped chain segment keeps its connection to its neighbours.
    let mut cache2 = bbox_cache();
    let (pts_off, _) = cache2.discretize_step_edge(239_171, &edge, hint);
    std::env::set_var("DRAPPER_EDGE_SPAN_BUDGET", "1");
    let mut cache3 = bbox_cache();
    let (pts_on, _) = cache3.discretize_step_edge(239_172, &edge, hint);
    std::env::remove_var("DRAPPER_EDGE_SPAN_BUDGET");
    assert_eq!(pts_on[0].x.to_bits(), pts_off[0].x.to_bits());
    assert_eq!(pts_on[0].y.to_bits(), pts_off[0].y.to_bits());
    assert_eq!(pts_on[0].z.to_bits(), pts_off[0].z.to_bits());
    let (lo, hi) = (pts_on.len() - 1, pts_off.len() - 1);
    assert_eq!(pts_on[lo].x.to_bits(), pts_off[hi].x.to_bits());
    assert_eq!(pts_on[lo].y.to_bits(), pts_off[hi].y.to_bits());
    assert_eq!(pts_on[lo].z.to_bits(), pts_off[hi].z.to_bits());
}

/// The measured r=2.25 wall-arc shape (step #23854): span=0.1277 rad
/// (chord 0.287). OFF: n=36 (measured). ON: 2.
#[test]
fn s174_wall_arc_cap_math() {
    let _g = S174_ENV_LOCK.lock().unwrap();
    let hint = 32;

    let edge = circle_edge(238_541, 2.25, 0.127_684_1, 0.0);

    std::env::remove_var("DRAPPER_EDGE_SPAN_BUDGET");
    let mut cache_off = bbox_cache();
    assert_eq!(n_of(&mut cache_off, &edge, hint), 36, "measured pass-1 axis/tol value");

    std::env::set_var("DRAPPER_EDGE_SPAN_BUDGET", "1");
    let mut cache_on = bbox_cache();
    let n_on = n_of(&mut cache_on, &edge, hint);
    std::env::remove_var("DRAPPER_EDGE_SPAN_BUDGET");
    assert_eq!(n_on, 2, "0.128-rad arc at tol 9.34e-3 on r=2.25 needs 2");
}

/// Full circles are EXEMPT: the axis/group ring-alignment contracts
/// (equal n AND equal angular positions for welding rings of different
/// radii) are span-blind by design — a per-radius span cap would desync
/// a cone's R=30.36 bottom + R=35.22 top rings.
#[test]
fn s174_full_circle_exempt() {
    let _g = S174_ENV_LOCK.lock().unwrap();
    let hint = 32;
    let two_pi = 2.0 * std::f64::consts::PI;

    // A full circle and a near-full circle (seam epsilon below 2π).
    for (id, span) in [(500_001, two_pi), (500_002, two_pi - 1e-6)] {
        let edge = circle_edge(id, 5.0, span, 0.0);
        std::env::remove_var("DRAPPER_EDGE_SPAN_BUDGET");
        let mut cache_off = bbox_cache();
        let n_off = n_of(&mut cache_off, &edge, hint);
        std::env::set_var("DRAPPER_EDGE_SPAN_BUDGET", "1");
        let mut cache_on = bbox_cache();
        let n_on = n_of(&mut cache_on, &edge, hint);
        std::env::remove_var("DRAPPER_EDGE_SPAN_BUDGET");
        assert_eq!(
            n_on, n_off,
            "full-circle rims must keep the legacy n under the budget (span={span})"
        );
        assert!(n_off >= 8, "sanity: full circles keep the [8,..] floor");
    }
}

/// The span-blind AXIS-MAX inheritance — the measured s174 mechanism
/// (ALL 514 Spit circles resolve via 'A'): a micro-arc inherits the n
/// of the BIGGEST circle on its axis line. OFF: the 1.3e-3-rad arc gets
/// the r=50 circle's n (164 — ~80× its own need). ON: capped to 2.
#[test]
fn s174_axis_max_inheritance_and_cap() {
    let _g = S174_ENV_LOCK.lock().unwrap();
    let hint = 32;

    let big = circle_edge(600_001, 50.0, 2.0 * std::f64::consts::PI, 0.0);
    let micro = circle_edge(600_002, 5.6766, 1.304e-3, 5.0); // same axis line (z)

    std::env::remove_var("DRAPPER_EDGE_SPAN_BUDGET");
    let mut cache_off = bbox_cache();
    cache_off.pre_compute_circle_axis_n([&big, &micro]);
    let n_big = n_of(&mut cache_off, &big, hint);
    let n_micro_off = n_of(&mut cache_off, &micro, hint);
    assert_eq!(n_micro_off, n_big, "span-blind axis max: the micro-arc inherits the r=50 n");
    assert_eq!(n_big, 164, "compute_circle_n(50, 9.34e-3, 256) = 164 (mult-of-4 round-up)");

    std::env::set_var("DRAPPER_EDGE_SPAN_BUDGET", "1");
    let mut cache_on = bbox_cache();
    cache_on.pre_compute_circle_axis_n([&big, &micro]);
    let n_big_on = n_of(&mut cache_on, &big, hint);
    let n_micro_on = n_of(&mut cache_on, &micro, hint);
    std::env::remove_var("DRAPPER_EDGE_SPAN_BUDGET");
    assert_eq!(n_big_on, 164, "the full big circle is exempt");
    assert_eq!(n_micro_on, 2, "the micro-arc is capped to its own span need");
}

/// Kill-switch semantics: unset and ="0" are the SAME legacy leg,
/// bit-identical point-for-point. The s173 leg contract for every
/// default-OFF switch.
#[test]
fn s174_default_off_bit_exact() {
    let _g = S174_ENV_LOCK.lock().unwrap();
    let hint = 32;
    let edge = circle_edge(700_001, 2.25, 0.6, 0.0);

    std::env::remove_var("DRAPPER_EDGE_SPAN_BUDGET");
    let mut cache_unset = bbox_cache();
    let (pts_unset, _) = cache_unset.discretize_step_edge(700_001, &edge, hint);

    std::env::set_var("DRAPPER_EDGE_SPAN_BUDGET", "0");
    let mut cache_zero = bbox_cache();
    let (pts_zero, _) = cache_zero.discretize_step_edge(700_002, &edge, hint);
    std::env::remove_var("DRAPPER_EDGE_SPAN_BUDGET");

    assert_eq!(pts_unset.len(), pts_zero.len());
    for (a, b) in pts_unset.iter().zip(pts_zero.iter()) {
        assert_eq!(a.x.to_bits(), b.x.to_bits());
        assert_eq!(a.y.to_bits(), b.y.to_bits());
        assert_eq!(a.z.to_bits(), b.z.to_bits());
    }
}

/// ON determinism: two independent caches under the budget produce
/// bit-identical discretizations (the env read is stateless).
#[test]
fn s174_budget_on_deterministic() {
    let _g = S174_ENV_LOCK.lock().unwrap();
    let hint = 32;
    let edge = circle_edge(800_001, 2.25, 0.6, 0.0);

    std::env::set_var("DRAPPER_EDGE_SPAN_BUDGET", "1");
    let mut c1 = bbox_cache();
    let (p1, _) = c1.discretize_step_edge(800_001, &edge, hint);
    let mut c2 = bbox_cache();
    let (p2, _) = c2.discretize_step_edge(800_002, &edge, hint);
    std::env::remove_var("DRAPPER_EDGE_SPAN_BUDGET");

    assert_eq!(p1.len(), p2.len());
    for (a, b) in p1.iter().zip(p2.iter()) {
        assert_eq!(a.x.to_bits(), b.x.to_bits());
        assert_eq!(a.y.to_bits(), b.y.to_bits());
        assert_eq!(a.z.to_bits(), b.z.to_bits());
    }
}

/// The grid-consumer builder solids are a NO-OP under the budget:
/// every circle rim of a cylinder/sphere/torus builder solid is a FULL
/// circle (exempt), so the ON mesh must be BIT-IDENTICAL to the OFF
/// mesh. This encodes the s174 corpus refutation as a unit contract:
/// the analytic grid paths must never see capped rims from THIS switch.
#[test]
fn s174_builder_solids_grid_noop() {
    let _g = S174_ENV_LOCK.lock().unwrap();
    use draper_mesh::{TriangulationParams, triangulate_solid};

    let params = TriangulationParams::for_lod(1.0);
    let solids: Vec<(&str, draper_topology::Solid)> = vec![
        ("cylinder", ShapeBuilder::make_cylinder(5.0, 10.0)),
        ("sphere", ShapeBuilder::make_sphere(5.0)),
        ("torus", ShapeBuilder::make_torus(5.0, 1.0)),
    ];

    for (name, solid) in solids {
        std::env::remove_var("DRAPPER_EDGE_SPAN_BUDGET");
        let mesh_off = triangulate_solid(&solid, &params);
        std::env::set_var("DRAPPER_EDGE_SPAN_BUDGET", "1");
        let mesh_on = triangulate_solid(&solid, &params);
        std::env::remove_var("DRAPPER_EDGE_SPAN_BUDGET");

        assert_eq!(
            mesh_off.vertex_count(),
            mesh_on.vertex_count(),
            "{name}: vertex count moved under the budget"
        );
        assert_eq!(
            mesh_off.triangle_count(),
            mesh_on.triangle_count(),
            "{name}: triangle count moved under the budget"
        );
        let (v_off, v_on) = (&mesh_off.vertices, &mesh_on.vertices);
        for (a, b) in v_off.iter().zip(v_on.iter()) {
            assert_eq!(a.x.to_bits(), b.x.to_bits(), "{name}: vertex drift");
            assert_eq!(a.y.to_bits(), b.y.to_bits(), "{name}: vertex drift");
            assert_eq!(a.z.to_bits(), b.z.to_bits(), "{name}: vertex drift");
        }
    }
}
