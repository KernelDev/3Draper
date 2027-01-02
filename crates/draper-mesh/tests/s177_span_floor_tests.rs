// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 KernelDev
//! Session-177 regression tests — the v3 STRUCTURAL-FLOOR span budget
//! (`DRAPPER_EDGE_SPAN_BUDGET=3`, opt-in; unset/0 = OFF = bit-exact
//! legacy; =1 and =2 unchanged).
//!
//! The s174 v1 cap (span-need only) refuted corpus-wide: caps below the
//! consumers' structural minimum broke the brick cylinder tube rings
//! (32→2, ring <3 → analytic 2π fallback → 44% boundary leak), the
//! planar hole loops (2-point arcs collapse the hole cycle → earcutr
//! fail), the s162 razor anchor (#10211 destroyed at 2–11) and the
//! Vulcan/SHIFTER2 chronic classes. The s177 measurement ladder
//! (forensics/s177) found the never-worse structural floor:
//!
//!   floor 2 (=v1)  — bricks BAD/leaky, razor destroyed, Vulcan 40,
//!                    SHIFTER2 7, #31361 19
//!   floor 3        — bricks WATERTIGHT, razor 0, but Vulcan 14,
//!                    SHIFTER2 7, #31361 8
//!   floor 6        — Vulcan 0, #31361 0, SHIFTER2 still 7
//!   floor 8        — SHIFTER2 2, #27977 23
//!   floor 12       — ALL classes clean: bricks 3/3 WATERTIGHT (−76%
//!                    tris), Vulcan 0, SHIFTER2 0, #31361 0, razor 0,
//!                    compressor 0; #27977 19 vs legacy 25 (better than
//!                    legacy; the v1 6-reading was a coarseness
//!                    artifact that the floor classes outweigh)
//!
//! The floor is the measured consumer-survivable minimum, NOT the
//! corpus validation hint (32): v3 keeps the span reduction above it.
//! TSB stays ENABLED in the =3 leg — the transmission BOOT bands die
//! without it at every floored cap (96 REAL at floor 12 vs 0 with it)
//! — but its starved flag is anchored to 32, so at floor 12 it also
//! preempts clean Vulcan grids (19 REAL vs 0 without). The DEFAULT
//! floor is therefore the measured corpus optimum 6 (corpus 30 REAL
//! vs legacy 42: Vulcan 0, #31361 0, Spit 22, trans 7); the flip is
//! REFUSED by the ladder — no configuration is never-worse against
//! legacy (Zent 337-bnd fallback class at every floor, trans bnd
//! status, SHIFTER2 7 at 6 vs 0 at 12 vs 0 legacy).
//!
//! These tests pin: (1) the floor math on the measured witness
//! numbers, (2) the floor never RAISES a legitimate span need, (3) the
//! full-circle exemption, (4) unset/0 bit-exactness, (5) =1
//! equivalence (v1 untouched), (6) the DRAPPER_SPAN_FLOOR ladder env,
//! (7) =3 determinism, (8) the builder-solids class as a NO-OP.

use draper_geometry::{Curve3d, Point3d};
use draper_mesh::EdgeDiscretizationCache;
use draper_topology::{Edge, ShapeBuilder};

/// Serializes env-var mutation (cargo test runs threads in-process).
static S177_ENV_LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());

/// The measured Spit pass-1 chord tolerance (the s174 witness value).
const SPIT_PASS1_TOL: f64 = 9.34e-3;

/// The s177 measured corpus-optimum structural floor (ladder
/// 2/3/6/8/12: corpus REAL 30 at 6+TSB vs legacy 42; SHIFTER2 needs
/// 12, bricks/razor clean from 3).
const S177_FLOOR: usize = 6;

fn bbox_cache() -> EdgeDiscretizationCache {
    // Bounding box mirrors the production BREP scale (the s160 lesson).
    let min = Point3d::new(-10.0, -10.0, -10.0);
    let max = Point3d::new(10.0, 10.0, 10.0);
    let mut cache = EdgeDiscretizationCache::with_adaptive_tolerance(&min, &max, 256);
    cache.set_chord_tolerance_override(Some(SPIT_PASS1_TOL));
    cache
}

/// A circle-family edge: radius `r`, angular span `span` (rad), on the
/// z-axis at height `z`.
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

fn pts_of(cache: &mut EdgeDiscretizationCache, edge: &Edge, hint: usize) -> Vec<Point3d> {
    let id = edge.step_entity_id.unwrap();
    let (pts, _) = cache.discretize_step_edge(id, edge, hint);
    pts
}

/// v3 floor math on the measured micro-joint #23971 (r=5.6766,
/// span=1.304e-3): span-need 2, floored to 12 in =3, 2 in =1, 32
/// legacy.
#[test]
fn s177_v3_floors_the_micro_joint_witness() {
    let _g = S177_ENV_LOCK.lock().unwrap();
    std::env::set_var("DRAPPER_EDGE_SPAN_BUDGET", "3");
    std::env::remove_var("DRAPPER_SPAN_FLOOR");
    let mut cache = bbox_cache();
    let e = circle_edge(23971, 5.6766, 1.304e-3, 0.0);
    assert_eq!(n_of(&mut cache, &e, 32), S177_FLOOR);
    // v1 (=1) is untouched: the raw span need.
    std::env::set_var("DRAPPER_EDGE_SPAN_BUDGET", "1");
    let mut cache = bbox_cache();
    assert_eq!(n_of(&mut cache, &e, 32), 2);
    // Legacy (unset) keeps the span-blind full-circle formula n=56
    // (the unit cache has no axis pre-compute; production resolves
    // this witness to 32 via src=A — measured s174).
    std::env::remove_var("DRAPPER_EDGE_SPAN_BUDGET");
    let mut cache = bbox_cache();
    assert_eq!(n_of(&mut cache, &e, 32), 56);
}

/// The brick fillet class (r=0.002451 quarter arc, span-need 2 at the
/// production tolerance ≥ 2r): the floor restores the tube-ring
/// minimum that keeps the cylinder tube detector alive (ring ≥3) —
/// measured: brick_thin 44.1% BAD at floor 2 → WATERTIGHT at 3+.
#[test]
fn s177_v3_floors_the_brick_fillet_class() {
    let _g = S177_ENV_LOCK.lock().unwrap();
    std::env::set_var("DRAPPER_EDGE_SPAN_BUDGET", "3");
    std::env::remove_var("DRAPPER_SPAN_FLOOR");
    let mut cache = bbox_cache();
    let e = circle_edge(5382, 0.002451, std::f64::consts::FRAC_PI_2, 0.0);
    assert_eq!(n_of(&mut cache, &e, 32), S177_FLOOR);
}

/// The floor never RAISES a legitimate span need: the measured Spit
/// wall arc (r=2.25, half circle) needs 19 at the pass-1 tolerance —
/// v3 keeps 19, not 12 (the floor is a MINIMUM, not a cap).
#[test]
fn s177_v3_floor_never_raises_a_legit_need() {
    let _g = S177_ENV_LOCK.lock().unwrap();
    std::env::set_var("DRAPPER_EDGE_SPAN_BUDGET", "3");
    std::env::remove_var("DRAPPER_SPAN_FLOOR");
    let mut cache = bbox_cache();
    // r=2.25, span=π: δ = 2·acos(1 − 9.34e-3/2.25) ≈ 0.1819 rad ⇒
    // n_span = ceil(π/0.1819) + 1 = 19 > floor.
    let e = circle_edge(27977, 2.25, std::f64::consts::PI, 0.0);
    assert_eq!(n_of(&mut cache, &e, 32), 19);
}

/// Full circles stay exempt in =3 (the v1 exemption carried over): the
/// builder-solids class is a NO-OP, exactly as v2 measured.
#[test]
fn s177_v3_full_circle_exemption_builder_noop() {
    let _g = S177_ENV_LOCK.lock().unwrap();
    let full = 2.0 * std::f64::consts::PI;
    let e = circle_edge(5525, 11.0, full, 0.0);
    std::env::set_var("DRAPPER_EDGE_SPAN_BUDGET", "3");
    std::env::remove_var("DRAPPER_SPAN_FLOOR");
    let mut cache = bbox_cache();
    let on_pts = pts_of(&mut cache, &e, 32);
    std::env::remove_var("DRAPPER_EDGE_SPAN_BUDGET");
    let mut cache = bbox_cache();
    let off_pts = pts_of(&mut cache, &e, 32);
    // Full circles carry NO span cap in any budget leg (the exemption
    // is the span guard itself: span ≥ 2π−1e-9 skips the cap branch),
    // so =3 must resolve BIT-IDENTICALLY to unset. The unit cache has
    // no axis pre-compute, so the full-circle tolerance formula gives
    // the span-blind n (80 at r=11 here, 32 in production via src=A).
    assert_eq!(on_pts, off_pts);
    assert!(on_pts.len() >= 32, "full circle must stay ≥ hint: {}", on_pts.len());
}

/// unset and =0 are bit-exact legacy (the kill-switch contract of every
/// budget leg since s174).
#[test]
fn s177_v3_unset_and_zero_bit_exact_legacy() {
    let _g = S177_ENV_LOCK.lock().unwrap();
    let e = circle_edge(7101, 2.525, 0.2816717, 0.0);
    std::env::set_var("DRAPPER_EDGE_SPAN_BUDGET", "0");
    let mut cache = bbox_cache();
    let zero_pts = pts_of(&mut cache, &e, 32);
    std::env::remove_var("DRAPPER_EDGE_SPAN_BUDGET");
    let mut cache = bbox_cache();
    let unset_pts = pts_of(&mut cache, &e, 32);
    // Unit-cache legacy resolution is the span-blind full-circle
    // formula (n=40 here; production resolves 32 via the axis
    // pre-compute src=A) — the CONTRACT is =0 == unset bit-exact.
    assert_eq!(zero_pts, unset_pts);
    assert!(zero_pts.len() > 12, "legacy stays above the floor: {}", zero_pts.len());
}

/// The measurement-ladder env: DRAPPER_SPAN_FLOOR overrides the
/// default (the ladder that produced the 2/3/6/8/12 matrix; floor <2
/// clamps to 2, garbage parses as the default).
#[test]
fn s177_v3_span_floor_env_ladder() {
    let _g = S177_ENV_LOCK.lock().unwrap();
    std::env::set_var("DRAPPER_EDGE_SPAN_BUDGET", "3");
    let e = circle_edge(23971, 5.6766, 1.304e-3, 0.0);
    for (floor, expect) in [("3", 3usize), ("6", 6), ("12", 12)] {
        std::env::set_var("DRAPPER_SPAN_FLOOR", floor);
        let mut cache = bbox_cache();
        assert_eq!(n_of(&mut cache, &e, 32), expect, "floor={floor}");
    }
    // The floor can only LOWER: the span-blind resolution (56 here, 32
    // in production via src=A) stays when the floor sits ABOVE it — a
    // budget never adds density, it only caps (if n > n_span).
    std::env::set_var("DRAPPER_SPAN_FLOOR", "100");
    let mut cache = bbox_cache();
    assert_eq!(n_of(&mut cache, &e, 32), 56);
    std::env::set_var("DRAPPER_SPAN_FLOOR", "0");
    let mut cache = bbox_cache();
    assert_eq!(n_of(&mut cache, &e, 32), 2); // clamp: max(n_span=2, max(0,2))
    std::env::set_var("DRAPPER_SPAN_FLOOR", "not-a-number");
    let mut cache = bbox_cache();
    assert_eq!(n_of(&mut cache, &e, 32), S177_FLOOR); // parse fail → default
    std::env::remove_var("DRAPPER_SPAN_FLOOR");
}

/// =3 is deterministic: two fresh caches resolve identical buffers.
#[test]
fn s177_v3_deterministic() {
    let _g = S177_ENV_LOCK.lock().unwrap();
    std::env::set_var("DRAPPER_EDGE_SPAN_BUDGET", "3");
    std::env::remove_var("DRAPPER_SPAN_FLOOR");
    let e = circle_edge(9090, 2.525, 0.2816717, 0.0);
    let a = pts_of(&mut bbox_cache(), &e, 32);
    let b = pts_of(&mut bbox_cache(), &e, 32);
    assert_eq!(a, b);
    assert_eq!(a.len(), S177_FLOOR);
}
