//! s147: RING/HINGE SEPARATION — the EXACT-PRIORITY guard promoted to
//! DEFAULT (DRAPPER_MERGE_EXACT_PRIORITY unset).
//!
//! The s146 rule fired on two structurally different families and
//! only one of them is debt (s146-п.1c collateral: drill +2191/+557,
//! Vulcan +528/+177, Spit +18/+2, compr +80/+0). The s147 census
//! (2.5k pairs, EXACTPAIR dump) separated them with three measured
//! separators applied to every s146 candidate in the DEFAULT mode:
//!
//! (5) CHAIN-CASCADE — among the 6 nearest incoming points beyond
//!     vi's tolerance ball, at least one CROSS-FACE TOLERANCE weld ⇒
//!     the conflict repeats along vi's chain (the drill annuli / compr
//!     tracking curves / Spit micro-drift duplicates — the cooperative
//!     lattice collapses the frozen baselines are built on) ⇒ SUPPRESS.
//!     All trans hinge pairs measured cascade-negative.
//! (6) CHAIN-DENSITY BAND — 3.5 < step_i/tol < 6.8 ⇒ refuse. trans
//!     measured [4.73, 6.31]; every non-cascade collateral pair
//!     measured ≤1.51 (compr 1.10, Spit f51) or ≥7.43 (Spit f24/f14,
//!     micro-drift f57/f70); Vulcan in-band count ZERO (p90 1.84).
//! (7) WEDGE-GAP — d/step_i < 0.20 ⇒ refuse. trans measured
//!     [0.090, 0.172]; the one in-band cascade-negative drill stray
//!     (f48 benign wedge: refusing = +2 tris, bnd unchanged) measured
//!     0.243; compr f11 0.65, f13 0.26, Spit f51 0.62.
//!
//! Corpus result of the default promotion (s147-п.1c gates):
//! trans @0.50 1373→875 (−498) and @0.25 249→201 (−48) with drill
//! 96407/3094, compr 9523/262, Spit 108301/6245, Vulcan 309062/10196
//! and trans default 401413/762 ALL bit-identical to the s145/s146
//! default baselines — zero collateral, the ring classes separated.
//!
//! Scenario geometries below mirror the measured class parameters:
//! the hinge scenario sits inside all three bands; the controls sit
//! outside exactly one band each (and the cascade control adds the
//! cross-face tolerance weld to a chain neighbour).

use draper_geometry::Point3d;
use draper_mesh::mesh::VertexDedupMap;
use draper_mesh::TriangleMesh;
use std::sync::Mutex;

/// Env-var flips are process-global — serialize the env-manipulating
/// scenarios (the s98/s125/s146 pattern).
static S147_ENV_LOCK: Mutex<()> = Mutex::new(());

/// HINGE scenario geometry (INSIDE all three bands; merge_tol 0.02):
/// arc chain step 0.09 (density 4.5·tol), circle step ~0.087, hinge
/// gap 0.005 (wedge-gap 0.052), no cascade — the trans @0.50 analog.
const H_P0: [f64; 3] = [0.0, 0.0, 0.0];
const H_PA1: [f64; 3] = [0.0, 0.09, 0.0];
const H_PA2: [f64; 3] = [0.0, 0.18, 0.0];
/// hinge candidate: 0.005 from PA2 (inside tol), ≥0.087 from everything
/// else — hinge-exclusive, own chain beyond the ball.
const H_PB1: [f64; 3] = [0.004, 0.183, 0.0];
const H_PB2: [f64; 3] = [0.008, 0.27, 0.0];
const H_QA: [f64; 3] = [0.05, 0.05, 0.05];
const H_QB: [f64; 3] = [0.05, 0.11, 0.05];

/// CASCADE control: same hinge geometry, but face A also carries PA3
/// 0.002 from face B's PB2 — PB2's lookup is a CROSS-FACE TOLERANCE
/// weld among PB1's six nearest ⇒ chain-wide cascade ⇒ SUPPRESS.
const H_PA3: [f64; 3] = [0.010, 0.27, 0.0];

/// WEDGE-GAP control (OUT of band 7 only): same tol 0.02, hinge gap
/// 0.0173 (0.85·tol — the drill f48 analog at 0.243), own chain step
/// 0.073 (density 3.65 — INSIDE band 6) ⇒ suppressed by (7) alone.
const G_PA2: [f64; 3] = [0.0, 0.18, 0.0];
const G_PB1: [f64; 3] = [0.017, 0.183, 0.0];
const G_PB2: [f64; 3] = [0.034, 0.254, 0.0];

/// DENSITY control (OUT of band 6 only, top side): own chain step
/// 0.137 (density 6.85 — above 6.8), gap 0.005/0.137 = 0.036 (inside
/// band 7) ⇒ suppressed by (6) alone.
const D_PA2: [f64; 3] = [0.0, 0.28, 0.0];
const D_PB1: [f64; 3] = [0.004, 0.283, 0.0];
const D_PB2: [f64; 3] = [0.008, 0.420, 0.0];

const BASE_ARC: [[f64; 3]; 3] = [[0.0, 0.0, 0.0], [0.0, 0.09, 0.0], [0.0, 0.18, 0.0]];

fn v(m: &mut TriangleMesh, p: [f64; 3]) -> u32 {
    m.add_vertex(Point3d::new(p[0], p[1], p[2]))
}

fn has_vertex_at(mesh: &TriangleMesh, p: [f64; 3]) -> bool {
    mesh.vertices
        .iter()
        .any(|q| (q.x - p[0]).abs() < 1e-9 && (q.y - p[1]).abs() < 1e-9 && (q.z - p[2]).abs() < 1e-9)
}

/// Face A (first merge call): the "arc" chain P0,PA1,PA2 (+ optional
/// extra vertices like PA3) + interior, 2 triangles (+ extras).
fn face_a(arc: [[f64; 3]; 3], extras: &[[f64; 3]], qa: [f64; 3]) -> TriangleMesh {
    let mut m = TriangleMesh::new();
    let p0 = v(&mut m, arc[0]);
    let pa1 = v(&mut m, arc[1]);
    let pa2 = v(&mut m, arc[2]);
    let q = v(&mut m, qa);
    m.add_triangle_arr([p0, pa1, q]);
    m.add_triangle_arr([pa1, pa2, q]);
    let mut last = pa2;
    for e in extras {
        let ev = v(&mut m, *e);
        m.add_triangle_arr([last, ev, q]);
        last = ev;
    }
    m.triangle_face_ids = Some(vec![0; 2 + extras.len()]);
    m
}

/// Face B (second merge call): the SAME arc chain bit-exactly + its own
/// "circle" chain (pb1, pb2) + interior, 6 triangles INCLUDING the
/// hinge wedge (PA2, PA1, PB1).
fn face_b(arc: [[f64; 3]; 3], pb1: [f64; 3], pb2: [f64; 3], qb: [f64; 3]) -> TriangleMesh {
    let mut m = TriangleMesh::new();
    let p0 = v(&mut m, arc[0]);
    let pa1 = v(&mut m, arc[1]);
    let pa2 = v(&mut m, arc[2]);
    let b1 = v(&mut m, pb1);
    let b2 = v(&mut m, pb2);
    let q = v(&mut m, qb);
    m.add_triangle_arr([p0, b1, q]);
    m.add_triangle_arr([b1, b2, q]);
    m.add_triangle_arr([b2, pa2, q]);
    m.add_triangle_arr([pa2, pa1, q]);
    m.add_triangle_arr([pa1, p0, q]);
    // the hinge wedge: contains BOTH pa2 (bit-exact claim of E) and
    // pb1 (the tolerance candidate) — degenerates in the suppressed
    // legs, survives when the guard refuses the weld.
    m.add_triangle_arr([pa2, pa1, b1]);
    m.triangle_face_ids = Some(vec![1; 6]);
    m
}

fn merge_tol() -> f64 {
    0.02
}

#[test]
fn s147_default_ring_separation_scenarios() {
    let _guard = S147_ENV_LOCK.lock().unwrap();

    // ── 1. DEFAULT (env unset = the s147 rule): the hinge weld is
    // REFUSED — inside all three bands, no cascade ⇒ the wedge
    // survives, PB1 becomes its own global vertex. ─────────────────
    std::env::remove_var("DRAPPER_MERGE_EXACT_PRIORITY");
    {
        let mut target = TriangleMesh::new();
        let mut dedup = VertexDedupMap::with_tolerance(merge_tol());
        target.merge_deduplicating(&face_a(BASE_ARC, &[], H_QA), &mut dedup);
        target.merge_deduplicating(&face_b(BASE_ARC, H_PB1, H_PB2, H_QB), &mut dedup);
        // 2 (A) + 6 (B, all alive — the wedge kept)
        assert_eq!(target.triangle_count(), 8,
            "s147 default: in-band cascade-free hinge refused, wedge survives");
        assert!(has_vertex_at(&target, H_PB1),
            "s147 default: the refused point becomes its own global vertex");
    }

    // ── 2. CASCADE control: a chain neighbour (PB2) tolerance-welds
    // cross-face into face A's PA3 ⇒ the conflict is chain-wide ⇒
    // SUPPRESS even though PB1 itself is inside all bands. ──────────
    std::env::remove_var("DRAPPER_MERGE_EXACT_PRIORITY");
    {
        let mut target = TriangleMesh::new();
        let mut dedup = VertexDedupMap::with_tolerance(merge_tol());
        target.merge_deduplicating(&face_a(BASE_ARC, &[H_PA3], H_QA), &mut dedup);
        target.merge_deduplicating(&face_b(BASE_ARC, H_PB1, H_PB2, H_QB), &mut dedup);
        // A: 3 triangles; B: 6 − wedge (PB1 welded into PA2, degener-
        // ate) − duplicate ((PB1,PB2,QB) and (PB2,PA2,QB) collapse
        // onto the same {PA2,PA3,QB} triple) = 4 ⇒ 7 total. PB1 has no
        // separate vertex (the legacy weld — the cascade suppression).
        assert!(!has_vertex_at(&target, H_PB1),
            "cascade: chain-wide conflict suppressed, legacy weld kept");
        assert_eq!(target.triangle_count(), 7,
            "cascade: wedge + duplicate drop in the legacy path");
    }

    // ── 3. WEDGE-GAP control (7): in-band density but a fat hinge
    // offset (0.24 of the chain step, the drill f48 analog) ⇒
    // SUPPRESS — parallel-chain offset, not a near-touching hinge. ─
    std::env::remove_var("DRAPPER_MERGE_EXACT_PRIORITY");
    {
        let mut target = TriangleMesh::new();
        let mut dedup = VertexDedupMap::with_tolerance(merge_tol());
        target.merge_deduplicating(&face_a(BASE_ARC, &[], H_QA), &mut dedup);
        target.merge_deduplicating(&face_b(BASE_ARC, G_PB1, G_PB2, H_QB), &mut dedup);
        assert!(!has_vertex_at(&target, G_PB1),
            "wedge-gap: the 0.24-offset weld suppressed, legacy weld kept");
    }

    // ── 4. DENSITY control (6, top side): own chain step 6.85·tol ⇒
    // SUPPRESS — outside the measured hinge band. ────────────────────
    std::env::remove_var("DRAPPER_MERGE_EXACT_PRIORITY");
    {
        let arc: [[f64; 3]; 3] = [[0.0, 0.0, 0.0], [0.0, 0.14, 0.0], D_PA2];
        let mut target = TriangleMesh::new();
        let mut dedup = VertexDedupMap::with_tolerance(merge_tol());
        target.merge_deduplicating(&face_a(arc, &[], H_QA), &mut dedup);
        target.merge_deduplicating(&face_b(arc, D_PB1, D_PB2, H_QB), &mut dedup);
        assert!(!has_vertex_at(&target, D_PB1),
            "density: the out-of-band (6.85) weld suppressed, legacy weld kept");
    }

    // ── 5. DENSITY control (6, bottom side): the s146 test geometry
    // (arc step 0.05 ⇒ density 2.66) stays OUTSIDE the band ⇒ the
    // default rule keeps the legacy weld there too. ──────────────────
    std::env::remove_var("DRAPPER_MERGE_EXACT_PRIORITY");
    {
        let arc: [[f64; 3]; 3] = [[0.0, 0.0, 0.0], [0.0, 0.05, 0.0], [0.0, 0.10, 0.0]];
        let pb1 = [0.003, 0.103, 0.0];
        let pb2 = [0.006, 0.21, 0.0];
        let mut target = TriangleMesh::new();
        let mut dedup = VertexDedupMap::with_tolerance(merge_tol());
        target.merge_deduplicating(&face_a(arc, &[], H_QA), &mut dedup);
        target.merge_deduplicating(&face_b(arc, pb1, pb2, H_QB), &mut dedup);
        assert!(!has_vertex_at(&target, pb1),
            "density: the out-of-band (2.66) weld suppressed, legacy weld kept");
    }

    // ── 6. OFF switch (=0) is still the bit-identical legacy path
    // even for the in-band hinge geometry. ──────────────────────────
    std::env::set_var("DRAPPER_MERGE_EXACT_PRIORITY", "0");
    {
        let mut target = TriangleMesh::new();
        let mut dedup = VertexDedupMap::with_tolerance(merge_tol());
        target.merge_deduplicating(&face_a(BASE_ARC, &[], H_QA), &mut dedup);
        target.merge_deduplicating(&face_b(BASE_ARC, H_PB1, H_PB2, H_QB), &mut dedup);
        assert!(!has_vertex_at(&target, H_PB1),
            "=0: the explicit off-switch keeps the legacy weld");
    }
    std::env::remove_var("DRAPPER_MERGE_EXACT_PRIORITY");
}
