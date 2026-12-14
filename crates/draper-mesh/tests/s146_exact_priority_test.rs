//! s146: EXACT-PRIORITY merge guard (opt-in DRAPPER_MERGE_EXACT_PRIORITY=1).
//!
//! s147 SEMANTICS UPDATE: after the s147 ring/hinge separation the
//! guard modes are: =0 fully OFF (bit-identical legacy), =1 the raw
//! s146 rule verbatim (these tests), unset the s147 RING-SEPARATED
//! rule (default — see s147_ring_separation_test.rs). Scenario 1
//! (legacy) pins =0 explicitly since "unset" no longer means legacy.
//!
//! MEASURED ROOT CAUSE (s146 forensics, trans @LOD 0.50, MHCS screws,
//! 21 bnd/screw): two EDGE chains of ONE face meet at a hinge vertex
//! under a sharp angle (arc STEP#57783 in plane z=−1.5, 0.0237 step;
//! circle STEP#57858 in plane x=−1.0, 0.0709 step). At this LOD the
//! chain steps put the circle's 2nd point 0.0032 from the arc's 3rd
//! point — BELOW the merge tolerance (4.33e-3) — so the tolerance path
//! welds ACROSS the two chains even though the incoming face carries
//! the arc point BIT-EXACTLY. Every wedge triangle between the chains
//! degenerates (two local indices map to one global vertex), merge
//! drops them («4 of 112 triangles lost» × 6 flanks), the shared rim
//! loses second users → cross-face fold-flap cleanup finishes → 21
//! bnd per screw (the «chain-density» debt: only at LODs where the
//! chain steps collide — default LOD and 0.25 partial).
//!
//! FIX (surgical): a TOLERANCE hit vi→E is refused when (1) E is a
//! CROSS-FACE vertex (previous merge call), (2) the incoming face
//! carries a DIFFERENT local vertex vj matching E bit-exactly, (3) vi
//! and vj share an incoming triangle (the degenerate-drop predictor),
//! (4) vi's merge-tolerance ball holds exactly ONE incoming point
//! (vj) — the hinge-exclusivity separator from the drill/HM chamfer
//! RING lattices, where a lattice point is tol-close to SEVERAL points
//! of the parallel ring.
//!
//! DEFAULT OFF (the s132 «measured and defaulted off» pattern): the
//! same rule also refuses structurally identical pairs inside the
//! drill/HM/Vulcan ring lattices the frozen baselines are built on
//! (drill 96407/3094 → 98598/3651 collateral), so enabling requires
//! separating those classes first. Opt-in legs: trans @0.50 1373→875
//! (−498), @0.25 249→201 (−48), default LOD bit-exact 401413/762.
//!
//! Scenario geometry below mirrors the measured mechanism: face A
//! lays the "arc" chain (P0, PA1, PA2) + interior; face B (the cone
//! flank) carries the SAME arc chain bit-exactly PLUS its own circle
//! chain (PB1, PB2), with the wedge triangle (PA2, PA1, PB1) and
//! PB1 sitting 0.0036 < merge_tol from PA2.

use draper_geometry::Point3d;
use draper_mesh::mesh::VertexDedupMap;
use draper_mesh::TriangleMesh;
use std::sync::Mutex;

/// Env-var flips are process-global — serialize the env-manipulating
/// scenarios (the s98/s125 pattern).
static S146_ENV_LOCK: Mutex<()> = Mutex::new(());

const P0: [f64; 3] = [0.0, 0.0, 0.0];
const PA1: [f64; 3] = [0.0, 0.05, 0.0];
const PA2: [f64; 3] = [0.0, 0.10, 0.0];
/// circle-2 analog: 0.0042 from PA2 (inside merge_tol 0.02), 0.05+ from
/// every other point — the hinge-exclusive collision.
const PB1: [f64; 3] = [0.003, 0.103, 0.0];
/// circle-3 analog: far outside every tolerance ball.
const PB2: [f64; 3] = [0.006, 0.21, 0.0];
const QA: [f64; 3] = [0.05, 0.05, 0.05];
const QB: [f64; 3] = [0.05, 0.11, 0.05];

fn v(m: &mut TriangleMesh, p: [f64; 3]) -> u32 {
    m.add_vertex(Point3d::new(p[0], p[1], p[2]))
}

/// Face A (first merge call): the "arc" chain + interior, 2 triangles.
fn face_a() -> TriangleMesh {
    let mut m = TriangleMesh::new();
    let p0 = v(&mut m, P0);
    let pa1 = v(&mut m, PA1);
    let pa2 = v(&mut m, PA2);
    let qa = v(&mut m, QA);
    m.add_triangle_arr([p0, pa1, qa]);
    m.add_triangle_arr([pa1, pa2, qa]);
    m.triangle_face_ids = Some(vec![0; 2]);
    m
}

/// Face B (second merge call): the SAME arc chain bit-exactly + its own
/// circle chain (PB1, PB2) + interior, 6 triangles INCLUDING the hinge
/// wedge (PA2, PA1, PB1) whose degenerate-drop is the measured class.
fn face_b() -> TriangleMesh {
    let mut m = TriangleMesh::new();
    let p0 = v(&mut m, P0);
    let pa1 = v(&mut m, PA1);
    let pa2 = v(&mut m, PA2);
    let pb1 = v(&mut m, PB1);
    let pb2 = v(&mut m, PB2);
    let qb = v(&mut m, QB);
    m.add_triangle_arr([p0, pb1, qb]);
    m.add_triangle_arr([pb1, pb2, qb]);
    m.add_triangle_arr([pb2, pa2, qb]);
    m.add_triangle_arr([pa2, pa1, qb]);
    m.add_triangle_arr([pa1, p0, qb]);
    // the hinge wedge: contains BOTH pa2 (bit-exact claim of E) and
    // pb1 (the tolerance candidate 0.0036 away) — degenerates in the
    // legacy leg, survives under the guard.
    m.add_triangle_arr([pa2, pa1, pb1]);
    m.triangle_face_ids = Some(vec![1; 6]);
    m
}

fn merge_tol() -> f64 {
    0.02
}

fn has_vertex_at(mesh: &TriangleMesh, p: [f64; 3]) -> bool {
    mesh.vertices
        .iter()
        .any(|q| (q.x - p[0]).abs() < 1e-9 && (q.y - p[1]).abs() < 1e-9 && (q.z - p[2]).abs() < 1e-9)
}

#[test]
fn s146_exact_priority_scenarios() {
    let _guard = S146_ENV_LOCK.lock().unwrap();

    // ── 1. LEGACY (=0 — the explicit off-switch, s147 semantics): the
    // weld happens, the wedge drops ─────────────────────────────────
    std::env::set_var("DRAPPER_MERGE_EXACT_PRIORITY", "0");
    {
        let mut target = TriangleMesh::new();
        let mut dedup = VertexDedupMap::with_tolerance(merge_tol());
        target.merge_deduplicating(&face_a(), &mut dedup);
        target.merge_deduplicating(&face_b(), &mut dedup);
        // 2 (A) + 4 (B): the wedge (PA2,PA1,PB1) degenerates (PB1
        // welded into PA2) and drops; (PB2,PA2,QB) collapses onto the
        // same vertex triple as (PB1,PB2,QB) and drops as a duplicate.
        assert_eq!(target.triangle_count(), 6,
            "legacy: the wedge triangle degenerates (PB1 welded into PA2) and is dropped");
        assert!(!has_vertex_at(&target, PB1),
            "legacy: PB1 is tolerance-welded into PA2, no separate vertex");
    }

    // ── 2. OPT-IN (=1): refusal keeps the wedge alive ──────────────
    std::env::set_var("DRAPPER_MERGE_EXACT_PRIORITY", "1");
    {
        let mut target = TriangleMesh::new();
        let mut dedup = VertexDedupMap::with_tolerance(merge_tol());
        target.merge_deduplicating(&face_a(), &mut dedup);
        target.merge_deduplicating(&face_b(), &mut dedup);
        assert_eq!(target.triangle_count(), 8, // 2 (A) + 6 (B, all alive)
            "opt-in: the cross-chain weld is refused, the wedge triangle survives");
        assert!(has_vertex_at(&target, PB1),
            "opt-in: the refused point becomes its own global vertex");
    }
    std::env::remove_var("DRAPPER_MERGE_EXACT_PRIORITY");

    // ── 3. LATTICE negative control (opt-in stays out): PB1 with a
    // SECOND point inside its tolerance ball (PC1 at 0.0022) is a ring
    // lattice member — the refusal must NOT fire (legacy collapse
    // preserved; the frozen drill/HM baselines are built on it).
    std::env::set_var("DRAPPER_MERGE_EXACT_PRIORITY", "1");
    {
        let pc1 = [0.005, 0.104, 0.0]; // 0.0022 from PB1 — inside merge_tol
        let mut b = face_b();
        let pc = v(&mut b, pc1); // local index 6
        // connect PC1 through a triangle sharing PB1 (local 3) and QB
        // (local 5) so it is a genuine face point of the same zone.
        b.add_triangle_arr([3, pc, 5]);
        b.triangle_face_ids = Some(vec![1; 7]);
        let mut target = TriangleMesh::new();
        let mut dedup = VertexDedupMap::with_tolerance(merge_tol());
        target.merge_deduplicating(&face_a(), &mut dedup);
        target.merge_deduplicating(&b, &mut dedup);
        assert!(!has_vertex_at(&target, PB1),
            "lattice: PB1's tolerance ball holds 2 points (PA2, PC1) — no refusal, legacy weld");
    }
    std::env::remove_var("DRAPPER_MERGE_EXACT_PRIORITY");

    // ── 4. FP-drift positive control: a point 1e-12 from PA2 is the
    // SAME point (FP noise) — welded even under the guard (identity).
    std::env::set_var("DRAPPER_MERGE_EXACT_PRIORITY", "1");
    {
        let drift = [PA2[0] + 1e-12, PA2[1], PA2[2]];
        let mut b = TriangleMesh::new();
        let p0 = v(&mut b, P0);
        let pa1 = v(&mut b, PA1);
        let pa2 = v(&mut b, PA2);
        let pd = v(&mut b, drift);
        let qb = v(&mut b, QB);
        b.add_triangle_arr([p0, pa1, qb]);
        b.add_triangle_arr([pa1, pa2, qb]);
        b.add_triangle_arr([pa2, pa1, pd]);
        b.triangle_face_ids = Some(vec![1; 3]);
        let mut target = TriangleMesh::new();
        let mut dedup = VertexDedupMap::with_tolerance(merge_tol());
        target.merge_deduplicating(&face_a(), &mut dedup);
        target.merge_deduplicating(&b, &mut dedup);
        // A: 4 verts (P0, PA1, PA2, QA). B: P0/PA1/PA2 reused exactly,
        // the drift point welds INTO PA2 (identity), QB is new → 5 total.
        // If the guard misfired here the drift point would split off (6).
        assert_eq!(target.vertex_count(), 5,
            "FP drift below 1e-9 keeps welding (identity, no split)");
        assert_eq!(target.triangle_count(), 4, // 2 (A) + 2 (B, wedge degenerated)
            "the drift wedge degenerates and drops exactly like the legacy leg");
    }
    std::env::remove_var("DRAPPER_MERGE_EXACT_PRIORITY");
}
