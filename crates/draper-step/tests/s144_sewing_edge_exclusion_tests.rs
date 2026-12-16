// Copyright (c) 2026 KernelDev
//! s144/s145 regression tests — the SEWING-PAIR EDGE-LENGTH EXCLUSION
//! (`StepConverter::compute_sewing_tolerance`).
//!
//! s145 CORPUS BASELINE REFRESH: the exclusion is now DEFAULT ON —
//! `DRAPPER_SEWING_EDGE_EXCLUSION=0` is the opt-OUT (bit-exact legacy
//! sewing tolerance, the committed s143/s144 baselines reproduce
//! under it). The tests below were re-oriented in s145 to the new
//! default semantics: default (unset) = the screw closes; env=0 =
//! the legacy 17-bnd hole state returns bit-exact.
//!
//! Root cause (fully attributed in the s144 worklog): the sewing-pair
//! scan classifies near-coincident VERTEX_POINT pairs by max gap and
//! sets sewing_tol = max_gap × 2 — but a pair formed by the TWO
//! ENDPOINTS of ONE EDGE_CURVE is that edge's own LENGTH, not a sewing
//! candidate. The MHCS screws (transmission HEX_CAP_SCREW#57938 /
//! 10_MHCS#58984 / 4_5_MHCS#60858, 32 instances, 17 bnd each = 544 =
//! 41.7% of the trans residue) carry 18 such pairs at EXACTLY 0.1 —
//! the THREAD PITCH (declared uncertainty 4.33e-4 → 231×) — so the
//! legacy rule set sewing_tol = 0.153 (assembly-scale 1e-3 cap) and
//! the merge welded every thread band's two v-rows together:
//! the root cylinder band emitted 30 tris and kept 0 (all
//! degenerate), flank cones 31→5, hex flats 15→4/11.
//!
//! Fix: exclude a same-edge endpoint pair from the max_gap driver when
//! its gap exceeds 100× the file's declared uncertainty (beyond 100×
//! the CAD's stated precision a coincident-looking pair is a real
//! feature — a pitch, not sloppiness). Corpus-measured blast radius:
//! the same edge-length pairs also drive the sewing tolerances of
//! Spit #31359/#27977, Vulcan #10216/#10218, drill HOUSING,
//! compressor COLLECTOR — s144 shipped the exclusion opt-in
//! (`=1`, bit-exact-legacy default) under the s132 "measured and
//! defaulted off" pattern; s145 re-froze the whole corpus under the
//! corrected tolerance (trans 401413/762/0.13%, Spit 108301/6245,
//! Vulcan 309062/10196, drill 122310/3679, compr 10899/229,
//! allfiles 27/0/0) and made it the DEFAULT.
//!
//! Tests (s145 semantics):
//! 1. Default (unset): the screw closes to ZERO boundary edges and
//!    emits its full resolution (2416 tris).
//! 2. Kill-switch (env=0): bit-exact legacy — the collapsed
//!    423-tris emission and the 17-bnd hole state return.
//! 3. Default: the root-cylinder band (STEP#57717, was 0 kept tris
//!    under the legacy tol) emits its real half-band (≥ 55 tris) and
//!    a thread-flank cone (STEP#57874, was 5) emits ≥ 150.
//! 4. Negative control (unset): a BREP without feature-scale
//!    edge-length pairs (GEAR_LEVER#3556, ball-joint class) keeps its
//!    exact legacy boundary count — the exclusion only re-scopes
//!    BREPs whose sewing pairs are edge lengths.

use draper_step::{parse_step, step_structure_lazy, StepConversionContext};
use std::collections::HashMap;
use std::sync::Mutex;

/// Env-var flips are process-global — serialize the opt-in test
/// against the default-config test (the s89/s108/s143 ENV_LOCK
/// pattern).
static S144_ENV_LOCK: Mutex<()> = Mutex::new(());

fn load_step(file: &str) -> (draper_step::StepFile, Vec<draper_step::PendingBrepInstance>) {
    let candidates = [
        format!("test/{}", file),
        format!("../../test/{}", file),
    ];
    let path = candidates
        .iter()
        .find(|p| std::path::Path::new(p).exists())
        .unwrap_or_else(|| panic!("test file not found: {}", file));
    let content = std::fs::read_to_string(path).unwrap();
    let step = parse_step(&content).unwrap();
    let (_tree, pending) = step_structure_lazy(&step);
    (step, pending)
}

fn brep_instance(
    file: &str,
    brep_id: i64,
) -> Option<draper_step::DetailedMeshInstance> {
    let (step, pending) = load_step(file);
    let p = pending
        .iter()
        .find(|p| p.brep_id == brep_id)
        .unwrap_or_else(|| panic!("BREP #{} not found in {}", brep_id, file));
    let ctx = StepConversionContext::new(&step);
    ctx.triangulate_pending(p)
}

/// Edge census of a mesh: (boundary edges, total distinct edges) —
/// the single_file_test metric (vertex-index based).
fn count_edges(mesh: &draper_mesh::TriangleMesh) -> (usize, usize) {
    let mut edge_count: HashMap<[u32; 2], usize> = HashMap::new();
    for tri in &mesh.triangles {
        for i in 0..3 {
            let a = tri[i];
            let b = tri[(i + 1) % 3];
            let key = if a < b { [a, b] } else { [b, a] };
            *edge_count.entry(key).or_insert(0) += 1;
        }
    }
    let total = edge_count.len();
    let bnd = edge_count.values().filter(|c| **c == 1).count();
    (bnd, total)
}

fn face_tris(inst: &draper_step::DetailedMeshInstance, step_face_id: i64) -> usize {
    let f = inst
        .faces
        .iter()
        .find(|f| f.step_face_id == step_face_id)
        .unwrap_or_else(|| panic!("face #{} missing", step_face_id));
    f.triangle_range.1 - f.triangle_range.0
}

/// 1. Default (env unset — the s145 flip): the screw closes — the
///    thread bands weld only along their real rims and the emission
///    survives the merge.
#[test]
fn s144_default_closes_the_screw() {
    let _g = S144_ENV_LOCK.lock().unwrap();
    std::env::remove_var("DRAPPER_SEWING_EDGE_EXCLUSION");

    let inst = brep_instance("transmission_top.stp", 57938)
        .expect("HEX_CAP_SCREW BREP#57938 triangulates");

    // Full-resolution emission: 2416 tris (measured; the collapsed
    // legacy state was 423).
    let tris = inst.mesh.triangle_count();
    assert!(
        tris >= 2400,
        "default (s145 flip) emission must be full-resolution, got {} tris",
        tris
    );

    // ZERO boundary edges — the whole screw is welded shut.
    let (bnd, total) = count_edges(&inst.mesh);
    assert_eq!(bnd, 0, "default boundary edges (of {} total)", total);
}

/// 2. Kill-switch (env=0): bit-exact legacy — the collapsed emission
///    and the 17-bnd hole state return (the committed s143/s144
///    baselines live under this leg).
#[test]
fn s144_killswitch_keeps_legacy_hole_state() {
    let _g = S144_ENV_LOCK.lock().unwrap();
    std::env::set_var("DRAPPER_SEWING_EDGE_EXCLUSION", "0");

    let inst = brep_instance("transmission_top.stp", 57938);
    std::env::remove_var("DRAPPER_SEWING_EDGE_EXCLUSION");
    let inst = inst.expect("HEX_CAP_SCREW BREP#57938 triangulates");

    // Legacy collapsed emission: 423 tris for the whole screw (the
    // thread bands welded flat into their neighbours' rims).
    let tris = inst.mesh.triangle_count();
    assert_eq!(tris, 423, "kill-switch leg must keep the committed legacy emission");

    // The 17-bnd hole state: Plane 9 + Cone 8 (the coincident-edge
    // rims of the collapsed bands).
    let (bnd, total) = count_edges(&inst.mesh);
    assert_eq!(bnd, 17, "kill-switch leg must keep the 17-bnd class (of {} edges)", total);
}

/// 3. Default: the previously-collapsed faces emit their real bands.
#[test]
fn s144_default_bands_and_flanks_emit() {
    let _g = S144_ENV_LOCK.lock().unwrap();
    std::env::remove_var("DRAPPER_SEWING_EDGE_EXCLUSION");

    let inst = brep_instance("transmission_top.stp", 57938)
        .expect("HEX_CAP_SCREW BREP#57938 triangulates");

    // Root-cylinder band #57717 (the [0,π] half of the thread root,
    // v∈[0.005,0.105]): the legacy tol kept 0 of its 30 emitted
    // triangles (welded flat); the exclusion keeps the full
    // half-band (measured 62).
    let band = face_tris(&inst, 57717);
    assert!(
        band >= 55,
        "root cylinder band #57717 must emit (got {} tris)",
        band
    );

    // Thread-flank cone #57874 (60° flank, u∈[π/3,2π/3]): the legacy
    // tol kept 5 of 31; the exclusion emits the full spiral band
    // (measured 157).
    let flank = face_tris(&inst, 57874);
    assert!(
        flank >= 150,
        "thread flank #57874 must emit (got {} tris)",
        flank
    );
}

/// 4. Negative control: a BREP whose sewing pairs are NOT
///    feature-scale edge lengths keeps its exact legacy boundary
///    count under the exclusion — the exclusion is scoped by the pair
///    structure, not by the file.
#[test]
fn s144_negative_control_gear_lever() {
    let _g = S144_ENV_LOCK.lock().unwrap();
    std::env::remove_var("DRAPPER_SEWING_EDGE_EXCLUSION");

    let inst = brep_instance("transmission_top.stp", 3556)
        .expect("GEAR_LEVER BREP#3556 triangulates");

    // GEAR_LEVER (ball-joint class: Sphere 120 + Cone 62 + Cyl 43)
    // has NO near-pairs in its sewing scan (its tolerance comes from
    // the default path) — the exclusion must not move its state
    // (measured bit-identical in both legs, s144/s145).
    //
    // s150 REFRESH: the GEAR_LEVER lune class itself is closed by the
    // sphere RIM-BAND GUARD + LUNE PLANAR-ARM (225 bnd → 29).
    //
    // s151 REFRESH: the wrap-lune remainder (f7/f8 — halves of a big
    // polar cap whose tangent-plane projection FOLDS along the shared
    // great circle) is closed by the POLAR SECTOR FAN (f7 21 → 0:
    // apex + φ-zipper strips in the cut-axis polar frame, bit-exact
    // rim chains; measured GEAR_LEVER 29 → 8 = f1 4 + f4 4, the slot-
    // apex repair-clone residue).
    //
    // s152 REFRESH: the f1/f4 slot-lune residue is closed by the POLAR
    // ANNULUS FAN — their rims are [two great-circle chains] + [two
    // constant-θ cut arcs of parallel planes] (a polar annulus sector
    // the sector detector correctly rejects at site02), the planar arm
    // folds them and the merge/repair bornfold clone-split births a
    // bit-identical same-face vertex pair (2 bnd chords per clone ×
    // 2 lunes = 8). The annulus fan emits bit-exact ring strips →
    // measured GEAR_LEVER 8 → 0, BREP WATERTIGHT. The NEGATIVE-CONTROL
    // contract is unchanged: the sewing exclusion still does not move
    // GEAR_LEVER (unset vs =1 both give the same 0 — the class rides
    // the emission layer, not the sewing tol); the expected boundary
    // count is re-measured to the s152 default.
    let (bnd, total) = count_edges(&inst.mesh);
    assert_eq!(
        bnd, 0,
        "GEAR_LEVER must keep its s152 boundary (of {} edges) under the exclusion",
        total
    );
}
