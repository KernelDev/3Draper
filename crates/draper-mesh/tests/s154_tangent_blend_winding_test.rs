//! s154: TANGENT-BLEND WINDING GUARD + FLAPCLEAN PHANTOM-FOOT EXEMPTION
//! (the SPEEDOMETER census REAL 16 class, trans BREP#63306 — the
//! f2/f7/f8 near-iso spiral strips × f1/f6 plates).
//!
//! Root chain (measured, s154-п.1а — OVERTURNS the s149-п.1д "zipper
//! emits cells with a convention change mid-fan" attribution):
//!   1. The strip EMISSION is topologically CLEAN (measured on the
//!      DRAPPER_DUMP_FACE_MESH dumps: 0 same-direction shared edges on
//!      f2/f7/f8) — the s149 out-and-back hypothesis is dead.
//!   2. The pre-winding merged mesh carries 110 strip×plate rim pairs
//!      with CONSISTENT traversal + >170° dihedral — TANGENT BLEND
//!      FEET (the spiral strips leave the plates at ~1° tilt; both
//!      normals are correct outward) — and ALL 110 are PHANTOM by the
//!      s149 region-containment test (zero region overlap).
//!   3. `fix_inconsistent_winding`'s BFS >170°-under-consistent-
//!      traversal branch flips the feet anyway ("consistent edges +
//!      anti-parallel normals ⇒ flip" — the s115 weld-flip repair),
//!      manufacturing 179 same-face winding flips at the
//!      05_after_windfix stage; 44 survive to the final mesh, 16 of
//!      them census REAL on faces (2,2)/(7,7)/(8,8).
//!
//! s154 fix 1 — TANGENT-BLEND GUARD (kill-switch
//! DRAPPER_WINDING_TANGENT_GUARD=0, default ON; REAL-size floor
//! res_tol): the BFS >170° branch flips only when the pair's regions
//! genuinely OVERLAP (the s149 phantom-fold containment test,
//! production mirror `winding_pair_regions_overlap`). The s115
//! weld-flip class (a thin triangle folded ON its neighbor) has real
//! overlap — still repaired. Sub-tolerance razor rims (both apex
//! heights < res_tol, the Spit #31359 (7,13) Nurbs×Cone feet
//! h=0.0003–0.0096 « res_tol 0.0157) keep the calibrated legacy flip.
//!
//! s154 fix 2 — FLAPCLEAN PHANTOM-FOOT EXEMPTION (kill-switch
//! DRAPPER_FLAP_CONTAINMENT=0, default ON): the legacy pipeline was
//! protected by the BFS misflip (flipped feet read WINDING-FLIP and
//! the s89 flapclean skipped them); with the feet manifold-correct,
//! the s89 "same-side apexes ⇒ double coverage" LINE test eats the
//! feet's thin rim plies (the ONLY coverage) opening rim slits —
//! measured +299 bnd on Vulcan #10211, +1188 on drill, +231 on Spit.
//! The s149 containment test (solid apexes + REAL-size floor) exempts
//! the phantom feet; genuine overlapping flaps (the drill s89 class,
//! REAL-sized h ≥ eff_tol) are still eaten — drill census REAL 0
//! HOLDS with the fix.
//!
//! Corpus outcome (s154-п.1в): trans census REAL 16 → 0, mesh
//! BIT-IDENTICAL (405380/0, @0.25 206638/0); drill REAL 0 holds,
//! bnd −200; Spit bnd −5; Vulcan fold REAL 12→7 per #10211 instance
//! and 26→2 on #10203 (bnd +284 — the debt-clean price of eating the
//! genuinely-overlapping feet the base hid as manufactured
//! WINDING-FLIP), trans @0.50 −528 tris/+4 bnd (the decimation sees
//! the corrected winding).

use draper_geometry::Point3d;
use draper_mesh::watertight::{
    fix_inconsistent_winding_with_tol, remove_cross_face_fold_flaps,
    winding_pair_regions_overlap,
};
use draper_mesh::TriangleMesh;
use std::sync::Mutex;

/// Env-var flips are process-global — serialize the env-manipulating
/// scenarios (the s98/s125/s146/s147/s148/s149/s153 pattern).
static S154_ENV_LOCK: Mutex<()> = Mutex::new(());

/// THE TANGENT FOOT (the s154 measured class, s149-proportions): the
/// plate fan cell (A,B,P) deep-inside the plate, the strip foot
/// (B,A,K) leaving tangentially (~0.95° tilt → >170° dihedral),
/// CONSISTENT traversal, same side of the A-B line (the LINE test
/// passes), ZERO region overlap (the strip's wedge extends
/// angularly beyond the rim edge — the plate's q overshoots the
/// strip's 0.3 reach, the strip's q passes the B-end outside the
/// plate's narrow sector). REAL-sized apexes (h_P = 1.7,
/// h_K = 0.30 « res_tol 0.0043).
fn tangent_foot_mesh() -> TriangleMesh {
    let mut mesh = TriangleMesh::new();
    let a = mesh.add_vertex(Point3d::new(0.0, 0.0, 0.0)); // rim point
    let b = mesh.add_vertex(Point3d::new(0.0715, 0.0, 0.0)); // rim point
    let p = mesh.add_vertex(Point3d::new(0.05, 1.7, 0.0)); // plate fan apex (deep inside)
    let k = mesh.add_vertex(Point3d::new(0.30, 0.30, -0.005)); // strip foot apex (tilted, angularly beyond B)
    mesh.add_triangle(a, b, p); // plate fan cell (fid 1) — traverses A→B
    mesh.add_triangle(b, a, k); // strip foot (fid 2) — traverses B→A (consistent)
    mesh.triangle_face_ids = Some(vec![1, 2]);
    mesh
}

/// A GENUINE weld-flip (the s115 class the guard must KEEP repairing):
/// the thin triangle folded ON TOP of its fat neighbor — the thin
/// apex sits INSIDE the neighbor's wedge, the regions overlap.
fn folded_duplicate_mesh() -> TriangleMesh {
    let mut mesh = TriangleMesh::new();
    let a = mesh.add_vertex(Point3d::new(0.0, 0.0, 0.0));
    let b = mesh.add_vertex(Point3d::new(0.0715, 0.0, 0.0));
    let p = mesh.add_vertex(Point3d::new(0.05, 1.7, 0.0)); // fat keeper apex
    let k = mesh.add_vertex(Point3d::new(0.05, 0.05, -0.0006)); // folded apex INSIDE the keeper's wedge, ~1° tilt
    mesh.add_triangle(a, b, p); // keeper (fid 1)
    mesh.add_triangle(b, a, k); // folded duplicate (fid 2) — consistent traversal
    mesh.triangle_face_ids = Some(vec![1, 2]);
    mesh
}

/// A SUB-TOLERANCE RAZOR RIM (the Spit #31359 (7,13) class): both
/// apex heights « res_tol — the pair keeps the calibrated legacy BFS
/// flip (the res_tol REAL-size floor).
fn razor_rim_mesh() -> TriangleMesh {
    let mut mesh = TriangleMesh::new();
    let a = mesh.add_vertex(Point3d::new(0.0, 0.0, 0.0));
    let b = mesh.add_vertex(Point3d::new(0.0715, 0.0, 0.0));
    let p = mesh.add_vertex(Point3d::new(0.0358, 0.0012, 0.0)); // razor apex (h=0.0012)
    let k = mesh.add_vertex(Point3d::new(0.0358, 0.0096, -0.00002)); // tilted razor (h=0.0096)
    mesh.add_triangle(a, b, p); // fid 1
    mesh.add_triangle(b, a, k); // fid 2 — consistent, >170°, same-side
    mesh.triangle_face_ids = Some(vec![1, 2]);
    mesh
}

/// A THIN TANGENT-FOOT PLY the s89 ear test would eat (thickness
/// « res_tol) over a fat plate keeper: the phantom-foot exemption
/// must save it (its regions do NOT overlap the keeper's).
/// Geometry: apex height h_K = 0.0028 — SOLID (> 0.02·|e| = 0.00143)
/// and REAL-sized via the keeper (h_P = 1.7 ≥ res_tol 0.0043), the
/// pair's apexes on the SAME side of the rim line, the ply angularly
/// beyond the B end (phantom by containment), th ≈ 0.0028 « res_tol.
fn thin_foot_ply_mesh() -> TriangleMesh {
    let mut mesh = TriangleMesh::new();
    let a = mesh.add_vertex(Point3d::new(0.0, 0.0, 0.0));
    let b = mesh.add_vertex(Point3d::new(0.0715, 0.0, 0.0));
    let p = mesh.add_vertex(Point3d::new(0.05, 1.7, 0.0)); // fat plate keeper apex
    let k = mesh.add_vertex(Point3d::new(0.30, 0.0028, -0.00005)); // thin foot ply: LONG (angularly beyond B), ~1° tilt
    mesh.add_triangle(a, b, p); // keeper (fid 1)
    mesh.add_triangle(b, a, k); // thin tangent foot ply (fid 2)
    mesh.triangle_face_ids = Some(vec![1, 2]);
    mesh
}

/// A GENUINE s89 EAR (the drill class the flapclean must KEEP
/// eating): the thin ear lies INSIDE the keeper's wedge — real
/// region overlap, REAL-sized via the keeper. Compact proportions:
/// h = 0.002, th ≈ 0.0041 « res_tol 0.0045 (the ear test fires).
fn genuine_ear_mesh() -> TriangleMesh {
    let mut mesh = TriangleMesh::new();
    let a = mesh.add_vertex(Point3d::new(0.0, 0.0, 0.0));
    let b = mesh.add_vertex(Point3d::new(0.0715, 0.0, 0.0));
    let p = mesh.add_vertex(Point3d::new(0.05, 1.7, 0.0)); // fat keeper apex
    let k = mesh.add_vertex(Point3d::new(0.035, 0.002, 0.0)); // the ear's apex INSIDE the keeper's wedge
    mesh.add_triangle(a, b, k); // thin ear (fid 1)
    mesh.add_triangle(b, a, p); // fat keeper (fid 2)
    mesh.triangle_face_ids = Some(vec![1, 2]);
    mesh
}

/// The unit containment discriminant (production mirror of
/// surf_exempt::phantom_fold).
#[test]
fn s154_regions_overlap_discriminates_foot_vs_duplicate() {
    let _g = S154_ENV_LOCK.lock().unwrap();
    // tangent foot: phantom (no overlap)
    {
        let m = tangent_foot_mesh();
        let t0 = m.triangles[0];
        let t1 = m.triangles[1];
        assert!(
            !winding_pair_regions_overlap(&m.vertices, &t0, &t1, 0, 1),
            "the tangent foot's wedges cover disjoint regions — phantom"
        );
    }
    // folded duplicate: overlapping
    {
        let m = folded_duplicate_mesh();
        let t0 = m.triangles[0];
        let t1 = m.triangles[1];
        assert!(
            winding_pair_regions_overlap(&m.vertices, &t0, &t1, 0, 1),
            "the folded duplicate's regions genuinely overlap"
        );
    }
}

/// The BFS guard: the tangent foot keeps its emission winding (no
/// manufactured flip); the legacy kill-switch (=0) reproduces the
/// s149-era manufactured flip bit-exactly.
#[test]
fn s154_bfs_guard_preserves_tangent_foot() {
    let _g = S154_ENV_LOCK.lock().unwrap();
    std::env::remove_var("DRAPPER_WINDING_TANGENT_GUARD");

    // default (guard ON): no flip — the foot stays manifold-correct.
    let mut m = tangent_foot_mesh();
    let before = m.triangles[1];
    fix_inconsistent_winding_with_tol(&mut m, 0.0043);
    assert_eq!(
        m.triangles[1], before,
        "the tangent foot must NOT be flipped (phantom — no region overlap)"
    );

    // kill-switch =0: the legacy BFS flips the foot (the manufactured
    // WINDING-FLIP the census counted as REAL debt).
    std::env::set_var("DRAPPER_WINDING_TANGENT_GUARD", "0");
    let mut m2 = tangent_foot_mesh();
    let legacy_before = m2.triangles[1];
    fix_inconsistent_winding_with_tol(&mut m2, 0.0043);
    assert_ne!(
        m2.triangles[1], legacy_before,
        "kill-switch =0 must reproduce the legacy manufactured flip"
    );
    std::env::remove_var("DRAPPER_WINDING_TANGENT_GUARD");
}

/// The BFS guard keeps repairing the GENUINE weld-flip (overlap).
#[test]
fn s154_bfs_guard_keeps_genuine_weld_flip() {
    let _g = S154_ENV_LOCK.lock().unwrap();
    std::env::remove_var("DRAPPER_WINDING_TANGENT_GUARD");

    let mut m = folded_duplicate_mesh();
    let before = m.triangles[1];
    fix_inconsistent_winding_with_tol(&mut m, 0.0043);
    assert_ne!(
        m.triangles[1], before,
        "the folded duplicate (real overlap) must still be flipped — the s115 repair"
    );
}

/// The res_tol REAL-size floor: sub-tolerance razor rims keep the
/// calibrated legacy flip (the Spit #31359 class).
#[test]
fn s154_bfs_subtol_razor_keeps_legacy_flip() {
    let _g = S154_ENV_LOCK.lock().unwrap();
    std::env::remove_var("DRAPPER_WINDING_TANGENT_GUARD");

    let mut m = razor_rim_mesh();
    let before = m.triangles[1];
    fix_inconsistent_winding_with_tol(&mut m, 0.0157);
    assert_ne!(
        m.triangles[1], before,
        "sub-tol razor rims (h « res_tol) keep the legacy flip — calibrated base"
    );

    // …while the SAME geometry at a res_tol BELOW the apex heights
    // earns the containment gate — and this razor pair's regions DO
    // overlap (the thin side's 25% representative falls inside the
    // fat side's wedge), so it flips here too. The floor PROTECTS the
    // sub-tol regime; it never forces a no-flip on its own.
    let mut m2 = razor_rim_mesh();
    let before2 = m2.triangles[1];
    fix_inconsistent_winding_with_tol(&mut m2, 0.0001);
    assert_ne!(
        m2.triangles[1], before2,
        "REAL-sized overlapping razor pair still flips (containment decides)"
    );
}

/// The flapclean phantom-foot exemption: the thin tangent-foot ply
/// (the ONLY rim coverage) is NOT eaten with the exemption on; the
/// kill-switch =0 reproduces the legacy s89 eating bit-exactly.
#[test]
fn s154_flapclean_exempts_phantom_foot() {
    let _g = S154_ENV_LOCK.lock().unwrap();
    std::env::remove_var("DRAPPER_FLAP_CONTAINMENT");

    // default (exemption ON): the ply survives.
    let mut m = thin_foot_ply_mesh();
    let n_before = m.triangles.len();
    let eaten = remove_cross_face_fold_flaps(&mut m, 0.0043);
    assert_eq!(
        m.triangles.len(),
        n_before,
        "the phantom tangent-foot ply must NOT be eaten (the only rim coverage)"
    );
    assert_eq!(eaten, 0);

    // kill-switch =0: the legacy s89 eats the ply (the measured
    // +299/#10211, +1188/drill, +231/Spit slit openings).
    std::env::set_var("DRAPPER_FLAP_CONTAINMENT", "0");
    let mut m2 = thin_foot_ply_mesh();
    let eaten2 = remove_cross_face_fold_flaps(&mut m2, 0.0043);
    assert_eq!(
        eaten2, 1,
        "kill-switch =0 must reproduce the legacy ear eating"
    );
    assert_eq!(m2.triangles.len(), n_before - 1);
    std::env::remove_var("DRAPPER_FLAP_CONTAINMENT");
}

/// The flapclean keeps eating the GENUINE overlapping ear (the drill
/// s89 class — REAL-sized, real overlap; drill census REAL 0 depends
/// on it).
#[test]
fn s154_flapclean_keeps_genuine_ear() {
    let _g = S154_ENV_LOCK.lock().unwrap();
    std::env::remove_var("DRAPPER_FLAP_CONTAINMENT");

    let mut m = genuine_ear_mesh();
    let n_before = m.triangles.len();
    let eaten = remove_cross_face_fold_flaps(&mut m, 0.0045);
    assert_eq!(
        eaten, 1,
        "the genuine overlapping ear must still be eaten (drill census REAL 0 gate)"
    );
    assert_eq!(m.triangles.len(), n_before - 1);
}
