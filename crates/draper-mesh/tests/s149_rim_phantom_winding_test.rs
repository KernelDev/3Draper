//! s149: PLANE EAR-NEEDLE CDT ARM + PHANTOM-FOLD REGION CONTAINMENT
//! + BAND PER-CELL WINDING (the SPEEDOMETER 45-bnd residual class,
//! trans BREP#63306 f1/f6 plates × f2/f7/f8 near-iso band strips).
//!
//! Class root chain (measured, s149-п.1а):
//!   1. earcut's ear-clipping on the plates' DENSE canonical rims
//!      (step ~0.0715) emits an EAR-NEEDLE WHEEL — every eaten ear is
//!      a triangle of three CONSECUTIVE rim points whose base chord
//!      is interior-shared with the next connector; each needle is a
//!      sub-resolution sliver (h=0.0012 < res_tol 0.0043).
//!   2. The s148 near-iso band strips attach near-coplanar blades
//!      (≤1° tilt) to the canonical rim points; the s89 flap-cleaner
//!      pairs each needle with its blade across the rim half-edge and
//!      EATS the needle — the plate's only rim coverage — opening the
//!      welded rim: 3 bnd per ear × 15 ears = the 45-bnd census
//!      (f7 26 + f1 12 + f2 4 + f6 3).
//!   3. The s100 bornfold split compounds it on tangent-blend seams:
//!      the "same-side apexes" LINE test admits blades whose WEDGE
//!      extends radially outside the planar face (measured: band
//!      apex r=4.375 INSIDE the plate disk but angularly outside the
//!      plate fan cell's sector) — zero REGION overlap, a PHANTOM
//!      fold — and the split unwelds healthy seams (clone bnd + new
//!      same-face flip pairs on the strips).
//!
//! s149 fix 1 — PLANE CDT ARM (kill-switch DRAPPER_PLANE_CDT=0): the
//! s88/s127/s139 CDT family's planar member in the converter: re-route
//! the emission to the constrained Delaunay when the legacy carries
//! ear-needles and the CDT is equal-rim + fully-clean + fewer needles
//! + fold-gated + s82-overlap-gated. The Delaunay flips dissolve the
//! ear wheel into proper rim fans — nothing for the flap-cleaner to
//! eat, the rims weld. (Covered by the corpus gates + the kill-switch
//! bit-exactness leg; the converter needs a STEP fixture for a unit
//! test.)
//!
//! s149 fix 2 — PHANTOM-FOLD REGION CONTAINMENT (kill-switch
//! DRAPPER_BORNFOLD_CONTAINMENT=0): in bornfold_scan, for
//! opposite-traversal solid-solid pairs, verify the OVERLAP claim
//! explicitly — the candidate's interior representative (25% from
//! the shared-edge midpoint toward its apex), projected onto the
//! partner's plane, must fall inside the partner triangle; overlap
//! exists when EITHER direction contains. Neither does → phantom →
//! exempt from the split.
//!
//! s149 REVERTED fix 3 — BAND PER-CELL WINDING: attempted at the
//! three two-pointer zipper sites + the three builder returns; the
//! SPEEDOMETER strips measured would_flip=0 (inert on the class),
//! the drill co-saved bands measured would_flip>0 and the flips
//! RESURRECTED 2 census REAL pairs (HOUSING (74,74)/(114,114)
//! winding classes, drill REAL 0→2) — measured-inert + regressive
//! → fully reverted. The 16 remaining SPEEDOMETER REAL pairs root
//! in the near-iso retry's out-and-back merged chain (the u-reversal
//! at the pinch junction folds the corridor cells ~177°) — the s150
//! candidate; the s142 global majority flip stays.

use draper_geometry::Point3d;
use draper_mesh::watertight::{
    remove_cross_face_fold_flaps, seam_bornfold_record, seam_bornfold_split,
};
use draper_mesh::TriangleMesh;
use std::sync::Mutex;

/// Env-var flips are process-global — serialize the env-manipulating
/// scenarios (the s98/s125/s146/s147/s148 pattern).
static S149_ENV_LOCK: Mutex<()> = Mutex::new(());

/// THE PHANTOM PAIR (the s100 split's false positive, the CDT-era
/// plate-rim-fan × band-blade class), in the MEASURED real proportions
/// (rim edge 0.0715, deep plate apex 1.7 in, band apex ~0.3 out and
/// ANGULARLY beyond the plate cell's narrow sector):
///   — shared rim edge A→B;
///   — the PLATE fan cell (A,B,P): P deep INSIDE the plate — a NARROW
///     angular sector between the A→P and B→P rays;
///   — the BLADE (B,A,K): K barely off the plate plane (~1° tilt →
///     >170° dihedral), same side of the A-B line as P (the line test
///     passes) but angularly beyond B — neither interior
///     representative (25% toward each apex) falls inside the other's
///     triangle: the blade's q passes the B-end of the rim edge,
///     the plate's q overshoots the blade's 0.3 reach. Zero region
///     overlap = a phantom fold.
fn phantom_pair_mesh() -> TriangleMesh {
    let mut mesh = TriangleMesh::new();
    let a = mesh.add_vertex(Point3d::new(0.0, 0.0, 0.0)); // rim point
    let b = mesh.add_vertex(Point3d::new(0.0715, 0.0, 0.0)); // rim point
    let p = mesh.add_vertex(Point3d::new(0.05, 1.7, 0.0)); // plate fan apex (deep inside)
    let k = mesh.add_vertex(Point3d::new(0.30, 0.30, -0.005)); // band blade apex (tilted, angularly beyond B)
    mesh.add_triangle(a, b, p); // plate fan cell (fid 1)
    mesh.add_triangle(b, a, k); // band blade (fid 2) — opposite traversal
    mesh.triangle_face_ids = Some(vec![1, 2]);
    mesh
}

/// A GENUINE cross-face fold-over: the thin ear lies INSIDE the
/// keeper's wedge (the s89 HEX_CAP_SCREW chamfer-ear class) — the
/// keeper's plane region covers the ear's representative, the split
/// must proceed (never-worsen on the genuine class).
fn genuine_overlap_mesh() -> TriangleMesh {
    let mut mesh = TriangleMesh::new();
    let a = mesh.add_vertex(Point3d::new(0.0, 0.0, 0.0));
    let b = mesh.add_vertex(Point3d::new(0.0715, 0.0, 0.0));
    let e = mesh.add_vertex(Point3d::new(0.035, 0.05, 0.0)); // the ear's apex INSIDE the keeper's wedge
    let k = mesh.add_vertex(Point3d::new(0.05, 1.7, 0.0)); // the fat keeper's apex far past
    mesh.add_triangle(a, b, e); // thin ear (fid 1)
    mesh.add_triangle(b, a, k); // fat keeper (fid 2)
    mesh.triangle_face_ids = Some(vec![1, 2]);
    mesh
}

/// THE NEEDLE PAIR (the s89 flap-cleaner's measured SPEEDOMETER food,
/// pre-CDT): the sub-resolution rim needle (three nearly-collinear
/// rim points, sagitta h=0.0012 < res_tol 0.0043) vs the near-coplanar
/// band blade. The flap-cleaner is UNTOUCHED by s149 — it still eats
/// the needle; the class is closed at the EMISSION (the CDT arm), not
/// by weakening the s89 pass.
fn needle_pair_mesh() -> TriangleMesh {
    let mut mesh = TriangleMesh::new();
    let a = mesh.add_vertex(Point3d::new(0.0, 0.0, 0.0)); // rim 125
    let b = mesh.add_vertex(Point3d::new(0.0715, 0.0, 0.0)); // rim 126
    let n = mesh.add_vertex(Point3d::new(0.0358, 0.0012, 0.0)); // rim 124 — the sagitta apex (thin)
    let k = mesh.add_vertex(Point3d::new(0.30, 0.30, -0.005)); // band blade (tilted ≤1°)
    mesh.add_triangle(a, b, n); // the needle (fid 1)
    mesh.add_triangle(b, a, k); // the blade (fid 2)
    mesh.triangle_face_ids = Some(vec![1, 2]);
    mesh
}

/// The phantom pair must be EXEMPT from the bornfold split: phase-1
/// records NOTHING (the containment guard rejects it at the scan), so
/// no clone split unwelds the healthy seam. Kill-switch =0 must
/// reproduce the s100 record (bit-exact legacy admission).
#[test]
fn s149_bornfold_containment_exempts_phantom_rim_pair() {
    let _g = S149_ENV_LOCK.lock().unwrap();

    // guard ON (default): the pair never reaches the record
    let mut mesh = phantom_pair_mesh();
    let planar: std::collections::HashSet<u64> = [1u64].into_iter().collect();
    let record = seam_bornfold_record(&mesh, 0.005, &planar, 1e-9);
    assert!(
        record.is_empty(),
        "phantom rim pair must not be recorded for split (got {} fingerprints)",
        record.len()
    );
    let n_split = seam_bornfold_split(&mut mesh, 0.005, &record, &planar, 1e-9, None);
    assert_eq!(n_split, 0);
    assert_eq!(mesh.triangles.len(), 2, "both triangles must survive");
    assert_eq!(mesh.vertices.len(), 4, "no clone vertex may be created");

    // kill-switch =0: bit-exact s100 — the LINE-side test admits the
    // pair and the record is non-empty. The env stays set until the
    // thread joins (remove-before-join races the closure).
    std::env::set_var("DRAPPER_BORNFOLD_CONTAINMENT", "0");
    let result = std::thread::spawn(|| {
        let mesh = phantom_pair_mesh();
        let planar: std::collections::HashSet<u64> = [1u64].into_iter().collect();
        let record = seam_bornfold_record(&mesh, 0.005, &planar, 1e-9);
        record.len()
    });
    let n = result.join().expect("thread");
    std::env::remove_var("DRAPPER_BORNFOLD_CONTAINMENT");
    assert!(n > 0, "kill-switch leg must reproduce the s100 record");
}

/// A genuine cross-face overlap (the ear inside the keeper's wedge)
/// must STILL be recorded and split — the containment guard never
/// blocks a real double coverage (never-worsen on s89/s100 classes).
#[test]
fn s149_bornfold_containment_keeps_genuine_overlap() {
    let _g = S149_ENV_LOCK.lock().unwrap();

    let mut mesh = genuine_overlap_mesh();
    let planar: std::collections::HashSet<u64> = std::collections::HashSet::new();
    let record = seam_bornfold_record(&mesh, 0.01, &planar, 1e-9);
    assert!(
        !record.is_empty(),
        "the genuine in-wedge overlap must stay splittable"
    );
    let n_split = seam_bornfold_split(&mut mesh, 0.01, &record, &planar, 1e-9, None);
    assert_eq!(n_split, 1, "the split must fire exactly once");
}

/// The flap-cleaner (s89) is untouched by s149: a sub-resolution
/// cross-face ear whose keeper geometry qualifies is still removed —
/// documented on the measured needle-pair topology (the pre-CDT
/// SPEEDOMETER mechanism; post-CDT the plates no longer emit
/// needles, so the pair class disappears at the source).
#[test]
fn s149_flapclean_untouched_still_eats_subresolution_needles() {
    let _g = S149_ENV_LOCK.lock().unwrap();

    let mut mesh = needle_pair_mesh();
    let n = remove_cross_face_fold_flaps(&mut mesh, 0.0043);
    assert_eq!(n, 1, "s89 semantics unchanged: the thin needle is eaten");
    assert_eq!(mesh.triangles.len(), 1, "the blade keeper survives");
}

/// The s89 pass must NOT touch the fat phantom pair: neither triangle
/// is sub-resolution (both thicknesses far above res_tol) — the pair
/// was never flap-cleaner food, only bornfold-split food.
#[test]
fn s149_flapclean_ignores_fat_phantom_pair() {
    let _g = S149_ENV_LOCK.lock().unwrap();

    let mut mesh = phantom_pair_mesh();
    let n = remove_cross_face_fold_flaps(&mut mesh, 0.005);
    assert_eq!(n, 0, "no sub-resolution ear in the fat phantom pair");
    assert_eq!(mesh.triangles.len(), 2);
}
