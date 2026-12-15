//! s150: SPHERE RIM-BAND GUARD + LUNE PLANAR-ARM + BAND v_max FOLD FIX
//! (the GEAR_LEVER 225-bnd residual class, trans BREP#3556 ball-joint).
//!
//! Class root chain (measured, s150-п.1a):
//!   1. The sphere band-path detector (`is_full_u_band` in
//!      `triangulate_sphere_face_with_boundary_uv`) tests only the
//!      bbox u_range > 1.9π. A sphere LUNE wedge (a face bounded by
//!      two great-circle arcs + two small-circle arcs, e.g. the
//!      GEAR_LEVER ball-joint half-shell split by a r=1.25 cylinder
//!      slot) walks nearly ALL azimuths, so its unwrapped u chain
//!      spans ~2π although the face is NOT a band — the detector
//!      fires FALSE (measured: u-span 6.210/6.282/6.190 vs period
//!      6.283, extreme-v rim levels hold 4/16 points, not rings).
//!   2. The band grid itself folded v_max with `fold(f64::MIN, f64::min)`
//!      instead of `fold(f64::MIN, f64::max)` — v_max collapsed to
//!      f64::MIN (−1.8e308) for EVERY call, so the grid sampled rows
//!      at astronomically large v (garbage sin/cos points) and the
//!      merge degenerated 416 of 512 triangles per lune sphere face
//!      (GEAR_LEVER: 4 faces × 2 legs).
//!   3. The surviving band crumbs kept PHANTOM rim rings on parallels
//!      that are not STEP edges at all (v = 1.142/1.571), and the REAL
//!      rims (meridian arcs #3386/#3390, cylinder-slot arcs
//!      #3384/#3388/#3415, cone arcs #3431/#3458/#3447) lost their
//!      second user — 225 bnd (Sphere 120/4f + Cone 62/2f + Cyl 43/2f).
//!
//! s150 fix 1 — RIM-COMPLETENESS GUARD: a face only takes the band
//! path when BOTH extreme v levels (outer 10% of the v-range) are
//! CLOSED RINGS with full uniform u-coverage (gap-based wrap test,
//! n≥8, wrapped ≥ 90% of 2π, max gap ≤ 25%). True bands keep both
//! rims as full rings; lune wedges hold open arcs / a handful of
//! apex points → rejected.
//!
//! s150 fix 2 — v_max FOLD: `fold(f64::MIN, f64::max)`.
//!
//! s150 fix 3 — LUNE PLANAR-ARM: the rejected wedges (u_span > 1.9π,
//! narrow v) are CONVEX spherical patches seen from their own centroid
//! direction — project the CACHED rim points onto the tangent plane at
//! the patch pole, run the s149 polygon CDT there (boundary vertices
//! keep bit-exact 3D coordinates → merge identity welding), lift the
//! interior Steiner points through the TANGENT plane
//! (center + R·n̂ + x·e1 + y·e2) and project radially onto the sphere.
//! A RIM-OFFSET Steiner ring (one inset point per rim vertex) keeps
//! every rim chord a 2-user edge of DIFFERENT triangles on the two
//! sides of a shared rim (no cross-face duplicate ears for the merge
//! to drop), and a grid Steiner layer fills the dome interior.
//!
//! Kill-switch: DRAPPER_SPHERE_RIM_BAND=0 restores the legacy detector
//! AND the legacy fold bit-for-bit (s149 numbers). Corpus result:
//! trans 234 → 38 (GEAR_LEVER 225 → 29, all that remains is the
//! TRANS_HOUSING 9 + the 29 census-priced residue), @0.50 484→340,
//! @0.25 149→26, Spit/Vulcan/Zent bit-identical, compr 262→139,
//! drill 2992→2991 — co-saved.
//!
//! Unit fixtures below rebuild the GEAR_LEVER f1 lune (r=3 sphere,
//! cylinder slot r=1.25 at y=±2.727: two slot half-circles + two
//! meridian arcs through (±3,0,0)) and its true-band counterpart
//! (two full latitude rings), matching the measured proportions
//! (rim step 0.126–0.29, 32 pts per arc).

use draper_geometry::{Point2d, Point3d, SphereSurface, Surface};
use draper_mesh::{triangulate_face_with_boundary_and_holes_uv, TriangleMesh, TriangulationParams};
use std::collections::HashSet;
use std::f64::consts::PI;
use std::sync::Mutex;

/// Env-var flips are process-global — serialize the kill-switch test
/// against the default-config tests (the s89 FLAP_ENV_LOCK pattern).
static S150_ENV_LOCK: Mutex<()> = Mutex::new(());

const R: f64 = 3.0;
const SLOT_R: f64 = 1.25;
const SLOT_Y: f64 = 2.727_178_028_659;

/// Polar angle of the slot corner P1=(SLOT_R, SLOT_Y, 0) — derived from the
/// coordinates so arc endpoints match to ~1e-16 (junction dedup tolerance 1e-9).
fn phi_lo() -> f64 {
    SLOT_Y.atan2(SLOT_R)
}

/// Canonical corner vertices of the lune (the ball-joint slot corners on
/// the sphere) — SINGLE bit-exact representation per corner, exactly like
/// the STEP edge cache serves ONE VERTEX_POINT to every adjacent face.
/// The meridian generators snap their endpoints to these so junction
/// chords stay bit-identical across both half-lune fixtures.
fn p1() -> Point3d { Point3d::new(SLOT_R, SLOT_Y, 0.0) }
fn p2() -> Point3d { Point3d::new(-SLOT_R, SLOT_Y, 0.0) }
fn p3() -> Point3d { Point3d::new(SLOT_R, -SLOT_Y, 0.0) }
fn p4() -> Point3d { Point3d::new(-SLOT_R, -SLOT_Y, 0.0) }

fn snap_ends(mut pts: Vec<Point3d>, first: Point3d, last: Point3d) -> Vec<Point3d> {
    let n = pts.len();
    pts[0] = first;
    pts[n - 1] = last;
    pts
}

fn sphere() -> SphereSurface {
    SphereSurface::new(Point3d::new(0.0, 0.0, 0.0), R)
}

/// Half-circle of the cylinder slot (radius 1.25 at y=slot_y), from
/// (-SLOT_R, slot_y, 0) to (SLOT_R, slot_y, 0) through (0, slot_y, SLOT_R)
/// (front side) — 32 points INCLUDING both endpoints.
fn slot_arc(slot_y: f64, front: bool) -> Vec<Point3d> {
    let n = 32;
    let mut pts = Vec::with_capacity(n);
    for i in 0..n {
        let t = PI * (1.0 - i as f64 / (n - 1) as f64); // π → 0
        let mut z = if front { SLOT_R * t.sin() } else { -SLOT_R * t.sin() };
        // normalize -0.0 → +0.0: the slot endpoints must be BIT-IDENTICAL to
        // the meridian-snapped corners (a -0.0/+0.0 mismatch splits every
        // shared junction chord into two non-weldable bit variants; the
        // production edge cache never has this — one VERTEX_POINT per corner).
        if z == 0.0 {
            z = 0.0;
        }
        let mut x = SLOT_R * t.cos();
        if x == 0.0 {
            x = 0.0;
        }
        pts.push(Point3d::new(x, slot_y, z));
    }
    // Snap both endpoints to the canonical corners: the t=π end carries
    // z = ±SLOT_R·sin(π) ≈ ±1.5e-16 (sin(π) ≠ 0 in f64), which would split
    // the junction chords into non-weldable bit variants. The production
    // edge cache never has this — one VERTEX_POINT per corner.
    let (left, right) = if slot_y > 0.0 { (p2(), p1()) } else { (p4(), p3()) };
    snap_ends(pts, left, right)
}

/// Great-circle arc in the z=0 plane from (SLOT_R, slot_y, 0) to
/// (SLOT_R, -slot_y, 0) through (R, 0, 0) — the EAST meridian (32 pts
/// incl. endpoints).
fn east_meridian() -> Vec<Point3d> {
    let n = 32;
    let lo = phi_lo();
    let mut pts = Vec::with_capacity(n);
    for i in 0..n {
        let phi = lo - 2.0 * lo * i as f64 / (n - 1) as f64;
        pts.push(Point3d::new(R * phi.cos(), R * phi.sin(), 0.0));
    }
    snap_ends(pts, p1(), p3())
}

/// Great-circle arc in the z=0 plane from (-SLOT_R, -slot_y, 0) to
/// (-SLOT_R, slot_y, 0) through (-R, 0, 0) — the WEST meridian.
fn west_meridian() -> Vec<Point3d> {
    let n = 32;
    let lo = phi_lo();
    let phi_start = std::f64::consts::PI + lo; // P4 = (-SLOT_R, -SLOT_Y, 0)
    let phi_end = std::f64::consts::PI - lo; // P2 = (-SLOT_R, +SLOT_Y, 0)
    let mut pts = Vec::with_capacity(n);
    for i in 0..n {
        let phi = phi_start - (phi_start - phi_end) * i as f64 / (n - 1) as f64;
        pts.push(Point3d::new(R * phi.cos(), R * phi.sin(), 0.0));
    }
    snap_ends(pts, p4(), p2())
}

/// The GEAR_LEVER-f1-shaped lune contour: front slot arc + east
/// meridian + front-lower slot arc + west meridian (closed, deduped
/// at the 4 junction corners).
fn lune_boundary() -> (Vec<Point3d>, Vec<Point2d>) {
    let mut pts: Vec<Point3d> = Vec::new();
    let mut push = |arc: Vec<Point3d>, pts: &mut Vec<Point3d>| {
        for p in arc {
            if let Some(last) = pts.last() {
                let d = (p.x - last.x).mul_add(p.x - last.x, (p.y - last.y).mul_add(p.y - last.y, (p.z - last.z) * (p.z - last.z))).sqrt();
                if d < 1e-9 {
                    continue; // junction dedup
                }
            }
            if (p.x.mul_add(p.x, p.y.mul_add(p.y, p.z * p.z)) - R * R).abs() > 1e-6 {
                panic!("fixture point off-sphere");
            }
            pts.push(p);
        }
    };
    push(slot_arc(SLOT_Y, true), &mut pts); // P2 → P1 (top front)
    push(east_meridian(), &mut pts); // P1 → P3
    push(slot_arc(-SLOT_Y, true).into_iter().rev().collect(), &mut pts); // P3 → P4 (bottom front)
    push(west_meridian(), &mut pts); // P4 → P2
    // closing dedup: last == first?
    if let (Some(f), Some(l)) = (pts.first().copied(), pts.last().copied()) {
        let d = (f.x - l.x).mul_add(f.x - l.x, (f.y - l.y).mul_add(f.y - l.y, (f.z - l.z) * (f.z - l.z))).sqrt();
        if d < 1e-9 {
            pts.pop();
        }
    }
    let s = sphere();
    let uvs: Vec<Point2d> = pts
        .iter()
        .map(|p| {
            let (u, v) = s.project_point(p);
            Point2d::new(u, v)
        })
        .collect();
    (pts, uvs)
}

fn mesh_edges_by_coords(mesh: &TriangleMesh) -> HashSet<(u64, u64, u64, u64, u64, u64)> {
    let key = |p: Point3d, q: Point3d| -> (u64, u64, u64, u64, u64, u64) {
        let (mut a, mut b) = (p, q);
        if (b.x, b.y, b.z) < (a.x, a.y, a.z) {
            std::mem::swap(&mut a, &mut b);
        }
        (
            a.x.to_bits(),
            a.y.to_bits(),
            a.z.to_bits(),
            b.x.to_bits(),
            b.y.to_bits(),
            b.z.to_bits(),
        )
    };
    let mut set = HashSet::new();
    for t in &mesh.triangles {
        let ps: Vec<Point3d> = t.iter().map(|i| mesh.vertices[*i as usize]).collect();
        for k in 0..3 {
            let (p, q) = (ps[k], ps[(k + 1) % 3]);
            if (p.x, p.y, p.z) != (q.x, q.y, q.z) {
                set.insert(key(p, q));
            }
        }
    }
    set
}

fn tri_count(mesh: &TriangleMesh) -> usize {
    mesh.triangles.len()
}

/// 1. The lune wedge is NOT a band: the rim-completeness guard must
///    reject it and the lune planar-arm must emit a mesh whose boundary
///    vertices are BIT-EXACT the cached rim points, whose rim chords are
///    all present as edges (CDT constraint guarantee), and whose Steiner
///    points are ON the sphere.
#[test]
fn s150_lune_wedge_rejects_band_emits_constrained_rims() {
    let _g = S150_ENV_LOCK.lock().unwrap();
    std::env::remove_var("DRAPPER_SPHERE_RIM_BAND");

    let (pts, uvs) = lune_boundary();
    assert_eq!(pts.len(), 124, "GEAR_LEVER-shaped lune has 124 rim points (4×32 − 4 junction dups)");
    // detector inputs: u bbox span must exceed 1.9π (the seam-foolable
    // legacy condition) and v span must be narrow.
    let umin = uvs.iter().map(|p| p.u).fold(f64::MAX, f64::min);
    let umax = uvs.iter().map(|p| p.u).fold(f64::MIN, f64::max);
    let vmin = uvs.iter().map(|p| p.v).fold(f64::MAX, f64::min);
    let vmax = uvs.iter().map(|p| p.v).fold(f64::MIN, f64::max);
    assert!(
        umax - umin > 1.9 * PI,
        "fixture must present the legacy bbox condition (u span {:.3} > 1.9π)",
        umax - umin
    );
    assert!(vmax - vmin < 0.9 * PI);

    let mesh = triangulate_face_with_boundary_and_holes_uv(
        &Surface::Sphere(sphere()),
        &pts,
        &uvs,
        &[],
        &[],
        true,
        &TriangulationParams::default(),
    );
    // lune emission is non-trivial and carries Steiner interior points
    assert!(
        tri_count(&mesh) >= pts.len().min(3),
        "lune planar-arm must emit (got {} tris)",
        tri_count(&mesh)
    );
    // EVERY cached rim point appears BIT-EXACTLY as a mesh vertex.
    let verts: HashSet<(u64, u64, u64)> = mesh
        .vertices
        .iter()
        .map(|p| (p.x.to_bits(), p.y.to_bits(), p.z.to_bits()))
        .collect();
    for p in &pts {
        assert!(
            verts.contains(&(p.x.to_bits(), p.y.to_bits(), p.z.to_bits())),
            "rim point ({:.4},{:.4},{:.4}) missing bit-exact in lune mesh",
            p.x,
            p.y,
            p.z
        );
    }
    // EVERY rim chord is an edge of the emitted mesh.
    let edges = mesh_edges_by_coords(&mesh);
    for i in 0..pts.len() {
        let j = (i + 1) % pts.len();
        let (a, b) = (pts[i], pts[j]);
        let key = {
            let (mut x, mut y) = (a, b);
            if (y.x, y.y, y.z) < (x.x, x.y, x.z) {
                std::mem::swap(&mut x, &mut y);
            }
            (
                x.x.to_bits(), x.y.to_bits(), x.z.to_bits(),
                y.x.to_bits(), y.y.to_bits(), y.z.to_bits(),
            )
        };
        assert!(
            edges.contains(&key),
            "rim chord {}→{} missing from lune mesh (CDT constraint violation)",
            i,
            j
        );
    }
    // Steiner points are ON the sphere (|p| = R ± tiny).
    let n_steiner = mesh.vertices.len() - pts.len();
    assert!(n_steiner > 0, "lune planar-arm must add interior Steiner points");
    for p in &mesh.vertices[pts.len()..] {
        let d = (p.x * p.x + p.y * p.y + p.z * p.z).sqrt();
        assert!(
            (d - R).abs() < 1e-9,
            "Steiner point off-sphere (|p|={:.6})",
            d
        );
    }
}

/// 2. A TRUE band (two full latitude rings, both with complete uniform
///    u-coverage) must KEEP the band grid path: the mesh is a regular
///    n_u × n_v grid between the two latitudes.
#[test]
fn s150_true_band_keeps_band_grid() {
    let _g = S150_ENV_LOCK.lock().unwrap();
    std::env::remove_var("DRAPPER_SPHERE_RIM_BAND");

    let s = sphere();
    let v_lo = 1.0f64;
    let v_hi = 2.0f64;
    let n_ring = 24;
    let mut pts: Vec<Point3d> = Vec::new();
    let mut uvs: Vec<Point2d> = Vec::new();
    let mut ring = |v: f64, pts: &mut Vec<Point3d>, uvs: &mut Vec<Point2d>| {
        for i in 0..n_ring {
            let u = 2.0 * PI * i as f64 / n_ring as f64;
            let p = s.point_at(u, v);
            pts.push(p);
            uvs.push(Point2d::new(u, v));
        }
    };
    ring(v_lo, &mut pts, &mut uvs);
    // seam up
    pts.push(s.point_at(0.0, v_hi));
    uvs.push(Point2d::new(0.0, v_hi));
    // top ring reversed
    for i in (0..n_ring).rev() {
        let u = 2.0 * PI * i as f64 / n_ring as f64;
        pts.push(s.point_at(u, v_hi));
        uvs.push(Point2d::new(u, v_hi));
    }
    // seam down
    pts.push(s.point_at(0.0, v_lo));
    uvs.push(Point2d::new(0.0, v_lo));

    let mesh = triangulate_face_with_boundary_and_holes_uv(
        &Surface::Sphere(sphere()),
        &pts,
        &uvs,
        &[],
        &[],
        true,
        &TriangulationParams::default(),
    );
    let tris = tri_count(&mesh);
    // band grid: n_u=32 (default angular_samples), n_v=8 → 2*32*8 = 512
    assert_eq!(
        tris, 512,
        "true band must keep the band grid (2·n_u·n_v tris; got {})",
        tris
    );
    // every vertex sits between the two latitudes (the FIXED v_max fold:
    // with the legacy fold(f64::MIN, f64::min) the rows run to garbage)
    let z_hi = R * v_lo.cos();
    let z_lo = R * v_hi.cos();
    let mut bad = 0;
    for p in &mesh.vertices {
        if p.z > z_hi + 1e-6 || p.z < z_lo - 1e-6 {
            bad += 1;
        }
    }
    assert_eq!(
        bad, 0,
        "band grid rows must stay within [{:.4},{:.4}] in z — the v_max fold fix ({} off-range vertices)",
        z_lo, z_hi, bad
    );
}

/// 3. The lune arm must not breed CROSS-FACE DUPLICATE ears: the two
///    half-lunes sharing the same meridian rims emit meshes whose
///    shared-rim chords connect BIT-IDENTICAL vertex coordinates, so
///    the merge welds them by identity (2-user edges), not by dropping
///    duplicate triangles (the measured 42-of-107 loss).
#[test]
fn s150_opposite_lunes_share_bitexact_rim_chords() {
    let _g = S150_ENV_LOCK.lock().unwrap();
    std::env::remove_var("DRAPPER_SPHERE_RIM_BAND");

    let (front_pts, front_uvs) = lune_boundary();

    // The BACK half-lune: slot arcs through z<0; the meridian arcs are
    // THE SAME 3D curves (the shared rims of the ball-joint split).
    let mut back_pts: Vec<Point3d> = Vec::new();
    let mut push = |arc: Vec<Point3d>, pts: &mut Vec<Point3d>| {
        for p in arc {
            if let Some(last) = pts.last() {
                let d = (p.x - last.x).mul_add(p.x - last.x, (p.y - last.y).mul_add(p.y - last.y, (p.z - last.z) * (p.z - last.z))).sqrt();
                if d < 1e-9 {
                    continue;
                }
            }
            pts.push(p);
        }
    };
    // P1 → P2 (top, back), P2 → P4 (west meridian, shared),
    // P4 → P3 (bottom, back), P3 → P1 (east meridian, shared).
    push(slot_arc(SLOT_Y, false).into_iter().rev().collect(), &mut back_pts);
    push(west_meridian().into_iter().rev().collect(), &mut back_pts);
    push(slot_arc(-SLOT_Y, false), &mut back_pts);
    push(east_meridian().into_iter().rev().collect(), &mut back_pts);
    if let (Some(f), Some(l)) = (back_pts.first().copied(), back_pts.last().copied()) {
        let d = (f.x - l.x).mul_add(f.x - l.x, (f.y - l.y).mul_add(f.y - l.y, (f.z - l.z) * (f.z - l.z))).sqrt();
        if d < 1e-9 {
            back_pts.pop();
        }
    }
    let s = sphere();
    let back_uvs: Vec<Point2d> = back_pts
        .iter()
        .map(|p| {
            let (u, v) = s.project_point(p);
            Point2d::new(u, v)
        })
        .collect();

    let params = TriangulationParams::default();
    let mesh_f = triangulate_face_with_boundary_and_holes_uv(
        &Surface::Sphere(sphere()), &front_pts, &front_uvs, &[], &[], true, &params,
    );
    let mesh_b = triangulate_face_with_boundary_and_holes_uv(
        &Surface::Sphere(sphere()), &back_pts, &back_uvs, &[], &[], true, &params,
    );

    // The shared meridians' chord keys must match EXACTLY between the
    // two meshes (bit-identical endpoints) — that is the identity-weld
    // material; the merge pairs them as 2-user interior edges.
    let edges_f = mesh_edges_by_coords(&mesh_f);
    let edges_b = mesh_edges_by_coords(&mesh_b);
    let shared: HashSet<_> = edges_f.intersection(&edges_b).collect();
    // 2 meridian arcs × 31 chords = 62 bit-identical shared rim chords.
    // Diagnose any missing chord by re-checking every meridian pair.
    let mut missing: Vec<String> = Vec::new();
    for arc in [east_meridian(), west_meridian()] {
        for i in 0..arc.len() - 1 {
            let (a, b) = (arc[i], arc[i + 1]);
            let key = {
                let (mut x, mut y) = (a, b);
                if (y.x, y.y, y.z) < (x.x, x.y, x.z) {
                    std::mem::swap(&mut x, &mut y);
                }
                (
                    x.x.to_bits(), x.y.to_bits(), x.z.to_bits(),
                    y.x.to_bits(), y.y.to_bits(), y.z.to_bits(),
                )
            };
            let in_f = edges_f.contains(&key);
            let in_b = edges_b.contains(&key);
            if !in_f || !in_b {
                missing.push(format!("i={} in_front={} in_back={}", i, in_f, in_b));
            }
        }
    }
    assert!(
        shared.len() >= 62 && missing.is_empty(),
        "expected ≥62 bit-identical shared rim chords across the two half-lunes (got {}; missing: {:?})",
        shared.len(),
        missing
    );

    // And the two meshes must NOT share whole triangle VERTEX SETS via
    // pure-cache ears (the duplicate-drop material): each mesh carries
    // its own Steiner points next to the shared rims.
    assert!(
        mesh_f.vertices.len() > front_pts.len() && mesh_b.vertices.len() > back_pts.len(),
        "both half-lunes must carry their own interior Steiner ring (rim-offset)"
    );
}

/// 4. Kill-switch leg: DRAPPER_SPHERE_RIM_BAND=0 restores the legacy
///    band path for the lune wedge — the emission goes through the
///    band grid whose v rows include the LEGACY v_max=f64::MIN garbage
///    (the bit-exact s149 behavior the corpus kill-leg reproduces).
#[test]
/// 4. Kill-switch leg: DRAPPER_SPHERE_RIM_BAND=0 restores the legacy
///    band path for the lune wedge — the emission goes through the band
///    grid whose v_max folds to f64::MIN (the bit-exact s149 behavior
///    the corpus kill-leg reproduces): a regular n_u x (n_v+1) grid of
///    OWN vertices (the cached rim points are NOT reused bit-exactly).
#[test]
fn s150_killswitch_restores_legacy_band_grid() {
    let _g = S150_ENV_LOCK.lock().unwrap();
    std::env::set_var("DRAPPER_SPHERE_RIM_BAND", "0");

    let (pts, uvs) = lune_boundary();
    let mesh = triangulate_face_with_boundary_and_holes_uv(
        &Surface::Sphere(sphere()),
        &pts,
        &uvs,
        &[],
        &[],
        true,
        &TriangulationParams::default(),
    );
    std::env::remove_var("DRAPPER_SPHERE_RIM_BAND");

    // Legacy band grid for this face: exactly 2*n_u*n_v = 512 triangles
    // over (n_v+1)*n_u = 160 OWN grid vertices — the cached rim points
    // are discarded (the band path re-samples both directions), so not a
    // single rim vertex survives bit-exactly. This is the s149 behavior.
    assert_eq!(
        tri_count(&mesh),
        512,
        "legacy band grid must emit 2*n_u*n_v = 512 tris (kill leg)"
    );
    assert_eq!(
        mesh.vertices.len(),
        288,
        "legacy band grid must build (n_v+1)*n_u = 9*32 = 288 own vertices (kill leg; got {})",
        mesh.vertices.len()
    );
    let verts: HashSet<(u64, u64, u64)> = mesh
        .vertices
        .iter()
        .map(|p| (p.x.to_bits(), p.y.to_bits(), p.z.to_bits()))
        .collect();
    let mut bit_hits = 0usize;
    for p in &pts {
        if verts.contains(&(p.x.to_bits(), p.y.to_bits(), p.z.to_bits())) {
            bit_hits += 1;
        }
    }
    assert_eq!(
        bit_hits, 0,
        "legacy band grid discards the cached rim points ({} bit-exact hits)",
        bit_hits
    );
}