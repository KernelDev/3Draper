//! s151: SPHERE POLAR SECTOR FAN (the GEAR_LEVER f7/f8 wrap-lune residual
//! class, trans BREP#3556 second ball head).
//!
//! Class root (measured, s151-п.1a): the s150 LUNE PLANAR-ARM projects the
//! cached rim onto the tangent plane at the patch centroid direction and
//! assumes the patch is a CONVEX spherical cap seen from that direction.
//! The f7/f8 lunes are HALF of a BIG polar cap (165.8° around the −Y
//! pole — the cone cut circle lies 14.3° from the +Y pole): their rims
//! are [two arcs of ONE great circle through the far pole P] + [one
//! constant-θ cut arc], and the pole P lies INSIDE the patch's own
//! tangent region — the tangent-plane projection FOLDS along the great
//! circle (rim polar angles from the centroid exceed 90°). Measured
//! fallout: 21 bnd chords + 36 non-manifold 4-user chords per lune —
//! the rim-offset Steiner ring of the folded boundary lands ON the
//! meridian circle (f7-only vertices between rim points) and the two
//! mirror lunes emit mismatched chord networks that the merge/repair
//! resolves asymmetrically.
//!
//! s151 fix — POLAR SECTOR FAN: detect the [same-great-circle chains +
//! constant-θ cut arc] rim structure (detect_sphere_polar_sector) and
//! emit the patch as an apex fan + φ-zipper quad strips in the polar
//! frame of the cut-plane normal â. All RIM geometry is bit-exact from
//! the edge cache: the apex vertex, both chain polylines (side rays),
//! and the cut-arc polyline (outer ring). Interior ring points sit at
//! uniform unwrapped φ with the s150 2×median-rim-step convention.
//! The two mirror lunes share the same great-circle chains bit-for-bit,
//! so their fan side rays weld identity-perfectly; the outer rings weld
//! with the neighbouring cut faces (cone/cylinder) through the edge
//! cache. Sub-switch DRAPPER_SPHERE_SECTOR_FAN=0 restores the s150
//! planar-arm-only behavior; the family switch DRAPPER_SPHERE_RIM_BAND=0
//! restores s149. Corpus result: trans 38 → 17 (GEAR_LEVER 29 → 8:
//! f7 21 → 0 WATERTIGHT, f1/f4 slot-apex 4+4 remain).
//!
//! Fixtures rebuild the GEAR_LEVER f7/f8 pair (r=2 sphere at
//! (0,−22,0), cone cut circle r=0.493156 at y=−20.061754, meridians of
//! the z=0 great circle through the pole (0,−24,0)).

use draper_geometry::{Point2d, Point3d, SphereSurface, Surface};
use draper_mesh::{triangulate_face_with_boundary_and_holes_uv, TriangleMesh, TriangulationParams};
use std::collections::HashSet;
use std::f64::consts::PI;
use std::sync::Mutex;

/// Env-var flips are process-global — serialize the kill-switch test
/// against the default-config tests (the s89 FLAP_ENV_LOCK pattern).
static S151_ENV_LOCK: Mutex<()> = Mutex::new(());

const R: f64 = 2.0;
const CUT_R: f64 = 0.493_156_063_002_4;
const CUT_CY: f64 = -20.061_754_118_4;
const POLE_Y: f64 = -24.0;

fn sphere() -> SphereSurface {
    SphereSurface::new(Point3d::new(0.0, -22.0, 0.0), R)
}

/// Canonical shared vertices — ONE bit-exact representation per junction,
/// exactly like the STEP edge cache serves ONE VERTEX_POINT per corner.
fn e1() -> Point3d {
    Point3d::new(CUT_R, CUT_CY, 0.0)
}
fn e2() -> Point3d {
    Point3d::new(-CUT_R, CUT_CY, 0.0)
}
fn pole() -> Point3d {
    Point3d::new(0.0, POLE_Y, 0.0)
}

fn snap_ends(mut pts: Vec<Point3d>, first: Point3d, last: Point3d) -> Vec<Point3d> {
    let n = pts.len();
    pts[0] = first;
    pts[n - 1] = last;
    pts
}

/// East meridian arc of the z=0 great circle: E1 → (R,−22,0) → P
/// (165.77° — the same proportions as the STEP face, 32 pts incl. ends).
fn east_meridian() -> Vec<Point3d> {
    let n = 32;
    let a_e1 = (CUT_CY + 22.0).atan2(CUT_R); // azimuth of E1 ≈ 1.3209
    let a_p = -PI / 2.0; // azimuth of the pole
    let mut pts = Vec::with_capacity(n);
    for i in 0..n {
        // azimuth from E1 (a_e1) DOWN through 0 (east equator) to a_p —
        // the chain is NOT uniformly sampled in azimuth; the STEP edge
        // cache samples the circle by arc length, which for a great
        // circle IS the azimuth. Uniform azimuth = uniform arc ✓.
        let a = a_e1 - (a_e1 - a_p) * i as f64 / (n - 1) as f64;
        pts.push(Point3d::new(R * a.cos(), -22.0 + R * a.sin(), 0.0));
    }
    snap_ends(pts, e1(), pole())
}

/// West meridian arc: P → (−R,−22,0) → E2.
fn west_meridian() -> Vec<Point3d> {
    let n = 32;
    let a_p = -PI / 2.0;
    let a_e2 = PI - (CUT_CY + 22.0).atan2(CUT_R); // azimuth of E2 ≈ 1.8207
    // the arc goes DOWN in azimuth from the pole: a_p → −π (west equator) → a_e2−2π
    let a_e2_unwrap = a_e2 - 2.0 * PI;
    let mut pts = Vec::with_capacity(n);
    for i in 0..n {
        let a = a_p - (a_p - a_e2_unwrap) * i as f64 / (n - 1) as f64;
        pts.push(Point3d::new(R * a.cos(), -22.0 + R * a.sin(), 0.0));
    }
    snap_ends(pts, pole(), e2())
}

/// Cut-circle half-arc: E2 → E1 through the given z-side, 16 pts incl. ends.
fn cut_arc(back: bool) -> Vec<Point3d> {
    let n = 16;
    let mut pts = Vec::with_capacity(n);
    for i in 0..n {
        let t = PI * (1.0 - i as f64 / (n - 1) as f64); // π → 0
        let z = if back { -CUT_R * t.sin() } else { CUT_R * t.sin() };
        let z = if z == 0.0 { 0.0 } else { z }; // normalize −0.0
        let x = CUT_R * t.cos();
        let x = if x == 0.0 { 0.0 } else { x };
        pts.push(Point3d::new(x, CUT_CY, z));
    }
    snap_ends(pts, e2(), e1())
}

/// The f7-shaped (back) or f8-shaped (front) sector contour:
/// E1 → east meridian → P → west meridian → E2 → cut arc → E1,
/// deduped at the 3 junction vertices.
fn sector_boundary(back: bool) -> (Vec<Point3d>, Vec<Point2d>) {
    let mut pts: Vec<Point3d> = Vec::new();
    let mut push = |arc: Vec<Point3d>, pts: &mut Vec<Point3d>| {
        for p in arc {
            if let Some(last) = pts.last() {
                let d = (p.x - last.x).mul_add(p.x - last.x, (p.y - last.y).mul_add(p.y - last.y, (p.z - last.z) * (p.z - last.z))).sqrt();
                if d < 1e-9 {
                    continue; // junction dedup
                }
            }
            let dx = p.x;
            let dy = p.y + 22.0;
            let dz = p.z;
            if (dx.mul_add(dx, dy.mul_add(dy, dz * dz)) - R * R).abs() > 1e-6 {
                panic!("fixture point off-sphere: {:?}", p);
            }
            pts.push(p);
        }
    };
    push(east_meridian(), &mut pts); // E1 → P
    push(west_meridian(), &mut pts); // P → E2
    push(cut_arc(back), &mut pts); // E2 → E1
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

fn default_params() -> TriangulationParams {
    TriangulationParams::default()
}

/// Chord set of a mesh (undirected vertex-index pairs — but vertices here
/// are compared by BIT-IDENTICAL coordinates, mirroring the merge weld).
fn edge_keys_by_coords(mesh: &TriangleMesh) -> HashSet<(usize, usize)> {
    let mut keys = HashSet::new();
    for t in &mesh.triangles {
        for k in 0..3 {
            let a = t[k] as usize;
            let b = t[(k + 1) % 3] as usize;
            keys.insert(if a < b { (a, b) } else { (b, a) });
        }
    }
    keys
}

fn find_vertex(mesh: &TriangleMesh, p: &Point3d) -> Option<usize> {
    mesh.vertices
        .iter()
        .position(|q| q.x.to_bits() == p.x.to_bits() && q.y.to_bits() == p.y.to_bits() && q.z.to_bits() == p.z.to_bits())
}

/// 1. The back sector emits as a POLAR SECTOR fan: every rim chord of the
///    two meridian chains AND of the cut arc is a mesh edge (bit-exact rim
///    coverage — the s150 folded arm lost 21 of these per lune), and every
///    interior Steiner point lies ON the sphere.
#[test]
fn s151_sector_fan_emits_all_bitexact_rim_chords() {
    let _lock = S151_ENV_LOCK.lock().unwrap();
    let (pts, uvs) = sector_boundary(true);
    let mesh = triangulate_face_with_boundary_and_holes_uv(
        &Surface::Sphere(sphere()),
        &pts,
        &uvs,
        &[],
        &[],
        true,
        &default_params(),
    );
    assert!(mesh.triangles.len() >= 200, "expected a real fan, got {} tris", mesh.triangles.len());

    // every rim chord is an edge of the mesh
    let keys = edge_keys_by_coords(&mesh);
    let mut missing: Vec<(usize, usize)> = Vec::new();
    for i in 0..pts.len() {
        let j = (i + 1) % pts.len();
        let (ia, ib) = (find_vertex(&mesh, &pts[i]), find_vertex(&mesh, &pts[j]));
        match (ia, ib) {
            (Some(a), Some(b)) => {
                let k = if a < b { (a, b) } else { (b, a) };
                if !keys.contains(&k) {
                    missing.push((i, j));
                }
            }
            _ => panic!("rim vertex missing from the mesh (i={}, j={})", i, j),
        }
    }
    assert!(missing.is_empty(), "sector fan lost {} rim chords: {:?}", missing.len(), &missing[..missing.len().min(8)]);

    // every mesh vertex lies on the sphere (Steiners included)
    for v in &mesh.vertices {
        let d = (v.x.mul_add(v.x, (v.y + 22.0).mul_add(v.y + 22.0, v.z * v.z))).sqrt();
        assert!((d - R).abs() < 1e-9, "vertex off-sphere: {:?} |d-R|={:e}", v, (d - R).abs());
    }
}

/// 2. The fan is a MANIFOLD single cover: every mesh edge is used exactly
///    twice (interior) or exactly once (rim chords of the boundary
///    polyline); no edge has 3+ users (the s150 folded arm produced 36
///    non-manifold 4-user chords per lune on this class).
#[test]
fn s151_sector_fan_manifold_single_cover() {
    let _lock = S151_ENV_LOCK.lock().unwrap();
    let (pts, uvs) = sector_boundary(true);
    let mesh = triangulate_face_with_boundary_and_holes_uv(
        &Surface::Sphere(sphere()),
        &pts,
        &uvs,
        &[],
        &[],
        true,
        &default_params(),
    );
    let mut uses: std::collections::HashMap<(usize, usize), usize> = std::collections::HashMap::new();
    for t in &mesh.triangles {
        for k in 0..3 {
            let a = t[k] as usize;
            let b = t[(k + 1) % 3] as usize;
            let key = if a < b { (a, b) } else { (b, a) };
            *uses.entry(key).or_insert(0) += 1;
        }
    }
    let rim: HashSet<(usize, usize)> = {
        let mut set = HashSet::new();
        for i in 0..pts.len() {
            let j = (i + 1) % pts.len();
            let (ia, ib) = (find_vertex(&mesh, &pts[i]), find_vertex(&mesh, &pts[j]));
            match (ia, ib) {
                (Some(a), Some(b)) => {
                    set.insert(if a < b { (a, b) } else { (b, a) });
                }
                _ => panic!("rim vertex missing"),
            }
        }
        set
    };
    for (k, &u) in uses.iter() {
        if rim.contains(k) {
            assert_eq!(u, 1, "rim chord used {}×: {:?}", u, k);
        } else {
            assert_eq!(u, 2, "interior edge used {}× (non-manifold): {:?}", u, k);
        }
    }
}

/// 3. Mirror sectors (f7 back + f8 front) share BOTH meridian chains
///    bit-exactly: the fan side rays are identity-weldable (the merge
///    welding material — the s150 failure mode was mismatched chord
///    networks along these shared chains).
#[test]
fn s151_mirror_sectors_share_bitexact_chain_chords() {
    let _lock = S151_ENV_LOCK.lock().unwrap();
    let (pts_b, uvs_b) = sector_boundary(true);
    let (pts_f, uvs_f) = sector_boundary(false);
    let mesh_b = triangulate_face_with_boundary_and_holes_uv(&Surface::Sphere(sphere()), &pts_b, &uvs_b, &[], &[], true, &default_params());
    let mesh_f = triangulate_face_with_boundary_and_holes_uv(&Surface::Sphere(sphere()), &pts_f, &uvs_f, &[], &[], true, &default_params());

    // chords along the shared east+west meridians: take the z=0 rim points
    // of each mesh in azimuth order and verify the chord SETS intersect —
    // every shared-rim chord emitted by one side exists bit-identically
    // on the other (identity weld material).
    let chords_of = |mesh: &TriangleMesh, rim: &[Point3d]| -> HashSet<((i64, i64, i64), (i64, i64, i64))> {
        let bits = |p: &Point3d| (p.x.to_bits() as i64, p.y.to_bits() as i64, p.z.to_bits() as i64);
        let mut out = HashSet::new();
        for i in 0..rim.len() {
            let j = (i + 1) % rim.len();
            let on_z0 = |p: &Point3d| p.z == 0.0;
            if on_z0(&rim[i]) && on_z0(&rim[j]) {
                match (find_vertex(mesh, &rim[i]), find_vertex(mesh, &rim[j])) {
                    (Some(a), Some(b)) => {
                        let (va, vb) = (bits(&mesh.vertices[a]), bits(&mesh.vertices[b]));
                        out.insert(if va < vb { (va, vb) } else { (vb, va) });
                    }
                    _ => panic!("rim vertex missing"),
                }
            }
        }
        out
    };
    let cb = chords_of(&mesh_b, &pts_b);
    let cf = chords_of(&mesh_f, &pts_f);
    assert!(!cb.is_empty() && !cf.is_empty());
    let shared = cb.intersection(&cf).count();
    assert_eq!(shared, cb.len(), "back sector has {} chain chords not shared by the front sector (front has {})", cb.len() - shared, cf.len());
    assert_eq!(cf.len(), cb.len(), "mirror asymmetry: {} vs {} chain chords", cb.len(), cf.len());
}

/// 4. Kill-switch: DRAPPER_SPHERE_SECTOR_FAN=0 falls back to the s150 lune
///    planar arm — the emission still succeeds but differs from the fan
///    (and the family switch DRAPPER_SPHERE_RIM_BAND=0 restores the s149
///    legacy path — asserted by the s150 tests, not duplicated here).
#[test]
fn s151_killswitch_sector_fan_off_falls_back_to_planar_arm() {
    let _lock = S151_ENV_LOCK.lock().unwrap();
    std::env::set_var("DRAPPER_SPHERE_SECTOR_FAN", "0");
    let (pts, uvs) = sector_boundary(true);
    let mesh_off = triangulate_face_with_boundary_and_holes_uv(&Surface::Sphere(sphere()), &pts, &uvs, &[], &[], true, &default_params());
    std::env::remove_var("DRAPPER_SPHERE_SECTOR_FAN");
    let mesh_on = triangulate_face_with_boundary_and_holes_uv(&Surface::Sphere(sphere()), &pts, &uvs, &[], &[], true, &default_params());

    assert!(mesh_off.triangles.len() >= 100, "planar arm fallback failed: {} tris", mesh_off.triangles.len());
    assert!(mesh_on.triangles.len() >= 200, "sector fan off-leg broken: {} tris", mesh_on.triangles.len());
    assert_ne!(mesh_off.triangles.len(), mesh_on.triangles.len(), "kill-switch leg identical to the fan — switch dead?");
}

/// 5. s152 REFRESH: the r=3 first-head lune (the s150 f1 class) now
/// matches the s152 POLAR ANNULUS detector (its off-G rim has TWO
/// runs — the two slot cut arcs — where the s151 sector detector
/// demands exactly one) and is emitted by the ANNULUS FAN instead of
/// the s150 planar arm. The s150 invariant (bit-exact rim coverage)
/// carries over unchanged; the annulus emission is denser (ring strips
/// in the slot-axis polar frame). The planar-arm fallback itself is
/// asserted by the s152 test file (kill-switch + family legs).
#[test]
fn s152_r3_slot_lune_takes_annulus_fan() {
    let _lock = S151_ENV_LOCK.lock().unwrap();
    // f1-shaped lune: two cylinder-slot half circles at y=±2.727 (a SMALL
    // circle around the Y axis) + the east/west meridians of the z=0 great
    // circle through (±3,0,0) — the s150 fixture proportions.
    let r3 = SphereSurface::new(Point3d::new(0.0, 0.0, 0.0), 3.0);
    let slot_r = 1.25_f64;
    let slot_y = 2.727_178_028_659_f64;
    let mk_slot = |y: f64, front: bool| -> Vec<Point3d> {
        let n = 32;
        let mut pts = Vec::with_capacity(n);
        for i in 0..n {
            let t = PI * (1.0 - i as f64 / (n - 1) as f64);
            let z = if front { slot_r * t.sin() } else { -slot_r * t.sin() };
            let z = if z == 0.0 { 0.0 } else { z };
            let x = slot_r * t.cos();
            let x = if x == 0.0 { 0.0 } else { x };
            pts.push(Point3d::new(x, y, z));
        }
        let n_pts = pts.len();
        pts[0] = Point3d::new(-slot_r, y, 0.0);
        pts[n_pts - 1] = Point3d::new(slot_r, y, 0.0);
        pts
    };
    let mk_meridian = |west: bool| -> Vec<Point3d> {
        let n = 32;
        let lo = slot_y.atan2(slot_r);
        let mut pts = Vec::with_capacity(n);
        for i in 0..n {
            let phi = if west {
                let s = PI + lo;
                let e = PI - lo;
                s - (s - e) * i as f64 / (n - 1) as f64
            } else {
                lo - 2.0 * lo * i as f64 / (n - 1) as f64
            };
            pts.push(Point3d::new(3.0 * phi.cos(), 3.0 * phi.sin(), 0.0));
        }
        if west {
            pts[0] = Point3d::new(-slot_r, -slot_y, 0.0);
            pts[31] = Point3d::new(-slot_r, slot_y, 0.0);
        } else {
            pts[0] = Point3d::new(slot_r, slot_y, 0.0);
            pts[31] = Point3d::new(slot_r, -slot_y, 0.0);
        }
        pts
    };
    let mut pts: Vec<Point3d> = Vec::new();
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
    push(mk_slot(slot_y, true), &mut pts);
    push(mk_meridian(false), &mut pts);
    push(mk_slot(-slot_y, true).into_iter().rev().collect(), &mut pts);
    push(mk_meridian(true), &mut pts);
    if let (Some(f), Some(l)) = (pts.first().copied(), pts.last().copied()) {
        let d = (f.x - l.x).mul_add(f.x - l.x, (f.y - l.y).mul_add(f.y - l.y, (f.z - l.z) * (f.z - l.z))).sqrt();
        if d < 1e-9 {
            pts.pop();
        }
    }
    let uvs: Vec<Point2d> = pts
        .iter()
        .map(|p| {
            let (u, v) = r3.project_point(p);
            Point2d::new(u, v)
        })
        .collect();

    let mesh = triangulate_face_with_boundary_and_holes_uv(&Surface::Sphere(r3), &pts, &uvs, &[], &[], true, &default_params());
    assert!(mesh.triangles.len() >= 200, "annulus fan emission failed: {} tris", mesh.triangles.len());
    // rim-coverage invariant (the s150 guarantee carries over to the fan)
    let keys = edge_keys_by_coords(&mesh);
    for i in 0..pts.len() {
        let j = (i + 1) % pts.len();
        let (ia, ib) = (find_vertex(&mesh, &pts[i]), find_vertex(&mesh, &pts[j]));
        match (ia, ib) {
            (Some(a), Some(b)) => {
                let k = if a < b { (a, b) } else { (b, a) };
                assert!(keys.contains(&k), "r3 lune (annulus fan) lost rim chord ({}, {})", i, j);
            }
            _ => panic!("r3 rim vertex missing"),
        }
    }
}
