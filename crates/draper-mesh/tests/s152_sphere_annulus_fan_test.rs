//! s152: SPHERE POLAR ANNULUS FAN (the GEAR_LEVER f1/f4 slot-lune residual
//! class, transmission_top.stp BREP#3556 first ball head).
//!
//! Class root (re-measured, s152-п.1a): the r=3 slot lunes' rims are
//! [two constant-θ cut arcs of PARALLEL planes ⊥ the slot axis â] +
//! [two constant-φ meridian chains of ONE great circle] — a polar
//! ANNULUS sector (θ ∈ [θ_in, θ_out], φ ∈ [φ_w, φ_e]) with NO apex. The
//! s151 POLAR SECTOR detector correctly rejects it (site02: exactly ONE
//! off-G run required — these rims have TWO), so f1/f4 stayed on the
//! s150 LUNE PLANAR-ARM, whose tangent projection folds the two-arc
//! rim: the rim-offset Steiner ring lands on the meridian circle and
//! the merge/repair bornfold clone-split births a bit-identical
//! SAME-FACE vertex pair (measured v170/v2771 on f1) — 2 bnd chords
//! per clone × 2 lunes = the residual GEAR_LEVER 8 (f1 4 + f4 4).
//!
//! s152 fix — POLAR ANNULUS FAN: detect the [two great-circle chains +
//! two constant-θ cut arcs of parallel planes] rim structure
//! (detect_sphere_polar_annulus, forensic sites A01.., env
//! DRAPPER_DUMP_ANNULUS) and emit the patch as φ-zipper ring strips in
//! the polar frame of the cut-plane normal â: ring 0 = the θ_out cut
//! arc (bit-exact), interior rings = θ levels of the chains with
//! bit-exact side ends + uniform-φ Steiner interior (s150 2×median
//! convention), last ring = the θ_in cut arc (bit-exact). No fold, no
//! clone, no bnd. Sub-switch DRAPPER_SPHERE_ANNULUS_FAN=0 restores the
//! s151 stack bit-for-bit; the annulus gate is OFF whenever the s151
//! sector switch is OFF (family hierarchy), so DRAPPER_SPHERE_SECTOR_FAN=0
//! stays bitwise s150 and DRAPPER_SPHERE_RIM_BAND=0 stays bitwise s149.
//!
//! Fixtures rebuild the GEAR_LEVER f1/f4 pair (r=3 sphere at the
//! origin, slot cylinder r=1.25 cut circles at y=±2.727178178, east /
//! west meridians of the z=0 great circle — the s150/s151 proportions).

use draper_geometry::{Point2d, Point3d, SphereSurface, Surface};
use draper_mesh::{triangulate_face_with_boundary_and_holes_uv, TriangleMesh, TriangulationParams};
use std::collections::HashSet;
use std::f64::consts::PI;
use std::sync::Mutex;

/// Env-var flips are process-global — serialize the kill-switch tests
/// against the default-config tests (the s89 FLAP_ENV_LOCK pattern).
static S152_ENV_LOCK: Mutex<()> = Mutex::new(());

const R: f64 = 3.0;
const SLOT_R: f64 = 1.25;
const SLOT_Y: f64 = 2.727_178_028_659;

fn sphere() -> SphereSurface {
    SphereSurface::new(Point3d::new(0.0, 0.0, 0.0), R)
}

/// Slot cut-arc half-circle at plane y: (−SLOT_R,y,0) → ±z side → (SLOT_R,y,0).
fn slot_arc(y: f64, front: bool) -> Vec<Point3d> {
    let n = 32;
    let mut pts = Vec::with_capacity(n);
    for i in 0..n {
        let t = PI * (1.0 - i as f64 / (n - 1) as f64); // π → 0
        let z = if front { SLOT_R * t.sin() } else { -SLOT_R * t.sin() };
        let z = if z == 0.0 { 0.0 } else { z }; // normalize −0.0
        let x = SLOT_R * t.cos();
        let x = if x == 0.0 { 0.0 } else { x };
        pts.push(Point3d::new(x, y, z));
    }
    let n_pts = pts.len();
    pts[0] = Point3d::new(-SLOT_R, y, 0.0);
    pts[n_pts - 1] = Point3d::new(SLOT_R, y, 0.0);
    pts
}

/// East (x>0) / west (x<0) meridian half of the z=0 great circle,
/// from (±SLOT_R, +SLOT_Y, 0) to (±SLOT_R, −SLOT_Y, 0).
fn meridian(west: bool) -> Vec<Point3d> {
    let n = 32;
    let lo = SLOT_Y.atan2(SLOT_R); // ≈ 1.1393
    let mut pts = Vec::with_capacity(n);
    for i in 0..n {
        let phi = if west {
            let s = PI + lo;
            let e = PI - lo;
            s - (s - e) * i as f64 / (n - 1) as f64
        } else {
            lo - 2.0 * lo * i as f64 / (n - 1) as f64
        };
        pts.push(Point3d::new(R * phi.cos(), R * phi.sin(), 0.0));
    }
    if west {
        pts[0] = Point3d::new(-SLOT_R, -SLOT_Y, 0.0);
        pts[31] = Point3d::new(-SLOT_R, SLOT_Y, 0.0);
    } else {
        pts[0] = Point3d::new(SLOT_R, SLOT_Y, 0.0);
        pts[31] = Point3d::new(SLOT_R, -SLOT_Y, 0.0);
    }
    pts
}

/// The f1-shaped (front, +z) or f4-shaped (back, −z) annulus contour:
/// [+y slot arc] → [east meridian] → [−y slot arc, reversed] → [west
/// meridian], deduped at the 4 corner vertices (124 points, exactly
/// like the STEP edge cache serves the real f1/f4 rims).
fn annulus_boundary(front: bool) -> (Vec<Point3d>, Vec<Point2d>) {
    let mut pts: Vec<Point3d> = Vec::new();
    let push = |arc: Vec<Point3d>, pts: &mut Vec<Point3d>| {
        for p in arc {
            if let Some(last) = pts.last() {
                let d = (p.x - last.x).mul_add(p.x - last.x, (p.y - last.y).mul_add(p.y - last.y, (p.z - last.z) * (p.z - last.z))).sqrt();
                if d < 1e-9 {
                    continue; // junction dedup
                }
            }
            let dx = p.x;
            let dy = p.y;
            let dz = p.z;
            if (dx.mul_add(dx, dy.mul_add(dy, dz * dz)) - R * R).abs() > 1e-6 {
                panic!("fixture point off-sphere: {:?}", p);
            }
            pts.push(p);
        }
    };
    push(slot_arc(SLOT_Y, front), &mut pts);
    push(meridian(false), &mut pts);
    push(slot_arc(-SLOT_Y, front).into_iter().rev().collect(), &mut pts);
    push(meridian(true), &mut pts);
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

fn tri_surface(s: &SphereSurface, pts: &[Point3d], uvs: &[Point2d]) -> TriangleMesh {
    triangulate_face_with_boundary_and_holes_uv(&Surface::Sphere(s.clone()), pts, uvs, &[], &[], true, &default_params())
}

/// 1. The annulus fan emits EVERY rim chord of the boundary polyline
///    (both slot arcs + both meridian chains — bit-exact rim coverage;
///    the s150 folded arm lost 4 chords per lune through the repair
///    clone), and every interior Steiner point lies ON the sphere with
///    an OUTWARD radial normal.
#[test]
fn s152_annulus_fan_emits_all_bitexact_rim_chords() {
    let _lock = S152_ENV_LOCK.lock().unwrap();
    let (pts, uvs) = annulus_boundary(true);
    assert_eq!(pts.len(), 124, "fixture rim size drifted");
    let mesh = tri_surface(&sphere(), &pts, &uvs);
    assert!(mesh.triangles.len() >= 200, "expected a real fan, got {} tris", mesh.triangles.len());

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
    assert!(missing.is_empty(), "annulus fan lost {} rim chords: {:?}", missing.len(), &missing[..missing.len().min(8)]);

    for (vi, v) in mesh.vertices.iter().enumerate() {
        let d = (v.x.mul_add(v.x, v.y.mul_add(v.y, v.z * v.z))).sqrt();
        assert!((d - R).abs() < 1e-9, "vertex {} off-sphere: {:?} |d-R|={:e}", vi, v, (d - R).abs());
    }
    // outward radial normals on the vertices that carry one
    if let Some(normals) = &mesh.normals {
        for (vi, n) in normals.iter().enumerate() {
            if let Some(vn) = mesh.vertices.get(vi) {
                let l = (vn.x * vn.x + vn.y * vn.y + vn.z * vn.z).sqrt().max(1e-15);
                let dot = n[0] * vn.x / l + n[1] * vn.y / l + n[2] * vn.z / l;
                assert!(dot > 0.99, "vertex {} normal not outward (dot={:.4})", vi, dot);
            }
        }
    }
}

/// 2. The fan is a MANIFOLD single cover: every mesh edge is used
///    exactly twice (interior) or exactly once (rim chords) — the s150
///    folded arm produced same-face duplicate vertices (the repair
///    clone v170/v2771 class) and non-manifold residue here.
#[test]
fn s152_annulus_fan_manifold_single_cover() {
    let _lock = S152_ENV_LOCK.lock().unwrap();
    let (pts, uvs) = annulus_boundary(true);
    let mesh = tri_surface(&sphere(), &pts, &uvs);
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

/// 3. Mirror annuli (f1 front + f4 back) share BOTH meridian chains
///    bit-exactly: the fan side chords are identity-weldable — the
///    merge material that the s150 folded arm could not produce.
#[test]
fn s152_mirror_annuli_share_bitexact_chain_chords() {
    let _lock = S152_ENV_LOCK.lock().unwrap();
    let (pts_f, uvs_f) = annulus_boundary(true);
    let (pts_b, uvs_b) = annulus_boundary(false);
    let mesh_f = tri_surface(&sphere(), &pts_f, &uvs_f);
    let mesh_b = tri_surface(&sphere(), &pts_b, &uvs_b);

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
    let cf = chords_of(&mesh_f, &pts_f);
    let cb = chords_of(&mesh_b, &pts_b);
    assert!(!cf.is_empty() && !cb.is_empty());
    let shared = cf.intersection(&cb).count();
    assert_eq!(shared, cf.len(), "front lune has {} chain chords not shared by the back lune (back has {})", cf.len() - shared, cb.len());
    assert_eq!(cb.len(), cf.len(), "mirror asymmetry: {} vs {} chain chords", cb.len(), cf.len());
}

/// 4. Kill-switch: DRAPPER_SPHERE_ANNULUS_FAN=0 falls back to the s151
///    stack (sector attempt rejects two-run rims at site02 → the s150
///    lune planar arm): the emission still succeeds and covers the rim,
///    but differs from the annulus fan.
#[test]
fn s152_killswitch_annulus_fan_off_falls_back_to_planar_arm() {
    let _lock = S152_ENV_LOCK.lock().unwrap();
    let (pts, uvs) = annulus_boundary(true);
    std::env::set_var("DRAPPER_SPHERE_ANNULUS_FAN", "0");
    let mesh_off = tri_surface(&sphere(), &pts, &uvs);
    std::env::remove_var("DRAPPER_SPHERE_ANNULUS_FAN");
    let mesh_on = tri_surface(&sphere(), &pts, &uvs);

    assert!(mesh_off.triangles.len() >= 100, "planar arm fallback failed: {} tris", mesh_off.triangles.len());
    assert!(mesh_on.triangles.len() >= 200, "annulus fan leg broken: {} tris", mesh_on.triangles.len());
    assert_ne!(mesh_off.triangles.len(), mesh_on.triangles.len(), "kill-switch leg identical to the fan — switch dead?");
    // the fallback keeps the s150 rim-coverage guarantee
    let keys = edge_keys_by_coords(&mesh_off);
    for i in 0..pts.len() {
        let j = (i + 1) % pts.len();
        let (ia, ib) = (find_vertex(&mesh_off, &pts[i]), find_vertex(&mesh_off, &pts[j]));
        match (ia, ib) {
            (Some(a), Some(b)) => {
                let k = if a < b { (a, b) } else { (b, a) };
                assert!(keys.contains(&k), "planar arm fallback lost rim chord ({}, {})", i, j);
            }
            _ => panic!("fallback rim vertex missing"),
        }
    }
}

/// 5. Family hierarchy: DRAPPER_SPHERE_SECTOR_FAN=0 disables the
///    annulus leg as well (the s152 gate nests under the s151 switch) —
///    the emission equals the s150 planar-arm fallback, NOT the fan.
///    This keeps the s151 kill-switch contract intact: SECTOR_FAN=0
///    must stay bitwise s150.
#[test]
fn s152_sector_fan_off_disables_annulus_family() {
    let _lock = S152_ENV_LOCK.lock().unwrap();
    let (pts, uvs) = annulus_boundary(true);

    std::env::set_var("DRAPPER_SPHERE_SECTOR_FAN", "0");
    let mesh_sector_off = tri_surface(&sphere(), &pts, &uvs);
    std::env::remove_var("DRAPPER_SPHERE_SECTOR_FAN");

    std::env::set_var("DRAPPER_SPHERE_ANNULUS_FAN", "0");
    let mesh_annulus_off = tri_surface(&sphere(), &pts, &uvs);
    std::env::remove_var("DRAPPER_SPHERE_ANNULUS_FAN");

    let mesh_on = tri_surface(&sphere(), &pts, &uvs);

    assert_ne!(mesh_sector_off.triangles.len(), mesh_on.triangles.len(), "SECTOR_FAN=0 leg reached the annulus fan — family gate broken");
    assert_eq!(mesh_sector_off.triangles.len(), mesh_annulus_off.triangles.len(), "SECTOR_FAN=0 and ANNULUS_FAN=0 legs differ ({} vs {})", mesh_sector_off.triangles.len(), mesh_annulus_off.triangles.len());
    assert_eq!(mesh_sector_off.vertices.len(), mesh_annulus_off.vertices.len(), "SECTOR_FAN=0 vs ANNULUS_FAN=0 vertex counts differ");
}
