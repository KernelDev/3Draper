//! s157 regression: SPHERE TEAR-COMB rescue — the Vulcan #10211 razor-patch
//! class (tools/s157_emission_probe forensics, session 157).
//!
//! The tiny lat/long sphere patch (r=0.062, 179-pt rim, converging
//! trapezoid UV domain) makes the legacy spike-chain earcutr emit a COMB:
//! covered Steiner towers + rim bands with the inter-column strips left
//! untriangulated (~55% UV coverage, 38+ non-rim single-user edges). All
//! rim vertices stay used, so the s64 unused-ring arm cannot fire and the
//! face used to ship the comb to the post-pipeline (measured per instance:
//! 773 bnd at face-loop exit, 7 REAL 179°-pairs, bornfold per-tri-clone
//! +169).
//!
//! The s157 arm (`DRAPPER_SPHERE_TEAR_CDT`, default on) routes debt-laden
//! Sphere faces (legacy_extra_bnd > 0, no unused ring verts) through the
//! per-face CDT under the never-worsen gates (rim >=, non-rim bnd strictly
//! fewer, emission-fold gated).
//!
//! This test replays the EXACT production UV polygon of BREP#10211 face 82
//! (STEP #22391, dumped via DRAPPER_DUMP_UVPOLY on the s156 HEAD) and
//! asserts the rescue's UV-level contract:
//!   1. (default) every rim edge covered, ZERO non-rim single-user edges;
//!   2. (kill-switch DRAPPER_SPHERE_TEAR_CDT=0) the legacy comb is
//!      reproduced — strictly more non-rim single-user edges — proving the
//!      test discriminates the two emissions.

use draper_geometry::{Point2d, Point3d, SphereSurface, Surface};
use draper_mesh::parametric_domain::{
    clear_vertex_resolution_tol, set_vertex_resolution_tol, triangulate_surface_consistent,
};
use draper_mesh::triangulate::TriangulationParams;
use std::collections::HashMap;

/// The production UV polygon of Vulcan #10211 face 82 (179 points, the
/// junction-deduped cached rim), u ∈ [2.7083, 3.4327], v ∈ [1.5708, 2.8398].
/// Bottom run: constant-v equator arc (63 pts, u descending); left run:
/// the mirrored meridian arc (u drifting 2.7083→2.7353); top run: constant-v
/// arc near the pole; right run: the slanted arc back down to the start.
fn face82_uv() -> Vec<Point2d> {
    let raw: &[(f64, f64)] = &[
        (3.432651649, 1.570796327), (3.423262649, 1.570796327), (3.413873649, 1.570796327), (3.404484649, 1.570796327),
        (3.395095649, 1.570796327), (3.385706649, 1.570796327), (3.376317650, 1.570796327), (3.366928650, 1.570796327),
        (3.357539650, 1.570796327), (3.348150650, 1.570796327), (3.338761650, 1.570796327), (3.329372650, 1.570796327),
        (3.319983651, 1.570796327), (3.310594651, 1.570796327), (3.301205651, 1.570796327), (3.291816651, 1.570796327),
        (3.282427651, 1.570796327), (3.273038651, 1.570796327), (3.263649651, 1.570796327), (3.254260652, 1.570796327),
        (3.244871652, 1.570796327), (3.235482652, 1.570796327), (3.226093652, 1.570796327), (3.216704652, 1.570796327),
        (3.207315652, 1.570796327), (3.197926653, 1.570796327), (3.188537653, 1.570796327), (3.179148653, 1.570796327),
        (3.169759653, 1.570796327), (3.160370653, 1.570796327), (3.150981653, 1.570796327), (3.141592654, 1.570796327),
        (3.127615948, 1.570796327), (3.113639242, 1.570796327), (3.099662536, 1.570796327), (3.085685831, 1.570796327),
        (3.071709125, 1.570796327), (3.057732419, 1.570796327), (3.043755713, 1.570796327), (3.029779008, 1.570796327),
        (3.015802302, 1.570796327), (3.001825596, 1.570796327), (2.987848890, 1.570796327), (2.973872184, 1.570796327),
        (2.959895479, 1.570796327), (2.945918773, 1.570796327), (2.931942067, 1.570796327), (2.917965361, 1.570796327),
        (2.903988656, 1.570796327), (2.890011950, 1.570796327), (2.876035244, 1.570796327), (2.862058538, 1.570796327),
        (2.848081833, 1.570796327), (2.834105127, 1.570796327), (2.820128421, 1.570796327), (2.806151715, 1.570796327),
        (2.792175010, 1.570796327), (2.778198304, 1.570796327), (2.764221598, 1.570796327), (2.750244892, 1.570796327),
        (2.736268187, 1.570796327), (2.722291481, 1.570796327), (2.708314775, 1.570796327), (2.708344126, 1.591511717),
        (2.708373742, 1.612396712), (2.708403648, 1.633448793), (2.708433868, 1.654665252), (2.708464426, 1.676043192),
        (2.708495352, 1.697579523), (2.708526672, 1.719270963), (2.708558417, 1.741114036), (2.708590619, 1.763105073),
        (2.708623312, 1.785240212), (2.708656532, 1.807515398), (2.708690316, 1.829926388), (2.708724706, 1.852468748),
        (2.708759746, 1.875137860), (2.708795480, 1.897928923), (2.708831959, 1.920836959), (2.708869237, 1.943856815),
        (2.708907369, 1.966983168), (2.708946419, 1.990210534), (2.708986451, 2.013533271), (2.709027538, 2.036945586),
        (2.709069756, 2.060441544), (2.709113190, 2.084015076), (2.709157931, 2.107659985), (2.709204078, 2.131369959),
        (2.709251739, 2.155138575), (2.709301033, 2.178959316), (2.709352088, 2.202825572), (2.709405047, 2.226730661),
        (2.709460068, 2.250667832), (2.709517321, 2.274630280), (2.709577000, 2.298611155), (2.709639316, 2.322603578),
        (2.709704505, 2.346600649), (2.709772831, 2.370595458), (2.709844590, 2.394581102), (2.709920114, 2.418550692),
        (2.709999778, 2.442497366), (2.710084006, 2.466414304), (2.710173281, 2.490294733), (2.710268155, 2.514131946),
        (2.710369259, 2.537919307), (2.710477323, 2.561650265), (2.710593193, 2.585318363), (2.710717855, 2.608917248),
        (2.710852466, 2.632440682), (2.710998392, 2.655882549), (2.711157261, 2.679236867), (2.711331021, 2.702497790),
        (2.711522033, 2.725659624), (2.711733178, 2.748716825), (2.711968014, 2.771664012), (2.712230987, 2.794495970),
        (2.712527721, 2.817207656), (2.712865443, 2.839794201), (2.733796498, 2.839794201), (2.754727554, 2.839794201),
        (2.775658609, 2.839794201), (2.796589664, 2.839794201), (2.817520719, 2.839794201), (2.838451775, 2.839794201),
        (2.859382830, 2.839794201), (2.880313885, 2.839794201), (2.901244941, 2.839794201), (2.922175996, 2.839794201),
        (2.943107051, 2.839794201), (2.964038107, 2.839794201), (2.984969162, 2.839794201), (3.005900217, 2.839794201),
        (3.026831273, 2.839794201), (3.047762328, 2.839794201), (3.068693383, 2.839794201), (3.089624438, 2.839794201),
        (3.110555494, 2.839794201), (3.131486549, 2.839794201), (3.152417604, 2.839794201), (3.173348660, 2.839794201),
        (3.194279715, 2.839794201), (3.215210770, 2.839794201), (3.236141826, 2.839794201), (3.257072881, 2.839794201),
        (3.278003936, 2.839794201), (3.298934992, 2.839794201), (3.319866047, 2.839794201), (3.340797102, 2.839794201),
        (3.361728157, 2.839794201), (3.370773460, 2.798933434), (3.377956439, 2.758052061), (3.383817002, 2.717156080),
        (3.388704254, 2.676249350), (3.392854739, 2.635334485), (3.396434433, 2.594413320), (3.399563247, 2.553487178),
        (3.402329998, 2.512557041), (3.404801896, 2.471623650), (3.407030761, 2.430687577), (3.409057213, 2.389749271),
        (3.410913569, 2.348809088), (3.412625882, 2.307867316), (3.414215414, 2.266924189), (3.415699713, 2.225979902),
        (3.417093411, 2.185034615), (3.418408835, 2.144088465), (3.419656464, 2.103141566), (3.420845290, 2.062194019),
        (3.421983101, 2.021245910), (3.423076699, 1.980297312), (3.424132080, 1.939348294), (3.425154582, 1.898398912),
        (3.426149001, 1.857449221), (3.427119685, 1.816499268), (3.428070625, 1.775549097), (3.429005519, 1.734598749),
        (3.429927836, 1.693648262), (3.430840868, 1.652697673), (3.431747778, 1.611747017),
    ];
    raw.iter().map(|&(u, v)| Point2d::new(u, v)).collect()
}

/// UV-level emission contract: (ring edges present, non-rim single-user
/// edges). The emission adds mesh vertices lazily per triangle use
/// (Step-5 position dedup), so the ring vertices are identified by their
/// 3D POSITIONS (bit-equality with the input boundary points), not by
/// mesh index order.
fn emission_contract(
    mesh: &draper_mesh::TriangleMesh,
    ring_3d: &[Point3d],
) -> (usize, usize) {
    let n_ring = ring_3d.len();
    // bit-key → mesh vertex index
    let mut by_pos: HashMap<(u64, u64, u64), u32> = HashMap::new();
    for (vi, p) in mesh.vertices.iter().enumerate() {
        by_pos.insert((p.x.to_bits(), p.y.to_bits(), p.z.to_bits()), vi as u32);
    }
    // ring index → mesh vertex index (None = the rim point is unused)
    let mut ring_vi: Vec<Option<u32>> = Vec::with_capacity(n_ring);
    let mut found = 0usize;
    for p in ring_3d.iter() {
        let k = (p.x.to_bits(), p.y.to_bits(), p.z.to_bits());
        match by_pos.get(&k) {
            Some(&vi) => {
                ring_vi.push(Some(vi));
                found += 1;
            }
            None => ring_vi.push(None),
        }
    }
    assert!(
        found >= n_ring - 8,
        "s157 contract: nearly all rim points must survive the emission \
         (found {} of {})",
        found,
        n_ring
    );
    let mut edge_use: HashMap<(u32, u32), usize> = HashMap::new();
    for tri in &mesh.triangles {
        for k in 0..3 {
            let a = tri[k];
            let b = tri[(k + 1) % 3];
            if a != b {
                *edge_use.entry((a.min(b), a.max(b))).or_default() += 1;
            }
        }
    }
    let mut ring_present = 0usize;
    for i in 0..n_ring {
        let j = (i + 1) % n_ring;
        if let (Some(vi), Some(vj)) = (ring_vi[i], ring_vi[j]) {
            if edge_use.contains_key(&(vi.min(vj), vi.max(vj))) {
                ring_present += 1;
            }
        }
    }
    // ring-vertex set for the non-rim classification
    let mut ring_set: std::collections::HashSet<u32> = std::collections::HashSet::new();
    for vi in ring_vi.iter().flatten() {
        ring_set.insert(*vi);
    }
    // consecutive ring pairs (both directions)
    let mut consecutive: std::collections::HashSet<(u32, u32)> = std::collections::HashSet::new();
    for i in 0..n_ring {
        let j = (i + 1) % n_ring;
        if let (Some(vi), Some(vj)) = (ring_vi[i], ring_vi[j]) {
            consecutive.insert((vi.min(vj), vi.max(vj)));
        }
    }
    let non_rim_single = edge_use
        .iter()
        .filter(|(&e, &n)| n == 1 && !consecutive.contains(&e))
        .count();
    (ring_present, non_rim_single)
}

fn tri_params() -> TriangulationParams {
    // Production-like params for this BREP: the corpus LOD-1.0 chain uses
    // a chord tolerance scaled to the model (bbox diag ~2.8 on #10211 —
    // max_deviation ~1e-2 scale) and default Steiner profile. The exact
    // budget is not part of the contract: the polygon + ANY interior
    // Steiner lattice reproduces the comb in the legacy leg.
    let mut p = TriangulationParams::default();
    p.max_deviation = 0.01;
    p.max_edge_length = 0.1;
    p.max_angular_deviation = 0.35;
    p
}

#[test]
fn s157_sphere_tear_comb_rescue_cleans_the_razor_patch() {
    let sphere = SphereSurface::new(
        Point3d::new(-1.138033333333, -0.340916605964, 0.094197814846),
        0.062,
    );
    let ring_uv = face82_uv();
    let n_ring = ring_uv.len();
    let ring_3d: Vec<Point3d> = ring_uv
        .iter()
        .map(|p| sphere.point_at(p.u, p.v))
        .collect();
    let surface = Surface::Sphere(sphere);
    let params = tri_params();

    // The BREP merge tolerance for #10211 (s155/s156 measured merge_tol
    // 2.79e-3) — the resolution reference the fold gate reads.
    set_vertex_resolution_tol(2.79e-3);

    // Leg 1 — default (rescue ON): the CDT emission covers every rim edge
    // and leaves NO non-rim single-user edge.
    let mesh = triangulate_surface_consistent(
        &surface,
        &ring_3d,
        &ring_uv,
        &[],
        &[],
        true,
        &params,
    );
    assert!(
        !mesh.triangles.is_empty(),
        "s157: razor sphere patch must triangulate"
    );
    let (ring_present, non_rim_single) = emission_contract(&mesh, &ring_3d);
    assert_eq!(
        ring_present,
        n_ring,
        "s157: every rim edge must be covered (got {} of {})",
        ring_present,
        n_ring
    );
    assert_eq!(
        non_rim_single, 0,
        "s157: the tear-comb rescue must leave zero non-rim single-user edges"
    );
    clear_vertex_resolution_tol();

    // Leg 2 — kill-switch: the legacy spike-chain comb must reappear
    // (strictly more non-rim single-user edges), proving this test
    // discriminates the two emissions.
    std::env::set_var("DRAPPER_SPHERE_TEAR_CDT", "0");
    set_vertex_resolution_tol(2.79e-3);
    let legacy = triangulate_surface_consistent(
        &surface,
        &ring_3d,
        &ring_uv,
        &[],
        &[],
        true,
        &params,
    );
    std::env::remove_var("DRAPPER_SPHERE_TEAR_CDT");
    clear_vertex_resolution_tol();
    let (legacy_ring, legacy_non_rim) = emission_contract(&legacy, &ring_3d);
    assert_eq!(
        legacy_ring, n_ring,
        "s157 kill-switch leg: the legacy emission also covers the rim"
    );
    assert!(
        legacy_non_rim > 0,
        "s157 kill-switch leg: the legacy spike-chain must reproduce the \
         tear-comb (non-rim single-user edges) on this polygon — otherwise \
         this test no longer discriminates the rescue (got 0)"
    );
    assert!(
        legacy_non_rim > non_rim_single,
        "s157: the rescue must strictly improve on the legacy comb \
         (legacy {} vs rescued {})",
        legacy_non_rim,
        non_rim_single
    );
}
