//! s153: LOOP-AWARE GAP-FILL RING PAIRS (the TRANS_HOUSING f55/f29
//! residual class, transmission_top.stp BREP#34620 — the last dirty
//! BREP of the corpus).
//!
//! Class root (measured, s153-п.1а): the per-face emission of the two
//! holed r=5 cylinder patches f55 (STEP#33791, u∈[2.5333,3.7498] ×
//! v∈[−9.5,0], hole = intersection ellipse of the r=1 axis-−Y cylinder)
//! and f29 (STEP#33384, same patch at v∈[0,10.5]) is CLEAN at the
//! rescue-CDT level (ring edges 174/174, extra_bnd 0, folds 0) — but
//! Step-5.5 gap-fill scans the concatenated [outer | hole] ring with
//! `(i+1) % n_bnd`, so the two CROSS-LOOP wrap pairs (outer_last →
//! hole_first, hole_last → outer_first) are falsely reported as
//! MISSING boundary edges and get FILLED with triangles spanning from
//! the hole rim endpoints to the outer rim corners. Measured on f55:
//! 2 fill triangles whose 6 edges = the entire surviving 6-bnd class
//! (corner↔hole-endpoint 3.04/2.80 + top-arc chords skipping points);
//! on f29 the fills also overlap the accepted CDT → 3-user fold edges
//! (3 bnd + 3 NM survive the merge). The phantom fill fires on 4
//! corpus files (trans −9→0, Vulcan −120 bnd, drill −58, compr −6).
//!
//! s153 fix — LOOP-AWARE RING ADJACENCY: the Step-5.5 scan builds the
//! ring pair list per-loop: the outer ring closes (n_boundary−1 → 0),
//! every hole ring closes inside its own [hole_start_indices[k],
//! next_start) range — the same structure the rescue ring-edge gate
//! uses. Faces WITHOUT holes keep the legacy scan bit-exactly. Kill-
//! switch: DRAPPER_GAPFILL_RING_PAIRS=0 restores the legacy
//! concatenated scan bit-for-bit (measured: base 9 bnd on
//! TRANS_HOUSING reproduced).
//!
//! Fixtures carry the EXACT production UV polygon of f55 (64 outer +
//! 110 hole points, forensic dump of the rescue-CDT input) on the
//! exact STEP cylinder frame (origin (45.5, 19.74456264654, 0), axis
//! +X, ref +Y, r=5) — the s150 lesson: test geometry must carry the
//! measured proportions of the class, not convenient unit scales.

use draper_geometry::{CylinderSurface, Direction3d, Point2d, Point3d, Surface};
use draper_mesh::{triangulate_face_with_boundary_and_holes_uv, TriangleMesh, TriangulationParams};
use std::collections::{HashMap, HashSet};
use std::sync::Mutex;

/// Env-var flips are process-global — serialize the kill-switch tests
/// against the default-config tests (the s89 FLAP_ENV_LOCK pattern).
static S153_ENV_LOCK: Mutex<()> = Mutex::new(());

const CYL_Y: f64 = 19.74456264654;

fn cyl() -> CylinderSurface {
    CylinderSurface::new_with_frame(
        Point3d::new(45.5, CYL_Y, 0.0),
        Direction3d::new(1.0, 0.0, 0.0).unwrap(),
        5.0,
        Direction3d::new(0.0, 1.0, 0.0).unwrap(),
    )
}

const OUTER_UV: [[f64; 2]; 64] = [
    [3.7105965822479066, 0.0],
    [3.671354931995622, 0.0],
    [3.632113281743339, 0.0],
    [3.5928716314910543, 0.0],
    [3.55362998123877, 0.0],
    [3.5143883309864883, 0.0],
    [3.4751466807342037, 0.0],
    [3.4359050304819205, 0.0],
    [3.396663380229637, 0.0],
    [3.3574217299773528, 0.0],
    [3.318180079725069, 0.0],
    [3.2789384294727855, 0.0],
    [3.239696779220502, 0.0],
    [3.2004551289682186, 0.0],
    [3.1612134787159345, 0.0],
    [3.1219718284636513, 0.0],
    [3.0827301782113676, 0.0],
    [3.0434885279590844, 0.0],
    [3.0042468777068008, 0.0],
    [2.965005227454517, 0.0],
    [2.9257635772022335, 0.0],
    [2.8865219269499485, 0.0],
    [2.847280276697665, 0.0],
    [2.8080386264453825, 0.0],
    [2.768796976193098, 0.0],
    [2.729555325940816, 0.0],
    [2.690313675688532, 0.0],
    [2.6510720254362474, 0.0],
    [2.611830375183964, 0.0],
    [2.5725887249316797, 0.0],
    [2.5333470746793973, 0.0],
    [2.5333470746793973, -9.5],
    [2.5725887249316797, -9.5],
    [2.611830375183964, -9.5],
    [2.6510720254362474, -9.5],
    [2.690313675688532, -9.5],
    [2.729555325940816, -9.5],
    [2.768796976193098, -9.5],
    [2.8080386264453825, -9.5],
    [2.8472802766976657, -9.5],
    [2.8865219269499494, -9.5],
    [2.9257635772022335, -9.5],
    [2.965005227454517, -9.5],
    [3.0042468777068008, -9.5],
    [3.0434885279590844, -9.5],
    [3.0827301782113676, -9.5],
    [3.1219718284636517, -9.5],
    [3.161213478715935, -9.5],
    [3.2004551289682186, -9.5],
    [3.239696779220502, -9.5],
    [3.2789384294727855, -9.5],
    [3.318180079725069, -9.5],
    [3.3574217299773528, -9.5],
    [3.3966633802296378, -9.5],
    [3.4359050304819214, -9.5],
    [3.4751466807342037, -9.5],
    [3.5143883309864883, -9.5],
    [3.55362998123877, -9.5],
    [3.5928716314910543, -9.5],
    [3.632113281743339, -9.5],
    [3.671354931995622, -9.5],
    [3.7105965822479066, -9.5],
    [3.749838232500189, -9.5],
    [3.749838232500189, 0.0],
];

const HOLE_UV: [[f64; 2]; 110] = [
    [3.141592653589793, -0.5],
    [3.130166988127722, -0.5015344809771705],
    [3.118889514302994, -0.5061921873814299],
    [3.1077314868998767, -0.5140545144221278],
    [3.0966641131274266, -0.5252028573086136],
    [3.085658589656693, -0.5397186112500094],
    [3.074688524734584, -0.5576782701234606],
    [3.063782548649555, -0.5790455971653046],
    [3.053024498918032, -0.6036716249707297],
    [3.0425008795295954, -0.631402484803175],
    [3.0322983659433036, -0.662084307925852],
    [3.022503707397661, -0.6955632256017452],
    [3.0131911142546564, -0.7316774941591575],
    [3.004384723915336, -0.7702338701866438],
    [2.996096399921558, -0.8110312353375093],
    [2.988338283915237, -0.853868471265173],
    [2.9811227802139584, -0.8985444596230536],
    [2.9744624340387977, -0.9448605642272696],
    [2.9683675939062404, -0.9926752386321596],
    [2.962846320148686, -1.0419040261310784],
    [2.957906653138241, -1.0924649521796255],
    [2.9535567196941654, -1.144276042233514],
    [2.9498047313251474, -1.1972553217483437],
    [2.94665901387975, -1.2512988524255206],
    [2.944128087481431, -1.3062148409486554],
    [2.942220524005333, -1.3617895302471652],
    [2.940944911819382, -1.4178091632501264],
    [2.9403098561186014, -1.4740599828868426],
    [2.94032366914308, -1.5303295561096775],
    [2.9409876927015604, -1.5864359023953511],
    [2.9422962988581833, -1.6422274937459633],
    [2.944243568429101, -1.6975541261863327],
    [2.9468236014555726, -1.7522655957410507],
    [2.9500305171817813, -1.8062116984350496],
    [2.953856322792826, -1.859240400065005],
    [2.9582845543957204, -1.9111923455162696],
    [2.963296691603866, -1.9619063494457123],
    [2.9688742937286605, -2.01122122651077],
    [2.9749990034644824, -2.058975791368539],
    [2.9816528432104197, -2.1050097149643534],
    [2.988824716138776, -2.149182362869851],
    [2.996510491559409, -2.191372795283087],
    [3.004706570213647, -2.2314609286903533],
    [3.013409601946927, -2.26932667957783],
    [3.0226164940129023, -2.304849964431696],
    [3.032310973370263, -2.337900579893926],
    [3.0424231698136084, -2.368307843230241],
    [3.0528698133534498, -2.3958909518618157],
    [3.063567724792641, -2.4204691032101664],
    [3.0744339082707985, -2.4418614946966954],
    [3.0853879424400836, -2.459892440239969],
    [3.0964023464576207, -2.474503933196388],
    [3.107502403454104, -2.4857556463595074],
    [3.1187157284151565, -2.4937123690205],
    [3.1300699458885264, -2.498438890470311],
    [3.141592653589793, -2.5],
    [3.1530313931410707, -2.49846287036587],
    [3.1643210595171216, -2.493796498403867],
    [3.1754906719029505, -2.485918409525425],
    [3.186569298145176, -2.474746129141522],
    [3.197586017272815, -2.460197182663478],
    [3.2085674741267027, -2.442194097487004],
    [3.21948476495107, -2.420774446655628],
    [3.230253249713084, -2.3960908488610357],
    [3.24078559581108, -2.3683009247791915],
    [3.2509942972547208, -2.337562295086286],
    [3.2607917735130894, -2.304032580458397],
    [3.270103251323286, -2.267876680904237],
    [3.278905104092764, -2.2292886137627193],
    [3.2871862472308577, -2.188469675705278],
    [3.2949353171639424, -2.1456211634035753],
    [3.302140686305313, -2.100944373529046],
    [3.3087905724909294, -2.054638082523752],
    [3.314875110721581, -2.0068431015575925],
    [3.320386446286712, -1.9576422765271673],
    [3.325316733309385, -1.9071159331004992],
    [3.32965804029281, -1.855344396944929],
    [3.3334023517383264, -1.802407993728366],
    [3.336541506189925, -1.7484092564138791],
    [3.339067019516611, -1.6935395471463153],
    [3.340970323695524, -1.6380124353661358],
    [3.3422428342612482, -1.582041490513575],
    [3.34287594999526, -1.5258402820292076],
    [3.3428613622551318, -1.4696210478820149],
    [3.3421977227724744, -1.4135654022068138],
    [3.340890642953741, -1.3578243353033486],
    [3.3389460250537093, -1.3025475060005647],
    [3.3363697521547055, -1.2478845731270667],
    [3.3331676881644263, -1.1939851955116865],
    [3.32934779448749, -1.14100079268826],
    [3.324926445582908, -1.0890898270100706],
    [3.3199220583535918, -1.0384125215357471],
    [3.314352970646645, -0.9891290993234634],
    [3.3082374376814054, -0.9413997834316206],
    [3.30159332231081, -0.8953839483973525],
    [3.2944312960458957, -0.8512214527654578],
    [3.2867547523843887, -0.8090326390882865],
    [3.2785665387278833, -0.7689370013973758],
    [3.2698692524787245, -0.7310540337235807],
    [3.260665233177688, -0.6955032300984385],
    [3.2509702256374577, -0.6624148847157585],
    [3.2408544713207594, -0.631962492421394],
    [3.23040183587522, -0.6043303482241527],
    [3.2196960931459353, -0.5797027471326146],
    [3.208820831819279, -0.5582639841554737],
    [3.197857046986548, -0.5401931570609122],
    [3.186832415310232, -0.5255498270842054],
    [3.1757214732964414, -0.514274018927722],
    [3.1644964089179237, -0.5063005600536599],
    [3.1531294005235377, -0.5015642779237623],
];
/// Emit the f55 patch (exact production polygon) on the exact cylinder.
fn emit_f55() -> TriangleMesh {
    let surface = Surface::Cylinder(cyl());
    let outer_3d: Vec<Point3d> = OUTER_UV.iter().map(|p| cyl().point_at(p[0], p[1])).collect();
    let outer_uv: Vec<Point2d> = OUTER_UV.iter().map(|p| Point2d::new(p[0], p[1])).collect();
    let hole_3d: Vec<Point3d> = HOLE_UV.iter().map(|p| cyl().point_at(p[0], p[1])).collect();
    let hole_uv: Vec<Point2d> = HOLE_UV.iter().map(|p| Point2d::new(p[0], p[1])).collect();
    let params = TriangulationParams::default();
    triangulate_face_with_boundary_and_holes_uv(
        &surface, &outer_3d, &outer_uv, &[hole_3d], &[hole_uv], false, &params,
    )
}

/// Ring-pair set of a face whose ring array is [outer | holes...]
/// (loop-aware, the s153 production structure): the outer loop closes
/// (n_outer−1 → 0), each hole loop closes inside its own range.
fn ring_pairs_loop_aware(n_outer: usize, hole_lens: &[usize]) -> HashSet<(usize, usize)> {
    let mut s = HashSet::new();
    for i in 0..n_outer {
        let j = (i + 1) % n_outer;
        s.insert((i.min(j), i.max(j)));
    }
    let mut off = n_outer;
    for &hl in hole_lens {
        for i in off..off + hl {
            let j = if i + 1 < off + hl { i + 1 } else { off };
            s.insert((i.min(j), i.max(j)));
        }
        off += hl;
    }
    s
}

/// Ring-pair set of the legacy concatenated scan — ONE loop over
/// [outer | holes...] (the s153 bug).
fn ring_pairs_concat(n_bnd: usize) -> HashSet<(usize, usize)> {
    let mut s = HashSet::new();
    for i in 0..n_bnd {
        let j = (i + 1) % n_bnd;
        s.insert((i.min(j), i.max(j)));
    }
    s
}

struct EmissionCensus {
    ring_one_user: usize,
    non_ring_one_user: usize,
    ring_missing: usize,
    non_ring_edges: Vec<((f64, f64, f64), (f64, f64, f64))>,
}

/// Position-match polygon points to emission vertices (the emission
/// vertex for a polygon point is point_at of it — exact f64 equality).
fn census(mesh: &TriangleMesh, outer_uv: &[[f64; 2]], holes_uv: &[&[[f64; 2]]]) -> EmissionCensus {
    let c = cyl();
    let mut pos_index: HashMap<(u64, u64, u64), usize> = HashMap::new();
    let key = |p: &Point3d| {
        (
            (p.x as f64).to_bits(),
            (p.y as f64).to_bits(),
            (p.z as f64).to_bits(),
        )
    };
    let mut poly_to_mesh: Vec<usize> = Vec::new();
    let mut push_pt = |uv: &[f64; 2], pos_index: &mut HashMap<_, usize>, poly_to_mesh: &mut Vec<usize>| {
        let p = c.point_at(uv[0], uv[1]);
        let k = key(&p);
        let idx = match pos_index.get(&k) {
            Some(&i) => i,
            None => {
                // positional scan fallback (exact bits expected)
                let mut found = usize::MAX;
                for (vi, v) in mesh.vertices.iter().enumerate() {
                    if v.x == p.x && v.y == p.y && v.z == p.z {
                        found = vi;
                        break;
                    }
                }
                if found != usize::MAX {
                    pos_index.insert(k, found);
                }
                found
            }
        };
        poly_to_mesh.push(idx);
    };
    for uv in outer_uv {
        push_pt(uv, &mut pos_index, &mut poly_to_mesh);
    }
    for h in holes_uv {
        for uv in h.iter() {
            push_pt(uv, &mut pos_index, &mut poly_to_mesh);
        }
    }

    // emission edge census
    let mut edges: HashMap<(usize, usize), usize> = HashMap::new();
    for tri in &mesh.triangles {
        for k in 0..3 {
            let a = tri[k] as usize;
            let b = tri[(k + 1) % 3] as usize;
            *edges.entry((a.min(b), a.max(b))).or_insert(0) += 1;
        }
    }

    let hole_lens: Vec<usize> = holes_uv.iter().map(|h| h.len()).collect();
    let ring = ring_pairs_loop_aware(outer_uv.len(), &hole_lens);
    let concat = ring_pairs_concat(outer_uv.len() + hole_lens.iter().sum::<usize>());

    let mut out = EmissionCensus {
        ring_one_user: 0,
        non_ring_one_user: 0,
        ring_missing: 0,
        non_ring_edges: Vec::new(),
    };
    for &(i, j) in &ring {
        let (va, vb) = (poly_to_mesh[i], poly_to_mesh[j]);
        if va == usize::MAX || vb == usize::MAX || va == vb {
            continue;
        }
        let e = (va.min(vb), va.max(vb));
        match edges.get(&e) {
            Some(&1) => out.ring_one_user += 1,
            Some(_) => {}
            None => out.ring_missing += 1,
        }
    }
    // one-user edges NOT in the loop-aware ring = phantom-fill slits
    for (&(va, vb), &cnt) in &edges {
        if cnt != 1 {
            continue;
        }
        let is_ring = ring
            .iter()
            .any(|&(i, j)| {
                let (ia, ib) = (poly_to_mesh[i], poly_to_mesh[j]);
                ia != usize::MAX && ib != usize::MAX && (ia.min(ib), ia.max(ib)) == (va, vb)
            });
        let is_concat_only = !is_ring
            && concat
                .iter()
                .any(|&(i, j)| {
                    let (ia, ib) = (poly_to_mesh[i], poly_to_mesh[j]);
                    ia != usize::MAX && ib != usize::MAX && (ia.min(ib), ia.max(ib)) == (va, vb)
                });
        if !is_ring {
            out.non_ring_one_user += 1;
            let pa = mesh.vertices[va];
            let pb = mesh.vertices[vb];
            out.non_ring_edges.push((
                (pa.x, pa.y, pa.z),
                (pb.x, pb.y, pb.z),
            ));
            let _ = is_concat_only;
        }
    }
    out
}

#[test]
fn s153_holed_patch_boundary_is_exactly_the_ring() {
    // Env-serialized: the kill-switch test flips the process-global
    // DRAPPER_GAPFILL_RING_PAIRS — the default-leg assertions must not
    // race it (the s89 FLAP_ENV_LOCK pattern).
    let _lock = S153_ENV_LOCK.lock().unwrap();
    let mesh = emit_f55();
    assert!(!mesh.triangles.is_empty(), "emission must be non-empty");
    let cs = census(&mesh, &OUTER_UV, &[&HOLE_UV]);
    // every rim chord present exactly once as a boundary edge
    assert_eq!(cs.ring_missing, 0, "all 174 ring chords must be edges");
    // THE fix invariant: the emission's boundary == the ring; the
    // phantom fill added non-ring one-user chords (measured 6 on f55).
    assert_eq!(
        cs.non_ring_one_user, 0,
        "no non-ring one-user edges allowed (phantom-fill slits)"
    );
}

#[test]
fn s153_hole_rim_fully_used_no_corner_to_hole_chords() {
    let _lock = S153_ENV_LOCK.lock().unwrap();
    let mesh = emit_f55();
    let c = cyl();
    // hole endpoint P1 = first hole point (u=π, v=−0.5)
    let p1 = c.point_at(HOLE_UV[0][0], HOLE_UV[0][1]);
    let p1_idx = mesh
        .vertices
        .iter()
        .position(|v| v.x == p1.x && v.y == p1.y && v.z == p1.z)
        .expect("hole endpoint P1 must be an emission vertex");
    // the outer corner (3.7498, 0.0) = the phantom-pair partner
    let corner = c.point_at(3.74983823250018888, 0.0);
    let corner_idx = mesh
        .vertices
        .iter()
        .position(|v| v.x == corner.x && v.y == corner.y && v.z == corner.z);
    if let Some(ci) = corner_idx {
        // no triangle may span P1 ↔ corner directly (the legacy fill's
        // first phantom triangle did exactly that)
        for tri in &mesh.triangles {
            let has = tri.iter().any(|&k| k as usize == p1_idx);
            let has_c = tri.iter().any(|&k| k as usize == ci);
            assert!(
                !(has && has_c),
                "P1 and the far corner must not share a triangle (phantom fill)"
            );
        }
    }
}

#[test]
fn s153_killswitch_reproduces_legacy_concatenated_scan() {
    let _lock = S153_ENV_LOCK.lock().unwrap();
    // The kill-switch must restore the legacy behavior. Measured on this
    // exact production fixture: the legacy scan reports the two cross-loop
    // wrap pairs as missing and the fill ships 6 non-ring one-user slit
    // chords (the phantom fill triangles' edges, incl. the corner↔hole-
    // endpoint chord); the fix ships 0.
    std::env::set_var("DRAPPER_GAPFILL_RING_PAIRS", "0");
    let mesh_legacy = emit_f55();
    let cs_legacy = census(&mesh_legacy, &OUTER_UV, &[&HOLE_UV]);
    std::env::remove_var("DRAPPER_GAPFILL_RING_PAIRS");
    let mesh_fix = emit_f55();
    let cs_fix = census(&mesh_fix, &OUTER_UV, &[&HOLE_UV]);
    // legacy keeps every ring chord too (the fill only ADDS)
    assert_eq!(cs_legacy.ring_missing, 0);
    // THE class must reproduce under the kill-switch: the legacy leg
    // carries strictly MORE non-ring slit chords than the fix leg
    // (measured 6 vs 0), and at least one of them connects a HOLE rim
    // vertex to an OUTER rim vertex — the cross-loop phantom signature.
    assert!(
        cs_legacy.non_ring_one_user > cs_fix.non_ring_one_user,
        "legacy non-ring slits {} must exceed fix {}",
        cs_legacy.non_ring_one_user,
        cs_fix.non_ring_one_user
    );
    let hole_pts: Vec<(f64, f64, f64)> = HOLE_UV
        .iter()
        .map(|p| {
            let q = cyl().point_at(p[0], p[1]);
            (q.x, q.y, q.z)
        })
        .collect();
    let outer_pts: Vec<(f64, f64, f64)> = OUTER_UV
        .iter()
        .map(|p| {
            let q = cyl().point_at(p[0], p[1]);
            (q.x, q.y, q.z)
        })
        .collect();
    let near = |a: (f64, f64, f64), b: (f64, f64, f64)| -> bool {
        (a.0 - b.0).abs() < 1e-9 && (a.1 - b.1).abs() < 1e-9 && (a.2 - b.2).abs() < 1e-9
    };
    let cross_loop = cs_legacy.non_ring_edges.iter().any(|&(pa, pb)| {
        let (h1, o1) = (hole_pts.iter().any(|&q| near(q, pa)), outer_pts.iter().any(|&q| near(q, pb)));
        let (h2, o2) = (hole_pts.iter().any(|&q| near(q, pb)), outer_pts.iter().any(|&q| near(q, pa)));
        (h1 && o1) || (h2 && o2)
    });
    assert!(
        cross_loop,
        "legacy leg must carry a hole↔outer phantom chord (cross-loop signature)"
    );
}

#[test]
fn s153_hole_free_patch_bitexact_between_legs() {
    let _lock = S153_ENV_LOCK.lock().unwrap();
    // Faces WITHOUT holes: the two scans coincide — the legs must be
    // bit-identical (the corpus gate for Spit/as1/brick/nist/gdt).
    let surface = Surface::Cylinder(cyl());
    let outer_uv_arr: Vec<[f64; 2]> = OUTER_UV.to_vec();
    let outer_3d: Vec<Point3d> = outer_uv_arr.iter().map(|p| cyl().point_at(p[0], p[1])).collect();
    let outer_uv: Vec<Point2d> = outer_uv_arr.iter().map(|p| Point2d::new(p[0], p[1])).collect();
    let params = TriangulationParams::default();

    std::env::set_var("DRAPPER_GAPFILL_RING_PAIRS", "0");
    let m_legacy = triangulate_face_with_boundary_and_holes_uv(
        &surface, &outer_3d, &outer_uv, &[], &[], false, &params,
    );
    std::env::remove_var("DRAPPER_GAPFILL_RING_PAIRS");
    let m_fix = triangulate_face_with_boundary_and_holes_uv(
        &surface, &outer_3d, &outer_uv, &[], &[], false, &params,
    );
    assert_eq!(m_legacy.triangles.len(), m_fix.triangles.len());
    assert_eq!(m_legacy.triangles, m_fix.triangles);
}

#[test]
fn s153_two_hole_patch_ring_ranges_partition() {
    let _lock = S153_ENV_LOCK.lock().unwrap();
    // Multi-hole: the loop-aware scan closes EVERY hole inside its own
    // [start, next) range — the concatenated scan would fabricate
    // cross-loop pairs outer_last→hole0, hole0_last→hole1,
    // hole1_last→outer_first. Two symmetric holes, each a small
    // diamond well inside the patch.
    let surface = Surface::Cylinder(cyl());
    let params = TriangulationParams::default();
    let mk_hole = |uc: f64, vc: f64| -> Vec<[f64; 2]> {
        let du = 0.12;
        let dv = 0.5;
        let pts = [
            [uc, vc - dv],
            [uc + du, vc],
            [uc, vc + dv],
            [uc - du, vc],
        ];
        pts.to_vec()
    };
    let h1 = mk_hole(3.14159265358979, -5.0);
    let h2 = mk_hole(3.14159265358979, -7.5);
    let outer_3d: Vec<Point3d> = OUTER_UV.iter().map(|p| cyl().point_at(p[0], p[1])).collect();
    let outer_uv: Vec<Point2d> = OUTER_UV.iter().map(|p| Point2d::new(p[0], p[1])).collect();
    let h3d = |h: &[[f64; 2]]| -> Vec<Point3d> { h.iter().map(|p| cyl().point_at(p[0], p[1])).collect() };
    let huv = |h: &[[f64; 2]]| -> Vec<Point2d> { h.iter().map(|p| Point2d::new(p[0], p[1])).collect() };
    let mesh = triangulate_face_with_boundary_and_holes_uv(
        &surface, &outer_3d, &outer_uv,
        &[h3d(&h1), h3d(&h2)], &[huv(&h1), huv(&h2)],
        false, &params,
    );
    assert!(!mesh.triangles.is_empty());
    let cs = census(&mesh, &OUTER_UV, &[&h1, &h2]);
    assert_eq!(cs.ring_missing, 0, "all ring chords present (outer + both holes)");
    assert_eq!(cs.non_ring_one_user, 0, "no phantom cross-loop fills (multi-hole)");
}
