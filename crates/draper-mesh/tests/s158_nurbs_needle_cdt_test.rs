//! s158 regression: NURBS NEEDLE-COMB — the Vulcan #10211 ribbon class
//! (the 107-bnd/instance remainder after s157: fid 171 Plane 39 + 8
//! Nurbs ribbons 68), session-158 forensics.
//!
//! MEASURED ROOT (stage bisection + DRAPPER_FLAP_DEBUG): the ribbon
//! emissions are Euler-clean (single-user == rim, zero interior tears)
//! and the final 107 bnd edges exist 2-USER through stages 01–06 — the
//! debt is born at the s89 flap-clean stage: the band-grid results
//! carry EAR-NEEDLE slivers on the dense near-duplicate rims (a
//! rim-pair triangle whose thickness over its shortest edge is below
//! the BREP resolution — f116: 16, f132: 19); post-merge each needle
//! plus the planar partner's rim ear forms a >170° same-side
//! cross-face pair, remove_cross_face_fold_flaps eats the needle
//! (calibrated sub-resolution ear rule) and orphans the seam: the rim
//! segment (→39 bnd on the PLANE) and two interior chords (→68 on the
//! RIBBONS).
//!
//! The s158 fix (`DRAPPER_NURBS_NEEDLE_CDT`, default on): when the
//! final cascade result still carries bait needles, swap it for the
//! per-face CDT under never-worsen gates (rim >=, non-rim debt <=,
//! needles strictly fewer, fold-gated cf <= ff, s82 overlap guard).
//!
//! This test replays the EXACT production geometry of BREP#10211 face
//! 116 (STEP #22445): the production rational B-spline surface
//! (#64933: deg 2/3, 3×8 grid, u∈[0,1], v∈[1.7484,4.7671]) and the
//! cached UV ring (196 pts, forensic dump of the retry CDT input).
//! UV-level contract:
//!   1. (default) every rim edge covered, ZERO non-rim single-user
//!      edges, ZERO sub-resolution rim needles in the final emission;
//!   2. (kill-switch DRAPPER_NURBS_NEEDLE_CDT=0) the band/legacy
//!      emission still carries sub-tol rim needles — proving the test
//!      discriminates the two emissions.

use draper_geometry::{NurbsSurface, Point2d, Point3d, Surface};
use draper_mesh::parametric_domain::{
    clear_vertex_resolution_tol, set_vertex_resolution_tol, triangulate_surface_consistent,
};
use draper_mesh::triangulate::TriangulationParams;
use std::collections::HashMap;

/// The production rational B-spline of Vulcan #10211 f116
/// (STEP #64933 — BOUNDED_SURFACE + B_SPLINE_SURFACE(2,3) +
/// B_SPLINE_SURFACE_WITH_KNOTS((3,3),(4,2,2,4),(0,1),
/// (1.74845,2,4.51550,4.76705)) + RATIONAL_B_SPLINE_SURFACE).
fn f116_nurbs() -> NurbsSurface {
    let control_points: Vec<Vec<Point3d>> = vec![
        vec![Point3d::new(-0.3342981759646892, 1.2044678056286202, 0.08758582577009452), Point3d::new(-0.3424587781153662, 1.2022033463484598, 0.0878072887251811), Point3d::new(-0.3505961593402761, 1.19985584542949, 0.08802698497950792), Point3d::new(-0.4398324601359452, 1.17312364356421, 0.09042366113728352), Point3d::new(-0.5185059970669289, 1.1405371417925605, 0.0924221039371299), Point3d::new(-0.600518197372953, 1.09633463366488, 0.09437538586405513), Point3d::new(-0.6079331034531502, 1.0922400208162206, 0.09455073966669295), Point3d::new(-0.6153057735815753, 1.0880702180128, 0.09472384344539764)],
        vec![Point3d::new(-0.3358962541430661, 1.2040243404831399, 0.026926980771511202), Point3d::new(-0.3440507429822991, 1.20174983140396, 0.02715967002486591), Point3d::new(-0.352179738470358, 1.1993930662416101, 0.0273904375594456), Point3d::new(-0.44121052358035606, 1.17259485646893, 0.029904680205582696), Point3d::new(-0.5197652825067772, 1.13996093274413, 0.03200295302840221), Point3d::new(-0.6016750081276352, 1.09570089863459, 0.03405409905874351), Point3d::new(-0.6090730069346733, 1.09160541034742, 0.03423804715112782), Point3d::new(-0.616427158922941, 1.0874359318771603, 0.0344195918566229)],
        vec![Point3d::new(-0.31971607534659413, 1.1455542327888202, 0.025623595263745705), Point3d::new(-0.3274718934992562, 1.1434020961205102, 0.025845057706451607), Point3d::new(-0.335205651540299, 1.1411710339657104, 0.0260647537043228), Point3d::new(-0.42001583181653507, 1.1157647493129499, 0.028461429862100013), Point3d::new(-0.49478716131570916, 1.08479453802917, 0.03045987266194691), Point3d::new(-0.5727315564865754, 1.0427844743046102, 0.03241315458887011), Point3d::new(-0.5797786915705123, 1.03889294975531, 0.03258850860064131), Point3d::new(-0.5867856939333073, 1.0349299601847601, 0.0327616127971638)],
    ];
    let weights: Vec<Vec<f64>> = vec![
        vec![1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0],
        vec![0.7147380077908901, 0.7147557641891601, 0.7147947631910201, 0.7154998587455601, 0.7160869302338301, 0.71666017773128, 0.7166907864002201, 0.71670302916238],
        vec![1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0],
    ];
    NurbsSurface {
        u_degree: 2,
        v_degree: 3,
        control_points,
        weights,
        u_knots: [0.0, 0.0, 0.0, 1.0, 1.0, 1.0].to_vec(),
        v_knots: [1.7484498500823999, 1.7484498500823999, 1.7484498500823999, 1.7484498500823999, 2.0, 2.0, 4.5155015930050997, 4.5155015930050997, 4.7670516490935997, 4.7670516490935997, 4.7670516490935997, 4.7670516490935997].to_vec(),
        u_closed: false,
        v_closed: false,
    }
}

/// The production cached UV ring of f116 (196 points — the deduplicated
/// edge-cache chain; consecutive points include the near-duplicate
/// pairs that drive the needle wheel), forensic dump of the s158 retry
/// CDT input.
fn f116_ring_uv() -> Vec<Point2d> {
    vec![
Point2d::new(5.98e-15, 4.515501593005048),
    Point2d::new(6.82e-15, 4.469765200404948),
    Point2d::new(6.76e-15, 4.424028807804844),
    Point2d::new(6.5e-15, 4.3782924152047435),
    Point2d::new(4.53e-15, 4.332556022604655),
    Point2d::new(5.13e-15, 4.286819630004546),
    Point2d::new(5.1e-15, 4.241083237404459),
    Point2d::new(5.29e-15, 4.195346844804357),
    Point2d::new(3.73e-15, 4.149610452204246),
    Point2d::new(4.69e-15, 4.103874059604147),
    Point2d::new(5.58e-15, 4.058137667004062),
    Point2d::new(2.74e-15, 4.012401274403961),
    Point2d::new(3.15e-15, 3.966664881803863),
    Point2d::new(3.67e-15, 3.9209284892037783),
    Point2d::new(4.67e-15, 3.8751920966036804),
    Point2d::new(3.58e-15, 3.829455704003585),
    Point2d::new(4.59e-15, 3.783719311403489),
    Point2d::new(3.31e-15, 3.737982918803383),
    Point2d::new(2.31e-15, 3.6922465262032986),
    Point2d::new(2.96e-15, 3.6465101336032073),
    Point2d::new(3.08e-15, 3.600773741003115),
    Point2d::new(3.6e-15, 3.5550373484030255),
    Point2d::new(4.76e-15, 3.5093009558029347),
    Point2d::new(3.3e-15, 3.463564563202845),
    Point2d::new(3.38e-15, 3.4178281706027462),
    Point2d::new(4.39e-15, 3.372091778002657),
    Point2d::new(4.39e-15, 3.3263553854025676),
    Point2d::new(3.22e-15, 3.280618992802477),
    Point2d::new(4.43e-15, 3.234882600202393),
    Point2d::new(2.93e-15, 3.189146207602295),
    Point2d::new(3.74e-15, 3.143409815002208),
    Point2d::new(5.55e-15, 3.097673422402115),
    Point2d::new(4.89e-15, 3.0519370298020245),
    Point2d::new(4.83e-15, 3.006200637201938),
    Point2d::new(4.76e-15, 2.9604642446018543),
    Point2d::new(5.45e-15, 2.9147278520017714),
    Point2d::new(4.99e-15, 2.868991459401667),
    Point2d::new(4.43e-15, 2.823255066801587),
    Point2d::new(6.19e-15, 2.777518674201497),
    Point2d::new(5.66e-15, 2.7317822816014137),
    Point2d::new(5.8e-15, 2.686045889001324),
    Point2d::new(6.19e-15, 2.6403094964012306),
    Point2d::new(7.22e-15, 2.594573103801138),
    Point2d::new(7.61e-15, 2.5488367112010524),
    Point2d::new(8.8e-15, 2.5031003186009655),
    Point2d::new(7.76e-15, 2.457363926000885),
    Point2d::new(7.94e-15, 2.4116275334007904),
    Point2d::new(1.086e-14, 2.3658911408007075),
    Point2d::new(1.174e-14, 2.320154748200615),
    Point2d::new(1.017e-14, 2.274418355600531),
    Point2d::new(1.21e-14, 2.2286819630004437),
    Point2d::new(1.129e-14, 2.182945570400348),
    Point2d::new(1.277e-14, 2.1372091778002584),
    Point2d::new(1.358e-14, 2.0914727852001764),
    Point2d::new(1.31e-14, 2.045736392600083),
    Point2d::new(1.491e-14, 1.9999999999999938),
    Point2d::new(0.02367982160088435, 2.0000000000000564),
    Point2d::new(0.04705491363064706, 2.000000000000064),
    Point2d::new(0.07014386917926649, 2.000000000000048),
    Point2d::new(0.09296451446680103, 2.0000000000000493),
    Point2d::new(0.11553396876968051, 2.0000000000000577),
    Point2d::new(0.1378687001846701, 2.000000000000049),
    Point2d::new(0.1599845776355367, 2.0000000000000577),
    Point2d::new(0.18189691948861533, 2.000000000000054),
    Point2d::new(0.20362053910966862, 2.0000000000000484),
    Point2d::new(0.2251697876636457, 2.000000000000053),
    Point2d::new(0.24655859443284114, 2.000000000000054),
    Point2d::new(0.26780050490513724, 2.0000000000000475),
    Point2d::new(0.28890871686318886, 2.000000000000053),
    Point2d::new(0.309896114687427, 2.0000000000000604),
    Point2d::new(0.33077530206926076, 2.000000000000057),
    Point2d::new(0.35155863331734416, 2.0000000000000564),
    Point2d::new(0.3722582434267139, 2.0000000000000484),
    Point2d::new(0.3928860770708194, 2.0000000000000546),
    Point2d::new(0.41345391666644016, 2.0000000000000564),
    Point2d::new(0.43397340965443004, 2.000000000000054),
    Point2d::new(0.45445609513215707, 2.0000000000000573),
    Point2d::new(0.4749134299681586, 2.0000000000000497),
    Point2d::new(0.4953568145258297, 2.000000000000055),
    Point2d::new(0.5157976181188777, 2.0000000000000533),
    Point2d::new(0.5362472043199695, 2.0000000000000506),
    Point2d::new(0.5567169562421619, 2.0000000000000506),
    Point2d::new(0.577218301912697, 2.0000000000000533),
    Point2d::new(0.5977627398597539, 2.00000000000005),
    Point2d::new(0.6183618650340499, 2.0000000000000515),
    Point2d::new(0.63902739519006, 2.0000000000000537),
    Point2d::new(0.6597711977995934, 2.00000013008734),
    Point2d::new(0.6621427466756556, 2.045567651647629),
    Point2d::new(0.6645224761833884, 2.091133268768499),
    Point2d::new(0.666910787852716, 2.136697677631914),
    Point2d::new(0.6693080785175408, 2.1822615800445346),
    Point2d::new(0.6717147401768238, 2.2278256833633616),
    Point2d::new(0.6741311598555546, 2.27339070042191),
    Point2d::new(0.6765577194655065, 2.318957349457035),
    Point2d::new(0.6789947956657191, 2.3645263540362764),
    Point2d::new(0.6814427597219413, 2.410098442985623),
    Point2d::new(0.6839019773651012, 2.4556743503177434),
    Point2d::new(0.6863728086492015, 2.501254815160681),
    Point2d::new(0.6888556078070364, 2.5468405816868636),
    Point2d::new(0.691350723104643, 2.5924323990423668),
    Point2d::new(0.6938584966941572, 2.6380310212766096),
    Point2d::new(0.6963792644647404, 2.683637207272264),
    Point2d::new(0.6989133558905012, 2.729251720675258),
    Point2d::new(0.7014610938772702, 2.7748753298250937),
    Point2d::new(0.7040227946060477, 2.820508807685268),
    Point2d::new(0.7065987673741312, 2.8661529317737466),
    Point2d::new(0.7091893144332756, 2.911808484093533),
    Point2d::new(0.7117947308250233, 2.9574762510632833),
    Point2d::new(0.7144153042128997, 3.003157023447874),
    Point2d::new(0.7170513147113498, 3.048851596288923),
    Point2d::new(0.7197030347115033, 3.0945607688352608),
    Point2d::new(0.722370728703397, 3.140285344473226),
    Point2d::new(0.7250546530948763, 3.186026130656921),
    Point2d::new(0.7277550560266205, 3.2317839388380625),
    Point2d::new(0.7304717822747069, 3.2775570482756087),
    Point2d::new(0.7332030244854831, 3.3233310147898227),
    Point2d::new(0.7359494619749745, 3.3691040124891907),
    Point2d::new(0.7387122079437102, 3.414876762429009),
    Point2d::new(0.7414923778153664, 3.4606500018894213),
    Point2d::new(0.7442910890366399, 3.5064244843249837),
    Point2d::new(0.7471094608832126, 3.5522009793151867),
    Point2d::new(0.749948614269545, 3.5979802725157213),
    Point2d::new(0.7528096715630541, 3.6437631656105895),
    Point2d::new(0.7556937563997166, 3.689550476265106),
    Point2d::new(0.7586019935007188, 3.735343038079754),
    Point2d::new(0.7615355084903302, 3.7811417005448056),
    Point2d::new(0.764495427709596, 3.826947328996039),
    Point2d::new(0.7674828780301651, 3.8727608045709516),
    Point2d::new(0.770498986661279, 3.918583024166225),
    Point2d::new(0.7735448809550961, 3.9644149003959064),
    Point2d::new(0.7766216882018444, 4.010257361550337),
    Point2d::new(0.7797305354186264, 4.056111351556336),
    Point2d::new(0.7828725491300262, 4.101977829937917),
    Point2d::new(0.7860488551335543, 4.147857771778165),
    Point2d::new(0.7892605782598185, 4.19375216768195),
    Point2d::new(0.7925088421125485, 4.239662023739539),
    Point2d::new(0.7957947687972021, 4.285588361491327),
    Point2d::new(0.7991194786326915, 4.331532217893319),
    Point2d::new(0.8024840898445122, 4.377494645283767),
    Point2d::new(0.8058897182384527, 4.4234767113507525),
    Point2d::new(0.8093374768538933, 4.469479499100823),
    Point2d::new(0.8128284755945374, 4.515504106828633),
    Point2d::new(0.7980502692906044, 4.515504027176069),
    Point2d::new(0.78327205304178, 4.515503947867114),
    Point2d::new(0.7684938257284216, 4.515503868968268),
    Point2d::new(0.7537155863196048, 4.515503790546428),
    Point2d::new(0.7389373340721517, 4.515503712668832),
    Point2d::new(0.7241590677135556, 4.515503635402882),
    Point2d::new(0.7093807866440985, 4.515503558815803),
    Point2d::new(0.6946024898879153, 4.515503482974722),
    Point2d::new(0.6798241766036592, 4.5155034079463094),
    Point2d::new(0.6650458459861084, 4.515503333796606),
    Point2d::new(0.6502674972690966, 4.515503260590959),
    Point2d::new(0.6354891297282803, 4.515503188393673),
    Point2d::new(0.6207107426838346, 4.515503117267961),
    Point2d::new(0.6059323356351742, 4.515503047275695),
    Point2d::new(0.5911539077202158, 4.5155029784772545),
    Point2d::new(0.5763754584523108, 4.515502910931345),
    Point2d::new(0.5615969875731391, 4.515502844694862),
    Point2d::new(0.5468184945436227, 4.515502779822668),
    Point2d::new(0.5320399790420014, 4.515502716367545),
    Point2d::new(0.5172614406327188, 4.515502654379931),
    Point2d::new(0.5024828792026207, 4.515502593907835),
    Point2d::new(0.4877042945097096, 4.5155025349967985),
    Point2d::new(0.47292568641094435, 4.515502477689647),
    Point2d::new(0.45814705488491486, 4.515502422026461),
    Point2d::new(0.44336839997464755, 4.515502368044463),
    Point2d::new(0.4285897215635137, 4.5155023157779794),
    Point2d::new(0.4138110200245225, 4.515502265258309),
    Point2d::new(0.3990322953305643, 4.515502216513733),
    Point2d::new(0.38425354778996335, 4.515502169569432),
    Point2d::new(0.3694747776204905, 4.5155021244474804),
    Point2d::new(0.3546959854138795, 4.515502081166826),
    Point2d::new(0.33991717134042226, 4.515502039743271),
    Point2d::new(0.32513833589234054, 4.51550200018952),
    Point2d::new(0.31035947969719363, 4.5155019625151835),
    Point2d::new(0.29558060326085067, 4.51550192672678),
    Point2d::new(0.2808017071668797, 4.515501892827831),
    Point2d::new(0.2660227920401437, 4.515501860818873),
    Point2d::new(0.2512438586283235, 4.515501830697573),
    Point2d::new(0.23646490764260603, 4.515501802458761),
    Point2d::new(0.2216859398481968, 4.515501776094478),
    Point2d::new(0.20690695604274242, 4.515501751594189),
    Point2d::new(0.1921279570533501, 4.5155017289447725),
    Point2d::new(0.17734894373355584, 4.515501708130612),
    Point2d::new(0.16256991696036463, 4.515501689133852),
    Point2d::new(0.147790877631185, 4.515501671934293),
    Point2d::new(0.1330118266609214, 4.515501656509711),
    Point2d::new(0.1182327649789522, 4.515501642835847),
    Point2d::new(0.10345369352630722, 4.515501630886602),
    Point2d::new(0.0886746132528009, 4.515501620634142),
    Point2d::new(0.07389552511429914, 4.515501612048996),
    Point2d::new(0.05911643007006361, 4.515501605100219),
    Point2d::new(0.04433732908020882, 4.51550159975551),
    Point2d::new(0.0295582231032298, 4.5155015959813465),
    Point2d::new(0.01477911309369247, 4.515501593743075)
    ]
}

/// The needle census — mirror of the s158 counter
/// (rim-pair triangle whose thickness over its shortest edge is below
/// res_tol; the same formula remove_cross_face_fold_flaps uses).
fn count_rim_needles(
    mesh: &draper_mesh::TriangleMesh,
    ring_3d: &[Point3d],
    res_tol: f64,
) -> usize {
    let n_ring = ring_3d.len();
    let mut by_pos: HashMap<(u64, u64, u64), u32> = HashMap::new();
    for (vi, p) in mesh.vertices.iter().enumerate() {
        by_pos.insert((p.x.to_bits(), p.y.to_bits(), p.z.to_bits()), vi as u32);
    }
    let mut ring_vi: Vec<Option<u32>> = Vec::with_capacity(n_ring);
    for p in ring_3d.iter() {
        ring_vi.push(by_pos.get(&(p.x.to_bits(), p.y.to_bits(), p.z.to_bits())).copied());
    }
    let mut consecutive: std::collections::HashSet<(u32, u32)> = std::collections::HashSet::new();
    for i in 0..n_ring {
        let j = (i + 1) % n_ring;
        if let (Some(a), Some(b)) = (ring_vi[i], ring_vi[j]) {
            if a != b {
                consecutive.insert((a.min(b), a.max(b)));
            }
        }
    }
    let mut n = 0usize;
    for tri in &mesh.triangles {
        let has_rim = (0..3).any(|k| {
            let a = tri[k];
            let b = tri[(k + 1) % 3];
            a != b && consecutive.contains(&(a.min(b), a.max(b)))
        });
        if !has_rim {
            continue;
        }
        let p = |i: usize| mesh.vertices[i];
        let pa = p(tri[0] as usize);
        let pb = p(tri[1] as usize);
        let pc = p(tri[2] as usize);
        let e1 = [pb.x - pa.x, pb.y - pa.y, pb.z - pa.z];
        let e2 = [pc.x - pa.x, pc.y - pa.y, pc.z - pa.z];
        let cx = e1[1] * e2[2] - e1[2] * e2[1];
        let cy = e1[2] * e2[0] - e1[0] * e2[2];
        let cz = e1[0] * e2[1] - e1[1] * e2[0];
        let cross = (cx * cx + cy * cy + cz * cz).sqrt();
        if cross <= 1e-30 {
            continue;
        }
        let l01 = (e1[0] * e1[0] + e1[1] * e1[1] + e1[2] * e1[2]).sqrt();
        let e3 = [pc.x - pb.x, pc.y - pb.y, pc.z - pb.z];
        let l12 = (e3[0] * e3[0] + e3[1] * e3[1] + e3[2] * e3[2]).sqrt();
        let e4 = [pa.x - pc.x, pa.y - pc.y, pa.z - pc.z];
        let l20 = (e4[0] * e4[0] + e4[1] * e4[1] + e4[2] * e4[2]).sqrt();
        let shortest = l01.min(l12).min(l20);
        if shortest > 1e-15 && cross / shortest < res_tol {
            n += 1;
        }
    }
    n
}

/// UV-level emission contract: (ring edges present, non-rim single-user
/// edges) — the s157 pattern (bit-key 3D positions identify rim verts).
fn emission_contract(
    mesh: &draper_mesh::TriangleMesh,
    ring_3d: &[Point3d],
) -> (usize, usize) {
    let n_ring = ring_3d.len();
    let mut by_pos: HashMap<(u64, u64, u64), u32> = HashMap::new();
    for (vi, p) in mesh.vertices.iter().enumerate() {
        by_pos.insert((p.x.to_bits(), p.y.to_bits(), p.z.to_bits()), vi as u32);
    }
    let mut ring_vi: Vec<Option<u32>> = Vec::with_capacity(n_ring);
    for p in ring_3d.iter() {
        ring_vi.push(by_pos.get(&(p.x.to_bits(), p.y.to_bits(), p.z.to_bits())).copied());
    }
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
    // Production-like params (the s157 test pattern): the exact Steiner
    // budget is not part of the contract — the near-duplicate rim +
    // any interior lattice reproduces the needle wheel in the legacy
    // leg.
    let mut p = TriangulationParams::default();
    p.max_deviation = 0.01;
    p.max_edge_length = 0.1;
    p.max_angular_deviation = 0.35;
    p
}

#[test]
fn s158_nurbs_needle_comb_cleans_the_ribbon_seam() {
    let nurbs = f116_nurbs();
    let ring_uv = f116_ring_uv();
    let n_ring = ring_uv.len();
    let ring_3d: Vec<Point3d> = ring_uv
        .iter()
        .map(|p| nurbs.point_at(p.u, p.v))
        .collect();
    let surface = Surface::Nurbs(nurbs);
    let params = tri_params();

    // The BREP resolution for #10211 (the s158 FLAPRM ruler: the flap
    // pass and the needle census both read merge_tol 2e-4).
    set_vertex_resolution_tol(2e-4);

    // Leg 1 — default (retry ON): the final emission carries ZERO
    // sub-resolution rim needles and zero non-rim single-user edges.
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
        "s158: the ribbon patch must triangulate"
    );
    let (ring_present, non_rim_single) = emission_contract(&mesh, &ring_3d);
    assert!(
        ring_present >= n_ring - 2,
        "s158: rim coverage must be kept (got {} of {})",
        ring_present,
        n_ring
    );
    assert_eq!(
        non_rim_single, 0,
        "s158: the needle-comb retry must leave zero non-rim single-user edges"
    );
    let needles = count_rim_needles(&mesh, &ring_3d, 2e-4);
    assert_eq!(
        needles, 0,
        "s158: the needle-comb retry must leave zero sub-resolution rim \
         needles (got {})",
        needles
    );
    clear_vertex_resolution_tol();

    // Leg 2 — kill-switch: the band/legacy emission still carries the
    // needle bait (strictly more needles), proving this test
    // discriminates the two emissions.
    std::env::set_var("DRAPPER_NURBS_NEEDLE_CDT", "0");
    set_vertex_resolution_tol(2e-4);
    let legacy = triangulate_surface_consistent(
        &surface,
        &ring_3d,
        &ring_uv,
        &[],
        &[],
        true,
        &params,
    );
    std::env::remove_var("DRAPPER_NURBS_NEEDLE_CDT");
    clear_vertex_resolution_tol();
    let legacy_needles = count_rim_needles(&legacy, &ring_3d, 2e-4);
    assert!(
        legacy_needles > 0,
        "s158 kill-switch leg: the legacy/band emission must reproduce \
         the needle bait on this polygon — otherwise this test no longer \
         discriminates the retry (got 0)"
    );
    assert!(
        legacy_needles > needles,
        "s158: the retry must strictly reduce the bait needles \
         (legacy {} vs retried {})",
        legacy_needles,
        needles
    );
}
