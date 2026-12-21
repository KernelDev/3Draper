//! s159 regression: NURBS NEEDLE-COMB POCKET-COMB — the opt-in local
//! rescue for the corner-wheel needle chains of the accepted band
//! emission (the Vulcan #10211 f131 class), session-159 forensics.
//!
//! MEASURED ROOT (s159 stage-01 + retry-dump forensics): the surviving
//! band needles are CORNER WHEELS — fans of sub-tol rim ears over the
//! DENSE near-collinear rim polyline at the converging trapezoid
//! corners (f131: 23 bait tris in 4 chains, thickness 1e-5 → res_tol).
//! The wholesale per-face CDT swap cannot take these faces (its own
//! retry measurement: the sliver-guard DROPS the near-collinear
//! corridor lattice — f131 34/58 Steiners — leaving tent chords that
//! FOLD in 3D), so the needles stay and the flap-pass orphans the seam.
//!
//! The s159 pocket-comb (opt-in `DRAPPER_NURBS_POCKET_COMB=1`, default
//! OFF): re-triangulate each needle-chain POCKET (chain + 2-ring
//! dilation) with the production per-face CDT under per-pocket
//! never-worsen gates (needles strictly fewer, rim >=, extra <=,
//! folds <=, overlap).  Default OFF is bit-exact s158 — the comb
//! shifts the weld-coupled instance pool and births weld-born REAL
//! pairs on f127 seams (Vulcan REAL 2 → 12; the s131 lesson, third
//! repetition: emission-local fixes are not instance-monotone on
//! weld-coupled families).
//!
//! This test replays the EXACT production geometry of BREP#10211 face
//! 131: the production rational B-spline (#64944: deg 2/3, 3×8 grid,
//! u∈[0,1], v∈[2.0,4.3214]) and the cached UV ring (220 pts, forensic
//! dump of the retry CDT input).  Contract:
//!   1. (default OFF leg) the emission keeps its needle bait — the
//!      comb never fires without the opt-in;
//!   2. (opt-in leg) the emission contract holds (rim coverage kept,
//!      zero non-rim single-user edges) and the bait needles strictly
//!      drop.

use draper_geometry::{NurbsSurface, Point2d, Point3d, Surface};
use draper_mesh::parametric_domain::{
    clear_vertex_resolution_tol, set_vertex_resolution_tol, triangulate_surface_consistent,
};
use draper_mesh::triangulate::TriangulationParams;
use std::collections::HashMap;

/// The production rational B-spline of Vulcan #10211 f131
/// (STEP #64944 — BOUNDED_SURFACE + B_SPLINE_SURFACE(2,3) 3×8 +
/// B_SPLINE_SURFACE_WITH_KNOTS((3,3),(4,2,2,4),(0,1),
/// (2.0,2.8215633110235996,3.0586304863579001,4.3213824835134007)) +
/// RATIONAL_B_SPLINE_SURFACE).
fn f131_nurbs() -> NurbsSurface {
    let control_points: Vec<Vec<Point3d>> = vec![
        vec![
            Point3d::new(-0.68615558815980326, -1.04483994412402, 0.069806674435275634),
            Point3d::new(-0.66271184888484325, -1.0602356540615403, 0.068892296761807109),
            Point3d::new(-0.63874780335716530, -1.0748431796668505, 0.067971975814976396),
            Point3d::new(-0.60727364430291308, -1.0926043283622400, 0.066781323636480303),
            Point3d::new(-0.60018669468350427, -1.0965133052560603, 0.066514374037448823),
            Point3d::new(-0.55511535405177215, -1.1208056214378701, 0.064823849356346525),
            Point3d::new(-0.51610642421732289, -1.1392947085535801, 0.063392917948460623),
            Point3d::new(-0.47625011981610205, -1.1557187475225601, 0.061962231728535426),
        ],
        vec![
            Point3d::new(-0.68792069001586043, -1.0436807861984101, 0.0082467666984106913),
            Point3d::new(-0.66450291048956422, -1.0591161547076802, 0.0072849765253015092),
            Point3d::new(-0.64057103839262219, -1.0737592274954899, 0.0063171883203981885),
            Point3d::new(-0.60914433307472715, -1.0915645848681501, 0.0050653379216343908),
            Point3d::new(-0.60206585022362824, -1.0954847131837104, 0.0047845807462084198),
            Point3d::new(-0.55702493125960817, -1.1198604914494701, 0.0030056961572783604),
            Point3d::new(-0.51805244706159204, -1.1384121249766306, 0.0015004264961268401),
            Point3d::new(-0.47825081019953697, -1.1548943003663301, -3.9383620358017200e-6),
        ],
        vec![
            Point3d::new(-0.65412133269039430, -0.99218784442594499, 0.0078444431600917328),
            Point3d::new(-0.63184040288346521, -1.0068199271505502, 0.0069300654866248030),
            Point3d::new(-0.60906497401393711, -1.0207029194858703, 0.0060097445397913410),
            Point3d::new(-0.57915193324881931, -1.0375831152059398, 0.0048190923612960613),
            Point3d::new(-0.57241649633047220, -1.0412982068458299, 0.0045521427622641714),
            Point3d::new(-0.52958069419409415, -1.0643856241450405, 0.0028616180811637799),
            Point3d::new(-0.49250660727944923, -1.0819576525398000, 0.0014306866732764199),
            Point3d::new(-0.45462717557653504, -1.0975670591759501, 4.5335056730795310e-10),
        ],
    ];
    let weights: Vec<Vec<f64>> = vec![
        vec![1.0; 8],
        vec![
            0.7094136592560900,
            0.7091425870476700,
            0.7088695973079600,
            0.7085162144003701,
            0.7084369710968999,
            0.7079350587698101,
            0.7075098394741102,
            0.7070843075745301,
        ],
        vec![1.0; 8],
    ];
    NurbsSurface {
        u_degree: 2,
        v_degree: 3,
        control_points,
        weights,
        u_knots: [0.0, 0.0, 0.0, 1.0, 1.0, 1.0].to_vec(),
        v_knots: [
            2.0, 2.0, 2.0, 2.0, 2.8215633110235996, 2.8215633110235996, 3.0586304863579001,
            3.0586304863579001, 4.3213824835134007, 4.3213824835134007, 4.3213824835134007,
            4.3213824835134007,
        ]
        .to_vec(),
        u_closed: false,
        v_closed: false,
    }
}

/// The production cached UV ring of f131 (220 points — the deduplicated
/// edge-cache chain incl. the near-duplicate corner runs; forensic dump
/// of the s158 retry CDT input, the same source as the s158 f116 fixture).
fn f131_ring_uv() -> Vec<Point2d> {
    vec![
        Point2d::new(6.16e-15, 4.299152281763067), Point2d::new(6.373657e-11, 4.27659734004791), Point2d::new(5.1388075e-10, 4.254042398346069), Point2d::new(1.73682144e-09, 4.231487456672849),
        Point2d::new(4.11899282e-09, 4.208932515043515), Point2d::new(8.04687944e-09, 4.186377573473347), Point2d::new(1.390701421e-08, 4.163822631977629), Point2d::new(2.20859807e-08, 4.141267690571636),
        Point2d::new(3.297041151e-08, 4.118712749270629), Point2d::new(4.694698749e-08, 4.096157808089891), Point2d::new(6.440244939e-08, 4.073602867044679), Point2d::new(8.57235719e-08, 4.051047926150264),
        Point2d::new(1.1129719734e-07, 4.028492985421873), Point2d::new(1.4151020338e-07, 4.005938044874774), Point2d::new(1.7674952532e-07, 3.983383104524211), Point2d::new(2.1740214971e-07, 3.960828164385423),
        Point2d::new(2.6385510756e-07, 3.9382732244736367), Point2d::new(3.1649548814e-07, 3.9157182848040675), Point2d::new(3.7571042013e-07, 3.8931633453919368), Point2d::new(4.4188709008e-07, 3.8706084062524564),
        Point2d::new(5.1541273626e-07, 3.8480534674007876), Point2d::new(5.966746421e-07, 3.8254985288521515), Point2d::new(6.8606013953e-07, 3.802943590621728), Point2d::new(7.8395662067e-07, 3.7803886527246497),
        Point2d::new(8.9075151268e-07, 3.7578337151761163), Point2d::new(1.00683231091e-06, 3.7352787779912258), Point2d::new(1.132586546e-06, 3.7127238411851256), Point2d::new(1.2684018057e-06, 3.690168904772935),
        Point2d::new(1.41466572583e-06, 3.667613968769757), Point2d::new(1.57176599312e-06, 3.645059033190686), Point2d::new(1.74009034739e-06, 3.6225040980507957), Point2d::new(1.92002657335e-06, 3.599949163365114),
        Point2d::new(2.11196250787e-06, 3.577394229148742), Point2d::new(2.31628603718e-06, 3.5548392954166914), Point2d::new(2.53338510129e-06, 3.532284362183965), Point2d::new(2.76364768634e-06, 3.509729429465557),
        Point2d::new(3.00746183153e-06, 3.487174497276465), Point2d::new(3.26521562089e-06, 3.4646195656316237), Point2d::new(3.53729719447e-06, 3.4420646345460075), Point2d::new(3.82409474164e-06, 3.4195097040345295),
        Point2d::new(4.12599649544e-06, 3.3969547741120985), Point2d::new(4.44339074525e-06, 3.3743998447936034), Point2d::new(4.7766658306e-06, 3.351844916093911), Point2d::new(5.12621013301e-06, 3.3292899880278717),
        Point2d::new(5.49241209809e-06, 3.3067350606103014), Point2d::new(5.87566020317e-06, 3.284180133856035), Point2d::new(6.27634299227e-06, 3.261625207779811), Point2d::new(6.69484904297e-06, 3.2390702823964435),
        Point2d::new(7.13156700302e-06, 3.2165153577206396), Point2d::new(7.58688554829e-06, 3.1939604337671206), Point2d::new(8.06119341407e-06, 3.1714055105506023), Point2d::new(8.5548793907e-06, 3.148850588085724),
        Point2d::new(9.06833230636e-06, 3.1262956663871866), Point2d::new(9.60194104996e-06, 3.1037407454695667), Point2d::new(1.015609454984e-05, 3.0811858253474957), Point2d::new(1.073118178977e-05, 3.0586309060355217),
        Point2d::new(0.00568277721951948, 3.0588200796703733), Point2d::new(0.0113822086508758, 3.059050994640319), Point2d::new(0.01710840084846354, 3.059322982461721), Point2d::new(0.0228607574665129, 3.0596353755240013),
        Point2d::new(0.02863871007843755, 3.059987507096264), Point2d::new(0.03444171858551125, 3.0603787113329632), Point2d::new(0.04026927142042405, 3.060808323278633), Point2d::new(0.04612088487385494, 3.0612756788719477),
        Point2d::new(0.05199610388955635, 3.0617801149485273), Point2d::new(0.05789450161404056, 3.0623209692431206), Point2d::new(0.06381568003390041, 3.0628975803906484), Point2d::new(0.06975926894488908, 3.063509287926717),
        Point2d::new(0.07572492693192227, 3.0641554322867512), Point2d::new(0.08171234129177823, 3.064835354804646), Point2d::new(0.0877212275116614, 3.0655483977103453), Point2d::new(0.09375132972187881, 3.0662939041264834),
        Point2d::new(0.09980242060369933, 3.0670712180643966), Point2d::new(0.10587430140345132, 3.067879684418922), Point2d::new(0.11196680198888644, 3.068718648962515), Point2d::new(0.1180797806369043, 3.0695874583385576),
        Point2d::new(0.12421312449743514, 3.0704854600535545), Point2d::new(0.13036674909031165, 3.071412002468654), Point2d::new(0.1365405986538363, 3.072366434790224), Point2d::new(0.1427346460040187, 3.0733481070595627),
        Point2d::new(0.14894889256324478, 3.0743563701417815), Point2d::new(0.1551833684261076, 3.075390575713621), Point2d::new(0.1614381320187468, 3.0764500762509663), Point2d::new(0.16771327076789627, 3.0775342250143827),
        Point2d::new(0.17400890051799897, 3.078642376035009), Point2d::new(0.18032516536712362, 3.0797738840993887), Point2d::new(0.18666223868040724, 3.0809281047317563), Point2d::new(0.19302032166434988, 3.0821043941785287),
        Point2d::new(0.19939964437840696, 3.0833021093890203), Point2d::new(0.20580046562259804, 3.0845206079964402), Point2d::new(0.21222307247148445, 3.085759248298641), Point2d::new(0.21866778030257253, 3.0870173892374178),
        Point2d::new(0.22513493317492758, 3.0882943903762703), Point2d::new(0.23162490376319056, 3.0895896118778015), Point2d::new(0.23813809271224282, 3.09090241448163), Point2d::new(0.24467492931625046, 3.0922321594786975),
        Point2d::new(0.2512358711224516, 3.093578208686878), Point2d::new(0.2578214039510802, 3.09493992442479), Point2d::new(0.26443204188661684, 3.0963166694846076), Point2d::new(0.27106832714694573, 3.0977078071047943),
        Point2d::new(0.2777269698839153, 3.0991118203922734), Point2d::new(0.2843636232883549, 3.1005178429009943), Point2d::new(0.2909662760190677, 3.101922427854269), Point2d::new(0.29753585041936165, 3.1033250874835674),
        Point2d::new(0.30407324814378534, 3.104725333264016), Point2d::new(0.31057935062572145, 3.1061226758928786), Point2d::new(0.31705501967048955, 3.10751662526894), Point2d::new(0.32350109736661786, 3.1089066904746665),
        Point2d::new(0.32991840696862584, 3.110292379754766), Point2d::new(0.3363077530320456, 3.111673200498162), Point2d::new(0.3426699218388045, 3.1130486592192033), Point2d::new(0.34181589862579576, 3.1347580544915785),
        Point2d::new(0.3409623129223509, 3.156466156982783), Point2d::new(0.3401091550684392, 3.1781729902061278), Point2d::new(0.33925641577702015, 3.199878577588843), Point2d::new(0.3384040860471539, 3.2215829424711715),
        Point2d::new(0.33755215617375917, 3.2432861080991473), Point2d::new(0.33670061676483276, 3.264988097630844), Point2d::new(0.33584945860177257, 3.2866889341349053), Point2d::new(0.3349986722296565, 3.308388640587101),
        Point2d::new(0.3341482479538291, 3.330087239869919), Point2d::new(0.3332981763708701, 3.3517847547754034), Point2d::new(0.3324484479472471, 3.3734812080018797), Point2d::new(0.3315990531259666, 3.3951766221540107),
        Point2d::new(0.33074998218275975, 3.4168710197415084), Point2d::new(0.3299012259518067, 3.438564423182663), Point2d::new(0.32905277420326273, 3.4602568547945376), Point2d::new(0.3282046179661552, 3.4819483368054875),
        Point2d::new(0.3273567470595681, 3.503638891340958), Point2d::new(0.3265091519840331, 3.5253285404332737), Point2d::new(0.3256618227860877, 3.5470173060150034), Point2d::new(0.3248147505539193, 3.5687052099256977),
        Point2d::new(0.32396792445267425, 3.590392273897359), Point2d::new(0.32312133599410414, 3.6120785195736604), Point2d::new(0.32227497446101383, 3.6337639684885246), Point2d::new(0.32142883042890424, 3.6554486420815016),
        Point2d::new(0.32058289413901714, 3.6771325616897776), Point2d::new(0.3197371558249312, 3.6988157485492508), Point2d::new(0.318891605713729, 3.7204982237938338), Point2d::new(0.31804623402716015, 3.74218000845497),
        Point2d::new(0.31720103098297253, 3.7638611234610457), Point2d::new(0.31635598679555427, 3.7855415896368365), Point2d::new(0.31551109167754754, 3.8072214277030363), Point2d::new(0.31466633584066345, 3.828900658275516),
        Point2d::new(0.3138217094973648, 3.8505793018649275), Point2d::new(0.3129772028609711, 3.87225737887608), Point2d::new(0.31213280614766736, 3.8939349096073954), Point2d::new(0.3112885095777707, 3.9156119142503387),
        Point2d::new(0.31044430337600654, 3.9372884128888184), Point2d::new(0.3096001777735629, 3.9589644254987304), Point2d::new(0.3087561230080823, 3.9806399719472876), Point2d::new(0.30791212932622586, 4.002315071992434),
        Point2d::new(0.3070681869838493, 4.023989745282454), Point2d::new(0.3062242862470423, 4.045664011355199), Point2d::new(0.30538041739530203, 4.067337889637607), Point2d::new(0.3045365707180106, 4.089011399445168),
        Point2d::new(0.3036927365223833, 4.1106845599813076), Point2d::new(0.3028489051272247, 4.1323573903367965), Point2d::new(0.3020050668690679, 4.154029909489224), Point2d::new(0.30116121210367663, 4.175702136302377),
        Point2d::new(0.3003173312033156, 4.197374089525678), Point2d::new(0.29947341456190507, 4.2190457877936325), Point2d::new(0.2986294525911404, 4.2407172496252015), Point2d::new(0.29778543572793936, 4.262388493423263),
        Point2d::new(0.29694135443160236, 4.284059537473977), Point2d::new(0.2960971991858737, 4.305730399946239), Point2d::new(0.29071690801027855, 4.305610890098592), Point2d::new(0.28533812299165623, 4.305491376611054),
        Point2d::new(0.27996063948973327, 4.305371859413886), Point2d::new(0.27458426851542356, 4.305252338440295), Point2d::new(0.2692088246333722, 4.305132813632939), Point2d::new(0.2638341349096724, 4.305013284939332),
        Point2d::new(0.25846003466618056, 4.304893752313944), Point2d::new(0.25308636821724384, 4.3047742157176705), Point2d::new(0.24771298877751566, 4.304654675117938), Point2d::new(0.24233975836845428, 4.304535130488616),
        Point2d::new(0.23696654772663656, 4.304415581810045), Point2d::new(0.23159323621259742, 4.304296029069068), Point2d::new(0.2262197117188525, 4.304176472258956), Point2d::new(0.22084587057889837, 4.304056911379447),
        Point2d::new(0.21547161732252107, 4.303937346436746), Point2d::new(0.21009686532977723, 4.303817777443432), Point2d::new(0.20472153543039537, 4.303698204418591), Point2d::new(0.19934555655400665, 4.3035786273877905),
        Point2d::new(0.1939688662385915, 4.303459046382942), Point2d::new(0.1885914094351888, 4.303339461442432), Point2d::new(0.1832131390123918, 4.303219872611065), Point2d::new(0.1778340155500514, 4.303100279940108),
        Point2d::new(0.17245400724742635, 4.302980683487199), Point2d::new(0.1670730898308796, 4.302861083316458), Point2d::new(0.16169124646225916, 4.302741479498395), Point2d::new(0.15630846764540637, 4.302621872109948),
        Point2d::new(0.15092475113381829, 4.302502261234473), Point2d::new(0.14554010183732866, 4.302382646961786), Point2d::new(0.14015453172871806, 4.302263029388052), Point2d::new(0.13476805975019107, 4.302143408615937),
        Point2d::new(0.12938071171817817, 4.302023784754493), Point2d::new(0.12399252023051428, 4.301904157919189), Point2d::new(0.11860352457197212, 4.301784528231934), Point2d::new(0.11321377061786209, 4.301664895821063),
        Point2d::new(0.1078233107403157, 4.301545260821318), Point2d::new(0.10243220371305883, 4.301425623373924), Point2d::new(0.09704051461473973, 4.301305983626492), Point2d::new(0.09164831473652349, 4.301186341733088),
        Point2d::new(0.08625568148281366, 4.3010666978542185), Point2d::new(0.08086269827850585, 4.300947052156825), Point2d::new(0.07546945447308642, 4.3008274048143065), Point2d::new(0.07007604524366266, 4.300707756006497),
        Point2d::new(0.06468257150153821, 4.300588105919717), Point2d::new(0.05928913979623612, 4.30046845474671), Point2d::new(0.05389586222083988, 4.3003488026867025), Point2d::new(0.0485028563174838, 4.300229149945373),
        Point2d::new(0.04311024498342855, 4.300109496734906), Point2d::new(0.03771815680813229, 4.299989843273926), Point2d::new(0.0323267241618257, 4.2998701897876), Point2d::new(0.02693608573035313, 4.299750536507533),
        Point2d::new(0.0215463854788136, 4.299630883671828), Point2d::new(0.01615777134998252, 4.299511231525143), Point2d::new(0.01077039648859548, 4.299391580318589), Point2d::new(0.00538441850232275, 4.299271930309839),
    ]
}


/// The needle census — mirror of the s158/s159 counter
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
/// edges) — the s157/s158 pattern (bit-key 3D positions identify rim verts).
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
    // Production-like params (the s157/s158 test pattern): the exact
    // Steiner budget is not part of the contract — the near-duplicate
    // corner runs reproduce the needle wheels in the default leg.
    let mut p = TriangulationParams::default();
    p.max_deviation = 0.01;
    p.max_edge_length = 0.1;
    p.max_angular_deviation = 0.35;
    p
}

#[test]
fn s159_pocket_comb_opts_in_and_never_worsens() {
    let nurbs = f131_nurbs();
    let ring_uv = f131_ring_uv();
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

    // Leg 1 — default (OFF): the s158 behavior, bit-identical — the
    // emission keeps its needle bait (the wholesale swap cannot take
    // this face: [EXTRA]).
    let base = triangulate_surface_consistent(
        &surface,
        &ring_3d,
        &ring_uv,
        &[],
        &[],
        true,
        &params,
    );
    assert!(
        !base.triangles.is_empty(),
        "s159: the ribbon patch must triangulate"
    );
    let base_needles = count_rim_needles(&base, &ring_3d, 2e-4);
    assert!(
        base_needles > 0,
        "s159 default leg: the band emission must still carry the corner-wheel \
         bait (got 0) — otherwise this fixture no longer discriminates"
    );

    // Leg 2 — opt-in: the pocket-comb fires and strictly reduces the
    // bait while keeping the emission contract.
    std::env::set_var("DRAPPER_NURBS_POCKET_COMB", "1");
    let combed = triangulate_surface_consistent(
        &surface,
        &ring_3d,
        &ring_uv,
        &[],
        &[],
        true,
        &params,
    );
    std::env::remove_var("DRAPPER_NURBS_POCKET_COMB");
    clear_vertex_resolution_tol();

    let (ring_present, non_rim_single) = emission_contract(&combed, &ring_3d);
    assert!(
        ring_present >= n_ring - 2,
        "s159 opt-in: rim coverage must be kept (got {} of {})",
        ring_present,
        n_ring
    );
    assert_eq!(
        non_rim_single, 0,
        "s159 opt-in: the combed emission must leave zero non-rim single-user edges"
    );
    let combed_needles = count_rim_needles(&combed, &ring_3d, 2e-4);
    assert!(
        combed_needles < base_needles,
        "s159 opt-in: the pocket-comb must strictly reduce the bait needles \
         (base {} vs combed {})",
        base_needles,
        combed_needles
    );
}
