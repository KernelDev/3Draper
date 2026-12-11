//! s141-п.1 unit tests: Step-6 NON-INDEX-ADJACENT two-split rebuild.
//!
//! Root cause (transmission BOOT#7617, Torus-валики class): when a
//! triangle (v0,v1,v2) had exactly TWO marked edges sharing the corner
//! v0 — (v0,v1)@vm0 and (v2,v0)@vm1 — the rebuild re-emitted the FULL
//! split edge (v0,v1) inside a collinear fold product [v0,vm0,v1] /
//! [v0,v1,vm0] and left the pentagon region (vm0,v1,v2) uncovered.
//! Per occurrence: 1 needle fold + 2 old-old tears (kept split edge +
//! hole side) + 1 old-mid tear (hole diagonal). f39: 176 occurrences
//! x 3 = 528 once-edges — exactly the s140 census number.
//!
//! These tests pin the corrected products (topological invariants) and
//! the legacy products (documentation of the bug leg, used by the
//! kill-switch DRAPPER_STEP6_NONADJ_LEGACY=1).

use draper_mesh::parametric_domain::step6_nonadj_two_split_products;

/// All edges of a triangle (as an unordered set per product).
fn product_edges(p: &[u32; 3]) -> [(u32, u32); 3] {
    let mut e = [
        (p[0].min(p[1]), p[0].max(p[1])),
        (p[1].min(p[2]), p[1].max(p[2])),
        (p[2].min(p[0]), p[2].max(p[0])),
    ];
    e.sort();
    e
}

#[test]
fn test_nonadj_products_forward_topology() {
    // triangle (0,1,2), split edges (0,1)@3 and (2,0)@4 (share corner 0)
    let products = step6_nonadj_two_split_products(0, 1, 2, 3, 4, true);
    assert_eq!(products.len(), 3);

    // 1. NO product may contain the FULL split edge (0,1) or (2,0).
    for p in &products {
        for e in &product_edges(p) {
            assert_ne!(
                *e, (0, 1),
                "forward products keep the full split edge (0,1): {:?}",
                products
            );
            assert_ne!(
                *e, (0, 2),
                "forward products keep the full split edge (2,0): {:?}",
                products
            );
        }
    }

    // 2. All four half-edges and the unsplit edge (1,2) must be present.
    let mut all: Vec<(u32, u32)> = Vec::new();
    for p in &products {
        all.extend(product_edges(p));
    }
    for required in [(0u32, 3u32), (1, 3), (2, 4), (0, 4), (1, 2)] {
        assert!(
            all.contains(&required),
            "forward products miss edge {:?}: {:?}",
            required, products
        );
    }

    // 3. Interior edges shared by exactly two products; boundary sides
    //    (the halves + the unsplit edge) by exactly one — the neighbor
    //    triangle supplies the second use.
    let mut counts = std::collections::HashMap::new();
    for e in all {
        *counts.entry(e).or_insert(0usize) += 1;
    }
    for (e, n) in counts {
        match e {
            (0, 3) | (1, 3) | (2, 4) | (0, 4) | (1, 2) => {
                assert_eq!(n, 1, "boundary half-edge {:?} used {} times", e, n)
            }
            _ => assert_eq!(n, 2, "interior edge {:?} used {} times", e, n),
        }
    }
}

#[test]
fn test_nonadj_products_backward_is_cycle_reversal() {
    // The backward products must be the cycle-reversals of the forward
    // ones (the same mirror convention as the n_splits==1 branch):
    // same vertex set, opposite cyclic order (any rotation).
    let fwd = step6_nonadj_two_split_products(0, 1, 2, 3, 4, true);
    let bwd = step6_nonadj_two_split_products(0, 1, 2, 3, 4, false);
    for (f, b) in fwd.iter().zip(bwd.iter()) {
        assert_eq!(
            f[0], b[0],
            "corner anchor differs between forward/backward: {:?} vs {:?}",
            f, b
        );
        // f = (a, x, y) reversed = (a, y, x)
        assert_eq!(f[1], b[2], "not a cycle reversal: {:?} vs {:?}", f, b);
        assert_eq!(f[2], b[1], "not a cycle reversal: {:?} vs {:?}", f, b);
    }

    // and the same topological invariants (no full split edge)
    for p in &bwd {
        for e in &product_edges(p) {
            assert_ne!(*e, (0, 1), "backward products keep split edge (0,1)");
            assert_ne!(*e, (0, 2), "backward products keep split edge (2,0)");
        }
    }
}

#[test]
fn test_nonadj_products_cover_pentagon_area() {
    // Concrete geometry: v0=(0,0), v1=(2,0), v2=(0,2);
    // vm0=(1,0.05) (surface point above the (v0,v1) chord midpoint),
    // vm1=(0.05,1) (surface point right of the (v2,v0) chord midpoint).
    // The three products must tile the pentagon (v0,vm0,v1,v2,vm1):
    // the sum of product areas must equal the pentagon area, and the
    // products must be non-degenerate (the legacy fold [v0,vm0,v1] has
    // ~zero area and the legacy hole (vm0,v1,v2) is uncovered).
    use std::f64;

    fn tri_area2(a: (f64, f64), b: (f64, f64), c: (f64, f64)) -> f64 {
        (b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0)
    }

    let v0 = (0.0f64, 0.0f64);
    let v1 = (2.0, 0.0);
    let v2 = (0.0, 2.0);
    let vm0 = (1.0, 0.05); // on/near edge (v0,v1)
    let vm1 = (0.05, 1.0); // on/near edge (v2,v0)
    let pts = [v0, v1, v2, vm0, vm1];

    // pentagon (v0,vm0,v1,v2,vm1) — shoelace
    let ring = [v0, vm0, v1, v2, vm1];
    let pent2: f64 = (0..ring.len())
        .map(|i| {
            let a = ring[i];
            let b = ring[(i + 1) % ring.len()];
            a.0 * b.1 - b.0 * a.1
        })
        .sum();

    for forward in [true, false] {
        let products = step6_nonadj_two_split_products(0, 1, 2, 3, 4, forward);
        let mut area2 = 0.0f64;
        for p in &products {
            let a = pts[p[0] as usize];
            let b = pts[p[1] as usize];
            let c = pts[p[2] as usize];
            let t2 = tri_area2(a, b, c).abs();
            assert!(
                t2 > 1e-9,
                "degenerate product {:?} (forward={})",
                p, forward
            );
            area2 += t2;
        }
        assert!(
            (area2 - pent2.abs()).abs() < 1e-9,
            "products do not tile the pentagon: {:.6} vs {:.6} (forward={})",
            area2,
            pent2.abs(),
            forward
        );
    }
}

#[test]
fn test_nonadj_products_distinct_corners() {
    // With distinct vertex ids the products must never repeat a corner.
    for forward in [true, false] {
        let products = step6_nonadj_two_split_products(10, 11, 12, 13, 14, forward);
        for p in &products {
            assert_ne!(p[0], p[1]);
            assert_ne!(p[1], p[2]);
            assert_ne!(p[0], p[2]);
        }
    }
}

/// The legacy bug leg, pinned for documentation: the OLD products
/// re-emitted the full split edge (v0,v1) as a collinear fold. This
/// constant shape is what DRAPPER_STEP6_NONADJ_LEGACY=1 preserves
/// (bit-exact committed-base behaviour) and what this session removed
/// from the default path.
#[test]
fn test_legacy_fold_shape_documented() {
    // legacy forward: [v0,vm0,v1],[v2,vm1,vm0],[vm0,v0,vm1]
    // legacy backward: [v0,v1,vm0],[v2,vm0,vm1],[vm0,vm1,v0]
    // The first product of each contains BOTH split-edge endpoints
    // (v0,v1) — the fold. The corrected products above never do.
    let legacy_fwd_first = [0u32, 3, 1];
    let legacy_bwd_first = [0u32, 1, 3];
    for fold in [legacy_fwd_first, legacy_bwd_first] {
        let e = product_edges(&fold);
        assert!(e.contains(&(0, 1)), "legacy fold must contain (v0,v1)");
    }
    let fixed = step6_nonadj_two_split_products(0, 1, 2, 3, 4, true);
    for p in &fixed {
        assert!(!product_edges(p).contains(&(0, 1)));
    }
}
