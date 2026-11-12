//! Quadratic (10-node) tetrahedron shape functions on the reference element.
//!
//! Node ordering follows contracts §2.1 (VTK / CalculiX / Elmer convention):
//! nodes 0–3 are the corners of the reference tetrahedron, nodes 4–9 sit at
//! the mid-side of the edges listed in [`fema_core::topology::TET10_EDGES`].
//! Volume (barycentric) coordinates: L0 = 1 − ξ − η − ζ, L1 = ξ, L2 = η, L3 = ζ.

use fema_core::topology::TET10_EDGES;

/// Natural coordinates (ξ, η, ζ) of the four corner nodes.
const CORNER_NATURAL: [[f64; 3]; 4] = [
    [0.0, 0.0, 0.0],
    [1.0, 0.0, 0.0],
    [0.0, 1.0, 0.0],
    [0.0, 0.0, 1.0],
];

/// Mid-node `(edge a, edge b)` corner pairs, straight from the edge table.
const MID_EDGE_PAIRS: [[usize; 2]; 6] = {
    let mut pairs = [[2, 2]; 6];
    let mut e = 0;
    while e < 6 {
        pairs[e] = [TET10_EDGES[e][0], TET10_EDGES[e][1]];
        e += 1;
    }
    pairs
};

/// Natural coordinates (ξ, η, ζ) of the mid-edge nodes, as edge midpoints of
/// the corners (all components are exact binary fractions).
const fn mid_edge_natural() -> [[f64; 3]; 6] {
    let mut mids = [[0.0; 3]; 6];
    let mut e = 0;
    while e < 6 {
        let [a, b] = MID_EDGE_PAIRS[e];
        let mut c = 0;
        while c < 3 {
            mids[e][c] = 0.5 * (CORNER_NATURAL[a][c] + CORNER_NATURAL[b][c]);
            c += 1;
        }
        e += 1;
    }
    mids
}

/// Natural coordinates (ξ, η, ζ) of each local Tet10 node (contracts §2.1):
/// corners first, then the mid-side nodes of edges (0,1),(1,2),(0,2),(0,3),
/// (1,3),(2,3).
pub const NODE_NATURAL: [[f64; 3]; 10] = {
    let mut nodes = [[0.0; 3]; 10];
    let mut i = 0;
    while i < 4 {
        nodes[i] = CORNER_NATURAL[i];
        i += 1;
    }
    let mids = mid_edge_natural();
    let mut e = 0;
    while e < 6 {
        nodes[e + 4] = mids[e];
        e += 1;
    }
    nodes
};

/// Gradients of the volume coordinates with respect to (ξ, η, ζ):
/// ∇L0 = (−1,−1,−1), ∇L1 = (1,0,0), ∇L2 = (0,1,0), ∇L3 = (0,0,1).
const GRAD_L: [[f64; 3]; 4] = [
    [-1.0, -1.0, -1.0],
    [1.0, 0.0, 0.0],
    [0.0, 1.0, 0.0],
    [0.0, 0.0, 1.0],
];

/// Volume coordinates `[L0, L1, L2, L3]` at a natural point.
fn volume_coords(xi: [f64; 3]) -> [f64; 4] {
    let [xi, eta, zeta] = xi;
    [1.0 - xi - eta - zeta, xi, eta, zeta]
}

/// Tet10 shape functions N_i at a natural point (ξ, η, ζ), ordered per §2.1.
///
/// Corner nodes: N_i = L_i (2 L_i − 1). Mid-edge node on edge (i, j):
/// N = 4 L_i L_j.
pub fn n(xi: [f64; 3]) -> [f64; 10] {
    let l = volume_coords(xi);

    let mut result = [0.0; 10];
    for (i, &l_i) in l.iter().enumerate() {
        result[i] = l_i * (2.0 * l_i - 1.0);
    }
    for (m, &[i, j]) in MID_EDGE_PAIRS.iter().enumerate() {
        result[m + 4] = 4.0 * l[i] * l[j];
    }
    result
}

/// Derivatives dN_i/d(ξ, η, ζ) at a natural point (ξ, η, ζ), ordered per §2.1.
///
/// Corner nodes: ∇N_i = (4 L_i − 1) ∇L_i. Mid-edge node on edge (i, j):
/// ∇N = 4 (L_j ∇L_i + L_i ∇L_j).
pub fn dn(xi: [f64; 3]) -> [[f64; 3]; 10] {
    let l = volume_coords(xi);

    let mut result = [[0.0; 3]; 10];
    for (i, &l_i) in l.iter().enumerate() {
        let factor = 4.0 * l_i - 1.0;
        result[i] = [
            factor * GRAD_L[i][0],
            factor * GRAD_L[i][1],
            factor * GRAD_L[i][2],
        ];
    }
    for (m, &[i, j]) in MID_EDGE_PAIRS.iter().enumerate() {
        result[m + 4] = [
            4.0 * (l[j] * GRAD_L[i][0] + l[i] * GRAD_L[j][0]),
            4.0 * (l[j] * GRAD_L[i][1] + l[i] * GRAD_L[j][1]),
            4.0 * (l[j] * GRAD_L[i][2] + l[i] * GRAD_L[j][2]),
        ];
    }
    result
}

#[cfg(test)]
mod tests {
    use approx::{assert_abs_diff_eq, assert_relative_eq};

    use super::*;

    /// Deterministic xorshift64* stream; no `rand` dependency.
    struct Rng(u64);

    impl Rng {
        fn next_f64(&mut self) -> f64 {
            // xorshift64* (Vigna): well-distributed low bits after the multiply.
            let mut x = self.0;
            x ^= x >> 12;
            x ^= x << 25;
            x ^= x >> 27;
            self.0 = x;
            (x.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 11) as f64 / (1u64 << 53) as f64
        }

        /// Uniform point strictly inside the reference tetrahedron.
        fn next_simplex(&mut self) -> [f64; 3] {
            loop {
                let p = [self.next_f64(), self.next_f64(), self.next_f64()];
                if p.iter().sum::<f64>() < 1.0 {
                    return p;
                }
            }
        }
    }

    #[test]
    fn node_natural_matches_edge_table() {
        // NODE_NATURAL is derived from TET10_EDGES by construction; this pins
        // the published values so any derivation change shows up here.
        let expected = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            [0.5, 0.0, 0.0],
            [0.5, 0.5, 0.0],
            [0.0, 0.5, 0.0],
            [0.0, 0.0, 0.5],
            [0.5, 0.0, 0.5],
            [0.0, 0.5, 0.5],
        ];
        for (node, expected) in NODE_NATURAL.iter().zip(expected) {
            for (&actual, expected) in node.iter().zip(expected) {
                // Midpoint averages of 0/1 corner coordinates are exact in f64.
                assert_abs_diff_eq!(actual, expected, epsilon = 0.0);
            }
        }
    }

    #[test]
    fn shape_functions_have_the_kronecker_property_at_the_nodes() {
        for (j, &node) in NODE_NATURAL.iter().enumerate() {
            let values = n(node);
            for (i, &value) in values.iter().enumerate() {
                // Corner/mid evaluation points make every term exact machine
                // arithmetic, so the Kronecker delta holds to full precision.
                assert_abs_diff_eq!(value, if i == j { 1.0 } else { 0.0 }, epsilon = 1.0e-15);
            }
        }
    }

    #[test]
    fn shape_functions_partition_unity_and_gradients_sum_to_zero() {
        let mut rng = Rng(0x9E37_79B9_7F4A_7C15);

        for _ in 0..50 {
            let xi = rng.next_simplex();
            let values = n(xi);
            let dvalues = dn(xi);

            // Σ N = 1 to full f64 precision; allow one rounding scale.
            assert_relative_eq!(values.iter().sum::<f64>(), 1.0, epsilon = 1.0e-15);

            for k in 0..3 {
                // Σ ∇N automatically cancels because all shapes are polynomials in
                // L0 = 1 − ξ − η − ζ; rounding needs only a small absolute slack.
                assert_abs_diff_eq!(
                    dvalues.iter().map(|d| d[k]).sum::<f64>(),
                    0.0,
                    epsilon = 1.0e-14
                );
            }
        }
    }

    #[test]
    fn derivatives_match_central_finite_differences() {
        let h = 1.0e-6;
        let mut rng = Rng(0xDEAD_BEEF_CAFE_1234);

        for _ in 0..50 {
            let xi = rng.next_simplex();
            let dvalues = dn(xi);

            for (k, &step) in [h, h, h].iter().enumerate() {
                let mut plus = xi;
                plus[k] += step;
                let mut minus = xi;
                minus[k] -= step;

                let n_plus = n(plus);
                let n_minus = n(minus);

                for (i, &d) in dvalues.iter().enumerate() {
                    let fd = (n_plus[i] - n_minus[i]) / (2.0 * step);
                    // Central differences on cubics are O(h²) accurate, so the
                    // truncation error stays far below 1e-8.
                    assert_abs_diff_eq!(d[k], fd, epsilon = 1.0e-8);
                }
            }
        }
    }

    #[test]
    fn isoparametric_interpolation_reproduces_linear_fields() {
        let mut rng = Rng(0x1234_5678_9ABC_DEF0);

        for _ in 0..50 {
            let xi = rng.next_simplex();
            let values = n(xi);

            let mapped: [f64; 3] = (0..3)
                .map(|k| {
                    values
                        .iter()
                        .zip(NODE_NATURAL)
                        .map(|(&n_i, node)| n_i * node[k])
                        .sum()
                })
                .collect::<Vec<_>>()
                .try_into()
                .unwrap();

            for (&interpolated, exact) in mapped.iter().zip(xi) {
                assert_abs_diff_eq!(interpolated, exact, epsilon = 1.0e-14);
            }
        }
    }
}
