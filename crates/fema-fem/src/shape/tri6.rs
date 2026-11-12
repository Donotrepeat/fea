//! Quadratic (6-node) triangle shape functions and surface geometry.
//!
//! Node ordering follows contracts §2.1 (Gmsh type 9 / VTK type 22): nodes 0–2
//! are the corners, nodes 3–5 sit at the mid-side of edges (0,1), (1,2), (2,0).
//! Area (barycentric) coordinates: L0 = 1 − ξ − η, L1 = ξ, L2 = η.
//!
//! [`tri6_point`] evaluates the isoparametric surface map x = Σ N_i x_i, its
//! tangent vectors, and the unit outward normal. The normal points out of the
//! element whenever the corners are ordered counterclockwise as seen from
//! outside, which `Mesh::link_boundary` guarantees (contracts §2.1).

use fema_core::ids::Vec3;
use fema_core::math::{cross, norm, normalize};

/// Mid-node `(corner a, corner b)` pairs: node 3 = mid(0,1), 4 = mid(1,2),
/// 5 = mid(2,0).
const MID_EDGE_PAIRS: [[usize; 2]; 3] = [[0, 1], [1, 2], [2, 0]];

/// Natural coordinates (ξ, η) of the three corner nodes.
const CORNER_NATURAL: [[f64; 2]; 3] = [[0.0, 0.0], [1.0, 0.0], [0.0, 1.0]];

/// Natural coordinates (ξ, η) of the mid-edge nodes, as edge midpoints of the
/// corners (all components are exact binary fractions).
const fn mid_edge_natural() -> [[f64; 2]; 3] {
    let mut mids = [[0.0; 2]; 3];
    let mut e = 0;
    while e < 3 {
        let [a, b] = MID_EDGE_PAIRS[e];
        let mut c = 0;
        while c < 2 {
            mids[e][c] = 0.5 * (CORNER_NATURAL[a][c] + CORNER_NATURAL[b][c]);
            c += 1;
        }
        e += 1;
    }
    mids
}

/// Natural coordinates (ξ, η) of each local Tri6 node (contracts §2.1):
/// corners 0–2 first, then the mid-side nodes of edges (0,1), (1,2), (2,0).
pub const NODE_NATURAL: [[f64; 2]; 6] = {
    let mut nodes = [[0.0; 2]; 6];
    let mut i = 0;
    while i < 3 {
        nodes[i] = CORNER_NATURAL[i];
        i += 1;
    }
    let mids = mid_edge_natural();
    let mut e = 0;
    while e < 3 {
        nodes[e + 3] = mids[e];
        e += 1;
    }
    nodes
};

/// Gradients of the area coordinates with respect to (ξ, η):
/// ∇L0 = (−1,−1), ∇L1 = (1,0), ∇L2 = (0,1).
const GRAD_L: [[f64; 2]; 3] = [[-1.0, -1.0], [1.0, 0.0], [0.0, 1.0]];

/// Area coordinates `[L0, L1, L2]` at a natural point.
fn area_coords(xi: [f64; 2]) -> [f64; 3] {
    [1.0 - xi[0] - xi[1], xi[0], xi[1]]
}

/// Tri6 shape functions N_i at a natural point (ξ, η), ordered per §2.1.
///
/// Corner nodes: N_i = L_i (2 L_i − 1). Mid-edge node on edge (i, j):
/// N = 4 L_i L_j.
pub fn n(xi: [f64; 2]) -> [f64; 6] {
    let l = area_coords(xi);

    let mut result = [0.0; 6];
    for (i, &l_i) in l.iter().enumerate() {
        result[i] = l_i * (2.0 * l_i - 1.0);
    }
    for (m, &[i, j]) in MID_EDGE_PAIRS.iter().enumerate() {
        result[m + 3] = 4.0 * l[i] * l[j];
    }
    result
}

/// Derivatives dN_i/d(ξ, η) at a natural point (ξ, η), ordered per §2.1.
///
/// Corner nodes: ∇N_i = (4 L_i − 1) ∇L_i. Mid-edge node on edge (i, j):
/// ∇N = 4 (L_j ∇L_i + L_i ∇L_j).
pub fn dn(xi: [f64; 2]) -> [[f64; 2]; 6] {
    let l = area_coords(xi);

    let mut result = [[0.0; 2]; 6];
    for (i, &l_i) in l.iter().enumerate() {
        let factor = 4.0 * l_i - 1.0;
        result[i] = [factor * GRAD_L[i][0], factor * GRAD_L[i][1]];
    }
    for (m, &[i, j]) in MID_EDGE_PAIRS.iter().enumerate() {
        result[m + 3] = [
            4.0 * (l[j] * GRAD_L[i][0] + l[i] * GRAD_L[j][0]),
            4.0 * (l[j] * GRAD_L[i][1] + l[i] * GRAD_L[j][1]),
        ];
    }
    result
}

/// Isoparametric surface map of a Tri6 at one natural point (contracts §9.2).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Tri6Point {
    /// Shape functions N_i at the evaluation point.
    pub n: [f64; 6],
    /// Physical position x = Σ N_i x_i \[m\].
    pub x: Vec3,
    /// Unit surface normal n = (a_ξ × a_η)/|a_ξ × a_η| (outward for outward
    /// node ordering); all zeros for a degenerate (zero-area) triangle.
    pub normal: Vec3,
    /// Area scaling factor da = |∂x/∂ξ × ∂x/∂η| \[m²\]; constant 2·area on a
    /// flat triangle, zero for a degenerate one.
    pub da: f64,
}

/// Evaluates the Tri6 isoparametric surface map at a natural point (ξ, η).
///
/// x = Σ N_i x_i, a_ξ = Σ ∂N_i/∂ξ x_i, a_η = Σ ∂N_i/∂η x_i,
/// n = a_ξ × a_η, da = |n|, normal = n/da.
pub fn tri6_point(coords: &[Vec3; 6], xi: [f64; 2]) -> Tri6Point {
    let shapes = n(xi);
    let dshapes = dn(xi);

    let mut x = [0.0; 3];
    let mut a_xi = [0.0; 3];
    let mut a_eta = [0.0; 3];
    for (i, &node) in coords.iter().enumerate() {
        for k in 0..3 {
            x[k] += shapes[i] * node[k];
            a_xi[k] += dshapes[i][0] * node[k];
            a_eta[k] += dshapes[i][1] * node[k];
        }
    }

    let normal_unscaled = cross(a_xi, a_eta);
    let da = norm(normal_unscaled);
    let normal = normalize(normal_unscaled).unwrap_or([0.0; 3]);

    Tri6Point {
        n: shapes,
        x,
        normal,
        da,
    }
}

#[cfg(test)]
mod tests {
    use approx::{assert_abs_diff_eq, assert_relative_eq};

    use super::*;
    use crate::quadrature::tri6;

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

        /// Uniform point strictly inside the reference triangle.
        fn next_simplex(&mut self) -> [f64; 2] {
            loop {
                let p = [self.next_f64(), self.next_f64()];
                if p[0] + p[1] < 1.0 {
                    return p;
                }
            }
        }
    }

    #[test]
    fn node_natural_matches_edge_table() {
        // NODE_NATURAL is derived from MID_EDGE_PAIRS by construction; this
        // pins the published values so any derivation change shows up here.
        let expected = [
            [0.0, 0.0],
            [1.0, 0.0],
            [0.0, 1.0],
            [0.5, 0.0],
            [0.5, 0.5],
            [0.0, 0.5],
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

            for k in 0..2 {
                // Σ ∇N automatically cancels because all shapes are polynomials
                // in L0 = 1 − ξ − η; rounding needs only a small absolute slack.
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

            for (k, &step) in [h, h].iter().enumerate() {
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

            let mapped: [f64; 2] = (0..2)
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

    /// Flat triangle (0,0,0), (2,0,0), (0,1,0) with straight mid-side nodes;
    /// area = 1 m².
    fn flat_triangle() -> [Vec3; 6] {
        let corners = [[0.0, 0.0, 0.0], [2.0, 0.0, 0.0], [0.0, 1.0, 0.0]];
        let mut coords: [Vec3; 6] = [[0.0; 3]; 6];
        for (i, node) in NODE_NATURAL.iter().enumerate() {
            // Linear interpolation of the corners reproduces every node
            // exactly for a flat triangle.
            let l = [1.0 - node[0] - node[1], node[0], node[1]];
            for k in 0..3 {
                coords[i][k] = l[0] * corners[0][k] + l[1] * corners[1][k] + l[2] * corners[2][k];
            }
        }
        coords
    }

    #[test]
    fn flat_triangle_has_constant_da_and_outward_normal() {
        let coords = flat_triangle();
        let mut rng = Rng(0x0B5A_5EED_5EED_0001);

        for _ in 0..50 {
            let xi = rng.next_simplex();
            let p = tri6_point(&coords, xi);

            // da = |a_ξ × a_η| = 2·area = 2.0 m² everywhere on a flat triangle.
            assert_relative_eq!(p.da, 2.0, epsilon = 1.0e-14);
            assert_relative_eq!(p.normal[2], 1.0, epsilon = 1.0e-14);
            assert_relative_eq!(p.normal[0], 0.0, epsilon = 1.0e-14);
            assert_relative_eq!(p.normal[1], 0.0, epsilon = 1.0e-14);
        }
    }

    #[test]
    fn quadrature_area_of_flat_triangle_is_exact() {
        let coords = flat_triangle();
        let rule = tri6();

        let area: f64 = rule
            .points
            .iter()
            .zip(&rule.weights)
            .map(|(&p, &w)| w * tri6_point(&coords, p).da)
            .sum();

        // The degree-4 rule is exact for the constant integrand up to the
        // published weights' round-off (1e-14).
        assert_relative_eq!(area, 1.0, epsilon = 1.0e-14);
    }

    #[test]
    fn shape_integrals_over_flat_triangle_match_analytic_values() {
        let coords = flat_triangle();
        let rule = tri6();

        // ∫ N_i dA over the reference triangle scaled to area A = 1: corners
        // carry no mass, each mid-side node carries A/3.
        let mut integrals = [0.0; 6];
        for (&p, &w) in rule.points.iter().zip(&rule.weights) {
            let point = tri6_point(&coords, p);
            for (integral, &n_i) in integrals.iter_mut().zip(&point.n) {
                *integral += w * n_i * point.da;
            }
        }

        let expected = [0.0, 0.0, 0.0, 1.0 / 3.0, 1.0 / 3.0, 1.0 / 3.0];
        for (&actual, &expected) in integrals.iter().zip(&expected) {
            assert_relative_eq!(actual, expected, epsilon = 1.0e-14);
        }
    }

    /// Curved patch on a cylinder of radius 1: corner i sits at polar angle
    /// `angles[i]` (rad) and height `heights[i]` \[m\]; mid-side nodes are
    /// pushed radially outward onto the cylinder (keeping the chord
    /// midpoint's height). Corners must not all share one height, otherwise
    /// all six nodes are co-circular and the quadratic map degenerates.
    fn cylinder_patch(angles: [f64; 3], heights: [f64; 3]) -> [Vec3; 6] {
        let radius = 1.0;
        let on_cylinder = |angle: f64, z: f64| [radius * angle.cos(), radius * angle.sin(), z];
        let mut coords: [Vec3; 6] = [[0.0; 3]; 6];
        for i in 0..NODE_NATURAL.len() {
            if i < 3 {
                coords[i] = on_cylinder(angles[i], heights[i]);
            } else {
                let [a, b] = MID_EDGE_PAIRS[i - 3];
                let angle = 0.5 * (angles[a] + angles[b]);
                let z = 0.5 * (heights[a] + heights[b]);
                coords[i] = on_cylinder(angle, z);
            }
        }
        coords
    }

    /// Flat variant of [`cylinder_patch`]: mid-side nodes at the chord
    /// midpoints (straight edges, cutting inside the cylinder).
    fn chord_triangle(angles: [f64; 3], heights: [f64; 3]) -> [Vec3; 6] {
        let radius = 1.0;
        let corners = [
            [
                radius * angles[0].cos(),
                radius * angles[0].sin(),
                heights[0],
            ],
            [
                radius * angles[1].cos(),
                radius * angles[1].sin(),
                heights[1],
            ],
            [
                radius * angles[2].cos(),
                radius * angles[2].sin(),
                heights[2],
            ],
        ];
        let mut coords: [Vec3; 6] = [[0.0; 3]; 6];
        for (i, node) in NODE_NATURAL.iter().enumerate() {
            let l = [1.0 - node[0] - node[1], node[0], node[1]];
            for k in 0..3 {
                coords[i][k] = l[0] * corners[0][k] + l[1] * corners[1][k] + l[2] * corners[2][k];
            }
        }
        coords
    }

    #[test]
    fn curved_cylindrical_patch_has_larger_area_than_the_flat_triangle() {
        // Right triangle in the cylinder's (θ, z) parameter space: corners at
        // (0.4, 0), (1.2, 0), (1.2, 0.4), ordered counterclockwise in the
        // parameter plane so the normal points radially outward.
        let angles = [0.4, 1.2, 1.2];
        let heights = [0.0, 0.0, 0.4];
        let flat = chord_triangle(angles, heights);
        let curved = cylinder_patch(angles, heights);

        let rule = tri6();
        let area = |coords: &[Vec3; 6]| {
            rule.points
                .iter()
                .zip(&rule.weights)
                .map(|(&p, &w)| w * tri6_point(coords, p).da)
                .sum::<f64>()
        };

        // Cross-check the quadrature against the analytic flat-triangle area
        // ½·|c1 − c0| × |c2 − c0| (computed independently of the shape code).
        let flat_area = area(&flat);
        let analytic_flat = 0.5
            * norm(cross(
                fema_core::math::sub(flat[1], flat[0]),
                fema_core::math::sub(flat[2], flat[0]),
            ));
        assert_relative_eq!(flat_area, analytic_flat, epsilon = 1.0e-14);

        // Bulging outward from the chords strictly increases the area.
        let curved_area = area(&curved);
        assert!(curved_area > flat_area);

        // The normal points away from the cylinder axis (outward ordering).
        let p = tri6_point(&curved, [1.0 / 3.0, 1.0 / 3.0]);
        let radial = [p.x[0], p.x[1], 0.0];
        assert!(fema_core::math::dot(p.normal, radial) > 0.0);
    }

    #[test]
    fn surface_map_tangents_match_central_finite_differences() {
        let coords = cylinder_patch([0.4, 1.2, 1.2], [0.0, 0.0, 0.4]);

        let h = 1.0e-6;
        let mut rng = Rng(0x5EED_C0DE_5EED_C0DE);

        for _ in 0..50 {
            let xi = rng.next_simplex();
            let dshapes = dn(xi);

            for (k, &step) in [h, h].iter().enumerate() {
                let mut plus = xi;
                plus[k] += step;
                let mut minus = xi;
                minus[k] -= step;

                let x_plus = tri6_point(&coords, plus).x;
                let x_minus = tri6_point(&coords, minus).x;

                // a_ξ / a_η are the tangent vectors ∂x/∂ξ, ∂x/∂η; central
                // differences on the quadratic map are O(h²) accurate.
                let tangent: Vec3 = (0..3)
                    .map(|c| (x_plus[c] - x_minus[c]) / (2.0 * step))
                    .collect::<Vec<_>>()
                    .try_into()
                    .unwrap();

                let analytic: Vec3 = (0..6)
                    .map(|i| {
                        let d = dshapes[i][k];
                        [d * coords[i][0], d * coords[i][1], d * coords[i][2]]
                    })
                    .fold([0.0; 3], fema_core::math::add);

                for c in 0..3 {
                    assert_abs_diff_eq!(tangent[c], analytic[c], epsilon = 1.0e-8);
                }
            }
        }
    }
}
