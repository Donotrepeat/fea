//! Tet10 consistent mass matrix — task M2-01 (contracts §10).
//!
//! [`element_mass`] computes the consistent (non-lumped) element mass matrix
//!
//! ```text
//! M_e = ∫ ρ NᵀN dV
//! ```
//!
//! where `N` is the 10×3-per-node displacement interpolation: shape function
//! `N_i` contributes `N_i·I₃` to the three translation components of node `i`.
//! With the node-major element dof order `(u0x, u0y, u0z, u1x, …, u9z)`
//! (contracts §9.3, `dof = 3·node + comp`) this gives
//!
//! ```text
//! M_e[3i+a, 3j+b] = ρ ∫ N_i N_j dV · δ_ab
//! ```
//!
//! The integral uses the degree-5 `tet14` rule (contracts §9.1, README
//! decision D3): the 4-point `tet4` rule integrates quadratic shape
//! functions only to degree 2, which leaves the per-component 10×10 block
//! with rank ≤ 4 — rank-deficient, breaking M-orthogonal Lanczos (M2-02).
//! The tet14 rule keeps the block full-rank.

use fema_core::ids::Vec3;
use fema_fem::error::FemError;
use fema_fem::quadrature::tet14;
use fema_fem::tet10_point;
use nalgebra::SMatrix;

/// Tet10 consistent mass matrix `M_e = ∫ ρ NᵀN dV` (contracts §10).
///
/// `coords` are the 10 nodal positions in internal (VTK/CalculiX) ordering
/// (contracts §2.1); `rho` is the mass density `ρ` [kg/m³]. The result is the
/// 30×30 matrix in node-major dof order (columns/rows `3i..3i+2` are the
/// `(x, y, z)` translations of node `i`), in kg.
///
/// The matrix is symmetric by construction (outer product `NᵀN`) and, with
/// the degree-5 `tet14` mass rule (README decision D3), full-rank per
/// translation component.
///
/// # Errors
/// [`FemError::InvalidInput`] when `ρ` is not finite or not positive;
/// [`FemError::NegativeJacobian`] when any quadrature point sees det J ≤ 0
/// (inverted or degenerate element) — the element index is left unset and
/// can be attached with `FemError::at_elem`.
pub fn element_mass(coords: &[Vec3; 10], rho: f64) -> Result<SMatrix<f64, 30, 30>, FemError> {
    if !rho.is_finite() || rho <= 0.0 {
        return Err(FemError::InvalidInput(format!(
            "mass density ρ = {rho} kg/m³ is invalid (must be finite and > 0)"
        )));
    }

    let rule = tet14();
    let mut m = SMatrix::<f64, 30, 30>::zeros();
    for (xi, &weight) in rule.points.iter().zip(&rule.weights) {
        let point = tet10_point(coords, *xi)?;
        // w already includes the reference measure 1/6 (contracts §9.1).
        let scale = rho * weight * point.det_j;

        for i in 0..10 {
            let ni = scale * point.n[i];
            let row = 3 * i;
            for j in 0..10 {
                // NᵀN outer product: entry (3i+a, 3j+b) = ρ·w·detJ·N_i·N_j·δ_ab.
                let value = ni * point.n[j];
                let col = 3 * j;
                m[(row, col)] += value;
                m[(row + 1, col + 1)] += value;
                m[(row + 2, col + 2)] += value;
            }
        }
    }
    Ok(m)
}

#[cfg(test)]
mod tests {
    use approx::assert_relative_eq;
    use fema_core::ids::Vec3;
    use fema_fem::error::FemError;
    use fema_fem::shape::tet10::NODE_NATURAL;
    use fema_fem::tet10_volume;

    use super::*;

    /// A straight-edged (affine) Tet10: corners of the reference tet scaled
    /// anisotropically, mid-edge nodes exactly at the midpoints of the
    /// straight edges (contracts §2.1 mid-edge layout). The map is linear in
    /// x, so det J is constant and the volume is |det A| / 6.
    fn straight_tet(corners: [[f64; 3]; 4]) -> [Vec3; 10] {
        const MID_EDGES: [[usize; 2]; 6] = [[0, 1], [1, 2], [0, 2], [0, 3], [1, 3], [2, 3]];

        let mut coords = [[0.0; 3]; 10];
        coords[..4].copy_from_slice(&corners);
        for (e, &[a, b]) in MID_EDGES.iter().enumerate() {
            for k in 0..3 {
                coords[e + 4][k] = 0.5 * (corners[a][k] + corners[b][k]);
            }
        }
        coords
    }

    /// Rigid translation energy uᵀMu for u = all-ones per component, per
    /// component block sum Σ_{i,j} M[3i+c, 3j+c], and the isotropy of the
    /// (x, y, z) blocks, on the unit-edge reference tet with ρ = 7850.
    ///
    /// Σ N_j = 1 pointwise (partition of unity), so
    /// Σ_{i,j} M[3i+c, 3j+c] = ρ ∫ (Σ_j N_j)² dV = ρ·V exactly, and
    /// uᵀMu = 3ρ·V. V = 1/6 for the reference tet. Tolerance 1e-12
    /// relative: the degree-5 tet14 rule integrates the quadratic integrand
    /// exactly, leaving only f64 summation round-off (~1e-16).
    #[test]
    fn rigid_translation_energy_and_block_sums_are_exact() {
        let coords = NODE_NATURAL;
        let rho = 7850.0;
        let m = element_mass(&coords, rho).expect("valid element");
        let volume = tet10_volume(&coords).expect("valid element volume");

        // Per-component block sum = ρ·V (translational mass on component c).
        for c in 0..3 {
            let block_sum: f64 = (0..10)
                .flat_map(|i| (0..10).map(move |j| (i, j)))
                .map(|(i, j)| m[(3 * i + c, 3 * j + c)])
                .sum();
            assert_relative_eq!(block_sum, rho * volume, max_relative = 1e-12);
        }

        // Full rigid translation energy: uᵀMu = 3ρ·V.
        let ones = [1.0; 30];
        let u = nalgebra::SVector::<f64, 30>::from(ones);
        assert_relative_eq!(u.dot(&(m * u)), 3.0 * rho * volume, max_relative = 1e-12);

        // Isotropy: the (x, y, z) diagonal 10×10 blocks are identical.
        for a in 1..3 {
            for i in 0..10 {
                for j in 0..10 {
                    assert_relative_eq!(
                        m[(3 * i + a, 3 * j + a)],
                        m[(3 * i, 3 * j)],
                        max_relative = 1e-14
                    );
                }
            }
        }
    }

    /// Same rigid-translation and row-sum checks on an anisotropic affine
    /// tet (V = 2·1.5·1/6 = 0.5), ρ = 1200. Every row sum of a translation
    /// block is Σ_j M[3i+c, 3j+c] = ρ ∫ N_i (Σ_j N_j) dV = ρ ∫ N_i dV.
    /// For a straight quadratic tet the corner shape functions N_i =
    /// L_i(2L_i−1) integrate to −V/20 (they are negative where L_i < ½) and
    /// the mid-edge ones 4L_aL_b to V/5, summing to V over all 10 nodes.
    /// Tolerance 1e-12 relative (quadrature is exact up to summation
    /// round-off).
    #[test]
    fn affine_tet_row_sums_match_shape_function_integrals() {
        let coords = straight_tet([
            [0.0, 0.0, 0.0],
            [2.0, 0.0, 0.0],
            [0.0, 1.5, 0.0],
            [0.0, 0.0, 1.0],
        ]);
        let rho = 1200.0;
        let m = element_mass(&coords, rho).expect("valid element");
        let volume = tet10_volume(&coords).expect("valid element volume");
        assert_relative_eq!(volume, 0.5, max_relative = 1e-12);

        for c in 0..3 {
            for i in 0..10 {
                let row_sum: f64 = (0..10).map(|j| m[(3 * i + c, 3 * j + c)]).sum();
                let expected = if i < 4 { -volume / 20.0 } else { volume / 5.0 };
                assert_relative_eq!(row_sum, rho * expected, max_relative = 1e-12);
            }
        }

        // Block sum per component = ρ·V again (mass in kg).
        for c in 0..3 {
            let block_sum: f64 = (0..10)
                .flat_map(|i| (0..10).map(move |j| (i, j)))
                .map(|(i, j)| m[(3 * i + c, 3 * j + c)])
                .sum();
            assert_relative_eq!(block_sum, rho * volume, max_relative = 1e-12);
        }
    }

    /// Symmetry is inherent in the NᵀN outer product but is checked
    /// explicitly; positive definiteness (all 30 eigenvalues > 0) is what
    /// makes M usable by M-orthogonal Lanczos (M2-02). Tolerances: max
    /// asymmetry ≤ 1e-12 × max|M| (i.e. relative — entries are O(ρV/10)
    /// ≈ O(10³) here, so absolute round-off stays far below), eigenvalues
    /// checked strictly positive.
    #[test]
    fn mass_matrix_is_symmetric_and_positive_definite() {
        let coords = NODE_NATURAL;
        let rho = 7850.0;
        let m = element_mass(&coords, rho).expect("valid element");

        let max_entry = m.iter().fold(0.0_f64, |acc, &v| acc.max(v.abs()));
        let max_asymmetry = (0..30)
            .flat_map(|i| (0..30).map(move |j| (i, j)))
            .map(|(i, j)| (m[(i, j)] - m[(j, i)]).abs())
            .fold(0.0_f64, f64::max);
        assert!(max_entry > 0.0);
        assert!(max_asymmetry <= 1e-12 * max_entry);

        let eigen = m.symmetric_eigen();
        assert!(
            eigen.eigenvalues.iter().all(|&lambda| lambda > 0.0),
            "all eigenvalues must be positive, got {:?}",
            eigen.eigenvalues
        );
    }

    /// Decision D3: with the tet14 rule the 10×10 translation block of one
    /// component must be full-rank (rank 10), i.e. strictly positive
    /// determinant and positive eigenvalues — the 4-point tet4 rule would
    /// leave it rank-deficient (rank ≤ 4), breaking the eigensolver.
    #[test]
    fn per_component_block_has_full_rank_ten() {
        let coords = NODE_NATURAL;
        let rho = 7850.0;
        let m = element_mass(&coords, rho).expect("valid element");

        for c in 0..3 {
            let mut block = nalgebra::SMatrix::<f64, 10, 10>::zeros();
            for i in 0..10 {
                for j in 0..10 {
                    block[(i, j)] = m[(3 * i + c, 3 * j + c)];
                }
            }
            let det = block.determinant();
            assert!(det > 0.0, "block determinant must be positive, got {det}");

            let eigen = block.symmetric_eigen();
            assert!(eigen.eigenvalues.iter().all(|&lambda| lambda > 0.0));
        }
    }

    /// Two tetrahedra sharing the face through nodes (0,0,0), (1,0,0),
    /// (0,1,0) (below and above z = 0, both positively oriented). Both must
    /// integrate without error, and every translation row of each element
    /// must sum to ρ·∫N_i dV, i.e. −ρV_e/20 for the four corner nodes and
    /// ρV_e/5 for the six mid-edge nodes of the straight element — the
    /// element's consistent-mass share of its own volume ρV_e. Tolerance
    /// 1e-12 relative (quadrature-exact, summation round-off only).
    #[test]
    fn two_elements_sharing_a_face_keep_row_sums() {
        let rho = 2700.0;
        let face = [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]];
        // Element A: face corner order (0,1,2), apex +z → positive orientation.
        let a = straight_tet([face[0], face[1], face[2], [0.0, 0.0, 1.0]]);
        // Element B: face corners swapped (1↔2) so the orientation test
        // cross(x1−x0, x2−x0)·(x3−x0) > 0 still holds with apex −z.
        let b = straight_tet([face[0], face[2], face[1], [0.0, 0.0, -1.0]]);

        for coords in [&a, &b] {
            let m = element_mass(coords, rho).expect("shared-face element integrates");
            let volume = tet10_volume(coords).expect("shared-face element volume");
            for c in 0..3 {
                for i in 0..10 {
                    let row_sum: f64 = (0..10).map(|j| m[(3 * i + c, 3 * j + c)]).sum();
                    let expected = if i < 4 { -volume / 20.0 } else { volume / 5.0 };
                    assert_relative_eq!(row_sum, rho * expected, max_relative = 1e-12);
                }
            }
        }
    }

    /// Non-positive or non-finite density is rejected with
    /// `FemError::InvalidInput` (never a negative-jacobian-style error, and
    /// never a panic).
    #[test]
    fn invalid_densities_are_rejected() {
        let coords = NODE_NATURAL;
        for rho in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            let error = element_mass(&coords, rho).expect_err("ρ must be rejected");
            assert!(matches!(error, FemError::InvalidInput(_)), "rho = {rho}");
        }
    }

    /// An inverted element (corners 1 and 2 swapped) is rejected with
    /// `FemError::NegativeJacobian` when a quadrature point sees det J ≤ 0.
    #[test]
    fn inverted_element_reports_negative_jacobian() {
        let coords = straight_tet([
            [0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0],
        ]);

        let error = element_mass(&coords, 1000.0).expect_err("inverted element");
        assert!(matches!(
            error,
            FemError::NegativeJacobian { elem: None, det } if det < 0.0
        ));
    }
}
