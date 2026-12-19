//! Tet10 element stiffness matrix — task M1-12 (contracts §10).
//!
//! [`element_stiffness`] computes the 30×30 element stiffness matrix
//!
//! ```text
//! K_e = ∫_V Bᵀ D B dV ≈ Σ_q w_q · det J_q · B_qᵀ D B_q
//! ```
//!
//! with the 6×30 strain-displacement matrix [`b_matrix`](crate::bmatrix)
//! (Voigt order `[xx, yy, zz, xy, yz, xz]`, engineering shear) and the
//! elasticity matrix `D` in the same Voigt order, both in **global** axes
//! ([`ElasticityTable`](crate::ElasticityTable) already provides `D` rotated
//! to global axes). The integral uses the degree-2 `tet4` rule
//! (contracts §9.1); for straight-sided (affine) Tet10 elements `B_q` is a
//! degree-1 polynomial in the natural coordinates, so the integrand is
//! degree 2 and the rule is **exact**.

use fema_core::ids::Vec3;
use fema_fem::error::FemError;
use fema_fem::quadrature::tet4;
use fema_fem::tet10_point;
use nalgebra::SMatrix;

use crate::bmatrix::b_matrix;

/// Tet10 element stiffness matrix `K_e = ∫ Bᵀ D B dV` (contracts §10).
///
/// `coords` are the 10 nodal positions [m] in internal (VTK/CalculiX)
/// ordering (contracts §2.1); `d` is the 6×6 elasticity matrix [Pa] in
/// Voigt order `[xx, yy, zz, xy, yz, xz]`, expressed in global axes.
/// The result is the 30×30 matrix [N/m] in node-major dof order (columns
/// and rows `3i..3i+2` are the `(x, y, z)` translations of node `i`,
/// contracts §9.3), accumulated with the degree-2 `tet4` quadrature rule
/// and symmetrized at the end ((K + Kᵀ)/2) to remove summation round-off.
///
/// # Errors
/// [`FemError::InvalidInput`] when `d` has a non-finite entry;
/// [`FemError::NegativeJacobian`] when any quadrature point sees det J ≤ 0
/// (inverted or degenerate element) — the element index is left unset and
/// can be attached with `FemError::at_elem`.
pub fn element_stiffness(
    coords: &[Vec3; 10],
    d: &SMatrix<f64, 6, 6>,
) -> Result<SMatrix<f64, 30, 30>, FemError> {
    if !d.iter().all(|&value| value.is_finite()) {
        return Err(FemError::InvalidInput(
            "elasticity matrix D contains a non-finite entry".to_owned(),
        ));
    }

    let rule = tet4();
    let mut ke = SMatrix::<f64, 30, 30>::zeros();
    for (xi, &weight) in rule.points.iter().zip(&rule.weights) {
        let point = tet10_point(coords, *xi)?;
        let b = b_matrix(&point.dndx);
        // Accumulate Bᵀ·D (30×6) first, then multiply with B: one 30×6×6 and
        // one 30×6×30 product per Gauss point instead of a 6×6×30 in between.
        let bt_d = b.transpose() * d;
        // w already includes the reference measure 1/6 (contracts §9.1).
        ke += bt_d * b * (weight * point.det_j);
    }
    // Remove summation round-off asymmetry; K is symmetric by construction.
    Ok(0.5 * (ke + ke.transpose()))
}

#[cfg(test)]
mod tests {
    use approx::assert_relative_eq;
    use fema_core::ids::Vec3;
    use fema_fem::error::FemError;
    use fema_fem::shape::tet10::NODE_NATURAL;
    use fema_fem::{tet10_point, tet10_volume};

    use super::*;
    use crate::{Voigt6, isotropic_d};

    /// Elasticity matrix of the reference material: E = 1 Pa, ν = 0.25.
    fn d_reference() -> SMatrix<f64, 6, 6> {
        isotropic_d(1.0, 0.25)
    }

    /// A straight-edged (affine) Tet10 with the given 4 corners and mid-edge
    /// nodes exactly at the edge midpoints (contracts §2.1 layout:
    /// 4=(0,1) 5=(1,2) 6=(0,2) 7=(0,3) 8=(1,3) 9=(2,3)). The isoparametric
    /// map is linear, so det J is constant and the tet4 rule is exact.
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

    /// Copies a 6-vector out of nalgebra storage into a plain Voigt array.
    fn voigt_from(v: nalgebra::SVector<f64, 6>) -> Voigt6 {
        let mut out = [0.0; 6];
        for (i, value) in out.iter_mut().enumerate() {
            *value = v[i];
        }
        out
    }

    /// Flattens nodal displacements `u_i = A · x_i` into the node-major
    /// 30-vector `u_e = [u0x, u0y, u0z, u1x, …]`.
    fn nodal_field(coords: &[Vec3; 10], a: &[[f64; 3]; 3]) -> [f64; 30] {
        let mut u = [0.0; 30];
        for (i, x) in coords.iter().enumerate() {
            for (comp, uc) in u[3 * i..3 * i + 3].iter_mut().enumerate() {
                *uc = a[comp][0] * x[0] + a[comp][1] * x[1] + a[comp][2] * x[2];
            }
        }
        u
    }

    /// Voigt strain of the linear field u = A·x: `[A00, A11, A22, A01+A10,
    /// A12+A21, A02+A20]` (engineering shear).
    fn strain_of(a: &[[f64; 3]; 3]) -> Voigt6 {
        [
            a[0][0],
            a[1][1],
            a[2][2],
            a[0][1] + a[1][0],
            a[1][2] + a[2][1],
            a[0][2] + a[2][0],
        ]
    }

    /// Exact nodal equivalent nodal forces `f_e = ∫_V Bᵀσ dV` for a constant
    /// stress `σ` on a straight Tet10, derived analytically:
    ///
    /// For a straight quadratic tet, `N_i = L_i(2L_i − 1)` (corners) and
    /// `N_i = 4L_aL_b` (mid-edge a,b), so with `∫_V dV = V` and
    /// `∫_V L_i dV = V/4`:
    ///
    /// ```text
    /// ∫ ∂N_i/∂x_k dV = 0                       (corner nodes, 4·(V/4) − V = 0)
    /// ∫ ∂N_i/∂x_k dV = (∇L_a + ∇L_b)_k · V/6   (mid-edge node i of edge (a,b))
    /// ```
    ///
    /// For the unit reference tet, `V = 1/6`, `∇L0 = (−1,−1,−1)`,
    /// `∇L1 = (1,0,0)`, `∇L2 = (0,1,0)`, `∇L3 = (0,0,1)`.
    fn constant_stress_forces(sigma: &Voigt6) -> [f64; 30] {
        let grad_l: [[f64; 3]; 4] = [[-1.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        let edges: [[usize; 2]; 6] = [[0, 1], [1, 2], [0, 2], [0, 3], [1, 3], [2, 3]];
        // g[i][k] = ∫ ∂N_i/∂x_k dV for the unit reference tet.
        let mut g = [[0.0; 3]; 10];
        for (e, &[a, b]) in edges.iter().enumerate() {
            for k in 0..3 {
                g[e + 4][k] = (grad_l[a][k] + grad_l[b][k]) / 6.0;
            }
        }

        let mut f = [0.0; 30];
        for i in 0..10 {
            // B rows: εxx couples dN/dx to u, εyy dN/dy to v, εzz dN/dz to w;
            // γxy = (dN/dy)u + (dN/dx)v; γyz = (dN/dz)v + (dN/dy)w;
            // γxz = (dN/dz)u + (dN/dx)w.
            f[3 * i] = sigma[0] * g[i][0] + sigma[3] * g[i][1] + sigma[5] * g[i][2];
            f[3 * i + 1] = sigma[1] * g[i][1] + sigma[3] * g[i][0] + sigma[4] * g[i][2];
            f[3 * i + 2] = sigma[2] * g[i][2] + sigma[4] * g[i][1] + sigma[5] * g[i][0];
        }
        f
    }

    /// On the unit reference tet with E = 1, ν = 0.25 the stiffness matrix
    /// must be exactly symmetric (the symmetrization removes even the
    /// round-off). Entries are O(1e-2), so any asymmetry above 1e-15 absolute
    /// would be a real defect.
    #[test]
    fn stiffness_is_symmetric() {
        let ke = element_stiffness(&NODE_NATURAL, &d_reference()).expect("valid element");
        let max_entry = ke.iter().fold(0.0_f64, |acc, &v| acc.max(v.abs()));
        assert!(max_entry > 0.0);
        for i in 0..30 {
            for j in 0..30 {
                assert_relative_eq!(ke[(i, j)], ke[(j, i)], epsilon = 1e-15);
            }
        }
    }

    /// Rank check on the unit reference tet (E = 1, ν = 0.25): exactly the 6
    /// rigid-body modes (3 translations + 3 rotations) lie in the kernel, so
    /// `SymmetricEigen` must yield exactly 6 eigenvalues with |λ| below
    /// 1e-10·λ_max and 24 strictly positive ones. Threshold 1e-10·λ_max
    /// separates round-off (~1e-16·λ_max) from genuine flexibility by 6
    /// orders of magnitude.
    #[test]
    fn kernel_is_exactly_the_six_rigid_body_modes() {
        let ke = element_stiffness(&NODE_NATURAL, &d_reference()).expect("valid element");
        let eigen = ke.symmetric_eigen();
        let lambda_max = eigen
            .eigenvalues
            .iter()
            .fold(0.0_f64, |acc, &lambda| acc.max(lambda));
        assert!(lambda_max > 0.0);
        let near_zero = eigen
            .eigenvalues
            .iter()
            .filter(|&&lambda| lambda.abs() < 1e-10 * lambda_max)
            .count();
        let positive = eigen
            .eigenvalues
            .iter()
            .filter(|&&lambda| lambda >= 1e-10 * lambda_max)
            .count();
        assert_eq!(near_zero, 6, "eigenvalues: {:?}", eigen.eigenvalues);
        assert_eq!(positive, 24, "eigenvalues: {:?}", eigen.eigenvalues);
    }

    /// Constant-strain patch test: for u = A·x on the straight tet, the
    /// strain `ε(A)` is constant, `σ = D·ε(A)` is constant, and the residual
    /// `K_e·u_e` must equal the analytically derived `∫ Bᵀσ dV` exactly.
    /// Tolerance 1e-10 absolute per the task: both sides are quadrature-exact
    /// with entries O(1e-4) and share only f64 round-off (~1e-19), so the
    /// margin is enormous.
    #[test]
    fn constant_strain_patch_test() {
        let a: [[f64; 3]; 3] = [
            [1.0e-3, 2.0e-3, 0.0],
            [0.0, -5.0e-4, 1.0e-3],
            [3.0e-4, 0.0, 2.0e-4],
        ];
        let coords = NODE_NATURAL;
        let d = d_reference();
        let ke = element_stiffness(&coords, &d).expect("valid element");

        let eps = strain_of(&a);
        let sigma = voigt_from(d * nalgebra::SVector::<f64, 6>::from(eps));
        let expected = constant_stress_forces(&sigma);

        let u_e = nalgebra::SVector::<f64, 30>::from(nodal_field(&coords, &a));
        let residual = ke * u_e;
        for (actual, expected) in residual.iter().zip(expected) {
            assert_relative_eq!(*actual, expected, epsilon = 1e-10);
        }
    }

    /// The same patch test on an anisotropic affine tet: a linear displacement
    /// field gives a constant strain (M1-11), so the residual must again match
    /// the analytic `∫ Bᵀσ dV` of the scaled element. The gradient integrals
    /// scale as `V·J⁻ᵀ`: for this tet the map is x = A·ξ with
    /// `A = diag(2, 1.5, 1)`, `V = 0.5`, so `∫∂N/∂x dV = 0.5·diag(1/2, 2/3, 1)`
    /// applied to the reference-tet gradients above. Tolerance 1e-10 absolute
    /// (forces O(1e-4), quadrature exact, round-off ~1e-19).
    #[test]
    fn constant_strain_patch_test_on_affine_tet() {
        let a: [[f64; 3]; 3] = [
            [1.0e-3, 2.0e-3, 0.0],
            [0.0, -5.0e-4, 1.0e-3],
            [3.0e-4, 0.0, 2.0e-4],
        ];
        let coords = straight_tet([
            [0.0, 0.0, 0.0],
            [2.0, 0.0, 0.0],
            [0.0, 1.5, 0.0],
            [0.0, 0.0, 1.0],
        ]);
        let d = d_reference();
        let ke = element_stiffness(&coords, &d).expect("valid element");

        let eps = strain_of(&a);
        let sigma = voigt_from(d * nalgebra::SVector::<f64, 6>::from(eps));

        // Reference-tet gradient integrals g_ref[i][k] (see
        // `constant_stress_forces`), composed with the affine map
        // x = diag(2, 1.5, 1)·ξ: ∫∂N/∂x_k dV = (1/6)·(∇L_a+∇L_b)_k →
        // 0.5·diag(1/2, 2/3, 1)·g_ref.
        let scale = [0.25, 1.0 / 3.0, 0.5]; // 0.5 × (1/2, 2/3, 1)
        let grad_l: [[f64; 3]; 4] = [[-1.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        let edges: [[usize; 2]; 6] = [[0, 1], [1, 2], [0, 2], [0, 3], [1, 3], [2, 3]];
        let mut g = [[0.0; 3]; 10];
        for (e, &[n0, n1]) in edges.iter().enumerate() {
            for k in 0..3 {
                g[e + 4][k] = (grad_l[n0][k] + grad_l[n1][k]) * scale[k];
            }
        }
        let mut expected = [0.0; 30];
        for i in 0..10 {
            expected[3 * i] = sigma[0] * g[i][0] + sigma[3] * g[i][1] + sigma[5] * g[i][2];
            expected[3 * i + 1] = sigma[1] * g[i][1] + sigma[3] * g[i][0] + sigma[4] * g[i][2];
            expected[3 * i + 2] = sigma[2] * g[i][2] + sigma[4] * g[i][1] + sigma[5] * g[i][0];
        }

        let u_e = nalgebra::SVector::<f64, 30>::from(nodal_field(&coords, &a));
        let residual = ke * u_e;
        for (actual, expected) in residual.iter().zip(expected) {
            assert_relative_eq!(*actual, expected, epsilon = 1e-10);
        }
    }

    /// Stiffness scaling: doubling all coordinates doubles K_e. Strains scale
    /// with 1/L (B ∝ 1/L), the volume with L³, so K ∝ L. Tolerance 1e-13
    /// relative per entry: the two integrations are quadrature-exact for
    /// straight tets and share the same rule, so only summation round-off
    /// (~1e-16) differs.
    #[test]
    fn scaling_coordinates_by_two_doubles_stiffness() {
        let coords = straight_tet([
            [0.0, 0.0, 0.0],
            [2.0, 0.0, 0.0],
            [0.0, 1.5, 0.0],
            [0.0, 0.0, 1.0],
        ]);
        let doubled = coords.map(|p| [2.0 * p[0], 2.0 * p[1], 2.0 * p[2]]);
        let d = d_reference();
        let ke = element_stiffness(&coords, &d).expect("valid element");
        let ke2 = element_stiffness(&doubled, &d).expect("valid element");
        for i in 0..30 {
            for j in 0..30 {
                // Compare halved-vs-unscaled so the tolerance is scale-free;
                // epsilon covers analytically-zero entries, max_relative the
                // exact K ∝ L statement for the rest.
                assert_relative_eq!(
                    ke2[(i, j)] / 2.0,
                    ke[(i, j)],
                    epsilon = 1e-15,
                    max_relative = 1e-13
                );
            }
        }
    }

    /// Cross-check of the tet4 exactness claim: for a straight tet the tet4
    /// (degree-2) and tet14 (degree-5) rules both integrate the degree-2
    /// stiffness integrand exactly, so the two results must agree to
    /// summation round-off. Tolerance 1e-12 relative per entry (entries
    /// O(1e-2) here).
    #[test]
    fn tet4_rule_matches_higher_order_rule_for_straight_tet() {
        let coords = straight_tet([
            [0.0, 0.0, 0.0],
            [2.0, 0.0, 0.0],
            [0.0, 1.5, 0.0],
            [0.0, 0.0, 1.0],
        ]);
        let d = d_reference();
        let ke4 = element_stiffness(&coords, &d).expect("valid element");

        // Same accumulation with the degree-5 tet14 rule.
        let rule14 = fema_fem::quadrature::tet14();
        let mut ke14 = SMatrix::<f64, 30, 30>::zeros();
        for (xi, &weight) in rule14.points.iter().zip(&rule14.weights) {
            let point = tet10_point(&coords, *xi).expect("valid element");
            let b = b_matrix(&point.dndx);
            ke14 += b.transpose() * d * b * (weight * point.det_j);
        }
        ke14 = 0.5 * (ke14 + ke14.transpose());

        for i in 0..30 {
            for j in 0..30 {
                // epsilon covers analytically-zero entries (absolute
                // round-off ~1e-18 for O(1e-2) entries); max_relative the
                // exactness statement for the rest.
                assert_relative_eq!(
                    ke4[(i, j)],
                    ke14[(i, j)],
                    epsilon = 1e-14,
                    max_relative = 1e-12
                );
            }
        }
    }

    /// Rigid-body motions must be in the kernel exactly: any rigid
    /// translation or rotation u gives ‖K_e·u‖ ≈ 0. Tolerance 1e-10 absolute
    /// per the task's rigid-body threshold (forces O(1e-1) scale, round-off
    /// ~1e-16).
    #[test]
    fn rigid_body_motions_produce_no_forces() {
        let coords = NODE_NATURAL;
        let ke = element_stiffness(&coords, &d_reference()).expect("valid element");

        // Three translations (unit vectors) and one rotation ω = (0.4, −0.7, 1.2),
        // u = ω × x.
        let mut fields: Vec<[f64; 30]> = Vec::new();
        for comp in 0..3 {
            let mut u = [0.0; 30];
            for i in 0..10 {
                u[3 * i + comp] = 1.0;
            }
            fields.push(u);
        }
        let omega = [0.4, -0.7, 1.2];
        let mut rotation = [0.0; 30];
        for (i, x) in coords.iter().enumerate() {
            rotation[3 * i] = omega[1] * x[2] - omega[2] * x[1];
            rotation[3 * i + 1] = omega[2] * x[0] - omega[0] * x[2];
            rotation[3 * i + 2] = omega[0] * x[1] - omega[1] * x[0];
        }
        fields.push(rotation);

        for u in &fields {
            let residual = ke * nalgebra::SVector::<f64, 30>::from(*u);
            let max = residual.iter().fold(0.0_f64, |acc, &v| acc.max(v.abs()));
            assert!(max < 1e-10, "rigid motion residual {max}");
        }
    }

    /// A non-finite entry anywhere in `D` is rejected with
    /// `FemError::InvalidInput` (never a panic).
    #[test]
    fn non_finite_elasticity_matrix_is_rejected() {
        let coords = NODE_NATURAL;
        for (row, col, value) in [
            (0, 0, f64::NAN),
            (3, 3, f64::INFINITY),
            (5, 5, f64::NEG_INFINITY),
        ] {
            let mut d = d_reference();
            d[(row, col)] = value;
            let error = element_stiffness(&coords, &d).expect_err("non-finite D");
            assert!(matches!(error, FemError::InvalidInput(_)));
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

        let error = element_stiffness(&coords, &d_reference()).expect_err("inverted element");
        assert!(matches!(
            error,
            FemError::NegativeJacobian { elem: None, det } if det < 0.0
        ));
    }

    /// Sanity anchor: on the unit reference tet the integrated volume is
    /// exactly 1/6, which pins the scale of K (entries are O(E·V)). Tolerance
    /// 1e-13 relative — quadrature is exact for this straight element.
    #[test]
    fn reference_tet_volume_is_one_sixth() {
        let volume = tet10_volume(&NODE_NATURAL).expect("valid element");
        assert_relative_eq!(volume, 1.0 / 6.0, max_relative = 1e-13);
    }
}
