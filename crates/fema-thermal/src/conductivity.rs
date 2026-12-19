//! Thermal conductivity element matrix — task M3-01 (contracts §11).
//!
//! The element conductance matrix of a Tet10 is
//!
//! ```text
//! K_e = ∫ Bₜᵀ k Bₜ dV,      Bₜ[a][i] = ∂N_i/∂x_a
//! ```
//!
//! where `Bₜ` is the 3×10 matrix of shape-function gradients ∇N_i and `k` is
//! the 3×3 conductivity tensor in GLOBAL axes [W/(m·K)]. [`conductivity_tensor`]
//! builds `k` from a [`ResolvedMaterial`]'s thermal properties (contracts §4):
//! isotropic `k·I`, or for orthotropic materials `Rᵀ diag(k₁,k₂,k₃) R` where
//! the rows of `R` are the local material axes in global coordinates — the
//! same convention as the structural `rotate_d` M2-06/M2-07
//! plumbing and `Orientation::rotation`.
//!
//! The volume integral uses the degree-2 `tet4` rule (contracts §9.1,
//! README decision D3: stiffness/conductivity rule), evaluated through
//! [`tet10_point`], which also rejects non-positive Jacobians.

use fema_core::assign::ResolvedMaterial;
use fema_core::ids::Vec3;
use fema_core::material::{Conductivity, MaterialError};
use fema_fem::quadrature::tet4;
use fema_fem::tet10_point;
use nalgebra::SMatrix;

use crate::error::ThermalError;

/// 3×3 conductivity tensor of a [`ResolvedMaterial`] in GLOBAL axes
/// (contracts §11).
///
/// - Isotropic conductivity `k` → `k·I` (isotropy is rotation-invariant, so
///   an `orientation` would not change anything and is ignored).
/// - Orthotropic conductivity `[k₁, k₂, k₃]` (material axes) →
///   `Rᵀ diag(k₁,k₂,k₃) R`, where the rows of `R` are the local material
///   axes e1, e2, e3 expressed in global coordinates (contracts §4.2,
///   `Orientation::rotation`). Without an `orientation` the material axes
///   coincide with the global axes and the tensor stays diagonal.
///
/// # Errors
/// [`ThermalError::MissingProperty`] with `property = "k"` when the material
/// has no conductivity; [`ThermalError::InvalidOrientation`] when an
/// orthotropic material's orientation axes are zero or parallel.
pub fn conductivity_tensor(m: &ResolvedMaterial) -> Result<[[f64; 3]; 3], ThermalError> {
    let material = &m.material;
    let Some(conductivity) = &material.conductivity else {
        return Err(ThermalError::MissingProperty {
            material: material.name.clone(),
            property: "k",
        });
    };

    match conductivity {
        Conductivity::Isotropic(k) => Ok([[*k, 0.0, 0.0], [0.0, *k, 0.0], [0.0, 0.0, *k]]),
        Conductivity::Orthotropic([k1, k2, k3]) => {
            // Rows of `r` = local axes in global coordinates (contracts §4.2).
            let r = match m.orientation {
                Some(orientation) => match orientation.rotation() {
                    Ok(r) => r,
                    Err(MaterialError::Invalid { msg, .. }) => {
                        return Err(ThermalError::InvalidOrientation {
                            material: material.name.clone(),
                            reason: msg,
                        });
                    }
                    Err(other) => {
                        return Err(ThermalError::InvalidOrientation {
                            material: material.name.clone(),
                            reason: other.to_string(),
                        });
                    }
                },
                None => [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            };

            // k_global = Rᵀ · diag(k₁,k₂,k₃) · R, i.e.
            // (Rᵀ D R)[a][b] = Σ_i R[i][a] · k_i · R[i][b].
            let diag = [*k1, *k2, *k3];
            let mut k_global = [[0.0; 3]; 3];
            for a in 0..3 {
                for b in 0..3 {
                    let mut acc = 0.0;
                    for (i, &k_i) in diag.iter().enumerate() {
                        acc += r[i][a] * k_i * r[i][b];
                    }
                    k_global[a][b] = acc;
                }
            }
            Ok(k_global)
        }
    }
}

/// Tet10 element conductance matrix `K_e = ∫ Bₜᵀ k Bₜ dV` (contracts §11).
///
/// `coords` are the 10 nodal positions in internal (VTK/CalculiX) ordering
/// (contracts §2.1), `k` is the conductivity tensor in GLOBAL axes
/// [W/(m·K)] as returned by [`conductivity_tensor`] (must be finite; the
/// matrix uses it as-is). Integrated with the degree-2 `tet4` stiffness
/// rule (contracts §9.1, README decision D3).
///
/// The DOFs are the 10 nodes (thermal DOF = node, contracts §9.3).
///
/// # Errors
/// [`fema_fem::FemError::NegativeJacobian`] when any quadrature point sees
/// det J ≤ 0 (inverted or degenerate element); the element index is left
/// unset and can be attached with `FemError::at_elem`.
pub fn element_conductivity(
    coords: &[Vec3; 10],
    k: &[[f64; 3]; 3],
) -> Result<SMatrix<f64, 10, 10>, fema_fem::error::FemError> {
    let rule = tet4();
    let mut ke = SMatrix::<f64, 10, 10>::zeros();

    for (xi, &weight) in rule.points.iter().zip(&rule.weights) {
        let point = tet10_point(coords, *xi)?;
        let scale = weight * point.det_j;

        for i in 0..10 {
            for j in 0..10 {
                // (Bₜᵀ k Bₜ)[i][j] = Σ_ab ∂N_i/∂x_a · k[a][b] · ∂N_j/∂x_b.
                let mut acc = 0.0;
                for (a, k_row) in k.iter().enumerate() {
                    for (b, &k_ab) in k_row.iter().enumerate() {
                        acc += point.dndx[i][a] * k_ab * point.dndx[j][b];
                    }
                }
                ke[(i, j)] += scale * acc;
            }
        }
    }

    // Partition of unity: Σ_j ∇N_j = ∇(Σ_j N_j) = ∇1 = 0 pointwise, so every
    // row of K_e must cancel exactly — a constant temperature field produces
    // no heat flow. Development assertion only: the cancellation is
    // quadrature-exact and the residual is f64 summation round-off, far below
    // 1e-9 × the largest matrix entry (observed ~1e-15).
    let scale = ke.iter().fold(0.0_f64, |m, &v| m.max(v.abs()));
    for i in 0..10 {
        let row_sum: f64 = (0..10).map(|j| ke[(i, j)]).sum();
        debug_assert!(
            row_sum.abs() <= scale * 1.0e-9,
            "K_e row {i} does not cancel: row sum {row_sum} vs matrix scale {scale}"
        );
    }

    Ok(ke)
}

#[cfg(test)]
mod tests {
    use approx::assert_relative_eq;

    use super::*;
    use fema_core::material::{Material, MaterialRecord, MaterialSource, Orientation};
    use fema_fem::quadrature::tet14;
    use fema_fem::shape::tet10::NODE_NATURAL;

    /// A [`ResolvedMaterial`] carrying only the given conductivity (and
    /// optionally an orientation); no elastic model is needed for the
    /// thermal path.
    fn resolved(
        conductivity: Option<Conductivity>,
        orientation: Option<Orientation>,
    ) -> ResolvedMaterial {
        let record = MaterialRecord {
            conductivity,
            ..MaterialRecord::default()
        };
        ResolvedMaterial {
            material: Material::from_record("Test", &record).expect("valid thermal record"),
            orientation,
            source: MaterialSource::Inline,
            assignment_index: 0,
        }
    }

    /// Independent re-computation of `K_e` with the degree-5 `tet14` rule.
    /// On a straight-sided tet the gradient integrand is constant, so both
    /// rules integrate it exactly; on curved elements tet14 is simply the
    /// finer reference.
    fn element_conductivity_tet14(coords: &[Vec3; 10], k: &[[f64; 3]; 3]) -> SMatrix<f64, 10, 10> {
        let rule = tet14();
        let mut ke = SMatrix::<f64, 10, 10>::zeros();
        for (xi, &weight) in rule.points.iter().zip(&rule.weights) {
            let point = tet10_point(coords, *xi).expect("valid element");
            let scale = weight * point.det_j;
            for i in 0..10 {
                for j in 0..10 {
                    let mut acc = 0.0;
                    for (a, k_row) in k.iter().enumerate() {
                        for (b, &k_ab) in k_row.iter().enumerate() {
                            acc += point.dndx[i][a] * k_ab * point.dndx[j][b];
                        }
                    }
                    ke[(i, j)] += scale * acc;
                }
            }
        }
        ke
    }

    /// Straight tetrahedron with corners (0,0,0), (2,0,0), (0,1,0),
    /// (0,0,3) and mid-edge nodes at the corner averages (contracts §2.1
    /// ordering); volume V = 2·1·3/6 = 1.
    fn straight_tet() -> [Vec3; 10] {
        let corners = [
            [0.0, 0.0, 0.0],
            [2.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 3.0],
        ];
        let mid_edges = [[0, 1], [1, 2], [0, 2], [0, 3], [1, 3], [2, 3]];
        let mut coords = [[0.0; 3]; 10];
        coords[..4].copy_from_slice(&corners);
        for (edge, &[a, b]) in mid_edges.iter().enumerate() {
            for component in 0..3 {
                coords[edge + 4][component] = 0.5 * (corners[a][component] + corners[b][component]);
            }
        }
        coords
    }

    const IDENTITY: [[f64; 3]; 3] = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

    /// Reference tet, k = I: the tet4 result must match the independent
    /// tet14 re-computation. Both rules integrate the constant gradient
    /// integrand of the straight reference element exactly, so they agree
    /// to summation round-off; the 1e-9 relative tolerance from the task
    /// (integrand degree 4 ≤ 5) stays six orders above the observed ~1e-15.
    #[test]
    fn reference_tet_matches_independent_tet14_quadrature() {
        let ke = element_conductivity(&NODE_NATURAL, &IDENTITY).expect("valid element");
        let reference = element_conductivity_tet14(&NODE_NATURAL, &IDENTITY);

        for i in 0..10 {
            for j in 0..10 {
                assert_relative_eq!(ke[(i, j)], reference[(i, j)], max_relative = 1.0e-9);
            }
        }
    }

    /// Reference tet, k = I: row sums < 1e-12. The partition of unity makes
    /// K_e·1 = 0 exactly in exact arithmetic (constant temperature field ⇒
    /// zero heat flow); the observed residual is ~1e-16 summation noise.
    #[test]
    fn reference_tet_row_sums_cancel() {
        let ke = element_conductivity(&NODE_NATURAL, &IDENTITY).expect("valid element");
        for i in 0..10 {
            let row_sum: f64 = (0..10).map(|j| ke[(i, j)]).sum();
            assert!(
                row_sum.abs() < 1.0e-12,
                "row {i} sums to {row_sum}, expected < 1e-12"
            );
        }
    }

    /// K_e is symmetric for a symmetric k: the integrand products
    /// ∂N_i/∂x_a · k[a][b] · ∂N_j/∂x_b pair up under (i,a) ↔ (j,b), leaving
    /// only summation-order round-off (~1e-15 relative, allowed 1e-14).
    #[test]
    fn element_conductivity_is_symmetric() {
        let coords = straight_tet();
        let ke = element_conductivity(&coords, &IDENTITY).expect("valid element");
        for i in 0..10 {
            for j in 0..10 {
                assert_relative_eq!(ke[(i, j)], ke[(j, i)], epsilon = 1.0e-14);
            }
        }
    }

    /// k = I on the straight tet must reproduce the 3D Laplacian element
    /// stiffness. Analytic known values for the straight tetrahedron with
    /// corners (0,0,0), (2,0,0), (0,1,0), (0,0,3), volume V = 1: the
    /// barycentric gradients are constant, ∇L₀ = (−½, −1, −⅓),
    /// ∇L₁ = (½, 0, 0), ∇L₂ = (0, 1, 0), ∇L₃ = (0, 0, ⅓), and for the
    /// quadratic corner shape functions N_i = L_i(2L_i−1),
    ///
    /// ```text
    /// K[i][j] = V ∇L_i·∇L_j · (3/5 if i == j else −1/5)
    /// ```
    ///
    /// (the classic quadratic-tet Laplacian factors: ∫(4L_i−1)² dV = 3V/5,
    /// ∫(4L_i−1)(4L_j−1) dV = −V/5 for i ≠ j). Tolerance 1e-12 relative:
    /// pure products of exact gradients, only round-off from the J⁻ᵀ
    /// inversion is involved.
    #[test]
    fn straight_tet_laplacian_stiffness_known_values() {
        let coords = straight_tet();
        let ke = element_conductivity(&coords, &IDENTITY).expect("valid element");

        let v = 1.0; // m³
        let grad_l: [[f64; 3]; 4] = [
            [-0.5, -1.0, -1.0 / 3.0],
            [0.5, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0 / 3.0],
        ];
        for i in 0..4 {
            for j in 0..4 {
                let factor = if i == j { 3.0 / 5.0 } else { -1.0 / 5.0 };
                let expected =
                    factor * v * (0..3).map(|a| grad_l[i][a] * grad_l[j][a]).sum::<f64>();
                assert_relative_eq!(ke[(i, j)], expected, max_relative = 1.0e-12);
            }
        }
        // The corner diagonal entries must be positive — a quick sanity
        // check that the matrix is not identically zero.
        for i in 0..4 {
            assert!(ke[(i, i)] > 0.0);
        }
    }

    /// Isotropic material path: `conductivity_tensor` returns exactly `k·I`
    /// and the element matrix built from it equals the tensor-path matrix
    /// `k · ∫ Bₜᵀ Bₜ dV`. The 1e-13 relative tolerance covers the single
    /// extra multiplication per quadrature term (~1 ulp each).
    #[test]
    fn isotropic_material_path_equals_tensor_path() {
        let k_iso = 2.5; // W/(m·K)
        let coords = straight_tet();

        let tensor = conductivity_tensor(&resolved(Some(Conductivity::Isotropic(k_iso)), None))
            .expect("isotropic material");
        assert_eq!(
            tensor,
            [[k_iso, 0.0, 0.0], [0.0, k_iso, 0.0], [0.0, 0.0, k_iso]]
        );

        let from_material = element_conductivity(&coords, &tensor).expect("valid element");
        let from_tensor = element_conductivity(&coords, &IDENTITY)
            .expect("valid element")
            .scale(k_iso);
        for i in 0..10 {
            for j in 0..10 {
                assert_relative_eq!(
                    from_material[(i, j)],
                    from_tensor[(i, j)],
                    max_relative = 1.0e-13
                );
            }
        }
    }

    /// Orthotropic material without an orientation: material axes coincide
    /// with the global axes, so the tensor stays exactly diagonal
    /// (exact 0/±1 arithmetic, compared with `==`).
    #[test]
    fn orthotropic_without_orientation_is_diagonal() {
        let tensor = conductivity_tensor(&resolved(
            Some(Conductivity::Orthotropic([10.0, 1.0, 1.0])),
            None,
        ))
        .expect("orthotropic material");
        assert_eq!(tensor, [[10.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]);
    }

    /// Anisotropic index test (same style as M2-06's axis-swap test): the
    /// orientation maps material axis 1 (k₁ = 10) to global +Z, so the
    /// global X and Z diagonal entries swap: `k_global[0][0]` carries
    /// `k₃ = 1` and `k_global[2][2]` carries `k₁ = 10`.
    ///
    /// Note: the task text names "Rx(90°)", but any rotation about x
    /// commutes with diag(10,1,1) and cannot swap the global x/z entries;
    /// the described swap is produced by this axis-1→+Z rotation — the same
    /// `rot` matrix as the M2-06 `rotation_swaps_axes_1_and_3_exactly` test.
    #[test]
    fn rotated_orthotropic_swaps_x_and_z_diagonal_entries() {
        let orientation = Orientation {
            axis1: [0.0, 0.0, 1.0],
            axis2: [0.0, 1.0, 0.0],
        };
        let tensor = conductivity_tensor(&resolved(
            Some(Conductivity::Orthotropic([10.0, 1.0, 1.0])),
            Some(orientation),
        ))
        .expect("oriented orthotropic material");

        // Rows of R = local axes in global coords: e1 = +Z, e2 = +Y,
        // e3 = e1×e2 = −X, so k_global = diag(k₃, k₂, k₁).
        assert_relative_eq!(tensor[0][0], 1.0, epsilon = 1.0e-14);
        assert_relative_eq!(tensor[1][1], 1.0, epsilon = 1.0e-14);
        assert_relative_eq!(tensor[2][2], 10.0, epsilon = 1.0e-14);
        for (a, b) in [(0, 1), (0, 2), (1, 2)] {
            assert_relative_eq!(tensor[a][b], 0.0, epsilon = 1.0e-14);
        }

        // The rotated tensor flows into the element matrix exactly like the
        // hand-built diagonal tensor: identical arithmetic path, so the
        // entries agree to bit level (1e-14 absolute head-room).
        let from_material = element_conductivity(&NODE_NATURAL, &tensor).expect("valid element");
        let from_diagonal = element_conductivity(
            &NODE_NATURAL,
            &[[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 10.0]],
        )
        .expect("valid element");
        for i in 0..10 {
            for j in 0..10 {
                assert_relative_eq!(
                    from_material[(i, j)],
                    from_diagonal[(i, j)],
                    epsilon = 1.0e-14
                );
            }
        }
    }

    /// Physical rotation invariance: rotating BOTH the element geometry and
    /// the material orientation by the same rotation (here Ry(90°):
    /// global x → −z, z → +x) must leave K_e unchanged entrywise, because
    /// the integrand is a rotation-invariant scalar and the node ordering
    /// is preserved. Tolerance 1e-9 relative with a 1e-12 absolute floor
    /// for entries that are zero in exact arithmetic but pick up ~1e-16
    /// inverse-Jacobian round-off in the rotated computation.
    #[test]
    fn rotated_element_and_material_give_the_same_matrix() {
        // Ry(90°) as an active map on coordinates: (x, y, z) → (−z, y, x)…
        // rows of `rot` below are the *local* axes in global coords, i.e.
        // the material frame rotates with the element.
        let q = [[0.0, 0.0, 1.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]];
        let rotate = |v: Vec3| {
            [
                q[0][0] * v[0] + q[0][1] * v[1] + q[0][2] * v[2],
                q[1][0] * v[0] + q[1][1] * v[1] + q[1][2] * v[2],
                q[2][0] * v[0] + q[2][1] * v[1] + q[2][2] * v[2],
            ]
        };

        let k_local = [[10.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        let original = element_conductivity(&NODE_NATURAL, &k_local).expect("valid element");

        // Rotated geometry (node i keeps its index) + matching orientation:
        // new local axis 1 = q·(+X) = −Z … expressed via Orientation inputs
        // axis1 = q·(1,0,0), axis2 = q·(0,1,0).
        let coords: [Vec3; 10] = NODE_NATURAL.map(rotate);
        let orientation = Orientation {
            axis1: rotate([1.0, 0.0, 0.0]),
            axis2: rotate([0.0, 1.0, 0.0]),
        };
        let material = resolved(
            Some(Conductivity::Orthotropic([10.0, 1.0, 1.0])),
            Some(orientation),
        );
        let k_global = conductivity_tensor(&material).expect("oriented material");
        let rotated = element_conductivity(&coords, &k_global).expect("valid element");

        let scale = original.iter().fold(0.0_f64, |m, &v| m.max(v.abs()));
        for i in 0..10 {
            for j in 0..10 {
                assert_relative_eq!(
                    rotated[(i, j)],
                    original[(i, j)],
                    epsilon = scale * 1.0e-12,
                    max_relative = 1.0e-9
                );
            }
        }
    }

    /// A material without conductivity is rejected with the documented
    /// variant shape: `MissingProperty { material, property: "k" }`.
    #[test]
    fn missing_conductivity_names_the_material_and_property() {
        let err = conductivity_tensor(&resolved(None, None)).expect_err("no conductivity");
        match &err {
            ThermalError::MissingProperty { material, property } => {
                assert_eq!(material, "Test");
                assert_eq!(*property, "k");
            }
            other => panic!("expected MissingProperty, got {other:?}"),
        }
        assert_eq!(err.to_string(), "material 'Test' is missing property 'k'");
    }

    /// A degenerate orientation (axis2 parallel to axis1) cannot define a
    /// frame: `InvalidOrientation` names the material.
    #[test]
    fn invalid_orientation_names_the_material() {
        let orientation = Orientation {
            axis1: [1.0, 0.0, 0.0],
            axis2: [2.0, 0.0, 0.0],
        };
        let err = conductivity_tensor(&resolved(
            Some(Conductivity::Orthotropic([10.0, 1.0, 1.0])),
            Some(orientation),
        ))
        .expect_err("parallel axes");
        match err {
            ThermalError::InvalidOrientation { material, reason } => {
                assert_eq!(material, "Test");
                assert!(
                    reason.contains("parallel"),
                    "reason should mention parallelism: {reason}"
                );
            }
            other => panic!("expected InvalidOrientation, got {other:?}"),
        }
    }

    /// An inverted element (corners 1 and 2 swapped, straight mid-side
    /// nodes) is rejected by the shared `tet10_point` negative-Jacobian
    /// check, exactly as in M1-04.
    #[test]
    fn flipped_tet_reports_negative_jacobian() {
        let corners = [
            [0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [2.0, 0.0, 0.0],
            [0.0, 0.0, 3.0],
        ];
        let mid_edges = [[0, 1], [1, 2], [0, 2], [0, 3], [1, 3], [2, 3]];
        let mut coords = [[0.0; 3]; 10];
        coords[..4].copy_from_slice(&corners);
        for (edge, &[a, b]) in mid_edges.iter().enumerate() {
            for component in 0..3 {
                coords[edge + 4][component] = 0.5 * (corners[a][component] + corners[b][component]);
            }
        }

        let err = element_conductivity(&coords, &IDENTITY).expect_err("inverted element");
        assert!(matches!(
            err,
            fema_fem::error::FemError::NegativeJacobian { elem: None, det } if det < 0.0
        ));
    }
}
