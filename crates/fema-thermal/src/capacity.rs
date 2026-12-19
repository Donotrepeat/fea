//! Thermal capacity element matrix — task M3-02 (contracts §11).
//!
//! The consistent heat-capacity matrix of a Tet10 is
//!
//! ```text
//! C_e = ∫ ρ·c_p · NᵀN dV
//! ```
//!
//! where `NᵀN` is the 10×10 matrix of shape-function products and the
//! coefficient `ρ·c_p` [J/(m³·K)] is the volumetric heat capacity. The
//! contract deliberately passes the *product* `rho_cp` — resolving density
//! AND specific heat per element (and raising
//! `ThermalError::MissingProperty { material, property: "density" | "cp" }`
//! when either is missing) is the caller's job (assembly, task M3-07,
//! `ElementMaterials`), not this function's.
//!
//! The volume integral uses the degree-5 `tet14` rule (contracts §9.1,
//! README decision D3: the mass/capacity rule — the 4-point stiffness rule
//! would leave the 10×10 consistent matrix rank-deficient, which breaks
//! M-orthogonal Lanczos), evaluated through [`tet10_point`], which also
//! rejects non-positive Jacobians.

use fema_core::ids::Vec3;
use fema_fem::error::FemError;
use fema_fem::quadrature::tet14;
use fema_fem::tet10_point;
use nalgebra::SMatrix;

/// Tet10 element heat-capacity matrix `C_e = ∫ ρ·c_p · NᵀN dV` (contracts §11).
///
/// `coords` are the 10 nodal positions in internal (VTK/CalculiX) ordering
/// (contracts §2.1); `rho_cp` is the volumetric heat capacity
/// ρ·c_p [J/(m³·K)] — the *product*; the caller resolves ρ [kg/m³] and
/// c_p [J/(kg·K)] per element from `ElementMaterials` and raises
/// `ThermalError::MissingProperty` for a missing `"density"` or `"cp"`
/// (task M3-07). Integrated with the degree-5 `tet14` mass/capacity rule
/// (contracts §9.1, README decision D3).
///
/// The DOFs are the 10 nodes (thermal DOF = node, contracts §9.3). The
/// result is symmetric positive definite.
///
/// # Errors
/// [`FemError::InvalidInput`] when `rho_cp` is not positive and finite — a
/// non-physical heat capacity would silently poison the assembled matrix
/// (same taxonomy as `fema_structural::element_mass` for a bad density).
/// [`FemError::NegativeJacobian`] when any quadrature point sees det J ≤ 0
/// (inverted or degenerate element); the element index is left unset and
/// can be attached with `FemError::at_elem`.
pub fn element_capacity(
    coords: &[Vec3; 10],
    rho_cp: f64,
) -> Result<SMatrix<f64, 10, 10>, FemError> {
    if !rho_cp.is_finite() || rho_cp <= 0.0 {
        return Err(FemError::InvalidInput(format!(
            "volumetric heat capacity rho_cp must be positive and finite, got {rho_cp}"
        )));
    }

    let rule = tet14();
    let mut ce = SMatrix::<f64, 10, 10>::zeros();
    let mut quad_volume = 0.0; // Σ w_q · det J_q, for the development check below

    for (xi, &weight) in rule.points.iter().zip(&rule.weights) {
        let point = tet10_point(coords, *xi)?;
        let scale = rho_cp * weight * point.det_j;
        quad_volume += weight * point.det_j;

        for i in 0..10 {
            for j in 0..10 {
                ce[(i, j)] += scale * point.n[i] * point.n[j];
            }
        }
    }

    // Partition of unity: Σ_i N_i(ξ) = 1 pointwise, so 1ᵀ C_e 1 must equal
    // ρ·c_p · V_quad exactly in exact arithmetic — the constant-temperature
    // vector T = (1,…,1) stores ρ·c_p·V of heat. Development assertion
    // only: the residual is f64 summation round-off, far below 1e-9 × the
    // matrix scale (observed ~1e-15).
    let total = rho_cp * quad_volume;
    let ct_ct: f64 = (0..10)
        .map(|i| (0..10).map(|j| ce[(i, j)]).sum::<f64>())
        .sum();
    debug_assert!(
        (ct_ct - total).abs() <= total.abs() * 1.0e-9,
        "C_e does not conserve a constant temperature field: 1ᵀC1 = {ct_ct} vs ρ·c_p·V = {total}"
    );

    Ok(ce)
}

#[cfg(test)]
mod tests {
    use approx::assert_relative_eq;

    use super::*;
    use fema_fem::tet10_volume;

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

    /// A monomial of the barycentric coordinates: coefficient times
    /// L0^e[0]·L1^e[1]·L2^e[2]·L3^e[3] on the reference tetrahedron.
    type Mono = ([usize; 4], f64);

    /// The ten quadratic shape functions as barycentric monomial lists
    /// (contracts §2.1: corners N_i = L_i(2L_i − 1); mid-edge node of the
    /// edge (a,b) is 4·L_a·L_b, with mids 4–9 on edges (0,1), (1,2),
    /// (0,2), (0,3), (1,3), (2,3)).
    fn shape_monomials() -> [Vec<Mono>; 10] {
        let corner = |i: usize| {
            let mut e2 = [0usize; 4];
            let mut e1 = [0usize; 4];
            e2[i] = 2;
            e1[i] = 1;
            vec![(e2, 2.0), (e1, -1.0)]
        };
        let mid = |a: usize, b: usize| {
            let mut e = [0usize; 4];
            e[a] = 1;
            e[b] = 1;
            vec![(e, 4.0)]
        };
        [
            corner(0),
            corner(1),
            corner(2),
            corner(3),
            mid(0, 1),
            mid(1, 2),
            mid(0, 2),
            mid(0, 3),
            mid(1, 3),
            mid(2, 3),
        ]
    }

    /// Factorial for the exponents occurring here (≤ 4) and the moment
    /// denominator (≤ 7).
    fn fact(n: usize) -> f64 {
        // Empty product = 1 for n = 0.
        (1..=n).map(|k| k as f64).product::<f64>()
    }

    /// Exact barycentric moment over a physical straight tet of volume
    /// `v`: ∫ L0^a L1^b L2^c L3^d dV = 6·v · a!b!c!d! / (a+b+c+d+3)!
    /// (standard simplex moment formula ∫ = v·3!·Πe!/(Σe+3)!; on the
    /// reference tet v = 1/6 and the 3! = 6 cancels it, giving
    /// ∫ = Πe!/(Σe+3)! there).
    fn moment(e: [usize; 4], v: f64) -> f64 {
        let numerator: f64 = e.iter().map(|&k| fact(k)).product();
        6.0 * v * numerator / fact(e.iter().sum::<usize>() + 3)
    }

    /// Independent closed-form reference: C[i][j] = ρ·c_p · ∫ N_i N_j dV
    /// with both shape functions expanded into barycentric monomials and
    /// every product integrated with the exact moment formula. No
    /// quadrature is involved, so this validates that the degree-5 `tet14`
    /// rule integrates the degree-4 integrand N_i N_j exactly.
    fn element_capacity_exact(coords: &[Vec3; 10], rho_cp: f64) -> SMatrix<f64, 10, 10> {
        let volume = tet10_volume(coords).expect("valid element");
        let shapes = shape_monomials();

        let mut ce = SMatrix::zeros();
        for i in 0..10 {
            for j in 0..10 {
                let mut acc = 0.0;
                for (e_i, c_i) in &shapes[i] {
                    for (e_j, c_j) in &shapes[j] {
                        let e = [
                            e_i[0] + e_j[0],
                            e_i[1] + e_j[1],
                            e_i[2] + e_j[2],
                            e_i[3] + e_j[3],
                        ];
                        acc += c_i * c_j * moment(e, volume);
                    }
                }
                ce[(i, j)] = rho_cp * acc;
            }
        }
        ce
    }

    /// Reference tet (V = 1/6), ρ·c_p = 1: every entry must match the
    /// closed-form barycentric-moment matrix. Both are exact for the
    /// straight element, so they agree to summation round-off; the 1e-12
    /// relative tolerance from the task stays many orders above the
    /// observed ~1e-15.
    #[test]
    fn reference_tet_matches_closed_form_barycentric_moments() {
        let ce =
            element_capacity(&fema_fem::shape::tet10::NODE_NATURAL, 1.0).expect("valid element");
        let reference = element_capacity_exact(&fema_fem::shape::tet10::NODE_NATURAL, 1.0);

        for i in 0..10 {
            for j in 0..10 {
                assert_relative_eq!(ce[(i, j)], reference[(i, j)], max_relative = 1.0e-12);
            }
        }
    }

    /// Constant-temperature vector T = (1,…,1): Tᵀ C T must equal
    /// ρ·c_p·V exactly to summation round-off (1e-12 relative), because
    /// Σ N_i = 1 pointwise and the tet14 rule integrates det J exactly.
    /// V = 1 for the straight tet is the analytic value, independent of
    /// any quadrature.
    #[test]
    fn straight_tet_constant_temperature_field_stores_rho_cp_times_volume() {
        let coords = straight_tet();
        for rho_cp in [1.0, 2.5, 1.0e4] {
            let ce = element_capacity(&coords, rho_cp).expect("valid element");
            let t_ct: f64 = (0..10)
                .map(|i| (0..10).map(|j| ce[(i, j)]).sum::<f64>())
                .sum();
            assert_relative_eq!(t_ct, rho_cp * 1.0, max_relative = 1.0e-12);
        }
    }

    /// The same constant-temperature identity on a curved element (mid-edge
    /// node 4 pulled by −0.1 in y): V from the shared `tet10_volume`
    /// (degree-5 quadrature) must match Tᵀ C T to 1e-12 relative — both use
    /// the tet14 rule and Σ N_i = 1 pointwise.
    #[test]
    fn curved_tet_constant_temperature_field_stores_rho_cp_times_quadrature_volume() {
        let mut coords = fema_fem::shape::tet10::NODE_NATURAL;
        coords[4] = [0.5, -0.1, 0.0];
        let rho_cp = 3.7; // J/(m³·K)

        let ce = element_capacity(&coords, rho_cp).expect("valid element");
        let volume = tet10_volume(&coords).expect("valid element");
        let t_ct: f64 = (0..10)
            .map(|i| (0..10).map(|j| ce[(i, j)]).sum::<f64>())
            .sum();
        assert_relative_eq!(t_ct, rho_cp * volume, max_relative = 1.0e-12);
    }

    /// C_e is symmetric: the product integrand N_i N_j pairs up under
    /// (i, j) ↔ (j, i), leaving only summation-order round-off (~1e-15
    /// relative, allowed 1e-14).
    #[test]
    fn element_capacity_is_symmetric() {
        let ce = element_capacity(&straight_tet(), 1.0).expect("valid element");
        for i in 0..10 {
            for j in 0..10 {
                assert_relative_eq!(ce[(i, j)], ce[(j, i)], epsilon = 1.0e-14);
            }
        }
    }

    /// C_e is positive definite: a Cholesky factorization exists for both
    /// the straight reference tet and the curved element — the tet14 rule
    /// has enough points for the full-rank consistent matrix (README
    /// decision D3), unlike the 4-point stiffness rule.
    #[test]
    fn element_capacity_is_positive_definite() {
        for coords in [fema_fem::shape::tet10::NODE_NATURAL, straight_tet()] {
            let ce = element_capacity(&coords, 1.0).expect("valid element");
            let cholesky = ce.cholesky().expect("C_e must be positive definite");
            let reconstructed = cholesky.l() * cholesky.l().transpose();
            for i in 0..10 {
                for j in 0..10 {
                    assert_relative_eq!(ce[(i, j)], reconstructed[(i, j)], epsilon = 1.0e-13);
                }
            }
        }
    }

    /// The coefficient enters linearly: C(ρ·c_p = 2.5) = 2.5·C(1). The
    /// scaling happens inside the quadrature accumulation, so the entries
    /// agree to round-off only (1e-13 relative).
    #[test]
    fn capacity_scales_linearly_with_rho_cp() {
        let base = element_capacity(&straight_tet(), 1.0).expect("valid element");
        let scaled = element_capacity(&straight_tet(), 2.5).expect("valid element");
        for i in 0..10 {
            for j in 0..10 {
                assert_relative_eq!(scaled[(i, j)], 2.5 * base[(i, j)], max_relative = 1.0e-13);
            }
        }
    }

    /// A non-physical ρ·c_p (zero, negative, NaN, +∞) is rejected with the
    /// documented free-form `FemError` message instead of silently
    /// poisoning the matrix.
    #[test]
    fn non_physical_rho_cp_is_rejected() {
        let coords = fema_fem::shape::tet10::NODE_NATURAL;
        for rho_cp in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            let err = element_capacity(&coords, rho_cp).expect_err("invalid rho_cp");
            assert!(
                matches!(err, FemError::InvalidInput(_)),
                "bad rho_cp must use InvalidInput (same taxonomy as element_mass), got {err:?}"
            );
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

        let err = element_capacity(&coords, 1.0).expect_err("inverted element");
        assert!(matches!(
            err,
            FemError::NegativeJacobian { elem: None, det } if det < 0.0
        ));
    }
}
