//! Tet10 isoparametric geometry (contracts §9.2, task M1-04).
//!
//! [`tet10_point`] evaluates the isoparametric map x = Σ N_i x_i of a
//! 10-node tetrahedron at a natural point (ξ, η, ζ), together with the
//! Jacobian J_ab = Σ_i x_{i,a} ∂N_i/∂ξ_b and the physical gradients
//! dN/dx = J⁻ᵀ dN/dξ. A non-positive Jacobian determinant means an
//! invalid (inverted or degenerate) element and yields
//! [`FemError::NegativeJacobian`]; the element index is left unset and
//! can be attached by the caller with [`FemError::at_elem`].

use fema_core::ids::Vec3;
use nalgebra::{Matrix3, Vector3};

use crate::error::FemError;
use crate::quadrature::tet14;
use crate::shape::tet10;

/// Isoparametric map of a Tet10 at one natural point (contracts §9.2).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Tet10Point {
    /// Shape functions N_i at the evaluation point.
    pub n: [f64; 10],
    /// Physical gradients dN_i/d(x,y,z) \[1/m\].
    pub dndx: [[f64; 3]; 10],
    /// det J of the isoparametric map; strictly positive (checked).
    pub det_j: f64,
    /// Physical position x = Σ N_i x_i \[m\].
    pub x: Vec3,
}

/// Assembles the Jacobian J_ab = Σ_i x_{i,a} ∂N_i/∂ξ_b (row `a` = physical
/// component, column `b` = natural direction) from the natural gradients.
fn jacobian(coords: &[Vec3; 10], dn_dxi: &[[f64; 3]; 10]) -> Matrix3<f64> {
    let mut j = Matrix3::zeros();
    for (i, &node) in coords.iter().enumerate() {
        for a in 0..3 {
            for b in 0..3 {
                j[(a, b)] += node[a] * dn_dxi[i][b];
            }
        }
    }
    j
}

/// Evaluates the Tet10 isoparametric map at a natural point (ξ, η, ζ).
///
/// x = Σ N_i x_i, J_ab = Σ_i x_{i,a} ∂N_i/∂ξ_b, dN/dx = J⁻ᵀ dN/dξ.
/// Returns `Err(NegativeJacobian { elem: None })` when det J ≤ 0 (or NaN);
/// attach the element index with [`FemError::at_elem`].
pub fn tet10_point(coords: &[Vec3; 10], xi: [f64; 3]) -> Result<Tet10Point, FemError> {
    let shapes = tet10::n(xi);
    let dn_dxi = tet10::dn(xi);

    let j = jacobian(coords, &dn_dxi);
    let det_j = j.determinant();
    if !det_j.is_finite() || det_j <= 0.0 {
        return Err(FemError::NegativeJacobian {
            elem: None,
            det: det_j,
        });
    }

    // dN/dξ = Jᵀ dN/dx, so dN/dx = J⁻ᵀ dN/dξ. det J > 0 guarantees
    // invertibility, so `try_inverse` cannot fail here.
    let j_inv_t = j
        .try_inverse()
        .expect("positive determinant implies invertibility")
        .transpose();

    let mut dndx = [[0.0; 3]; 10];
    for (i, &grad_xi) in dn_dxi.iter().enumerate() {
        let grad_x = j_inv_t * Vector3::new(grad_xi[0], grad_xi[1], grad_xi[2]);
        dndx[i] = [grad_x[0], grad_x[1], grad_x[2]];
    }

    let mut x = [0.0; 3];
    for (i, &node) in coords.iter().enumerate() {
        for k in 0..3 {
            x[k] += shapes[i] * node[k];
        }
    }

    Ok(Tet10Point {
        n: shapes,
        dndx,
        det_j,
        x,
    })
}

/// Integrates the element volume V = Σ_q w_q det J_q with the degree-5
/// `tet14` rule (mass / capacity rule, contracts §9.1, README decision D3).
///
/// Returns `Err(NegativeJacobian { elem: None })` if any quadrature point
/// sees det J ≤ 0 (or NaN); attach the element index with
/// [`FemError::at_elem`].
pub fn tet10_volume(coords: &[Vec3; 10]) -> Result<f64, FemError> {
    let rule = tet14();
    let mut volume = 0.0;
    for (xi, &w) in rule.points.iter().zip(&rule.weights) {
        let det_j = jacobian(coords, &tet10::dn(*xi)).determinant();
        if !det_j.is_finite() || det_j <= 0.0 {
            return Err(FemError::NegativeJacobian {
                elem: None,
                det: det_j,
            });
        }
        // w already includes the reference measure 1/6 (contracts §9.1).
        volume += w * det_j;
    }
    Ok(volume)
}

/// Gathers the element nodal coordinates `mesh_nodes[conn[i]]` for `i < N`.
pub fn gather<const N: usize>(mesh_nodes: &[Vec3], conn: &[u32; N]) -> [Vec3; N] {
    conn.map(|node| mesh_nodes[node as usize])
}

#[cfg(test)]
mod tests {
    use approx::assert_relative_eq;

    use super::*;
    use crate::quadrature::tet4;
    use crate::shape::tet10::NODE_NATURAL;

    /// Element nodes: the four corners, then the six mid-edge nodes as
    /// straight averages of the corners (contracts §2.1 ordering: mids of
    /// edges (0,1), (1,2), (0,2), (0,3), (1,3), (2,3)).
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

    #[test]
    fn reference_tet_has_unit_jacobian_and_reference_volume() {
        let coords = NODE_NATURAL;

        let point = tet10_point(&coords, [0.25, 0.25, 0.25]).expect("valid element");
        // The identity map makes J the unit matrix up to summation round-off.
        assert_relative_eq!(point.det_j, 1.0, epsilon = 1.0e-14);

        let volume = tet10_volume(&coords).expect("valid element");
        // Σ w over the tet14 rule is exactly 1/6 and det J = 1, so the
        // result matches to summation round-off only.
        assert_relative_eq!(volume, 1.0 / 6.0, epsilon = 1.0e-14);
    }

    #[test]
    fn affine_tet_volume_and_linear_field_gradient() {
        // Affine map of the reference tetrahedron: J = A, det J = 24.
        let coords = straight_tet([
            [0.0, 0.0, 0.0],
            [2.0, 0.0, 0.0],
            [0.0, 3.0, 0.0],
            [0.0, 0.0, 4.0],
        ]);

        // Volume = |det A| / 6 = 4; tet14 integrates the constant det J
        // exactly, leaving only summation round-off.
        let volume = tet10_volume(&coords).expect("valid element");
        assert_relative_eq!(volume, 4.0, epsilon = 1.0e-12);

        // Quadratic shape functions reproduce linear fields exactly on an
        // affine element, so Σ f(x_i) dN/dx_i = ∇f at every Gauss point
        // (tolerance 1e-12: only f64 summation round-off is involved).
        let field_at_nodes: [f64; 10] = coords
            .iter()
            .map(|&x| 3.0 * x[0] - x[1] + 2.0 * x[2])
            .collect::<Vec<_>>()
            .try_into()
            .unwrap();
        let gradient = [3.0, -1.0, 2.0];

        for xi in &tet14().points {
            let point = tet10_point(&coords, *xi).expect("valid element");
            for k in 0..3 {
                let component: f64 = point
                    .dndx
                    .iter()
                    .zip(field_at_nodes)
                    .map(|(&dndx_i, f_i)| f_i * dndx_i[k])
                    .sum();
                assert_relative_eq!(component, gradient[k], epsilon = 1.0e-12);
            }
        }
    }

    #[test]
    fn flipped_tet_reports_negative_jacobian() {
        // Corners 1 and 2 swapped (straight mids) invert the element:
        // det J = −24 at every point.
        let coords = straight_tet([
            [0.0, 0.0, 0.0],
            [0.0, 3.0, 0.0],
            [2.0, 0.0, 0.0],
            [0.0, 0.0, 4.0],
        ]);

        let point_err = tet10_point(&coords, [0.25, 0.25, 0.25]).unwrap_err();
        assert!(
            matches!(point_err, FemError::NegativeJacobian { elem: None, det }
                if det < -23.0 && det > -25.0)
        );

        let volume_err = tet10_volume(&coords).unwrap_err();
        assert!(matches!(volume_err, FemError::NegativeJacobian { elem: None, det } if det < 0.0));

        // The caller can attach the element index after the fact.
        let with_elem = point_err.at_elem(7);
        assert!(matches!(
            with_elem,
            FemError::NegativeJacobian { elem: Some(7), .. }
        ));
    }

    #[test]
    fn curved_tet_keeps_positive_jacobian_but_changes_volume() {
        // Reference tet with mid-edge node 4 (edge 0–1) pulled by −0.1 in y:
        // det J = 1 + 0.4ξ > 0 everywhere and V = 1/6 + 1/60.
        let mut coords = NODE_NATURAL;
        coords[4] = [0.5, -0.1, 0.0];

        // det J > 0 at every tet4 (degree-2) quadrature point.
        for xi in &tet4().points {
            let point = tet10_point(&coords, *xi).expect("valid element");
            assert!(point.det_j > 0.0);
        }

        // The curved isoparametric volume leaves 1/6 by exactly 1/60; tet14
        // integrates the linear det J exactly, leaving summation round-off.
        let volume = tet10_volume(&coords).expect("valid element");
        assert_relative_eq!(volume, 1.0 / 6.0 + 1.0 / 60.0, epsilon = 1.0e-14);
    }

    #[test]
    fn gather_picks_element_nodes_in_connectivity_order() {
        let mesh_nodes: [Vec3; 4] = [
            [10.0, 0.0, 0.0],
            [0.0, 20.0, 0.0],
            [0.0, 0.0, 30.0],
            [1.0, 2.0, 3.0],
        ];
        let conn = [3, 0, 2, 1];
        assert_eq!(
            gather(&mesh_nodes, &conn),
            [mesh_nodes[3], mesh_nodes[0], mesh_nodes[2], mesh_nodes[1]]
        );
    }
}
