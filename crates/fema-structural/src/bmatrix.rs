//! Tet10 strain-displacement (B) matrix — task M1-11 (contracts §10).
//!
//! [`b_matrix`] maps shape-function gradients `dN_i/d(x,y,z)` to the 6×30
//! strain-displacement matrix `ε = B · u_e`, where `u_e` holds the element
//! displacements in **node-major** dof order
//! `(u0x, u0y, u0z, u1x, …, u9z)` (structural dof = `3·node + comp`,
//! contracts §9.3). Voigt order is `[xx, yy, zz, xy, yz, xz]` with
//! **engineering** shear strains `γ = 2ε` (§10, README conventions).
//!
//! For node `i` with gradient `(a, b, c) = ∂N_i/∂(x, y, z)` its three
//! columns carry:
//!
//! ```text
//! εxx row: (a, 0, 0)   εyy row: (0, b, 0)   εzz row: (0, 0, c)
//! γxy row: (b, a, 0)   γyz row: (0, c, b)   γxz row: (c, 0, a)
//! ```

use nalgebra::SMatrix;

/// Tet10 strain-displacement matrix `B` (contracts §10).
///
/// Builds the 6×30 matrix from the physical shape-function gradients
/// `dndx[i] = ∂N_i/∂(x, y, z)` [1/m] as returned by
/// `fema_fem::tet10_point` ([`Tet10Point::dndx`](fema_fem::Tet10Point)).
/// Element dof order is node-major: columns `3i..3i+2` belong to node `i`
/// as `(u, v, w)`. Voigt rows `[εxx, εyy, εzz, γxy, γyz, γxz]` with
/// engineering shear strains; the result maps a displacement vector
/// [m] to strains [-].
///
/// Plain loops, no allocations beyond the fixed-size return value.
#[inline]
#[must_use]
pub fn b_matrix(dndx: &[[f64; 3]; 10]) -> SMatrix<f64, 6, 30> {
    let mut b = SMatrix::<f64, 6, 30>::zeros();
    for (i, grad) in dndx.iter().enumerate() {
        let [a, b_, c] = *grad;
        let col = 3 * i;
        // εxx = ∂u/∂x, εyy = ∂v/∂y, εzz = ∂w/∂z
        b[(0, col)] = a;
        b[(1, col + 1)] = b_;
        b[(2, col + 2)] = c;
        // γxy = ∂u/∂y + ∂v/∂x, γyz = ∂v/∂z + ∂w/∂y, γxz = ∂u/∂z + ∂w/∂x
        b[(3, col)] = b_;
        b[(3, col + 1)] = a;
        b[(4, col + 1)] = c;
        b[(4, col + 2)] = b_;
        b[(5, col)] = c;
        b[(5, col + 2)] = a;
    }
    b
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Voigt6;
    use approx::assert_relative_eq;
    use fema_core::ids::Vec3;
    use fema_fem::quadrature::tet4;
    use fema_fem::{tet10_point, tet10_volume};

    /// A straight-edged (affine) Tet10: corners of the reference tet scaled
    /// anisotropically, mid-edge nodes exactly at the midpoints of the
    /// straight edges. The isoparametric map is then linear in x, so the
    /// strain of a linear displacement field is exact everywhere.
    fn affine_tet() -> [Vec3; 10] {
        let corners = [
            [0.0, 0.0, 0.0],
            [2.0, 0.0, 0.0],
            [0.0, 1.5, 0.0],
            [0.0, 0.0, 1.0],
        ];
        let mut coords: [Vec3; 10] = [
            corners[0], corners[1], corners[2], corners[3], [0.0; 3], [0.0; 3], [0.0; 3], [0.0; 3],
            [0.0; 3], [0.0; 3],
        ];
        // Mid-edge layout of contracts §2.1: 4=(0,1) 5=(1,2) 6=(0,2) 7=(0,3) 8=(1,3) 9=(2,3).
        for (mid, (p, q)) in
            coords[4..]
                .iter_mut()
                .zip([(0, 1), (1, 2), (0, 2), (0, 3), (1, 3), (2, 3)])
        {
            let (a, b) = (corners[p], corners[q]);
            *mid = [
                0.5 * (a[0] + b[0]),
                0.5 * (a[1] + b[1]),
                0.5 * (a[2] + b[2]),
            ];
        }
        coords
    }

    /// Flattens nodal displacements `u_i = F · x_i` into the node-major
    /// 30-vector `u_e = [u0x, u0y, u0z, u1x, …]`.
    fn nodal_field(coords: &[Vec3; 10], f: &[[f64; 3]; 3]) -> [f64; 30] {
        let mut u = [0.0; 30];
        for (i, x) in coords.iter().enumerate() {
            for (comp, uc) in u[3 * i..3 * i + 3].iter_mut().enumerate() {
                *uc = f[comp][0] * x[0] + f[comp][1] * x[1] + f[comp][2] * x[2];
            }
        }
        u
    }

    /// All 4 Gauss points of the stiffness rule (tet4) evaluate the affine
    /// element without negative Jacobians.
    #[test]
    fn affine_tet_is_valid_at_all_gauss_points() {
        let coords = affine_tet();
        for xi in &tet4().points {
            let point = tet10_point(&coords, *xi).expect("affine tet is valid");
            assert!(point.det_j > 0.0);
        }
        // Sanity: the integrated volume matches the corner-tet volume
        // (|det(x1−x0, x2−x0, x3−x0)| / 6 = 2·1.5·1 / 6 = 0.5). Tolerance
        // 1e-12 relative — degree-5 rule is exact on this affine element.
        let volume = tet10_volume(&coords).expect("affine tet volume");
        assert_relative_eq!(volume, 0.5, max_relative = 1e-12);
    }

    /// For the linear displacement field u = A·x, B·u_e must reproduce
    /// ε = [A00, A11, A22, A01+A10, A12+A21, A02+A20] at every tet4 Gauss
    /// point (exact for an affine element). Tolerance 1e-12 absolute: strains
    /// are O(1e-3) and the computation is a handful of products of O(1)
    /// shape-gradient entries, so rounding stays far below 1e-15.
    #[test]
    fn linear_field_gives_constant_strain_at_every_gauss_point() {
        let a: [[f64; 3]; 3] = [
            [1.0e-3, 2.0e-3, 0.0],
            [0.0, -5.0e-4, 1.0e-3],
            [3.0e-4, 0.0, 2.0e-4],
        ];
        let expected: Voigt6 = [
            a[0][0],
            a[1][1],
            a[2][2],
            a[0][1] + a[1][0],
            a[1][2] + a[2][1],
            a[0][2] + a[2][0],
        ];
        let coords = affine_tet();
        let u_e = nodal_field(&coords, &a);
        for xi in &tet4().points {
            let point = tet10_point(&coords, *xi).expect("affine tet is valid");
            let b = b_matrix(&point.dndx);
            let eps_voigt = b * nalgebra::SVector::<f64, 30>::from(u_e);
            for (row, value) in eps_voigt.iter().enumerate() {
                assert_relative_eq!(*value, expected[row], epsilon = 1e-12);
            }
        }
    }

    /// A rigid rotation u = ω×x is strain-free; B must annihilate it at every
    /// Gauss point. Tolerance 1e-12 absolute on strains of O(1e-3) (ω = 1.2,
    /// element size O(1)), i.e. rounding is ~1e-16.
    #[test]
    fn rigid_rotation_gives_zero_strain() {
        let omega = [0.4, -0.7, 1.2];
        // u_i = ω × x_i, the skew matrix Ω_ij = −ε_ijk·ω_k.
        let rot: [[f64; 3]; 3] = [
            [0.0, -omega[2], omega[1]],
            [omega[2], 0.0, -omega[0]],
            [-omega[1], omega[0], 0.0],
        ];
        let coords = affine_tet();
        let u_e = nodal_field(&coords, &rot);
        for xi in &tet4().points {
            let point = tet10_point(&coords, *xi).expect("affine tet is valid");
            let b = b_matrix(&point.dndx);
            let eps_voigt = b * nalgebra::SVector::<f64, 30>::from(u_e);
            for value in eps_voigt.iter() {
                assert_relative_eq!(*value, 0.0, epsilon = 1e-12);
            }
        }
    }

    /// B's column blocks match the contract table entry by entry: for node i
    /// with gradient (a, b, c), columns 3i..3i+2 of rows 0..5 are exactly
    /// (a,0,0), (0,b,0), (0,0,c), (b,a,0), (0,c,b), (c,0,a).
    #[test]
    fn column_blocks_match_contract_table() {
        let dndx: [[f64; 3]; 10] =
            core::array::from_fn(|i| [(i as f64) + 1.0, (i as f64) + 2.0, (i as f64) + 3.0]);
        let b = b_matrix(&dndx);
        for (i, grad) in dndx.iter().enumerate() {
            let (a, b_, c) = (grad[0], grad[1], grad[2]);
            let col = 3 * i;
            assert_eq!(b[(0, col)], a);
            assert_eq!(b[(0, col + 1)], 0.0);
            assert_eq!(b[(0, col + 2)], 0.0);
            assert_eq!(b[(1, col)], 0.0);
            assert_eq!(b[(1, col + 1)], b_);
            assert_eq!(b[(1, col + 2)], 0.0);
            assert_eq!(b[(2, col)], 0.0);
            assert_eq!(b[(2, col + 1)], 0.0);
            assert_eq!(b[(2, col + 2)], c);
            assert_eq!(b[(3, col)], b_);
            assert_eq!(b[(3, col + 1)], a);
            assert_eq!(b[(3, col + 2)], 0.0);
            assert_eq!(b[(4, col)], 0.0);
            assert_eq!(b[(4, col + 1)], c);
            assert_eq!(b[(4, col + 2)], b_);
            assert_eq!(b[(5, col)], c);
            assert_eq!(b[(5, col + 1)], 0.0);
            assert_eq!(b[(5, col + 2)], a);
        }
    }

    /// Constant displacement (u = const) is strain-free: each B row must
    /// annihilate the all-ones dof vector, which is the shape-gradient
    /// partition of unity Σ_i ∂N_i/∂x_k = 0. Tolerance 1e-12 absolute —
    /// gradients of an O(1) element sum with cancellation rounding ~1e-16.
    #[test]
    fn constant_displacement_gives_zero_strain() {
        let coords = affine_tet();
        let ones = [1.0; 30];
        for xi in &tet4().points {
            let point = tet10_point(&coords, *xi).expect("affine tet is valid");
            let b = b_matrix(&point.dndx);
            let eps_voigt = b * nalgebra::SVector::<f64, 30>::from(ones);
            for value in eps_voigt.iter() {
                assert_relative_eq!(*value, 0.0, epsilon = 1e-12);
            }
        }
    }
}
