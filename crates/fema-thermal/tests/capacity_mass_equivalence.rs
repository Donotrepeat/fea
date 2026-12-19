//! Cross-crate equivalence: thermal capacity vs structural mass — task M3-02.
//!
//! Both element matrices integrate shape-function products over the same
//! Tet10 with the same degree-5 `tet14` rule (contracts §9.1, README
//! decision D3), so with ρ·c_p = ρ the consistent heat-capacity matrix must
//! reproduce every per-component block of the structural mass matrix:
//!
//! ```text
//! C_e[i, j] = M_e[3·i + c, 3·j + c]   for c ∈ {0, x; 1, y; 2, z}
//! ```
//!
//! (mass is node-major, `dof = 3·node + comp`, contracts §9.3; each
//! translation component carries its own ρ·∫N_iN_j dV block). The two
//! computations follow the identical arithmetic path (same rule, same
//! `tet10_point`, same product accumulation), so entries match to
//! bit-level round-off; the test allows 1e-12 relative — six orders above
//! the observed ~1e-15.

use approx::assert_relative_eq;
use fema_core::ids::Vec3;
use fema_structural::element_mass;
use fema_thermal::element_capacity;

/// Straight tetrahedron with corners (0,0,0), (2,0,0), (0,1,0), (0,0,3)
/// and mid-edge nodes at the corner averages (contracts §2.1 ordering).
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

/// ρ·c_p = ρ: every capacity entry equals the three per-component mass
/// blocks. Checked for the straight tet and for the reference tet; both
/// use the shared tet14 quadrature, so all 300 block comparisons must
/// agree to 1e-12 relative.
#[test]
fn capacity_equals_mass_blocks_when_rho_cp_equals_rho() {
    let rho_cp = 1234.5; // J/(m³·K) used as ρ [kg/m³] for the mass side too

    for coords in [fema_fem::shape::tet10::NODE_NATURAL, straight_tet()] {
        let ce = element_capacity(&coords, rho_cp).expect("valid element");
        let me = element_mass(&coords, rho_cp).expect("valid element");

        for i in 0..10 {
            for j in 0..10 {
                for c in 0..3 {
                    assert_relative_eq!(
                        ce[(i, j)],
                        me[(3 * i + c, 3 * j + c)],
                        max_relative = 1.0e-12
                    );
                }
            }
        }
    }
}
