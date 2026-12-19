//! Convection face matrix and load — task M3-04.
//!
//! A convection boundary condition on a face group contributes
//!
//! ```text
//! q_out = h (T − T∞)
//! ```
//!
//! to the steady energy balance, i.e. the symmetric face matrix
//! `K_c = h ∫ N Nᵀ dA` enters the global conductance matrix and the load
//! vector `f_c = h T∞ ∫ N dA` enters the right-hand side, so that
//! `K·T = f` carries both terms with positive coefficients. With `T > T∞`
//! the term `K_c·T` exceeds `f_c`, cooling the surface — the sign convention
//! of contracts §11 (`q_out = h (T − T∞)`, positive = out of the body).
//!
//! The integrals run over each Tri6 face with the degree-4 `tri6` rule
//! (contracts §9.1), which is exact for the quadratic-shape-function product
//! on flat faces.

use fema_core::ids::Vec3;
use fema_fem::quadrature::tri6;
use fema_fem::tri6_point;
use nalgebra::SMatrix;

use crate::error::ThermalError;

/// Element-local convection contribution of one Tri6 face (contracts §11).
///
/// The DOFs are the 6 face nodes (thermal DOF = node, contracts §9.3); the
/// face-mass matrix must be assembled into the global sparsity pattern like an
/// element, so its node set has to be included in the pattern via the
/// `elem_dofs` callback.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ConvectionContrib {
    /// `K_c = h ∫ N Nᵀ dA` \[W/K\], symmetric.
    pub k_face: SMatrix<f64, 6, 6>,
    /// `f_c = h T∞ ∫ N dA` \[W\].
    pub f_face: [f64; 6],
}

/// Face "mass" integral `∫ coef · N Nᵀ dA` over a Tri6 face with the `tri6`
/// rule (contracts §11).
///
/// `coef` carries the per-area coefficient (e.g. the film coefficient `h`
/// \[W/(m²·K)\] for convection). This function does not validate `coef`;
/// BC-level validation lives in [`convection_face_checked`].
pub fn face_mass(coords: &[Vec3; 6], coef: f64) -> SMatrix<f64, 6, 6> {
    let rule = tri6();
    let mut k_face = SMatrix::zeros();

    for (point, &weight) in rule.points.iter().zip(&rule.weights) {
        let p = tri6_point(coords, *point);
        let scale = coef * weight * p.da;

        for (i, &n_i) in p.n.iter().enumerate() {
            for (j, &n_j) in p.n.iter().enumerate() {
                k_face[(i, j)] += scale * n_i * n_j;
            }
        }
    }

    k_face
}

/// Face load integral `∫ value · N dA` over a Tri6 face with the `tri6` rule
/// (contracts §11).
///
/// `value` is the per-area load density (e.g. `h·T∞` \[W/m²\] for convection).
pub fn face_load(coords: &[Vec3; 6], value: f64) -> [f64; 6] {
    let rule = tri6();
    let mut f_face = [0.0; 6];

    for (point, &weight) in rule.points.iter().zip(&rule.weights) {
        let p = tri6_point(coords, *point);
        let scale = value * weight * p.da;

        for (i, &n_i) in p.n.iter().enumerate() {
            f_face[i] += scale * n_i;
        }
    }

    f_face
}

/// Convection contribution of one Tri6 face for a validated film coefficient.
///
/// Rejects `h ≤ 0` (including NaN) with
/// [`ThermalError::InvalidBc`] naming the case-file group, then delegates to
/// [`convection_face`].
pub fn convection_face_checked(
    group: &str,
    coords: &[Vec3; 6],
    h: f64,
    t_amb: f64,
) -> Result<ConvectionContrib, ThermalError> {
    if h <= 0.0 || h.is_nan() {
        return Err(ThermalError::InvalidBc {
            group: group.to_string(),
            reason: "h must be positive".to_string(),
        });
    }
    Ok(convection_face(coords, h, t_amb))
}

/// Convection contribution of one Tri6 face for a film coefficient that the
/// caller has already validated positive.
///
/// `K_c = h ∫ N Nᵀ dA` (outflow stiffness) and `f_c = h·T∞·∫ N dA` (ambient
/// inflow). Debug builds assert `h > 0`; user-supplied `h` must go through
/// [`convection_face_checked`] instead.
pub fn convection_face(coords: &[Vec3; 6], h: f64, t_amb: f64) -> ConvectionContrib {
    debug_assert!(
        h > 0.0,
        "h must be positive; use convection_face_checked for user input"
    );

    ConvectionContrib {
        k_face: face_mass(coords, h),
        f_face: face_load(coords, h * t_amb),
    }
}

#[cfg(test)]
mod tests {
    use approx::assert_relative_eq;

    use super::*;

    /// Flat Tri6 with corners (0,0,0), (2,0,0), (0,1,0) and straight
    /// mid-side nodes: area A = 1 m² (same reference face as the fema-fem
    /// Tri6 shape tests).
    fn flat_face() -> [Vec3; 6] {
        let corners = [[0.0, 0.0, 0.0], [2.0, 0.0, 0.0], [0.0, 1.0, 0.0]];
        let natural = [
            [0.0, 0.0],
            [1.0, 0.0],
            [0.0, 1.0],
            [0.5, 0.0],
            [0.5, 0.5],
            [0.0, 0.5],
        ];
        let mut coords: [Vec3; 6] = [[0.0; 3]; 6];
        for (node, &[xi, eta]) in coords.iter_mut().zip(&natural) {
            // Barycentric (area) coordinates of the node; straight-sided
            // faces place every node at the isoparametric interpolation of
            // the corners.
            let l = [1.0 - xi - eta, xi, eta];
            for (component, position) in node.iter_mut().enumerate() {
                for (&weight, corner) in l.iter().zip(corners) {
                    *position += weight * corner[component];
                }
            }
        }
        coords
    }

    /// Curved Tri6 patch on a cylinder of radius 1: corners at polar angles
    /// `angles[i]` and heights `heights[i]`, mid-side nodes pushed radially
    /// outward onto the cylinder. Ordering counterclockwise in (θ, z) keeps
    /// the normal pointing outward.
    fn cylinder_face() -> [Vec3; 6] {
        let angles = [0.4, 1.2, 1.2];
        let heights = [0.0, 0.0, 0.4];
        let on_cylinder = |angle: f64, height: f64| [angle.cos(), angle.sin(), height];
        let mut coords: [Vec3; 6] = [[0.0; 3]; 6];
        for i in 0..3 {
            coords[i] = on_cylinder(angles[i], heights[i]);
        }
        // Mid-side nodes sit on the cylinder at the parameter-space edge
        // midpoints (the bulge that makes the map curved).
        let mid = |a: usize, b: usize| {
            on_cylinder(
                0.5 * (angles[a] + angles[b]),
                0.5 * (heights[a] + heights[b]),
            )
        };
        coords[3] = mid(0, 1);
        coords[4] = mid(1, 2);
        coords[5] = mid(2, 0);
        coords
    }

    /// Fine-grid midpoint approximation of the face area, computed
    /// independently of the `tri6` quadrature rule (but with the same surface
    /// map). The parametric triangle is split into n² equal sub-triangles
    /// (n(n−1) from the full squares below the diagonal, n half-squares along
    /// it), each sampled at its centroid. Midpoint integration is 2nd-order
    /// accurate: O((1/n)²), so n = 200 lands the relative error around
    /// 1e-4–1e-5 for this smooth patch.
    fn midpoint_area(coords: &[Vec3; 6], n: usize) -> f64 {
        let cell = 0.5 / (n * n) as f64; // each sub-triangle of the ref area 1/2
        // Centroids: lower sub-triangle of cell (i, j) is
        // (i/n, j/n)·((i+1)/n, j/n)·(i/n, (j+1)/n) → ((3i+1), (3j+1))/(3n);
        // upper → ((3i+2), (3j+2))/(3n).
        let centroid = |i: usize, j: usize| {
            tri6_point(
                coords,
                [i as f64 / (3.0 * n as f64), j as f64 / (3.0 * n as f64)],
            )
            .da
        };
        let mut area = 0.0;
        for i in 0..n {
            for j in 0..(n - i) {
                // Lower sub-triangle of the square cell (i, j); always fully
                // inside the domain.
                area += cell * centroid(3 * i + 1, 3 * j + 1);
                // Upper sub-triangle, absent only where the diagonal cuts
                // the cell in half (i + j = n − 1).
                if i + j < n - 1 {
                    area += cell * centroid(3 * i + 2, 3 * j + 2);
                }
            }
        }
        area
    }

    const H: f64 = 12.5; // W/(m²·K)
    const T_AMB: f64 = 293.15; // K

    #[test]
    fn face_mass_is_symmetric_and_exact_for_uniform_outflow() {
        let coords = flat_face();
        let k_face = face_mass(&coords, H);

        // K_c is a sum of symmetric outer products: symmetric to round-off
        // (per-entry the products are identical up to multiplication
        // associativity, i.e. ~1 ulp, hence 1e-14 absolute).
        for i in 0..6 {
            for j in 0..6 {
                assert_relative_eq!(k_face[(i, j)], k_face[(j, i)], epsilon = 1.0e-14);
            }
        }

        // Partition of unity ⇒ 1ᵀ K_c 1 = ∫ h (ΣN)² dA = h·A. The degree-4
        // rule integrates N Nᵀ (degree 4 in area coordinates) exactly on a
        // flat face, so only coefficient round-off remains (1e-12).
        let ones = SMatrix::<f64, 6, 1>::repeat(1.0);
        let total_outflow = (ones.transpose() * k_face * ones)[(0, 0)];
        assert_relative_eq!(total_outflow, H, epsilon = 1.0e-12);

        // Consistent (not lumped) row sums: K_c·1 = h ∫ N dA, i.e. exactly
        // h × the unit-value face load. Same exactness argument, 1e-12.
        let row_sums = k_face * ones;
        for (sum, load) in row_sums.iter().zip(face_load(&coords, 1.0)) {
            assert_relative_eq!(*sum, H * load, epsilon = 1.0e-12);
        }
    }

    #[test]
    fn face_load_integrates_the_constant_density_exactly() {
        let coords = flat_face();
        let f_face = face_load(&coords, H * T_AMB);

        // Σ f = value ∫ (ΣN) dA = value·A: constant integrand, exact up to
        // 6-term accumulation round-off (observed ~1e-15 relative, allowed
        // 1e-12 to stay far above ulp noise while catching real errors).
        let total: f64 = f_face.iter().sum();
        assert_relative_eq!(total, H * T_AMB, max_relative = 1.0e-12);

        // Corner shape functions integrate to zero on a straight-sided face:
        // ∫ L_i (2L_i − 1) dA = 0 (the fema-fem shape-integral identity).
        assert_relative_eq!(f_face[0], 0.0, epsilon = 1.0e-12);
        assert_relative_eq!(f_face[1], 0.0, epsilon = 1.0e-12);
        assert_relative_eq!(f_face[2], 0.0, epsilon = 1.0e-12);
        // Each mid-side node carries A/3 of the density; 1e-12 relative
        // covers the 6-term accumulation round-off.
        for &f in &f_face[3..] {
            assert_relative_eq!(f, H * T_AMB / 3.0, max_relative = 1.0e-12);
        }
    }

    #[test]
    fn convection_face_scales_the_face_integrals() {
        let coords = flat_face();
        let contrib = convection_face(&coords, H, T_AMB);

        // K_c = h ∫ N Nᵀ dA and f_c = h T∞ ∫ N dA: the convection wrapper is
        // exactly the pair of face integrals with coef = h and value = h·T∞.
        assert_eq!(contrib.k_face, face_mass(&coords, H));
        for (f, expected) in contrib.f_face.iter().zip(face_load(&coords, H * T_AMB)) {
            // Identical summation order ⇒ bit-for-bit equal.
            assert_eq!(*f, expected);
        }
    }

    #[test]
    fn steady_sign_check_hot_surface_loses_heat() {
        let coords = flat_face();
        let contrib = convection_face(&coords, H, T_AMB);

        // Uniform surface temperature above ambient: the net outflow
        // 1ᵀ(K_c T − f_c) must be positive so the solve cools the surface
        // (sign convention of contracts §11). Exact in f64 arithmetic up to
        // the quadrature round-off (1e-9 absolute on a O(1e3) sum).
        let t_surface = T_AMB + 100.0;
        let t_hot = SMatrix::<f64, 6, 1>::repeat(t_surface);
        let outflow: f64 = (contrib.k_face * t_hot)
            .iter()
            .zip(contrib.f_face)
            .map(|(k_t, f)| k_t - f)
            .sum();
        assert_relative_eq!(outflow, H * 100.0, epsilon = 1.0e-9);

        // And for T = T∞ everywhere the net outflow is exactly zero: an
        // ambient-temperature surface neither gains nor loses heat.
        let t_ambient = SMatrix::<f64, 6, 1>::repeat(T_AMB);
        let balanced: f64 = (contrib.k_face * t_ambient)
            .iter()
            .zip(contrib.f_face)
            .map(|(k_t, f)| k_t - f)
            .sum();
        assert_relative_eq!(balanced, 0.0, epsilon = 1.0e-9);
    }

    #[test]
    fn face_mass_follows_the_curved_geometry() {
        let coords = cylinder_face();
        let k_face = face_mass(&coords, 1.0);

        let quad_area: f64 = k_face.sum(); // Σ_ij K_ij = 1ᵀK1 for coef = 1
        let reference = midpoint_area(&coords, 200);

        // Two independent integrations of the same smooth map: the degree-4
        // rule is not polynomial-exact on the curved patch, so the agreement
        // bound is the midpoint scheme's O((1/200)²) truncation error.
        assert_relative_eq!(quad_area, reference, max_relative = 1.0e-3);
    }

    #[test]
    fn convection_face_checked_rejects_non_positive_h() {
        let coords = flat_face();

        for h in [0.0, -1.0, f64::NAN] {
            let err = convection_face_checked("hot_wall", &coords, h, T_AMB)
                .expect_err("h ≤ 0 / NaN must be rejected");
            // `ThermalError` currently has a single variant, so this pattern
            // is irrefutable; the `else` guard becomes live (and this stays
            // compiling) once later tasks add more variants.
            #[allow(irrefutable_let_patterns)]
            let ThermalError::InvalidBc { group, reason } = err else {
                panic!("expected ThermalError::InvalidBc, got {err:?}");
            };
            assert_eq!(group, "hot_wall");
            assert_eq!(reason, "h must be positive");
        }

        // A positive coefficient still succeeds and matches the plain wrapper.
        let checked =
            convection_face_checked("hot_wall", &coords, H, T_AMB).expect("h > 0 must be accepted");
        assert_eq!(checked, convection_face(&coords, H, T_AMB));
    }
}
