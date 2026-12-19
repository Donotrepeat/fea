//! Radiation-to-ambient face residual and Newton tangent — task M3-05.
//!
//! A radiation boundary condition on a face group contributes the nonlinear
//! outflow
//!
//! ```text
//! q_out = ε·σ·(T⁴ − T_amb⁴)
//! ```
//!
//! (contracts §11: positive = leaving the body). Unlike convection this term
//! cannot be split into a constant matrix and load: the steady solver (M3-06)
//! treats it as a residual `r(T)` with Newton tangent
//!
//! ```text
//! r_i    = ∫ N_i · ε·σ·(T⁴ − T_amb⁴) dA
//! J_ij   = ∫ N_i · ε·σ·4·T³ · N_j dA
//! ```
//!
//! where `T(ξ) = Σ N_j t_j` varies over the face through the Tri6 shape
//! functions. The linearization is exact because T⁴ *is* the model, so Newton
//! converges quadratically.
//!
//! The integrals run over each Tri6 face with the degree-4 `tri6` rule
//! (contracts §9.1) — the same rule and surface map as [`crate::convection`].
//! Absolute temperatures are required: T ≤ 0 K (or a non-finite temperature)
//! is physical nonsense under T⁴ and is rejected by [`radiation_face_checked`]
//! with [`ThermalError::NegativeTemperature`].

use fema_core::constants::STEFAN_BOLTZMANN;
use fema_core::ids::Vec3;
use fema_fem::quadrature::tri6;
use fema_fem::tri6_point;
use nalgebra::SMatrix;

use crate::error::ThermalError;

/// Element-local radiation contribution of one Tri6 face (contracts §11),
/// returned as `(residual, tangent)`.
///
/// The residual is the outflow `r_i = ∫ N_i·ε·σ·(T⁴ − T_amb⁴) dA` \[W\]: the
/// solver (M3-06) **subtracts** it from the load side when forming
/// `R(T) = K·T + C_terms − f`. The tangent is
/// `J_ij = ∫ N_i·ε·σ·4·T³·N_j dA` \[W/K\]. The DOFs are the 6 face nodes
/// (thermal DOF = node, contracts §9.3).
pub fn radiation_face(
    coords: &[Vec3; 6],
    t_nodes: &[f64; 6],
    eps: f64,
    t_amb: f64,
) -> ([f64; 6], SMatrix<f64, 6, 6>) {
    debug_assert!(
        eps.is_finite() && (0.0..=1.0).contains(&eps),
        "eps must be in [0, 1]; use radiation_face_checked for user input"
    );
    debug_assert!(
        t_nodes.iter().all(|&t| t.is_finite() && t > 0.0),
        "temperatures must be positive (absolute); use radiation_face_checked \
         for user input"
    );

    let rule = tri6();
    let mut r_face = [0.0; 6];
    let mut j_face = SMatrix::zeros();

    for (point, &weight) in rule.points.iter().zip(&rule.weights) {
        let p = tri6_point(coords, *point);

        // Interpolated surface temperature at the quadrature point. With all
        // nodal temperatures positive this is positive too: the barycentric
        // shape functions are non-negative inside the face.
        let mut t = 0.0;
        for (&n_j, &t_j) in p.n.iter().zip(t_nodes) {
            t += n_j * t_j;
        }

        let scale = STEFAN_BOLTZMANN * eps * weight * p.da;
        let q = scale * (t.powi(4) - t_amb.powi(4)); // outflow density [W/m²]
        let dq = scale * 4.0 * t.powi(3); // d(q)/dT [W/(m²·K)]

        for (i, &n_i) in p.n.iter().enumerate() {
            r_face[i] += q * n_i;
            for (j, &n_j) in p.n.iter().enumerate() {
                j_face[(i, j)] += dq * n_i * n_j;
            }
        }
    }

    (r_face, j_face)
}

/// Linearized radiation element load `J·T − r(T)` for the Newton/tangent
/// assembly of a radiation face (contracts §11, task M3-06).
///
/// Both the steady Newton loop and the transient θ-step residual assemble the
/// radiation tangent `J(T)` as the element "stiffness" and
/// `J(T)·T − r(T)` as the element "load"; the effective residual then reads
/// `J·T − (J·T − r) = r(T)`. Keeping the linearization in one helper ensures
/// every caller uses the exact same algebraic form.
pub(crate) fn linearized_radiation_load(
    t_nodes: &[f64; 6],
    r_face: &[f64; 6],
    j_face: &SMatrix<f64, 6, 6>,
) -> [f64; 6] {
    let mut fe = [0.0; 6];
    for (i, slot) in fe.iter_mut().enumerate() {
        let mut j_t = 0.0;
        for (j, &t_j) in t_nodes.iter().enumerate() {
            j_t += j_face[(i, j)] * t_j;
        }
        *slot = j_t - r_face[i];
    }
    fe
}

/// Radiation contribution of one Tri6 face for user-supplied inputs.
///
/// Rejects an emissivity outside `[0, 1]` (including NaN) with
/// [`ThermalError::InvalidBc`] naming the case-file group, and any nodal
/// temperature ≤ 0 K or non-finite with [`ThermalError::NegativeTemperature`]
/// (`node` is the local face-node index 0–5), then delegates to
/// [`radiation_face`].
pub fn radiation_face_checked(
    group: &str,
    coords: &[Vec3; 6],
    t_nodes: &[f64; 6],
    eps: f64,
    t_amb: f64,
) -> Result<([f64; 6], SMatrix<f64, 6, 6>), ThermalError> {
    if !eps.is_finite() || !(0.0..=1.0).contains(&eps) {
        return Err(ThermalError::InvalidBc {
            group: group.to_string(),
            reason: "emissivity must be in [0, 1]".to_string(),
        });
    }
    for (node, &t) in t_nodes.iter().enumerate() {
        if !t.is_finite() || t <= 0.0 {
            return Err(ThermalError::NegativeTemperature {
                node: node as u32,
                value: t,
            });
        }
    }
    Ok(radiation_face(coords, t_nodes, eps, t_amb))
}

#[cfg(test)]
mod tests {
    use approx::assert_relative_eq;

    use super::*;

    /// Emissivity of the test surface.
    const EPS: f64 = 0.85;
    /// Ambient temperature [K].
    const T_AMB: f64 = 293.15;
    /// Hot surface temperature [K].
    const T_HOT: f64 = 350.0;

    /// Flat Tri6 with corners (0,0,0), (2,0,0), (0,1,0) and straight
    /// mid-side nodes: area A = 1 m² (same reference face as the convection
    /// tests).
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

    /// Curved Tri6 patch on a cylinder of radius 1 (same face as the
    /// convection tests): corners at polar angles `angles[i]` and heights
    /// `heights[i]`, mid-side nodes pushed radially outward onto the
    /// cylinder. Ordering counterclockwise in (θ, z) keeps the normal
    /// pointing outward.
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

    /// Nonuniform nodal temperatures on the face (a plausible hot-to-cold
    /// gradient across the surface).
    fn graded_temperatures() -> [f64; 6] {
        [320.0, 340.0, 360.0, 330.0, 350.0, 340.0]
    }

    /// Face area via the already-tested face integrals: ∫ 1 · (ΣN) dA = A.
    fn face_area(coords: &[Vec3; 6]) -> f64 {
        crate::face_load(coords, 1.0).iter().sum()
    }

    /// Central finite-difference check of one tangent column: perturb nodal
    /// temperature `k` by ±δ and compare (r(T+δ) − r(T−δ))/(2δ) against the
    /// analytic J column k.
    fn finite_difference_column(
        coords: &[Vec3; 6],
        t_nodes: &[f64; 6],
        eps: f64,
        t_amb: f64,
        k: usize,
        delta: f64,
    ) -> [f64; 6] {
        let mut t_plus = *t_nodes;
        let mut t_minus = *t_nodes;
        t_plus[k] += delta;
        t_minus[k] -= delta;
        let (r_plus, _) = radiation_face(coords, &t_plus, eps, t_amb);
        let (r_minus, _) = radiation_face(coords, &t_minus, eps, t_amb);
        let mut column = [0.0; 6];
        for (entry, (&up, &um)) in column.iter_mut().zip(r_plus.iter().zip(r_minus.iter())) {
            *entry = (up - um) / (2.0 * delta);
        }
        column
    }

    #[test]
    fn uniform_temperature_reproduces_the_closed_form_integrals() {
        let coords = flat_face();
        let area = face_area(&coords);
        assert_relative_eq!(area, 1.0, epsilon = 1.0e-12);

        let t_nodes = [T_HOT; 6];
        let (r_face, j_face) = radiation_face(&coords, &t_nodes, EPS, T_AMB);

        // Uniform T makes the integrand constant, so the degree-4 rule is
        // exact: Σ r_i = εσ(T⁴ − T_amb⁴)·A up to 6-term accumulation
        // round-off (1e-12 relative).
        let total_outflow: f64 = r_face.iter().sum();
        let q_out = STEFAN_BOLTZMANN * EPS * (T_HOT.powi(4) - T_AMB.powi(4));
        assert_relative_eq!(total_outflow, q_out * area, max_relative = 1.0e-12);

        // Outflow sign convention (contracts §11): a surface hotter than the
        // ambient must lose heat, i.e. the total residual is positive.
        assert!(total_outflow > 0.0);

        // J is a sum of symmetric outer products: symmetric to round-off
        // (per-entry identical up to multiplication associativity, ~1 ulp,
        // hence 1e-14 absolute on O(εσT³) ≈ O(10) entries).
        for i in 0..6 {
            for j in 0..6 {
                assert_relative_eq!(j_face[(i, j)], j_face[(j, i)], epsilon = 1.0e-14);
            }
        }

        // Consistency: with uniform T the tangent is 4εσT³·(face mass), so
        // J·1 = 4εσT³·∫ N_i dA — exactly 4εσT³ × the unit face load. Same
        // exactness argument as the residual. Corner rows of the load are
        // identically zero on a straight face (∫ N_corner dA = 0), so the
        // comparison there is round-off vs round-off: an absolute epsilon
        // of 1e-12 covers it while staying ~3 orders below the O(1) mid-side
        // entries; large entries are checked relatively at 1e-12.
        let ones = SMatrix::<f64, 6, 1>::repeat(1.0);
        let row_sums = j_face * ones;
        for (sum, load) in row_sums.iter().zip(crate::face_load(&coords, 1.0)) {
            assert_relative_eq!(
                *sum,
                4.0 * STEFAN_BOLTZMANN * EPS * T_HOT.powi(3) * load,
                epsilon = 1.0e-12,
                max_relative = 1.0e-12
            );
        }

        // And summing all entries (1ᵀJ1) gives 4εσT³·A exactly.
        let total: f64 = j_face.sum();
        assert_relative_eq!(
            total,
            4.0 * STEFAN_BOLTZMANN * EPS * T_HOT.powi(3) * area,
            max_relative = 1.0e-12
        );
    }

    #[test]
    fn ambient_temperature_face_has_zero_residual() {
        let coords = flat_face();
        let t_nodes = [T_AMB; 6];
        let (r_face, _) = radiation_face(&coords, &t_nodes, EPS, T_AMB);

        // T = T_amb everywhere ⇒ T⁴ − T_amb⁴ = 0 exactly in f64, so the
        // residual vanishes bit-for-bit; the task bound 1e-12·εσT⁴ (~1e-4 W
        // here) stays far above that while catching sign or factor errors.
        let bound = 1.0e-12 * STEFAN_BOLTZMANN * EPS * T_AMB.powi(4);
        for &r in &r_face {
            assert_relative_eq!(r, 0.0, epsilon = bound);
        }
    }

    #[test]
    fn tangent_matches_the_finite_difference() {
        let delta = 1.0e-6; // K perturbation

        // Central differences of the discretized residual against the
        // analytic tangent. The linearization of T⁴ is exact, so the only
        // discrepancies are the O(δ²) truncation of the central difference
        // and round-off in the ±δ subtraction; the task allows 1e-4 relative
        // (observed agreement is far tighter). `epsilon` (1e-4 × the largest
        // tangent entry) keeps near-zero entries of the column from failing
        // a pure relative comparison.
        for (name, coords, t_nodes) in [
            ("flat", flat_face(), [T_HOT; 6]),
            ("flat graded", flat_face(), graded_temperatures()),
            ("cylinder graded", cylinder_face(), graded_temperatures()),
        ] {
            let (_, j_face) = radiation_face(&coords, &t_nodes, EPS, T_AMB);
            let scale = j_face.iter().fold(0.0f64, |m, v| m.max(v.abs()));
            assert!(scale > 0.0, "{name}: tangent must not vanish");

            for k in 0..6 {
                let fd = finite_difference_column(&coords, &t_nodes, EPS, T_AMB, k, delta);
                for i in 0..6 {
                    assert_relative_eq!(
                        fd[i],
                        j_face[(i, k)],
                        epsilon = 1.0e-4 * scale,
                        max_relative = 1.0e-4
                    );
                }
            }
        }
    }

    #[test]
    fn radiation_face_checked_validates_emissivity_and_temperatures() {
        let coords = flat_face();
        let t_nodes = [T_HOT; 6];

        for eps in [-0.1, 1.1, f64::NAN, f64::INFINITY] {
            let err = radiation_face_checked("hot_wall", &coords, &t_nodes, eps, T_AMB)
                .expect_err("emissivity outside [0, 1] must be rejected");
            let ThermalError::InvalidBc { group, reason } = err else {
                panic!("expected ThermalError::InvalidBc, got {err:?}");
            };
            assert_eq!(group, "hot_wall");
            assert_eq!(reason, "emissivity must be in [0, 1]");
        }

        // A nodal temperature of 0 K or below (absolute scale) is physical
        // nonsense under T⁴: rejected naming the local face node.
        for (bad_node, bad_value) in [(2usize, 0.0), (4usize, -50.0), (0usize, f64::NAN)] {
            let mut t_bad = [T_HOT; 6];
            t_bad[bad_node] = bad_value;
            let err = radiation_face_checked("hot_wall", &coords, &t_bad, EPS, T_AMB)
                .expect_err("T ≤ 0 / NaN must be rejected");
            let ThermalError::NegativeTemperature { node, value } = err else {
                panic!("expected ThermalError::NegativeTemperature, got {err:?}");
            };
            assert_eq!(node, bad_node as u32);
            if bad_value.is_nan() {
                assert!(value.is_nan(), "expected NaN, got {value}");
            } else {
                assert_eq!(value, bad_value);
            }
        }

        // Valid inputs pass through to the plain function unchanged.
        let checked = radiation_face_checked("hot_wall", &coords, &t_nodes, EPS, T_AMB)
            .expect("valid inputs must be accepted");
        assert_eq!(checked, radiation_face(&coords, &t_nodes, EPS, T_AMB));
    }

    #[test]
    fn linearized_load_reconstructs_the_exact_residual() {
        let coords = flat_face();
        let t_nodes = graded_temperatures();
        let (r_face, j_face) = radiation_face(&coords, &t_nodes, EPS, T_AMB);
        let load = linearized_radiation_load(&t_nodes, &r_face, &j_face);

        // `J·T − load` is the exact residual `r(T)` to round-off (the same
        // identity both solvers rely on when folding the tangent into the
        // assembled load). Relative tolerance 1e-12 covers the 6-term
        // accumulation in `J·T` versus the quadrature sum.
        let residual_scale = r_face.iter().fold(0.0_f64, |m, v| m.max(v.abs()));
        assert!(residual_scale > 0.0, "graded face must have a residual");
        for i in 0..6 {
            let j_t: f64 = (0..6).map(|j| j_face[(i, j)] * t_nodes[j]).sum();
            assert_relative_eq!(
                j_t - load[i],
                r_face[i],
                max_relative = 1.0e-12,
                epsilon = 1.0e-12 * residual_scale
            );
        }
    }
}
