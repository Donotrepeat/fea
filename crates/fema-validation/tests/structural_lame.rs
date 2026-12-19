//! Lamé thick-cylinder benchmark with a convergence study — task M1-33.
//!
//! A quarter annulus `ri = 0.05`, `ro = 0.1`, `θ ∈ [0, π/2]`, height `0.01`
//! (steel, E = 210 GPa, ν = 0.3) carries an internal pressure `p = 10 MPa`
//! on the inner face and is held in **plane strain** by symmetry supports:
//!
//! * `θ = 0` (the y = 0 plane) pinned in y,
//! * `θ = π/2` (the x = 0 plane) pinned in x,
//! * `z = 0` and `z = h` pinned in z.
//!
//! Exact plane-strain Lamé solution:
//!
//! ```text
//! σθ(ri) = p (ro² + ri²) / (ro² − ri²)       = 16.667 MPa
//! σr(ri) = −p                                 = −10 MPa
//! σθ(ro) = 2 p ri² / (ro² − ri²)             = 6.667 MPa
//! u_r(ri) = (1+ν) p ri² / (E (ro² − ri²)) · [(1−2ν) ri + ro²/ri] = 4.5397e−6 m
//! ```
//!
//! Four refinements `(r, θ, z)` = `[2,4,1]`, `[4,8,1]`, `[8,16,1]`,
//! `[16,32,1]`. Acceptance on the finest mesh: `u_r` within 0.5 %, hoop
//! stress within 2 % at the inner and outer surfaces; the `u_r` error decays
//! with observed rate ≥ 1.5 and strictly decreasing errors.

use std::collections::BTreeMap;

use fema_core::case::{BcSpec, Case, Dof, LoadSpec};
use fema_core::mesh::Mesh;
use fema_structural::constitutive::voigt_stress_to_tensor;
use fema_structural::{NodalStressStrain, StaticSolution};
use fema_testkit::annulus_mesh::{AnnulusSpec, annulus_face, annulus_mesh};
use fema_testkit::cases::{face_group, steel, structural_case};
use fema_testkit::convergence::assert_convergence;
use fema_validation::run_static;

/// Inner radius [m].
const RI: f64 = 0.05;
/// Outer radius [m].
const RO: f64 = 0.1;
/// Sector height [m].
const HEIGHT: f64 = 0.01;
/// Internal pressure [Pa] (positive = pushing into the inner face).
const P: f64 = 10.0e6;
/// Young's modulus [Pa].
const E_MOD: f64 = 210.0e9;
/// Poisson's ratio.
const NU: f64 = 0.3;

/// Exact hoop stress at the inner surface [Pa].
fn hoop_inner_exact() -> f64 {
    P * (RO * RO + RI * RI) / (RO * RO - RI * RI)
}

/// Exact hoop stress at the outer surface [Pa].
fn hoop_outer_exact() -> f64 {
    2.0 * P * RI * RI / (RO * RO - RI * RI)
}

/// Exact radial displacement at the inner surface [m].
fn ur_inner_exact() -> f64 {
    (1.0 + NU) * P * RI * RI / (E_MOD * (RO * RO - RI * RI))
        * ((1.0 - 2.0 * NU) * RI + RO * RO / RI)
}

/// The quarter-annulus benchmark case.
fn lame_case() -> Case {
    let groups = BTreeMap::from([
        ("inner".to_owned(), face_group(&[annulus_face::INNER])),
        ("outer".to_owned(), face_group(&[annulus_face::OUTER])),
        ("theta0".to_owned(), face_group(&[annulus_face::THETA0])),
        ("theta1".to_owned(), face_group(&[annulus_face::THETA1])),
        ("zmin".to_owned(), face_group(&[annulus_face::ZMIN])),
        ("zmax".to_owned(), face_group(&[annulus_face::ZMAX])),
    ]);
    structural_case(
        "lame_cylinder",
        groups,
        vec![steel(Vec::new())],
        vec![
            BcSpec::Pinned {
                group: "theta0".to_owned(),
                dofs: vec![Dof::Y],
            },
            BcSpec::Pinned {
                group: "theta1".to_owned(),
                dofs: vec![Dof::X],
            },
            BcSpec::Pinned {
                group: "zmin".to_owned(),
                dofs: vec![Dof::Z],
            },
            BcSpec::Pinned {
                group: "zmax".to_owned(),
                dofs: vec![Dof::Z],
            },
        ],
        vec![LoadSpec::Pressure {
            group: "inner".to_owned(),
            value: P,
        }],
    )
}

/// Builds the mesh for the divisor pair `(nr, nt)` on the quarter annulus.
fn lame_mesh(divisions: [usize; 3]) -> Mesh {
    annulus_mesh(&AnnulusSpec {
        r_inner: RI,
        r_outer: RO,
        theta0: 0.0,
        theta1: std::f64::consts::FRAC_PI_2,
        height: HEIGHT,
        divisions,
    })
}

/// Mean radial displacement `u·(x, y)/r` over the nodes at radius `target`
/// (within a small tolerance) [m].
fn mean_ur(sol: &StaticSolution, mesh: &Mesh, target: f64) -> f64 {
    let (sum, count) = mesh
        .nodes
        .iter()
        .enumerate()
        .filter(|&(_, &p)| {
            let r = (p[0] * p[0] + p[1] * p[1]).sqrt();
            (r - target).abs() < 1.0e-9
        })
        .map(|(node, &p)| {
            let r = (p[0] * p[0] + p[1] * p[1]).sqrt();
            let u = sol.displacement[node];
            (u[0] * p[0] + u[1] * p[1]) / r
        })
        .fold((0.0, 0_usize), |(s, c), ur| (s + ur, c + 1));
    assert!(count > 0, "no nodes at radius {target}");
    sum / count as f64
}

/// Mean hoop stress `tᵀ σ t` with `t = (−sin θ, cos θ, 0)` over the nodes at
/// radius `target` [Pa].
fn mean_hoop_stress(stress: &NodalStressStrain, mesh: &Mesh, target: f64) -> f64 {
    let (sum, count) = mesh
        .nodes
        .iter()
        .enumerate()
        .filter(|&(_, &p)| {
            let r = (p[0] * p[0] + p[1] * p[1]).sqrt();
            (r - target).abs() < 1.0e-9
        })
        .map(|(node, &p)| {
            let r = (p[0] * p[0] + p[1] * p[1]).sqrt();
            let t = [-p[1] / r, p[0] / r, 0.0];
            let sigma = voigt_stress_to_tensor(&stress.stress[node]);
            let mut value = 0.0;
            for i in 0..3 {
                for j in 0..3 {
                    value += t[i] * sigma[i][j] * t[j];
                }
            }
            value
        })
        .fold((0.0, 0_usize), |(s, c), s_theta| (s + s_theta, c + 1));
    assert!(count > 0, "no nodes at radius {target}");
    sum / count as f64
}

/// Coarse smoke check that runs in debug too: the inner ring moves outward
/// and the hoop stress is tensile and in the right ballpark.
#[test]
fn coarse_lame_cylinder_is_physical() {
    let case = lame_case();
    let mesh = lame_mesh([4, 8, 1]);
    let (sol, stress) = run_static(&mesh, &case).expect("coarse Lamé solve");
    let ur = mean_ur(&sol, &mesh, RI);
    let s_theta = mean_hoop_stress(&stress, &mesh, RI);
    assert!(
        ur > 0.0,
        "internal pressure pushes the wall outward (got {ur})"
    );
    assert!(
        (ur - ur_inner_exact()).abs() < 0.15 * ur_inner_exact(),
        "coarse u_r {ur} vs exact {}",
        ur_inner_exact()
    );
    assert!(
        (s_theta - hoop_inner_exact()).abs() < 0.15 * hoop_inner_exact(),
        "coarse σθ {s_theta} vs exact {}",
        hoop_inner_exact()
    );
}

/// **Full Lamé benchmark** (acceptance criterion M1-33): four refinements,
/// accuracy on the finest mesh (u_r ≤ 0.5 %, hoop stress ≤ 2 % inner and
/// outer) and convergence of the u_r error with rate ≥ 1.5.
#[test]
#[cfg_attr(debug_assertions, ignore = "run with --release")]
fn lame_cylinder_converges_to_the_exact_solution() {
    let divisions: [[usize; 3]; 4] = [[2, 4, 1], [4, 8, 1], [8, 16, 1], [16, 32, 1]];
    let case = lame_case();
    let exact_ur = ur_inner_exact();
    let exact_theta_inner = hoop_inner_exact();
    let exact_theta_outer = hoop_outer_exact();

    let mut hs = Vec::with_capacity(divisions.len());
    let mut urs = Vec::with_capacity(divisions.len());
    let mut errors = Vec::with_capacity(divisions.len());
    let mut theta_inner = Vec::with_capacity(divisions.len());
    let mut theta_outer = Vec::with_capacity(divisions.len());

    for div in divisions {
        let mesh = lame_mesh(div);
        let (sol, stress) = run_static(&mesh, &case).expect("Lamé static solve");
        let ur = mean_ur(&sol, &mesh, RI);
        urs.push(ur);
        // Characteristic element size: radial cell width (halves every refinement).
        hs.push((RO - RI) / div[0] as f64);
        errors.push((ur - exact_ur).abs());
        theta_inner.push(mean_hoop_stress(&stress, &mesh, RI));
        theta_outer.push(mean_hoop_stress(&stress, &mesh, RO));
    }

    let last = divisions.len() - 1;
    println!(
        "Lamé exact: u_r(ri) = {exact_ur:.6e} m, σθ(ri) = {exact_theta_inner:.6e} Pa, \
         σθ(ro) = {exact_theta_outer:.6e} Pa"
    );
    println!(
        "mesh       h          u_r [m]        u_r err %  σθ(ri) [Pa]   err %    σθ(ro) [Pa]   err %"
    );
    for i in 0..divisions.len() {
        println!(
            "{:>2}x{:2}x{:x}  {:.5}  {:12.6e}  {:7.3}    {:12.6e}  {:6.2}   {:12.6e}  {:6.2}",
            divisions[i][0],
            divisions[i][1],
            divisions[i][2],
            hs[i],
            urs[i],
            100.0 * errors[i] / exact_ur,
            theta_inner[i],
            100.0 * (theta_inner[i] - exact_theta_inner).abs() / exact_theta_inner,
            theta_outer[i],
            100.0 * (theta_outer[i] - exact_theta_outer).abs() / exact_theta_outer,
        );
    }

    // Accuracy on the finest mesh.
    assert!(
        errors[last] <= 0.005 * exact_ur,
        "finest u_r error {:.3} % exceeds 0.5 % (got {})",
        100.0 * errors[last] / exact_ur,
        urs[last]
    );
    assert!(
        (theta_inner[last] - exact_theta_inner).abs() <= 0.02 * exact_theta_inner,
        "finest inner hoop stress error exceeds 2 %"
    );
    assert!(
        (theta_outer[last] - exact_theta_outer).abs() <= 0.02 * exact_theta_outer,
        "finest outer hoop stress error exceeds 2 %"
    );

    // Convergence: strictly decreasing errors, observed rate ≥ 1.5.
    assert_convergence(&hs, &errors, 1.5, "Lamé u_r(ri) error");
}
