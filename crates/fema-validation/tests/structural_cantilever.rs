//! Cantilever static benchmark with a convergence study — task M1-32.
//!
//! A cantilever box `L = 0.2`, `b = h = 0.02` (steel, E = 210 GPa, ν = 0.3)
//! is fixed on XMIN and loaded with a total force (0, 0, −1000) N on XMAX.
//! The tip deflection and the mid-span top-fibre bending stress are compared
//! against Timoshenko beam theory on four mesh refinements
//! ([8,1,1] … [64,8,8]):
//!
//! ```text
//! δ  = P·L³/(3·E·I) + P·L/(κ·G·A)  with I = b·h³/12, A = b·h, κ = 5/6
//! σ  = P·(L−x)·c/I                 with c = h/2, at x = L/2
//! ```
//!
//! Acceptance (finest mesh): δ within 2 %, σ within 3 % of the reference.
//! Convergence: successive differences `d_i = |q_i − q_{i+1}|` of both
//! quantities must decay with an observed rate of at least 1.5 (δ,
//! displacement-type) and 1.0 (σ) per mesh halving, checked with
//! [`fema_testkit::convergence::assert_convergence`].
//!
//! The full four-mesh study is heavy: it is ignored in debug builds and runs
//! in CI with `cargo test --release -p fema-validation`.

use std::collections::BTreeMap;

use fema_core::case::{BcSpec, Case, LoadSpec};
use fema_core::mesh::Mesh;
use fema_structural::{NodalStressStrain, StaticSolution};
use fema_testkit::box_mesh::{BoxMeshSpec, box_mesh, face};
use fema_testkit::cases::{face_group, steel, structural_case};
use fema_testkit::convergence::assert_convergence;
use fema_validation::run_static;

/// Beam length [m].
const L: f64 = 0.2;
/// Section width (y) [m].
const B: f64 = 0.02;
/// Section height (z) [m].
const H: f64 = 0.02;
/// Total downward tip force [N].
const P: f64 = 1000.0;
/// Young's modulus [Pa].
const E_MOD: f64 = 210.0e9;
/// Poisson's ratio.
const NU: f64 = 0.3;
/// Second moment of area `I = b·h³/12` [m⁴].
const I_MOI: f64 = B * H * H * H / 12.0;
/// Cross-section area `A = b·h` [m²].
const AREA: f64 = B * H;
/// Timoshenko shear-correction factor for a rectangular section.
const KAPPA: f64 = 5.0 / 6.0;

/// The benchmark case: fixed on XMIN, (0, 0, −P) on XMAX, steel.
fn cantilever_case() -> Case {
    let groups = BTreeMap::from([
        ("clamp".to_owned(), face_group(&[face::XMIN])),
        ("tip".to_owned(), face_group(&[face::XMAX])),
    ]);
    structural_case(
        "cantilever_static",
        groups,
        vec![steel(Vec::new())],
        vec![BcSpec::Fixed {
            group: "clamp".to_owned(),
        }],
        vec![LoadSpec::Force {
            group: "tip".to_owned(),
            vector: [0.0, 0.0, -P],
        }],
    )
}

/// The cantilever box [0, L] × [0, B] × [0, H] on `divisions` cells.
fn cantilever_mesh(divisions: [usize; 3]) -> Mesh {
    box_mesh(&BoxMeshSpec {
        min: [0.0, 0.0, 0.0],
        max: [L, B, H],
        divisions,
    })
}

/// Timoshenko tip deflection: `δ = P·L³/(3EI) + P·L/(κGA)` [m].
///
/// Bending term `= 1000·0.2³/(3·210e9·1.3333e-8) = 9.5238e-4`, shear term
/// `= 1000·0.2/((5/6)·80.769e9·4e-4) = 7.43e-6`, total `= 9.598e-4 m`.
fn timoshenko_deflection() -> f64 {
    let g = E_MOD / (2.0 * (1.0 + NU));
    P * L * L * L / (3.0 * E_MOD * I_MOI) + P * L / (KAPPA * g * AREA)
}

/// Euler–Bernoulli bending stress at `x = L/2` on the top fibre
/// (`z = H`, `c = H/2` above the neutral axis): `σ = P·(L−x)·c/I` = 75 MPa
/// (tension at the top for a downward load).
fn midspan_top_bending_stress() -> f64 {
    let c = H / 2.0;
    P * (L - L / 2.0) * c / I_MOI
}

/// Mean `u_z` over the nodes of the XMAX face (the loaded tip) [m].
///
/// The mean absorbs the local patch-load disturbance at the tip; comparing
/// it against beam theory is the standard cantilever benchmark convention.
fn tip_deflection(sol: &StaticSolution, mesh: &Mesh) -> f64 {
    let (sum, count) = mesh
        .nodes
        .iter()
        .enumerate()
        .filter(|&(_, &p)| (p[0] - L).abs() < 1e-12)
        .map(|(node, _)| sol.displacement[node][2])
        .fold((0.0, 0_usize), |(s, c), u_z| (s + u_z, c + 1));
    assert!(count > 0, "no XMAX nodes found on the mesh");
    sum / count as f64
}

/// Mean nodal `σxx` over the nodes with `x = L/2` and `z = H` (top fibre at
/// mid-span) [Pa]. Voigt index 0 of the recovered nodal stress.
fn midspan_top_sigma(stress: &NodalStressStrain, mesh: &Mesh) -> f64 {
    let (sum, count) = mesh
        .nodes
        .iter()
        .enumerate()
        .filter(|&(_, &p)| (p[0] - L / 2.0).abs() < 1e-12 && (p[2] - H).abs() < 1e-12)
        .map(|(node, _)| stress.stress[node][0])
        .fold((0.0, 0_usize), |(s, c), sx| (s + sx, c + 1));
    assert!(count > 0, "no mid-span top-fibre nodes found on the mesh");
    sum / count as f64
}

/// Formats one convergence-table row: `h, value, error %` (+ rate for i ≥ 1).
fn table_row(label: &str, h: f64, value: f64, reference: f64, rate: Option<f64>) -> String {
    let error_pct = 100.0 * (value - reference).abs() / reference.abs();
    match rate {
        Some(rate) => format!(
            "{label}: h = {h:.5}, value = {value:.6e}, \
            error = {error_pct:.2} %, rate = {rate:.2}"
        ),
        None => format!("{label}: h = {h:.5}, value = {value:.6e}, error = {error_pct:.2} %"),
    }
}

/// Successive differences `d_i = |q_i − q_{i+1}|` of `q`.
fn successive_differences(q: &[f64]) -> Vec<f64> {
    q.windows(2).map(|w| (w[0] - w[1]).abs()).collect()
}

/// **Full cantilever benchmark** (acceptance criterion M1-32).
///
/// Four refinements, table of `h / δ / error % / rate` and
/// `h / σxx / error % / rate` printed on failure (and always, for the log):
///
/// * accuracy on the finest mesh: δ within 2 %, σxx within 3 % of the
///   Timoshenko / Euler–Bernoulli references,
/// * convergence of the successive differences: rate ≥ 1.5 for δ
///   (displacement-type) and ≥ 1.0 for σxx, per mesh halving.
///
/// The mean tip deflection of an FE patch load approaches the beam-theory
/// δ only approximately (Tet10 tip disturbance + shear recovery), which the
/// 2 % tolerance covers.
#[test]
#[cfg_attr(debug_assertions, ignore = "run with --release")]
fn cantilever_converges_to_beam_theory() {
    let divisions: [[usize; 3]; 4] = [[8, 1, 1], [16, 2, 2], [32, 4, 4], [64, 8, 8]];
    let case = cantilever_case();
    let reference_delta = timoshenko_deflection();
    let reference_sigma = midspan_top_bending_stress();

    // Per-mesh: characteristic size (L/nx, halving every refinement) and
    // the two measured quantities.
    let hs: Vec<f64> = divisions.iter().map(|d| L / d[0] as f64).collect();
    let mut deltas = Vec::with_capacity(divisions.len());
    let mut sigmas = Vec::with_capacity(divisions.len());

    for div in divisions {
        let mesh = cantilever_mesh(div);
        let (sol, stress) = run_static(&mesh, &case).expect("cantilever static solve");
        // Downward load → downward (negative) tip deflection; the table
        // carries magnitudes, so comparisons with the positive reference δ
        // are direct.
        let delta_signed = tip_deflection(&sol, &mesh);
        assert!(
            delta_signed < 0.0,
            "tip deflection must be negative: {delta_signed}"
        );
        deltas.push(-delta_signed);
        sigmas.push(midspan_top_sigma(&stress, &mesh));
    }

    // Difference-based rates: h halves exactly, so the rate between
    // refinements i and i+1 is log2(d_i/d_{i+1}).
    let delta_differences = successive_differences(&deltas);
    let sigma_differences = successive_differences(&sigmas);
    let delta_rates: Vec<f64> = delta_differences
        .windows(2)
        .map(|w| (w[0] / w[1]).log2())
        .collect();
    let sigma_rates: Vec<f64> = sigma_differences
        .windows(2)
        .map(|w| (w[0] / w[1]).log2())
        .collect();

    println!(
        "Timoshenko reference δ = {reference_delta:.6e} m, \
        bending reference σxx = {reference_sigma:.6e} Pa"
    );
    println!(
        "mesh       h          δ [m]         δ err %  δ rate    σxx [Pa]      σ err %  σ rate"
    );
    let last = divisions.len() - 1;
    for (i, h) in hs.iter().enumerate() {
        // The rates compare two successive differences, which span three
        // refinements: they are shown on the middle row of each triple
        // (rows 1..last−1 carry rates[i−1]; the first and last rows none).
        let delta_rate = if i == 0 || i == last {
            String::from("   —")
        } else {
            format!("{:.2}", delta_rates[i - 1])
        };
        let sigma_rate = if i == 0 || i == last {
            String::from("   —")
        } else {
            format!("{:.2}", sigma_rates[i - 1])
        };
        println!(
            "{:>2}x{:x}x{:x}  {h:.5}  {:12.6e}  {:7.2}  {}  {:12.6e}  {:7.2}  {}",
            divisions[i][0],
            divisions[i][1],
            divisions[i][2],
            deltas[i],
            100.0 * (deltas[i] - reference_delta).abs() / reference_delta,
            delta_rate,
            sigmas[i],
            100.0 * (sigmas[i] - reference_sigma).abs() / reference_sigma,
            sigma_rate,
        );
    }

    // Accuracy on the finest mesh (acceptance bounds of the task).
    let delta_error = (deltas[last] - reference_delta).abs() / reference_delta;
    let sigma_error = (sigmas[last] - reference_sigma).abs() / reference_sigma;
    assert!(
        delta_error <= 0.02,
        "finest-mesh tip deflection off beam theory by {:.2} % (> 2 %)\n{}",
        100.0 * delta_error,
        table_row("δ", hs[last], deltas[last], reference_delta, None),
    );
    assert!(
        sigma_error <= 0.03,
        "finest-mesh bending stress off beam theory by {:.2} % (> 3 %)\n{}",
        100.0 * sigma_error,
        table_row("σxx", hs[last], sigmas[last], reference_sigma, None),
    );

    // Convergence: the differences must strictly decrease and the observed
    // log2 rate per halving must beat the task bounds.
    assert_convergence(
        &hs[..last],
        &delta_differences,
        1.5,
        "tip deflection differences",
    );
    assert_convergence(
        &hs[..last],
        &sigma_differences,
        1.0,
        "bending stress differences",
    );
}

/// **Debug-runnable coarse-mesh smoke check.**
///
/// Runs the two coarsest refinements only (fast even unoptimized) and
/// checks loose tolerances: the mean tip deflection and the mid-span
/// bending stress must already land within 15 % of beam theory. This keeps
/// `cargo test -p fema-validation` (debug) meaningful without the heavy
/// convergence study of [`cantilever_converges_to_beam_theory`].
#[test]
fn coarse_cantilever_is_in_the_right_ballpark() {
    let case = cantilever_case();
    let reference_delta = timoshenko_deflection();
    let reference_sigma = midspan_top_bending_stress();

    for divisions in [[8, 1, 1], [16, 2, 2]] {
        let mesh = cantilever_mesh(divisions);
        let (sol, stress) = run_static(&mesh, &case).expect("coarse cantilever solve");

        // Downward load → downward (negative) tip deflection; compare
        // against the (positive) beam-theory δ by magnitude.
        let delta_signed = tip_deflection(&sol, &mesh);
        assert!(
            delta_signed < 0.0,
            "tip deflection must be negative: {delta_signed}"
        );
        let delta = -delta_signed;
        let sigma = midspan_top_sigma(&stress, &mesh);
        let rel = |value: f64, reference: f64| (value - reference).abs() / reference.abs();

        assert!(
            rel(delta, reference_delta) <= 0.15,
            "[{divisions:?}] coarse-mesh tip deflection {delta:.6e} off \
             Timoshenko {reference_delta:.6e} by more than 15 %"
        );
        assert!(
            rel(sigma, reference_sigma) <= 0.15,
            "[{divisions:?}] coarse-mesh bending stress {sigma:.6e} off \
             beam theory {reference_sigma:.6e} by more than 15 %"
        );
    }
}
