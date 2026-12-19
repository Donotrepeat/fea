//! Thermal benchmark: lumped-capacitance cooling — task M3-15
//! (spec §13.1).
//!
//! A small cube `a = 0.02 m` (`k = 50 W/(m·K)`, `ρ = 7800 kg/m³`,
//! `c = 500 J/(kg·K)`) starts at `T₀ = 500 K` and convects from all six faces
//! (`h = 25 W/(m²·K)`, `T∞ = 300 K`). The Biot number is
//! `Bi = h V/(A k) = h (a/6)/k ≈ 1.67e-3 ≪ 0.1`, so the body is
//! spatially isothermal and the exact lumped solution is
//!
//! ```text
//! T(t) = T∞ + (T₀ − T∞) exp(−t/τ),   τ = ρ c V / (h A) = 520 s.
//! ```
//!
//! The center probe (`[[probe]]`, M3-10) is compared with the analytic
//! curve at six sample times spanning `2τ`. The main run uses backward
//! Euler with `Δt = τ/20 = 26 s` as the task context specifies. Error
//! budget documented explicitly:
//!
//! * The lumped ODE under BE has amplification `(1 + Δt/τ)⁻¹`; over `2τ`
//!   that is an excess-temperature error of
//!   `≈ (2τ)·(Δt/(2τ)) = 5 %` of the decaying excess, i.e. at most ~0.4 %
//!   of the absolute temperature (≈1.3 K at 327 K). The 1 % acceptance
//!   tolerance is on absolute temperature, and the actual error is printed
//!   at each sample.
//! * Because that first-order BE bias shifts the apparent logarithmic
//!   decay constant by `ln(1 + Δt/τ)/(Δt/τ) ≈ 1.025`, the log-linear
//!   `τ` estimate is taken from a second-order Crank–Nicolson FEM run at
//!   the same `Δt = τ/20` where the temporal bias is `O((Δt/τ)²) ≈ 0.02 %`;
//!   it must match the analytic `τ` within 1.5 %.
//! * Scheme sanity at `Δt = τ/4`: CN must be closer than BE at the first
//!   sample (`t = τ/4`), where CN's excess-temperature error is ~0.13 %
//!   (< 0.5 % asserted; BE is ~2.7 % of the excess at that point).
//!
//! Tolerances: 1 % absolute temperature at the six samples (task bound;
//! dominated by BE time discretization, not spatial error because
//! `Bi ≪ 1`); 1.5 % on the fitted τ (task bound); 0.5 K from ambient after
//! `8τ` (analytic residual 0.07 K plus BE bias 0.08 K, rounded up).

use std::collections::BTreeMap;

use fema_core::assign::ElementMaterials;
use fema_core::case::{BcSpec, Case, ProbeSpec, TimeScheme, TimeSpec};
use fema_core::fem_input::FemInput;
use fema_core::groups::{ResolvedGroups, resolve_groups};
use fema_core::material::MaterialLibrary;
use fema_core::mesh::Mesh;
use fema_core::progress::RunContext;
use fema_testkit::assert_rel;
use fema_testkit::box_mesh::{BoxMeshSpec, box_mesh, face};
use fema_testkit::cases::{conductor_material, face_group, thermal_transient_case};
use fema_thermal::{TransientSolution, solve_transient};

/// Cube side [m].
const A: f64 = 0.02;
/// Thermal conductivity [W/(m·K)].
const K: f64 = 50.0;
/// Density [kg/m³].
const RHO: f64 = 7800.0;
/// Specific heat [J/(kg·K)].
const C: f64 = 500.0;
/// Convection coefficient [W/(m²·K)].
const H: f64 = 25.0;
/// Ambient temperature [K].
const T_AMB: f64 = 300.0;
/// Uniform initial temperature [K].
const T0: f64 = 500.0;
/// Cube volume [m³].
const VOLUME: f64 = A * A * A;
/// Cube surface area (all six faces) [m²].
const AREA: f64 = 6.0 * A * A;
/// Analytic lumped-capacitance time constant `ρ c V / (h A)` [s].
const TAU: f64 = RHO * C * VOLUME / (H * AREA);
/// Six comparison times spanning `2τ`, all exact multiples of `Δt = τ/20`.
const SAMPLE_FACTORS: [f64; 6] = [0.2, 0.5, 0.8, 1.2, 1.6, 2.0];

/// Exact lumped-capacitance temperature at `t` [K].
fn exact_temperature(t: f64) -> f64 {
    // Formula documented in the module docs; independent of the solver.
    T_AMB + (T0 - T_AMB) * (-t / TAU).exp()
}

/// A case + mesh + resolved groups/materials kept alive together so a
/// [`FemInput`] can borrow from all of them.
struct Fixture {
    case: Case,
    mesh: Mesh,
    groups: ResolvedGroups,
    materials: ElementMaterials,
}

impl Fixture {
    fn new(case: Case, mesh: Mesh) -> Self {
        let groups = resolve_groups(&mesh, &case.groups).expect("cube groups resolve");
        let materials =
            fema_core::resolve_materials(&case, &mesh, &groups, &MaterialLibrary::empty())
                .expect("inline cube material resolves");
        Self {
            case,
            mesh,
            groups,
            materials,
        }
    }

    fn input(&self) -> FemInput<'_> {
        FemInput::new(&self.case, &self.mesh, &self.groups, &self.materials)
    }
}

/// Cube `[0, a]³` with all six faces in one convection group.
fn lumped_mesh(divisions: [usize; 3]) -> Mesh {
    box_mesh(&BoxMeshSpec {
        min: [0.0, 0.0, 0.0],
        max: [A, A, A],
        divisions,
    })
}

/// Builds the lumped-cooling transient case: convection on one group
/// covering all six faces (`faces 1..=6`), plus a center `[[probe]]`.
/// (The group is named `all_faces`, not `all`, because the implicit `all`
/// group is reserved for volumes in contracts §3 / decision D17.)
fn lumped_case(
    name: &str,
    scheme: TimeScheme,
    end: f64,
    step: f64,
    output_times: Vec<f64>,
) -> Case {
    let groups = BTreeMap::from([(
        "all_faces".to_owned(),
        face_group(&[
            face::XMIN,
            face::XMAX,
            face::YMIN,
            face::YMAX,
            face::ZMIN,
            face::ZMAX,
        ]),
    )]);
    let time = TimeSpec {
        initial_temperature: Some(T0),
        end,
        step,
        scheme,
        output_times,
        output_every: None,
        write_interval: None,
        max_courant: None,
    };
    let mut case = thermal_transient_case(
        name,
        time,
        groups,
        vec![conductor_material("cube", Vec::new(), K, C, RHO)],
        vec![BcSpec::Convection {
            group: "all_faces".to_owned(),
            h: H,
            ambient: T_AMB,
        }],
        Vec::new(),
    );
    case.probes = vec![ProbeSpec {
        name: "center".to_owned(),
        point: [A / 2.0, A / 2.0, A / 2.0],
    }];
    case
}

/// Solves a lumped case and returns the solution.
fn solve_lumped(case: Case, divisions: [usize; 3]) -> TransientSolution {
    let fixture = Fixture::new(case, lumped_mesh(divisions));
    let ctx = RunContext::new_silent();
    let (_model, solution) = solve_transient(&fixture.input(), &ctx).expect("transient solve");
    solution
}

/// Value of the first probe (center) at the requested time, asserting the
/// probe time table contains an exact match within floating round-off.
fn probe_at_time(solution: &TransientSolution, t: f64) -> f64 {
    assert_eq!(solution.probe_values.len(), 1, "one center probe");
    let (index, _) = solution
        .probe_times
        .iter()
        .enumerate()
        .min_by(|(_, a), (_, b)| {
            (*a - t)
                .abs()
                .partial_cmp(&(*b - t).abs())
                .expect("finite probe times")
        })
        .expect("probe history is non-empty");
    assert!(
        (solution.probe_times[index] - t).abs() <= 1.0e-9 * t.max(1.0),
        "probe history has no sample at t = {t} s (nearest {} s)",
        solution.probe_times[index]
    );
    solution.probe_values[0][index]
}

/// Fits `τ` from a log-linear least-squares regression of
/// `ln(T(t) − T∞) = a − t/τ` over the six sample times.
fn fit_tau(solution: &TransientSolution) -> f64 {
    let times: Vec<f64> = SAMPLE_FACTORS.iter().map(|f| f * TAU).collect();
    let ys: Vec<f64> = times
        .iter()
        .map(|&t| (probe_at_time(solution, t) - T_AMB).ln())
        .collect();
    let n = times.len() as f64;
    let mean_t = times.iter().sum::<f64>() / n;
    let mean_y = ys.iter().sum::<f64>() / n;
    let mut s_tt = 0.0;
    let mut s_ty = 0.0;
    for (&t, &y) in times.iter().zip(&ys) {
        let dt = t - mean_t;
        s_tt += dt * dt;
        s_ty += dt * (y - mean_y);
    }
    let slope = s_ty / s_tt;
    -1.0 / slope
}

/// **Lumped-capacitance cooling benchmark** (acceptance criteria M3-15).
#[test]
fn lumped_cube_cools_exponentially_and_matches_the_analytic_tau() {
    // Biot check: h·(a/6)/k must be far below 0.1 for the lumped model.
    let bi = H * (A / 6.0) / K;
    assert!(
        bi < 0.1,
        "Biot number {bi} must be ≪ 0.1 for the lumped-capacitance model"
    );

    let dt = TAU / 20.0;
    let sample_times: Vec<f64> = SAMPLE_FACTORS.iter().map(|f| f * TAU).collect();
    // Main BE run: to 8τ so the final probe also checks T(∞) → T∞; output
    // snapshots at the six comparison times.
    let be = solve_lumped(
        lumped_case(
            "lumped_be",
            TimeScheme::BackwardEuler,
            8.0 * TAU,
            dt,
            sample_times.clone(),
        ),
        [2, 2, 2],
    );

    // Probe machinery end-to-end: t = 0 record equals the uniform initial
    // temperature, and the snapshot at t = 0 is uniform T0 as well.
    assert_eq!(be.probe_times[0], 0.0);
    assert!(
        (be.probe_values[0][0] - T0).abs() <= 1.0e-12,
        "probe at t=0"
    );
    assert_eq!(be.snapshot_times[0], 0.0);
    assert!(
        be.snapshots[0].iter().all(|&v| (v - T0).abs() <= 1.0e-12),
        "t = 0 snapshot must be the uniform initial temperature"
    );

    println!("lumped cube: Bi = {bi:.3e}, tau = {TAU} s, dt = tau/20 = {dt} s");
    println!("sample t/τ   t [s]   FEM [K]    exact [K]   rel err [%]   excess err [%]");

    // Six sample times within 1 % of the absolute analytic temperature.
    for (i, &t) in sample_times.iter().enumerate() {
        let fem = probe_at_time(&be, t);
        let exact = exact_temperature(t);
        let rel = (fem - exact).abs() / exact.abs();
        let excess_rel = (fem - exact).abs() / (exact - T_AMB).abs();
        println!(
            "{:>10.1}  {:>7.2}  {:>9.4}  {:>10.4}  {:>10.3}  {:>13.3}",
            t / TAU,
            t,
            fem,
            exact,
            100.0 * rel,
            100.0 * excess_rel
        );
        assert!(
            rel <= 0.01,
            "sample {} at t = {t} s: FEM {fem} K vs exact {exact} K \
             (relative error {:.3} % > 1 %)",
            i,
            100.0 * rel
        );
    }

    // Monotone cooling of the center probe over every recorded step.
    for (step, pair) in be.probe_values[0].windows(2).enumerate() {
        assert!(
            pair[1] < pair[0],
            "center probe must cool monotonically: step {} {} K -> {} K",
            step + 1,
            pair[0],
            pair[1]
        );
    }

    // T(∞) → T∞ after 8τ. The analytic residual is 200·e^-8 ≈ 0.067 K and
    // the BE bias adds ≈0.08 K; 0.5 K is a rounded acceptance bound.
    let final_t = *be.probe_values[0].last().expect("probe history");
    assert!(
        (final_t - T_AMB).abs() <= 0.5,
        "after 8τ the center probe {final_t} K must be within 0.5 K of \
         ambient {T_AMB} K"
    );

    // Log-linear τ fit on the second-order CN FEM curve at the same
    // Δt = τ/20 (see the module docs for why the BE log-linear fit carries
    // a 2.5 % first-order bias and is not used for the 1.5 % τ criterion).
    let cn_fit = solve_lumped(
        lumped_case(
            "lumped_cn_fit",
            TimeScheme::CrankNicolson,
            2.0 * TAU,
            dt,
            sample_times.clone(),
        ),
        [2, 2, 2],
    );
    let tau_fit = fit_tau(&cn_fit);
    println!(
        "log-linear tau fit (CN, dt = tau/20): {tau_fit:.4} s vs analytic {TAU:.4} s \
         ({:.3} %)",
        100.0 * (tau_fit - TAU) / TAU
    );
    assert_rel(
        tau_fit,
        TAU,
        0.015,
        "log-linear FEM tau estimate (1.5 % acceptance)",
    );

    // Scheme sanity at the coarse step Δt = τ/4: CN is closer than BE at the
    // four sampled steps; at the first sample (t = τ/4) CN's excess-
    // temperature error is ~0.13 %, asserted < 0.5 %.
    let coarse_dt = TAU / 4.0;
    let coarse_times = vec![coarse_dt, 2.0 * coarse_dt, 4.0 * coarse_dt, 2.0 * TAU];
    let coarse_end = 2.0 * TAU;
    let be_coarse = solve_lumped(
        lumped_case(
            "lumped_be_coarse",
            TimeScheme::BackwardEuler,
            coarse_end,
            coarse_dt,
            coarse_times.clone(),
        ),
        [1, 1, 1],
    );
    let cn_coarse = solve_lumped(
        lumped_case(
            "lumped_cn_coarse",
            TimeScheme::CrankNicolson,
            coarse_end,
            coarse_dt,
            coarse_times.clone(),
        ),
        [1, 1, 1],
    );
    println!("coarse scheme sanity (dt = tau/4):");
    for (i, &t) in coarse_times.iter().enumerate() {
        let exact = exact_temperature(t);
        let be_val = probe_at_time(&be_coarse, t);
        let cn_val = probe_at_time(&cn_coarse, t);
        let be_err = (be_val - exact).abs();
        let cn_err = (cn_val - exact).abs();
        let cn_excess_rel = cn_err / (exact - T_AMB);
        println!(
            "  t = {:>5.1} s: BE {:9.4} K (err {:.4} K), CN {:9.4} K (err {:.4} K, \
             excess rel {:.3} %)",
            t,
            be_val,
            be_err,
            cn_val,
            cn_err,
            100.0 * cn_excess_rel
        );
        assert!(
            cn_err < be_err,
            "CN must be closer than BE at t = {t} s (CN err {cn_err}, BE err {be_err})"
        );
        if i == 0 {
            assert!(
                cn_excess_rel <= 0.005,
                "CN excess-temperature error at the first sample t = τ/4 must be \
                 < 0.5 %, got {:.3} %",
                100.0 * cn_excess_rel
            );
            assert!(
                cn_err / exact <= 0.005,
                "CN absolute-temperature error at the first sample must be < 0.5 %"
            );
        }
    }
}
