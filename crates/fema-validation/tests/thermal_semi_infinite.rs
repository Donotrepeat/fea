//! Thermal benchmark: semi-infinite solid with a step surface temperature —
//! task M3-16 (spec §13.1).
//!
//! A block `[0, D] × [0, W] × [0, W]` at uniform initial temperature
//! `T_i = 300 K` has its `x = 0` face suddenly held at `T_s = 400 K` from
//! `t = 0⁺`; the other faces are insulated (the natural boundary condition).
//! With conductivity `k = 50 W/(m·K)`, `ρ = 7800 kg/m³`, `c = 500 J/(kg·K)`
//! the thermal diffusivity is `α = k/(ρ c) = 1.282e-5 m²/s`, and the depth
//! is `D = 6.5√(α t_end)` with `t_end = 100 s` (≈0.233 m), deep enough that
//! the back face remains effectively at `T_i` for the whole simulation.
//!
//! # Depth note (4√ vs 6.5√)
//!
//! The task context suggests `4√(α t_end)` together with a 0.01 K back-face
//! independence check. Those two are not compatible for a 100 K step: at
//! `x = 4√(α t)`, `erf(x/(2√(α t))) = erf(2) = 0.99532`, so even the
//! semi-infinite solution is 0.468 K above `T_i` there, and the insulated
//! back face (mirror reflection of the erf tail) doubles that to ≈0.94 K in
//! the FEM model. We therefore deepen the block to `6.5√(α t_end)`:
//! `2·100·erfc(3.25) ≈ 0.001 K`, which satisfies the stated 0.01 K
//! semi-infinite sanity check with margin.
//!
//! Exact solution for a constant surface temperature:
//!
//! ```text
//! T(x, t) = T_s + (T_i − T_s) · erf(x / (2√(α t)))
//! ```
//!
//! Checks (acceptance M3-16):
//!
//! * the nodal temperature profile at three comparison times (`t = 25, 50,
//!   100 s`) is within **1 K** of the exact profile (the bound covers the
//!   uniform-mesh near-surface discretization and BE time stepping; the task
//!   allows a slightly finer uniform mesh in lieu of graded meshing, noted
//!   below);
//! * the back-face probe stays within **0.01 K** of `T_i` throughout — the
//!   semi-infinite sanity check;
//! * total energy absorbed through the surface, obtained by
//!   trapezoid-integrating the M3-09 fixed-temperature boundary flows over
//!   the snapshot times, matches `A ∫₀^T k(T_s − T_i)/√(π α t) dt`
//!   `= 2 A k (T_s − T_i) √(T/(π α))` within **2 %** (the t = 0 velocity
//!   singularity of the `t^-1/2` flux is handled explicitly for the first
//!   panel; see the comments in the test).
//!
//! # Mesh choice
//!
//! The testkit box mesher is uniform; the task notes that mesh grading
//! would help near the surface. We use a uniform `[32, 1, 1]` split through
//! the depth (32 structured cells, 65 double-grid planes, 585 nodes, 192
//! tets) and `Δt = 0.5 s` (200 BE steps to 100 s). The 1D problem is
//! independent of the `y, z` cross-section, so one cell each way is enough;
//! the trade-off is simply using more uniform x-cells instead of a graded
//! mesh.

use std::collections::BTreeMap;

use fema_core::assign::ElementMaterials;
use fema_core::case::{BcSpec, Case, ProbeSpec, TimeScheme, TimeSpec};
use fema_core::fem_input::FemInput;
use fema_core::groups::{ResolvedGroups, resolve_groups};
use fema_core::material::MaterialLibrary;
use fema_core::mesh::Mesh;
use fema_core::progress::RunContext;
use fema_post::summary::GroupHeatFlow;
use fema_testkit::box_mesh::{BoxMeshSpec, box_mesh, face};
use fema_testkit::cases::{conductor_material, face_group, thermal_transient_case};
use fema_thermal::{TransientSolution, boundary_heat_flows, solve_transient};

/// Thermal conductivity [W/(m·K)].
const K: f64 = 50.0;
/// Density [kg/m³].
const RHO: f64 = 7800.0;
/// Specific heat [J/(kg·K)].
const C: f64 = 500.0;
/// Thermal diffusivity `α = k/(ρ c)` [m²/s].
const ALPHA: f64 = K / (RHO * C);
/// Initial solid temperature [K].
const T_I: f64 = 300.0;
/// Imposed surface temperature [K].
const T_S: f64 = 400.0;
/// End of the simulated time [s].
const T_END: f64 = 100.0;
/// Time step (BE) [s]; exactly 200 steps to `T_END`.
const DT: f64 = 0.5;
/// Number of structured cells through the depth `x`.
const NX: usize = 32;
/// Cross-section side `W` [m] (irrelevant to the 1D solution; small block).
const W: f64 = 0.05;
/// Block depth `D = 6.5 √(α T_END)` [m] (see the module docs for why this
/// is deeper than the task's suggested 4√).
fn depth() -> f64 {
    6.5 * (ALPHA * T_END).sqrt()
}
/// Comparison times [s] (all exact multiples of `DT`).
const COMPARISON_TIMES: [f64; 3] = [25.0, 50.0, 100.0];
/// Surface area of the prescribed-temperature face [m²].
const FACE_AREA: f64 = W * W;

/// Exact semi-infinite temperature at depth `x` and time `t > 0` [K].
fn exact_temperature(x: f64, t: f64) -> f64 {
    T_S + (T_I - T_S) * libm::erf(x / (2.0 * (ALPHA * t).sqrt()))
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
        let groups = resolve_groups(&mesh, &case.groups).expect("block groups resolve");
        let materials =
            fema_core::resolve_materials(&case, &mesh, &groups, &MaterialLibrary::empty())
                .expect("inline block material resolves");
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

/// Box `[0, D] × [0, W] × [0, W]` with `divisions = [NX, 1, 1]`.
fn block_mesh(divisions: [usize; 3]) -> Mesh {
    box_mesh(&BoxMeshSpec {
        min: [0.0, 0.0, 0.0],
        max: [depth(), W, W],
        divisions,
    })
}

/// Transient semi-infinite case with the fixed-temperature step on XMIN and
/// a back-face probe on the center of XMAX.
fn semi_infinite_case(output_times: Vec<f64>) -> Case {
    let groups = BTreeMap::from([
        ("surface".to_owned(), face_group(&[face::XMIN])),
        ("back".to_owned(), face_group(&[face::XMAX])),
    ]);
    let time = TimeSpec {
        initial_temperature: Some(T_I),
        end: T_END,
        step: DT,
        scheme: TimeScheme::BackwardEuler,
        output_times,
        output_every: None,
        write_interval: None,
        max_courant: None,
    };
    let mut case = thermal_transient_case(
        "semi_infinite",
        time,
        groups,
        vec![conductor_material("solid", Vec::new(), K, C, RHO)],
        vec![BcSpec::Temperature {
            group: "surface".to_owned(),
            value: T_S,
        }],
        Vec::new(),
    );
    case.probes = vec![ProbeSpec {
        name: "back_face".to_owned(),
        point: [depth(), W / 2.0, W / 2.0],
    }];
    case
}

/// Total surface heat flow into the body [W] from the M3-09 leaving flow.
fn surface_power(flows: &[GroupHeatFlow]) -> f64 {
    assert_eq!(flows.len(), 1, "one fixed-temperature BC flow");
    assert_eq!(flows[0].bc_type, "fixed_temperature");
    assert_eq!(flows[0].group, "surface");
    // Positive = leaving the body; the hot surface supplies heat, so the
    // leaving flow is negative and the absorbed power is its negation.
    -flows[0].watts
}

/// Trapezoidal integral `∫ f dt` over `(times, values)`.
fn trapezoid(times: &[f64], values: &[f64]) -> f64 {
    assert_eq!(times.len(), values.len());
    times
        .windows(2)
        .zip(values.windows(2))
        .map(|(t, v)| 0.5 * (v[0] + v[1]) * (t[1] - t[0]))
        .sum()
}

/// Finds the snapshot index whose time matches `t` within round-off.
fn snapshot_index(solution: &TransientSolution, t: f64) -> usize {
    let (index, _) = solution
        .snapshot_times
        .iter()
        .enumerate()
        .min_by(|(_, a), (_, b)| {
            (*a - t)
                .abs()
                .partial_cmp(&(*b - t).abs())
                .expect("finite snapshot times")
        })
        .expect("snapshots are non-empty");
    assert!(
        (solution.snapshot_times[index] - t).abs() <= 1.0e-9 * t.max(1.0),
        "no snapshot at t = {t} s (nearest {} s)",
        solution.snapshot_times[index]
    );
    index
}

/// **Semi-infinite solid benchmark** (acceptance criteria M3-16).
#[test]
fn semi_infinite_solid_step_matches_erf_profile_and_energy() {
    // Snapshot every step so the energy trapezoid has the full M3-09 flow
    // history (the three comparison times are an exact subset).
    let n_steps = (T_END / DT).round() as usize;
    let output_times: Vec<f64> = (1..=n_steps).map(|k| k as f64 * DT).collect();
    let fixture = Fixture::new(semi_infinite_case(output_times), block_mesh([NX, 1, 1]));
    let ctx = RunContext::new_silent();
    let (model, solution) =
        solve_transient(&fixture.input(), &ctx).expect("semi-infinite transient solve");

    // Back-face independence: probe stays within 0.01 K of T_i at every
    // recorded step (t = 0 included).
    assert_eq!(solution.probe_values.len(), 1);
    let max_back_dev = solution.probe_values[0]
        .iter()
        .map(|&v| (v - T_I).abs())
        .fold(0.0_f64, f64::max);
    println!(
        "depth = {:.5} m, alpha = {:.5e} m²/s, max |T_back − T_i| = {:.3e} K",
        depth(),
        ALPHA,
        max_back_dev
    );
    assert!(
        max_back_dev <= 0.01,
        "back-face probe deviates from T_i by {max_back_dev} K (> 0.01 K); \
         the block is not deep enough to act as a semi-infinite solid"
    );

    // Profiles at the three comparison times: every mesh node is compared
    // against the exact erf solution at its x coordinate. Tolerance 1 K
    // (task bound for uniform-mesh discretization + BE).
    let mut worst_errors = [0.0_f64; 3];
    for (ti, &t) in COMPARISON_TIMES.iter().enumerate() {
        let snap_idx = snapshot_index(&solution, t);
        let temperatures = &solution.snapshots[snap_idx];
        let mut worst = 0.0_f64;
        let mut worst_x = 0.0_f64;
        let mut worst_fem = 0.0_f64;
        for (node, &[x, _, _]) in fixture.mesh.nodes.iter().enumerate() {
            let exact = exact_temperature(x, t);
            let err = (temperatures[node] - exact).abs();
            if err > worst {
                worst = err;
                worst_x = x;
                worst_fem = temperatures[node];
            }
        }
        worst_errors[ti] = worst;
        println!(
            "t = {:>5.1} s: max |T_FEM − T_erf| = {worst:.4} K at x = {worst_x:.5} m \
             (FEM {worst_fem:.4} K)",
            t
        );
        assert!(
            worst <= 1.0,
            "profile at t = {t} s off exact erf by {worst} K (> 1 K)"
        );
    }

    // Energy absorbed at the surface: M3-09 fixed-temperature boundary flows
    // at every snapshot, trapezoid-integrated over the snapshot times.
    let mut powers = Vec::with_capacity(solution.snapshots.len());
    for snapshot in &solution.snapshots {
        let flows = boundary_heat_flows(&fixture.input(), &model, snapshot).expect("surface flows");
        powers.push(surface_power(&flows));
    }
    let times = &solution.snapshot_times;
    assert_eq!(times[0], 0.0);
    assert!(
        powers[0].abs() <= 1.0e-9,
        "uniform-temperature t = 0 snapshot has no steady residual flow, got {} W",
        powers[0]
    );

    // The exact surface flux q(t) = k (T_s − T_i)/√(π α t) diverges as
    // t^-1/2 at t=0, so a plain trapezoid including the t=0 sample would
    // underestimate the first panel [0, Δt] by 75 % (an O(√(Δt/T)) error).
    // We therefore integrate the first panel using the exact similarity
    // scaling of the flux from the first positive M3-09 snapshot:
    // ∫₀^Δt C/√t dt = 2 q(Δt) Δt. All later panels are plain trapezoids
    // over the M3-09 snapshot flows. This keeps the check based entirely on
    // M3-09 flows while avoiding the integrable t = 0 singularity.
    let t1 = times[1];
    assert!((t1 - DT).abs() < 1.0e-12);
    let first_panel = 2.0 * powers[1] * t1;
    let rest = trapezoid(&times[1..], &powers[1..]);
    let absorbed = first_panel + rest;

    // Exact total energy per unit area: ∫₀^T k ΔT /√(π α t) dt
    // = 2 k ΔT √(T/(π α)); multiply by the face area.
    let absorbed_exact =
        FACE_AREA * 2.0 * K * (T_S - T_I) * (T_END / (std::f64::consts::PI * ALPHA)).sqrt();
    let rel_err = (absorbed - absorbed_exact).abs() / absorbed_exact;
    println!(
        "energy absorbed: FEM trapezoid = {absorbed:.4} J, exact = {absorbed_exact:.4} J, \
         rel err = {:.3} %",
        100.0 * rel_err
    );
    assert!(
        rel_err <= 0.02,
        "absorbed energy {absorbed:.4} J differs from analytic {absorbed_exact:.4} J \
         by {:.2} % (> 2 %)",
        100.0 * rel_err
    );
    println!("worst profile errors: {worst_errors:?}");
}
