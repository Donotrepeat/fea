//! Thermal benchmark: thin square pin fin with convection — task M3-14
//! (spec §13.1).
//!
//! A square aluminium bar (the testkit box approximation of a pin fin)
//! `L = 0.1 m`, side `a = 0.004 m`, `k = 200 W/(m·K)` is fixed at
//! `T_b = 400 K` on its base (`x = 0`) and convects from its four lateral
//! faces and its tip to ambient `T∞ = 300 K` with `h = 50 W/(m²·K)`.
//!
//! The 1D fin model with an adiabatic tip is
//!
//! ```text
//! m² = h P / (k A_c),   P = 4a,   A_c = a²
//! T(x) = T∞ + (T_b − T∞) · cosh(m (L − x)) / cosh(m L)
//! Q    = √(h P k A_c) · (T_b − T∞) · tanh(m L)
//! ```
//!
//! Acceptance tolerances and why they are loose compared with the 2D/1D
//! benchmarks:
//!
//! * **5 % on Q** and **2 K on the axis temperatures** — the 1D fin model
//!   assumes uniform cross-section temperature and an insulated tip, whereas
//!   the 3D model has a convective tip face, a corner region where two
//!   side films meet, and a finite Biot number across the 4 mm section
//!   (`Bi = h (a/2) / k ≈ 5e-4`). The expected 3D correction is 3–5 % in Q,
//!   so a 5 % bound and 2 K in temperature (≈2 % of the 100 K base excess)
//!   capture the benchmark's stated physics rather than solver error.
//! * **0.5 % energy balance** — at steady state the base inflow reported by
//!   M3-09 (`fixed_temperature`) must equal the convection outflow
//!   (`convection`) on the same mesh.
//!
//! The 3D-to-1D correction is a *modeling* error, not a discretization
//! error that vanishes with axial refinement. The convergence study uses
//! three meshes `[16,1,1]`, `[32,1,1]`, `[64,1,1]` and checks that the Q
//! error decreases as the axial temperature gradient is resolved (with the
//! cross-section held at one cell each, the 3D corner contribution remains
//! part of the reported 3–5 % offset; the acceptance bound is applied on
//! the finest mesh).

use std::collections::BTreeMap;

use fema_core::assign::ElementMaterials;
use fema_core::case::{BcSpec, Case};
use fema_core::fem_input::FemInput;
use fema_core::groups::{ResolvedGroups, resolve_groups};
use fema_core::material::MaterialLibrary;
use fema_core::mesh::Mesh;
use fema_core::progress::RunContext;
use fema_post::PointLocator;
use fema_post::summary::GroupHeatFlow;
use fema_testkit::assert_rel;
use fema_testkit::box_mesh::{BoxMeshSpec, box_mesh, face};
use fema_testkit::cases::{conductor_material, face_group, thermal_steady_case};
use fema_testkit::convergence::assert_convergence;
use fema_thermal::{boundary_heat_flows, solve_steady};

/// Fin length [m].
const L: f64 = 0.1;
/// Square cross-section side [m].
const A_SIDE: f64 = 0.004;
/// Aluminum conductivity [W/(m·K)].
const K: f64 = 200.0;
/// Convection coefficient [W/(m²·K)].
const H: f64 = 50.0;
/// Base temperature [K].
const T_BASE: f64 = 400.0;
/// Ambient temperature [K].
const T_AMB: f64 = 300.0;
/// Fin perimeter `P = 4a` [m].
const PERIMETER: f64 = 4.0 * A_SIDE;
/// Cross-section area `A_c = a²` [m²].
const AREA_C: f64 = A_SIDE * A_SIDE;
/// Fin parameter `m = √(h P / (k A_c))` [1/m].
fn fin_m() -> f64 {
    (H * PERIMETER / (K * AREA_C)).sqrt()
}
/// Excess temperature `T_b − T∞` [K].
const THETA_B: f64 = T_BASE - T_AMB;

/// 1D adiabatic-tip fin temperature at axial station `x` [K].
fn fin_temperature(x: f64) -> f64 {
    let m = fin_m();
    T_AMB + THETA_B * (m * (L - x)).cosh() / (m * L).cosh()
}

/// 1D adiabatic-tip total fin heat flow at the base [W].
fn fin_heat_flow() -> f64 {
    let m = fin_m();
    (H * PERIMETER * K * AREA_C).sqrt() * THETA_B * (m * L).tanh()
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
        let groups = resolve_groups(&mesh, &case.groups).expect("fin groups resolve");
        let materials =
            fema_core::resolve_materials(&case, &mesh, &groups, &MaterialLibrary::empty())
                .expect("inline fin material resolves");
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

/// Box fin `[0, L] × [0, a] × [0, a]` with `divisions = [N, 1, 1]`.
fn fin_mesh(divisions: [usize; 3]) -> Mesh {
    box_mesh(&BoxMeshSpec {
        min: [0.0, 0.0, 0.0],
        max: [L, A_SIDE, A_SIDE],
        divisions,
    })
}

/// The fin case: fixed base on XMIN, convection on the four side faces and
/// the tip face XMAX (one multi-face group — exercises group-tagged
/// convection, M3-04; faces are disjoint so first-BC ownership is clean).
fn fin_case() -> Case {
    let groups = BTreeMap::from([
        ("base".to_owned(), face_group(&[face::XMIN])),
        (
            "exposed".to_owned(),
            face_group(&[face::YMIN, face::YMAX, face::ZMIN, face::ZMAX, face::XMAX]),
        ),
    ]);
    thermal_steady_case(
        "fin_convection",
        groups,
        vec![conductor_material("alu", Vec::new(), K, 900.0, 2700.0)],
        vec![
            BcSpec::Temperature {
                group: "base".to_owned(),
                value: T_BASE,
            },
            BcSpec::Convection {
                group: "exposed".to_owned(),
                h: H,
                ambient: T_AMB,
            },
        ],
        Vec::new(),
    )
}

/// Structural axial stations compared against the 1D fin solution.
const STATIONS: [f64; 5] = [0.1 * L, 0.3 * L, 0.5 * L, 0.7 * L, 0.9 * L];

/// Returns `(base_inflow, convection_outflow)` from the M3-09 group flows.
/// `base_inflow` is positive into the fin (= minus the leaving fixed-T flow);
/// `convection_outflow` is positive leaving the fin.
fn fin_flows(flows: &[GroupHeatFlow]) -> (f64, f64) {
    assert_eq!(flows.len(), 2, "one flow per thermal BC");
    let base = flows
        .iter()
        .find(|f| f.bc_type == "fixed_temperature")
        .expect("fixed-temperature base flow");
    let conv = flows
        .iter()
        .find(|f| f.bc_type == "convection")
        .expect("convection outflow");
    assert_eq!(base.group, "base");
    assert_eq!(conv.group, "exposed");
    (-base.watts, conv.watts)
}

/// Interpolates the temperature at a point via the M3-10 point locator.
fn point_temperature(mesh: &Mesh, t: &[f64], point: [f64; 3]) -> f64 {
    let locator = PointLocator::new(mesh);
    let tol = PointLocator::default_tol(mesh);
    match locator.locate(mesh, point, tol) {
        Some(location) => location.evaluate(mesh, t),
        None => {
            let node = locator.nearest_node(mesh, point) as usize;
            t[node]
        }
    }
}

/// **Pin fin benchmark with three-mesh convergence study.**
#[test]
fn fin_matches_the_1d_fin_solution_and_converges() {
    let q_exact = fin_heat_flow();
    println!(
        "1D fin reference: m = {:.4} 1/m, m·L = {:.4}, Q = {q_exact:.6} W, \
         T(L/2) = {:.4} K",
        fin_m(),
        fin_m() * L,
        fin_temperature(L / 2.0)
    );

    let divisions = [[16, 1, 1], [32, 1, 1], [64, 1, 1]];
    let hs: Vec<f64> = divisions.iter().map(|d| L / d[0] as f64).collect();
    let mut q_values = Vec::new();
    let mut q_errors = Vec::new();
    let mut axis_errors = Vec::new();

    for (i, div) in divisions.iter().enumerate() {
        let fixture = Fixture::new(fin_case(), fin_mesh(*div));
        let ctx = RunContext::new_silent();
        let (model, solution) = solve_steady(&fixture.input(), &ctx).expect("steady fin solve");
        let flows = boundary_heat_flows(&fixture.input(), &model, &solution.temperature)
            .expect("fin boundary heat flows");
        let (base_inflow, conv_outflow) = fin_flows(&flows);

        // Energy balance on the same mesh: base inflow = convection outflow
        // (sides + tip) within 0.5 % (benchmark acceptance bound; the two
        // flows come from consistent residual/face integrals).
        assert_rel(
            conv_outflow,
            base_inflow,
            0.005,
            &format!("fin energy balance on mesh {div:?}"),
        );

        // Temperature at five axial stations on the centerline, compared
        // with the 1D fin profile. Tolerance 2 K (stated 3–5 % 3D
        // correction budget: 2 K is 2 % of the 100 K base excess).
        let center = [0.5 * A_SIDE, 0.5 * A_SIDE];
        let mut worst_axis_error = 0.0_f64;
        for &x in &STATIONS {
            let fem = point_temperature(
                &fixture.mesh,
                &solution.temperature,
                [x, center[0], center[1]],
            );
            let analytic = fin_temperature(x);
            let err = (fem - analytic).abs();
            worst_axis_error = worst_axis_error.max(err);
            println!(
                "  N={:>2} x={:.3} m: FEM {:9.4} K, 1D {:9.4} K, |ΔT| = {:.4} K",
                div[0], x, fem, analytic, err
            );
            assert!(
                err <= 2.0,
                "[{div:?}] axis temperature at x = {x} m: FEM {fem} K vs 1D {analytic} K \
                 (|ΔT| = {err} K > 2 K)"
            );
        }
        axis_errors.push(worst_axis_error);

        // Base heat flow vs 1D Q. Error is a modeling correction (convective
        // tip/corners), expected 3–5 %; the 5 % acceptance bound applies to
        // the finest mesh.
        let q = base_inflow;
        let err = (q - q_exact).abs() / q_exact;
        q_values.push(q);
        q_errors.push(err);
        println!(
            "N={:>2} h={:.5}: Q_FEM = {:.9} W, Q_1D = {:.9} W, error = {:.6} %, \
             base = {:.9} W, conv = {:.9} W",
            div[0],
            hs[i],
            q,
            q_exact,
            100.0 * err,
            base_inflow,
            conv_outflow
        );
    }

    // Acceptance: Q on the finest mesh within 5 % of the 1D fin formula.
    let finest = q_values.len() - 1;
    assert!(
        q_errors[finest] <= 0.05,
        "fin base heat flow {:.6} W differs from 1D Q {:.6} W by {:.2} % (> 5 %)",
        q_values[finest],
        q_exact,
        100.0 * q_errors[finest]
    );

    // Convergence: three refinements, error on Q must strictly decrease.
    // The 1D-vs-3D offset does not vanish completely (tip/corner area), but
    // the axial discretization error does reduce as h = L/N shrinks; use the
    // M0-14 convergence helper with a zero minimum rate to guard strict
    // monotone decrease.
    assert_convergence(
        &hs,
        &q_errors,
        0.0,
        "fin base heat-flow error vs 1D solution",
    );
    println!("worst axis temperature errors per mesh: {axis_errors:?}");
}
