//! Thermal benchmark: radiating heated block — task M3-17 (spec §13.1).
//!
//! A high-conductivity cube `a = 0.05 m` (`k = 200 W/(m·K)`) generates
//! uniform volumetric heat `q_v = 3.0e5 W/m³` (`Q = q_v a³ = 37.5 W`) and
//! rejects it to an enclosure at `T_amb = 300 K` (Stefan–Boltzmann
//! `σ = 5.670374419e-8 W/(m²·K⁴)`). Because `k` is high the block is nearly
//! isothermal (Biot number `Bi_rad = 4 ε σ T³ (a/6)/k ≈ 4.7e-4`), so the
//! uniform surface temperature solves the algebraic balance
//!
//! ```text
//! Q = ε σ A (T_s⁴ − T_amb⁴)   (pure radiation, A = 6 a², ε = 0.8)
//! Q = ε σ A_r (T_s⁴ − T_amb⁴) + h A_c (T_s − T_amb)
//!                                  (mixed, disjoint face groups)
//! ```
//!
//! Three cases are checked:
//!
//! 1. **Radiation only** on all six faces (`ε = 0.8`, `T_s ≈ 501.4 K`):
//!    Newton solve (M3-06), `T_s` within 1 K of the algebraic solution,
//!    Newton iterations ≤ 10, and M3-09 radiation outflow = generation
//!    within 0.5 %.
//! 2. **Radiation + convection on disjoint faces** (`h = 10 W/(m²·K)`,
//!    one radiating face `ZMAX`, five convecting faces): the linear and
//!    nonlinear terms are mixed cleanly (wave-9 first-BC-per-face
//!    ownership forbids overlapping BCs); both outflows balance the
//!    generation to 0.5 %, and `T_s` within 1 K of the algebraic root.
//! 3. **`ε = 0` limit**: the same mixed case with zero emissivity must stay
//!    on the linear solver path (0 Newton iterations), reproduce the
//!    convection-only analytic temperature `T_amb + Q/(h A_c) = 600 K`, and
//!    report zero radiation flow.
//!
//! Temperature tolerances: 1 K on the area-mean surface temperature (task
//! acceptance). With `k = 200` and a 5 cm cube the surface varies by only a
//! few tenths of a kelvin, so the area mean is a faithful `T_s`. Energy
//! balance: 0.5 % (task acceptance; the reported flows are the same face
//! integrals the solver assembles, leaving only Newton/quadrature error).
//!
//! Area mean of the quadratic Tri6 surface field: for straight-faced
//! triangles the exact integral of the quadratic field is `A/3` times the
//! sum of the three mid-edge nodal values, so this helper is exact on the
//! testkit box mesh. The 1 K comparison also checks the surface spread so a
//! non-isothermal solution cannot hide behind the average.

use std::collections::BTreeMap;

use fema_core::assign::ElementMaterials;
use fema_core::case::{BcSpec, Case, LoadSpec};
use fema_core::constants::STEFAN_BOLTZMANN;
use fema_core::fem_input::FemInput;
use fema_core::groups::{ResolvedGroups, resolve_groups};
use fema_core::material::MaterialLibrary;
use fema_core::math::{cross, norm, sub};
use fema_core::mesh::Mesh;
use fema_core::progress::RunContext;
use fema_post::summary::GroupHeatFlow;
use fema_testkit::assert_rel;
use fema_testkit::box_mesh::{BoxMeshSpec, box_mesh, face};
use fema_testkit::cases::{conductor_material, face_group, thermal_steady_case, volume_group};
use fema_thermal::{SteadySolution, ThermalModel, boundary_heat_flows, solve_steady};

/// Cube side [m].
const A: f64 = 0.05;
/// Cube conductivity [W/(m·K)] (high: nearly isothermal).
const K: f64 = 200.0;
/// Cube density [kg/m³].
const RHO: f64 = 2700.0;
/// Cube specific heat [J/(kg·K)].
const C: f64 = 900.0;
/// Uniform volumetric heat generation [W/m³].
const Q_VOL: f64 = 300_000.0;
/// Total generated power `q_v·a³` [W] (37.5 W).
const Q_TOTAL: f64 = Q_VOL * A * A * A;
/// Emissivity of the radiating surface.
const EPS: f64 = 0.8;
/// Enclosure/ambient temperature [K].
const T_AMB: f64 = 300.0;
/// Total cube surface area `6 a²` [m²].
const AREA_TOTAL: f64 = 6.0 * A * A;
/// Area of one cube face [m²].
const AREA_FACE: f64 = A * A;
/// Convection coefficient in the mixed case [W/(m²·K)].
const H_CONV: f64 = 10.0;
/// Convecting area in the mixed case: five of the six faces [m²].
const AREA_CONV: f64 = 5.0 * AREA_FACE;
/// Radiating area in the mixed case: the remaining `ZMAX` face [m²].
const AREA_RAD: f64 = AREA_FACE;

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

/// Cube `[0, a]³` meshed `[2, 2, 2]` (125 nodes, 48 tets, 48 boundary tris).
fn block_mesh() -> Mesh {
    box_mesh(&BoxMeshSpec {
        min: [0.0, 0.0, 0.0],
        max: [A, A, A],
        divisions: [2, 2, 2],
    })
}

/// Inline conducting material with emissivity set on the material record
/// (the BC also carries an explicit emissivity so each case is self-contained).
fn block_material(emissivity: f64) -> fema_core::case::schema::MaterialAssignment {
    let mut material = conductor_material("block", Vec::new(), K, C, RHO);
    material.properties.emissivity = Some(emissivity);
    material
}

/// Pure-radiation case on all six faces with volume generation.
fn radiation_only_case() -> Case {
    let groups = BTreeMap::from([
        (
            "walls".to_owned(),
            face_group(&[
                face::XMIN,
                face::XMAX,
                face::YMIN,
                face::YMAX,
                face::ZMIN,
                face::ZMAX,
            ]),
        ),
        ("body".to_owned(), volume_group(&[1])),
    ]);
    thermal_steady_case(
        "block_radiation",
        groups,
        vec![block_material(EPS)],
        vec![BcSpec::Radiation {
            group: "walls".to_owned(),
            emissivity: Some(EPS),
            ambient: T_AMB,
        }],
        vec![LoadSpec::VolumeHeat {
            group: "body".to_owned(),
            power_density: Q_VOL,
        }],
    )
}

/// Mixed radiation + convection case on disjoint faces: `ZMAX` radiates,
/// the other five faces convect (`h = H_CONV`). `eps = 0` gives the
/// convection-only limit.
fn mixed_case(eps: f64) -> Case {
    let groups = BTreeMap::from([
        ("radiating".to_owned(), face_group(&[face::ZMAX])),
        (
            "convecting".to_owned(),
            face_group(&[face::XMIN, face::XMAX, face::YMIN, face::YMAX, face::ZMIN]),
        ),
        ("body".to_owned(), volume_group(&[1])),
    ]);
    thermal_steady_case(
        "block_mixed",
        groups,
        vec![block_material(eps)],
        vec![
            BcSpec::Radiation {
                group: "radiating".to_owned(),
                emissivity: Some(eps),
                ambient: T_AMB,
            },
            BcSpec::Convection {
                group: "convecting".to_owned(),
                h: H_CONV,
                ambient: T_AMB,
            },
        ],
        vec![LoadSpec::VolumeHeat {
            group: "body".to_owned(),
            power_density: Q_VOL,
        }],
    )
}

/// Solves `fixture` and returns model, solution and boundary flows.
fn solve_block(fixture: &Fixture) -> (ThermalModel, SteadySolution, Vec<GroupHeatFlow>) {
    let ctx = RunContext::new_silent();
    let (model, solution) = solve_steady(&fixture.input(), &ctx).expect("steady block solve");
    let flows = boundary_heat_flows(&fixture.input(), &model, &solution.temperature)
        .expect("boundary heat flows");
    (model, solution, flows)
}

/// Exact area-weighted average of the nodal temperature field over all
/// boundary triangles, using the straight-triangle identity
/// `∫_T T dA = (A/3)(T_mid01 + T_mid12 + T_mid20)` for a quadratic Tri6
/// field. Also returns the min/max nodal surface temperatures for the
/// isothermal sanity print/check.
fn surface_temperature_stats(mesh: &Mesh, t: &[f64]) -> (f64, f64, f64) {
    let mut integral = 0.0_f64;
    let mut area_sum = 0.0_f64;
    let mut min_t = f64::INFINITY;
    let mut max_t = f64::NEG_INFINITY;
    for tri in &mesh.tris {
        let a = mesh.nodes[tri[0] as usize];
        let b = mesh.nodes[tri[1] as usize];
        let c = mesh.nodes[tri[2] as usize];
        let area = 0.5 * norm(cross(sub(b, a), sub(c, a)));
        area_sum += area;
        let mid_sum = t[tri[3] as usize] + t[tri[4] as usize] + t[tri[5] as usize];
        integral += area * mid_sum / 3.0;
        for &node in tri {
            let value = t[node as usize];
            min_t = min_t.min(value);
            max_t = max_t.max(value);
        }
    }
    assert!(
        (area_sum - AREA_TOTAL).abs() <= 1.0e-10 * AREA_TOTAL,
        "mesh boundary area {area_sum} m² must equal 6a² = {AREA_TOTAL} m²"
    );
    (integral / area_sum, min_t, max_t)
}

/// Uniform-temperature root of the mixed radiation + convection balance
/// `Q = ε σ A_r (T⁴ − T_amb⁴) + h A_c (T − T_amb)` by bracketed bisection.
/// This is the independent algebraic reference (no FEM data involved).
fn mixed_balance_temperature(eps: f64) -> f64 {
    let residual = |t: f64| {
        eps * STEFAN_BOLTZMANN * AREA_RAD * (t.powi(4) - T_AMB.powi(4))
            + H_CONV * AREA_CONV * (t - T_AMB)
            - Q_TOTAL
    };
    let mut lo = T_AMB;
    let mut hi = 2000.0;
    assert!(
        residual(lo) < 0.0 && residual(hi) > 0.0,
        "mixed balance must bracket a root in [T_amb, 2000] K"
    );
    for _ in 0..200 {
        let mid = 0.5 * (lo + hi);
        if residual(mid) < 0.0 {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    0.5 * (lo + hi)
}

/// **Radiating heated block benchmark** (acceptance criteria M3-17).
#[test]
fn radiating_block_matches_the_algebraic_balance() {
    // Case 1: pure radiation on all faces, strong nonlinearity around 500 K.
    let fixture = Fixture::new(radiation_only_case(), block_mesh());
    let (_model, solution, flows) = solve_block(&fixture);

    println!(
        "radiation-only: Newton iterations = {}, generated = {Q_TOTAL:.6} W",
        solution.newton_iterations
    );
    assert!(
        solution.newton_iterations >= 1,
        "active radiation must run the Newton path"
    );
    assert!(
        solution.newton_iterations <= 10,
        "radiation Newton took {} iterations (> 10)",
        solution.newton_iterations
    );

    let ts_analytic =
        fema_testkit::analytic::radiation_equilibrium_temperature(Q_TOTAL, EPS, AREA_TOTAL, T_AMB);
    let (ts_fem, ts_min, ts_max) = surface_temperature_stats(&fixture.mesh, &solution.temperature);
    println!(
        "  T_s: FEM mean = {ts_fem:.4} K (surface range {ts_min:.4}..{ts_max:.4} K), \
         analytic = {ts_analytic:.4} K"
    );
    assert!(
        (ts_fem - ts_analytic).abs() <= 1.0,
        "pure-radiation surface temperature {ts_fem} K differs from algebraic \
         {ts_analytic} K by more than 1 K"
    );
    // Nearly isothermal sanity: spread expected to be < 1 K for this mesh/k.
    let spread = ts_max - ts_min;
    assert!(
        spread < 1.0,
        "high-k block should be nearly isothermal, surface spread {spread} K"
    );

    // Energy balance via M3-09: radiation outflow = generation within 0.5 %.
    assert_eq!(flows.len(), 1, "one radiation BC");
    assert_eq!(flows[0].bc_type, "radiation");
    assert!(flows[0].watts > 0.0, "radiation must leave the hot block");
    assert_rel(
        flows[0].watts,
        Q_TOTAL,
        0.005,
        "pure-radiation energy balance",
    );

    // Case 2: mixed radiation + convection on disjoint faces.
    let fixture = Fixture::new(mixed_case(EPS), block_mesh());
    let (_model, solution, flows) = solve_block(&fixture);
    println!(
        "mixed rad+conv: Newton iterations = {}, generated = {Q_TOTAL:.6} W",
        solution.newton_iterations
    );
    assert!(
        solution.newton_iterations >= 1,
        "mixed active-radiation case must run the Newton path"
    );
    assert!(
        solution.newton_iterations <= 10,
        "mixed Newton took {} iterations (> 10)",
        solution.newton_iterations
    );

    let ts_mixed_analytic = mixed_balance_temperature(EPS);
    let (ts_fem, ts_min, ts_max) = surface_temperature_stats(&fixture.mesh, &solution.temperature);
    println!(
        "  T_s: FEM mean = {ts_fem:.4} K (surface range {ts_min:.4}..{ts_max:.4} K), \
         analytic = {ts_mixed_analytic:.4} K"
    );
    assert!(
        (ts_fem - ts_mixed_analytic).abs() <= 1.0,
        "mixed surface temperature {ts_fem} K differs from algebraic \
         {ts_mixed_analytic} K by more than 1 K"
    );
    assert!(
        ts_max - ts_min < 1.0,
        "mixed high-k block should be nearly isothermal, spread {} K",
        ts_max - ts_min
    );

    assert_eq!(flows.len(), 2, "radiation + convection flow entries");
    let rad = flows
        .iter()
        .find(|f| f.bc_type == "radiation")
        .expect("radiation flow");
    let conv = flows
        .iter()
        .find(|f| f.bc_type == "convection")
        .expect("convection flow");
    assert!(rad.watts > 0.0, "radiation leaves the block");
    assert!(conv.watts > 0.0, "convection leaves the block");
    assert!(
        (rad.watts + conv.watts - Q_TOTAL).abs() <= 0.005 * Q_TOTAL,
        "mixed energy balance: radiation {:.6} W + convection {:.6} W vs \
         generation {Q_TOTAL:.6} W (tolerance 0.5 %)",
        rad.watts,
        conv.watts
    );

    // Case 3: ε = 0 reproduces the convection-only analytic answer via the
    // linear path (0 Newton iterations), with zero radiation outflow.
    let fixture = Fixture::new(mixed_case(0.0), block_mesh());
    let (_model, solution, flows) = solve_block(&fixture);
    println!(
        "conv-only (eps=0): Newton iterations = {}, generated = {Q_TOTAL:.6} W",
        solution.newton_iterations
    );
    assert_eq!(
        solution.newton_iterations, 0,
        "ε = 0 must keep the linear Cholesky path"
    );
    let ts_conv_analytic = T_AMB + Q_TOTAL / (H_CONV * AREA_CONV);
    let (ts_fem, _ts_min, _ts_max) =
        surface_temperature_stats(&fixture.mesh, &solution.temperature);
    println!(
        "  T_s: FEM mean = {ts_fem:.4} K, convection-only analytic = \
         {ts_conv_analytic:.4} K"
    );
    assert!(
        (ts_fem - ts_conv_analytic).abs() <= 1.0,
        "ε = 0 surface temperature {ts_fem} K differs from convection-only \
         analytic {ts_conv_analytic} K by more than 1 K"
    );
    assert_eq!(flows.len(), 2);
    let rad = flows
        .iter()
        .find(|f| f.bc_type == "radiation")
        .expect("radiation flow entry");
    let conv = flows
        .iter()
        .find(|f| f.bc_type == "convection")
        .expect("convection flow entry");
    assert_eq!(rad.watts, 0.0, "ε = 0 must report exactly zero radiation");
    assert_rel(
        conv.watts,
        Q_TOTAL,
        0.005,
        "ε = 0 convection energy balance",
    );
}
