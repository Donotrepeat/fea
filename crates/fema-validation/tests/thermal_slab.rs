//! Thermal benchmark: 1D slab conduction — task M3-13 (spec §13.1).
//!
//! Two steady 1D conduction problems on a structured Tet10 slab
//! `[0, L] × [0, 1] × [0, 1]`, `L = 0.1 m`, `k = 50 W/(m·K)`:
//!
//! 1. **Linear slab** — fixed end temperatures `T(0) = 400 K`,
//!    `T(L) = 300 K`, no sources. The exact solution is
//!    `T(x) = 400 − 1000 x` with a uniform heat flux
//!    `q = k (T₁ − T₂)/L = 50 000 W/m²` (50 000 W over the 1 m² face).
//!    Checks: center temperature within 0.1 K, each face's boundary heat
//!    flow within 0.5 % of `q·A`, and zero net outflow.
//! 2. **Quadratic slab** — fixed ends `T(0) = 0 K`, `T(L) = 100 K` plus a
//!    uniform volumetric source `q_v = 5e5 W/m³`. The exact profile is
//!    `T(x) = 100 (x/L) + q_v/(2k) · x (L − x)`, so the center is
//!    `T(L/2) = 50 + q_v L²/(8k) = 62.5 K`; the test asserts the center
//!    within 0.1 K on the coarsest mesh (the acceptance bound is 0.2 K), the
//!    nodal profile against the exact parabola, and the boundary energy
//!    balance (`Σ outflows = q_v V`).
//!
//! # Convergence note
//!
//! A Tet10 element reproduces polynomials of degree ≤ 2 *exactly* for an
//! affine (box-mesh) geometry, and both the linear and the quadratic
//! profiles above lie in that space. The discretization error is therefore
//! at solver round-off level on every refinement, so a strict error-rate gate
//! (`assert_convergence`) has no meaningful signal here. Instead the
//! refinement study checks the physical target of this benchmark: the
//! recovered heat flux is constant through the thickness and the boundary
//! heat flows `q·A` are equal on every refinement.
//!
//! Tolerances: 0.1 K on the center temperature and 0.5 % on the boundary
//! heat flows are the benchmark acceptance bounds (the latter absorbs
//! reaction-flow recovery rounding); the internal flux-constancy check uses
//! a much tighter 1e-6 relative tolerance because exact polynomial
//! reproduction leaves only round-off.

use std::collections::BTreeMap;

use fema_core::assign::ElementMaterials;
use fema_core::case::{BcSpec, Case, LoadSpec};
use fema_core::fem_input::FemInput;
use fema_core::groups::{ResolvedGroups, resolve_groups};
use fema_core::material::MaterialLibrary;
use fema_core::mesh::Mesh;
use fema_core::progress::RunContext;
use fema_post::PointLocator;
use fema_post::summary::GroupHeatFlow;
use fema_testkit::assert_rel;
use fema_testkit::box_mesh::{BoxMeshSpec, box_mesh, face};
use fema_testkit::cases::{conductor_material, face_group, thermal_steady_case, volume_group};
use fema_thermal::{boundary_heat_flows, recover_heat_flux, solve_steady};

/// Slab thickness [m].
const L: f64 = 0.1;
/// Slab thermal conductivity [W/(m·K)].
const K: f64 = 50.0;
/// Cross-section area of the 1 m × 1 m end faces [m²].
const AREA: f64 = 1.0;
/// Linear-case hot-end temperature [K].
const T_HOT: f64 = 400.0;
/// Linear-case cold-end temperature [K].
const T_COLD: f64 = 300.0;
/// Exact linear-case flux magnitude `k·(T_hot − T_cold)/L` [W/m²].
const Q_EXACT: f64 = K * (T_HOT - T_COLD) / L;
/// Exact linear-case total boundary heat flow magnitude `q·A` [W].
const FLOW_EXACT: f64 = Q_EXACT * AREA;
/// Quadratic-case fixed end temperatures [K].
const T_QUAD_0: f64 = 0.0;
const T_QUAD_L: f64 = 100.0;
/// Uniform volumetric heat generation in the quadratic case [W/m³].
const Q_VOL: f64 = 5.0e5;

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
        let groups = resolve_groups(&mesh, &case.groups).expect("slab case groups resolve");
        let materials =
            fema_core::resolve_materials(&case, &mesh, &groups, &MaterialLibrary::empty())
                .expect("inline slab material resolves");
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

/// Structured slab `[0, L] × [0, 1] × [0, 1]` with `divisions = [nx, 1, 1]`.
fn slab_mesh(divisions: [usize; 3]) -> Mesh {
    box_mesh(&BoxMeshSpec {
        min: [0.0, 0.0, 0.0],
        max: [L, 1.0, 1.0],
        divisions,
    })
}

/// Fixed-temperature slab case with optional uniform volume heat.
fn slab_case(name: &str, t0: f64, t1: f64, q_vol: Option<f64>) -> Case {
    let mut groups = BTreeMap::from([
        ("left".to_owned(), face_group(&[face::XMIN])),
        ("right".to_owned(), face_group(&[face::XMAX])),
    ]);
    let mut loads = Vec::new();
    if let Some(q_vol) = q_vol {
        groups.insert("body".to_owned(), volume_group(&[1]));
        loads.push(LoadSpec::VolumeHeat {
            group: "body".to_owned(),
            power_density: q_vol,
        });
    }
    thermal_steady_case(
        name,
        groups,
        vec![conductor_material("slab", Vec::new(), K, 500.0, 7800.0)],
        vec![
            BcSpec::Temperature {
                group: "left".to_owned(),
                value: t0,
            },
            BcSpec::Temperature {
                group: "right".to_owned(),
                value: t1,
            },
        ],
        loads,
    )
}

/// Solves `fixture` and returns its nodal temperatures and boundary flows.
fn solve_slab(fixture: &Fixture) -> (fema_thermal::ThermalModel, Vec<f64>, Vec<GroupHeatFlow>) {
    let ctx = RunContext::new_silent();
    let (model, solution) = solve_steady(&fixture.input(), &ctx).expect("steady slab solve");
    let flows = boundary_heat_flows(&fixture.input(), &model, &solution.temperature)
        .expect("boundary heat flows");
    (model, solution.temperature, flows)
}

/// Reports the two boundary heat flows in `flows` (left, right), asserting
/// that both are fixed-temperature entries.
fn left_right_flows(flows: &[GroupHeatFlow]) -> (f64, f64) {
    assert_eq!(flows.len(), 2, "one flow per fixed-temperature BC");
    assert_eq!(flows[0].group, "left");
    assert_eq!(flows[1].group, "right");
    assert_eq!(flows[0].bc_type, "fixed_temperature");
    assert_eq!(flows[1].bc_type, "fixed_temperature");
    (flows[0].watts, flows[1].watts)
}

/// Interpolates the nodal temperature at a point inside the slab using the
/// M3-10 point locator (Tet10 weights), falling back to the nearest node.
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

/// **Linear slab** — center temperature, face fluxes and outflow balance.
#[test]
fn linear_slab_matches_the_exact_temperature_and_flux() {
    let fixture = Fixture::new(
        slab_case("slab_linear", T_HOT, T_COLD, None),
        slab_mesh([4, 1, 1]),
    );
    let (_model, temperature, flows) = solve_slab(&fixture);

    // Center temperature: exact 350 K; tolerance 0.1 K (benchmark bound).
    let center = point_temperature(&fixture.mesh, &temperature, [L / 2.0, 0.5, 0.5]);
    assert!(
        (center - 350.0).abs() <= 0.1,
        "slab center temperature {center} K differs from 350 K by more than 0.1 K"
    );

    // Boundary heat flows: positive = leaving the body, so the hot face
    // supplies heat (negative leaving) and the cold face removes it.
    let (left, right) = left_right_flows(&flows);
    assert_rel(
        left,
        -FLOW_EXACT,
        0.005,
        "hot-face boundary heat flow (-50 000 W)",
    );
    assert_rel(
        right,
        FLOW_EXACT,
        0.005,
        "cold-face boundary heat flow (+50 000 W)",
    );
    // Steady state without sources: net outflow is zero. The residual uses
    // the same conduction matrix on both faces, so cancellation leaves only
    // round-off; 1e-8 relative to the face flow is a generous round-off bound.
    assert!(
        (left + right).abs() <= 1.0e-8 * FLOW_EXACT,
        "net boundary outflow must vanish, got {} W (left {left}, right {right})",
        left + right
    );
}

/// **Flux constantness across refinements** — the benchmark's convergence
/// check. Tet10 reproduces the linear field exactly, so the temperature
/// error is at round-off level; the meaningful check is that every
/// refinement yields the same constant flux `50 000 W/m²` through the
/// thickness and the same boundary heat flows `±50 000 W`.
#[test]
fn linear_slab_flux_is_constant_across_refinements() {
    let divisions = [[1, 1, 1], [2, 1, 1], [4, 1, 1], [8, 1, 1]];
    let mut q_means = Vec::new();
    let mut lefts = Vec::new();
    let mut rights = Vec::new();

    for div in divisions {
        let fixture = Fixture::new(
            slab_case("slab_convergence", T_HOT, T_COLD, None),
            slab_mesh(div),
        );
        let (model, temperature, flows) = solve_slab(&fixture);
        let (left, right) = left_right_flows(&flows);

        // Recovered heat flux at every node: q = −k∇T = +50 000 ê_x W/m².
        // The acceptance bound is 0.5 %; 1e-6 is a round-off-scale bound
        // appropriate for exact polynomial reproduction on affine Tet10s.
        let flux =
            recover_heat_flux(&fixture.input(), &model, &temperature).expect("heat flux recovery");
        let mut q_mean = 0.0;
        for &q in &flux {
            assert_rel(q[0], Q_EXACT, 1.0e-6, "recovered q_x [W/m²]");
            assert!(
                q[1].abs() <= 1.0e-6 * Q_EXACT && q[2].abs() <= 1.0e-6 * Q_EXACT,
                "transverse recovered flux must vanish, got {q:?}"
            );
            q_mean += q[0];
        }
        q_mean /= flux.len() as f64;

        assert_rel(left, -FLOW_EXACT, 0.005, "hot-face heat flow");
        assert_rel(right, FLOW_EXACT, 0.005, "cold-face heat flow");
        assert!(
            (left + right).abs() <= 1.0e-8 * FLOW_EXACT,
            "[{div:?}] net outflow must vanish, got {} W",
            left + right
        );
        q_means.push(q_mean);
        lefts.push(left);
        rights.push(right);
    }

    // Flux constancy across meshes: the mean flux must not drift with
    // refinement. 1e-6 relative is round-off-scale given exact reproduction.
    for (i, &q) in q_means.iter().enumerate() {
        assert_rel(
            q,
            q_means[0],
            1.0e-6,
            &format!("mean flux constancy at refinement {i}"),
        );
        assert_rel(
            lefts[i],
            lefts[0],
            1.0e-6,
            &format!("hot-face flow constancy at refinement {i}"),
        );
        assert_rel(
            rights[i],
            rights[0],
            1.0e-6,
            &format!("cold-face flow constancy at refinement {i}"),
        );
    }
}

/// **Quadratic slab with volumetric heat** — exercises volume loads in a
/// steady benchmark. The exact profile is
/// `T(x) = 100 (x/L) + q_v/(2k) x (L − x)`; the center is
/// `50 + q_v L²/(8k) = 62.5 K` on a 0.1 m slab.
#[test]
fn quadratic_temperature_with_volume_heat_matches_the_exact_parabola() {
    let fixture = Fixture::new(
        slab_case("slab_quadratic", T_QUAD_0, T_QUAD_L, Some(Q_VOL)),
        slab_mesh([1, 1, 1]),
    );
    let (_model, temperature, flows) = solve_slab(&fixture);

    // Exact center temperature: 50 K from the linear endpoint ramp plus
    // q_v L²/(8k) = 5e5·0.01/(400) = 12.5 K from the source.
    let center_exact = T_QUAD_0 + (T_QUAD_L - T_QUAD_0) / 2.0 + Q_VOL * L * L / (8.0 * K);
    assert!(
        (center_exact - 62.5).abs() < 1.0e-12,
        "sanity: analytic center is 62.5 K, got {center_exact}"
    );
    let center = point_temperature(&fixture.mesh, &temperature, [L / 2.0, 0.5, 0.5]);
    // Task acceptance: 0.2 K on the coarsest mesh; the finer 0.1 K bound
    // also satisfies the implementation note's 0.1 K target.
    assert!(
        (center - center_exact).abs() <= 0.1,
        "quadratic slab center {center} K differs from exact {center_exact} K by more than 0.1 K"
    );

    // Nodal profile against the exact parabola at every node. Tolerance
    // 0.1 K (same discretization/recovery budget as the center check).
    for (node, &[x, _, _]) in fixture.mesh.nodes.iter().enumerate() {
        let exact = T_QUAD_0 + (T_QUAD_L - T_QUAD_0) * x / L + Q_VOL / (2.0 * K) * x * (L - x);
        assert!(
            (temperature[node] - exact).abs() <= 0.1,
            "node {node} at x = {x}: FEM {} K vs exact {exact} K",
            temperature[node]
        );
    }

    // Energy balance: total leaving flow equals generated power q_v·L·A
    // (the task's 0.5 % balance tolerance). The cold (100 K) end supplies
    // part of the generation in this variant, so the flows have opposite
    // signs; only their sum is constrained.
    let (left, right) = left_right_flows(&flows);
    let generated = Q_VOL * L * AREA;
    assert_rel(
        left + right,
        generated,
        0.005,
        "steady energy balance: outflows equal q_v·V",
    );
}
