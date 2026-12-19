//! CFD benchmark: drag on a sphere at Re = 100 — task M5-21 (spec §13.1).
//!
//! # Reference data
//!
//! Drag coefficient of a smooth sphere in steady uniform flow, standard
//! tabulated values (Clift, Grace & Weber, *Bubbles, Drops, and Particles*,
//! Academic Press, 1978; the same entries appear in Schlichting,
//! *Boundary-Layer Theory*, and most sphere-drag handbooks):
//!
//! | Re   | 0.1 | 1    | 10  | 100  | 1000 |
//! |------|-----|------|-----|------|------|
//! | C_D  | 240 | 26.5 | 4.1 | 1.08 | 0.41 |
//!
//! These are approximate table entries used to pick the benchmark target
//! `C_D(Re = 100) ≈ 1.08`. At Re = 100 the flow is steady and axisymmetric
//! (the laminar vortex-free regime; separation is steady, vortex shedding
//! starts around Re ≈ 190), so the steady incompressible solver `simpleFoam`
//! is valid. The task target is 5 % error, the acceptance bound is 8 %: a
//! wall-resolved snappyHexMesh sphere without a y⁺ ≈ 1 layer stack can deviate
//! around a few percent, mainly from the discrete surface area and wake
//! resolution.
//!
//! # Case and final configuration
//!
//! * **Geometry**: smooth sphere of diameter `d = 0.1 m` at the origin,
//!   generated programmatically as an icosphere (`fema_testkit::icosphere`,
//!   3 subdivisions = 1280 triangles, 642 vertices), written as ASCII STL and
//!   imported through M1-22 (`load_checked_stl`, which checks watertightness,
//!   consistent orientation and positive signed volume). The whole sphere is
//!   the single geometry face `1`; because no CFD wall BC references a face
//!   group, contracts §13 folds every part face into the default `part` wall
//!   patch (no-slip via its `PatchKind::Wall`). The optional `kOmegaSST`
//!   second variant (which would take the M5-08 low-intensity inlet
//!   `k`/`ω`, default I = 0.05 and ℓ = 0.07·d) is not run: at Re = 100 the
//!   laminar closure is the clean physical reference and turbulence-model
//!   eddy viscosity would only contaminate it.
//! * **Fluid**: air preset resolved through `fema_cfd::resolve_fluid` on the
//!   generated case TOML (M5-07 preset: `ρ = 1.2 kg/m³`,
//!   `ν = 1.516e-5 m²/s`; values are read from the resolved
//!   `FluidProperties`, not duplicated as test constants). `U = Re · ν / d`
//!   is derived from the resolved `ν` (`≈ 0.01516 m/s` for the air preset),
//!   a uniform `+x` velocity inlet; pressure outlet 0 Pa gauge; the four
//!   lateral box faces stay the external default symmetry planes.
//! * **Domain**: `[cfd.domain]` padding `upstream = 5d = 0.5 m`,
//!   `downstream = 10d = 1.0 m`, `lateral = 10d = 1.0 m` on each side. The
//!   box is about `1.585 × 2.085 × 2.085 m`, giving a frontal blockage
//!   `π d²/4 / (2.085²) ≈ 0.18 %` (< 1 % guidance).
//! * **Reference quantities**: `A_ref = π d²/4 = 7.853981634e-3 m²`,
//!   `L_ref = d = 0.1 m`, `U_ref = Re · ν / d` derived from the resolved
//!   fluid (`≈ 0.01516 m/s`), moment/reference centre at the origin, drag
//!   direction `+x` (flow), lift direction `+z`, so a symmetric solution has
//!   `C_L ≈ 0`. Dynamic pressure `q = ½ρU²` is computed from the same
//!   resolved `rho` and `U` for the force/coefficient consistency check.
//! * **Mesh** (kept well inside the ~200k-cell / < 15 min CI budget):
//!   `background_size = 0.08 m` (the box is 20 × 27 × 27 ≈ 14.6k background
//!   cells), `surface_level = [4, 4]` and `layers = 5`,
//!   `expansion_ratio = 1.2`, `first_layer_thickness = 2e-4 m`. The leftover
//!   `part` region is refined at the *minimum* surface level in
//!   `snappyHexMeshDict` (M5-05), so `[4, 4]` is what puts four refinement
//!   levels (~5 mm cells) on the sphere surface. One box refinement region
//!   `[-0.15, -0.15, -0.15] .. [0.35, 0.15, 0.15]` at level 3 (~10 mm cells)
//!   resolves the sphere neighbourhood and near wake (1d upstream of the
//!   surface to 3.5d downstream of the centre). Expected total: order 50–100k
//!   cells depending on snappy layer/transition growth.
//! * **First-layer estimate**: using the laminar flat-plate scale at
//!   Re = 100, `C_f ≈ 1.328/√100 ≈ 0.133`, so
//!   `u_τ ≈ U √(C_f/2) ≈ 0.0039 m/s` and the viscous length is
//!   `ν/u_τ ≈ 3.9 mm`. A first cell centre 1e-4 m above the wall then has
//!   `y⁺ ≈ 0.026` (even with the total drag concentrated as wall shear it is
//!   below 0.1). A literal `y⁺ ≈ 1` cell (~8 mm high) would be far too thick
//!   for five snappy layers on a 50 mm-radius sphere and would not resolve the
//!   laminar wall region; 2e-4 m gives a total 5-layer thickness
//!   `2e-4 · (1.2⁵ − 1)/0.2 ≈ 1.49 mm`, comfortably below the ~5 mm surface
//!   cells. The acceptance check is `average y⁺ < 2` and is warn-level only.
//! * **Solver**: `simpleFoam` laminar steady, `iterations = 1500`,
//!   `residual_tolerance = 1e-4`, serial (`processes = 1`). Convergence and
//!   the last residuals are reported; the benchmark's hard gates are the
//!   drag coefficient, symmetry, mass conservation and reported y⁺ stats.
//!
//! # What this test verifies
//!
//! 1. M1-22 watertight sphere import and the planned external case layout
//!    (default `part` wall, inlet/outlet/sides, domain padding, reference
//!    quantities).
//! 2. `write_case` → `run_case` → `import_results` end-to-end, with `C_D`
//!    within 8 % of the committed Clift–Grace–Weber reference 1.08 (5 %
//!    target noted in the output).
//! 3. Symmetry sanity: `|C_L| ≤ 2 % C_D` and lift/side forces within 2 % of
//!    the drag force.
//! 4. Mass conservation: volumetric flux through the `inlet` and `outlet`
//!    patches (integrated from the imported patch `U` point fields) agrees
//!    within 1 %.
//! 5. `y⁺` statistics are parsed and reported from `yPlus.dat`, with a
//!    warning (not a hard failure) when the average exceeds 2.
//!
//! The test is gated behind `test-openfoam`: ignored without the feature, and
//! fails immediately with `require_tool`'s readable missing-tool message when
//! the feature is enabled without an OpenFOAM installation. Geometry, STL
//! watertightness, case/fluid consistency and plan/write checks run in
//! ungated tests that need neither OpenFOAM nor gmsh. Diagnostics are written
//! to `benchmark_report.txt` in the temporary work directory (path printed);
//! M5-22 CI runs this gated benchmark with `-- --nocapture` so console output
//! and the report path are visible.

use std::fmt::Write as _;
use std::path::{Path, PathBuf};

use approx::assert_relative_eq;
use fema_cfd::{
    FluidProperties, PatchKind, import_results, plan_case, resolve_fluid, run_case, write_case,
};
use fema_core::case::{BcSpec, Case, LoadedCase, TurbulenceModel};
use fema_core::math::{cross, dot, norm, sub};
use fema_core::progress::RunContext;
use fema_core::{Aabb, Tool, Vec3};
use fema_geometry::stl::load_checked_stl;
use fema_geometry::{GeoFace, GeometryModel};
use fema_post::{Summary, VELOCITY};
use fema_testkit::sphere::icosphere;
use fema_testkit::{require_tool, temp_dir};

mod common;

/// Sphere diameter [m].
const SPHERE_DIAMETER: f64 = 0.1;
/// Sphere radius [m].
const SPHERE_RADIUS: f64 = SPHERE_DIAMETER / 2.0;
/// Target Reynolds number `Re = U d / ν` [-].
const REYNOLDS: f64 = 100.0;
/// Placeholder velocity [m/s] used only to parse a probe TOML so
/// `resolve_fluid` can read `[cfd] fluid = "air"`; the final case is
/// regenerated with `U = Re·ν/d` derived from the resolved fluid.
const PROBE_VELOCITY: f64 = 1.0;
/// Sphere frontal reference area `π d² / 4` [m²].
const FRONTAL_AREA: f64 = std::f64::consts::PI * SPHERE_RADIUS * SPHERE_RADIUS;
/// Reference drag coefficient at Re = 100 from the Clift–Grace–Weber table.
const REFERENCE_CD: f64 = 1.08;
/// Acceptance bound on relative drag-coefficient error (8 %; 5 % is the ideal
/// target reported alongside the result).
const CD_ACCEPT_REL_TOLERANCE: f64 = 0.08;
/// Ideal target bound on relative drag-coefficient error.
const CD_TARGET_REL_TOLERANCE: f64 = 0.05;
/// Symmetry tolerance: lift (and side) force/coefficient ≤ 2 % of drag.
const LIFT_REL_TOLERANCE: f64 = 0.02;
/// Tolerance between `forces.dat` C_D (recomputed from resolved fluid `q` and
/// frontal area) and `forceCoeffs` C_D: both post-process the same wall force
/// integrals; 2 % covers reference-quantity formatting and integration roundoff.
const CD_FORCE_CONSISTENCY_REL_TOLERANCE: f64 = 0.02;
/// Mass-conservation tolerance between inlet and outlet volume flux (1 %).
const MASS_CONSERVATION_REL_TOLERANCE: f64 = 0.01;
/// Warn-level threshold on the wall-averaged `y⁺` [-].
const Y_PLUS_WARN_AVERAGE: f64 = 2.0;
/// Upstream domain padding `5 d` [m].
const DOMAIN_UPSTREAM: f64 = 5.0 * SPHERE_DIAMETER;
/// Downstream domain padding `10 d` [m].
const DOMAIN_DOWNSTREAM: f64 = 10.0 * SPHERE_DIAMETER;
/// Lateral domain padding `10 d` on each side [m] (blockage < 1 %).
const DOMAIN_LATERAL: f64 = 10.0 * SPHERE_DIAMETER;
/// Background cell size [m].
const BACKGROUND_SIZE: f64 = 0.08;
/// Sphere surface refinement level (min = max so the default `part` region is
/// refined at this level; see module docs).
const SURFACE_LEVEL: u32 = 4;
/// Number of boundary layers on the sphere wall.
const LAYERS: u32 = 5;
/// Layer expansion ratio [-].
const EXPANSION_RATIO: f64 = 1.2;
/// First layer thickness [m] (wall-resolved at Re = 100; see module docs).
const FIRST_LAYER_THICKNESS: f64 = 2.0e-4;
/// Near-body / wake refinement box level.
const REFINE_BOX_LEVEL: u32 = 3;
/// Icosphere subdivision level: 1280 triangles, 642 vertices.
const ICOSPHERE_SUBDIVISIONS: u32 = 3;
/// Steady SIMPLE iteration cap.
const STEADY_ITERATIONS: u32 = 1500;
/// Steady SIMPLE residualControl tolerance.
const RESIDUAL_TOLERANCE: f64 = 1.0e-4;

/// Serializes the benchmark case file with the supplied inlet/reference
/// velocity. The sphere has one face tag (`1`) and no wall BC entry, so the
/// external-flow leftovers become the default `part` wall patch (contracts
/// §13); the box inlet/outlet/sides and symmetry sides are supplied by the
/// external defaults.
fn sphere_case_toml(inlet_velocity: f64) -> String {
    format!(
        r#"
[case]
name = "sphere_drag_re100"
analysis = "cfd.incompressible.steady"

[geometry]
file = "sphere.stl"

[cfd]
type = "external"
turbulence = "laminar"
fluid = "air"

[cfd.domain]
upstream = {upstream:.2}
downstream = {downstream:.2}
lateral = {lateral:.2}

[cfd.mesh]
background_size = {background:.2}
surface_level = [{level}, {level}]
layers = {layers}
expansion_ratio = {expansion:.2}
first_layer_thickness = {first_layer:.6}

[[cfd.mesh.region]]
min = [-0.15, -0.15, -0.15]
max = [0.35, 0.15, 0.15]
level = {refine_level}

[cfd.reference]
area = {area:.15}
length = {length:.2}
velocity = {velocity:.12}
center = [0.0, 0.0, 0.0]
lift_direction = [0.0, 0.0, 1.0]

[solver]
iterations = {iterations}
processes = 1
residual_tolerance = {residual_tol:.6}

[[bc]]
type = "velocity_inlet"
velocity = [{velocity:.12}, 0.0, 0.0]

[[bc]]
type = "pressure_outlet"
pressure = 0.0
"#,
        upstream = DOMAIN_UPSTREAM,
        downstream = DOMAIN_DOWNSTREAM,
        lateral = DOMAIN_LATERAL,
        background = BACKGROUND_SIZE,
        level = SURFACE_LEVEL,
        layers = LAYERS,
        expansion = EXPANSION_RATIO,
        first_layer = FIRST_LAYER_THICKNESS,
        refine_level = REFINE_BOX_LEVEL,
        area = FRONTAL_AREA,
        length = SPHERE_DIAMETER,
        velocity = inlet_velocity,
        iterations = STEADY_ITERATIONS,
        residual_tol = RESIDUAL_TOLERANCE,
    )
}

/// Resolved benchmark case, fluid properties and derived reference values.
struct SphereCaseConfig {
    /// Parsed final case TOML (generated with `U = Re·ν/d`).
    case: Case,
    /// Fluid properties resolved from the final case's `[cfd]` section.
    fluid: FluidProperties,
    /// Freestream/inlet velocity `Re · ν / d` derived from `fluid.nu` [m/s].
    inlet_velocity: f64,
    /// Dynamic pressure `½ · fluid.rho · U²` [Pa].
    dynamic_pressure: f64,
}

/// Extracts the generated `velocity_inlet` BC vector from a sphere case.
#[track_caller]
fn sphere_inlet_velocity(case: &Case) -> Vec3 {
    case.bcs
        .iter()
        .find_map(|bc| match bc {
            BcSpec::VelocityInlet { velocity, .. } => Some(*velocity),
            _ => None,
        })
        .expect("sphere benchmark case must contain a velocity_inlet BC")
}

/// Builds the sphere case TOML, resolves the fluid through
/// `fema_cfd::resolve_fluid`, derives `U = Re·ν/d` and dynamic pressure from
/// the resolved `FluidProperties`, regenerates the final case with that
/// velocity, and asserts the generated case velocity matches the derived `U`.
fn sphere_case_config() -> SphereCaseConfig {
    // Placeholder velocity only lets the probe TOML parse so resolve_fluid can
    // read the [cfd] fluid preset; no air-preset constants are duplicated.
    let probe_case = Case::from_toml_str(&sphere_case_toml(PROBE_VELOCITY))
        .expect("sphere probe case TOML parses");
    let probe_fluid =
        resolve_fluid(&probe_case).expect("air fluid preset must resolve for the probe case");
    let derived_velocity = REYNOLDS * probe_fluid.nu / SPHERE_DIAMETER;

    let toml = sphere_case_toml(derived_velocity);
    let case = Case::from_toml_str(&toml).expect("sphere benchmark case TOML parses");
    let fluid = resolve_fluid(&case).expect("air fluid preset must resolve for the generated case");
    // Exact preset copy from the same [cfd] section; 1e-12 covers f64 parse
    // roundoff.
    common::assert_rel(
        fluid.rho,
        probe_fluid.rho,
        1.0e-12,
        "sphere probe/final case fluid density consistency",
    );
    common::assert_rel(
        fluid.nu,
        probe_fluid.nu,
        1.0e-12,
        "sphere probe/final case fluid viscosity consistency",
    );
    let inlet_velocity = REYNOLDS * fluid.nu / SPHERE_DIAMETER;
    common::assert_rel(
        inlet_velocity,
        derived_velocity,
        1.0e-12,
        "sphere U derived from probe and final resolved fluid",
    );
    let inlet = sphere_inlet_velocity(&case);
    // The 12-decimal TOML round-trip matches the derived U to f64 roundoff;
    // 1e-12 catches stale/duplicated velocity constants.
    common::assert_rel(
        inlet[0],
        inlet_velocity,
        1.0e-12,
        "sphere generated inlet BC velocity matches resolved-fluid U",
    );
    assert_eq!(inlet[1], 0.0);
    assert_eq!(inlet[2], 0.0);
    let dynamic_pressure = 0.5 * fluid.rho * inlet_velocity * inlet_velocity;
    SphereCaseConfig {
        case,
        fluid,
        inlet_velocity,
        dynamic_pressure,
    }
}

/// Generates the icosphere STL, imports it through M1-22 (`load_checked_stl`
/// — closed, manifold, consistently oriented, positive volume) and returns
/// the single-face [`GeometryModel`] consumed by `plan_case`/`write_case`.
fn sphere_geometry(stl_path: &Path) -> GeometryModel {
    let mesh = icosphere([0.0; 3], SPHERE_RADIUS, ICOSPHERE_SUBDIVISIONS);
    std::fs::write(stl_path, mesh.to_ascii_stl("sphere")).expect("write sphere STL");
    let (vertices, triangles, report) = load_checked_stl(stl_path, 1.0)
        .unwrap_or_else(|err| panic!("M1-22 sphere STL import/watertight check failed: {err}"));

    let expected_triangles = 20 * 4usize.pow(ICOSPHERE_SUBDIVISIONS);
    let expected_vertices = 10 * 4usize.pow(ICOSPHERE_SUBDIVISIONS) + 2;
    assert_eq!(
        report.n_triangles, expected_triangles,
        "icosphere must import all its triangles"
    );
    assert_eq!(
        report.n_vertices, expected_vertices,
        "icosphere vertices must be merged into a single shared set"
    );
    assert_eq!(report.open_edges, 0, "sphere surface must be closed");
    assert_eq!(report.nonmanifold_edges, 0, "sphere surface is manifold");
    assert_eq!(
        report.inconsistent_edges, 0,
        "sphere triangles must be consistently oriented"
    );
    assert_eq!(report.degenerate_triangles, 0, "no zero-area triangles");
    assert!(
        report.signed_volume > 0.0,
        "outward STL orientation must give positive signed volume, got {}",
        report.signed_volume
    );
    // The unique ASCII STL coordinates survive the 9-significant-digit ASCII
    // -> f32 STL round-trip within ~1e-7 relative; 1e-5 relative is a generous
    // bound on the sphere radius while still catching scale/winding mistakes.
    for &vertex in &vertices {
        let radius = norm(vertex);
        assert_relative_eq!(radius, SPHERE_RADIUS, max_relative = 1.0e-5);
    }

    let area = triangles
        .iter()
        .map(|&[i0, i1, i2]| {
            let a = vertices[i0 as usize];
            let b = vertices[i1 as usize];
            let c = vertices[i2 as usize];
            0.5 * norm(cross(sub(b, a), sub(c, a)))
        })
        .sum::<f64>();
    let bbox = Aabb::from_points(vertices.iter());
    let face = GeoFace {
        id: 1,
        area,
        positions: vertices,
        triangles,
        adjacent_volumes: vec![1],
    };
    GeometryModel {
        source: stl_path.to_path_buf(),
        bbox,
        faces: vec![face],
        volumes: vec![1],
        edges: Vec::new(),
        vertices: Vec::new(),
    }
}

/// Plans the sphere case and asserts the plan invariants shared by the gated
/// numerics and the ungated geometry/plan/write test.
#[track_caller]
fn plan_sphere_case(
    loaded: &LoadedCase,
    geometry: &GeometryModel,
    config: &SphereCaseConfig,
) -> fema_cfd::CfdPlan {
    let plan = plan_case(loaded, geometry).expect("sphere CFD plan is valid");
    assert_eq!(plan.solver, "simpleFoam");
    assert!(!plan.compressible && !plan.transient);
    assert_eq!(plan.turbulence, TurbulenceModel::Laminar);
    assert_eq!(plan.reference.drag_dir, [1.0, 0.0, 0.0]);
    assert_eq!(plan.reference.lift_dir, [0.0, 0.0, 1.0]);
    assert_eq!(plan.reference.center, [0.0, 0.0, 0.0]);

    // Reference quantities are written to the TOML then parsed back: area to
    // 15 decimals, length to 2 decimals (exact 0.10), velocity to 12 decimals;
    // 1e-12 relative covers decimal-rounding + f64 parse roundoff.
    common::assert_rel(
        plan.reference.area,
        FRONTAL_AREA,
        1.0e-12,
        "sphere reference area vs π d²/4",
    );
    common::assert_rel(
        plan.reference.length,
        SPHERE_DIAMETER,
        1.0e-12,
        "sphere reference length vs d",
    );
    common::assert_rel(
        plan.reference.velocity,
        config.inlet_velocity,
        1.0e-12,
        "sphere reference velocity vs Re·ν/d from resolved fluid",
    );
    common::assert_rel(
        plan.reference.rho,
        config.fluid.rho,
        1.0e-12,
        "sphere reference density vs resolved fluid",
    );
    common::assert_rel(
        plan.fluid.rho,
        config.fluid.rho,
        1.0e-12,
        "sphere plan fluid density vs resolved fluid",
    );
    common::assert_rel(
        plan.fluid.nu,
        config.fluid.nu,
        1.0e-12,
        "sphere plan fluid viscosity vs resolved fluid",
    );

    let bbox = geometry.bbox;
    // Domain padding arithmetic adds the same parsed TOML padding
    // (0.50/1.00 m) to the same imported bbox; 1e-12 covers f64 roundoff.
    common::assert_rel(
        plan.domain.min[0],
        bbox.min[0] - DOMAIN_UPSTREAM,
        1.0e-12,
        "sphere upstream domain padding (5d)",
    );
    common::assert_rel(
        plan.domain.max[0],
        bbox.max[0] + DOMAIN_DOWNSTREAM,
        1.0e-12,
        "sphere downstream domain padding (10d)",
    );
    for axis in [1usize, 2] {
        common::assert_rel(
            plan.domain.min[axis],
            bbox.min[axis] - DOMAIN_LATERAL,
            1.0e-12,
            &format!("sphere lateral min padding on axis {axis} (10d)"),
        );
        common::assert_rel(
            plan.domain.max[axis],
            bbox.max[axis] + DOMAIN_LATERAL,
            1.0e-12,
            &format!("sphere lateral max padding on axis {axis} (10d)"),
        );
    }

    let patch_kind = |name: &str| {
        plan.patches
            .iter()
            .find(|patch| patch.name == name)
            .unwrap_or_else(|| panic!("planned patch '{name}' is missing"))
    };
    assert_eq!(patch_kind("inlet").kind, PatchKind::Inlet);
    assert_eq!(patch_kind("outlet").kind, PatchKind::Outlet);
    assert_eq!(patch_kind("sides").kind, PatchKind::Symmetry);
    let part = patch_kind("part");
    assert_eq!(part.kind, PatchKind::Wall);
    assert!(part.bc.is_none(), "default part patch carries no BC");
    assert_eq!(part.faces, vec![1], "whole sphere face is the part wall");
    assert_eq!(plan.patches.len(), 4, "inlet, outlet, sides, part");
    plan
}

/// Benchmark test: steady laminar external flow around a sphere at Re = 100
/// against the Clift–Grace–Weber reference drag coefficient.
#[test]
#[cfg_attr(
    not(feature = "test-openfoam"),
    ignore = "requires openfoam: enable feature test-openfoam"
)]
fn sphere_drag_re100_matches_reference() {
    let _openfoam_bashrc = require_tool(Tool::OpenFoam);

    let config = sphere_case_config();
    let root = temp_dir();
    let stl_path = root.path().join("sphere.stl");
    let geometry = sphere_geometry(&stl_path);
    let loaded = LoadedCase {
        case: config.case.clone(),
        path: PathBuf::from("sphere_drag_re100.toml"),
        dir: PathBuf::from("."),
    };
    let plan = plan_sphere_case(&loaded, &geometry, &config);

    // --- Assemble the case, run simpleFoam end-to-end and import results.
    let case_dir = root.path().join("openfoam");
    let ctx = RunContext::new_silent();
    write_case(&plan, &loaded.case, &geometry, &case_dir)
        .expect("OpenFOAM case assembly for the sphere benchmark");
    let info = run_case(&plan, &case_dir, &ctx).expect("OpenFOAM sphere benchmark run");
    let result_set =
        import_results(&plan, &case_dir, &info).expect("import CFD results for the sphere");

    let Summary::Cfd(summary) = &result_set.summary else {
        panic!("CFD import must produce Summary::Cfd");
    };
    assert_eq!(summary.solver, "simpleFoam");
    assert!(summary.iterations > 0, "solver must execute iterations");
    assert!(
        summary.mesh.n_elements > 0 && info.check_mesh.cells > 0,
        "imported volume mesh and checkMesh summary must both be non-empty"
    );

    // --- Collect the side-by-side diagnostics into a report file (also printed).
    let mut report = String::new();
    writeln!(
        &mut report,
        "M5-21 sphere drag benchmark: Re = {REYNOLDS:.0}, d = {SPHERE_DIAMETER} m, \
         fluid '{}' resolved via resolve_fluid: rho = {} kg/m³, nu = {:.3e} m²/s, \
         U = Re·nu/d = {:.12} m/s, q = ½ρU² = {:.6e} Pa",
        config.fluid.name,
        config.fluid.rho,
        config.fluid.nu,
        config.inlet_velocity,
        config.dynamic_pressure,
    )
    .expect("writing to String cannot fail");
    if let Some(check_mesh) = &summary.check_mesh {
        writeln!(
            &mut report,
            "  mesh: {} cells, {} faces, {} points; maxNonOrtho = {:.2} deg, maxSkew = {:.3}, \
             maxAspect = {:.2}, checkMesh ok = {}, failed checks = {}",
            check_mesh.cells,
            check_mesh.faces,
            check_mesh.points,
            check_mesh.max_non_orthogonality,
            check_mesh.max_skewness,
            check_mesh.max_aspect_ratio,
            check_mesh.ok,
            check_mesh.failed_checks,
        )
        .expect("writing to String cannot fail");
    }
    writeln!(
        &mut report,
        "  solver: {} iterations = {}, converged = {}, final time = {}",
        summary.solver, summary.iterations, summary.converged, info.final_time
    )
    .expect("writing to String cannot fail");
    if let Some((iteration, values)) = info.residual_history.last() {
        let max_initial = values
            .iter()
            .map(|(_, residual)| *residual)
            .fold(0.0_f64, f64::max);
        writeln!(
            &mut report,
            "  residuals: last recorded iteration {iteration}, max initial residual = \
             {max_initial:.3e}, residual points = {}",
            info.residual_history.len()
        )
        .expect("writing to String cannot fail");
    } else {
        writeln!(
            &mut report,
            "  residuals: no residual history was parsed from the solver log"
        )
        .expect("writing to String cannot fail");
    }
    if !info.converged {
        writeln!(
            &mut report,
            "  WARNING: solver did not reach the {RESIDUAL_TOLERANCE:.1e} residual tolerance \
             within {STEADY_ITERATIONS} iterations (iteration cap reached; last residuals are \
             reported above instead of silently ignored)"
        )
        .expect("writing to String cannot fail");
    }

    // --- Drag coefficient against the committed reference.
    let cd = summary
        .drag_coefficient
        .expect("coefficients.dat must supply the drag coefficient");
    let cd_relative_error = ((cd - REFERENCE_CD) / REFERENCE_CD).abs();
    writeln!(
        &mut report,
        "  quantity           computed     reference     error"
    )
    .expect("writing to String cannot fail");
    writeln!(
        &mut report,
        "  C_D              {cd:9.4}     {REFERENCE_CD:9.3}   {:+.2} %",
        100.0 * (cd - REFERENCE_CD) / REFERENCE_CD
    )
    .expect("writing to String cannot fail");
    if cd_relative_error > CD_TARGET_REL_TOLERANCE {
        writeln!(
            &mut report,
            "  note: C_D error {:.2} % exceeds the 5 % ideal target but is within the \
             8 % acceptance bound",
            100.0 * cd_relative_error
        )
        .expect("writing to String cannot fail");
    }

    // --- Forces and symmetry sanity.
    let force = summary
        .force
        .as_ref()
        .expect("forces.dat / force.dat must supply the force result");
    // Dynamic pressure from the same resolved FluidProperties as the case:
    // q = ½·rho·U², times the frontal reference area.
    let dynamic_pressure_area = config.dynamic_pressure * FRONTAL_AREA;
    let drag_force = dot(force.total, plan.reference.drag_dir);
    let lift_force = dot(force.total, plan.reference.lift_dir);
    let side_force = force.total[1];
    let cd_from_force = drag_force / dynamic_pressure_area;
    writeln!(
        &mut report,
        "  forces: total = {:?} N, pressure = {:?} N, viscous = {:?} N, C_D(force) = {cd_from_force:.4}",
        force.total, force.pressure, force.viscous
    )
    .expect("writing to String cannot fail");
    let cl = summary
        .lift_coefficient
        .expect("coefficients.dat must supply the lift coefficient");
    writeln!(
        &mut report,
        "  C_L = {cl:.4e} (limit |C_L| ≤ {LIFT_REL_TOLERANCE:.2}·C_D = {:.4e})",
        LIFT_REL_TOLERANCE * cd.abs()
    )
    .expect("writing to String cannot fail");

    // --- Mass conservation: magnitude of signed net flux through each patch.
    let inlet_patch = common::find_result_patch(&result_set, "inlet");
    let outlet_patch = common::find_result_patch(&result_set, "outlet");
    let inlet_flow = common::patch_volume_flux(inlet_patch, VELOCITY);
    let outlet_flow = common::patch_volume_flux(outlet_patch, VELOCITY);
    let imbalance = (inlet_flow - outlet_flow).abs() / inlet_flow.max(outlet_flow);
    writeln!(
        &mut report,
        "  mass conservation: inlet Q = {inlet_flow:.6e} m³/s ({:.6e} kg/s), \
         outlet Q = {outlet_flow:.6e} m³/s ({:.6e} kg/s), imbalance = {:.3} %",
        inlet_flow * config.fluid.rho,
        outlet_flow * config.fluid.rho,
        100.0 * imbalance
    )
    .expect("writing to String cannot fail");

    // --- y+ statistics (reported; the average < 2 check is warn-level only).
    for stats in &summary.y_plus {
        writeln!(
            &mut report,
            "  y+: patch '{}' min = {:.4}, average = {:.4}, max = {:.4}",
            stats.patch, stats.min, stats.average, stats.max
        )
        .expect("writing to String cannot fail");
    }
    let part_y_plus = summary.y_plus.iter().find(|stats| stats.patch == "part");
    if let Some(stats) = part_y_plus {
        if stats.average >= Y_PLUS_WARN_AVERAGE {
            writeln!(
                &mut report,
                "  WARNING: average y+ on 'part' = {:.3} is not below the target \
                 {Y_PLUS_WARN_AVERAGE:.1} (warn-level check only)",
                stats.average
            )
            .expect("writing to String cannot fail");
        }
    } else {
        writeln!(&mut report, "  y+: missing wall patch 'part' entry")
            .expect("writing to String cannot fail");
    }

    let report_path = root.path().join("benchmark_report.txt");
    std::fs::write(&report_path, &report).expect("write sphere benchmark report");
    println!("{report}");
    println!("Benchmark report written to {}", report_path.display());
    println!(
        "Note: M5-22 CI runs gated benchmarks with `cargo test ... -- --nocapture` so the \
         diagnostics and report path are visible in the CI log."
    );

    // --- Hard gates (after writing diagnostics so failures keep the report).
    assert!(
        cd.is_finite() && cd > 0.0,
        "drag coefficient must be finite and positive, got {cd}"
    );
    // 8 % acceptance bound absorbs snappy sphere discretization and wake
    // resolution at Re = 100; the 5 % ideal target is reported above.
    common::assert_rel(
        cd,
        REFERENCE_CD,
        CD_ACCEPT_REL_TOLERANCE,
        &format!(
            "sphere C_D vs Clift–Grace–Weber reference (computed error {:.2} %)",
            100.0 * cd_relative_error
        ),
    );

    assert!(
        drag_force > 0.0 && drag_force.is_finite(),
        "drag force along +x must be positive, got {drag_force}"
    );
    // forces.dat integrates the same wall pressure/viscous fields as
    // forceCoeffs; 2 % covers reference-quantity formatting and integration
    // roundoff.
    common::assert_rel(
        cd_from_force,
        cd,
        CD_FORCE_CONSISTENCY_REL_TOLERANCE,
        &format!("sphere C_D from forces.dat ({cd_from_force:.4}) vs coefficients.dat ({cd:.4})"),
    );
    assert!(cl.is_finite(), "lift coefficient must be finite, got {cl}");
    // Symmetry is a bound around zero scaled by drag; 2 % covers mesh
    // asymmetry and accumulation roundoff.
    assert!(
        approx::abs_diff_eq!(cl, 0.0, epsilon = LIFT_REL_TOLERANCE * cd.abs()),
        "symmetry sanity: |C_L| = {:.4e} exceeds 2 % of C_D {:.4e}",
        cl.abs(),
        cd.abs()
    );
    assert!(
        approx::abs_diff_eq!(
            lift_force,
            0.0,
            epsilon = LIFT_REL_TOLERANCE * drag_force.abs()
        ),
        "symmetry sanity: |lift force| = {:.4e} N exceeds 2 % of drag force {:.4e} N",
        lift_force.abs(),
        drag_force.abs()
    );
    assert!(
        approx::abs_diff_eq!(
            side_force,
            0.0,
            epsilon = LIFT_REL_TOLERANCE * drag_force.abs()
        ),
        "symmetry sanity: |side force| = {:.4e} N exceeds 2 % of drag force {:.4e} N",
        side_force.abs(),
        drag_force.abs()
    );

    assert!(
        inlet_flow > 0.0 && outlet_flow > 0.0,
        "inlet/outlet volumetric fluxes must be non-zero, got {inlet_flow} and {outlet_flow} m³/s"
    );
    // ±1 %: SIMPLE conserves flux discretely; bound covers patch-field
    // interpolation and triangle-fan integration roundoff.
    common::assert_rel(
        inlet_flow,
        outlet_flow,
        MASS_CONSERVATION_REL_TOLERANCE,
        &format!(
            "sphere mass conservation (inlet flux {inlet_flow:.6e}, \
             outlet flux {outlet_flow:.6e} m³/s)"
        ),
    );

    assert!(
        !summary.y_plus.is_empty(),
        "yPlus.dat must supply at least one wall patch y+ entry"
    );
    let part_y_plus = part_y_plus.unwrap_or_else(|| {
        panic!(
            "yPlus.dat must report the sphere wall patch 'part'; got {:?}",
            summary
                .y_plus
                .iter()
                .map(|stats| stats.patch.as_str())
                .collect::<Vec<_>>()
        )
    });
    assert!(
        part_y_plus.average.is_finite() && part_y_plus.average > 0.0,
        "wall patch 'part' average y+ must be finite and positive, got {}",
        part_y_plus.average
    );
}

/// Ungated geometry/STL/case-consistency/plan/write checks for the sphere
/// benchmark (runs without `test-openfoam` or gmsh).
#[test]
fn sphere_geometry_import_and_plan_write_without_openfoam() {
    let root = temp_dir();
    let stl_path = root.path().join("sphere.stl");
    let geometry = sphere_geometry(&stl_path);
    let expected_triangles = 20 * 4usize.pow(ICOSPHERE_SUBDIVISIONS);
    let expected_vertices = 10 * 4usize.pow(ICOSPHERE_SUBDIVISIONS) + 2;
    assert_eq!(geometry.faces.len(), 1, "sphere is one geometry face");
    assert_eq!(geometry.faces[0].id, 1);
    assert_eq!(geometry.faces[0].positions.len(), expected_vertices);
    assert_eq!(geometry.faces[0].triangles.len(), expected_triangles);

    // Independent M1-22 check of the written STL file (watertight, merged
    // vertex count, outward positive volume).
    let (_, triangles, report) =
        load_checked_stl(&stl_path, 1.0).expect("written sphere STL passes M1-22 checks");
    assert_eq!(triangles.len(), expected_triangles);
    assert_eq!(report.n_triangles, expected_triangles);
    assert_eq!(report.n_vertices, expected_vertices);
    assert_eq!(report.open_edges, 0);
    assert_eq!(report.nonmanifold_edges, 0);
    assert_eq!(report.inconsistent_edges, 0);
    assert_eq!(report.degenerate_triangles, 0);
    assert!(report.signed_volume > 0.0);
    // Level-3 icosphere inscribed chordal volume is within ~0.4% below the
    // exact sphere; 1 % relative bound covers the chordal deficit.
    let sphere_volume = 4.0 / 3.0 * std::f64::consts::PI * SPHERE_RADIUS.powi(3);
    assert_relative_eq!(report.signed_volume, sphere_volume, max_relative = 0.01);

    // Resolved-fluid consistency: case TOML -> resolve_fluid -> U = Re·ν/d ->
    // regenerated case BC/reference velocity.
    let config = sphere_case_config();
    common::assert_rel(
        config.inlet_velocity,
        REYNOLDS * config.fluid.nu / SPHERE_DIAMETER,
        1.0e-12,
        "sphere U = Re·ν/d derived from resolved FluidProperties",
    );
    common::assert_rel(
        config.dynamic_pressure,
        0.5 * config.fluid.rho * config.inlet_velocity * config.inlet_velocity,
        1.0e-12,
        "sphere dynamic pressure ½ρU² from resolved FluidProperties",
    );
    let inlet = sphere_inlet_velocity(&config.case);
    common::assert_rel(
        inlet[0],
        config.inlet_velocity,
        1.0e-12,
        "sphere generated case velocity matches resolved-derived U",
    );
    assert_eq!(inlet[1], 0.0);
    assert_eq!(inlet[2], 0.0);

    // Plan and write the complete OpenFOAM case into a tempdir with no tools.
    let loaded = LoadedCase {
        case: config.case.clone(),
        path: PathBuf::from("sphere_drag_re100.toml"),
        dir: PathBuf::from("."),
    };
    let plan = plan_sphere_case(&loaded, &geometry, &config);
    let case_dir = root.path().join("openfoam");
    write_case(&plan, &loaded.case, &geometry, &case_dir)
        .expect("write_case must assemble the sphere case without OpenFOAM");
    for relative in [
        "system/blockMeshDict",
        "system/snappyHexMeshDict",
        "system/controlDict",
        "0/U",
        "0/p",
        "constant/triSurface/geometry.stl",
        "case.toml",
    ] {
        let path = case_dir.join(relative);
        assert!(path.is_file(), "write_case must create {}", path.display());
    }
    let exported = case_dir.join("constant/triSurface/geometry.stl");
    let (_, exported_triangles, exported_report) =
        load_checked_stl(&exported, 1.0).expect("exported sphere STL passes M1-22 checks");
    assert_eq!(exported_triangles.len(), expected_triangles);
    assert_eq!(exported_report.open_edges, 0);
    assert_eq!(exported_report.n_triangles, expected_triangles);
    assert!(exported_report.signed_volume > 0.0);
}
