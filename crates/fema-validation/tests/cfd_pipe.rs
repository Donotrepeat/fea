//! Benchmark: laminar flow in a square duct (Poiseuille) — task M5-20
//! (spec §13.1).
//!
//! # Case
//!
//! A straight square duct of length `L = 2 m` and hydraulic diameter
//! `D_h = 0.02 m` (square side `a = D_h`) is run as an *internal* CFD case
//! (decision D11: the part is the closed surface; the cavity is the fluid).
//! The geometry is built directly as a six-face watertight [`GeometryModel`]
//! box: the two cap faces are the `inlet` (`x = 0`) and `outlet` (`x = L`)
//! groups, the four lateral faces are left ungrouped and fold into the
//! internal leftover `walls` patch (plan_case reserves the name `walls`, so no
//! wall BC group is declared). Air is resolved at runtime through
//! `fema_cfd::resolve_fluid` (the M5-07 `air` preset: `rho = 1.2 kg/m³`,
//! `nu = 1.516e-5 m²/s`), laminar, `Re = rho·U_bulk·D_h/nu = 500` (hence
//! `U_bulk = Re·nu/D_h = 0.379 m/s`), uniform velocity inlet and static
//! pressure outlet `0 Pa`. The generated case velocity is derived from the
//! resolved `nu` so the case and assertions cannot drift from the fluid preset.
//!
//! `L = 1 m` is the task's nominal length; the context explicitly recommends
//! `L = 2 m` so the entrance length (`0.05·Re·D_h = 0.05·500·0.02 = 0.5 m`,
//! i.e. `25·D_h`) is well behind the probe region. We use `L = 2 m`
//! (`L/D_h = 100 = 4·(entrance length/D_h)`) and probe the second half
//! `x ∈ [L/2, L]`.
//!
//! # Analytical references and deviations from the task text
//!
//! * Fully developed square-duct centerline ratio: the exact Fourier-series
//!   solution gives `U_max / U_bulk = 2.0963`. (The task text cites `1.795`;
//!   that is not the square-duct value — asserting `1.795 ± 5 %` would reject
//!   the true Poiseuille profile. We assert `2.096 ± 5 %`.)
//! * Square-duct friction constant: `f_Fanning·Re = 14.227` is the *Fanning*
//!   Poiseuille number; the Darcy–Weisbach pressure-drop formula
//!   `Δp = f_D·(L/D_h)·ρU_bulk²/2` uses the Darcy factor
//!   `f_D = 4·f_Fanning = 56.908/Re`. (The task text cites `14.227/Re` in
//!   the Darcy formula, which is a factor 4 too small.) We assert the
//!   physically correct Darcy reference within ±8 %.
//! * The inlet profile is uniform (fema's `velocity_inlet` BC is a uniform
//!   `fixedValue`), so `CfdSummary::pressure_drop` over the full inlet–outlet
//!   length includes the laminar entrance pressure defect (kinetic-profile
//!   redistribution plus extra entrance dissipation). For a uniform inlet the
//!   asymptotic incremental pressure defect is the Hagenbach factor
//!   `Δp_entrance = K(∞)·q` with `q = ½ρU_bulk²`. The Steinke & Kandlikar
//!   rectangular-duct correlation gives `K(∞) = 0.6796 + 1.2197α + 3.3089α²
//!   − 9.5921α³ + 8.9089α⁴ − 2.9959α⁵`; at square aspect ratio `α = 1` this is
//!   `K(∞) = 1.529`. Since `L/D_h = 100` is four entrance lengths
//!   (`0.05·Re = 25`), the entrance-inclusive reference is
//!   `Δp_ref = Δp_fd + 1.529·q` (about 13.4 % above `Δp_fd` here, as
//!   `Δp_fd = f_D·(L/D_h)·q = 11.382·q`). The benchmark gates the fully
//!   developed second-half gradient against `Δp_fd` within ±8 % and gates the
//!   imported `CfdSummary::pressure_drop` against `Δp_ref` within ±15 %
//!   (rationale in the Tolerances section).
//!
//! # Mesh choice and runtime budget
//!
//! The task text suggests `background_size = 0.05 m`, which is 2.5× larger
//! than the duct width and yields an unresolved cross-section. We instead
//! resolve the duct with a small background mesh plus one level of surface
//! refinement and 3 boundary layers (`first_layer_thickness = 0.4 mm`):
//!
//! | level  | background | surface level | duct cells across (base → level-1 wall) | layers |
//! |--------|------------|---------------|------------------------------------------|--------|
//! | coarse | 6 mm       | `[1, 1]`      | 20/6 ≈ 3.33 → 20/3 ≈ 6.67                | 3 |
//! | fine   | 4.5 mm     | `[1, 1]`      | 20/4.5 ≈ 4.44 → 20/2.25 ≈ 8.89            | 3 |
//!
//! The background sizes deliberately do not divide `D_h = 20 mm` (no
//! surface-aligned grid degeneracy: snappy cuts/snaps the walls cleanly), and
//! `surface_level = [1, 1]` (feature edges stay at level 1 as well) refines
//! the walls and caps with one halving of the cell size; together with the 3
//! boundary layers this resolves the cross-section into roughly 7–9
//! surface-refined cells across each side plus the boundary-layer cells while
//! keeping both meshes in the ~50–100 k cell class.
//! Both use 500 steady SIMPLE iterations with `residualControl = 1e-4` (the
//! solver stops early once the initial residuals of `U` and `p` fall below
//! `1e-4`). Residual convergence is checked and reported; if the iteration
//! cap is reached first the test logs why it did not reach `1e-4` instead of
//! silently ignoring it, and the diagnostic report file records the same
//! explanation.
//!
//! # Diagnostics
//!
//! The comparison table, analytical references, residual notes and refinement
//! comparison are printed and also written to `benchmark_report.txt` in the
//! test's temporary work directory (its path is printed). M5-22 CI runs this
//! gated benchmark with `cargo test ... -- --nocapture` so the console output
//! and the report path are visible in the passing CI log.
//!
//! The gated run is expected to finish under the 10-minute CI budget in
//! release mode. The numerical assertions are unrun locally (this environment
//! has no OpenFOAM); feature-on / missing-tool still fails clearly via
//! [`fema_testkit::require_tool`].
//!
//! # Tolerances
//!
//! * Centerline `U_max/U_bulk`: ±5 % (task acceptance; absorbs mesh
//!   discretization and the residual entrance development at `x = L/2`).
//! * Fully developed pressure drop vs Darcy–Poiseuille: ±8 % (task
//!   acceptance bound; both coarse and fine meshes must pass, and the
//!   refinement is logged as improved or non-monotone since CFD convergence
//!   can be noisy).
//! * Entrance-inclusive `CfdSummary::pressure_drop` vs
//!   `Δp_fd + K(∞)·q`: ±15 % of the reference. The band covers the ±8 %
//!   mesh-discretization allowance on the friction term (`≈±0.91·q` at
//!   `L/D_h = 100`), uncertainty in the empirical `K(∞) = 1.529` correlation,
//!   and near-inlet polyhedral/BC resolution; a separate physical sanity
//!   check requires `summary.pressure_drop ≥ Δp_fd` measured on the same run.
//! * Mass conservation inlet vs outlet flux: ±1 % (task acceptance; the
//!   discrete SIMPLE continuity equation conserves flux globally, the bound
//!   covers patch-field interpolation and integration round-off).
//! * Residual convergence: `1e-4` (`residualControl`; logged, with an
//!   explicit note if the iteration cap is hit first).

use std::fmt::Write as _;
use std::path::PathBuf;

use fema_cfd::{
    CfdPlan, FluidProperties, PatchKind, import_results, plan_case, resolve_fluid, run_case,
    write_case,
};
use fema_core::case::{BcSpec, Case};
use fema_core::progress::RunContext;
use fema_core::{Aabb, LoadedCase, Vec3};
use fema_geometry::model::{GeoFace, GeometryModel};
use fema_geometry::stl::check_watertight;
use fema_post::summary::Summary;
use fema_post::{Field, PRESSURE, ResultMesh, ResultSet, UnstructuredMesh, VELOCITY};

mod common;

/// Duct length [m] (task's context: use 2 m so the probe is fully developed).
const LENGTH: f64 = 2.0;
/// Hydraulic diameter of the square duct [m] (side length is also `D_H`).
const D_H: f64 = 0.02;
/// Reynolds number based on `D_H` and `U_bulk` [-].
const REYNOLDS: f64 = 500.0;
/// Relative tolerance on the centerline/bulk velocity ratio [-].
const TOL_CENTERLINE: f64 = 0.05;
/// Relative tolerance on the fully developed pressure drop [-].
const TOL_PRESSURE_DROP: f64 = 0.08;
/// Relative tolerance on the entrance-inclusive `CfdSummary::pressure_drop`
/// against `Δp_fd + K(∞)·q` [-]. ±15 % accommodates the ±8 % discretization
/// allowance on the friction term (~±0.91 q at L/D_h = 100), empirical
/// uncertainty of the Hagenbach factor K(∞) = 1.529, and near-inlet
/// snappy/BC resolution.
const TOL_SUMMARY_PRESSURE_DROP: f64 = 0.15;
/// Relative tolerance on inlet/outlet mass-flow balance [-].
const TOL_MASS: f64 = 0.01;
/// Steady `residualControl` target [-].
const RESIDUAL_TOLERANCE: f64 = 1.0e-4;
/// Maximum steady SIMPLE iterations per case [-].
const SOLVER_ITERATIONS: u32 = 500;

/// Exact Fourier-series square-duct centerline/bulk velocity ratio
/// `U_max/U_bulk = 2.0963` (fully developed laminar Poiseuille flow). The
/// task text's `1.795` is not the square-duct value and was not used; see the
/// module docs.
const SQUARE_DUCT_CENTERLINE_RATIO: f64 = 2.096;
/// Square-duct Poiseuille number `f_Fanning·Re = 14.227` (well-known exact
/// value; task text constant).
const SQUARE_DUCT_FANNING_F_RE: f64 = 14.227;
/// Darcy friction factor product `f_D·Re = 4·f_Fanning·Re = 56.908`.
const SQUARE_DUCT_DARCY_F_RE: f64 = 4.0 * SQUARE_DUCT_FANNING_F_RE;
/// Square-duct Hagenbach (incremental entrance pressure defect) factor
/// `K(∞)` in `Δp_entrance = K(∞)·q` for `q = ½ρU_bulk²` and a uniform inlet.
/// Steinke & Kandlikar (2005) rectangular-duct correlation, evaluated at
/// square aspect ratio `α = 1`:
/// `0.6796 + 1.2197 + 3.3089 − 9.5921 + 8.9089 − 2.9959 = 1.529`.
/// At `L/D_h = 100` (four entrance lengths) the defect has reached `K(∞)`.
const SQUARE_DUCT_HAGENBACH_FACTOR: f64 = 1.529;
/// Placeholder inlet velocity [m/s] used only to parse a probe TOML so that
/// `resolve_fluid` can read the `[cfd] fluid = "air"` preset; the real case is
/// regenerated with `U_bulk = Re·ν/D_h` derived from the resolved fluid.
const PROBE_INLET_SPEED: f64 = 1.0;

/// One mesh level of the two-mesh study.
#[derive(Debug, Clone, Copy)]
struct MeshLevel {
    /// Label used in the printed comparison table.
    label: &'static str,
    /// `[cfd.mesh] background_size` [m].
    background_size: f64,
    /// `[cfd.mesh] surface_level` `[min, max]`.
    surface_level: [u32; 2],
    /// `[cfd.mesh] layers` boundary-layer count.
    layers: u32,
    /// `[cfd.mesh] first_layer_thickness` [m] (absolute sizing).
    first_layer_thickness: f64,
}

/// Coarse mesh: 6 mm background (`20/6 ≈ 3.33` base cells across the 20 mm
/// duct) with one level of wall surface refinement (3 mm near walls,
/// `20/3 ≈ 6.67` cells) and 3 layers.
const COARSE: MeshLevel = MeshLevel {
    label: "coarse",
    background_size: 0.006,
    surface_level: [1, 1],
    layers: 3,
    first_layer_thickness: 0.0004,
};

/// Fine mesh: 4.5 mm background (`20/4.5 ≈ 4.44` base cells across the duct)
/// with the same one level of wall refinement (2.25 mm near walls,
/// `20/2.25 ≈ 8.89` cells) and 3 layers. This is the second refinement of
/// the two-mesh study within the CI cell/time budget.
const FINE: MeshLevel = MeshLevel {
    label: "fine",
    background_size: 0.0045,
    surface_level: [1, 1],
    layers: 3,
    first_layer_thickness: 0.0004,
};

/// Per-mesh measurements and pass/fail diagnostics from one OpenFOAM run.
#[derive(Debug, Clone)]
struct DuctMetrics {
    /// Mesh-level label.
    label: &'static str,
    /// Number of volume cells reported by `checkMesh`.
    cells: u64,
    /// Executed SIMPLE iterations.
    iterations: u64,
    /// Last reported maximum field residual [-].
    last_residual: f64,
    /// Whether `residualControl` was satisfied.
    converged: bool,
    /// Residual convergence note (or the explicit iteration-cap explanation).
    residual_note: String,
    /// Interpolated fully developed centerline axial velocity [m/s].
    centerline_speed: f64,
    /// Centerline/bulk velocity ratio `U_max/U_bulk` [-].
    centerline_ratio: f64,
    /// Relative error of the centerline ratio against the analytical value.
    centerline_error: f64,
    /// Fully developed pressure drop over `L`, from the second-half pressure
    /// gradient [Pa].
    delta_p_fully_developed: f64,
    /// Relative error of the fully developed pressure drop against the
    /// analytical Darcy–Poiseuille reference.
    pressure_drop_error: f64,
    /// Imported `CfdSummary::pressure_drop` (inlet − outlet, includes entrance
    /// development pressure defect) [Pa].
    summary_pressure_drop: f64,
    /// Relative error of `CfdSummary::pressure_drop` against the
    /// entrance-inclusive reference `Δp_fd + K(∞)·q` [-].
    summary_pressure_drop_error: f64,
    /// Volumetric inlet flow rate [m³/s].
    inlet_flow: f64,
    /// Volumetric outlet flow rate [m³/s].
    outlet_flow: f64,
    /// Relative inlet/outlet flow imbalance `|Q_out − Q_in| / Q_in` [-].
    mass_imbalance: f64,
}

/// Builds the six-face watertight box surface `[0, L] × [0, d] × [0, d]` as
/// a [`GeometryModel`].
///
/// Face ids are sorted and map to the internal-flow patches as follows:
/// `1` = `inlet` (`x = 0`, outward normal `-x`), `2` = `outlet` (`x = L`,
/// outward normal `+x`), and `3..=6` = the four lateral walls (left ungrouped,
/// folding into the leftover `walls` patch). All faces share exactly equal
/// corner coordinates so the STL watertightness check merges the seams, and
/// the outward-consistent winding makes every shared edge traverse in
/// opposite directions.
fn duct_geometry(length: f64, width: f64) -> GeometryModel {
    let corners: [Vec3; 8] = [
        [0.0, 0.0, 0.0],
        [length, 0.0, 0.0],
        [length, width, 0.0],
        [0.0, width, 0.0],
        [0.0, 0.0, width],
        [length, 0.0, width],
        [length, width, width],
        [0.0, width, width],
    ];
    let cap_area = width * width;
    let wall_area = length * width;
    // (face id, corner indices, area): outward normals verified by the right-
    // hand rule (same orientation as the cube fixture in fema-cfd's tests).
    let quads: [(u32, [usize; 4], f64); 6] = [
        (1, [0, 4, 7, 3], cap_area),  // x = 0, normal -x (inlet)
        (2, [1, 2, 6, 5], cap_area),  // x = L, normal +x (outlet)
        (3, [0, 3, 2, 1], wall_area), // z = 0, normal -z
        (4, [4, 5, 6, 7], wall_area), // z = d, normal +z
        (5, [0, 1, 5, 4], wall_area), // y = 0, normal -y
        (6, [2, 3, 7, 6], wall_area), // y = d, normal +y
    ];
    let faces = quads
        .into_iter()
        .map(|(id, corner_ids, area)| GeoFace {
            id,
            area,
            positions: corner_ids.iter().map(|&index| corners[index]).collect(),
            triangles: vec![[0, 1, 2], [0, 2, 3]],
            adjacent_volumes: vec![1],
        })
        .collect();
    GeometryModel {
        source: PathBuf::from("duct.stl"),
        bbox: Aabb {
            min: [0.0, 0.0, 0.0],
            max: [length, width, width],
        },
        faces,
        volumes: vec![1],
        edges: Vec::new(),
        vertices: Vec::new(),
    }
}

/// Builds the internal-flow laminar case TOML for one mesh level.
fn duct_case_toml(level: &MeshLevel, u_bulk: f64) -> String {
    let cx = LENGTH / 2.0;
    let cy = D_H / 2.0;
    let cz = D_H / 2.0;
    format!(
        r#"
[case]
name = "square_duct_poiseuille_{label}"
analysis = "cfd.incompressible.steady"

[geometry]
file = "duct.stl"

[groups]
inlet = {{ faces = [1] }}
outlet = {{ faces = [2] }}

[cfd]
type = "internal"
fluid = "air"
turbulence = "laminar"
location_in_mesh = [{cx:.6}, {cy:.6}, {cz:.6}]

[cfd.mesh]
background_size = {background:.6}
surface_level = [{min_level}, {max_level}]
layers = {layers}
expansion_ratio = 1.2
first_layer_thickness = {first_layer:.6}

[solver]
iterations = {iterations}
residual_tolerance = {residual_tolerance:.6}

[[bc]]
type = "velocity_inlet"
group = "inlet"
velocity = [{u_bulk:.12}, 0.0, 0.0]

[[bc]]
type = "pressure_outlet"
group = "outlet"
pressure = 0.0
"#,
        label = level.label,
        cx = cx,
        cy = cy,
        cz = cz,
        background = level.background_size,
        min_level = level.surface_level[0],
        max_level = level.surface_level[1],
        layers = level.layers,
        first_layer = level.first_layer_thickness,
        iterations = SOLVER_ITERATIONS,
        residual_tolerance = RESIDUAL_TOLERANCE,
        u_bulk = u_bulk,
    )
}

/// A borrowed result mesh's internal unstructured grid and the step fields
/// needed by the sampling helpers.
struct MeshData<'a> {
    /// Internal volume mesh.
    mesh: &'a UnstructuredMesh,
    /// Step fields (`final`).
    fields: &'a [Field],
}

/// Centroid [m] of one cell of an [`UnstructuredMesh`], or `None` when its
/// connectivity is malformed or empty.
fn cell_centroid(mesh: &UnstructuredMesh, cell: usize) -> Option<Vec3> {
    let start = *mesh.offsets.get(cell)? as usize;
    let end = *mesh.offsets.get(cell + 1)? as usize;
    let conn = mesh.connectivity.get(start..end)?;
    if conn.is_empty() {
        return None;
    }
    let mut sum = [0.0_f64; 3];
    for &index in conn {
        let point = *mesh.points.get(index as usize)?;
        for axis in 0..3 {
            sum[axis] += point[axis];
        }
    }
    let n = conn.len() as f64;
    Some([sum[0] / n, sum[1] / n, sum[2] / n])
}

/// Position of field entity `entity` (point coordinate or cell centroid).
fn entity_position(mesh: &UnstructuredMesh, basis: common::FieldBasis, entity: usize) -> Vec3 {
    if basis.is_point() {
        mesh.points[entity]
    } else {
        cell_centroid(mesh, entity).unwrap_or_else(|| {
            panic!("cell {entity} has malformed connectivity; cannot compute its centroid")
        })
    }
}

/// Extracts the `final` step's internal mesh and fields.
fn final_step_data(result: &ResultSet) -> MeshData<'_> {
    let step = result
        .steps
        .iter()
        .find(|step| step.id == "final")
        .or_else(|| result.steps.last())
        .expect("CFD result has at least one step");
    let ResultMesh::Unstructured { internal, .. } = &result.mesh else {
        panic!("CFD result must carry ResultMesh::Unstructured");
    };
    MeshData {
        mesh: internal,
        fields: &step.fields,
    }
}

/// Inverse-distance-weighted scalar interpolation at `query` from the `k`
/// nearest finite samples. Uses inverse-distance-squared weights; returns the
/// exact sample value when `query` coincides with a sample.
fn idw_at(query: Vec3, samples: &[(Vec3, f64)], k: usize) -> Option<f64> {
    if samples.is_empty() || k == 0 {
        return None;
    }
    let mut nearest: Vec<(f64, f64)> = Vec::with_capacity(k + 1);
    for &(position, value) in samples {
        if !value.is_finite() {
            continue;
        }
        let d2 = (position[0] - query[0]).powi(2)
            + (position[1] - query[1]).powi(2)
            + (position[2] - query[2]).powi(2);
        if d2 <= 1.0e-18 {
            return Some(value);
        }
        if nearest.len() < k {
            nearest.push((d2, value));
            nearest.sort_by(|a, b| a.0.total_cmp(&b.0));
        } else if d2 < nearest[k - 1].0 {
            nearest[k - 1] = (d2, value);
            nearest.sort_by(|a, b| a.0.total_cmp(&b.0));
        }
    }
    if nearest.is_empty() {
        return None;
    }
    let mut weight_sum = 0.0;
    let mut value_sum = 0.0;
    for (d2, value) in nearest {
        let weight = 1.0 / d2;
        weight_sum += weight;
        value_sum += weight * value;
    }
    Some(value_sum / weight_sum)
}

/// Maximum fully developed centerline axial velocity [m/s] in the second half
/// `x ∈ [L/2, L]`.
///
/// The `U` point (or cell) field is sampled at a sequence of centerline
/// stations `(x, D/2, D/2)` in the second half using inverse-distance
/// interpolation from the nearest 8 mesh entities, then the maximum station
/// value is returned. Interpolation avoids the grid-offset bias of reading a
/// single nearest vertex (the square-duct profile is peaked at the
/// centerline and drops ~7 % only 10 % of the width off centre).
fn centerline_speed(result: &ResultSet, length: f64, width: f64) -> f64 {
    let data = final_step_data(result);
    let (u, basis) = common::find_field(
        data.fields,
        data.mesh,
        VELOCITY,
        3,
        "square-duct final step",
    );
    let n_entities = u.n_entities();
    let half = 0.5 * length;
    let mut samples = Vec::new();
    for entity in 0..n_entities {
        let position = entity_position(data.mesh, basis, entity);
        // Keep only the second half to bound the nearest-neighbour scan.
        if position[0] >= half && position[0] <= length {
            let velocity = u.get(entity);
            assert_eq!(
                velocity.len(),
                3,
                "{VELOCITY} field entry {entity} has {} components, expected 3",
                velocity.len()
            );
            samples.push((position, velocity[0]));
        }
    }
    assert!(
        !samples.is_empty(),
        "no {VELOCITY} field entities found in the second half of the duct"
    );
    let y = 0.5 * width;
    let z = 0.5 * width;
    // 20 stations from x = L/2 to x = 0.95 L (well clear of the outlet cap).
    let mut max_speed = f64::NEG_INFINITY;
    for station in 0..20 {
        let fraction = 0.5 + 0.45 * (station as f64) / 19.0;
        let query = [fraction * length, y, z];
        let speed = idw_at(query, &samples, 8).unwrap_or_else(|| {
            panic!("no finite {VELOCITY} samples near centerline station {query:?}")
        });
        if speed > max_speed {
            max_speed = speed;
        }
    }
    max_speed
}

/// Least-squares linear fit `p(x) = a + b·x` over the fully developed second
/// half, returning the pressure drop `Δp_fd = −b·L` [Pa] scaled to the full
/// duct length `L`.
///
/// In a fully developed duct the static pressure is independent of the
/// transverse coordinates and linear in `x`; regressing the imported volume
/// `p` field over stations in `[0.55 L, 0.95 L]` recovers
/// `dp/dx = −f_D·(1/D_h)·ρU_bulk²/2` without the inlet development excess
/// that is included in the inlet-to-outlet `CfdSummary::pressure_drop`.
fn fully_developed_pressure_drop(result: &ResultSet, length: f64) -> f64 {
    let data = final_step_data(result);
    let (p, basis) = common::find_field(
        data.fields,
        data.mesh,
        PRESSURE,
        1,
        "square-duct final step",
    );
    let n_entities = p.n_entities();
    let x_lo = 0.55 * length;
    let x_hi = 0.95 * length;
    let mut n = 0.0_f64;
    let mut sx = 0.0_f64;
    let mut sy = 0.0_f64;
    let mut sxx = 0.0_f64;
    let mut sxy = 0.0_f64;
    for entity in 0..n_entities {
        let position = entity_position(data.mesh, basis, entity);
        if !(x_lo..=x_hi).contains(&position[0]) {
            continue;
        }
        let value = p.get(entity)[0];
        if !value.is_finite() {
            continue;
        }
        let x = position[0];
        n += 1.0;
        sx += x;
        sy += value;
        sxx += x * x;
        sxy += x * value;
    }
    assert!(
        n >= 4.0,
        "not enough pressure samples in the fully developed region ({n})"
    );
    let denominator = n * sxx - sx * sx;
    assert!(
        denominator > 0.0,
        "pressure samples in the fully developed region are degenerate"
    );
    let slope = (n * sxy - sx * sy) / denominator;
    let drop = -slope * length;
    assert!(
        drop.is_finite() && drop > 0.0,
        "fully developed pressure drop must be positive and finite, got {drop}"
    );
    drop
}

/// Volumetric flow magnitude [m³/s] through a boundary patch, using the
/// shared triangle-fan signed net flux helper (`|∫ U·n dA|`).
#[track_caller]
fn patch_volumetric_flow(result: &ResultSet, patch_name: &str) -> f64 {
    let patch = common::find_result_patch(result, patch_name);
    let flux = common::patch_volume_flux(patch, VELOCITY);
    assert!(
        flux > 0.0,
        "patch '{patch_name}' integrated flow rate must be positive, got {flux}"
    );
    flux
}

/// Reports the residual convergence state for one mesh run. Asserts the
/// last-iteration residuals satisfy `residual_tolerance` when
/// `summary.converged` is set, and logs an explicit note explaining the
/// iteration-cap outcome when it is not (task M5-20 acceptance: convergence
/// to `1e-4`, else mark why in the log).
fn report_residuals(level: &str, summary: &fema_post::CfdSummary) -> (bool, f64, String) {
    let Some((iteration, values)) = summary.residual_history.last() else {
        panic!("[{level}] solver produced no residual history");
    };
    assert!(
        !values.is_empty(),
        "[{level}] residual history at iteration {iteration} is empty"
    );
    let (worst_field, max_residual) = values
        .iter()
        .map(|(field, value)| (field.as_str(), *value))
        .fold(
            ("", f64::NEG_INFINITY),
            |(worst_name, worst), (name, value)| {
                if value > worst {
                    (name, value)
                } else {
                    (worst_name, worst)
                }
            },
        );
    assert!(
        max_residual.is_finite(),
        "[{level}] non-finite residual at iteration {iteration}: {values:?}"
    );
    let note = if summary.converged {
        let note = format!(
            "[{level}] residuals converged: iteration {iteration}, worst initial residual \
             {worst_field} = {max_residual:.3e} <= {RESIDUAL_TOLERANCE:.1e}"
        );
        // 1e-9 relative slack absorbs log-formatting/parsing roundoff at the
        // 1e-4 residualControl threshold.
        assert!(
            max_residual <= RESIDUAL_TOLERANCE * (1.0 + 1.0e-9),
            "[{level}] summary.converged is set but worst last residual {max_residual:.3e} \
             exceeds residualControl {RESIDUAL_TOLERANCE:.1e}"
        );
        note
    } else {
        format!(
            "[{level}] NOTE: residuals did NOT reach {RESIDUAL_TOLERANCE:.1e} within \
             {SOLVER_ITERATIONS} iterations (solver ran {} iterations); last iteration \
             {iteration} worst initial residual is {worst_field} = {max_residual:.3e}. \
             Continuing: the iteration cap was reached before residualControl triggered.",
            summary.iterations
        )
    };
    (summary.converged, max_residual, note)
}

/// Resolved fluid properties and analytical reference quantities derived from
/// the generated case TOML through `resolve_fluid` (single source of truth for
/// `U_bulk`, dynamic pressure and pressure-drop references).
struct DuctFlow {
    /// Resolved fluid properties (air preset from the case `[cfd]` section).
    fluid: FluidProperties,
    /// Bulk/inlet velocity `Re·ν/D_h` [m/s].
    u_bulk: f64,
    /// Darcy friction factor `f_D = 56.908/Re` [-].
    darcy_f: f64,
    /// Dynamic pressure `q = ½ρU_bulk²` [Pa].
    dynamic_pressure: f64,
    /// Fully developed Darcy–Poiseuille drop `f_D·(L/D_h)·q` [Pa].
    delta_p_fully_developed: f64,
    /// Entrance-inclusive reference `Δp_fd + K(∞)·q` [Pa].
    delta_p_entrance_inclusive: f64,
}

/// Extracts the generated `inlet` velocity-inlet vector from a duct case.
#[track_caller]
fn duct_inlet_velocity(case: &Case) -> Vec3 {
    case.bcs
        .iter()
        .find_map(|bc| match bc {
            BcSpec::VelocityInlet {
                group, velocity, ..
            } if group.as_deref() == Some("inlet") => Some(*velocity),
            _ => None,
        })
        .expect("generated duct case must contain a velocity_inlet BC for group 'inlet'")
}

/// Builds and parses the duct case TOML for one mesh level at `u_bulk`.
#[track_caller]
fn duct_loaded_case(level: &MeshLevel, u_bulk: f64) -> LoadedCase {
    let toml = duct_case_toml(level, u_bulk);
    let case = Case::from_toml_str(&toml).unwrap_or_else(|error| {
        panic!(
            "[{}] generated case TOML does not parse: {error}",
            level.label
        )
    });
    LoadedCase {
        case,
        path: PathBuf::from(format!("cases/square_duct_{}.toml", level.label)),
        dir: PathBuf::from("cases"),
    }
}

/// Plans one duct mesh level and asserts the plan invariants shared by the
/// gated numerics and the ungated plan/write test.
#[track_caller]
fn plan_duct_case(
    loaded: &LoadedCase,
    geometry: &GeometryModel,
    level: &MeshLevel,
    flow: &DuctFlow,
) -> CfdPlan {
    let plan: CfdPlan = plan_case(loaded, geometry)
        .unwrap_or_else(|error| panic!("[{}] plan_case failed: {error}", level.label));
    assert_eq!(plan.solver, "simpleFoam", "steady incompressible solver");
    assert!(!plan.compressible && !plan.transient);
    assert!(plan.is_internal(), "square duct must be an internal case");
    assert!(
        plan.patches
            .iter()
            .any(|patch| patch.name == "inlet" && patch.kind == PatchKind::Inlet),
        "plan must carry the inlet surface patch"
    );
    assert!(
        plan.patches
            .iter()
            .any(|patch| patch.name == "outlet" && patch.kind == PatchKind::Outlet),
        "plan must carry the outlet surface patch"
    );
    assert!(
        plan.patches.iter().any(|patch| patch.name == "walls"
            && patch.kind == PatchKind::Wall
            && patch.faces.len() == 4),
        "plan must fold the four lateral walls into the leftover 'walls' patch"
    );
    // The plan reference velocity/fluid are copies of the resolved case data;
    // 1e-12 covers the 12-decimal TOML round-trip and f64 parse roundoff.
    common::assert_rel(
        plan.reference.velocity,
        flow.u_bulk,
        1.0e-12,
        &format!(
            "[{}] planned reference velocity vs resolved-fluid U_bulk",
            level.label
        ),
    );
    common::assert_rel(
        plan.fluid.rho,
        flow.fluid.rho,
        1.0e-12,
        &format!("[{}] planned fluid density vs resolved fluid", level.label),
    );
    common::assert_rel(
        plan.fluid.nu,
        flow.fluid.nu,
        1.0e-12,
        &format!(
            "[{}] planned fluid viscosity vs resolved fluid",
            level.label
        ),
    );
    plan
}

/// Resolves the case fluid through `fema_cfd::resolve_fluid`, derives
/// `U_bulk = Re·ν/D_h` and all analytical pressure references once, and checks
/// the regenerated case TOML carries the same fluid and inlet velocity.
fn resolve_duct_flow() -> DuctFlow {
    // Placeholder velocity only lets the probe TOML parse so `resolve_fluid`
    // can read `[cfd] fluid = "air"`; the final case is regenerated below with
    // the resolved-fluid-derived U_bulk (no duplicated air-preset constants).
    let probe_case = Case::from_toml_str(&duct_case_toml(&COARSE, PROBE_INLET_SPEED))
        .expect("generated probe case TOML must parse");
    let fluid =
        resolve_fluid(&probe_case).expect("air fluid preset must resolve for the probe case");
    let u_bulk = REYNOLDS * fluid.nu / D_H;

    let loaded = duct_loaded_case(&COARSE, u_bulk);
    let final_fluid =
        resolve_fluid(&loaded.case).expect("air fluid preset must resolve for the generated case");
    // Exact preset copy through the same TOML `[cfd]` section; 1e-12 covers
    // f64 parse/rounding roundoff.
    common::assert_rel(
        final_fluid.rho,
        fluid.rho,
        1.0e-12,
        "square-duct probe/final case fluid density consistency",
    );
    common::assert_rel(
        final_fluid.nu,
        fluid.nu,
        1.0e-12,
        "square-duct probe/final case fluid viscosity consistency",
    );
    let inlet_velocity = duct_inlet_velocity(&loaded.case);
    common::assert_rel(
        inlet_velocity[0],
        REYNOLDS * final_fluid.nu / D_H,
        1.0e-12,
        "square-duct generated inlet BC velocity matches resolved-fluid U_bulk",
    );
    assert_eq!(inlet_velocity[1], 0.0);
    assert_eq!(inlet_velocity[2], 0.0);

    let darcy_f = SQUARE_DUCT_DARCY_F_RE / REYNOLDS;
    let dynamic_pressure = 0.5 * fluid.rho * u_bulk * u_bulk;
    let delta_p_fully_developed = darcy_f * (LENGTH / D_H) * dynamic_pressure;
    let delta_p_entrance_inclusive =
        delta_p_fully_developed + SQUARE_DUCT_HAGENBACH_FACTOR * dynamic_pressure;
    DuctFlow {
        fluid,
        u_bulk,
        darcy_f,
        dynamic_pressure,
        delta_p_fully_developed,
        delta_p_entrance_inclusive,
    }
}

/// Runs one mesh level end to end (plan → write → solve → import) and returns
/// the measured Poiseuille metrics.
fn run_mesh_level(
    level: &MeshLevel,
    geometry: &GeometryModel,
    ctx: &RunContext,
    flow: &DuctFlow,
) -> DuctMetrics {
    let loaded = duct_loaded_case(level, flow.u_bulk);
    let plan = plan_duct_case(&loaded, geometry, level, flow);

    let dir = fema_testkit::temp_dir();
    write_case(&plan, &loaded.case, geometry, dir.path())
        .unwrap_or_else(|error| panic!("[{}] write_case failed: {error}", level.label));
    let info = run_case(&plan, dir.path(), ctx)
        .unwrap_or_else(|error| panic!("[{}] run_case failed: {error}", level.label));
    assert!(
        info.check_mesh.cells > 0,
        "[{}] checkMesh reported no cells",
        level.label
    );
    assert!(
        info.iterations > 0,
        "[{}] the solver ran no iterations",
        level.label
    );
    let result = import_results(&plan, dir.path(), &info)
        .unwrap_or_else(|error| panic!("[{}] import_results failed: {error}", level.label));
    let Summary::Cfd(summary) = &result.summary else {
        panic!("[{}] CFD import must produce Summary::Cfd", level.label);
    };
    let (converged, last_residual, residual_note) = report_residuals(level.label, summary);

    let centerline = centerline_speed(&result, LENGTH, D_H);
    let centerline_ratio = centerline / flow.u_bulk;
    let centerline_reference = SQUARE_DUCT_CENTERLINE_RATIO;
    let centerline_error = (centerline_ratio - centerline_reference).abs() / centerline_reference;

    let delta_p_fully_developed = fully_developed_pressure_drop(&result, LENGTH);
    let pressure_drop_error = (delta_p_fully_developed - flow.delta_p_fully_developed).abs()
        / flow.delta_p_fully_developed;
    let summary_pressure_drop = summary.pressure_drop.unwrap_or_else(|| {
        panic!(
            "[{}] internal CFD run must import pressure_drop",
            level.label
        )
    });
    assert!(
        summary_pressure_drop.is_finite() && summary_pressure_drop > 0.0,
        "[{}] CfdSummary::pressure_drop must be positive and finite, got {summary_pressure_drop}",
        level.label
    );
    let summary_pressure_drop_error = (summary_pressure_drop - flow.delta_p_entrance_inclusive)
        .abs()
        / flow.delta_p_entrance_inclusive;

    let inlet_flow = patch_volumetric_flow(&result, "inlet");
    let outlet_flow = patch_volumetric_flow(&result, "outlet");
    let mass_imbalance = (outlet_flow - inlet_flow).abs() / inlet_flow;

    DuctMetrics {
        label: level.label,
        cells: info.check_mesh.cells,
        iterations: summary.iterations,
        last_residual,
        converged,
        residual_note,
        centerline_speed: centerline,
        centerline_ratio,
        centerline_error,
        delta_p_fully_developed,
        pressure_drop_error,
        summary_pressure_drop,
        summary_pressure_drop_error,
        inlet_flow,
        outlet_flow,
        mass_imbalance,
    }
}

/// **Laminar square-duct Poiseuille benchmark** (task M5-20 acceptance, gated
/// by `test-openfoam`).
///
/// Runs the coarse and fine meshes, writes and prints a comparison report,
/// and asserts on **both** meshes:
///
/// 1. centerline `U_max/U_bulk` within ±5 % of `2.096` (fully developed
///    square-duct Fourier-series value, probed over the second half `x ≥ L/2`),
/// 2. fully developed pressure drop `Δp = f_D·(L/D_h)·ρU_bulk²/2` with
///    `f_D = 4·14.227/Re` (Fanning constant converted to Darcy) within ±8 %,
/// 3. entrance-inclusive `CfdSummary::pressure_drop` within ±15 % of
///    `Δp_fd + K(∞)·q` (`K(∞) = 1.529`, Steinke & Kandlikar square-duct
///    Hagenbach factor), and at least the fully developed drop,
/// 4. inlet/outlet flow rates equal within ±1 %.
///
/// The residual state is logged; convergence to `1e-4` is asserted when the
/// solver reports convergence, and an explicit reason is logged if the
/// iteration cap is reached first. The second refinement's Δp error is logged
/// as improving or non-monotone (CFD convergence is noisy; both meshes must
/// stay within the ±8 % tolerance). Diagnostics are written to
/// `benchmark_report.txt` in a temporary work directory whose path is printed;
/// M5-22 CI runs this test with `-- --nocapture` so output is visible.
#[test]
#[cfg_attr(
    not(feature = "test-openfoam"),
    ignore = "requires openfoam: enable feature test-openfoam"
)]
fn laminar_square_duct_matches_poiseuille() {
    let _ = fema_testkit::require_tool(fema_core::Tool::OpenFoam);
    let ctx = RunContext::new_silent();
    let geometry = duct_geometry(LENGTH, D_H);
    let flow = resolve_duct_flow();
    let root = fema_testkit::temp_dir();

    let mut metrics = Vec::with_capacity(2);
    for level in [&COARSE, &FINE] {
        metrics.push(run_mesh_level(level, &geometry, &ctx, &flow));
    }

    let mut report = String::new();
    writeln!(
        &mut report,
        "Laminar square-duct Poiseuille benchmark: L = {LENGTH} m, D_h = {D_H} m, \
         Re = {REYNOLDS} (fluid '{}' resolved via resolve_fluid: rho = {} kg/m³, \
         nu = {:.3e} m²/s), U_bulk = {:.6} m/s, q = ½ρU_bulk² = {:.6} Pa",
        flow.fluid.name, flow.fluid.rho, flow.fluid.nu, flow.u_bulk, flow.dynamic_pressure,
    )
    .expect("writing to String cannot fail");
    writeln!(
        &mut report,
        "Analytical references: U_max/U_bulk = {:.3} (±{:.0}%), \
         f_Fanning·Re = {:.3} -> Darcy f_D·Re = {:.3} (f_D = {:.6}), \
         Δp_fd = {:.6} Pa (±{:.0}%), Hagenbach K(∞) = {:.3} -> \
         Δp_entrance = K(∞)·q = {:.6} Pa, entrance-inclusive Δp_ref = {:.6} Pa (±{:.0}%)",
        SQUARE_DUCT_CENTERLINE_RATIO,
        100.0 * TOL_CENTERLINE,
        SQUARE_DUCT_FANNING_F_RE,
        SQUARE_DUCT_DARCY_F_RE,
        flow.darcy_f,
        flow.delta_p_fully_developed,
        100.0 * TOL_PRESSURE_DROP,
        SQUARE_DUCT_HAGENBACH_FACTOR,
        SQUARE_DUCT_HAGENBACH_FACTOR * flow.dynamic_pressure,
        flow.delta_p_entrance_inclusive,
        100.0 * TOL_SUMMARY_PRESSURE_DROP,
    )
    .expect("writing to String cannot fail");
    writeln!(
        &mut report,
        "mesh    cells  iters conv  Umax/Ub  ratio_err%  dp_fd[Pa]  dp_err%  \
         dp_summary[Pa]  dp_sum_err%  Q_in[m3/s]   Q_out[m3/s]  mass_err%  max_residual"
    )
    .expect("writing to String cannot fail");
    for metric in &metrics {
        writeln!(
            &mut report,
            "{:<6} {:>6} {:>5} {:>4}  {:7.4}  {:9.3}  {:9.6}  {:7.3}  {:14.6}  \
             {:11.3}  {:11.6e}  {:11.6e}  {:9.4}  {:.3e}",
            metric.label,
            metric.cells,
            metric.iterations,
            if metric.converged { "yes" } else { "no" },
            metric.centerline_ratio,
            100.0 * metric.centerline_error,
            metric.delta_p_fully_developed,
            100.0 * metric.pressure_drop_error,
            metric.summary_pressure_drop,
            100.0 * metric.summary_pressure_drop_error,
            metric.inlet_flow,
            metric.outlet_flow,
            100.0 * metric.mass_imbalance,
            metric.last_residual,
        )
        .expect("writing to String cannot fail");
    }
    for metric in &metrics {
        writeln!(&mut report, "{}", metric.residual_note).expect("writing to String cannot fail");
    }

    let coarse = &metrics[0];
    let fine = &metrics[1];
    let refinement_note = if fine.pressure_drop_error <= coarse.pressure_drop_error {
        format!(
            "Δp refinement check: fine mesh improves the error ({:.2}% -> {:.2}%).",
            100.0 * coarse.pressure_drop_error,
            100.0 * fine.pressure_drop_error
        )
    } else {
        format!(
            "Δp refinement check: non-monotone error ({:.2}% coarse -> {:.2}% fine); \
             allowed for noisy CFD convergence — both meshes are within the ±{:.0}% tolerance.",
            100.0 * coarse.pressure_drop_error,
            100.0 * fine.pressure_drop_error,
            100.0 * TOL_PRESSURE_DROP
        )
    };
    writeln!(&mut report, "{refinement_note}").expect("writing to String cannot fail");

    let report_path = root.path().join("benchmark_report.txt");
    std::fs::write(&report_path, &report).expect("write square-duct benchmark report");
    println!("{report}");
    println!("Benchmark report written to {}", report_path.display());
    println!(
        "Note: M5-22 CI runs gated benchmarks with `cargo test ... -- --nocapture` \
         so the diagnostics and report path are visible in the CI log."
    );

    for metric in &metrics {
        // ±5 % task acceptance: absorbs mesh discretization and residual
        // entrance development at x = L/2.
        common::assert_rel(
            metric.centerline_ratio,
            SQUARE_DUCT_CENTERLINE_RATIO,
            TOL_CENTERLINE,
            &format!(
                "[{}] centerline U_max/U_bulk = {:.4} (U_max = {:.6} m/s, U_bulk = {:.6} m/s) \
                 vs analytical square-duct value {:.3}",
                metric.label,
                metric.centerline_ratio,
                metric.centerline_speed,
                flow.u_bulk,
                SQUARE_DUCT_CENTERLINE_RATIO
            ),
        );
        // ±8 % task acceptance on the fully developed second-half gradient.
        common::assert_rel(
            metric.delta_p_fully_developed,
            flow.delta_p_fully_developed,
            TOL_PRESSURE_DROP,
            &format!(
                "[{}] fully developed Δp vs Darcy–Poiseuille f_D·(L/D_h)·q \
                 (f_D·Re = {:.3})",
                metric.label, SQUARE_DUCT_DARCY_F_RE
            ),
        );
        // ±15 % band around Δp_fd + K(∞)·q: covers ±8 % friction
        // discretization (~±0.91 q), K(∞) correlation uncertainty, and
        // near-inlet resolution.
        common::assert_rel(
            metric.summary_pressure_drop,
            flow.delta_p_entrance_inclusive,
            TOL_SUMMARY_PRESSURE_DROP,
            &format!(
                "[{}] entrance-inclusive CfdSummary::pressure_drop vs \
                 Δp_fd + K(∞)·q (K∞ = {:.3}, Δp_fd = {:.6} Pa, q = {:.6} Pa, \
                 measured Δp_fd = {:.6} Pa)",
                metric.label,
                SQUARE_DUCT_HAGENBACH_FACTOR,
                flow.delta_p_fully_developed,
                flow.dynamic_pressure,
                metric.delta_p_fully_developed
            ),
        );
        // ±1 % task acceptance: SIMPLE conserves flux globally; bound covers
        // patch-field interpolation and triangle-fan integration roundoff.
        common::assert_rel(
            metric.inlet_flow,
            metric.outlet_flow,
            TOL_MASS,
            &format!(
                "[{}] inlet/outlet volumetric flow (Q_out is absolute net flux)",
                metric.label
            ),
        );
        assert!(
            metric.summary_pressure_drop >= metric.delta_p_fully_developed,
            "[{}] inlet-to-outlet CfdSummary::pressure_drop {:.6} Pa must include the \
             fully developed drop {:.6} Pa (plus the positive entrance excess)",
            metric.label,
            metric.summary_pressure_drop,
            metric.delta_p_fully_developed
        );
    }
}

/// Ungated consistency check: the generated case TOML resolves through
/// `resolve_fluid` to the preset fluid, derives `U = Re·ν/d`, and carries
/// exactly that velocity in its inlet BC for both mesh levels.
#[test]
fn duct_case_velocity_matches_resolved_fluid() {
    let probe_case = Case::from_toml_str(&duct_case_toml(&COARSE, PROBE_INLET_SPEED))
        .expect("generated probe case TOML must parse");
    let probe_fluid =
        resolve_fluid(&probe_case).expect("air fluid preset must resolve for the probe case");
    let expected_u = REYNOLDS * probe_fluid.nu / D_H;
    for level in [&COARSE, &FINE] {
        let loaded = duct_loaded_case(level, expected_u);
        let fluid = resolve_fluid(&loaded.case)
            .expect("air fluid preset must resolve for the generated case");
        // Exact preset copy from the same `[cfd]` section; 1e-12 covers f64
        // parse/rounding roundoff.
        common::assert_rel(
            fluid.rho,
            probe_fluid.rho,
            1.0e-12,
            &format!("[{}] generated case fluid density", level.label),
        );
        common::assert_rel(
            fluid.nu,
            probe_fluid.nu,
            1.0e-12,
            &format!("[{}] generated case fluid viscosity", level.label),
        );
        let inlet = duct_inlet_velocity(&loaded.case);
        // The 12-decimal TOML round-trip and Re·nu/D_h derivation agree to f64
        // roundoff; 1e-12 catches any stale/duplicated velocity constant.
        common::assert_rel(
            inlet[0],
            expected_u,
            1.0e-12,
            &format!("[{}] generated inlet BC velocity", level.label),
        );
        common::assert_rel(
            inlet[0],
            REYNOLDS * fluid.nu / D_H,
            1.0e-12,
            &format!("[{}] inlet BC velocity vs resolved-fluid U", level.label),
        );
        assert_eq!(inlet[1], 0.0);
        assert_eq!(inlet[2], 0.0);
    }
}

/// Ungated geometry/plan/write check (runs without `test-openfoam`):
/// verifies the six-face duct geometry, plan invariants, case assembly into a
/// temporary directory, and watertightness/volume of the exported STL.
#[test]
fn duct_geometry_plan_and_write_case_without_openfoam() {
    let geometry = duct_geometry(LENGTH, D_H);
    assert_eq!(geometry.faces.len(), 6, "duct must have six faces");
    assert_eq!(geometry.volumes, vec![1]);
    assert_eq!(geometry.bbox.min, [0.0, 0.0, 0.0]);
    assert_eq!(geometry.bbox.max, [LENGTH, D_H, D_H]);
    for face in &geometry.faces {
        assert_eq!(face.triangles.len(), 2, "each quad face is two triangles");
        assert_eq!(face.positions.len(), 4);
    }

    let flow = resolve_duct_flow();
    let loaded = duct_loaded_case(&COARSE, flow.u_bulk);
    let plan = plan_duct_case(&loaded, &geometry, &COARSE, &flow);

    let root = fema_testkit::temp_dir();
    let case_dir = root.path().join("openfoam");
    write_case(&plan, &loaded.case, &geometry, &case_dir)
        .expect("write_case must assemble the duct case without OpenFOAM");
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

    // Check the duct surface directly with M1-22's watertightness checker
    // (shared corner positions merged by exact bits), then confirm write_case
    // exported all 12 triangles into the multi-solid STL. (The `stl_io` ASCII
    // reader stops at the first `endsolid`, so `load_checked_stl` is only
    // suitable for single-solid exports such as the sphere.)
    let mut vertices: Vec<Vec3> = Vec::new();
    let mut vertex_index: std::collections::HashMap<[u64; 3], u32> =
        std::collections::HashMap::new();
    let mut triangles: Vec<[u32; 3]> = Vec::new();
    for face in &geometry.faces {
        for &triangle in &face.triangles {
            let mut ids = [0u32; 3];
            for (slot, &local) in ids.iter_mut().zip(triangle.iter()) {
                let position = face.positions[local as usize];
                let next = vertices.len() as u32;
                *slot = *vertex_index
                    .entry(position.map(f64::to_bits))
                    .or_insert_with(|| {
                        vertices.push(position);
                        next
                    });
            }
            triangles.push(ids);
        }
    }
    let report = check_watertight(&vertices, &triangles);
    assert_eq!(report.open_edges, 0, "duct surface must be closed");
    assert_eq!(report.nonmanifold_edges, 0, "duct surface must be manifold");
    assert_eq!(
        report.inconsistent_edges, 0,
        "duct triangles must be consistently oriented"
    );
    assert_eq!(report.degenerate_triangles, 0, "no zero-area triangles");
    assert_eq!(report.n_triangles, 12, "six quads at two triangles each");
    assert_eq!(report.n_vertices, 8, "eight box corners");
    // Geometry coordinates are exact constants; 1e-12 covers f64 summation
    // roundoff in the signed-volume sum.
    common::assert_rel(
        report.signed_volume,
        LENGTH * D_H * D_H,
        1.0e-12,
        "square-duct geometry signed volume",
    );

    // Exported ASCII STL is 9-significant-digit f32; confirm all faces were
    // written as solids for snappyHexMesh.
    let stl_path = case_dir.join("constant/triSurface/geometry.stl");
    let stl_text = std::fs::read_to_string(&stl_path).expect("read exported duct STL");
    let facet_count = stl_text
        .lines()
        .filter(|line| line.trim_start().starts_with("facet normal"))
        .count();
    assert_eq!(facet_count, 12, "exported STL must contain 12 facets");
    assert_eq!(
        stl_text
            .lines()
            .filter(|line| line.starts_with("solid "))
            .count(),
        3,
        "exported STL has inlet, outlet and part solids"
    );
}
