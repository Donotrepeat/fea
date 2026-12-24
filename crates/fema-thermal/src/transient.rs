//! Transient thermal solver — task M3-07 (contracts §11).
//!
//! [`solve_transient`] integrates the semi-discrete heat equation
//!
//! ```text
//! C·dT/dt + K·T + r_rad(T) − f = 0
//! ```
//!
//! in time with the **θ-scheme** (fixed step Δt, contracts §5 `[time]`):
//! θ = 1 is backward Euler (`scheme = "backward_euler"`, the default),
//! θ = 0.5 is Crank–Nicolson (`scheme = "crank_nicolson"`). The task-stated
//! step equation
//!
//! ```text
//! (C + θ·Δt·K)·T_{n+1} = (C − (1−θ)·Δt·K)·T_n + Δt·(θ·f_{n+1} + (1−θ)·f_n)
//! ```
//!
//! is implemented in the algebraically identical **incremental form**
//!
//! ```text
//! (C/Δt + θ·J)·ΔT = −F(T_n),      T_{n+1} = T_n + ΔT,
//! ```
//!
//! with `J = K + J_rad` the tangent of the heat-outflow residual and
//! `F(T) = K·T + r_rad(T) − f` the nodal residual [W]. For the *linear*
//! case (no active radiation, so `J = K` constant) the two forms are the
//! same equation: `A·T_{n+1} = (C/Δt + θK − K)·T_n + f` is exactly the
//! θ-scheme after multiplying by Δt (source loads are time-independent in
//! v1, so `f_{n+1} = f_n = f`). The incremental form additionally gives
//! the radiation Newton iteration for free:
//!
//! * **Linear fast path** (no `[[bc]] radiation` with `ε > 0`): the
//!   time-step matrix `A = C/Δt + θ·K` does not change between steps, so it
//!   is assembled **and factorized once** for the whole run (the big win,
//!   task M3-07); the constant conduction + convection matrix is assembled
//!   in the same one-time pass, so every step is one sparse matvec plus one
//!   back-substitution — no per-step element re-integration. `A` is
//!   symmetric positive definite because the capacity part `C/Δt` is — an
//!   insulated model needs no Dirichlet anchor in a transient (it simply
//!   heats up or cools down).
//! * **Radiation path** (`ε > 0`): the outflow `ε σ (T⁴ − T_amb⁴)` is
//!   nonlinear, so each step runs an **inner Newton iteration**: round `k`
//!   re-linearizes the radiation tangent at the current state `T^{(k)}`
//!   (the "re-linearize each time step" simplification of task M3-07),
//!   assembles `A_k = C/Δt + θ·(K + J_rad(T^{(k)}))`, solves for the
//!   update and re-checks the *step* residual. Convergence is the same
//!   update criterion as [`solve_steady`](crate::solve_steady):
//!   `‖ΔT_round‖∞ < 1e-8 K + tol_rel·‖T‖∞` with `tol_rel` from
//!   `[solver] newton_tolerance` (default 1e-8) and at most
//!   `[solver] max_newton_iterations` rounds (default 30) per step —
//!   typically ≤ 2 rounds, so the matrix is refactorized once or twice per
//!   step. The iterated step converges to the exact θ-step equation (the
//!   radiation residual is evaluated at the θ-blend through the step
//!   residual `F`), not merely to the first linearization.
//! * **Crank–Nicolson tripwire** — CN can oscillate for large Δt (its
//!   amplification factor `|1 − λΔt·θ|` goes negative for `λΔt > 2/θ`;
//!   estimating `λ_max` of `C⁻¹K` is not worth it in v1). The pragmatic
//!   check from the task: when a CN step moves any node by more than
//!   50 K, a warning goes out **once per run** (via `tracing::warn!` and
//!   [`RunContext::log`]) naming the change and the remedy; later
//!   occurrences are logged at `debug!` level per step to keep long runs
//!   quiet. Backward Euler is not tripwired: a large legitimate first-step
//!   drop is not an oscillation.
//!
//! # Boundary conditions, prescribed temperatures
//!
//! Convection contributes its constant face conductance `h ∫ N Nᵀ dA` to
//! `K` and its ambient load `h T∞ ∫ N dA` to `−F` (convection is a K-type
//! term, task M3-04). Radiation contributes residual + tangent per
//! sub-step (task M3-05). Source loads (heat flux, surface heat, volume
//! heat — task M3-03) are time-independent and enter `f`. Fixed
//! temperatures (`[[bc]] temperature`) are prescribed in the
//! [`DofMap`](fema_fem::dofmap::DofMap): their nodes are pinned at the BC
//! value at every step (the update is applied to the nodal state and the
//! prescribed entries are re-pinned, so `T` stays exact there).
//!
//! # Time points, snapshots and probes
//!
//! * `T₀` is the uniform `time.initial_temperature` (required for
//!   `thermal.transient`, contracts §5) over **every** node, including
//!   prescribed nodes; the `t = 0` snapshot and probes record exactly that
//!   uniform field. Fixed-temperature BCs are imposed from `t = 0⁺` (right
//!   after recording `t = 0`), so step 1 integrates from the Dirichlet
//!   projection and every later state keeps prescribed nodes pinned at
//!   their BC value.
//! * Snapshots: `[time] output_times` when given (each time mapped to the
//!   first step end at or after it), else `[time] output_every` steps when
//!   given, else ~[`DEFAULT_SNAPSHOT_INTERVALS`] evenly spaced snapshots
//!   over `[0, t_end]`. `t = 0` is always included (contracts §11).
//! * Probes (`[[probe]]`, contracts §5): recorded **every step** including
//!   `t = 0` (`probe_times`, `probe_values` [probe][step]). A probe point
//!   inside the mesh interpolates the Tet10 field ([`PointLocator`]); a
//!   point outside falls back to the nearest mesh node (one warning).
//!
//! # Memory profile (documented per task M3-07)
//!
//! Everything is held in memory for v1 (incremental writing to the results
//! directory is M3-11's job). The dominant terms are
//! `snapshots ≈ n_snapshots · n_nodes · 8 B` (bounded by ~21 snapshots in
//! the default layout, but user-supplied `output_times` are honored as
//! given) and `probe_values = n_probes · (n_steps + 1) · 8 B`, which grows
//! with the *step count* — a long run with many probes is the one array
//! that can grow large. Per-step working memory is `O(n_nodes)` plus the
//! factorization.
//!
//! # Progress and cancellation
//!
//! Assembly is a [`Stage::Assemble`] stage; the time loop runs inside
//! [`Stage::Solve`] with a `StageProgress` message **every step** (step /
//! total, contracts §6) and a [`ProgressEvent::Residuals`] event per
//! Newton round (update norm ‖ΔT‖∞). Cancellation is checked at entry,
//! every step and every Newton round.

use std::time::Instant;

use fema_core::case::{Case, TimeScheme, TimeSpec};
use fema_core::fem_input::FemInput;
use fema_core::mesh::Mesh;
use fema_core::progress::{CancelToken, LogLevel, ProgressEvent, RunContext, Stage};
use fema_fem::assembly::{ElementBuffer, assemble, element_residual, spmv};
use fema_fem::dofmap::DofMap;
use fema_fem::error::FemError;
use fema_fem::geometry::gather;
use fema_fem::pattern::{SpMat, SparsityPattern};
use fema_fem::solver::{
    FactorKind, LinearMethod, PcgOptions, SolverError, SparseFactor, SpdSolveOptions, pcg_solve,
    plan_spd_solve, solve_spd_system,
};
use fema_post::locate::{PointLocator, ProbeLocation};
use fema_post::summary::SolveStats;
use nalgebra::SMatrix;
use tracing::{debug, info, warn};

use crate::bcs::thermal_loads;
use crate::capacity::element_capacity;
use crate::conductivity::element_conductivity;
use crate::convection::convection_face;
use crate::error::ThermalError;
use crate::model::{FaceBcKind, ThermalModel, build_thermal_model, resolve_bc_faces};
use crate::radiation::{linearized_radiation_load, radiation_face};
use crate::steady::{
    DEFAULT_MAX_NEWTON_ITERATIONS, DEFAULT_NEWTON_TOLERANCE, RadFace, TOL_ABS_K, push_row_major,
    push_tet_conductivity,
};

/// Default number of snapshot *intervals* when `[time] output_times` and
/// `[time] output_every` are both unset: ~20 snapshots evenly spaced over
/// `[0, t_end]`, both endpoints included (task M3-07).
const DEFAULT_SNAPSHOT_INTERVALS: usize = 20;

/// Crank–Nicolson oscillation tripwire [K] (task M3-07): warn when a single
/// CN step moves any node by more than this. Backward Euler is never
/// tripwired (a large first-step drop is legitimate, not an oscillation).
const CN_STEP_CHANGE_WARN_K: f64 = 50.0;

/// Solution of a transient thermal analysis (contracts §11).
#[derive(Debug, Clone, PartialEq)]
pub struct TransientSolution {
    /// Snapshot times [s], `t = 0` first (contracts §11).
    pub snapshot_times: Vec<f64>,
    /// Nodal temperatures [K] at `snapshot_times` (`t = 0` included), one
    /// entry per mesh node each (thermal DOF numbering `dof = node`).
    pub snapshots: Vec<Vec<f64>>,
    /// Probe times [s]: every step including `t = 0` (contracts §11).
    pub probe_times: Vec<f64>,
    /// Probe temperatures [K], `[probe][step]` — one history per `[[probe]]`
    /// entry, in case order (contracts §11).
    pub probe_values: Vec<Vec<f64>>,
    /// Nodal temperatures [K] at `t_end` (one entry per mesh node).
    pub final_temperature: Vec<f64>,
}

/// One prepared convection face: the constant parts of its θ-step
/// contribution (matrix conductance and ambient load, task M3-04).
type ConvFace = ([usize; 6], SMatrix<f64, 6, 6>, [f64; 6]);

/// Validated `[time]` setup of a transient run (contracts §5).
struct TimePlan {
    /// Selected time-integration scheme.
    scheme: TimeScheme,
    /// θ of the θ-scheme: 1 (backward Euler) or 0.5 (Crank–Nicolson).
    theta: f64,
    /// Fixed time step Δt [s].
    dt: f64,
    /// Number of whole steps `t_end / Δt`.
    n_steps: usize,
    /// Uniform start temperature [K] (`time.initial_temperature`).
    t0: f64,
    /// End time [s].
    t_end: f64,
}

/// Validates the case's `[time]` table for `solve_transient` (contracts §5).
///
/// Case validation (`fema-core`) already enforces most of this; the checks
/// are repeated so the solver stays safe on unvalidated input.
///
/// # Errors
/// [`ThermalError::InvalidTime`] with the offending key and value when the
/// table is missing, `initial_temperature` is missing or non-physical,
/// `end`/`step` are not positive, `step` exceeds `end`, `step` does not
/// divide `end` into whole steps, or `output_every` is zero.
fn time_plan(case: &Case) -> Result<TimePlan, ThermalError> {
    let Some(time) = case.time.as_ref() else {
        return Err(ThermalError::InvalidTime(
            "the case has no [time] table, but analysis thermal.transient \
             requires one (initial_temperature, end, step)"
                .to_owned(),
        ));
    };
    let Some(t0) = time.initial_temperature else {
        return Err(ThermalError::InvalidTime(
            "time.initial_temperature is missing, but thermal.transient \
             requires a uniform start temperature"
                .to_owned(),
        ));
    };
    if !t0.is_finite() || t0 <= 0.0 {
        return Err(ThermalError::InvalidTime(format!(
            "time.initial_temperature = {t0} must be finite and positive \
             (absolute temperatures)"
        )));
    }
    if !time.end.is_finite() || time.end <= 0.0 {
        return Err(ThermalError::InvalidTime(format!(
            "time.end = {} must be finite and > 0",
            time.end
        )));
    }
    if !time.step.is_finite() || time.step <= 0.0 || time.step > time.end {
        return Err(ThermalError::InvalidTime(format!(
            "time.step = {} must be finite, > 0 and <= time.end = {}",
            time.step, time.end
        )));
    }
    let n_steps_f = (time.end / time.step).round();
    if n_steps_f < 1.0 || (n_steps_f * time.step - time.end).abs() > 1.0e-9 * time.end.max(1.0) {
        return Err(ThermalError::InvalidTime(format!(
            "time.step = {} does not divide time.end = {} into whole steps",
            time.step, time.end
        )));
    }
    if time.output_every.is_some_and(|every| every == 0) {
        return Err(ThermalError::InvalidTime(
            "time.output_every must be >= 1".to_owned(),
        ));
    }
    for (index, &t) in time.output_times.iter().enumerate() {
        if !t.is_finite() || t <= 0.0 || t > time.end {
            return Err(ThermalError::InvalidTime(format!(
                "time.output_times[{index}] = {t} must be finite and lie in \
                 (0, time.end] = (0, {}]",
                time.end
            )));
        }
    }
    let theta = match time.scheme {
        TimeScheme::BackwardEuler => 1.0,
        TimeScheme::CrankNicolson => 0.5,
    };
    Ok(TimePlan {
        scheme: time.scheme,
        theta,
        dt: time.step,
        n_steps: n_steps_f as usize,
        t0,
        t_end: time.end,
    })
}

/// Maps a snapshot time [s] to the index of the first step end at or after
/// it (step ends are the integer multiples of Δt up to `t_end`).
///
/// Times that land on a step end to within `1e-9` relative are snapped to
/// it exactly; anything between two step ends is captured at the next one.
fn snap_step_index(t: f64, plan: &TimePlan) -> usize {
    let ratio = t / plan.dt;
    let exact = (ratio.round() - ratio).abs() <= 1.0e-9 * ratio.abs().max(1.0);
    let index = if exact {
        ratio.round() as usize
    } else {
        ratio.ceil() as usize
    };
    index.clamp(1, plan.n_steps)
}

/// The snapshot schedule: `(step index, time [s])` pairs, sorted and
/// deduplicated by step, with `t = 0` (step 0) always first.
///
/// * `output_times` given → those times (mapped through
///   [`snap_step_index`]).
/// * else `output_every = m` → every m-th step end, `t_end` included.
/// * else → ~[`DEFAULT_SNAPSHOT_INTERVALS`] evenly spaced step ends over
///   `[0, t_end]` (both endpoints included; colliding indices on short
///   runs are deduplicated).
fn snapshot_plan(spec: &TimeSpec, plan: &TimePlan) -> Vec<(usize, f64)> {
    let mut entries: Vec<(usize, f64)> = vec![(0, 0.0)];
    if !spec.output_times.is_empty() {
        for &t in &spec.output_times {
            let index = snap_step_index(t, plan);
            entries.push((index, index as f64 * plan.dt));
        }
    } else if let Some(every) = spec.output_every {
        let mut step = every as usize;
        while step < plan.n_steps {
            entries.push((step, step as f64 * plan.dt));
            step += every as usize;
        }
        entries.push((plan.n_steps, plan.t_end));
    } else {
        for k in 1..DEFAULT_SNAPSHOT_INTERVALS {
            let index = ((k as f64 / DEFAULT_SNAPSHOT_INTERVALS as f64) * plan.n_steps as f64)
                .round() as usize;
            entries.push((index, index as f64 * plan.dt));
        }
        entries.push((plan.n_steps, plan.t_end));
    }
    entries.sort_by_key(|&(step, _)| step);
    entries.dedup_by_key(|&mut (step, _)| step);
    entries
}

/// How one `[[probe]]` samples the temperature field.
enum ProbeSampler {
    /// The probe point lies inside a tetrahedron: interpolate the Tet10
    /// field with the located point's weights (contracts §12.7).
    Field(ProbeLocation),
    /// The probe point lies outside the mesh: report the nearest mesh node.
    Node(usize),
}

impl ProbeSampler {
    /// The probe's temperature [K] for the nodal field `t`.
    fn sample(&self, mesh: &Mesh, t: &[f64]) -> f64 {
        match self {
            ProbeSampler::Field(location) => location.evaluate(mesh, t),
            ProbeSampler::Node(node) => t[*node],
        }
    }
}

/// Resolves every `[[probe]]` entry of the case into a sampler.
///
/// A probe point that no tetrahedron contains falls back to the nearest
/// mesh node, reported once with a warning (tracing + `RunContext::log`).
fn resolve_probes(input: &FemInput, ctx: &RunContext) -> Vec<ProbeSampler> {
    let mesh = input.mesh;
    let locator = PointLocator::new(mesh);
    let tol = PointLocator::default_tol(mesh);
    input
        .case
        .probes
        .iter()
        .map(|probe| match locator.locate(mesh, probe.point, tol) {
            Some(location) => ProbeSampler::Field(location),
            None => {
                let node = locator.nearest_node(mesh, probe.point) as usize;
                let message = format!(
                    "probe '{}' at {point:?} lies outside the mesh; reporting \
                     the nearest node {node} instead",
                    probe.name,
                    point = probe.point
                );
                warn!("{message}");
                ctx.log(LogLevel::Warn, "fema-thermal", message);
                ProbeSampler::Node(node)
            }
        })
        .collect()
}

/// The volumetric heat capacity ρ·c_p [J/(m³·K)] of every case material,
/// in case order (indexed like `ElementMaterials::materials`).
///
/// The caller-side resolution the capacity contract requires (task M3-02):
/// [`element_capacity`] takes the *product* and leaves the property
/// resolution to the assembly.
///
/// # Errors
/// [`ThermalError::MissingProperty`] naming the material when it has no
/// `density` or no `specific_heat` (`cp`).
fn rho_cp_per_material(input: &FemInput) -> Result<Vec<f64>, ThermalError> {
    input
        .materials
        .materials
        .iter()
        .map(|resolved| {
            let rho = resolved
                .material
                .density
                .ok_or_else(|| ThermalError::MissingProperty {
                    material: resolved.material.name.clone(),
                    property: "density",
                })?;
            let cp =
                resolved
                    .material
                    .specific_heat
                    .ok_or_else(|| ThermalError::MissingProperty {
                        material: resolved.material.name.clone(),
                        property: "cp",
                    })?;
            Ok(rho * cp)
        })
        .collect()
}

/// The material index of tetrahedron `e`, with the guarded lookup and error
/// wording shared with [`push_tet_conductivity`] (task M3-06).
///
/// # Errors
/// [`FemError::InvalidInput`] when the tet has no entry in the per-tet
/// material table (a materials table built for a different mesh).
fn tet_material_index(e: usize, tet_material: &[u16]) -> Result<usize, FemError> {
    let material = *tet_material.get(e).ok_or_else(|| {
        FemError::InvalidInput(format!(
            "tetrahedron {e} has no resolved material (the materials table \
             covers {} tets)",
            tet_material.len()
        ))
    })? as usize;
    Ok(material)
}

/// The volumetric heat capacity ρ·c_p [J/(m³·K)] of tetrahedron `e`.
///
/// # Errors
/// [`FemError::InvalidInput`] when the element's material index is outside
/// the ρ·c_p table (same taxonomy as [`push_tet_conductivity`]).
fn tet_rho_cp(e: usize, tet_material: &[u16], rho_cp: &[f64]) -> Result<f64, FemError> {
    let material = tet_material_index(e, tet_material)?;
    rho_cp.get(material).copied().ok_or_else(|| {
        FemError::InvalidInput(format!(
            "tetrahedron {e} references material index {material}, but the \
             capacity table has only {} entries",
            rho_cp.len()
        ))
    })
}

/// Pushes a fixed-size element matrix into the buffer **row-major**, scaled
/// by `scale` (nalgebra storage is column-major; the assembly buffer layout
/// is row-major).
fn push_row_major_scaled<const N: usize>(
    buf: &mut ElementBuffer,
    m: &SMatrix<f64, N, N>,
    scale: f64,
) {
    buf.ke.reserve(N * N);
    for row in m.row_iter() {
        buf.ke.extend(row.iter().map(|&value| scale * value));
    }
}

/// Everything the per-step residual and time-step-matrix element routines
/// need that does not change while the step loop runs.
struct Prepared<'a> {
    /// The mesh (element connectivities and coordinates).
    mesh: &'a Mesh,
    /// Sparsity pattern of the global matrices (tets + BC face
    /// pseudo-elements, task M3-06).
    pattern: &'a SparsityPattern,
    /// The thermal DOF map (prescribed fixed temperatures, `dof = node`).
    dofmap: &'a DofMap,
    /// Per-tet material table (`ElementMaterials::tet_material`).
    tet_material: &'a [u16],
    /// Conductivity tensors per case material (task M3-01).
    k_tensors: &'a [[[f64; 3]; 3]],
    /// Volumetric heat capacity ρ·c_p [J/(m³·K)] per case material.
    rho_cp: &'a [f64],
    /// Number of tets (element indices `0..n_tets`).
    n_tets: usize,
    /// Prepared convection faces (constant matrix + load).
    conv: &'a [ConvFace],
    /// Prepared radiation faces (residual + tangent per sub-step). Empty on
    /// the linear fast path (no `ε > 0` face needs any contribution).
    rad: &'a [RadFace],
    /// `1/Δt` [1/s] — the capacity scale of the time-step matrix.
    dt_inv: f64,
    /// θ of the θ-scheme (1 = backward Euler, 0.5 = Crank–Nicolson).
    theta: f64,
    /// Constant source load vector [W] (heat flux, surface/volume heat —
    /// task M3-03), one entry per node.
    f_load: Vec<f64>,
}

impl Prepared<'_> {
    /// Number of elements of the residual/matrix element lists.
    fn n_elems(&self) -> usize {
        self.n_tets + self.conv.len() + self.rad.len()
    }

    /// The nodal residual `F(T) = K·T + r_rad(T) − f` [W] (outflow
    /// positive), one entry per node, computed with
    /// [`element_residual`] over tets (conduction), convection faces
    /// (matrix + ambient load) and radiation faces (linearized residual,
    /// exactly `r_rad(T)`).
    ///
    /// # Errors
    /// [`ThermalError::Fem`] from the element routines (negative Jacobian
    /// naming the element, a non-physical temperature on a radiation face,
    /// a broken materials table) and [`ThermalError::Cancelled`] when the
    /// token fires.
    fn residual(&self, t: &[f64], cancel: &CancelToken) -> Result<Vec<f64>, ThermalError> {
        cancel.check()?;
        let closure = |e: usize, buf: &mut ElementBuffer| -> Result<(), FemError> {
            if e < self.n_tets {
                return push_tet_conductivity(e, buf, self.mesh, self.tet_material, self.k_tensors);
            }
            let face_index = e - self.n_tets;
            if face_index < self.conv.len() {
                let (dofs, k_face, f_face) = &self.conv[face_index];
                buf.dofs.extend_from_slice(dofs);
                push_row_major(buf, k_face);
                buf.fe.extend_from_slice(f_face);
                return Ok(());
            }
            let face = &self.rad[face_index - self.conv.len()];
            let mut t_nodes = [0.0; 6];
            for (slot, &dof) in t_nodes.iter_mut().zip(&face.dofs) {
                *slot = t[dof];
            }
            // Radiation needs positive absolute temperatures; a NaN or
            // non-positive temperature is physical nonsense under T⁴ (the
            // same pre-check the steady Newton runs per iteration).
            for &dof in &face.dofs {
                let value = t[dof];
                if !value.is_finite() || value <= 0.0 {
                    return Err(FemError::InvalidInput(format!(
                        "node {dof} carries the non-physical temperature \
                         {value} K (absolute temperatures must be positive)"
                    )));
                }
            }
            let (r_face, j_face) = radiation_face(&face.coords, &t_nodes, face.eps, face.t_amb);
            buf.dofs.extend_from_slice(&face.dofs);
            push_row_major(buf, &j_face);
            // Element load `J·t − r_face`, so the effective residual is
            // `J·t − (J·t − r_face) = r_face` exactly.
            let fe = linearized_radiation_load(&t_nodes, &r_face, &j_face);
            buf.fe.extend_from_slice(&fe);
            Ok(())
        };
        let mut f = element_residual(self.mesh.n_nodes(), self.n_elems(), &closure, t)?;
        for (slot, &load) in f.iter_mut().zip(&self.f_load) {
            *slot -= load;
        }
        Ok(f)
    }

    /// The capacity part `(C/Δt)·diff` [W] at the full nodal state,
    /// computed with [`element_residual`] over the capacity blocks only (no
    /// element loads). Used by the radiation path's inner Newton for the
    /// `C(T_k − T_n)/Δt` term of the θ-step residual.
    ///
    /// # Errors
    /// [`ThermalError::Fem`] from the capacity routine and
    /// [`ThermalError::Cancelled`] when the token fires.
    fn capacity_apply(&self, diff: &[f64], cancel: &CancelToken) -> Result<Vec<f64>, ThermalError> {
        cancel.check()?;
        let closure = |e: usize, buf: &mut ElementBuffer| -> Result<(), FemError> {
            let conn = &self.mesh.tets[e];
            let coords = gather(&self.mesh.nodes, conn);
            let rho_cp = tet_rho_cp(e, self.tet_material, self.rho_cp)?;
            let ce = element_capacity(&coords, rho_cp).map_err(|err| err.at_elem(e as u32))?;
            buf.dofs.extend(conn.iter().map(|&node| node as usize));
            push_row_major_scaled(buf, &ce, self.dt_inv);
            Ok(())
        };
        element_residual(self.mesh.n_nodes(), self.n_tets, &closure, diff)
            .map_err(ThermalError::from)
    }

    /// The time-step matrix `A = C/Δt + θ·(K + K_c + J_rad(T))` in equation
    /// space, assembled into the model's sparsity pattern.
    ///
    /// The tetrahedra contribute *two* blocks on their shared 10 DOFs — the
    /// capacity `C/Δt` and the conductance `θ·K_e` (capacity and conduction
    /// share the pattern, which the pattern's tet pairs cover); convection
    /// faces contribute `θ·K_c`, radiation faces the tangent `θ·J_rad(T)`.
    /// Element loads stay empty: the right-hand side is the reduced
    /// residual (`−F(T)`), whose prescribed-DOF contributions are already
    /// included because the residual is evaluated at the *full* nodal state
    /// — no lifting is needed in the incremental form.
    ///
    /// # Errors
    /// [`ThermalError::Fem`] from the element routines and
    /// [`ThermalError::Cancelled`] when the token fires.
    fn step_matrix(&self, t: &[f64], cancel: &CancelToken) -> Result<SpMat, ThermalError> {
        let closure = |e: usize, buf: &mut ElementBuffer| -> Result<(), FemError> {
            if e < self.n_tets {
                let conn = &self.mesh.tets[e];
                let coords = gather(&self.mesh.nodes, conn);

                // Capacity C/Δt.
                let rho_cp = tet_rho_cp(e, self.tet_material, self.rho_cp)?;
                let ce = element_capacity(&coords, rho_cp).map_err(|err| err.at_elem(e as u32))?;

                // Conductance θ·K_e (same 10 DOFs). The two blocks must be
                // summed into ONE n×n element matrix before pushing: the
                // assembler reads `buf.ke` as a single row-major n×n block.
                let material = tet_material_index(e, self.tet_material)?;
                let k = self.k_tensors.get(material).ok_or_else(|| {
                    FemError::InvalidInput(format!(
                        "tetrahedron {e} references material index \
                         {material}, but the conductivity table has only \
                         {} entries",
                        self.k_tensors.len()
                    ))
                })?;
                let ke = element_conductivity(&coords, k).map_err(|err| err.at_elem(e as u32))?;
                let combined = ce * self.dt_inv + ke * self.theta;
                buf.dofs.extend(conn.iter().map(|&node| node as usize));
                push_row_major_scaled(buf, &combined, 1.0);
                return Ok(());
            }
            let face_index = e - self.n_tets;
            if face_index < self.conv.len() {
                let (dofs, k_face, _) = &self.conv[face_index];
                buf.dofs.extend_from_slice(dofs);
                push_row_major_scaled(buf, k_face, self.theta);
                return Ok(());
            }
            let face = &self.rad[face_index - self.conv.len()];
            let mut t_nodes = [0.0; 6];
            for (slot, &dof) in t_nodes.iter_mut().zip(&face.dofs) {
                *slot = t[dof];
            }
            let (_, j_face) = radiation_face(&face.coords, &t_nodes, face.eps, face.t_amb);
            buf.dofs.extend_from_slice(&face.dofs);
            push_row_major_scaled(buf, &j_face, self.theta);
            Ok(())
        };
        let system = assemble(self.pattern, self.dofmap, self.n_elems(), &closure, cancel)
            .map_err(ThermalError::from)?;
        Ok(system.matrix)
    }

    /// The equation-space conduction + convection matrix `K + K_c` (no
    /// capacity, no θ scaling). Constant on the linear fast path, so it is
    /// assembled once and every per-step residual is one sparse matvec with
    /// it instead of a full element re-integration.
    ///
    /// # Errors
    /// [`ThermalError::Fem`] from the element routines and
    /// [`ThermalError::Cancelled`] when the token fires.
    fn conduction_matrix(&self, cancel: &CancelToken) -> Result<SpMat, ThermalError> {
        let n_elems = self.n_tets + self.conv.len();
        let closure = |e: usize, buf: &mut ElementBuffer| -> Result<(), FemError> {
            if e < self.n_tets {
                return push_tet_conductivity(e, buf, self.mesh, self.tet_material, self.k_tensors);
            }
            let (dofs, k_face, _) = &self.conv[e - self.n_tets];
            buf.dofs.extend_from_slice(dofs);
            push_row_major(buf, k_face);
            Ok(())
        };
        let system = assemble(self.pattern, self.dofmap, n_elems, &closure, cancel)
            .map_err(ThermalError::from)?;
        Ok(system.matrix)
    }
}

/// The linear fast path's per-step solver data.
///
/// The reduced residual of the θ-step is `−(K_eq·T_free + lift − g_eq)`
/// with the lift of the (constant) prescribed temperatures and the
/// (constant) load vector `g_eq`. Folding both constants into
/// `b = K_eq·T₀_free − r₀` (with `r₀` the reduced residual at the step-1
/// start state) makes every step one sparse matvec plus one
/// back-substitution — no per-step element re-integration.
struct LinearStep {
    /// Direct factorization or PCG operator for the time-step matrix
    /// `A = C/Δt + θ·(K + K_c)`.
    solver: LinearStepSolver,
    /// Equation-space conduction + convection matrix `K + K_c`.
    k_eq: SpMat,
    /// Constant part of the reduced right-hand side: `g_eq − lift`.
    b: Vec<f64>,
}

/// Reusable linear solver for the constant transient time-step matrix.
enum LinearStepSolver {
    /// Direct Cholesky factor (back-substitution per step).
    Direct(SparseFactor),
    /// Iterative PCG applied to the matrix at every step.
    Pcg {
        /// Time-step matrix `A`.
        matrix: SpMat,
        /// PCG options from `[solver]`.
        options: PcgOptions,
    },
}

/// Applies an equation-space update to the nodal state: `t += expand(ΔT_eq)`
/// with the prescribed DOFs re-pinned at their BC values, and returns the
/// largest free-DOF update ‖ΔT‖∞ [K] (prescribed DOFs cannot move, so they
/// are excluded from the convergence measure).
fn apply_update(dofmap: &DofMap, dt_eq: &[f64], t: &mut [f64]) -> f64 {
    let dt_nodal = dofmap.expand(dt_eq);
    let mut delta = 0.0_f64;
    for (dof, &d) in dt_nodal.iter().enumerate() {
        if dofmap.prescribed_value(dof).is_none() {
            delta = delta.max(d.abs());
        }
    }
    for (slot, &d) in t.iter_mut().zip(&dt_nodal) {
        *slot += d;
    }
    for (dof, value) in dofmap.prescribed_dofs() {
        t[dof] = value;
    }
    delta
}

/// Maps a Cholesky failure of the time-step matrix to a thermal error
/// (contracts §11).
///
/// `A = C/Δt + θ·K` is positive definite whenever the capacity matrix is
/// (task M3-07: "no action, Cholesky of the shifted sum is fine"), so a
/// failure here is not an underconstrained model — it points at a
/// NaN-poisoned capacity/conductance or a broken materials table instead.
fn step_factor_error(err: SolverError) -> ThermalError {
    match err {
        SolverError::Cancelled(cancelled) => ThermalError::Cancelled(cancelled),
        SolverError::NotPositiveDefinite => ThermalError::Solver(SolverError::Other(
            "the time-step matrix C/Δt + θ·K is not positive definite (the \
             capacity matrix is probably poisoned by a non-finite temperature \
             or material property)"
                .to_owned(),
        )),
        other => other.into(),
    }
}

/// Integrates the case's transient thermal analysis (contracts §11, task
/// M3-07), returning the built [`ThermalModel`] and the
/// [`TransientSolution`].
///
/// See the [module docs](self) for the θ-scheme (incremental Newton form),
/// the linear fast path, the radiation re-linearization, the
/// Crank–Nicolson tripwire and the memory profile.
///
/// # Errors
/// * [`ThermalError::InvalidTime`] when the `[time]` table is missing or
///   inconsistent (no `initial_temperature`, `step` not dividing `end`, ...).
/// * [`ThermalError::MissingProperty`] when a case material has no
///   `density` or no `specific_heat` (the capacity needs ρ·c_p).
/// * [`ThermalError::NotConverged`] when an inner Newton round of the
///   radiation path exhausts `[solver] max_newton_iterations`.
/// * [`ThermalError::Cancelled`] when the context's cancellation token
///   fires (checked at entry, every step and every Newton round).
/// * Every error of [`build_thermal_model`], [`thermal_loads`] and the
///   element routines ([`ThermalError::Fem`], e.g. a negative Jacobian
///   naming the element).
pub fn solve_transient(
    input: &FemInput,
    ctx: &RunContext,
) -> Result<(ThermalModel, TransientSolution), ThermalError> {
    ctx.cancel.check()?;

    let plan = time_plan(input.case)?;
    let model = build_thermal_model(input)?;
    let mesh = input.mesh;
    let dofmap = &model.dofmap;
    let n_eq = dofmap.n_eq();
    let n_total = dofmap.n_total();

    // ---- Prepare BC faces, loads and capacity coefficients (cheap, no
    // stage of their own — the steady solver orders them the same way).
    let mut conv: Vec<ConvFace> = Vec::new();
    let mut rad: Vec<RadFace> = Vec::new();
    for face in resolve_bc_faces(input)? {
        let conn = &mesh.tris[face.tri as usize];
        let dofs: [usize; 6] = conn.map(|node| node as usize);
        match face.kind {
            FaceBcKind::Convection { h, t_amb } => {
                let coords = gather(&mesh.nodes, conn);
                let contrib = convection_face(&coords, h, t_amb);
                conv.push((dofs, contrib.k_face, contrib.f_face));
            }
            FaceBcKind::Radiation { eps, t_amb } => {
                let coords = gather(&mesh.nodes, conn);
                rad.push(RadFace {
                    dofs,
                    coords,
                    eps,
                    t_amb,
                });
            }
        }
    }
    // Radiation is only *active* when some emissivity is positive: ε = 0
    // faces contribute exactly nothing, so the linear fast path stays
    // available (same rule as solve_steady).
    let has_radiation = rad.iter().any(|face| face.eps > 0.0);
    let f_load = thermal_loads(input, &model)?;
    let rho_cp = rho_cp_per_material(input)?;

    let tol_rel = input
        .case
        .solver
        .newton_tolerance
        .unwrap_or(DEFAULT_NEWTON_TOLERANCE);
    let max_rounds = input
        .case
        .solver
        .max_newton_iterations
        .unwrap_or(DEFAULT_MAX_NEWTON_ITERATIONS);

    // The radiation faces join the element lists only when radiation is
    // active; the linear fast path assembles and factorizes without them.
    let linear_prepared = Prepared {
        mesh,
        pattern: &model.pattern,
        dofmap,
        tet_material: &input.materials.tet_material,
        k_tensors: &model.k_tensors,
        rho_cp: &rho_cp,
        n_tets: mesh.n_tets(),
        conv: &conv,
        rad: &[],
        dt_inv: 1.0 / plan.dt,
        theta: plan.theta,
        f_load: f_load.clone(),
    };
    let nonlinear_prepared = Prepared {
        rad: &rad,
        f_load: f_load.clone(),
        ..linear_prepared
    };

    // ---- Initial state: uniform T₀ over every node (task M3-07: "Start
    // T₀ = uniform initial_temperature"). The t = 0 snapshot/probes below
    // record this uniform field; prescribed temperatures are imposed
    // immediately afterwards for the t = 0⁺ state that step 1 integrates.
    let mut t_cur: Vec<f64> = vec![plan.t0; n_total];

    // ---- Run statistics for the summary log (TransientSolution carries no
    // stats field — contracts §11 — so this is logged, not returned).
    let mut stats = SolveStats {
        n_dofs: dofmap.n_physical(),
        n_eq,
        nnz: model.pattern.nnz(),
        ..SolveStats::default()
    };

    let solve_opts = SpdSolveOptions::from_solver_spec(&input.case.solver);

    // ---- Linear fast path: assemble C/Δt + θ·K ONCE and factorize ONCE
    // for the whole run (task M3-07's big win). The constant conduction +
    // convection matrix is assembled in the same one-time pass: every
    // per-step residual below is a sparse matvec with it. In PCG mode the
    // matrix is kept and solved iteratively at every step instead.
    let cached: Option<(LinearStepSolver, SpMat)> = if !has_radiation && n_eq > 0 {
        let start = Instant::now();
        let (solver, k_eq) = ctx.stage(
            Stage::Assemble,
            || -> Result<(LinearStepSolver, SpMat), ThermalError> {
                let matrix = linear_prepared.step_matrix(&t_cur, &ctx.cancel)?;
                let k_eq = linear_prepared.conduction_matrix(&ctx.cancel)?;
                stats_tick(&mut stats, "assemble", start.elapsed());
                let plan = plan_spd_solve(&matrix, &solve_opts).map_err(step_factor_error)?;
                let solver_start = Instant::now();
                let solver = match plan.method {
                    LinearMethod::Direct => LinearStepSolver::Direct(
                        SparseFactor::factorize(&matrix, FactorKind::Spd)
                            .map_err(step_factor_error)?,
                    ),
                    LinearMethod::Pcg => LinearStepSolver::Pcg {
                        matrix,
                        options: solve_opts.pcg,
                    },
                };
                match solver {
                    LinearStepSolver::Direct(_) => {
                        stats_tick(&mut stats, "factor", solver_start.elapsed())
                    }
                    LinearStepSolver::Pcg { .. } => {}
                }
                Ok((solver, k_eq))
            },
        )?;
        Some((solver, k_eq))
    } else {
        None
    };

    // ---- Snapshot schedule and probe samplers.
    let time_spec = input
        .case
        .time
        .as_ref()
        .expect("[time] is validated before this point");
    let snap_plan = snapshot_plan(time_spec, &plan);
    let probes = resolve_probes(input, ctx);

    let mut snapshots: Vec<Vec<f64>> = Vec::with_capacity(snap_plan.len());
    let mut snapshot_times: Vec<f64> = Vec::with_capacity(snap_plan.len());
    snapshots.push(t_cur.clone());
    snapshot_times.push(0.0);
    let mut next_snap = 1_usize;

    let probe_times: Vec<f64> = (0..=plan.n_steps).map(|k| k as f64 * plan.dt).collect();
    let mut probe_values: Vec<Vec<f64>> = probes
        .iter()
        .map(|sampler| vec![sampler.sample(mesh, &t_cur)])
        .collect();

    // Impose Dirichlet values for t = 0⁺: step 1 (and every later state)
    // starts from the prescribed boundary temperatures while the t = 0
    // snapshot and probes above stay the uniform initial field.
    for (dof, value) in dofmap.prescribed_dofs() {
        t_cur[dof] = value;
    }

    // Finish the linear fast path: evaluate the reduced residual once at
    // the step-1 start state and fold the constant lift/load parts into
    // `b = K_eq·T₀_free − r₀` (one element pass that also validates every
    // element — a negative Jacobian surfaces here, not per step).
    let linear: Option<LinearStep> = match cached {
        Some((solver, k_eq)) => {
            let r0 = linear_prepared.residual(&t_cur, &ctx.cancel)?;
            let r0 = dofmap.reduce_vector(&r0);
            let t0_free = dofmap.reduce_vector(&t_cur);
            let mut k_t0 = vec![0.0_f64; n_eq];
            spmv(&k_eq, &t0_free, &mut k_t0);
            let b: Vec<f64> = k_t0.iter().zip(&r0).map(|(&kt, &r)| kt - r).collect();
            Some(LinearStep { solver, k_eq, b })
        }
        None => None,
    };

    // ---- The time loop (Stage::Solve): one θ-step per iteration, progress
    // message every step, cancellation check every step and round.
    let mut total_rounds = 0_u64;
    let mut cn_warned = false;

    ctx.stage(Stage::Solve, || -> Result<(), ThermalError> {
        for step in 1..=plan.n_steps {
            ctx.cancel.check()?;
            let t_before = t_cur.clone();

            if n_eq == 0 {
                // Fully prescribed model: every node is pinned, nothing
                // moves; the snapshots/probes still record the state.
            } else if let Some(lin) = &linear {
                // Linear fast path: one sparse matvec with the constant
                // K + K_c plus the constant b, then one back-substitution —
                // the exact θ-step (no iteration, no element
                // re-integration).
                let solve_start = Instant::now();
                let t_free = dofmap.reduce_vector(&t_cur);
                let mut kt = vec![0.0_f64; n_eq];
                spmv(&lin.k_eq, &t_free, &mut kt);
                let mut rhs: Vec<f64> = lin.b.iter().zip(&kt).map(|(&b, &kt)| b - kt).collect();
                match &lin.solver {
                    LinearStepSolver::Direct(factor) => factor.solve_in_place(&mut rhs),
                    LinearStepSolver::Pcg { matrix, options } => {
                        let (solution, _) =
                            pcg_solve(matrix, &rhs, options, &ctx.cancel, &mut |_, _| {})
                                .map_err(step_factor_error)?;
                        rhs = solution;
                    }
                }
                stats_tick(&mut stats, "solve", solve_start.elapsed());
                apply_update(dofmap, &rhs, &mut t_cur);
            } else {
                // Radiation path: inner Newton on the θ-step equation
                //
                //   G(T) = C(T − T_n)/Δt + θ·F(T) + (1−θ)·F(T_n) = 0,
                //
                // with tangent A(T_k) = C/Δt + θ·(K + J_rad(T_k)). Round 0
                // starts at T_k = T_n, where G(T_n) = F(T_n).
                let f_prev = nonlinear_prepared.residual(&t_before, &ctx.cancel)?;
                let mut rounds = 0_u32;
                loop {
                    ctx.cancel.check()?;
                    rounds += 1;
                    total_rounds += 1;

                    let f_cur = nonlinear_prepared.residual(&t_cur, &ctx.cancel)?;
                    let diff: Vec<f64> = t_cur
                        .iter()
                        .zip(&t_before)
                        .map(|(now, prev)| now - prev)
                        .collect();
                    let cap = nonlinear_prepared.capacity_apply(&diff, &ctx.cancel)?;
                    let mut g = vec![0.0; n_total];
                    for i in 0..n_total {
                        g[i] = cap[i] + plan.theta * f_cur[i] + (1.0 - plan.theta) * f_prev[i];
                    }
                    let mut rhs = dofmap.reduce_vector(&g);
                    for value in &mut rhs {
                        *value = -*value;
                    }

                    let matrix_start = Instant::now();
                    let matrix = nonlinear_prepared.step_matrix(&t_cur, &ctx.cancel)?;
                    stats_tick(&mut stats, "assemble", matrix_start.elapsed());
                    let solve_start = Instant::now();
                    let outcome =
                        solve_spd_system(&matrix, rhs, &solve_opts, &ctx.cancel, &mut |_, _| {})
                            .map_err(step_factor_error)?;
                    match outcome.method_used {
                        LinearMethod::Direct => {
                            stats_tick(&mut stats, "factor", solve_start.elapsed())
                        }
                        LinearMethod::Pcg => stats_tick(&mut stats, "solve", solve_start.elapsed()),
                    }

                    let delta = apply_update(dofmap, &outcome.solution, &mut t_cur);

                    ctx.progress.event(ProgressEvent::Residuals {
                        iteration: total_rounds,
                        time: Some(step as f64 * plan.dt),
                        values: vec![("delta_T_inf".to_owned(), delta)],
                    });
                    ctx.progress(
                        Stage::Solve,
                        Some(rounds as f32 / u32::max(max_rounds, 1) as f32),
                        format!(
                            "time step {step}/{}: newton round {rounds}, \
                             |ΔT|∞ = {delta:.3e} K",
                            plan.n_steps
                        ),
                    );

                    let scale = t_cur.iter().copied().fold(0.0_f64, f64::max);
                    if delta < TOL_ABS_K + tol_rel * scale {
                        break;
                    }
                    if rounds >= max_rounds {
                        return Err(ThermalError::NotConverged {
                            iterations: rounds,
                            residual: delta,
                        });
                    }
                }
            }

            // Crank–Nicolson oscillation tripwire: warn ONCE per run when a
            // single step moves any node by more than 50 K (task M3-07);
            // later occurrences go to the debug log to keep long runs quiet.
            if plan.scheme == TimeScheme::CrankNicolson {
                let change = t_cur
                    .iter()
                    .zip(&t_before)
                    .fold(0.0_f64, |m, (a, b)| m.max((a - b).abs()));
                if change > CN_STEP_CHANGE_WARN_K {
                    if !cn_warned {
                        cn_warned = true;
                        let message = format!(
                            "crank_nicolson moved a node by {change:.1} K in \
                             a single time step (> {CN_STEP_CHANGE_WARN_K:.0} \
                             K): Δt is probably too large and the solution \
                             may oscillate; use backward_euler or a smaller \
                             time.step"
                        );
                        warn!(step, change_k = %change, "{message}");
                        ctx.log(LogLevel::Warn, "fema-thermal", message);
                    } else {
                        debug!(
                            step,
                            change_k = %change,
                            "crank_nicolson step change exceeds the \
                             oscillation tripwire (already warned)"
                        );
                    }
                }
            }

            // Snapshot capture: every scheduled step end at or before the
            // current one (contracts §11 — t = 0 was pushed above).
            while next_snap < snap_plan.len() && snap_plan[next_snap].0 == step {
                let (_, time) = snap_plan[next_snap];
                snapshot_times.push(time);
                snapshots.push(t_cur.clone());
                next_snap += 1;
            }

            // Probes: recorded every step (contracts §11).
            for (values, sampler) in probe_values.iter_mut().zip(&probes) {
                values.push(sampler.sample(mesh, &t_cur));
            }

            ctx.progress(
                Stage::Solve,
                Some(step as f32 / plan.n_steps as f32),
                format!(
                    "time step {step}/{}: t = {:.6} s",
                    plan.n_steps,
                    step as f64 * plan.dt
                ),
            );
        }
        Ok(())
    })?;

    let min = t_cur.iter().copied().fold(f64::INFINITY, f64::min);
    let max = t_cur.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    info!(
        steps = plan.n_steps,
        scheme = ?plan.scheme,
        dt_s = %plan.dt,
        snapshots = snapshots.len(),
        probes = probes.len(),
        newton_rounds = total_rounds,
        min_temperature_k = %min,
        max_temperature_k = %max,
        assemble_s = %stats.assemble_s,
        factor_s = %stats.factor_s,
        solve_s = %stats.solve_s,
        "transient thermal solve finished"
    );

    Ok((
        model,
        TransientSolution {
            snapshot_times,
            snapshots,
            probe_times,
            probe_values,
            final_temperature: t_cur,
        },
    ))
}

/// Adds a measured duration to the run-summary [`SolveStats`] bucket
/// `which` ("assemble", "factor" or "solve").
fn stats_tick(stats: &mut SolveStats, which: &str, elapsed: std::time::Duration) {
    match which {
        "assemble" => stats.assemble_s += elapsed.as_secs_f64(),
        "factor" => stats.factor_s += elapsed.as_secs_f64(),
        _ => stats.solve_s += elapsed.as_secs_f64(),
    }
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeMap;
    use std::sync::{Arc, Mutex};

    use approx::{assert_abs_diff_eq, assert_relative_eq};
    use fema_core::assign::{ElementMaterials, ResolvedMaterial};
    use fema_core::case::{BcSpec, LoadSpec, TimeScheme, TimeSpec};
    use fema_core::fem_input::FemInput;
    use fema_core::groups::{GroupDef, resolve_groups};
    use fema_core::material::{Conductivity, Material, MaterialSource};
    use fema_core::progress::ProgressSink;
    use fema_core::tools::ToolPaths;
    use fema_testkit::box_mesh::{BoxMeshSpec, box_mesh, face};
    use fema_testkit::cases::{
        conductor_material, face_group, thermal_transient_case, volume_group,
    };

    use super::*;

    /// The six box faces as one convection group definition.
    fn all_faces() -> GroupDef {
        face_group(&[
            face::XMIN,
            face::XMAX,
            face::YMIN,
            face::YMAX,
            face::ZMIN,
            face::ZMAX,
        ])
    }

    /// A conducting, cooling-capable material resolved for every tet
    /// (density and specific heat always present).
    fn conducting(k: f64, rho: f64, cp: f64) -> ResolvedMaterial {
        ResolvedMaterial {
            material: Material {
                name: "steel".to_owned(),
                description: None,
                density: Some(rho),
                elastic: None,
                yield_strength: None,
                ultimate_strength: None,
                conductivity: Some(Conductivity::Isotropic(k)),
                specific_heat: Some(cp),
                emissivity: None,
            },
            orientation: None,
            source: MaterialSource::Inline,
            assignment_index: 0,
        }
    }

    /// Bundles a box mesh, groups, a `thermal.transient` case and a single
    /// conducting material table into a [`FemInput`].
    #[allow(clippy::too_many_arguments)]
    fn transient_input(
        spec: BoxMeshSpec,
        groups: &[(&str, GroupDef)],
        bcs: Vec<BcSpec>,
        loads: Vec<LoadSpec>,
        time: TimeSpec,
        k: f64,
        rho: f64,
        cp: f64,
    ) -> FemInput<'static> {
        let mesh = Box::leak(Box::new(box_mesh(&spec)));
        let defs: BTreeMap<String, GroupDef> = groups
            .iter()
            .map(|(name, def)| ((*name).to_owned(), def.clone()))
            .collect();
        let groups = Box::leak(Box::new(
            resolve_groups(mesh, &defs).expect("box mesh resolves all group tags"),
        ));
        let case = Box::leak(Box::new(thermal_transient_case(
            "transient_test",
            time,
            defs,
            vec![conductor_material("steel", Vec::new(), k, cp, rho)],
            bcs,
            loads,
        )));
        let materials = Box::leak(Box::new(ElementMaterials {
            materials: vec![conducting(k, rho, cp)],
            tet_material: vec![0; mesh.n_tets()],
        }));
        FemInput::new(case, mesh, groups, materials)
    }

    /// A default backward-Euler `[time]` table starting at 500 K.
    fn time_spec(end: f64, step: f64) -> TimeSpec {
        TimeSpec {
            initial_temperature: Some(500.0),
            end,
            step,
            scheme: TimeScheme::BackwardEuler,
            output_times: Vec::new(),
            output_every: None,
            write_interval: None,
            max_courant: None,
        }
    }

    /// A `RunContext` whose events are recorded for assertions, plus the
    /// recording sink (used to capture the CN oscillation warning).
    struct RecordingSink(Mutex<Vec<ProgressEvent>>);

    impl ProgressSink for RecordingSink {
        fn event(&self, ev: ProgressEvent) {
            self.0.lock().expect("recording sink poisoned").push(ev);
        }
    }

    fn recording_ctx() -> (RunContext, Arc<RecordingSink>) {
        let sink = Arc::new(RecordingSink(Mutex::new(Vec::new())));
        let ctx = RunContext {
            progress: sink.clone() as Arc<dyn ProgressSink>,
            cancel: CancelToken::new(),
            tools: ToolPaths::default(),
        };
        (ctx, sink)
    }

    /// The stored thermal energy `E = 1ᵀ·C·T` [J]: the nodal capacity
    /// residual `C·T` (element_residual with the unscaled capacity blocks,
    /// no element loads) summed over all nodes.
    fn stored_energy(input: &FemInput, t: &[f64]) -> f64 {
        let mesh = input.mesh;
        let mat = &input.materials.materials[0].material;
        let product = mat.density.expect("test material has density")
            * mat.specific_heat.expect("test material has cp");
        let rho_cp = [product];
        let residual = element_residual(
            mesh.n_nodes(),
            mesh.n_tets(),
            &|e: usize, buf: &mut ElementBuffer| -> Result<(), FemError> {
                let coords = gather(&mesh.nodes, &mesh.tets[e]);
                let ce =
                    element_capacity(&coords, rho_cp[0]).map_err(|err| err.at_elem(e as u32))?;
                buf.dofs
                    .extend(mesh.tets[e].iter().map(|&node| node as usize));
                push_row_major(buf, &ce);
                Ok(())
            },
            t,
        )
        .expect("box tets have positive Jacobians");
        residual.iter().sum()
    }

    /// The total convection outflow `Q = Σ_faces ∫ h·(T − T∞) dA` [W]
    /// (positive = leaving the body, contracts §11 sign convention). This
    /// is the quantity `boundary_heat_flows` (task M3-09) reports per
    /// group; it is computed locally here because M3-09 is not merged yet.
    fn convection_outflow(input: &FemInput, t: &[f64]) -> f64 {
        let mesh = input.mesh;
        let mut q = 0.0_f64;
        for bc in &input.case.bcs {
            let BcSpec::Convection { group, h, ambient } = bc else {
                continue;
            };
            let resolved = input.groups.get(group).expect("test groups resolve");
            for &tri in &resolved.tris {
                let conn = &mesh.tris[tri as usize];
                let coords = gather(&mesh.nodes, conn);
                let contrib = convection_face(&coords, *h, *ambient);
                let t6: [f64; 6] = conn.map(|node| t[node as usize]);
                for i in 0..6 {
                    let k_t = (0..6).map(|j| contrib.k_face[(i, j)] * t6[j]).sum::<f64>();
                    q += k_t - contrib.f_face[i];
                }
            }
        }
        q
    }

    /// Nodal (unweighted) mean of a temperature field.
    fn mean(t: &[f64]) -> f64 {
        t.iter().sum::<f64>() / t.len() as f64
    }

    /// Acceptance (1): lumped cooling of a small block with convection on
    /// every face and Bi = h·L/k = 10·0.02/200 = 1e-3 ≪ 1. The nodal-mean
    /// temperature must follow `T_amb + (T₀ − T_amb)·exp(−hA/(ρcV)·t)`
    /// within 2 % at five sample times (relative to the driving ΔT = 200 K;
    /// the bound covers the BE time-discretization lag `exp(3·Δt/(2τ)) ≈
    /// 0.75 %` with Δt = τ/200 plus the O(Bi) spatial non-uniformity of
    /// ~0.1 %).
    #[test]
    fn pcg_transient_linear_fast_path_matches_direct() {
        let make = || {
            transient_input(
                BoxMeshSpec {
                    min: [0.0, 0.0, 0.0],
                    max: [0.1, 0.2, 0.2],
                    divisions: [2, 2, 2],
                },
                &[
                    ("hot", face_group(&[face::XMIN])),
                    ("cold", face_group(&[face::XMAX])),
                ],
                vec![
                    BcSpec::Temperature {
                        group: "hot".to_owned(),
                        value: 400.0,
                    },
                    BcSpec::Temperature {
                        group: "cold".to_owned(),
                        value: 300.0,
                    },
                ],
                Vec::new(),
                time_spec(0.5, 0.1),
                50.0,
                7850.0,
                450.0,
            )
        };
        let ctx = RunContext::new_silent();
        let direct_input = make();
        let (_, direct) = solve_transient(&direct_input, &ctx).expect("direct transient");
        let base = make();
        let mut case = (*base.case).clone();
        case.solver.method = Some(fema_core::case::SolverMethod::Pcg);
        case.solver.pcg_tolerance = Some(1.0e-12);
        case.solver.pcg_max_iterations = Some(5000);
        let case: &'static fema_core::case::Case = Box::leak(Box::new(case));
        let pcg_input = FemInput::new(case, base.mesh, base.groups, base.materials);
        let (_, pcg) = solve_transient(&pcg_input, &ctx).expect("PCG transient");
        assert_eq!(pcg.snapshot_times, direct.snapshot_times);
        for (a, b) in pcg.final_temperature.iter().zip(&direct.final_temperature) {
            assert_abs_diff_eq!(a, b, epsilon = 1.0e-5);
        }
    }

    #[test]
    fn lumped_cooling_matches_analytic_exponential() {
        const H: f64 = 10.0; // W/(m²·K)
        const T_AMB: f64 = 300.0; // K
        const T0: f64 = 500.0; // K
        const RHO: f64 = 7850.0; // kg/m³
        const CP: f64 = 450.0; // J/(kg·K)
        const SIDE: f64 = 0.02; // m
        const K: f64 = 200.0; // W/(m·K)

        let tau = RHO * CP * SIDE.powi(3) / (H * 6.0 * SIDE.powi(2)); // ρcV/(hA)
        let dt = tau / 200.0;
        let end = 3.0 * tau;
        let mut time = time_spec(end, dt);
        let sample_times = [0.25 * tau, 0.5 * tau, tau, 2.0 * tau, 3.0 * tau];
        time.output_times = sample_times.to_vec();

        let input = transient_input(
            BoxMeshSpec {
                min: [0.0, 0.0, 0.0],
                max: [SIDE; 3],
                divisions: [2, 2, 2],
            },
            &[("walls", all_faces())],
            vec![BcSpec::Convection {
                group: "walls".to_owned(),
                h: H,
                ambient: T_AMB,
            }],
            Vec::new(),
            time,
            K,
            RHO,
            CP,
        );
        let ctx = RunContext::new_silent();
        let (_, solution) = solve_transient(&input, &ctx).expect("lumped cooling solves");

        // t = 0 first, then the five sample times in order.
        assert_eq!(solution.snapshot_times.len(), 6);
        assert_eq!(solution.snapshot_times[0], 0.0);
        for (snapshot, &t) in solution.snapshots[1..].iter().zip(&sample_times) {
            let expected = T_AMB + (T0 - T_AMB) * (-t / tau).exp();
            assert!(
                approx::relative_eq!(
                    mean(snapshot) - T_AMB,
                    expected - T_AMB,
                    max_relative = 0.02
                ),
                "lumped cooling at t = {t:.1} s (τ = {tau:.1} s): got {}, expected {}",
                mean(snapshot) - T_AMB,
                expected - T_AMB
            );
        }
        // The block actually cools monotonically toward the ambient.
        assert!(mean(&solution.final_temperature) < 350.0);
    }

    /// Acceptance (2): the energy stored in the body, `ΔE = E(t_end) − E(0)`
    /// with `E = 1ᵀ·C·T`, equals the time-integrated net boundary heat flow
    /// (the convection outflow `Q = ∫h(T − T∞)dA`, the M3-09 quantity)
    /// within 1 % for backward Euler and 0.5 % for Crank–Nicolson.
    ///
    /// `∫Q dt` is integrated with the trapezoidal rule over the per-step
    /// states, which is *exactly* the discrete balance CN implies
    /// (`ΔE = −Δt·(Q_n + Q_{n+1})/2` per step); for BE the discrete balance
    /// uses the right endpoint `ΔE = −Δt·Q_{n+1}`, so the trapezoid lags by
    /// `Δt·Q₀/2 ≈ 0.4 %` of the total with Δt = τ/200 — the 1 % bound
    /// covers it with margin.
    #[test]
    fn energy_balance_over_the_run() {
        const H: f64 = 50.0; // W/(m²·K)
        const T_AMB: f64 = 300.0; // K
        const RHO: f64 = 7850.0; // kg/m³
        const CP: f64 = 450.0; // J/(kg·K)
        const SIDE: f64 = 0.1; // m

        let tau = RHO * CP * SIDE.powi(3) / (H * 6.0 * SIDE.powi(2));
        let dt = tau / 200.0;
        let mut time = time_spec(tau, dt);
        time.output_every = Some(1); // snapshot every step → the per-step states

        let make_input = |scheme| {
            let mut time = time.clone();
            time.scheme = scheme;
            transient_input(
                BoxMeshSpec {
                    min: [0.0, 0.0, 0.0],
                    max: [SIDE; 3],
                    divisions: [2, 2, 2],
                },
                &[("walls", all_faces())],
                vec![BcSpec::Convection {
                    group: "walls".to_owned(),
                    h: H,
                    ambient: T_AMB,
                }],
                Vec::new(),
                time,
                50.0,
                RHO,
                CP,
            )
        };

        for (scheme, bound) in [
            (TimeScheme::BackwardEuler, 0.01),
            (TimeScheme::CrankNicolson, 0.005),
        ] {
            let input = make_input(scheme);
            let ctx = RunContext::new_silent();
            let (_, solution) = solve_transient(&input, &ctx).expect("cooling run solves");

            // Trapezoidal ∫Q dt over the per-step states (snapshot i is the
            // state at time i·Δt).
            let mut integral = 0.0_f64;
            for window in solution.snapshots.windows(2) {
                let q_mid = 0.5
                    * (convection_outflow(&input, &window[0])
                        + convection_outflow(&input, &window[1]));
                integral += dt * q_mid;
            }
            assert!(integral > 0.0, "the body must lose heat");

            let e0 = stored_energy(&input, &solution.snapshots[0]);
            let e_end = stored_energy(&input, &solution.final_temperature);
            let loss = e0 - e_end;
            assert!(loss > 0.0, "{scheme:?}: the stored energy must decrease");
            assert!(
                approx::relative_eq!(loss, integral, max_relative = bound),
                "{scheme:?}: energy balance over the run: loss {loss} vs integral {integral}"
            );
        }
    }

    /// Acceptance (3): backward Euler with Δt = 10·τ stays stable (no node
    /// overshoots below the ambient), while Crank–Nicolson with the same
    /// Δt oscillates (its amplification factor 1 − λΔt/2 goes negative) and
    /// trips the 50 K step-change warning — exactly once for the run.
    #[test]
    fn backward_euler_is_stable_and_cn_trips_the_oscillation_warning() {
        const H: f64 = 50.0;
        const T_AMB: f64 = 300.0;
        const RHO: f64 = 7850.0;
        const CP: f64 = 450.0;
        const SIDE: f64 = 0.1;

        let tau = RHO * CP * SIDE.powi(3) / (H * 6.0 * SIDE.powi(2));
        let dt = 10.0 * tau;
        let base = time_spec(2.0 * dt, dt);

        let make_input = |scheme| {
            let mut time = base.clone();
            time.scheme = scheme;
            transient_input(
                BoxMeshSpec {
                    min: [0.0, 0.0, 0.0],
                    max: [SIDE; 3],
                    divisions: [2, 2, 2],
                },
                &[("walls", all_faces())],
                vec![BcSpec::Convection {
                    group: "walls".to_owned(),
                    h: H,
                    ambient: T_AMB,
                }],
                Vec::new(),
                time,
                50.0,
                RHO,
                CP,
            )
        };

        // BE: two steps of ×1/11 each; nothing below the ambient, no warning.
        let (ctx, sink) = recording_ctx();
        let (_, be) = solve_transient(&make_input(TimeScheme::BackwardEuler), &ctx)
            .expect("backward euler stays stable");
        let min_be = be
            .final_temperature
            .iter()
            .copied()
            .fold(f64::INFINITY, f64::min);
        assert!(
            min_be >= T_AMB - 1.0e-6,
            "backward euler must not overshoot below the ambient (min = {min_be})"
        );
        assert!(
            !sink
                .0
                .lock()
                .expect("sink poisoned")
                .iter()
                .any(|ev| matches!(
                    ev,
                    ProgressEvent::Log {
                        level: LogLevel::Warn,
                        ..
                    }
                )),
            "backward euler must not trip the oscillation warning"
        );

        // CN: amplification (1 − 10·θ)/(1 + 10·θ) = −2/3 — the first step
        // lands BELOW the ambient and moves every node by ~364 K, so the
        // tripwire fires (once).
        let (ctx, sink) = recording_ctx();
        let (_, cn) = solve_transient(&make_input(TimeScheme::CrankNicolson), &ctx)
            .expect("cn runs (oscillating, but bounded)");
        let min_cn = cn
            .snapshots
            .iter()
            .flat_map(|snapshot| snapshot.iter())
            .copied()
            .fold(f64::INFINITY, f64::min);
        assert!(
            min_cn < T_AMB,
            "crank–nicolson must overshoot below the ambient at Δt = 10·τ \
             (min = {min_cn})"
        );
        let warnings = sink
            .0
            .lock()
            .expect("sink poisoned")
            .iter()
            .filter(|ev| {
                matches!(
                    ev,
                    ProgressEvent::Log {
                        level: LogLevel::Warn,
                        ..
                    }
                )
            })
            .count();
        assert_eq!(warnings, 1, "the CN tripwire must warn exactly once");
    }

    /// Acceptance (4): a heated block (volume heat + convection everywhere)
    /// starting at the ambient runs to t = 5·τ (the lumped time constant
    /// dominates: the first conduction mode decays with τ ≈ 72 s ≪ τ_lumped
    /// ≈ 589 s), and the final field matches `solve_steady` within 0.5 %
    /// (the remaining transient offset is e⁻⁵ ≈ 0.7 % of the 16.7 K rise,
    /// i.e. ~0.11 K ≈ 0.03 %).
    #[test]
    fn transient_endpoint_matches_steady_solution() {
        const H: f64 = 100.0; // W/(m²·K)
        const T_AMB: f64 = 300.0; // K
        const RHO: f64 = 7850.0; // kg/m³
        const CP: f64 = 450.0; // J/(kg·K)
        const SIDE: f64 = 0.1; // m
        const Q_V: f64 = 1.0e5; // W/m³

        let tau = RHO * CP * SIDE.powi(3) / (H * 6.0 * SIDE.powi(2));
        let dt = tau / 100.0;
        let mut time = time_spec(5.0 * tau, dt);
        time.initial_temperature = Some(T_AMB);

        let input = transient_input(
            BoxMeshSpec {
                min: [0.0, 0.0, 0.0],
                max: [SIDE; 3],
                divisions: [2, 2, 2],
            },
            &[("walls", all_faces()), ("body", volume_group(&[1]))],
            vec![BcSpec::Convection {
                group: "walls".to_owned(),
                h: H,
                ambient: T_AMB,
            }],
            vec![LoadSpec::VolumeHeat {
                group: "body".to_owned(),
                power_density: Q_V,
            }],
            time,
            50.0,
            RHO,
            CP,
        );
        let ctx = RunContext::new_silent();
        let (_, transient) = solve_transient(&input, &ctx).expect("transient solves");
        let (_, steady) = crate::steady::solve_steady(&input, &ctx).expect("steady solves");

        for (a, b) in transient.final_temperature.iter().zip(&steady.temperature) {
            assert!(
                approx::relative_eq!(a, b, max_relative = 0.005),
                "transient → steady endpoint: {a} vs {b}"
            );
        }
        // The block must have heated up measurably on the way.
        assert!(mean(&transient.final_temperature) > T_AMB + 10.0);
    }

    /// CN and BE agree when Δt is small: with Δt = τ/100 both schemes sit
    /// within ~0.5 % of the exact exponential decay, so their final fields
    /// differ by at most ~1 K (bound: 2 K of the 200 K driving ΔT).
    #[test]
    fn cn_and_backward_euler_agree_at_small_steps() {
        const H: f64 = 50.0;
        const T_AMB: f64 = 300.0;
        const RHO: f64 = 7850.0;
        const CP: f64 = 450.0;
        const SIDE: f64 = 0.1;

        let tau = RHO * CP * SIDE.powi(3) / (H * 6.0 * SIDE.powi(2));
        let dt = tau / 100.0;
        let base = time_spec(tau, dt);

        let make_input = |scheme| {
            let mut time = base.clone();
            time.scheme = scheme;
            transient_input(
                BoxMeshSpec {
                    min: [0.0, 0.0, 0.0],
                    max: [SIDE; 3],
                    divisions: [2, 2, 2],
                },
                &[("walls", all_faces())],
                vec![BcSpec::Convection {
                    group: "walls".to_owned(),
                    h: H,
                    ambient: T_AMB,
                }],
                Vec::new(),
                time,
                50.0,
                RHO,
                CP,
            )
        };

        let ctx = RunContext::new_silent();
        let (_, be) =
            solve_transient(&make_input(TimeScheme::BackwardEuler), &ctx).expect("be solves");
        let (_, cn) =
            solve_transient(&make_input(TimeScheme::CrankNicolson), &ctx).expect("cn solves");

        for (a, b) in cn.final_temperature.iter().zip(&be.final_temperature) {
            assert!(
                (a - b).abs() <= 2.0,
                "CN and BE must agree at small Δt (|ΔT| = {})",
                (a - b).abs()
            );
        }
    }

    /// `t = 0` records the uniform `initial_temperature` over every node
    /// (snapshot and probes), as task M3-07 requires; prescribed temperatures
    /// are imposed from `t = 0⁺` and stay exact through every later step and
    /// snapshot. Free nodes heat up toward the prescribed face.
    #[test]
    fn prescribed_temperature_nodes_start_uniform_then_stay_fixed() {
        const T_FIXED: f64 = 400.0;
        const T_INIT: f64 = 300.0;
        let mut time = time_spec(20.0, 1.0);
        // Start below the prescribed face so the free nodes heat up toward it.
        time.initial_temperature = Some(T_INIT);
        let input = transient_input(
            BoxMeshSpec {
                min: [0.0, 0.0, 0.0],
                max: [0.1, 0.1, 0.1],
                divisions: [2, 2, 2],
            },
            &[("fixed", face_group(&[face::XMIN])), ("walls", all_faces())],
            vec![
                BcSpec::Temperature {
                    group: "fixed".to_owned(),
                    value: T_FIXED,
                },
                BcSpec::Convection {
                    group: "walls".to_owned(),
                    h: 25.0,
                    ambient: T_INIT,
                },
            ],
            Vec::new(),
            time,
            50.0,
            7850.0,
            450.0,
        );
        // Probe on the prescribed xmin face (`(0, 0.05, 0.05)` is a mesh
        // node of the 2×2×2 box).
        let mut case = input.case.clone();
        case.probes = vec![fema_core::case::ProbeSpec {
            name: "fixed_face".to_owned(),
            point: [0.0, 0.05, 0.05],
        }];
        let case = Box::leak(Box::new(case));
        let input = FemInput { case, ..input };
        let ctx = RunContext::new_silent();
        let (_, solution) = solve_transient(&input, &ctx).expect("prescribed run solves");

        let mesh = input.mesh;
        let fixed_nodes: Vec<usize> = (0..mesh.n_nodes())
            .filter(|&n| mesh.nodes[n][0] == 0.0)
            .collect();

        // t = 0 is the uniform initial field, including prescribed nodes
        // (snapshot and probe).
        assert_eq!(solution.snapshot_times[0], 0.0);
        for &t in &solution.snapshots[0] {
            assert_abs_diff_eq!(t, T_INIT, epsilon = 1.0e-12);
        }
        assert_eq!(solution.probe_times[0], 0.0);
        assert_abs_diff_eq!(solution.probe_values[0][0], T_INIT, epsilon = 1.0e-12);
        // From step 1 onward the prescribed nodes are pinned at the BC value
        // (probes record every step, including t = 0).
        assert_eq!(solution.probe_values[0].len(), 21);
        for &value in &solution.probe_values[0][1..] {
            assert_eq!(
                value, T_FIXED,
                "probe on the prescribed face must stay exactly at the BC value"
            );
        }
        for snapshot in &solution.snapshots[1..] {
            for &node in &fixed_nodes {
                assert_eq!(
                    snapshot[node], T_FIXED,
                    "prescribed nodes must stay exactly at the BC value"
                );
            }
        }
        // Free nodes: heated by conduction from the 400 K face, bounded by
        // the prescribed value. The consistent-mass discretization of the
        // instantaneous t = 0 BC jump can undershoot the 300 K ambient on
        // this coarse 2×2×2 mesh (measured ≈ 298.4 K; the wiggle shrinks
        // with mesh refinement and is gone at 4×4×4), so the lower guard is
        // 298 K rather than 300 K.
        let mut min_free = f64::INFINITY;
        let mut max_free = f64::NEG_INFINITY;
        for (node, &t) in solution.final_temperature.iter().enumerate() {
            if mesh.nodes[node][0] > 0.0 {
                min_free = min_free.min(t);
                max_free = max_free.max(t);
            }
        }
        assert!(
            min_free > 298.0,
            "free nodes stay near the 300 K ambient (min {min_free})"
        );
        assert!(
            max_free < T_FIXED + 1.0e-9,
            "free nodes never exceed the prescribed 400 K face (max {max_free})"
        );
        assert!(
            max_free > 300.5,
            "free nodes heat up measurably from the fixed face (max {max_free})"
        );
    }

    /// The radiation path: a block cooling by radiation alone (no
    /// convection, no Dirichlet — the time-step matrix is SPD through its
    /// capacity part) runs the inner Newton, cools measurably and stays
    /// physical.
    #[test]
    fn radiation_cools_the_block_through_the_inner_newton() {
        let time = time_spec(500.0, 50.0);
        let input = transient_input(
            BoxMeshSpec {
                min: [0.0, 0.0, 0.0],
                max: [0.1, 0.1, 0.1],
                divisions: [2, 2, 2],
            },
            &[("walls", all_faces())],
            vec![BcSpec::Radiation {
                group: "walls".to_owned(),
                emissivity: Some(0.8),
                ambient: 300.0,
            }],
            Vec::new(),
            time,
            50.0,
            7850.0,
            450.0,
        );
        let ctx = RunContext::new_silent();
        let (_, solution) = solve_transient(&input, &ctx).expect("radiation cooling solves");

        // The block cooled (600 K → below 590 K) and stays physical.
        let max_final = solution
            .final_temperature
            .iter()
            .copied()
            .fold(f64::NEG_INFINITY, f64::max);
        assert!(max_final < 590.0, "the block must cool (max = {max_final})");
        assert!(
            solution
                .final_temperature
                .iter()
                .all(|&t| t.is_finite() && t > 300.0),
            "temperatures stay positive and above the ambient"
        );
        // Probe histories are complete (every step incl. t = 0).
        assert_eq!(solution.probe_times.len(), 11);
    }

    /// Snapshots and probes follow contracts §11: default ≈ 20 evenly
    /// spaced snapshots including t = 0 and t_end, probe times at every
    /// step, and a probe inside the mesh interpolates the field (at the
    /// uniform start it reads exactly T₀).
    #[test]
    fn snapshots_and_probes_follow_the_contract() {
        let time = time_spec(100.0, 2.5); // 40 steps
        let mut time = time;
        time.output_times = vec![10.0, 50.0];
        let input = transient_input(
            BoxMeshSpec {
                min: [0.0, 0.0, 0.0],
                max: [0.1, 0.1, 0.1],
                divisions: [2, 2, 2],
            },
            &[("walls", all_faces())],
            vec![BcSpec::Convection {
                group: "walls".to_owned(),
                h: 25.0,
                ambient: 300.0,
            }],
            Vec::new(),
            time,
            50.0,
            7850.0,
            450.0,
        );

        // Probes: one exactly on a mesh node (the box center node) and one
        // outside the mesh (nearest-node fallback).
        let mut case = input.case.clone();
        case.probes = vec![
            fema_core::case::ProbeSpec {
                name: "center".to_owned(),
                point: [0.05, 0.05, 0.05],
            },
            fema_core::case::ProbeSpec {
                name: "outside".to_owned(),
                point: [-1.0, -1.0, -1.0],
            },
        ];
        let case = Box::leak(Box::new(case));
        let input = FemInput { case, ..input };

        let ctx = RunContext::new_silent();
        let (_, solution) = solve_transient(&input, &ctx).expect("probed run solves");

        // Snapshots: t = 0 + the two output times.
        assert_eq!(solution.snapshot_times, vec![0.0, 10.0, 50.0]);
        assert_eq!(solution.snapshots.len(), 3);

        // Probes: every step incl. t = 0.
        assert_eq!(solution.probe_times.len(), 41);
        assert_abs_diff_eq!(solution.probe_times[0], 0.0, epsilon = 0.0);
        assert_abs_diff_eq!(solution.probe_times[40], 100.0, epsilon = 1.0e-9);
        assert_eq!(solution.probe_values.len(), 2);
        for values in &solution.probe_values {
            assert_eq!(values.len(), 41);
        }
        // At t = 0 the field is uniform: both probes read exactly T₀.
        for values in &solution.probe_values {
            assert_abs_diff_eq!(values[0], 500.0, epsilon = 1.0e-9);
        }
        // The center probe tracks its node exactly (it IS that node); the
        // outside probe falls back to the nearest node (the corner).
        let center_node = (0..input.mesh.n_nodes())
            .find(|&n| input.mesh.nodes[n] == [0.05, 0.05, 0.05])
            .expect("the box center is a node");
        assert_relative_eq!(
            solution.probe_values[0][40],
            solution.final_temperature[center_node],
            epsilon = 1.0e-12
        );
        let nearest = (0..input.mesh.n_nodes())
            .min_by(|&a, &b| {
                let da: f64 = input.mesh.nodes[a].iter().map(|c| c * c).sum();
                let db: f64 = input.mesh.nodes[b].iter().map(|c| c * c).sum();
                da.total_cmp(&db)
            })
            .expect("non-empty mesh");
        assert_relative_eq!(
            solution.probe_values[1][40],
            solution.final_temperature[nearest],
            epsilon = 1.0e-12
        );
    }

    /// Default snapshots (no `output_times`, no `output_every`): ~20 evenly
    /// spaced step ends including both endpoints.
    #[test]
    fn default_snapshots_are_evenly_spaced() {
        let time = time_spec(100.0, 2.5); // 40 steps
        let input = transient_input(
            BoxMeshSpec {
                min: [0.0, 0.0, 0.0],
                max: [0.1, 0.1, 0.1],
                divisions: [2, 2, 2],
            },
            &[("walls", all_faces())],
            vec![BcSpec::Convection {
                group: "walls".to_owned(),
                h: 25.0,
                ambient: 300.0,
            }],
            Vec::new(),
            time,
            50.0,
            7850.0,
            450.0,
        );
        let ctx = RunContext::new_silent();
        let (_, solution) = solve_transient(&input, &ctx).expect("run solves");

        assert_eq!(solution.snapshot_times.len(), 21);
        assert_eq!(solution.snapshot_times[0], 0.0);
        assert_eq!(solution.snapshot_times[20], 100.0);
        for (index, &t) in solution.snapshot_times.iter().enumerate() {
            assert_abs_diff_eq!(t, index as f64 * 5.0, epsilon = 1.0e-9);
        }
        // The last snapshot is the final state.
        assert_eq!(solution.snapshots[20], solution.final_temperature);
    }

    /// A material without `density` (or without `specific_heat`) is
    /// rejected naming the material and the missing property — the
    /// caller-side ρ·c_p resolution the capacity contract requires.
    #[test]
    fn missing_density_or_cp_names_the_material() {
        let base_spec = BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [0.1, 0.1, 0.1],
            divisions: [2, 2, 2],
        };
        let groups = [("walls", all_faces())];
        let bcs = vec![BcSpec::Convection {
            group: "walls".to_owned(),
            h: 25.0,
            ambient: 300.0,
        }];

        // No density.
        let mesh = Box::leak(Box::new(box_mesh(&base_spec)));
        let defs: BTreeMap<String, GroupDef> = groups
            .iter()
            .map(|(name, def)| ((*name).to_owned(), def.clone()))
            .collect();
        let resolved_groups = Box::leak(Box::new(
            resolve_groups(mesh, &defs).expect("box mesh resolves all group tags"),
        ));
        let case = Box::leak(Box::new(thermal_transient_case(
            "no_density",
            time_spec(10.0, 1.0),
            defs.clone(),
            vec![conductor_material("steel", Vec::new(), 50.0, 450.0, 7850.0)],
            bcs.clone(),
            Vec::new(),
        )));
        let mut material = conducting(50.0, 7850.0, 450.0);
        material.material.density = None;
        let materials = Box::leak(Box::new(ElementMaterials {
            materials: vec![material],
            tet_material: vec![0; mesh.n_tets()],
        }));
        let input = FemInput::new(case, mesh, resolved_groups, materials);
        let ctx = RunContext::new_silent();
        let error = solve_transient(&input, &ctx).expect_err("no density");
        let ThermalError::MissingProperty { material, property } = error else {
            panic!("expected MissingProperty, got {error:?}");
        };
        assert_eq!(material, "steel");
        assert_eq!(property, "density");

        // No specific heat.
        let mut material = conducting(50.0, 7850.0, 450.0);
        material.material.specific_heat = None;
        let materials = Box::leak(Box::new(ElementMaterials {
            materials: vec![material],
            tet_material: vec![0; mesh.n_tets()],
        }));
        let input = FemInput::new(case, mesh, resolved_groups, materials);
        let error = solve_transient(&input, &ctx).expect_err("no cp");
        let ThermalError::MissingProperty { material, property } = error else {
            panic!("expected MissingProperty, got {error:?}");
        };
        assert_eq!(material, "steel");
        assert_eq!(property, "cp");
    }

    /// Invalid `[time]` tables are rejected with the offending key: no
    /// table at all, a step that does not divide `end`, and a missing
    /// `initial_temperature`.
    #[test]
    fn invalid_time_tables_are_rejected() {
        let spec = BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [0.1, 0.1, 0.1],
            divisions: [2, 2, 2],
        };
        let groups = [("walls", all_faces())];
        let bcs = vec![BcSpec::Convection {
            group: "walls".to_owned(),
            h: 25.0,
            ambient: 300.0,
        }];

        // (a) No [time] table at all.
        let input = transient_input(
            spec,
            &groups,
            bcs.clone(),
            Vec::new(),
            time_spec(10.0, 1.0),
            50.0,
            7850.0,
            450.0,
        );
        let no_time = Box::leak(Box::new(fema_core::case::Case {
            time: None,
            ..input.case.clone()
        }));
        let input = FemInput {
            case: no_time,
            ..input
        };
        let ctx = RunContext::new_silent();
        let error = solve_transient(&input, &ctx).expect_err("no [time]");
        assert!(
            error.to_string().contains("no [time] table"),
            "unexpected message: {error}"
        );

        // (b) step does not divide end.
        let input = transient_input(
            spec,
            &groups,
            bcs.clone(),
            Vec::new(),
            time_spec(10.0, 0.7),
            50.0,
            7850.0,
            450.0,
        );
        let error = solve_transient(&input, &ctx).expect_err("step does not divide end");
        assert!(
            error.to_string().contains("does not divide"),
            "unexpected message: {error}"
        );

        // (c) missing initial_temperature.
        let mut time = time_spec(10.0, 1.0);
        time.initial_temperature = None;
        let input = transient_input(spec, &groups, bcs, Vec::new(), time, 50.0, 7850.0, 450.0);
        let error = solve_transient(&input, &ctx).expect_err("no initial temperature");
        assert!(
            error.to_string().contains("initial_temperature"),
            "unexpected message: {error}"
        );
    }
}
