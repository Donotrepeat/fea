//! Steady-state thermal solver — task M3-06 (contracts §11).
//!
//! [`solve_steady`] runs the full steady thermal pipeline:
//!
//! 1. **Build** — [`build_thermal_model`] builds the DOF map (thermal DOF
//!    numbering `dof = node`, prescribed by the fixed-temperature BCs), the
//!    sparsity pattern (tets **plus** convection/radiation face
//!    pseudo-elements) and the conductivity tensors.
//! 2. **Assemble** — the global conductance `K = Σ K_e` (task M3-01) plus
//!    the constant convection face matrices `K_c = h ∫ N Nᵀ dA` (task
//!    M3-04) scatter into the pattern; the right-hand side carries the
//!    reduced source vector [`thermal_loads`] (task M3-03: heat flux,
//!    surface heat, volume heat), the convection ambient loads
//!    `h T∞ ∫ N dA`, and the lifting of prescribed temperatures (contracts
//!    §9.4 assembly).
//! 3. **Solve** —
//!    * **Without active radiation** (no `[[bc]] radiation`, or every one
//!      with `ε = 0`) `K` is symmetric positive definite thanks to either a
//!      prescribed temperature or at least one convection BC, and a *single*
//!      Cholesky solve finishes the job.
//!    * **With radiation** the outflow `ε σ (T⁴ − T_amb⁴)` is nonlinear
//!      (task M3-05, residual positive = outflow): Newton iteration
//!      `T_{k+1} = solve(K + J_rad(T_k), f − r_rad(T_k))`. Each iteration
//!      re-assembles the radiation tangent `J_rad(T_k)` and the linearized
//!      radiation load `J_rad(T_k)·T_k − r_rad(T_k)` into the *same*
//!      sparsity pattern, refactorizes and solves, until
//!      `‖ΔT‖∞ < tol_abs + tol_rel·‖T‖∞` with `tol_abs = 1e-8 K` and
//!      `tol_rel = [solver] newton_tolerance` (default 1e-8, contracts §5).
//!      One sparsity pattern is reused across all iterations; every
//!      iteration refactorizes because the tangent changes with `T`. The
//!      iteration starts from the linear (ε = 0) solution when `K` is
//!      nonsingular — the first Newton correction stays small and the
//!      convergence is quadratic; a radiation-only model (no fixed
//!      temperature, no convection — `K` alone singular) starts from the
//!      mean of the prescribed temperatures and BC ambient temperatures,
//!      because `K + J_rad(T)` is positive definite even when `K` is not.
//! 4. **Expand** — the equation-space solution maps back to nodal
//!    temperatures ([`DofMap::expand`]).
//!
//! Progress goes through [`RunContext`]: `Stage::Assemble` / `Stage::Solve`
//! stage events, a [`ProgressEvent::Residuals`] event per Newton iteration
//! (the update norm ‖ΔT‖∞) and a `StageProgress` message per iteration;
//! cancellation is checked at entry and every iteration. Timings land in
//! [`SolveStats`]; `factor_s` accumulates *every* refactorization (the
//! linear-path factorization plus one per Newton iteration).

use std::time::Instant;

use fema_core::constants::ZERO_CELSIUS;
use fema_core::fem_input::FemInput;
use fema_core::ids::Vec3;
use fema_core::mesh::Mesh;
use fema_core::progress::{ProgressEvent, RunContext, Stage};
use fema_fem::assembly::{AssembledSystem, ElementBuffer, assemble};
use fema_fem::dofmap::DofMap;
use fema_fem::error::FemError;
use fema_fem::geometry::gather;
use fema_fem::pattern::SpMat;
use fema_fem::solver::{LinearMethod, SolverError, SpdSolveOptions, solve_spd_system};
use fema_post::summary::SolveStats;
use nalgebra::SMatrix;
use tracing::{debug, info};

use crate::bcs::thermal_loads;
use crate::conductivity::element_conductivity;
use crate::convection::convection_face;
use crate::error::ThermalError;
use crate::model::{FaceBcKind, ThermalModel, build_thermal_model, resolve_bc_faces};
use crate::radiation::{linearized_radiation_load, radiation_face};

/// Default relative Newton tolerance (contracts §5 `[solver]
/// newton_tolerance`).
pub(crate) const DEFAULT_NEWTON_TOLERANCE: f64 = 1.0e-8;
/// Default Newton iteration limit (contracts §5 `[solver]
/// max_newton_iterations`).
pub(crate) const DEFAULT_MAX_NEWTON_ITERATIONS: u32 = 30;
/// Absolute floor of the Newton update criterion `‖ΔT‖∞ < tol_abs +
/// tol_rel·‖T‖∞` [K] (task M3-06). Shared with the transient θ-scheme
/// Newton (task M3-07), which converges with the same tolerance.
pub(crate) const TOL_ABS_K: f64 = 1.0e-8;
/// Fallback initial guess [K] when the case carries no prescribed
/// temperature and no convection/radiation ambient to average (20 °C).
const FALLBACK_GUESS_K: f64 = ZERO_CELSIUS + 20.0;
/// Hint of [`ThermalError::Underconstrained`] (task M3-06 wording).
const UNDERCONSTRAINED_HINT: &str = "add a fixed temperature or convection BC \
     (a radiation BC also anchors the temperature level)";

/// Solution of a steady thermal analysis (contracts §11).
#[derive(Debug, Clone, PartialEq)]
pub struct SteadySolution {
    /// Nodal temperature [K], one entry per mesh node (thermal DOF
    /// numbering: `dof = node`, contracts §9.3).
    pub temperature: Vec<f64>,
    /// Number of Newton iterations the radiation solve needed. `0` means the
    /// linear (no active radiation) path took a single Cholesky solve.
    pub newton_iterations: u32,
    /// Solver statistics; `factor_s` accumulates every refactorization.
    pub stats: SolveStats,
}

/// One prepared radiation face: everything the per-iteration residual and
/// tangent need that does not change between Newton iterations.
pub(crate) struct RadFace {
    /// The face's 6 mesh nodes (thermal DOFs, contracts §9.3).
    pub(crate) dofs: [usize; 6],
    /// The face's nodal coordinates (contracts §2.1 Tri6 ordering).
    pub(crate) coords: [Vec3; 6],
    /// Emissivity in [0, 1] (validated by `resolve_bc_faces`).
    pub(crate) eps: f64,
    /// Ambient temperature [K].
    pub(crate) t_amb: f64,
}

/// Solves the case's steady-state thermal analysis (contracts §11, task
/// M3-06), returning the built [`ThermalModel`] and the [`SteadySolution`].
///
/// See the [module docs](self) for the pipeline, the sign conventions
/// (heat flux > 0 = into the body, radiation outflow positive) and the
/// Newton scheme.
///
/// # Errors
/// * [`ThermalError::Underconstrained`] when nothing anchors the temperature
///   level (no fixed temperature, convection or active radiation BC) and the
///   conductance matrix is singular — with the "add a fixed temperature or
///   convection BC" hint.
/// * [`ThermalError::NotConverged`] when the radiation Newton iteration
///   exhausts `[solver] max_newton_iterations`.
/// * [`ThermalError::Cancelled`] when the context's cancellation token fires.
/// * Every error of [`build_thermal_model`], [`thermal_loads`] and the
///   assembly ([`ThermalError::Fem`], e.g. a negative Jacobian naming the
///   element).
pub fn solve_steady(
    input: &FemInput,
    ctx: &RunContext,
) -> Result<(ThermalModel, SteadySolution), ThermalError> {
    ctx.cancel.check()?;

    let model = build_thermal_model(input)?;
    let mesh = input.mesh;
    let n_tets = mesh.n_tets();
    let dofmap = &model.dofmap;

    let mut stats = SolveStats {
        n_dofs: dofmap.n_physical(),
        n_eq: dofmap.n_eq(),
        nnz: model.pattern.nnz(),
        ..SolveStats::default()
    };

    // ---- Prepare the BC faces: the constant convection contributions are
    // computed once; the radiation faces keep their constant parts.
    let mut conv_prepared: Vec<([usize; 6], SMatrix<f64, 6, 6>, [f64; 6])> = Vec::new();
    let mut rad_prepared: Vec<RadFace> = Vec::new();
    let mut ambient_pool: Vec<f64> = Vec::new();
    for face in resolve_bc_faces(input)? {
        let conn = &mesh.tris[face.tri as usize];
        let dofs: [usize; 6] = conn.map(|node| node as usize);
        match face.kind {
            FaceBcKind::Convection { h, t_amb } => {
                let coords = gather(&mesh.nodes, conn);
                let contrib = convection_face(&coords, h, t_amb);
                conv_prepared.push((dofs, contrib.k_face, contrib.f_face));
                ambient_pool.push(t_amb);
            }
            FaceBcKind::Radiation { eps, t_amb } => {
                let coords = gather(&mesh.nodes, conn);
                rad_prepared.push(RadFace {
                    dofs,
                    coords,
                    eps,
                    t_amb,
                });
                ambient_pool.push(t_amb);
            }
        }
    }
    // Radiation is only *active* when some emissivity is positive: ε = 0
    // faces contribute exactly nothing and the solve stays linear.
    let has_radiation = rad_prepared.iter().any(|face| face.eps > 0.0);
    let has_dirichlet = dofmap.prescribed_dofs().next().is_some();
    let has_convection = !conv_prepared.is_empty();

    // A fully insulated model with no prescribed temperature is singular
    // (the constant temperature mode is free). Fail with the hint before any
    // factorization. An active radiation BC would still stabilize the
    // nonlinear system, so it counts as a stabilizer here.
    if !has_dirichlet && !has_convection && !has_radiation {
        return Err(ThermalError::Underconstrained(
            UNDERCONSTRAINED_HINT.to_owned(),
        ));
    }

    // ---- Assemble the linear (ε = 0) system: K = Σ K_e + Σ K_c with the
    // convection ambient loads in the rhs; the source loads are reduced and
    // added right after. Prescribed-temperature lifting is inside `assemble`.
    let n_linear_elems = n_tets + conv_prepared.len();
    let k_tensors = &model.k_tensors;
    let tet_material = &input.materials.tet_material;
    let linear_element = |e: usize, buf: &mut ElementBuffer| -> Result<(), FemError> {
        if e < n_tets {
            return push_tet_conductivity(e, buf, mesh, tet_material, k_tensors);
        }
        let (dofs, k_face, f_face) = &conv_prepared[e - n_tets];
        buf.dofs.extend_from_slice(dofs);
        push_row_major(buf, k_face);
        buf.fe.extend_from_slice(f_face);
        Ok(())
    };

    let assemble_start = Instant::now();
    let (linear, load_eq): (AssembledSystem, Vec<f64>) =
        ctx.stage(Stage::Assemble, || -> Result<_, ThermalError> {
            let load = thermal_loads(input, &model)?;
            let load_eq = dofmap.reduce_vector(&load);
            let system = assemble(
                &model.pattern,
                dofmap,
                n_linear_elems,
                &linear_element,
                &ctx.cancel,
            )
            .map_err(cancel_through_fem)?;
            Ok((system, load_eq))
        })?;
    stats.assemble_s = assemble_start.elapsed().as_secs_f64();
    let AssembledSystem { matrix, mut rhs } = linear;
    for (slot, &load) in rhs.iter_mut().zip(&load_eq) {
        *slot += load;
    }

    // ---- Solve: single Cholesky (linear path) or Newton (radiation path).
    let (newton_iterations, temperature);
    if !has_radiation {
        newton_iterations = 0;
        temperature = linear_solve(&matrix, rhs, dofmap, &mut stats, ctx, &input.case.solver)?;
    } else {
        (newton_iterations, temperature) = newton_solve(
            input,
            ctx,
            &model,
            mesh,
            n_tets,
            &conv_prepared,
            &rad_prepared,
            &ambient_pool,
            matrix,
            rhs,
            &load_eq,
            &mut stats,
        )?;
    }

    let min = temperature.iter().copied().fold(f64::INFINITY, f64::min);
    let max = temperature
        .iter()
        .copied()
        .fold(f64::NEG_INFINITY, f64::max);
    info!(
        min_temperature_k = %min,
        max_temperature_k = %max,
        newton_iterations,
        assemble_s = %stats.assemble_s,
        factor_s = %stats.factor_s,
        solve_s = %stats.solve_s,
        "steady thermal solve finished"
    );

    Ok((
        model,
        SteadySolution {
            temperature,
            newton_iterations,
            stats,
        },
    ))
}

/// Linear path: a single sparse Cholesky factorization and solve (contracts
/// §9.5), then expansion back to nodal temperatures.
fn linear_solve(
    matrix: &SpMat,
    rhs: Vec<f64>,
    dofmap: &DofMap,
    stats: &mut SolveStats,
    ctx: &RunContext,
    solver_spec: &fema_core::case::SolverSpec,
) -> Result<Vec<f64>, ThermalError> {
    ctx.stage(Stage::Solve, || -> Result<Vec<f64>, ThermalError> {
        let opts = SpdSolveOptions::from_solver_spec(solver_spec);
        let start = Instant::now();
        let outcome = solve_spd_system(matrix, rhs, &opts, &ctx.cancel, &mut |_, _| {})
            .map_err(not_positive_definite)?;
        let elapsed = start.elapsed().as_secs_f64();
        match outcome.method_used {
            LinearMethod::Direct => stats.factor_s += elapsed,
            LinearMethod::Pcg => stats.solve_s += elapsed,
        }
        debug!(
            method = outcome.method_used.label(),
            pcg_iterations = outcome.pcg_stats.map(|s| s.iterations),
            "thermal linear solve finished"
        );
        Ok(dofmap.expand(&outcome.solution))
    })
}

/// Newton path (radiation active): iterate
/// `T_{k+1} = solve(K + J_rad(T_k), f − r_rad(T_k))` with the *same*
/// sparsity pattern, refactorizing each iteration (contracts §11, task
/// M3-06).
///
/// The initial guess is the linear (ε = 0) solution when `K` is nonsingular;
/// otherwise (radiation-only model) the mean of the prescribed temperatures
/// and BC ambients, with the prescribed values substituted on their DOFs.
/// Convergence is `‖ΔT‖∞ < 1e-8 K + tol_rel·‖T‖∞` with `tol_rel` from
/// `[solver] newton_tolerance` (default 1e-8) and at most
/// `[solver] max_newton_iterations` iterations (default 30, contracts §5).
///
/// `matrix`/`rhs`/`load_eq` are the assembled linear system (convection +
/// source loads, prescribed lifting included); they only feed the initial
/// guess. Radiation faces contribute their tangent `J_rad(T_k)` as the
/// element "stiffness" and the linearized load `J_rad(T_k)·T_k − r_rad(T_k)`
/// as the element load, so the standard assembly machinery produces the
/// correct rhs including the `J`-rows at prescribed DOFs.
#[allow(clippy::too_many_arguments)]
fn newton_solve(
    input: &FemInput,
    ctx: &RunContext,
    model: &ThermalModel,
    mesh: &Mesh,
    n_tets: usize,
    conv_prepared: &[([usize; 6], SMatrix<f64, 6, 6>, [f64; 6])],
    rad_prepared: &[RadFace],
    ambient_pool: &[f64],
    matrix: SpMat,
    rhs: Vec<f64>,
    load_eq: &[f64],
    stats: &mut SolveStats,
) -> Result<(u32, Vec<f64>), ThermalError> {
    let dofmap = &model.dofmap;
    let tol_rel = input
        .case
        .solver
        .newton_tolerance
        .unwrap_or(DEFAULT_NEWTON_TOLERANCE);
    let max_iterations = input
        .case
        .solver
        .max_newton_iterations
        .unwrap_or(DEFAULT_MAX_NEWTON_ITERATIONS);
    let n_newton_elems = n_tets + conv_prepared.len() + rad_prepared.len();

    // ---- Initial guess. The ε = 0 solution is a warm start whenever the
    // linear system is nonsingular; a radiation-only model (K singular)
    // falls back to the BC-average guess, because K + J_rad(T) is SPD even
    // when K alone is not.
    let guess_start = Instant::now();
    let solve_opts = SpdSolveOptions::from_solver_spec(&input.case.solver);
    let guess = solve_spd_system(&matrix, rhs, &solve_opts, &ctx.cancel, &mut |_, _| {});
    let guess_elapsed = guess_start.elapsed().as_secs_f64();
    let mut t_cur = match guess {
        Ok(outcome) => {
            match outcome.method_used {
                LinearMethod::Direct => stats.factor_s += guess_elapsed,
                LinearMethod::Pcg => stats.solve_s += guess_elapsed,
            }
            debug!(
                method = outcome.method_used.label(),
                "linear ε = 0 initial guess solved"
            );
            dofmap.expand(&outcome.solution)
        }
        Err(SolverError::NotPositiveDefinite | SolverError::NotConverged { .. }) => {
            debug!(
                "linear ε = 0 system is singular or not solvable (no prescribed \
                 temperature and no convection BC); starting Newton from the \
                 BC-average guess"
            );
            initial_guess(dofmap, ambient_pool)
        }
        Err(other) => return Err(map_solver_cancel(other)),
    };

    // ---- Newton iterations, reusing ONE sparsity pattern. Every iteration
    // re-assembles (K + J_rad(T_k)) with the radiation tangent and the
    // linearized radiation load, refactorizes and solves.
    let mut newton_iterations = 0_u32;
    let temperature = loop {
        ctx.cancel.check()?;

        // Radiation needs positive absolute temperatures: a NaN or non-
        // positive nodal temperature is physical nonsense under T⁴. The
        // check reports the *global* node (RadFace::dofs carries it), so
        // the error names the mesh node directly.
        for face in rad_prepared {
            for &dof in &face.dofs {
                let value = t_cur[dof];
                if !value.is_finite() || value <= 0.0 {
                    return Err(ThermalError::NegativeTemperature {
                        node: dof as u32,
                        value,
                    });
                }
            }
        }

        let newton_element = |e: usize, buf: &mut ElementBuffer| -> Result<(), FemError> {
            if e < n_tets {
                return push_tet_conductivity(
                    e,
                    buf,
                    mesh,
                    &input.materials.tet_material,
                    &model.k_tensors,
                );
            }
            let f = e - n_tets;
            if f < conv_prepared.len() {
                let (dofs, k_face, f_face) = &conv_prepared[f];
                buf.dofs.extend_from_slice(dofs);
                push_row_major(buf, k_face);
                buf.fe.extend_from_slice(f_face);
                return Ok(());
            }
            // Radiation face: tangent J_rad(T_k) as stiffness, linearized
            // load J·T_k − r(T_k) as element load (the solver's rhs is
            // f − r_rad(T_k) with the J·T_k term folded in).
            let face = &rad_prepared[f - conv_prepared.len()];
            let mut t_nodes = [0.0; 6];
            for (slot, &dof) in t_nodes.iter_mut().zip(&face.dofs) {
                *slot = t_cur[dof];
            }
            let (r_face, j_face) = radiation_face(&face.coords, &t_nodes, face.eps, face.t_amb);
            buf.dofs.extend_from_slice(&face.dofs);
            push_row_major(buf, &j_face);
            let fe = linearized_radiation_load(&t_nodes, &r_face, &j_face);
            buf.fe.extend_from_slice(&fe);
            Ok(())
        };

        let assemble_start = Instant::now();
        let system = assemble(
            &model.pattern,
            dofmap,
            n_newton_elems,
            &newton_element,
            &ctx.cancel,
        )
        .map_err(cancel_through_fem)?;
        let mut rhs_newton = system.rhs;
        for (slot, &load) in rhs_newton.iter_mut().zip(load_eq) {
            *slot += load;
        }
        stats.assemble_s += assemble_start.elapsed().as_secs_f64();

        let solve_start = Instant::now();
        let outcome = solve_spd_system(
            &system.matrix,
            rhs_newton,
            &solve_opts,
            &ctx.cancel,
            &mut |_, _| {},
        )
        .map_err(|err| newton_not_positive_definite(err, newton_iterations + 1))?;
        let solve_elapsed = solve_start.elapsed().as_secs_f64();
        match outcome.method_used {
            LinearMethod::Direct => stats.factor_s += solve_elapsed,
            LinearMethod::Pcg => stats.solve_s += solve_elapsed,
        }

        let t_new = dofmap.expand(&outcome.solution);
        let t_scale = t_cur.iter().fold(0.0_f64, |m, &v| m.max(v.abs()));
        let delta_t = t_new
            .iter()
            .zip(&t_cur)
            .fold(0.0_f64, |m, (a, b)| m.max((a - b).abs()));
        newton_iterations += 1;

        ctx.progress.event(ProgressEvent::Residuals {
            iteration: u64::from(newton_iterations),
            time: None,
            values: vec![("delta_T_inf".to_owned(), delta_t)],
        });
        ctx.progress(
            Stage::Solve,
            Some(newton_iterations as f32 / u32::max(max_iterations, 1) as f32),
            format!("newton iteration {newton_iterations}: |ΔT|∞ = {delta_t:.3e} K"),
        );

        let tolerance = TOL_ABS_K + tol_rel * t_scale;
        let converged = delta_t < tolerance;
        t_cur = t_new;
        if converged {
            break t_cur;
        }
        if newton_iterations >= max_iterations {
            return Err(ThermalError::NotConverged {
                iterations: newton_iterations,
                residual: delta_t,
            });
        }
    };

    Ok((newton_iterations, temperature))
}

/// Initial guess for a radiation-only model: the mean of all prescribed
/// temperatures and BC ambient temperatures (or 20 °C when the case has
/// neither), with prescribed values substituted on their DOFs.
fn initial_guess(dofmap: &DofMap, ambient_pool: &[f64]) -> Vec<f64> {
    let mut pool: Vec<f64> = dofmap.prescribed_dofs().map(|(_, value)| value).collect();
    pool.extend_from_slice(ambient_pool);
    let mean = if pool.is_empty() {
        FALLBACK_GUESS_K
    } else {
        pool.iter().sum::<f64>() / pool.len() as f64
    };
    let mut t = vec![mean; dofmap.n_total()];
    for (dof, value) in dofmap.prescribed_dofs() {
        t[dof] = value;
    }
    t
}

/// Pushes tetrahedron `e`'s conductivity matrix into the assembly buffer.
///
/// Shared with the transient solver (task M3-07), which reuses the exact
/// same per-tet material/tensor lookup and error taxonomy.
///
/// # Errors
/// [`FemError::InvalidInput`] when the tet has no resolved material or its
/// material index is outside the conductivity-tensor table (the underlying
/// condition is a broken materials table, not runtime data);
/// [`FemError::NegativeJacobian`] (element-tagged) from
/// [`element_conductivity`].
pub(crate) fn push_tet_conductivity(
    e: usize,
    buf: &mut ElementBuffer,
    mesh: &Mesh,
    tet_material: &[u16],
    k_tensors: &[[[f64; 3]; 3]],
) -> Result<(), FemError> {
    let conn = &mesh.tets[e];
    let coords = gather(&mesh.nodes, conn);

    let material = *tet_material.get(e).ok_or_else(|| {
        FemError::InvalidInput(format!(
            "tetrahedron {e} has no resolved material (the materials table \
             covers {} tets)",
            tet_material.len()
        ))
    })? as usize;
    let k = k_tensors.get(material).ok_or_else(|| {
        FemError::InvalidInput(format!(
            "tetrahedron {e} references material index {material}, but the \
             conductivity table has only {} entries",
            k_tensors.len()
        ))
    })?;

    let ke = element_conductivity(&coords, k).map_err(|err| err.at_elem(e as u32))?;

    buf.dofs.extend(conn.iter().map(|&node| node as usize));
    push_row_major(buf, &ke);
    Ok(())
}

/// Pushes a fixed-size element matrix into the buffer **row-major** (the
/// assembly buffer layout); nalgebra storage is column-major. Shared with
/// the transient solver (task M3-07).
pub(crate) fn push_row_major<const N: usize>(buf: &mut ElementBuffer, m: &SMatrix<f64, N, N>) {
    buf.ke.reserve(N * N);
    for row in m.row_iter() {
        buf.ke.extend(row.iter().copied());
    }
}

/// Maps a Cholesky failure to a thermal error (contracts §11).
///
/// `NotPositiveDefinite` means nothing anchors the temperature level and is
/// reported as [`ThermalError::Underconstrained`] with the task hint; every
/// other solver error passes through unchanged. This mapping is only correct
/// for the *initial* linear solve — the Newton path uses
/// [`newton_not_positive_definite`] instead, because there the pre-scan
/// guarantees an anchor.
fn not_positive_definite(err: SolverError) -> ThermalError {
    match err {
        SolverError::NotPositiveDefinite => {
            ThermalError::Underconstrained(UNDERCONSTRAINED_HINT.to_owned())
        }
        SolverError::Cancelled(cancelled) => ThermalError::Cancelled(cancelled),
        other => other.into(),
    }
}

fn map_solver_cancel(err: SolverError) -> ThermalError {
    match err {
        SolverError::Cancelled(cancelled) => ThermalError::Cancelled(cancelled),
        other => other.into(),
    }
}

/// Maps a Cholesky failure of the *Newton* tangent `K + J_rad(T_k)` to a
/// thermal error (contracts §11).
///
/// When radiation is active the pre-scan guarantees a **global** anchor (a
/// fixed temperature, convection or active radiation BC), so a
/// `NotPositiveDefinite` failure here is not an underconstrained model —
/// but the anchor may still be missing on one *connected component* of the
/// mesh (a floating sub-body nothing pins). The message names the Newton
/// iteration and both suspicions; every other solver error passes through
/// unchanged.
fn newton_not_positive_definite(err: SolverError, iteration: u32) -> ThermalError {
    match err {
        SolverError::Cancelled(cancelled) => ThermalError::Cancelled(cancelled),
        SolverError::NotPositiveDefinite => ThermalError::Solver(SolverError::Other(format!(
            "newton iteration {iteration}: K + J_rad is not positive definite — either a \
             non-finite temperature poisoned the radiation tangent, or a disconnected \
             sub-body of the mesh carries no temperature anchor (every connected \
             component needs a fixed temperature, convection or radiation BC)"
        ))),
        other => other.into(),
    }
}

/// Maps an assembly error to a thermal error, keeping cancellation visible
/// as [`ThermalError::Cancelled`] (contracts §17).
fn cancel_through_fem(err: FemError) -> ThermalError {
    match err {
        FemError::Cancelled(cancelled) => ThermalError::Cancelled(cancelled),
        other => other.into(),
    }
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeMap;

    use approx::{assert_abs_diff_eq, assert_relative_eq};
    use fema_core::assign::{ElementMaterials, ResolvedMaterial};
    use fema_core::case::{BcSpec, LoadSpec};
    use fema_core::fem_input::FemInput;
    use fema_core::groups::{GroupDef, resolve_groups};
    use fema_core::material::{Conductivity, Material, MaterialSource};
    use fema_fem::element_residual;
    use fema_testkit::box_mesh::{BoxMeshSpec, box_mesh, face};
    use fema_testkit::cases::{conductor_material, face_group, thermal_steady_case};

    use super::*;

    /// A conducting, optionally emissive material resolved for every tet.
    fn conducting(k: f64, emissivity: Option<f64>) -> ResolvedMaterial {
        ResolvedMaterial {
            material: Material {
                name: "steel".to_owned(),
                description: None,
                density: Some(7850.0),
                elastic: None,
                yield_strength: None,
                ultimate_strength: None,
                conductivity: Some(Conductivity::Isotropic(k)),
                specific_heat: Some(450.0),
                emissivity,
            },
            orientation: None,
            source: MaterialSource::Inline,
            assignment_index: 0,
        }
    }

    /// Bundles a box mesh, groups, a `thermal.steady` case and a single
    /// conducting material table into a [`FemInput`].
    fn thermal_input(
        spec: BoxMeshSpec,
        groups: &[(&str, GroupDef)],
        bcs: Vec<BcSpec>,
        loads: Vec<LoadSpec>,
        k: f64,
        emissivity: Option<f64>,
    ) -> FemInput<'static> {
        let mesh = Box::leak(Box::new(box_mesh(&spec)));
        let defs: BTreeMap<String, GroupDef> = groups
            .iter()
            .map(|(name, def)| ((*name).to_owned(), def.clone()))
            .collect();
        let groups = Box::leak(Box::new(
            resolve_groups(mesh, &defs).expect("box mesh resolves all group tags"),
        ));
        let case = Box::leak(Box::new(thermal_steady_case(
            "steady_test",
            defs,
            vec![conductor_material("steel", Vec::new(), k, 450.0, 7850.0)],
            bcs,
            loads,
        )));
        let materials = Box::leak(Box::new(ElementMaterials {
            materials: vec![conducting(k, emissivity)],
            tet_material: vec![0; mesh.n_tets()],
        }));
        FemInput::new(case, mesh, groups, materials)
    }

    /// Node indices whose coordinate along `axis` equals `value` exactly.
    fn nodes_at(mesh: &Mesh, axis: usize, value: f64) -> Vec<usize> {
        (0..mesh.n_nodes())
            .filter(|&n| mesh.nodes[n][axis] == value)
            .collect()
    }

    /// The mesh node nearest `(0.05, 0.5, 0.5)` — the slab center sits on a
    /// node of the mapped 1×1×8 box mesh.
    fn center_node(mesh: &Mesh) -> usize {
        (0..mesh.n_nodes())
            .find(|&n| {
                (mesh.nodes[n][0] - 0.05).abs() < 1.0e-12
                    && (mesh.nodes[n][1] - 0.5).abs() < 1.0e-12
                    && (mesh.nodes[n][2] - 0.5).abs() < 1.0e-12
            })
            .expect("a node sits at the slab center (0.05, 0.5, 0.5)")
    }

    /// Acceptance (1): 0.1 m slab, k = 50, faces fixed at 400 K / 300 K —
    /// linear temperature field, center at 350 ± 0.1 K, and the K·T balance
    /// reproduces the flux magnitude k·ΔT/L = 50 000 W through each face.
    #[test]
    fn slab_with_fixed_faces_is_linear_and_balances() {
        const K: f64 = 50.0;
        let input = thermal_input(
            BoxMeshSpec {
                min: [0.0, 0.0, 0.0],
                max: [0.1, 1.0, 1.0],
                divisions: [8, 1, 1],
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
            K,
            None,
        );
        let ctx = RunContext::new_silent();
        let (model, solution) = solve_steady(&input, &ctx).expect("Dirichlet-only slab solves");
        let t = &solution.temperature;
        let mesh = input.mesh;

        // Linear path: no radiation BCs, so no Newton iteration.
        assert_eq!(solution.newton_iterations, 0);
        assert_eq!(solution.stats.n_dofs, mesh.n_nodes());
        // The two fixed faces carry 9 nodes each on this mesh.
        let n_prescribed = nodes_at(mesh, 0, 0.0).len() + nodes_at(mesh, 0, 0.1).len();
        assert_eq!(n_prescribed, 18, "9 nodes per 1-cell fixed face");
        assert_eq!(solution.stats.n_eq, mesh.n_nodes() - n_prescribed);
        assert!(solution.stats.nnz > 0);
        assert!(solution.stats.assemble_s >= 0.0);

        // The field is linear: quarter point at 375 K, center at 350 ± 0.1 K
        // (acceptance bound; the FE solution is exact here).
        let quarter = (0..mesh.n_nodes())
            .find(|&n| {
                (mesh.nodes[n][0] - 0.025).abs() < 1.0e-12
                    && mesh.nodes[n][1] == 0.5
                    && mesh.nodes[n][2] == 0.5
            })
            .expect("a node sits at x = 0.025");
        assert_relative_eq!(t[quarter], 375.0, epsilon = 0.1);
        assert_relative_eq!(t[center_node(mesh)], 350.0, epsilon = 0.1);

        // K·T balance: r = K·T − f (f = 0 here) via element_residual over the
        // tets. Free nodes are in equilibrium and the hot face injects
        // exactly k·ΔT/L·A = 50·100/0.1·1 = 50 000 W (the FE solution is the
        // exact linear field, so the reaction sum is exact to round-off;
        // 1e-6 relative covers the direct-solve residual).
        let balance = element_residual(
            mesh.n_nodes(),
            mesh.n_tets(),
            &|e, buf: &mut ElementBuffer| {
                push_tet_conductivity(
                    e,
                    buf,
                    mesh,
                    &input.materials.tet_material,
                    &model.k_tensors,
                )
            },
            t,
        )
        .expect("box tets have positive Jacobians");
        let interior_ok = balance
            .iter()
            .enumerate()
            .filter(|&(n, _)| mesh.nodes[n][0] > 0.0 && mesh.nodes[n][0] < 0.1)
            .all(|(_, &r)| r.abs() < 1.0e-6);
        assert!(interior_ok, "free nodes must be in equilibrium");
        let hot: f64 = nodes_at(mesh, 0, 0.0).iter().map(|&n| balance[n]).sum();
        let cold: f64 = nodes_at(mesh, 0, 0.1).iter().map(|&n| balance[n]).sum();
        assert_relative_eq!(hot, 50_000.0, max_relative = 1.0e-6);
        assert_relative_eq!(cold, -50_000.0, max_relative = 1.0e-6);
    }

    /// Acceptance (2): a small block with convection + radiation — Newton
    /// converges in ≤ 5 iterations, and turning ε = 0 reproduces the linear
    /// (no-radiation-BC) answer to 1e-10 while cooling the block.
    #[test]
    fn pcg_steady_matches_direct_linear_solution() {
        let make = || {
            thermal_input(
                BoxMeshSpec {
                    min: [0.0, 0.0, 0.0],
                    max: [0.1, 1.0, 1.0],
                    divisions: [8, 1, 1],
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
                50.0,
                None,
            )
        };
        let ctx = RunContext::new_silent();
        let direct_input = make();
        let (_, direct) = solve_steady(&direct_input, &ctx).expect("direct steady");
        let base = make();
        let mut case = (*base.case).clone();
        case.solver.method = Some(fema_core::case::SolverMethod::Pcg);
        case.solver.pcg_tolerance = Some(1.0e-12);
        case.solver.pcg_max_iterations = Some(5000);
        let case: &'static fema_core::case::Case = Box::leak(Box::new(case));
        let pcg_input = FemInput::new(case, base.mesh, base.groups, base.materials);
        let (_, pcg) = solve_steady(&pcg_input, &ctx).expect("PCG steady");
        assert_eq!(pcg.stats.factor_s, 0.0);
        for (a, b) in pcg.temperature.iter().zip(&direct.temperature) {
            assert_abs_diff_eq!(a, b, epsilon = 1.0e-6);
        }
    }

    #[test]
    fn convection_plus_radiation_converges_and_epsilon_zero_matches_linear() {
        const K: f64 = 50.0;
        let spec = BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [0.1, 0.1, 0.1],
            divisions: [2, 2, 2],
        };
        let groups = [
            ("hot", face_group(&[face::XMIN])),
            (
                "conv_faces",
                face_group(&[face::XMAX, face::YMIN, face::YMAX, face::ZMIN]),
            ),
            ("rad_face", face_group(&[face::ZMAX])),
        ];
        let with_radiation = |eps: Option<f64>| {
            thermal_input(
                spec,
                &groups,
                vec![
                    BcSpec::Temperature {
                        group: "hot".to_owned(),
                        value: 500.0,
                    },
                    BcSpec::Convection {
                        group: "conv_faces".to_owned(),
                        h: 15.0,
                        ambient: 300.0,
                    },
                    BcSpec::Radiation {
                        group: "rad_face".to_owned(),
                        emissivity: eps,
                        ambient: 300.0,
                    },
                ],
                Vec::new(),
                K,
                None,
            )
        };
        let without_radiation_bc = thermal_input(
            spec,
            &groups,
            vec![
                BcSpec::Temperature {
                    group: "hot".to_owned(),
                    value: 500.0,
                },
                BcSpec::Convection {
                    group: "conv_faces".to_owned(),
                    h: 15.0,
                    ambient: 300.0,
                },
            ],
            Vec::new(),
            K,
            None,
        );

        let ctx = RunContext::new_silent();
        let (_, hot) =
            solve_steady(&with_radiation(Some(0.8)), &ctx).expect("radiation Newton converges");
        assert!(
            (1..=5).contains(&hot.newton_iterations),
            "Newton must converge in ≤ 5 iterations, got {}",
            hot.newton_iterations
        );

        let (_, eps0) = solve_steady(&with_radiation(Some(0.0)), &ctx).expect("ε = 0 solves");
        let (_, linear) =
            solve_steady(&without_radiation_bc, &ctx).expect("no-radiation case solves");
        assert_eq!(eps0.newton_iterations, 0, "ε = 0 stays on the linear path");

        // ε = 0 reproduces the linear answer: both runs solve the same K·T =
        // f system, so they agree to round-off (parallel assembly sums in
        // different orders; 1e-10 covers the ulp-level noise).
        for (a, b) in eps0.temperature.iter().zip(&linear.temperature) {
            assert_relative_eq!(a, b, epsilon = 1.0e-10, max_relative = 1.0e-10);
        }

        // Radiation cools the free part of the block: with the fixed 500 K
        // face pinned, the hottest *free* node (not on the fixed face)
        // drops measurably. All three inputs share the same box geometry,
        // so one reference mesh drives the node filter.
        let reference = box_mesh(&spec);
        let free_max = |solution: &SteadySolution| {
            solution
                .temperature
                .iter()
                .enumerate()
                .filter(|&(n, _)| reference.nodes[n][0] > 0.0)
                .map(|(_, &t)| t)
                .fold(f64::NEG_INFINITY, f64::max)
        };
        let max_linear = free_max(&linear);
        let max_hot = free_max(&hot);
        assert!(
            max_hot < max_linear - 1.0,
            "radiation must cool the block (Δmax = {})",
            max_linear - max_hot
        );
    }

    /// Acceptance (3): a fully insulated model with no fixed temperature
    /// errors cleanly with the "add a fixed temperature or convection BC"
    /// hint.
    #[test]
    fn fully_insulated_model_without_fixed_t_errors_with_hint() {
        let input = thermal_input(
            BoxMeshSpec {
                min: [0.0, 0.0, 0.0],
                max: [1.0, 1.0, 1.0],
                divisions: [1, 1, 1],
            },
            &[("hot_side", face_group(&[face::XMAX]))],
            vec![BcSpec::HeatFlux {
                group: "hot_side".to_owned(),
                flux: 1000.0,
            }],
            Vec::new(),
            50.0,
            None,
        );
        let ctx = RunContext::new_silent();
        let error = solve_steady(&input, &ctx).expect_err("underconstrained model");
        let message = error.to_string();
        assert!(
            message.contains("underconstrained")
                && message.contains("add a fixed temperature or convection BC"),
            "unexpected message: {message}"
        );
    }

    /// Acceptance (4): a prescribed-T-only model solves (SPD via Dirichlet)
    /// and the whole field sits at the prescribed temperature.
    #[test]
    fn prescribed_temperature_only_gives_a_uniform_field() {
        let input = thermal_input(
            BoxMeshSpec {
                min: [0.0, 0.0, 0.0],
                max: [1.0, 1.0, 1.0],
                divisions: [2, 2, 2],
            },
            &[("fixed", face_group(&[face::XMIN]))],
            vec![BcSpec::Temperature {
                group: "fixed".to_owned(),
                value: 400.0,
            }],
            Vec::new(),
            50.0,
            None,
        );
        let ctx = RunContext::new_silent();
        let (_, solution) = solve_steady(&input, &ctx).expect("Dirichlet makes K SPD");
        assert_eq!(solution.newton_iterations, 0);
        // Uniform field: K·1 = 0, so the solve returns exactly the prescribed
        // value up to the round-off of the many-term lifting sums (1e-9 K).
        for &t in &solution.temperature {
            assert_abs_diff_eq!(t, 400.0, epsilon = 1.0e-9);
        }
    }

    /// A radiation BC without an explicit `emissivity` inherits the
    /// material's ε and runs through the Newton path.
    #[test]
    fn radiation_without_explicit_emissivity_uses_the_material() {
        let input = thermal_input(
            BoxMeshSpec {
                min: [0.0, 0.0, 0.0],
                max: [0.1, 0.1, 0.1],
                divisions: [2, 2, 2],
            },
            &[
                ("fixed", face_group(&[face::XMIN])),
                (
                    "walls",
                    face_group(&[face::XMAX, face::YMIN, face::YMAX, face::ZMIN, face::ZMAX]),
                ),
            ],
            vec![
                BcSpec::Temperature {
                    group: "fixed".to_owned(),
                    value: 600.0,
                },
                BcSpec::Radiation {
                    group: "walls".to_owned(),
                    emissivity: None,
                    ambient: 300.0,
                },
            ],
            Vec::new(),
            50.0,
            Some(0.5),
        );
        let ctx = RunContext::new_silent();
        let (_, solution) = solve_steady(&input, &ctx).expect("material emissivity resolves");
        assert!(
            solution.newton_iterations >= 1,
            "radiation must take the Newton path"
        );
        // Sanity: the free block cools well below the 600 K fixed face.
        let max_free = solution
            .temperature
            .iter()
            .enumerate()
            .filter(|&(n, _)| input.mesh.nodes[n][0] > 0.0)
            .map(|(_, &t)| t)
            .fold(f64::NEG_INFINITY, f64::max);
        assert!(
            max_free < 599.0,
            "radiation must cool the block below the fixed-face level \
             (max free = {max_free}; with ε = 0 the free field would sit at \
             exactly 600 K)"
        );
    }

    /// Deferred M3-04 fulfillment: a 1D slab with convection on *both* faces
    /// (no fixed temperature) matches the two-resistance analytic solution.
    /// Per unit area the resistances 1/h₁, L/k, 1/h₂ are in series:
    /// q = (T∞1 − T∞2)/R_total with R_total = 1/250 + 0.1/50 + 1/100 =
    /// 0.016 m²K/W → q = 12 500 W/m², surface temperatures 450 K (x = 0)
    /// and 425 K (x = 0.1), mid-thickness 437.5 K. The FE field is the exact
    /// linear profile, so the bound is far tighter than the deferral's 2 %.
    #[test]
    fn slab_with_convection_on_both_faces_matches_two_resistance_solution() {
        const K: f64 = 50.0;
        const H_HOT: f64 = 250.0; // W/(m²·K)
        const H_COLD: f64 = 100.0; // W/(m²·K)
        const T_INF_HOT: f64 = 500.0; // K
        const T_INF_COLD: f64 = 300.0; // K
        let input = thermal_input(
            BoxMeshSpec {
                min: [0.0, 0.0, 0.0],
                max: [0.1, 1.0, 1.0],
                divisions: [8, 1, 1],
            },
            &[
                ("hot", face_group(&[face::XMIN])),
                ("cold", face_group(&[face::XMAX])),
            ],
            vec![
                BcSpec::Convection {
                    group: "hot".to_owned(),
                    h: H_HOT,
                    ambient: T_INF_HOT,
                },
                BcSpec::Convection {
                    group: "cold".to_owned(),
                    h: H_COLD,
                    ambient: T_INF_COLD,
                },
            ],
            Vec::new(),
            K,
            None,
        );
        let ctx = RunContext::new_silent();
        let (_, solution) = solve_steady(&input, &ctx).expect("two-sided convection solves");
        assert_eq!(solution.newton_iterations, 0);

        let q = (T_INF_HOT - T_INF_COLD) / (1.0 / H_HOT + 0.1 / K + 1.0 / H_COLD);
        let t_xmin = T_INF_HOT - q / H_HOT;
        let t_center = 0.5 * (t_xmin + T_INF_COLD + q / H_COLD);

        let mesh = input.mesh;
        let surface = nodes_at(mesh, 0, 0.0)
            .iter()
            .all(|&n| (solution.temperature[n] - t_xmin).abs() < 1.0);
        assert!(
            surface,
            "xmin surface must sit at the analytic {t_xmin:.3} K"
        );
        // The deferral allows 2 %; the mapped-mesh FE field is exact, so
        // 1 K (~0.2 %) is used as the tight-but-robust bound.
        assert_relative_eq!(
            solution.temperature[center_node(mesh)],
            t_center,
            epsilon = 1.0
        );
    }

    /// The Newton loop honours `[solver] max_newton_iterations` with a clean
    /// `NotConverged` error naming the iteration count.
    #[test]
    fn newton_respects_the_max_iteration_limit() {
        let mut input = thermal_input(
            BoxMeshSpec {
                min: [0.0, 0.0, 0.0],
                max: [0.1, 0.1, 0.1],
                divisions: [2, 2, 2],
            },
            &[
                ("fixed", face_group(&[face::XMIN])),
                (
                    "walls",
                    face_group(&[face::XMAX, face::YMIN, face::YMAX, face::ZMIN, face::ZMAX]),
                ),
            ],
            vec![
                BcSpec::Temperature {
                    group: "fixed".to_owned(),
                    value: 600.0,
                },
                BcSpec::Radiation {
                    group: "walls".to_owned(),
                    emissivity: Some(1.0),
                    ambient: 300.0,
                },
            ],
            Vec::new(),
            50.0,
            None,
        );
        // Tighten the iteration budget to 1 via the case's [solver] table.
        let case = Box::leak(Box::new(fema_core::case::Case {
            solver: fema_core::case::SolverSpec {
                max_newton_iterations: Some(1),
                ..fema_core::case::SolverSpec::default()
            },
            ..input.case.clone()
        }));
        input.case = case;

        let ctx = RunContext::new_silent();
        let error = solve_steady(&input, &ctx).expect_err("1 iteration cannot converge");
        let ThermalError::NotConverged { iterations, .. } = error else {
            panic!("expected ThermalError::NotConverged, got {error:?}");
        };
        assert_eq!(iterations, 1);
    }
}
