//! Linear static solve driver — task M1-15 (contracts §10).
//!
//! [`solve_static`] runs the full structural static pipeline:
//!
//! 1. **Assemble** (reported as `Stage::Assemble`): [`build_model`] builds
//!    the DOF map, sparsity pattern and elasticity table; [`load_vector`]
//!    assembles the consistent nodal loads; [`assemble`] scatters the
//!    Tet10 element stiffnesses (`element_stiffness` of each tet's material
//!    `D`) into the pattern in parallel, atomically, with cancellation; the
//!    reduced load vector is added to the assembled right-hand side (which
//!    already contains the lifting of non-zero prescribed values).
//! 2. **Solve** (reported as `Stage::Solve`): [`solve_spd_system`] selects
//!    direct sparse Cholesky when its estimated fill fits the memory budget,
//!    otherwise Jacobi-preconditioned CG (`[solver] method = "auto"`), and
//!    produces the equation-space solution.
//! 3. **Expand**: [`DofMap::expand`] maps the equation-space solution back
//!    to the physical/virtual DOFs and the per-node displacement vectors
//!    are split out.
//!
//! A Cholesky failure with
//! [`SolverError::NotPositiveDefinite`] is reported as
//! [`StructuralError::Unconstrained`] with a rigid-body-motion hint: a
//! structural stiffness matrix is positive definite exactly when the
//! supports remove all six rigid-body modes.
//!
//! Per decision D14 the equation count is logged at `info`, and more than
//! 1.5·10⁶ equations warns (via `tracing::warn!` and [`RunContext::log`])
//! that sparse Cholesky fill-in can be large; the actual choice is guarded by
//! the symbolic memory estimate and `[solver] method` / `max_memory_mb`.

use std::time::Instant;

use fema_core::fem_input::FemInput;
use fema_core::ids::Vec3;
use fema_core::progress::{LogLevel, ProgressEvent, RunContext, Stage};
use fema_fem::error::FemError;
use fema_fem::solver::{
    LinearMethod, SolverError, SpdSolveOptions, plan_spd_solve, solve_spd_with_plan,
};
use fema_fem::{ElementBuffer, assemble, gather};
use fema_post::summary::{RemotePointResult, SolveStats};
use tracing::{info, warn};

use crate::constitutive::tet_elasticity;
use crate::error::StructuralError;
use crate::loads::load_vector;
use crate::model::StructuralModel;
use crate::model::build_model;
use crate::stiffness::element_stiffness;

/// Equation count above which a direct sparse solve is warned about
/// (decision D14): sparse Cholesky fill-in can exhaust memory.
const MEMORY_WARN_EQ: usize = 1_500_000;

/// Hint of [`StructuralError::Unconstrained`] for a non-positive-definite
/// stiffness matrix (contracts §10, task M1-15 wording).
const RIGID_BODY_HINT: &str = "the model can move as a rigid body: add \
     supports (fixed/pinned) that prevent translation in x, y, z and \
     rotation about all axes";

/// Result of a linear static analysis (contracts §10).
///
/// [`StaticSolution::displacement`] holds one translation vector per mesh
/// node ([m], structural DOF order); [`StaticSolution::u_full`] is the raw
/// expanded DOF vector of length `dofmap.n_total()`, including prescribed and
/// virtual (RBE2 reference-point) DOFs. [`StaticSolution::remote_points`]
/// reports the displacement and rotation of every rigid remote coupling's
/// reference point from its six virtual DOFs.
#[derive(Debug, Clone)]
pub struct StaticSolution {
    /// Per-node displacement [m].
    pub displacement: Vec<Vec3>,
    /// Expanded solution in physical/virtual DOF space, length
    /// `model.dofmap.n_total()` (incl. virtual DOFs).
    pub u_full: Vec<f64>,
    /// Displacement [m] and rotation [rad] at each RBE2 remote point, in
    /// `StructuralModel::remote` (case load) order; empty when the case has
    /// no rigid remote loads.
    pub remote_points: Vec<RemotePointResult>,
    /// Wall-clock stage timings and problem sizes.
    pub stats: SolveStats,
}

/// Solves the case's linear static structural analysis (contracts §10).
///
/// Builds the [`StructuralModel`] (with supports), assembles `K` and the
/// load vector, factorizes with sparse Cholesky, solves and expands the
/// solution to nodal displacements. The `Assemble` and `Solve` stages are
/// reported through [`RunContext::stage`]; long assembly chunks check
/// [`RunContext::cancel`] cooperatively.
///
/// # Errors
/// * [`StructuralError::Cancelled`] when the context's cancellation token
///   fires (checked on entry, during pattern build, and in assembly).
/// * [`StructuralError::Unconstrained`] when `K` is not positive definite:
///   the supports do not remove all rigid-body modes.
/// * Every error of [`build_model`], [`load_vector`] and the assembly
///   ([`StructuralError::Fem`], e.g. a negative Jacobian naming the
///   element).
pub fn solve_static(
    input: &FemInput,
    ctx: &RunContext,
) -> Result<(StructuralModel, StaticSolution), StructuralError> {
    ctx.check()?;

    let mut stats = SolveStats::default();

    // ---- Assemble: model + loads + K (parallel, cancellable).
    let assemble_start = Instant::now();
    let (model, matrix, rhs) = ctx.stage(Stage::Assemble, || -> Result<_, StructuralError> {
        let model = build_model(input, true)?;
        log_system_size(input, &model, ctx);

        let load = load_vector(input, &model)?;
        let load_eq = model.dofmap.reduce_vector(&load);

        let system = assemble_stiffness(input, &model, &ctx.cancel)?;
        // The assembled rhs already carries the lifting of prescribed
        // values (all zero here); add the reduced nodal loads.
        let mut rhs = system.rhs;
        for (slot, &load) in rhs.iter_mut().zip(&load_eq) {
            *slot += load;
        }
        Ok((model, system.matrix, rhs))
    })?;
    stats.assemble_s = assemble_start.elapsed().as_secs_f64();

    // ---- Solve: direct sparse Cholesky or iterative PCG (auto-selected
    // from the `[solver]` memory budget).
    let solve_opts = SpdSolveOptions::from_solver_spec(&input.case.solver);
    let x = ctx.stage(Stage::Solve, || -> Result<Vec<f64>, StructuralError> {
        let solve_start = Instant::now();
        let plan = plan_spd_solve(&matrix, &solve_opts).map_err(not_positive_definite)?;
        ctx.log(
            LogLevel::Info,
            "solve",
            format!(
                "linear solver selected: {} (direct estimate {:.2} GiB from {} \
                 factor non-zeros, budget {})",
                plan.method.label(),
                plan.factor_estimate.estimated_bytes as f64 / (1024.0 * 1024.0 * 1024.0),
                plan.factor_estimate.l_nnz,
                plan.budget.map_or_else(
                    || "auto".to_owned(),
                    |b| format!(
                        "{:.2} GiB",
                        b.limit_bytes as f64 / (1024.0 * 1024.0 * 1024.0)
                    )
                )
            ),
        );
        let outcome = solve_spd_with_plan(
            &matrix,
            rhs,
            &solve_opts,
            plan,
            &ctx.cancel,
            &mut |iteration, residual| {
                // Throttle progress events to every 10 iterations so very
                // long runs do not flood the event channels.
                if iteration == 1 || iteration % 10 == 0 {
                    ctx.progress.event(ProgressEvent::Residuals {
                        iteration,
                        time: None,
                        values: vec![("residual".to_owned(), residual)],
                    });
                }
            },
        )
        .map_err(not_positive_definite)?;
        let elapsed = solve_start.elapsed().as_secs_f64();
        if outcome.method_used == LinearMethod::Direct {
            stats.factor_s = elapsed;
        } else {
            stats.solve_s = elapsed;
        }
        let detail = match (&outcome.pcg_stats, outcome.method_used) {
            (Some(pcg), _) => format!(
                "linear solver: {} (direct estimate {:.2} GiB, budget {}), \
                 {} iteration(s), relative residual {:.3e}",
                outcome.method_used.label(),
                outcome.factor_estimate.estimated_bytes as f64 / (1024.0 * 1024.0 * 1024.0),
                outcome.budget.map_or_else(
                    || "auto".to_owned(),
                    |b| format!(
                        "{:.2} GiB",
                        b.limit_bytes as f64 / (1024.0 * 1024.0 * 1024.0)
                    )
                ),
                pcg.iterations,
                pcg.residual
            ),
            (None, _) => format!(
                "linear solver: {} (nnz(L) = {}, estimated {:.2} GiB)",
                outcome.method_used.label(),
                outcome.factor_estimate.l_nnz,
                outcome.factor_estimate.estimated_bytes as f64 / (1024.0 * 1024.0 * 1024.0)
            ),
        };
        ctx.log(LogLevel::Info, "solve", detail);
        Ok(outcome.solution)
    })?;

    // ---- Expand: equation space → physical/virtual DOFs → per-node.
    let u_full = model.dofmap.expand(&x);
    let displacement: Vec<Vec3> = u_full[..model.dofmap.n_physical()]
        .as_chunks::<3>()
        .0
        .iter()
        .map(|u| [u[0], u[1], u[2]])
        .collect();

    // RBE2 remote points: the six virtual DOFs hold u0 (translations) then θ
    // (rotations) at the reference point (contracts §10).
    let remote_points: Vec<RemotePointResult> = model
        .remote
        .iter()
        .map(|coupling| {
            let base = coupling.first_virtual_dof;
            RemotePointResult {
                load_index: coupling.load_index,
                point: coupling.point,
                displacement: [u_full[base], u_full[base + 1], u_full[base + 2]],
                rotation: [u_full[base + 3], u_full[base + 4], u_full[base + 5]],
            }
        })
        .collect();

    stats.n_dofs = model.dofmap.n_physical();
    stats.n_eq = model.dofmap.n_eq();
    stats.nnz = model.pattern.nnz();

    Ok((
        model,
        StaticSolution {
            displacement,
            u_full,
            remote_points,
            stats,
        },
    ))
}

/// Logs the assembled system size (decision D14).
///
/// `info!` always reports `n_eq`/`nnz`; above [`MEMORY_WARN_EQ`] equations
/// a warning goes out both via `tracing::warn!` and
/// [`RunContext::log`] because sparse Cholesky fill-in may exhaust memory.
fn log_system_size(input: &FemInput, model: &StructuralModel, ctx: &RunContext) {
    let n_eq = model.dofmap.n_eq();
    let nnz = model.pattern.nnz();
    info!(
        n_nodes = input.mesh.n_nodes(),
        n_tets = input.mesh.n_tets(),
        n_eq,
        nnz,
        "structural static system assembled"
    );
    if n_eq > MEMORY_WARN_EQ {
        let message = format!(
            "large system with {n_eq} equations ({nnz} non-zeros): sparse \
             Cholesky fill-in can be very large; [solver] method = \"auto\" \
             selects PCG when the estimated factor exceeds the memory budget"
        );
        warn!(n_eq, nnz, "{message}");
        ctx.log(LogLevel::Warn, "fema", message);
    }
}

/// Assembles the global stiffness matrix from the Tet10 element
/// stiffnesses (contracts §9.4).
///
/// Element `e` gets the 30 translation DOFs of its nodes (node-major) and
/// `element_stiffness` of its material's `D` matrix in global axes. The
/// element load slots stay empty: the nodal loads enter the right-hand
/// side through `dofmap.reduce_vector` in [`solve_static`], so the
/// element routine only produces `K`.
///
/// # Errors
/// [`StructuralError::Cancelled`] when the token fires (mapped out of the
/// [`FemError::Cancelled`] wrapper); [`StructuralError::Fem`] for a
/// negative Jacobian (naming the element) or a missing material entry.
pub(crate) fn assemble_stiffness(
    input: &FemInput,
    model: &StructuralModel,
    cancel: &fema_core::CancelToken,
) -> Result<fema_fem::AssembledSystem, StructuralError> {
    let tets = &input.mesh.tets;
    let nodes = &input.mesh.nodes;

    let element = |e: usize, buf: &mut ElementBuffer| -> Result<(), FemError> {
        let tet = &tets[e];
        let coords = gather(nodes, tet);

        let d =
            tet_elasticity(input.materials, &model.elasticity, e).map_err(|err| err.into_fem())?;

        let ke = element_stiffness(&coords, d).map_err(|err| err.at_elem(e as u32))?;

        // Node-major translation DOFs of the element (contracts §10).
        for &node in tet {
            let base = 3 * node as usize;
            buf.dofs.extend(base..base + 3);
        }
        // nalgebra storage is column-major; assembly expects row-major.
        buf.ke.reserve(ke.len());
        for row in ke.row_iter() {
            buf.ke.extend(row.iter().copied());
        }
        Ok(())
    };

    assemble(
        &model.pattern,
        &model.dofmap,
        input.mesh.n_tets(),
        &element,
        cancel,
    )
    .map_err(cancel_through_fem)
}

/// Maps a Cholesky failure to a structural error (contracts §10).
///
/// `NotPositiveDefinite` means the supports do not remove all six
/// rigid-body modes and is reported as
/// [`StructuralError::Unconstrained`] with the rigid-body hint; every
/// other solver error passes through unchanged.
fn not_positive_definite(err: SolverError) -> StructuralError {
    match err {
        SolverError::NotPositiveDefinite => {
            StructuralError::Unconstrained(RIGID_BODY_HINT.to_owned())
        }
        SolverError::Cancelled(cancelled) => StructuralError::Cancelled(cancelled),
        other => other.into(),
    }
}

/// Maps an assembly error to a structural error, keeping cancellation
/// visible as [`StructuralError::Cancelled`] (contracts §17).
pub(crate) fn cancel_through_fem(err: FemError) -> StructuralError {
    match err {
        FemError::Cancelled(cancelled) => StructuralError::Cancelled(cancelled),
        other => other.into(),
    }
}
