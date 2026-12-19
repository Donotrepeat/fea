//! Pipeline structural stage — tasks M1-29 (`structural.static`) and M2-18
//! (`structural.modal`).
//!
//! The static arm solves the linear static system
//! (`fema_structural::solve_static`, which reports the `Assemble` and
//! `Solve` stages itself). The modal arm solves the generalized eigenproblem
//! (`fema_structural::solve_modal_with_stats`, which reports its
//! `Assemble`/`Solve` stages, computes effective-mass participation inside
//! the solve, and returns real [`fema_post::summary::SolveStats`] from its
//! single model build).
//! [`StopAfter::Solve`](crate::StopAfter::Solve) stops after either solve
//! with no summary and no pipeline post-processing; the full run
//! ([`StopAfter::All`](crate::StopAfter::All)):
//!
//! * **static** recovers stress/strain and reactions and packages the
//!   [`ResultSet`] under `PostProcess`, then writes the fields, summary and
//!   manifest (plus `vtk/static.vtu` when `[output] vtk` is true) under
//!   `WriteResults`;
//! * **modal** packages one result step per mode (`mode_001`, ...) with the
//!   mesh/model statistics under `PostProcess`, then writes the fields,
//!   summary and manifest (plus one `vtk/mode_XXX.vtu` per mode and
//!   `vtk/modal.pvd` when `[output] vtk` is true) under `WriteResults`.

use std::sync::Arc;

use fema_core::fem_input::FemInput;
use fema_core::progress::{RunContext, Stage};
use fema_post::summary::MeshStats;
use fema_post::vtu::write_result_set_vtk;
use fema_post::{ResultSet, Summary, VtuEncoding};
use fema_structural::{
    modal_result_set, reactions, recover_stress_strain, solve_modal_with_stats, solve_static,
    static_result_set,
};

use crate::error::PipelineError;
use crate::mesh_stage::Prepared;
use crate::options::StopAfter;

/// Runs the `structural.static` arm for a prepared case (task M1-29).
///
/// Always runs [`solve_static`] (`Assemble` and `Solve` stages). With
/// [`StopAfter::Solve`] it returns `Ok(None)` immediately after solving,
/// without stress recovery, reactions, result-set packaging or writes (and
/// therefore without a summary). With [`StopAfter::All`] it reuses
/// [`Prepared::mesh`] through an [`Arc`] clone when packaging the result set
/// and returns the [`Summary`] that `run_loaded` exposes in
/// `RunOutcome::summary` (the same summary written to `summary.json`).
/// [`StopAfter::Mesh`] never reaches analysis dispatch; `run_loaded` returns
/// after the mesh stage.
///
/// # Errors
/// A [`PipelineError::Stage`] naming `Solve`, `PostProcess` or
/// `WriteResults`; cancellation surfaces as [`PipelineError::Cancelled`].
pub(crate) fn run_structural_static(
    p: &Prepared,
    stop_after: StopAfter,
    ctx: &RunContext,
) -> Result<Option<Summary>, PipelineError> {
    ctx.check()?;

    let input = FemInput::new(&p.case.case, p.mesh.as_ref(), &p.groups, &p.materials);

    let (model, solution) =
        solve_static(&input, ctx).map_err(|err| PipelineError::stage(Stage::Solve, err))?;

    // `StaticSummary` is built together with the result set by
    // `static_result_set` in `PostProcess`; the solve-only stop returns no
    // summary rather than a partial/zeroed one.
    if stop_after != StopAfter::All {
        return Ok(None);
    }

    ctx.check()?;
    let result_set = ctx.stage(
        Stage::PostProcess,
        || -> Result<ResultSet, PipelineError> {
            let stress_strain =
                recover_stress_strain(&input, &model.elasticity, &solution.displacement)
                    .map_err(|err| PipelineError::stage(Stage::PostProcess, err))?;
            let reaction_forces = reactions(&input, &model, &solution)
                .map_err(|err| PipelineError::stage(Stage::PostProcess, err))?;
            static_result_set(
                &input,
                Arc::clone(&p.mesh),
                &solution,
                &stress_strain,
                reaction_forces,
                Some(&p.quality),
            )
            .map_err(|err| PipelineError::stage(Stage::PostProcess, err))
        },
    )?;

    ctx.check()?;
    ctx.stage(Stage::WriteResults, || write_results(p, &result_set))
        .map(Some)
}

/// Runs the `structural.modal` arm for a prepared case (task M2-18).
///
/// Calls [`solve_modal_with_stats`], which reports its `Assemble` (model
/// build + stiffness `K` and consistent mass `M`) and `Solve` (shift-invert
/// Lanczos + participation) stages through `ctx`, computes effective-mass
/// participation as part of the solve and returns real
/// [`fema_post::summary::SolveStats`] (`n_dofs`, `n_eq`, `nnz`, `assemble_s`,
/// `solve_s`) from the single model
/// build. The shift-invert factorization happens inside the Lanczos `Solve`
/// stage and is included in `solve_s` (so `factor_s` stays `0.0`). With
/// [`StopAfter::Solve`] it returns `Ok(None)` right after the modal solve
/// (including participation), without packaging, writes or a summary. With
/// [`StopAfter::All`] it packages one result step per mode and the modal
/// summary under `PostProcess`, then writes fields, `summary.json` and the
/// manifest under `WriteResults`, plus one `vtk/mode_XXX.vtu` per mode (and
/// `vtk/modal.pvd`) when `[output] vtk` is true.
///
/// # Errors
/// A [`PipelineError::Stage`] naming `Solve`, `PostProcess` or
/// `WriteResults`; cancellation surfaces as [`PipelineError::Cancelled`].
pub(crate) fn run_structural_modal(
    p: &Prepared,
    stop_after: StopAfter,
    ctx: &RunContext,
) -> Result<Option<Summary>, PipelineError> {
    ctx.check()?;

    let input = FemInput::new(&p.case.case, p.mesh.as_ref(), &p.groups, &p.materials);

    let (solution, solve_stats) = solve_modal_with_stats(&input, ctx)
        .map_err(|err| PipelineError::stage(Stage::Solve, err))?;

    // `ModalSummary` is built together with the result set in `PostProcess`;
    // the solve-only stop returns no summary rather than a partial one.
    if stop_after != StopAfter::All {
        return Ok(None);
    }

    ctx.check()?;
    let result_set = ctx.stage(
        Stage::PostProcess,
        || -> Result<ResultSet, PipelineError> {
            let mesh_stats = MeshStats {
                n_nodes: p.mesh.n_nodes(),
                n_elements: p.mesh.n_tets(),
                min_quality: Some(p.quality.min_quality),
                avg_quality: Some(p.quality.avg_quality),
            };
            modal_result_set(
                &input,
                &solution,
                Arc::clone(&p.mesh),
                &mesh_stats,
                &solve_stats,
            )
            .map_err(|err| PipelineError::stage(Stage::PostProcess, err))
        },
    )?;

    ctx.check()?;
    ctx.stage(Stage::WriteResults, || write_results(p, &result_set))
        .map(Some)
}

/// Writes a packaged result set under `Stage::WriteResults`: fields, summary
/// and manifest via [`ResultsDir::write_result_set`](fema_post::ResultsDir::write_result_set),
/// then—when `[output] vtk` is true (the default)—the VTK files and their
/// manifest entries. When VTK is disabled the manifest keeps the empty
/// `vtk_files` list written by `write_result_set`. Multi-step modal result
/// sets produce one `vtk/mode_XXX.vtu` per mode plus `vtk/modal.pvd`
/// (contracts §12.4). Returns a clone of the packaged [`Summary`].
fn write_results(p: &Prepared, result_set: &ResultSet) -> Result<Summary, PipelineError> {
    p.results
        .write_result_set(result_set, &p.case.case.case.name)
        .map_err(|err| PipelineError::stage(Stage::WriteResults, err))?;

    if p.case.case.output.vtk {
        let vtk_files = write_result_set_vtk(&p.results, result_set, VtuEncoding::Base64)
            .map_err(|err| PipelineError::stage(Stage::WriteResults, err))?;
        p.results
            .update_manifest(|manifest| manifest.vtk_files = vtk_files)
            .map_err(|err| PipelineError::stage(Stage::WriteResults, err))?;
    }

    Ok(result_set.summary.clone())
}
