//! Pipeline thermal stage — tasks M3-11 (results packaging) and M3-12
//! (`thermal.steady` / `thermal.transient`).
//!
//! [`run_thermal`] drives both thermal analysis kinds from a prepared case:
//!
//! 1. build the [`FemInput`] from the case, mesh, groups and material table
//!    (the same bundle the structural stage uses);
//! 2. resolve every `[[probe]]` through the [`PointLocator`] **before**
//!    solving — a probe outside the body fails fast inside a [`Stage::Solve`]
//!    progress wrapper with a [`PipelineError::Stage`] naming the case file,
//!    `probe[i]`, the probe name and its point instead of silently falling
//!    back to the nearest node;
//! 3. solve with [`fema_thermal::solve_steady`] or
//!    [`fema_thermal::solve_transient`], which report their own `Assemble`
//!    and `Solve` stages; [`StopAfter::Solve`] stops here with no summary and
//!    no post-processing (matching the structural arms);
//! 4. package the [`ResultSet`] under `PostProcess` with the M3-11
//!    [`steady_result_set`]/[`transient_result_set`] helpers (steady writes
//!    one `final` step; transient writes one time-labelled step per snapshot
//!    and carries the probe histories in the [`Summary`]);
//! 5. write the fields, `summary.json` and manifest under `WriteResults`,
//!    then—when `[output] vtk` is true—the VTK files with
//!    [`write_thermal_result_set_vtk`]: `vtk/final.vtu` for steady (no PVD)
//!    and `vtk/thermal_XXXXXX.vtu` files plus `vtk/thermal.pvd` for
//!    transient.

use std::path::Path;

use anyhow::anyhow;

use fema_core::case::AnalysisKind;
use fema_core::fem_input::FemInput;
use fema_core::progress::{RunContext, Stage};
use fema_post::locate::PointLocator;
use fema_post::vtu::VtuEncoding;
use fema_post::{ResultSet, Summary};
use fema_thermal::{
    solve_steady, solve_transient, steady_result_set, transient_result_set,
    write_thermal_result_set_vtk,
};

use crate::error::PipelineError;
use crate::mesh_stage::Prepared;
use crate::options::StopAfter;

/// Runs the `thermal.steady` / `thermal.transient` arm (task M3-12).
///
/// Probes are validated against the mesh before the solve starts. With
/// [`StopAfter::Solve`] the function returns `Ok(None)` immediately after
/// solving, without packaging results, writing artifacts or producing a
/// summary. With [`StopAfter::All`] it packages the result set under
/// [`Stage::PostProcess`], writes fields/summary/manifest (and VTK when
/// `[output] vtk` is true) under [`Stage::WriteResults`], and returns the
/// [`Summary`] for `RunOutcome::summary`.
///
/// # Errors
/// A [`PipelineError::Stage`] naming `Solve` (solve or probe-resolution
/// failure), `PostProcess` (result packaging) or `WriteResults` (result
/// store/VTK writing); cancellation surfaces as [`PipelineError::Cancelled`].
pub(crate) fn run_thermal(
    kind: AnalysisKind,
    p: &Prepared,
    stop_after: StopAfter,
    ctx: &RunContext,
) -> Result<Option<Summary>, PipelineError> {
    ctx.check()?;

    let input = FemInput::new(&p.case.case, p.mesh.as_ref(), &p.groups, &p.materials);

    match kind {
        AnalysisKind::ThermalSteady => {
            let (model, solution) = with_probe_check(p, &input, ctx, || {
                solve_steady(&input, ctx).map_err(|err| PipelineError::stage(Stage::Solve, err))
            })?;
            finish_thermal_run(p, stop_after, ctx, || {
                steady_result_set(&input, &model, &solution)
                    .map_err(|err| PipelineError::stage(Stage::PostProcess, err))
            })
        }
        AnalysisKind::ThermalTransient => {
            let (model, solution) = with_probe_check(p, &input, ctx, || {
                solve_transient(&input, ctx).map_err(|err| PipelineError::stage(Stage::Solve, err))
            })?;
            finish_thermal_run(p, stop_after, ctx, || {
                transient_result_set(&input, &model, &solution)
                    .map_err(|err| PipelineError::stage(Stage::PostProcess, err))
            })
        }
        other => Err(PipelineError::Stage {
            stage: Stage::Solve,
            source: anyhow!(
                "thermal stage called for non-thermal analysis '{}'",
                other.as_str()
            ),
        }),
    }
}

/// Validates probes (when the case has any) and then runs `solve` inside a
/// [`Stage::Solve`] progress wrapper so an out-of-body probe still gets
/// stage start/finish context. Cases without probes call `solve` directly,
/// keeping the stage sequence of unprobed runs unchanged.
fn with_probe_check<T>(
    p: &Prepared,
    input: &FemInput<'_>,
    ctx: &RunContext,
    solve: impl FnOnce() -> Result<T, PipelineError>,
) -> Result<T, PipelineError> {
    if input.case.probes.is_empty() {
        return solve();
    }
    ctx.stage_with_summary(Stage::Solve, || {
        let result = validate_probes(input, p.mesh.as_ref(), &p.case.path).and_then(|()| solve());
        let summary = match &result {
            Ok(_) => Some(format!("{} probes resolved", input.case.probes.len())),
            Err(err) => Some(format!("failed: {err}")),
        };
        (result, summary)
    })
}

/// Shared post-solve tail of both thermal arms: [`StopAfter::Solve`] stops
/// without post-processing, otherwise package the result set under
/// [`Stage::PostProcess`] and store it under [`Stage::WriteResults`].
fn finish_thermal_run(
    p: &Prepared,
    stop_after: StopAfter,
    ctx: &RunContext,
    package: impl FnOnce() -> Result<ResultSet, PipelineError>,
) -> Result<Option<Summary>, PipelineError> {
    if stop_after != StopAfter::All {
        return Ok(None);
    }
    ctx.check()?;
    let result_set = ctx.stage(Stage::PostProcess, package)?;
    ctx.check()?;
    ctx.stage(Stage::WriteResults, || write_results(p, &result_set))
        .map(Some)
}

/// Resolves every `[[probe]]` through the mesh [`PointLocator`] before the
/// solve starts.
///
/// A probe point that no tetrahedron contains is a user error: the pipeline
/// reports it as [`PipelineError::Stage`] on [`Stage::Solve`] naming the
/// case file, the `probe[i]` entry, the probe name and its point, so a run
/// fails fast instead of falling back to the nearest mesh node.
fn validate_probes(
    input: &FemInput<'_>,
    mesh: &fema_core::mesh::Mesh,
    case_path: &Path,
) -> Result<(), PipelineError> {
    if input.case.probes.is_empty() {
        return Ok(());
    }
    let locator = PointLocator::new(mesh);
    let tol = PointLocator::default_tol(mesh);
    for (index, probe) in input.case.probes.iter().enumerate() {
        if locator.locate(mesh, probe.point, tol).is_none() {
            return Err(PipelineError::stage(
                Stage::Solve,
                anyhow!(
                    "{}: probe[{index}].point: probe '{}' at {:?} m lies outside the mesh body",
                    case_path.display(),
                    probe.name,
                    probe.point
                ),
            ));
        }
    }
    Ok(())
}

/// Writes a packaged thermal result set under `Stage::WriteResults`: fields,
/// summary and manifest via `ResultsDir::write_result_set`, then—when
/// `[output] vtk` is true (the default)—the thermal VTK files via
/// [`write_thermal_result_set_vtk`] and their manifest entries. Steady
/// output is `vtk/final.vtu` (no PVD); transient output is
/// `vtk/thermal_XXXXXX.vtu` per snapshot plus `vtk/thermal.pvd`. When VTK is
/// disabled the manifest keeps the empty `vtk_files` list written by
/// `write_result_set`. Returns a clone of the packaged [`Summary`].
fn write_results(p: &Prepared, result_set: &ResultSet) -> Result<Summary, PipelineError> {
    p.results
        .write_result_set(result_set, &p.case.case.case.name)
        .map_err(|err| PipelineError::stage(Stage::WriteResults, err))?;

    if p.case.case.output.vtk {
        let vtk_files = write_thermal_result_set_vtk(&p.results, result_set, VtuEncoding::Base64)
            .map_err(|err| PipelineError::stage(Stage::WriteResults, err))?;
        p.results
            .update_manifest(|manifest| manifest.vtk_files = vtk_files)
            .map_err(|err| PipelineError::stage(Stage::WriteResults, err))?;
    }

    Ok(result_set.summary.clone())
}
