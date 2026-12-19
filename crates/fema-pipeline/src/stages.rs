//! Pipeline stage orchestration — contracts §15 (task M1-28).
//!
//! [`run`] / [`run_loaded`] drive the shared pipeline skeleton:
//!
//! 1. **Load case**: load the material library (the built-ins merged with the
//!    user file — default XDG location, or `<DIR>/fema/materials.toml` when
//!    [`RunOptions::config_dir`] is `Some(DIR)`, the CLI's `--config DIR`)
//!    and validate the case (`Case::validate`); errors become
//!    [`PipelineError::Validation`].
//! 2. Create the results directory (default `<case-dir>/<name>.results/`,
//!    overridable with `RunOptions::results_dir`) and copy the case file to
//!    `case.toml`. An existing results directory is *reused*: its files are
//!    overwritten, nothing is wiped. Note that files a previous run wrote
//!    but the new run does not reclaim (e.g. older `vtk/mode_XXX.vtu` files
//!    from a run with more modes requested) stay on disk next to the fresh
//!    manifest — `manifest.json` is the authoritative list of the current
//!    run's files; anything it does not list is stale.
//! 3. Wrap the run context's progress sink in a [`FileLogSink`] appending
//!    every subsequent event (validation warnings, stage timings, tool
//!    output, residuals) to `logs/fema.log`. Validation warnings are
//!    deliberately re-emitted *after* the sink is installed so they reach
//!    the log file too.
//! 4. **Mesh** (FEM analyses only): [`mesh_stage::prepare`] — generate the
//!    Tet10 mesh, store it with its quality report, re-validate against the
//!    mesh's entity tags, resolve groups and materials.
//!    `StopAfter::Mesh` returns here.
//! 5. Dispatch on the analysis kind inside a *local* rayon pool sized by
//!    `RunOptions::threads` or `[solver] threads` (`0` = all cores). Each
//!    arm lives in its own file. Structural static (M1-29), structural modal
//!    (M2-18) and thermal steady/transient (M3-12) run `Assemble`/`Solve`
//!    and, unless stopped at `StopAfter::Solve`, post-process, write results
//!    and return the summary. The nested stage events become
//!    `RunOutcome::stage_times`.
//! 6. CFD analyses (M5-18, `cfd.rs`) skip the FEM mesh stage entirely (CFD
//!    never needs a Tet10 volume mesh): geometry import → `plan_case` /
//!    `write_case` into `<results>/openfoam/` → `run_case_mesh` (for
//!    `StopAfter::Mesh`: blockMesh + snappyHexMesh + checkMesh only) or
//!    `run_case` (solve + `foamToVTK`) → `import_results` → unstructured
//!    results store → summary. `RunOutcome::quality` is `None`;
//!    `RunOutcome::check_mesh` carries the typed `checkMesh` summary for CFDs
//!    (mesh-only, solve-only and full runs); the nested CFD stage events
//!    (`Geometry`, `CfdSetup`, `CfdMesh`, `CfdSolve`, `CfdExport`,
//!    `PostProcess`, `WriteResults`) become `stage_times`.
//!
//! For both FEM and CFD, a full `StopAfter::All` run with a summary invokes
//! the report stage after a successful write when report formats are
//! requested (`[output] report` or the `RunOptions::report` override).

use std::path::Path;
use std::path::PathBuf;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use anyhow::anyhow;

use fema_core::case::{AnalysisKind, LoadedCase, Physics, Severity, ValidationContext};
use fema_core::material::MaterialLibrary;
use fema_core::progress::{LogLevel, ProgressEvent, ProgressSink, RunContext, Stage};
use fema_mesh::MeshQualityReport;
use fema_post::{CheckMeshSummary, ResultsDir, Summary};

use crate::error::PipelineError;
use crate::logging::FileLogSink;
use crate::mesh_stage::{self, Prepared};
use crate::options::{RunOptions, StopAfter};
use crate::structural::{run_structural_modal, run_structural_static};
use crate::thermal::run_thermal;

/// Result of a pipeline run (contracts §15).
#[derive(Debug, Clone)]
pub struct RunOutcome {
    /// Results directory the run wrote to.
    pub results_dir: PathBuf,
    /// Analysis summary (`summary.json`), `None` until an analysis stage
    /// produced results.
    pub summary: Option<Summary>,
    /// Mesh quality report of a FEM analysis; `None` for CFD analyses
    /// (which skip meshing) or a failure before the mesh stage completed.
    pub quality: Option<MeshQualityReport>,
    /// Typed `checkMesh` summary of a CFD analysis (mesh-only, solve-only or
    /// full run); `None` for FEM analyses or a failure before `checkMesh`
    /// completed. Additive wave-14 field so the CLI prints the parsed
    /// summary without re-reading `logs/openfoam/checkMesh.log`.
    pub check_mesh: Option<CheckMeshSummary>,
    /// Wall time of every completed stage, in execution order.
    pub stage_times: Vec<(Stage, Duration)>,
}

/// Loads the case file at `case_path` and runs it (contracts §15).
///
/// # Errors
/// [`PipelineError::Case`] when the file cannot be read or parsed; anything
/// [`run_loaded`] can fail with afterwards.
pub fn run(
    case_path: &Path,
    opts: &RunOptions,
    ctx: &RunContext,
) -> Result<RunOutcome, PipelineError> {
    let loaded = LoadedCase::load(case_path)?;
    run_loaded(&loaded, opts, ctx)
}

/// Runs a pipeline for an already loaded case (contracts §15).
///
/// See the [module documentation](self) for the stage flow.
///
/// # Errors
/// See [`PipelineError`].
pub fn run_loaded(
    case: &LoadedCase,
    opts: &RunOptions,
    ctx: &RunContext,
) -> Result<RunOutcome, PipelineError> {
    let start = Instant::now();
    let mut stage_times = Vec::new();

    // --- 1. Load case: material library + semantic validation ------------
    ctx.check()?;
    let timer = Instant::now();
    let loaded = ctx.stage_with_summary(Stage::LoadCase, || {
        let result = load_and_validate(case, opts.config_dir.as_deref());
        let summary = result
            .as_ref()
            .ok()
            .and_then(|(_, report)| {
                (!report.diagnostics.is_empty())
                    .then(|| format!("{} diagnostics", report.diagnostics.len()))
            })
            .or_else(|| Some("no validation findings".to_owned()));
        (result, summary)
    });
    stage_times.push((Stage::LoadCase, timer.elapsed()));
    let (library, report) = loaded?;
    if report.has_errors() {
        return Err(PipelineError::Validation(report));
    }

    // --- 2. Results directory (reused, never wiped) -----------------------
    ctx.check()?;
    let results_root = opts
        .results_dir
        .clone()
        .unwrap_or_else(|| case.results_dir());
    let results = ResultsDir::create(&results_root).map_err(|err| {
        PipelineError::stage(
            Stage::LoadCase,
            anyhow!(
                "creating results directory {}: {err}",
                results_root.display()
            ),
        )
    })?;
    // Verbatim copy of the input case (contracts §12.4).
    std::fs::copy(&case.path, results.path("case.toml")).map_err(|err| {
        PipelineError::stage(Stage::LoadCase, anyhow!("copying case.toml: {err}"))
    })?;

    // --- 3. File log: append every event from here on ---------------------
    let sink = FileLogSink::open(
        &results.path("logs/fema.log"),
        start,
        Arc::clone(&ctx.progress),
    )
    .map_err(|err| {
        PipelineError::stage(Stage::LoadCase, anyhow!("opening logs/fema.log: {err}"))
    })?;
    let ctx = RunContext {
        progress: Arc::new(sink),
        ..ctx.clone()
    };

    // Validation warnings — logged *after* the file sink is installed so
    // they also land in `<results>/logs/fema.log` (the most user-relevant
    // diagnostics of a run must not be the one thing the log file misses).
    for diagnostic in &report.diagnostics {
        if matches!(diagnostic.severity, Severity::Warning) {
            ctx.log(
                LogLevel::Warn,
                "fema",
                format!("warning: {}: {}", diagnostic.path, diagnostic.message),
            );
        }
    }

    // --- 4.–5. FEM: mesh stage + analysis dispatch ------------------------
    let kind = case.case.case.analysis;
    if kind.physics() != Physics::Cfd {
        ctx.check()?;
        let timer = Instant::now();
        let prepared = mesh_stage::prepare(case, results, &library, &ctx)?;
        stage_times.push((Stage::Mesh, timer.elapsed()));

        // Milestone (and keeps every `Prepared` field read for the analysis
        // stages to come).
        ctx.log(
            LogLevel::Info,
            "fema",
            format!(
                "case '{}': mesh ready with {} nodes, {} tets, {} groups, {} material assignments",
                prepared.case.case.case.name,
                prepared.mesh.n_nodes(),
                prepared.mesh.n_tets(),
                prepared.groups.groups.len(),
                prepared.materials.materials.len(),
            ),
        );

        if opts.stop_after == StopAfter::Mesh {
            return Ok(RunOutcome {
                results_dir: prepared.results.root.clone(),
                summary: None,
                quality: Some(prepared.quality),
                check_mesh: None,
                stage_times,
            });
        }

        // Local rayon pool, sized by `RunOptions::threads` / `[solver]
        // threads` (0 = all cores). The analysis stages (M1-29, M2-18,
        // M3-12) run inside `pool.install`.
        ctx.check()?;
        let threads = opts.threads.or(case.case.solver.threads).unwrap_or(0);
        let pool = rayon::ThreadPoolBuilder::new()
            .num_threads(threads)
            .build()
            .map_err(|err| {
                PipelineError::stage(Stage::Solve, anyhow!("building the FEM thread pool: {err}"))
            })?;
        let timer = Instant::now();
        let timing = Arc::new(StageTimingSink::new(Arc::clone(&ctx.progress)));
        let analysis_ctx = RunContext {
            progress: timing.clone(),
            ..ctx.clone()
        };
        let summary = pool.install(|| dispatch(kind, &prepared, opts.stop_after, &analysis_ctx))?;
        let recorded = timing.take();
        if recorded.is_empty() {
            stage_times.push((Stage::Solve, timer.elapsed()));
        } else {
            stage_times.extend(recorded);
        }

        // --- Report stage (M2-17): after a successful full analysis ------
        if opts.stop_after == StopAfter::All && summary.is_some() {
            write_report_if_requested(
                &prepared.case,
                &prepared.results.root,
                opts,
                &ctx,
                &mut stage_times,
            )?;
        }

        return Ok(RunOutcome {
            results_dir: prepared.results.root.clone(),
            summary,
            quality: Some(prepared.quality),
            check_mesh: None,
            stage_times,
        });
    }

    // --- 6. CFD analyses (M5-18): separate stage, no Tet10 mesh ------------
    ctx.check()?;
    let timing = Arc::new(StageTimingSink::new(Arc::clone(&ctx.progress)));
    let analysis_ctx = RunContext {
        progress: timing.clone(),
        ..ctx.clone()
    };
    let timer = Instant::now();
    let outcome = crate::cfd::run_cfd(case, &results, opts.stop_after, &analysis_ctx)?;
    let recorded = timing.take();
    if recorded.is_empty() {
        stage_times.push((Stage::CfdSetup, timer.elapsed()));
    } else {
        stage_times.extend(recorded);
    }

    // --- Report stage: after a successful full CFD analysis ---------------
    if opts.stop_after == StopAfter::All && outcome.summary.is_some() {
        write_report_if_requested(case, &results.root, opts, &ctx, &mut stage_times)?;
    }

    Ok(RunOutcome {
        results_dir: results.root.clone(),
        summary: outcome.summary,
        quality: None,
        check_mesh: outcome.check_mesh,
        stage_times,
    })
}

/// Runs the report stage (M2-17) when the resolved format list is non-empty
/// and records its elapsed time in `stage_times`. Shared by the FEM and CFD
/// branches of [`run_loaded`].
fn write_report_if_requested(
    case: &LoadedCase,
    results_root: &Path,
    opts: &RunOptions,
    ctx: &RunContext,
    stage_times: &mut Vec<(Stage, Duration)>,
) -> Result<(), PipelineError> {
    let formats = crate::report_stage::report_formats(&case.case, opts.report.as_deref());
    if formats.is_empty() {
        return Ok(());
    }
    ctx.check()?;
    let timer = Instant::now();
    crate::report_stage::regenerate_report_with_config(
        results_root,
        &formats,
        opts.config_dir.as_deref(),
        ctx,
    )?;
    stage_times.push((Stage::Report, timer.elapsed()));
    Ok(())
}

/// Stage-1 body: material library load plus semantic validation.
///
/// `config_dir` is the config-root override (the CLI's `--config DIR`):
/// `Some(dir)` loads the built-ins overlaid with `<dir>/fema/materials.toml`
/// ([`MaterialLibrary::load_user`]); `None` keeps the default XDG location
/// ([`MaterialLibrary::load_default`]).
fn load_and_validate(
    case: &LoadedCase,
    config_dir: Option<&Path>,
) -> Result<(MaterialLibrary, fema_core::case::ValidationReport), PipelineError> {
    let library = match config_dir {
        Some(dir) => MaterialLibrary::load_user(Some(dir)),
        None => MaterialLibrary::load_default(),
    }
    .map_err(|err| PipelineError::stage(Stage::LoadCase, err))?;
    let context = ValidationContext {
        library: &library,
        case_dir: Some(&case.dir),
        mesh_tags: None,
    };
    let report = case.case.validate(&context);
    Ok((library, report))
}

/// Dispatches on the analysis kind (contracts §15 step 5). Runs inside the
/// local rayon pool. `stop_after` is forwarded to the analysis arms:
/// `StopAfter::Solve` stops after the solve stage (no summary, no
/// post-processing or writes) and `StopAfter::All` runs the full arm.
/// `structural.static`/`structural.modal` live in `structural.rs` and
/// thermal in `thermal.rs`. CFD analyses run in their own branch of
/// [`run_loaded`] (`cfd.rs`) and never reach this FEM dispatch.
fn dispatch(
    kind: AnalysisKind,
    prepared: &Prepared,
    stop_after: StopAfter,
    ctx: &RunContext,
) -> Result<Option<Summary>, PipelineError> {
    match kind {
        AnalysisKind::StructuralStatic | AnalysisKind::StructuralModal => {
            structural_arm(kind, prepared, stop_after, ctx)
        }
        AnalysisKind::ThermalSteady | AnalysisKind::ThermalTransient => {
            thermal_arm(kind, prepared, stop_after, ctx)
        }
        AnalysisKind::CfdIncompressibleSteady
        | AnalysisKind::CfdIncompressibleTransient
        | AnalysisKind::CfdCompressibleSteady
        | AnalysisKind::CfdCompressibleTransient => Err(PipelineError::Stage {
            stage: Stage::CfdSetup,
            source: anyhow!(
                "internal error: CFD analysis '{}' reached the FEM dispatch",
                kind.as_str()
            ),
        }),
    }
}

/// Structural static/modal stage (task M1-29 / M2-18 — `structural.rs`).
fn structural_arm(
    kind: AnalysisKind,
    prepared: &Prepared,
    stop_after: StopAfter,
    ctx: &RunContext,
) -> Result<Option<Summary>, PipelineError> {
    match kind {
        AnalysisKind::StructuralStatic => run_structural_static(prepared, stop_after, ctx),
        AnalysisKind::StructuralModal => run_structural_modal(prepared, stop_after, ctx),
        other => Err(PipelineError::Stage {
            stage: Stage::Solve,
            source: anyhow!(
                "internal error: non-structural analysis '{}' reached the structural arm",
                other.as_str()
            ),
        }),
    }
}

/// Thermal steady/transient stage (task M3-12 — `thermal.rs`).
fn thermal_arm(
    kind: AnalysisKind,
    prepared: &Prepared,
    stop_after: StopAfter,
    ctx: &RunContext,
) -> Result<Option<Summary>, PipelineError> {
    run_thermal(kind, prepared, stop_after, ctx)
}

/// Forwards progress events and records the elapsed time of every
/// `StageFinished` event emitted during analysis dispatch, so nested stages
/// (`Assemble`, `Solve`, `PostProcess`, `WriteResults`, ...) show up in
/// `RunOutcome::stage_times` in execution order.
struct StageTimingSink {
    inner: Arc<dyn ProgressSink>,
    times: Mutex<Vec<(Stage, Duration)>>,
}

impl StageTimingSink {
    fn new(inner: Arc<dyn ProgressSink>) -> Self {
        Self {
            inner,
            times: Mutex::new(Vec::new()),
        }
    }

    fn take(&self) -> Vec<(Stage, Duration)> {
        let mut times = self
            .times
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        std::mem::take(&mut *times)
    }
}

impl ProgressSink for StageTimingSink {
    fn event(&self, ev: ProgressEvent) {
        if let ProgressEvent::StageFinished { stage, elapsed, .. } = &ev {
            // Recover the guard if a previous event panicked mid-push rather
            // than silently dropping the recorded stage timing.
            self.times
                .lock()
                .unwrap_or_else(std::sync::PoisonError::into_inner)
                .push((*stage, *elapsed));
        }
        self.inner.event(ev);
    }
}
