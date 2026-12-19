//! CFD run orchestration — task M5-15 (contracts §13).
//!
//! [`run_case`] sequences the OpenFOAM commands of a written case directory
//! (`write_case`, task M5-14):
//!
//! 1. `blockMesh`
//! 2. `surfaceFeatureExtract`
//! 3. `snappyHexMesh -overwrite`
//! 4. `checkMesh` (always serial — cheap) → [`parse_check_mesh`] (M5-06)
//! 5. the solver: serially (`<solver>`), or with `processes > 1`:
//!    `decomposePar -force` → `mpirun -np N <solver> -parallel` (retried
//!    once with `--oversubscribe` when mpirun reports slot exhaustion) →
//!    `reconstructPar -latestTime`
//! 6. `foamToVTK -case <dir> -ascii -latestTime -legacy` (ESI v2312 legacy
//!    ASCII VTK volume + default boundary patch files; `-legacy` overrides
//!    v2312's XML default so `import_results` can read them)
//!
//! Every command runs through [`CommandRunner`]; the real implementation
//! ([`OpenfoamRunner`]) executes inside the sourced OpenFOAM bash
//! environment (M5-02, [`crate::env::run_cmd_lines`]) and writes its output
//! to `logs/openfoam/<tool>.log` (contracts §12.4). Solver output is fed
//! line-by-line to the streaming log parser (M5-11), which emits
//! [`ProgressEvent::Residuals`] through the [`RunContext`] so the CLI and
//! GUI can show live residuals.
//!
//! # `foamToVTK` output path convention (task M5-18)
//!
//! Every command runs with its working directory set to `dir`, the OpenFOAM
//! case directory (the pipeline passes `<results>/openfoam/`), and the
//! `foamToVTK` invocation additionally names that case explicitly:
//! `foamToVTK -case '<dir>' -ascii -latestTime -legacy` (shell-quoted path).
//! `-legacy` is required because ESI/OpenCFD v2312 writes XML VTK by
//! default, while `import_results` (`fema_post::vtk_legacy`) reads only
//! legacy ASCII `.vtk` files. With the explicit `-case` argument and
//! `-legacy`, `foamToVTK` writes its legacy ASCII VTK output under the
//! default OpenFOAM output directory relative to the case, i.e.
//! `<dir>/VTK/`: the volume as `VTK/<case>_<time>.vtk` plus one
//! `VTK/<patch>/<patch>_<time>.vtk` per boundary patch (foamToVTK's
//! unchanged legacy naming). `import_results` resolves patch files by their
//! parent directory name (with flat `<patch>.vtk` layouts still accepted
//! as a fallback). The pipeline's CFD stage copies every `.vtk` file found
//! under the case directory (normally `<results>/openfoam/VTK/`) into
//! `<results>/vtk/cfd/` after importing the results.
//!
//! # Mesh-only stop (task M5-18)
//!
//! [`run_case_mesh`] / [`run_case_mesh_with`] run steps 1–4 only
//! (`blockMesh` → `surfaceFeatureExtract` → `snappyHexMesh -overwrite` →
//! `checkMesh`), writing the same per-tool logs under
//! `<dir>/logs/openfoam/` and returning the parsed `checkMesh` summary. This
//! is the pipeline's `StopAfter::Mesh` CFD flow: no solver and no
//! `foamToVTK` step run. Both entry points share the log-directory setup and
//! `Stage::CfdMesh` progress wrapper.
//!
//! # Progress stages
//!
//! The orchestration wraps its phases in [`Stage::CfdMesh`] (steps 1–4),
//! [`Stage::CfdSolve`] (step 5) and [`Stage::CfdExport`] (step 6) progress
//! events so the CLI/GUI show CFD milestones and the pipeline records their
//! timings.
//!
//! Cancellation is checked between steps and mid-command: `run_streaming`
//! kills the whole process group (M0-11), including `mpirun`'s children.
//!
//! # Convergence
//!
//! Steady runs go to `endTime` (no early stop in v1); `converged` is `true`
//! when every residual of the last reported iteration is ≤ the
//! `residualControl` tolerance written into `fvSolution` (task M5-10):
//! `[solver] residual_tolerance` from the case (default 1e-5), read back
//! from the `case.toml` provenance copy in the run directory. Transient
//! runs are `converged` when the solver completes without a fatal error
//! (PIMPLE per-step residuals are not a convergence criterion). v1 exports
//! only the last time explicitly with
//! `foamToVTK -case <dir> -ascii -latestTime -legacy`.
//!
//! # Tests seam
//!
//! [`run_case_with`] takes any [`CommandRunner`], so unit tests inject a
//! fake runner that records the command sequence and emits canned solver
//! output without OpenFOAM installed.

use std::path::{Path, PathBuf};

use fema_core::LoadedCase;
use fema_core::process::{ProcessError, ProcessOutput};
use fema_core::progress::{LogLevel, ProgressEvent, RunContext, Stage};
use fema_post::CheckMeshSummary;
use tracing::{info, warn};

use crate::check_mesh::parse_check_mesh;
use crate::env::{OpenfoamEnv, discover, run_cmd_lines};
use crate::error::CfdError;
use crate::log_parser::{SolverLog, StreamingLogParser};
use crate::plan::CfdPlan;
use crate::system::DEFAULT_RESIDUAL_TOLERANCE;

/// Outcome data of a finished CFD run (contracts §13). Produced by
/// `run_case` (task M5-15) and consumed by [`crate::results::import_results`].
#[derive(Debug, Clone)]
pub struct CfdRunInfo {
    /// `checkMesh` summary of the mesh the solver ran on.
    pub check_mesh: CheckMeshSummary,
    /// Number of executed solver iterations (steady runs: one per SIMPLE
    /// iteration; transient runs: one per time step).
    pub iterations: u64,
    /// Whether the run converged before the iteration limit.
    pub converged: bool,
    /// Residual history as
    /// `(iteration, [(field component, initial residual)])` pairs (task
    /// M5-11 log parsing; contracts §13).
    pub residual_history: Vec<(u64, Vec<(String, f64)>)>,
    /// OpenFOAM name of the final written time — e.g. `"1000"` for a steady
    /// run (simpleFoam time == iteration count) or `"2.5"` for a transient.
    pub final_time: String,
}

/// The command-execution seam of [`run_case`] (task M5-15): runs one shell
/// command inside the case directory, forwarding every output line to
/// `on_line` as it arrives.
///
/// The real implementation is [`OpenfoamRunner`]; unit tests inject a fake
/// that records the commands and returns canned output.
pub trait CommandRunner {
    /// Runs `cmd` in `cwd`; every stdout/stderr line is passed to `on_line`
    /// in arrival order.
    ///
    /// # Errors
    /// [`ProcessError`] for spawn failures, non-zero exits and
    /// cancellation.
    fn run(
        &self,
        cwd: &Path,
        cmd: &str,
        ctx: &RunContext,
        on_line: &mut dyn FnMut(&str),
    ) -> Result<ProcessOutput, ProcessError>;
}

/// The real [`CommandRunner`]: runs each command inside the sourced
/// OpenFOAM bash environment (M5-02) with live line forwarding.
pub struct OpenfoamRunner {
    /// The discovered OpenFOAM installation.
    pub env: OpenfoamEnv,
}

impl CommandRunner for OpenfoamRunner {
    fn run(
        &self,
        cwd: &Path,
        cmd: &str,
        ctx: &RunContext,
        on_line: &mut dyn FnMut(&str),
    ) -> Result<ProcessOutput, ProcessError> {
        run_cmd_lines(&self.env, cwd, cmd, ctx, on_line)
    }
}

/// Runs the CFD case in `dir` against a discovered OpenFOAM installation
/// (`ctx.tools`), returning the [`CfdRunInfo`] of the finished run
/// (contracts §13, task M5-15).
///
/// # Errors
/// [`CfdError::Tool`] when OpenFOAM is not configured/found;
/// [`CfdError::Cancelled`] when the context's token fires;
/// [`CfdError::RunStep`] when any command fails (naming the step and its log
/// under `logs/openfoam/`); [`CfdError::NoMeshStats`] when `checkMesh`
/// produces an unrecognizable log; [`CfdError::Io`] when a log file cannot
/// be written.
pub fn run_case(plan: &CfdPlan, dir: &Path, ctx: &RunContext) -> Result<CfdRunInfo, CfdError> {
    let env = discover(&ctx.tools)?;
    let runner = OpenfoamRunner { env };
    run_case_with(plan, dir, ctx, &runner)
}

/// Runs only the mesh steps of the CFD case in `dir` against a discovered
/// OpenFOAM installation (`blockMesh` → `surfaceFeatureExtract` →
/// `snappyHexMesh -overwrite` → `checkMesh`) and returns the parsed
/// `checkMesh` summary (additive helper, task M5-18).
///
/// No solver and no `foamToVTK` step run; the per-tool logs are written to
/// `<dir>/logs/openfoam/<step>.log` exactly like [`run_case`]. This is the
/// `StopAfter::Mesh` CFD flow of the pipeline.
///
/// # Errors
/// As [`run_case`] for the four mesh steps; [`CfdError::NoMeshStats`] when
/// `checkMesh` output is unrecognizable; [`CfdError::Io`] when a log cannot
/// be written.
pub fn run_case_mesh(
    plan: &CfdPlan,
    dir: &Path,
    ctx: &RunContext,
) -> Result<CheckMeshSummary, CfdError> {
    let env = discover(&ctx.tools)?;
    let runner = OpenfoamRunner { env };
    run_case_mesh_with(plan, dir, ctx, &runner)
}

/// The [`CommandRunner`]-injectable core of [`run_case_mesh`].
///
/// # Errors
/// As [`run_case_mesh`], without [`CfdError::Tool`].
pub fn run_case_mesh_with(
    _plan: &CfdPlan,
    dir: &Path,
    ctx: &RunContext,
    runner: &dyn CommandRunner,
) -> Result<CheckMeshSummary, CfdError> {
    let (_log_dir, check_mesh) = run_mesh_phase(dir, ctx, runner)?;
    Ok(check_mesh)
}

/// Shared setup and [`Stage::CfdMesh`] wrapper of [`run_case_mesh_with`] and
/// [`run_case_with`]: creates `<dir>/logs/openfoam/`, runs steps 1–4 inside
/// the stage wrapper, and returns the log directory together with the parsed
/// `checkMesh` summary.
fn run_mesh_phase(
    dir: &Path,
    ctx: &RunContext,
    runner: &dyn CommandRunner,
) -> Result<(PathBuf, CheckMeshSummary), CfdError> {
    let log_dir = create_log_dir(dir)?;
    let check_mesh = ctx.stage_with_summary(Stage::CfdMesh, || {
        let result = run_mesh_steps(dir, &log_dir, ctx, runner);
        let summary = mesh_stage_summary(&result);
        (result, summary)
    })?;
    Ok((log_dir, check_mesh))
}

/// Creates `<dir>/logs/openfoam/` (the per-tool log directory of the run).
fn create_log_dir(dir: &Path) -> Result<PathBuf, CfdError> {
    let log_dir = dir.join("logs").join("openfoam");
    std::fs::create_dir_all(&log_dir).map_err(|source| CfdError::Io {
        path: log_dir.display().to_string(),
        source,
    })?;
    Ok(log_dir)
}

/// One-line stage summary for a mesh-phase result.
fn mesh_stage_summary(result: &Result<CheckMeshSummary, CfdError>) -> Option<String> {
    Some(match result {
        Ok(check) => format!(
            "{} cells, {} faces, checkMesh {}",
            check.cells,
            check.faces,
            if check.ok { "OK" } else { "failed" }
        ),
        Err(err) => format!("failed: {err}"),
    })
}

/// Steps 1–4 of the run sequence: the serial mesh pipeline including
/// `checkMesh`, returning its parsed summary.
fn run_mesh_steps(
    dir: &Path,
    log_dir: &Path,
    ctx: &RunContext,
    runner: &dyn CommandRunner,
) -> Result<CheckMeshSummary, CfdError> {
    for (step, command) in [
        ("blockMesh", "blockMesh"),
        ("surfaceFeatureExtract", "surfaceFeatureExtract"),
        ("snappyHexMesh", "snappyHexMesh -overwrite"),
    ] {
        ctx.check().map_err(CfdError::from)?;
        run_plain_step(dir, log_dir, ctx, runner, step, command)?;
    }
    ctx.check().map_err(CfdError::from)?;
    let check_text = run_plain_step(dir, log_dir, ctx, runner, "checkMesh", "checkMesh")?;
    let check_mesh = parse_check_mesh(&check_text)?;
    info!(
        cells = check_mesh.cells,
        ok = check_mesh.ok,
        failed_checks = check_mesh.failed_checks,
        "checkMesh summary parsed"
    );
    if !check_mesh.ok {
        // The run continues (the pipeline surfaces the summary, and the
        // solver may still work on a flawed mesh), but never silently:
        // burning hours of solver time on a mesh that checkMesh already
        // flagged deserves a loud warning.
        warn!(
            failed_checks = check_mesh.failed_checks,
            messages = ?check_mesh.messages,
            "checkMesh reported a failed mesh; the run continues, but the \
             solver may fail or produce unreliable results on this mesh"
        );
        ctx.progress.event(ProgressEvent::Log {
            level: LogLevel::Warn,
            source: "checkMesh".to_owned(),
            line: format!(
                "checkMesh failed {} check(s); continuing anyway",
                check_mesh.failed_checks
            ),
        });
    }
    Ok(check_mesh)
}

/// The [`CommandRunner`]-injectable core of [`run_case`] (task M5-15).
///
/// See the module docs for the command sequence, logging layout and
/// convergence definition.
///
/// # Errors
/// As [`run_case`], without [`CfdError::Tool`].
pub fn run_case_with(
    plan: &CfdPlan,
    dir: &Path,
    ctx: &RunContext,
    runner: &dyn CommandRunner,
) -> Result<CfdRunInfo, CfdError> {
    let processes = plan.processes.max(1);

    // ---- 1–4: mesh pipeline (always serial).
    let (log_dir, check_mesh) = run_mesh_phase(dir, ctx, runner)?;

    // ---- 5: the solver (serial or decompose → mpirun → reconstruct).
    let tolerance = residual_tolerance(dir);
    let solver = plan.solver;
    let solver_log_name = format!("{solver}.log");
    let (solver_log, solver_text) = ctx.stage_with_summary(Stage::CfdSolve, || {
        let result = (|| -> Result<(SolverLog, String), CfdError> {
            let solver_log = if processes > 1 {
                ctx.check().map_err(CfdError::from)?;
                run_plain_step(
                    dir,
                    &log_dir,
                    ctx,
                    runner,
                    "decomposePar",
                    "decomposePar -force",
                )?;

                ctx.check().map_err(CfdError::from)?;
                let parallel_cmd = format!("mpirun -np {processes} {solver} -parallel");
                let log = match run_solver_step(
                    dir,
                    &log_dir,
                    ctx,
                    runner,
                    &solver_log_name,
                    &parallel_cmd,
                ) {
                    Ok(log) => log,
                    Err(CfdError::RunStep { .. })
                        if mpirun_slot_error(&read_log(&log_dir, &solver_log_name)) =>
                    {
                        warn!(
                            processes,
                            "mpirun reported unavailable slots; retrying with --oversubscribe"
                        );
                        let retry =
                            format!("mpirun --oversubscribe -np {processes} {solver} -parallel");
                        run_solver_step(dir, &log_dir, ctx, runner, &solver_log_name, &retry)?
                    }
                    Err(err) => return Err(err),
                };
                ctx.check().map_err(CfdError::from)?;
                run_plain_step(
                    dir,
                    &log_dir,
                    ctx,
                    runner,
                    "reconstructPar",
                    "reconstructPar -latestTime",
                )?;
                log
            } else {
                run_solver_step(dir, &log_dir, ctx, runner, &solver_log_name, solver)?
            };
            Ok(solver_log)
        })();
        let summary = match &result {
            Ok((log, _)) => Some(format!("{} iterations", log.iterations)),
            Err(err) => Some(format!("failed: {err}")),
        };
        (result, summary)
    })?;

    let (iterations, converged, final_time) =
        solver_outcome(&solver_log, &solver_text, plan, tolerance);

    // ---- 6: VTK export (v1 exports the last time only, explicitly).
    ctx.check().map_err(CfdError::from)?;
    ctx.stage_with_summary(Stage::CfdExport, || {
        let command = foam_to_vtk_command(dir);
        let result = run_plain_step(dir, &log_dir, ctx, runner, "foamToVTK", &command);
        let summary = match &result {
            Ok(_) => Some("foamToVTK export finished".to_owned()),
            Err(err) => Some(format!("failed: {err}")),
        };
        (result, summary)
    })?;

    Ok(CfdRunInfo {
        check_mesh,
        iterations,
        converged,
        residual_history: solver_log.residual_history,
        final_time,
    })
}

/// Builds the explicit `foamToVTK` command for the case directory `dir`:
/// `foamToVTK -case '<dir>' -ascii -latestTime -legacy` (single-quoted shell
/// path). `-legacy` selects ESI v2312's legacy ASCII VTK writer (its default
/// is XML), matching the legacy `.vtk` reader in `fema_post::vtk_legacy`.
fn foam_to_vtk_command(dir: &Path) -> String {
    format!(
        "foamToVTK -case {} -ascii -latestTime -legacy",
        fema_core::shell_quote(dir)
    )
}

/// Runs one non-solver command, captures its output, writes
/// `logs/openfoam/<step>.log`, and maps a failure to [`CfdError::RunStep`]
/// naming the step and log path.
fn run_plain_step(
    dir: &Path,
    log_dir: &Path,
    ctx: &RunContext,
    runner: &dyn CommandRunner,
    step: &str,
    command: &str,
) -> Result<String, CfdError> {
    let mut text = String::new();
    let result = runner.run(dir, command, ctx, &mut |line| {
        text.push_str(line);
        text.push('\n');
    });
    let log_path = log_dir.join(format!("{step}.log"));
    std::fs::write(&log_path, &text).map_err(|source| CfdError::Io {
        path: log_path.display().to_string(),
        source,
    })?;
    match result {
        Ok(_) => Ok(text),
        Err(ProcessError::Cancelled(cancelled)) => Err(CfdError::Cancelled(cancelled)),
        Err(err) => Err(CfdError::RunStep {
            step: step.to_owned(),
            log_path: log_path.display().to_string(),
            message: err.to_string(),
        }),
    }
}

/// Runs the solver command: output lines are both captured (for the log
/// file) and fed live to the streaming log parser, which emits
/// [`ProgressEvent::Residuals`] into `ctx`.
fn run_solver_step(
    dir: &Path,
    log_dir: &Path,
    ctx: &RunContext,
    runner: &dyn CommandRunner,
    log_name: &str,
    command: &str,
) -> Result<(SolverLog, String), CfdError> {
    let mut text = String::new();
    let mut parser = StreamingLogParser::new();
    let result = runner.run(dir, command, ctx, &mut |line| {
        text.push_str(line);
        text.push('\n');
        parser.feed(line, &mut |iteration, values| {
            ctx.progress.event(ProgressEvent::Residuals {
                iteration,
                time: None,
                values: values.to_vec(),
            });
        });
    });
    let log = parser.finish();
    let log_path = log_dir.join(log_name);
    std::fs::write(&log_path, &text).map_err(|source| CfdError::Io {
        path: log_path.display().to_string(),
        source,
    })?;
    match result {
        Err(ProcessError::Cancelled(cancelled)) => Err(CfdError::Cancelled(cancelled)),
        Err(err) => Err(CfdError::RunStep {
            step: "solver".to_owned(),
            log_path: log_path.display().to_string(),
            message: err.to_string(),
        }),
        Ok(_) => {
            if let Some(fatal) = &log.fatal {
                return Err(CfdError::RunStep {
                    step: "solver".to_owned(),
                    log_path: log_path.display().to_string(),
                    message: fatal.clone(),
                });
            }
            Ok((log, text))
        }
    }
}

/// Extracts the convergence outcome from the parsed solver log:
/// `(iterations, converged, final_time)`.
///
/// Steady runs converge when every residual of the last reported iteration
/// is ≤ `tolerance`; transient runs count as converged when the solver
/// completed (PIMPLE residuals are not a convergence criterion). The final
/// time is the last `Time = …` value in the log (OpenFOAM's naming of the
/// written time directory), falling back to the iteration count.
fn solver_outcome(
    log: &SolverLog,
    text: &str,
    plan: &CfdPlan,
    tolerance: f64,
) -> (u64, bool, String) {
    let converged = if plan.transient {
        true
    } else {
        match log.residual_history.last() {
            Some((_, values)) => {
                !values.is_empty() && values.iter().all(|(_, residual)| *residual <= tolerance)
            }
            None => false,
        }
    };
    let final_time = last_time_from_text(text).unwrap_or_else(|| log.iterations.to_string());
    (log.iterations, converged, final_time)
}

/// The last `Time = <value>` printed in the solver log (OpenFOAM names the
/// written time directory after this value).
fn last_time_from_text(text: &str) -> Option<String> {
    let mut last = None;
    for line in text.lines() {
        if let Some(rest) = line.trim().strip_prefix("Time = ")
            && let Some(token) = rest.split_whitespace().next()
            && token.parse::<f64>().is_ok()
        {
            last = Some(token.to_owned());
        }
    }
    last
}

/// `[solver] residual_tolerance` from the `case.toml` provenance copy in the
/// run directory (written by `write_case`, task M5-14); falls back to
/// [`DEFAULT_RESIDUAL_TOLERANCE`] when the copy is absent or unreadable.
fn residual_tolerance(dir: &Path) -> f64 {
    LoadedCase::load(&dir.join("case.toml"))
        .ok()
        .and_then(|loaded| loaded.case.solver.residual_tolerance)
        .unwrap_or(DEFAULT_RESIDUAL_TOLERANCE)
}

/// Reads a previously written log file (for the `mpirun` slot-error retry).
fn read_log(log_dir: &Path, log_name: &str) -> String {
    std::fs::read_to_string(log_dir.join(log_name)).unwrap_or_default()
}

/// Whether a log/output text reports that `mpirun` did not have enough
/// slots (the `--oversubscribe` retry trigger; e.g. "There are not enough
/// slots available in the system to satisfy the N slots…").
fn mpirun_slot_error(text: &str) -> bool {
    let lower = text.to_ascii_lowercase();
    lower.contains("not enough slots")
        || lower.contains("--oversubscribe")
        || lower.contains("requested node configuration is not available")
}

#[cfg(test)]
mod tests {
    use std::sync::Mutex;

    use fema_core::progress::ProgressSink;
    use fema_core::tools::ToolPaths;

    use super::*;
    use crate::check_mesh::parse_check_mesh;
    use crate::plan::{CfdPlan, PatchKind, PatchPlan, ResolvedReference};
    use crate::properties::FluidProperties;

    const CHECK_CLEAN: &str = include_str!("../tests/fixtures/checkmesh-clean-v2312.txt");
    const SOLVER_LOG: &str = include_str!("../tests/fixtures/solver-log-simplefoam.txt");

    fn plan(processes: u32, transient: bool) -> CfdPlan {
        CfdPlan {
            solver: if transient {
                "pimpleFoam"
            } else {
                "simpleFoam"
            },
            compressible: false,
            transient,
            flow_direction: [1.0, 0.0, 0.0],
            domain: fema_core::Aabb {
                min: [-0.5, -0.5, -0.5],
                max: [1.5, 1.5, 1.5],
            },
            cells: [8, 8, 8],
            patches: vec![
                PatchPlan {
                    name: "inlet".to_owned(),
                    kind: PatchKind::Inlet,
                    faces: Vec::new(),
                    bc: None,
                },
                PatchPlan {
                    name: "outlet".to_owned(),
                    kind: PatchKind::Outlet,
                    faces: Vec::new(),
                    bc: None,
                },
            ],
            fluid: FluidProperties {
                name: "air".to_owned(),
                rho: 1.2,
                nu: 1.5e-5,
                mu: 1.8e-5,
                cp: 1004.5,
                gamma: 1.4,
                r_specific: 287.0,
                pr: 0.71,
            },
            turbulence: fema_core::case::TurbulenceModel::Laminar,
            location_in_mesh: [0.5, 0.5, 0.5],
            reference: ResolvedReference {
                area: 1.0,
                length: 1.0,
                velocity: 1.0,
                center: [0.5, 0.5, 0.5],
                drag_dir: [1.0, 0.0, 0.0],
                lift_dir: [0.0, 0.0, 1.0],
                pitch_axis: [0.0, 1.0, 0.0],
                rho: 1.2,
                p_ref: 101325.0,
            },
            processes,
        }
    }

    struct RecordingSink(Mutex<Vec<ProgressEvent>>);
    impl ProgressSink for RecordingSink {
        fn event(&self, ev: ProgressEvent) {
            self.0.lock().expect("sink poisoned").push(ev);
        }
    }

    fn recording_ctx() -> (RunContext, std::sync::Arc<RecordingSink>) {
        let sink = std::sync::Arc::new(RecordingSink(Mutex::new(Vec::new())));
        let ctx = RunContext {
            progress: sink.clone(),
            cancel: fema_core::CancelToken::new(),
            tools: ToolPaths::default(),
        };
        (ctx, sink)
    }

    /// A fake runner: records commands, returns canned output per command.
    struct FakeRunner {
        commands: Mutex<Vec<String>>,
    }

    impl FakeRunner {
        fn new(_fail_on: Option<&'static str>) -> Self {
            Self {
                commands: Mutex::new(Vec::new()),
            }
        }
        fn commands(&self) -> Vec<String> {
            self.commands.lock().expect("poisoned").clone()
        }
    }

    impl CommandRunner for FakeRunner {
        fn run(
            &self,
            _cwd: &Path,
            cmd: &str,
            _ctx: &RunContext,
            on_line: &mut dyn FnMut(&str),
        ) -> Result<ProcessOutput, ProcessError> {
            self.commands.lock().expect("poisoned").push(cmd.to_owned());
            let body: &str = if cmd.starts_with("checkMesh") {
                CHECK_CLEAN
            } else if cmd.starts_with("mpirun") && !cmd.contains("--oversubscribe") {
                // First parallel attempt: simulate slot exhaustion.
                on_line("There are not enough slots available in the system");
                return Err(ProcessError::Failed {
                    label: "mpirun".to_owned(),
                    code: Some(1),
                    signal: None,
                    tail: "There are not enough slots available in the system".to_owned(),
                });
            } else if cmd.contains("Foam") {
                SOLVER_LOG
            } else {
                "ok"
            };
            for line in body.lines() {
                on_line(line);
            }
            Ok(ProcessOutput {
                status_code: Some(0),
                stdout_tail: Vec::new(),
                stderr_tail: Vec::new(),
                pid: None,
            })
        }
    }

    fn temp_dir() -> tempfile::TempDir {
        tempfile::tempdir().expect("tempdir")
    }

    fn export_command(dir: &Path) -> String {
        format!(
            "foamToVTK -case '{}' -ascii -latestTime -legacy",
            dir.display()
        )
    }

    /// Acceptance: the orchestration order, log files, and CfdRunInfo are
    /// right against a fake runner (serial steady case).
    #[test]
    fn serial_run_orchestrates_steps_logs_and_parses_the_run() {
        let dir = temp_dir();
        let (ctx, sink) = recording_ctx();
        let runner = FakeRunner::new(None);
        let result =
            run_case_with(&plan(1, false), dir.path(), &ctx, &runner).expect("serial run succeeds");
        let expected_export = export_command(dir.path());

        assert_eq!(
            runner.commands(),
            vec![
                "blockMesh",
                "surfaceFeatureExtract",
                "snappyHexMesh -overwrite",
                "checkMesh",
                "simpleFoam",
                expected_export.as_str(),
            ]
        );

        // Per-tool log files exist and carry the captured output.
        let log_dir = dir.path().join("logs/openfoam");
        for name in [
            "blockMesh.log",
            "surfaceFeatureExtract.log",
            "snappyHexMesh.log",
            "checkMesh.log",
            "simpleFoam.log",
            "foamToVTK.log",
        ] {
            let path = log_dir.join(name);
            assert!(path.is_file(), "missing log {}", path.display());
        }
        assert_eq!(
            std::fs::read_to_string(log_dir.join("checkMesh.log")).unwrap(),
            CHECK_CLEAN
        );

        // CfdRunInfo populated from the checkMesh + solver logs.
        let expected_check = parse_check_mesh(CHECK_CLEAN).expect("fixture parses");
        assert_eq!(result.check_mesh, expected_check);
        let expected_solver = crate::log_parser::parse_solver_log(SOLVER_LOG);
        assert_eq!(result.iterations, expected_solver.iterations);
        assert_eq!(result.residual_history, expected_solver.residual_history);
        assert!(!result.final_time.is_empty());

        // Live residual events were emitted into the context.
        let events = sink.0.lock().expect("poisoned").clone();
        assert!(
            events
                .iter()
                .any(|ev| matches!(ev, ProgressEvent::Residuals { .. })),
            "solver output must stream residual events"
        );
    }

    /// Mesh-only helper (`StopAfter::Mesh` pipeline flow): runs exactly the
    /// four mesh steps, writes their logs, and never invokes the solver or
    /// `foamToVTK`.
    #[test]
    fn mesh_only_run_stops_after_check_mesh() {
        let dir = temp_dir();
        let (ctx, sink) = recording_ctx();
        let runner = FakeRunner::new(None);
        let summary = run_case_mesh_with(&plan(1, false), dir.path(), &ctx, &runner)
            .expect("mesh-only run succeeds");

        assert_eq!(
            runner.commands(),
            vec![
                "blockMesh",
                "surfaceFeatureExtract",
                "snappyHexMesh -overwrite",
                "checkMesh",
            ]
        );
        assert_eq!(
            summary,
            parse_check_mesh(CHECK_CLEAN).expect("fixture parses")
        );
        let log_dir = dir.path().join("logs/openfoam");
        for name in [
            "blockMesh.log",
            "surfaceFeatureExtract.log",
            "snappyHexMesh.log",
            "checkMesh.log",
        ] {
            assert!(log_dir.join(name).is_file(), "missing {name}");
        }
        assert!(!log_dir.join("simpleFoam.log").exists());
        assert!(!log_dir.join("foamToVTK.log").exists());

        let events = sink.0.lock().expect("poisoned").clone();
        assert!(events.iter().any(|ev| matches!(
            ev,
            ProgressEvent::StageFinished {
                stage: Stage::CfdMesh,
                ..
            }
        )));
    }

    /// Transient runs explicitly export only the last time from `foamToVTK`
    /// (`-latestTime`) as ESI v2312 legacy ASCII VTK (`-legacy`).
    #[test]
    fn transient_run_exports_only_the_latest_time() {
        let dir = temp_dir();
        let (ctx, _sink) = recording_ctx();
        let runner = FakeRunner::new(None);
        let result = run_case_with(&plan(1, true), dir.path(), &ctx, &runner)
            .expect("transient run succeeds");

        let commands = runner.commands();
        let expected_export = export_command(dir.path());
        assert_eq!(
            commands,
            vec![
                "blockMesh",
                "surfaceFeatureExtract",
                "snappyHexMesh -overwrite",
                "checkMesh",
                "pimpleFoam",
                expected_export.as_str(),
            ]
        );
        let export = commands
            .iter()
            .find(|command| command.starts_with("foamToVTK"))
            .expect("foamToVTK command recorded");
        assert!(export.contains("-latestTime"), "{export}");
        assert!(export.contains("-ascii"), "{export}");
        assert!(
            export.contains("-legacy"),
            "foamToVTK must request legacy VTK output (ESI v2312 default is XML): {export}"
        );
        assert!(
            export.contains(&format!("-case '{}'", dir.path().display())),
            "foamToVTK must name the case explicitly: {export}"
        );
        assert!(result.iterations > 0);
        assert!(!result.final_time.is_empty());
        assert!(dir.path().join("logs/openfoam/foamToVTK.log").is_file());
    }

    /// The export command pins ESI v2312's legacy ASCII writer for the latest
    /// time and passes the case path as a single-quoted shell argument.
    #[test]
    fn foam_to_vtk_command_selects_legacy_ascii_latest_time() {
        let command = foam_to_vtk_command(Path::new("/tmp/case dir"));
        assert_eq!(
            command,
            "foamToVTK -case '/tmp/case dir' -ascii -latestTime -legacy"
        );
    }

    /// Parallel runs sequence decomposePar → mpirun → reconstructPar, retry
    /// mpirun with --oversubscribe on a slot error, and keep the same logs.
    #[test]
    fn parallel_run_retries_mpirun_with_oversubscribe_and_reconstructs() {
        let dir = temp_dir();
        let (ctx, _sink) = recording_ctx();
        let runner = FakeRunner::new(None);
        let result = run_case_with(&plan(4, false), dir.path(), &ctx, &runner)
            .expect("parallel run succeeds");

        let commands = runner.commands();
        let expected_export = export_command(dir.path());
        assert_eq!(
            commands,
            vec![
                "blockMesh",
                "surfaceFeatureExtract",
                "snappyHexMesh -overwrite",
                "checkMesh",
                "decomposePar -force",
                "mpirun -np 4 simpleFoam -parallel",
                "mpirun --oversubscribe -np 4 simpleFoam -parallel",
                "reconstructPar -latestTime",
                expected_export.as_str(),
            ]
        );
        assert_eq!(result.check_mesh, parse_check_mesh(CHECK_CLEAN).unwrap());
        assert_eq!(
            result.iterations,
            crate::log_parser::parse_solver_log(SOLVER_LOG).iterations
        );
        assert!(dir.path().join("logs/openfoam/decomposePar.log").is_file());
        assert!(
            dir.path()
                .join("logs/openfoam/reconstructPar.log")
                .is_file()
        );
        assert!(dir.path().join("logs/openfoam/simpleFoam.log").is_file());
    }

    /// A failing step aborts the run with an error naming the step and its
    /// log path.
    #[test]
    fn failing_step_names_the_step_and_log_path() {
        let dir = temp_dir();
        let (ctx, _sink) = recording_ctx();
        let runner = FakeRunner::new(Some("snappyHexMesh"));
        // FakeRunner only fails on mpirun; wrap to fail on snappyHexMesh.
        struct FailSnappy(FakeRunner);
        impl CommandRunner for FailSnappy {
            fn run(
                &self,
                cwd: &Path,
                cmd: &str,
                ctx: &RunContext,
                on_line: &mut dyn FnMut(&str),
            ) -> Result<ProcessOutput, ProcessError> {
                if cmd.starts_with("snappyHexMesh") {
                    on_line("snappy failed");
                    return Err(ProcessError::Failed {
                        label: "snappyHexMesh".to_owned(),
                        code: Some(1),
                        signal: None,
                        tail: "snappy failed".to_owned(),
                    });
                }
                self.0.run(cwd, cmd, ctx, on_line)
            }
        }
        let _ = runner;
        let err = run_case_with(
            &plan(1, false),
            dir.path(),
            &ctx,
            &FailSnappy(FakeRunner::new(None)),
        )
        .expect_err("snappy failure");
        match &err {
            CfdError::RunStep {
                step,
                log_path,
                message,
            } => {
                assert_eq!(step, "snappyHexMesh");
                assert!(
                    log_path.ends_with("logs/openfoam/snappyHexMesh.log"),
                    "{log_path}"
                );
                assert!(message.contains("snappy failed"));
            }
            other => panic!("expected RunStep, got {other:?}"),
        }
        // The log file with the captured text was written before failing.
        let text = std::fs::read_to_string(dir.path().join("logs/openfoam/snappyHexMesh.log"))
            .expect("log written");
        assert!(text.contains("snappy failed"));
        // The steps after the failure did not run.
        assert!(!dir.path().join("logs/openfoam/checkMesh.log").exists());
    }

    /// Steady convergence compares the last iteration's residuals against
    /// the tolerance; transient runs count as converged on completion.
    #[test]
    fn convergence_uses_last_residuals_against_tolerance() {
        let steady = plan(1, false);
        let transient = plan(1, true);
        let log = crate::log_parser::parse_solver_log(SOLVER_LOG);
        let (_, converged_loose, time) = solver_outcome(&log, SOLVER_LOG, &steady, 10.0);
        let (_, converged_tight, _) = solver_outcome(&log, SOLVER_LOG, &steady, 1.0e-300);
        assert!(converged_loose, "all residuals are below 10");
        assert!(!converged_tight, "the residuals are above 1e-300");
        assert_eq!(time, "3", "last Time = value of the canned solveFoam log");
        let (_, converged_transient, _) = solver_outcome(&log, SOLVER_LOG, &transient, 1.0e-300);
        assert!(converged_transient, "transient runs converge on completion");
    }

    /// Builds a unit-cube `GeometryModel`: six square faces (ids 1–6), two
    /// triangles each, outward oriented.
    fn cube_model() -> fema_geometry::GeometryModel {
        use fema_core::Vec3;
        use fema_geometry::model::GeoFace;

        let corners: [Vec3; 8] = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 1.0],
            [1.0, 1.0, 1.0],
            [0.0, 1.0, 1.0],
        ];
        let quads: [(u32, [usize; 4]); 6] = [
            (1, [0, 3, 2, 1]), // z = 0 (normal -z)
            (2, [4, 5, 6, 7]), // z = 1 (+z)
            (3, [0, 1, 5, 4]), // y = 0 (-y)
            (4, [2, 3, 7, 6]), // y = 1 (+y)
            (5, [0, 4, 7, 3]), // x = 0 (-x)
            (6, [1, 2, 6, 5]), // x = 1 (+x)
        ];
        let faces = quads
            .into_iter()
            .map(|(id, corner_ids)| GeoFace {
                id,
                area: 1.0,
                positions: corner_ids.iter().map(|&i| corners[i]).collect(),
                triangles: vec![[0, 1, 2], [0, 2, 3]],
                adjacent_volumes: vec![1],
            })
            .collect();
        fema_geometry::GeometryModel {
            source: std::path::PathBuf::from("geometry.stl"),
            bbox: fema_core::Aabb {
                min: [0.0, 0.0, 0.0],
                max: [1.0, 1.0, 1.0],
            },
            faces,
            volumes: vec![1],
            edges: Vec::new(),
            vertices: Vec::new(),
        }
    }

    /// Acceptance (test-openfoam): the unit-cube-part external laminar
    /// steady case runs end-to-end through `run_case` (blockMesh →
    /// surfaceFeatureExtract → snappyHexMesh → checkMesh → simpleFoam →
    /// foamToVTK), populating `CfdRunInfo` and leaving VTK files behind.
    #[test]
    #[cfg_attr(
        not(feature = "test-openfoam"),
        ignore = "requires openfoam: enable feature test-openfoam"
    )]
    fn external_laminar_steady_runs_end_to_end() {
        use fema_core::case::Case;
        use fema_core::tools::ToolPaths;

        let _ = fema_testkit::require_tool(fema_core::Tool::OpenFoam);
        let ctx = fema_core::RunContext {
            progress: std::sync::Arc::new(fema_core::progress::NullSink),
            cancel: fema_core::CancelToken::new(),
            tools: ToolPaths::detect(),
        };

        let case = Case::from_toml_str(
            r#"
[case]
name = "unit-cube-cfd"
analysis = "cfd.incompressible.steady"

[geometry]
file = "geometry.stl"

[groups]
part = { faces = [1, 2, 3, 4, 5, 6] }

[cfd]
type = "external"
fluid = "air"
turbulence = "laminar"

[cfd.domain]
upstream = 0.5
downstream = 0.5
lateral = 0.5

[cfd.mesh]
background_size = 0.25
surface_level = [1, 1]

[solver]
iterations = 5

[[bc]]
type = "velocity_inlet"
velocity = [10.0, 0.0, 0.0]

[[bc]]
type = "pressure_outlet"
pressure = 0.0

[[bc]]
type = "wall"
group = "part"
"#,
        )
        .expect("gated case TOML parses");

        let geometry = cube_model();
        let domain = fema_core::Aabb {
            min: [-0.5, -0.5, -0.5],
            max: [1.5, 1.5, 1.5],
        };
        let bc = |i: usize| case.bcs[i].clone();
        let plan = CfdPlan {
            solver: "simpleFoam",
            compressible: false,
            transient: false,
            flow_direction: [1.0, 0.0, 0.0],
            domain,
            cells: crate::block_mesh::cells_for(&domain, 0.25),
            patches: vec![
                PatchPlan {
                    name: "inlet".to_owned(),
                    kind: PatchKind::Inlet,
                    faces: Vec::new(),
                    bc: Some(bc(0)),
                },
                PatchPlan {
                    name: "outlet".to_owned(),
                    kind: PatchKind::Outlet,
                    faces: Vec::new(),
                    bc: Some(bc(1)),
                },
                PatchPlan {
                    name: "sides".to_owned(),
                    kind: PatchKind::Symmetry,
                    faces: Vec::new(),
                    bc: None,
                },
                PatchPlan {
                    name: "part".to_owned(),
                    kind: PatchKind::Wall,
                    faces: vec![1, 2, 3, 4, 5, 6],
                    bc: Some(bc(2)),
                },
            ],
            fluid: plan(1, false).fluid,
            turbulence: fema_core::case::TurbulenceModel::Laminar,
            location_in_mesh: [1.25, 1.25, 1.25],
            reference: plan(1, false).reference,
            processes: 1,
        };

        let dir = temp_dir();
        crate::write_case(&plan, &case, &geometry, dir.path()).expect("case assembly");
        let info = run_case(&plan, dir.path(), &ctx).expect("end-to-end CFD run");

        assert!(info.check_mesh.cells > 0, "checkMesh summary populated");
        assert!(info.iterations > 0, "the solver ran");
        assert!(!info.final_time.is_empty());
        assert!(dir.path().join("logs/openfoam/checkMesh.log").is_file());
        assert!(dir.path().join("logs/openfoam/simpleFoam.log").is_file());
        assert!(dir.path().join("logs/openfoam/foamToVTK.log").is_file());
        assert!(dir.path().join("VTK").is_dir(), "foamToVTK wrote VTK files");
        // Real foamToVTK -legacy layout: the volume directly under `VTK/`
        // as `<case>_<time>.vtk`, each patch as `VTK/<patch>/<patch>_<time>.vtk`.
        let vtk_dir = dir.path().join("VTK");
        assert!(
            std::fs::read_dir(&vtk_dir)
                .expect("read VTK dir")
                .filter_map(|entry| entry.ok())
                .any(|entry| entry.path().is_file()
                    && entry.path().extension().is_some_and(|e| e == "vtk")),
            "the volume .vtk sits directly under VTK/"
        );
        let part_dir = vtk_dir.join("part");
        assert!(part_dir.is_dir(), "patch files live under VTK/<patch>/");
        assert!(
            std::fs::read_dir(&part_dir)
                .expect("read patch dir")
                .filter_map(|entry| entry.ok())
                .any(|entry| {
                    let path = entry.path();
                    let stem = path
                        .file_stem()
                        .and_then(|s| s.to_str())
                        .unwrap_or_default();
                    path.extension().is_some_and(|e| e == "vtk") && stem.starts_with("part_")
                }),
            "patch file stems are `<patch>_<time>`, not the bare patch name"
        );
        // And the import resolves the patches from that layout.
        let rs = crate::import_results(&plan, dir.path(), &info).expect("import real output");
        let fema_post::results::ResultMesh::Unstructured { patches, .. } = &rs.mesh else {
            panic!("CFD results carry an unstructured mesh");
        };
        assert!(
            patches.iter().any(|patch| patch.name == "part"),
            "the part patch must be imported from VTK/<patch>/<patch>_<time>.vtk"
        );
    }

    /// Acceptance (test-openfoam, M5-17): a small subsonic compressible case
    /// (rhoSimpleFoam, inlet 10 m/s air at 293.15 K ⇒ M ≈ 0.03, 5 iterations)
    /// assembled through `plan_case` + `write_case` runs end-to-end via
    /// `run_case`, producing parsed iterations and residuals without a fatal
    /// error.
    #[test]
    #[cfg_attr(
        not(feature = "test-openfoam"),
        ignore = "requires openfoam: enable feature test-openfoam"
    )]
    fn compressible_subsonic_steady_runs_end_to_end() {
        use fema_core::LoadedCase;
        use fema_core::case::Case;
        use fema_core::tools::ToolPaths;

        let _ = fema_testkit::require_tool(fema_core::Tool::OpenFoam);
        let case = Case::from_toml_str(
            r#"
[case]
name = "unit-cube-compressible"
analysis = "cfd.compressible.steady"

[geometry]
file = "geometry.stl"

[groups]
body = { faces = [1, 2, 3, 4, 5, 6] }

[cfd]
type = "external"
fluid = "air"
turbulence = "kOmegaSST"

[cfd.domain]
upstream = 0.5
downstream = 0.5
lateral = 0.5

[cfd.mesh]
background_size = 0.25
surface_level = [1, 1]

[solver]
iterations = 5

[[bc]]
type = "velocity_inlet"
velocity = [10.0, 0.0, 0.0]
temperature = 293.15

[[bc]]
type = "pressure_outlet"
pressure = 0.0

[[bc]]
type = "wall"
group = "body"
"#,
        )
        .expect("compressible smoke case TOML parses");
        let geometry = cube_model();
        let loaded = LoadedCase {
            case,
            path: std::path::PathBuf::from("cases/compressible-smoke.toml"),
            dir: std::path::PathBuf::from("cases"),
        };
        let plan = crate::plan_case(&loaded, &geometry).expect("compressible plan_case");
        assert_eq!(plan.solver, "rhoSimpleFoam");
        assert!(plan.compressible && !plan.transient);
        // Subsonic check: 10 m/s in 293.15 K air is M ≈ 0.03.
        let speed_of_sound = (plan.fluid.gamma * plan.fluid.r_specific * 293.15).sqrt();
        assert!(
            plan.reference.velocity / speed_of_sound < 0.1,
            "expected subsonic Mach number, got {}",
            plan.reference.velocity / speed_of_sound
        );

        let dir = temp_dir();
        crate::write_case(&plan, &loaded.case, &geometry, dir.path())
            .expect("compressible case assembly");
        let ctx = fema_core::RunContext {
            progress: std::sync::Arc::new(fema_core::progress::NullSink),
            cancel: fema_core::CancelToken::new(),
            tools: ToolPaths::detect(),
        };
        let info = run_case(&plan, dir.path(), &ctx).expect("compressible end-to-end run");

        assert!(info.check_mesh.cells > 0, "checkMesh summary populated");
        assert!(info.iterations > 0, "the solver ran");
        assert!(
            !info.residual_history.is_empty(),
            "solver residuals were parsed"
        );
        assert!(!info.final_time.is_empty());
        for log in [
            "logs/openfoam/blockMesh.log",
            "logs/openfoam/snappyHexMesh.log",
            "logs/openfoam/checkMesh.log",
            "logs/openfoam/rhoSimpleFoam.log",
            "logs/openfoam/foamToVTK.log",
        ] {
            assert!(
                dir.path().join(log).is_file(),
                "missing log {log} under {}",
                dir.path().display()
            );
        }
        assert!(dir.path().join("VTK").is_dir(), "foamToVTK wrote VTK files");
    }

    /// The slot-error detector catches mpirun's common messages.
    #[test]
    fn slot_error_detection() {
        assert!(mpirun_slot_error(
            "There are not enough slots available in the system to satisfy the 8 slots"
        ));
        assert!(mpirun_slot_error("use --oversubscribe to run anyway"));
        assert!(!mpirun_slot_error("blockMesh: success"));
    }
}
