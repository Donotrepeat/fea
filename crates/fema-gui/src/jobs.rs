//! Background jobs, progress streaming and cooperative cancellation — task M4-16.
//!
//! A job runs the shared pipeline (or geometry import) on a plain
//! [`std::thread`], never touching [`AppState`](crate::state::AppState). The
//! worker only sends [`JobEvent`]s over a [`crossbeam_channel`] channel; the
//! egui frame loop drains that channel in [`poll`] and applies the events to
//! the state (single writer). The worker's [`RunContext`] uses a reporter sink
//! that maps [`fema_core::progress::ProgressEvent`]s to [`JobEvent::Stage`],
//! [`JobEvent::Progress`] and [`JobEvent::Log`] messages, and shares the job's
//! [`CancelToken`] so the log panel's Cancel button (or Ctrl+C in the app
//! shell) stops the run cooperatively. External subprocesses are killed by
//! `fema_core::process` when the token fires.
//!
//! Only one job runs at a time: [`start`] refuses a second start while
//! [`JobState::kind`] is `Some` and surfaces the refusal through
//! [`JobState::toast`]. [`start_report_image`] runs the "Use in report"
//! variant of [`JobKind::Report`]: it embeds a captured viewport PNG into an
//! existing results directory and regenerates the report there instead of
//! re-running the pipeline.

use std::path::{Path, PathBuf};
use std::sync::Arc;

use crossbeam_channel::{Receiver, Sender, TryRecvError, unbounded};
use egui::Context as EguiContext;

use fema_core::Mesh;
use fema_core::progress::{
    CancelToken, LogLevel, ProgressEvent, ProgressSink, RunContext, Stage, format_residuals,
};
use fema_core::tools::ToolPaths;
use fema_geometry::GeometryModel;
use fema_pipeline::{PipelineError, RunOptions, StopAfter};
use fema_post::{MeshQualityReport, ResultsDir, Summary};

use crate::state::{AppState, DisplayMode};

/// What kind of background job is running (M4-16).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum JobKind {
    /// Run the pipeline's mesh stage only (`StopAfter::Mesh`).
    Mesh,
    /// Run the analysis pipeline.
    Solve,
    /// Run the pipeline/report generation.
    Report,
    /// Import the case's geometry model.
    ImportGeometry,
}

impl JobKind {
    /// Human-readable job name for the progress/log panel.
    #[must_use]
    pub fn label(self) -> &'static str {
        match self {
            Self::Mesh => "Mesh",
            Self::Solve => "Solve",
            Self::Report => "Report",
            Self::ImportGeometry => "Import geometry",
        }
    }

    /// Short lower-case slug used in worker thread names.
    fn slug(self) -> &'static str {
        match self {
            Self::Mesh => "mesh",
            Self::Solve => "solve",
            Self::Report => "report",
            Self::ImportGeometry => "import-geometry",
        }
    }
}

/// Maximum number of live residual records retained by [`JobState`]
/// (oldest records are dropped first).
pub const MAX_JOB_RESIDUALS: usize = 2000;

/// One residual-history entry including transient time:
/// `(iteration, time, values)` (additive W10-16).
pub type ResidualHistoryEntry = (u64, Option<f64>, Vec<(String, f64)>);

/// One live residual event applied to [`JobState`] during a running job
/// (task M5-19; additive).
#[derive(Debug, Clone, PartialEq)]
pub struct ResidualPoint {
    /// Iteration number (1-based).
    pub iteration: u64,
    /// Physical time [s] for transient analyses, when reported.
    pub time: Option<f64>,
    /// Named residual values in solver order.
    pub values: Vec<(String, f64)>,
}

/// Event sent from a job thread to the egui frame loop.
#[derive(Debug, Clone)]
pub enum JobEvent {
    /// A pipeline stage started.
    Stage(Stage),
    /// Fine-grained progress line within the current stage.
    Progress {
        /// Human-readable progress message.
        message: String,
        /// Estimated completion of the stage in `0.0..=1.0`, when known.
        fraction: Option<f32>,
    },
    /// A log line for the log panel.
    Log {
        /// Severity of the line.
        level: LogLevel,
        /// Source label (e.g. `"fema"`, `"gmsh"`, `"simpleFoam"`).
        source: String,
        /// The message itself.
        line: String,
    },
    /// Parsed iterative-solver residuals for live logging/plotting (task
    /// M5-19, additive).
    Residuals {
        /// Iteration number (1-based).
        iteration: u64,
        /// Physical time [s] for transient analyses, when reported.
        time: Option<f64>,
        /// Named residual values in solver order.
        values: Vec<(String, f64)>,
    },
    /// The job finished; always the last event on the channel.
    Done(JobResult),
}

/// Terminal outcome of a background job.
#[derive(Debug, Clone)]
pub enum JobResult {
    /// The job completed and produced output to install into the app state.
    Completed(Box<JobOutput>),
    /// The job stopped because its cancellation token was armed.
    Cancelled,
    /// The job failed with a user-facing message.
    Failed(String),
}

/// Outputs computed on the job thread and installed by the frame loop.
#[derive(Debug, Clone, Default)]
pub struct JobOutput {
    /// Results directory written by a pipeline job.
    pub results_dir: Option<PathBuf>,
    /// Tet10 mesh read back from the results directory.
    pub mesh: Option<Arc<Mesh>>,
    /// Mesh-quality report returned by the pipeline.
    pub quality: Option<MeshQualityReport>,
    /// Analysis summary returned by the pipeline (`summary.json` content).
    pub summary: Option<Summary>,
    /// Geometry model produced by an [`JobKind::ImportGeometry`] job.
    pub geometry: Option<Arc<GeometryModel>>,
}

/// Payload of a [`JobKind::Report`] job that regenerates the report from an
/// existing results directory with a fresh embedded viewport image (the
/// "Use in report" action, M4-25): instead of re-running the pipeline, the
/// worker only writes the PNG and re-renders the report
/// ([`crate::export::use_in_report_with_context`]).
#[derive(Debug, Clone)]
struct ReportImageJob {
    /// Captured viewport PNG (owned copy — no GUI state crosses the border).
    png: Vec<u8>,
    /// Loaded results directory to embed the image into.
    results_dir: PathBuf,
}

/// State of the background job system (contracts §16 `jobs: JobState`).
#[derive(Debug, Clone)]
pub struct JobState {
    /// Kind of the currently running job, `None` when idle.
    pub kind: Option<JobKind>,
    /// Latest progress line and fraction (`0.0..=1.0`).
    pub progress: Option<(String, f32)>,
    /// Cooperative cancellation token of the running job.
    pub cancel: Arc<CancelToken>,
    /// Events sent by the running job thread.
    pub events: Receiver<JobEvent>,
    /// Pipeline stage currently in progress, when reported.
    pub stage: Option<Stage>,
    /// Transient user-facing message (a refused start or a failed job); the
    /// log panel shows it as a toast until dismissed or the next start.
    pub toast: Option<String>,
    /// Live residual records of the current or most recent job (task M5-19,
    /// additive; capped at [`MAX_JOB_RESIDUALS`], oldest dropped first).
    pub residuals: Vec<ResidualPoint>,
    /// egui context used by the worker to wake the UI when events arrive.
    repaint: Option<EguiContext>,
}

impl Default for JobState {
    fn default() -> Self {
        let (_tx, rx) = unbounded();
        Self {
            kind: None,
            progress: None,
            cancel: Arc::new(CancelToken::new()),
            events: rx,
            stage: None,
            toast: None,
            residuals: Vec::new(),
            repaint: None,
        }
    }
}

impl JobState {
    /// `true` while a job is running (from [`start`] until its `Done` event is
    /// applied).
    #[must_use]
    pub fn is_busy(&self) -> bool {
        self.kind.is_some()
    }

    /// Arms the running job's cooperative cancellation token (no-op when
    /// idle).
    pub fn cancel(&self) {
        if self.is_busy() {
            self.cancel.cancel();
        }
    }

    /// Remembers the egui context so the next job thread requests a repaint
    /// whenever it emits an event.
    pub fn attach_repaint(&mut self, ctx: &EguiContext) {
        self.repaint = Some(ctx.clone());
    }

    /// Resets the per-job fields after the terminal event.
    fn finish(&mut self) {
        self.kind = None;
        self.progress = None;
        self.stage = None;
        self.cancel = Arc::new(CancelToken::new());
    }

    /// Appends one live residual record, keeping only the last
    /// [`MAX_JOB_RESIDUALS`] records.
    pub fn record_residual(
        &mut self,
        iteration: u64,
        time: Option<f64>,
        values: Vec<(String, f64)>,
    ) {
        self.residuals.push(ResidualPoint {
            iteration,
            time,
            values,
        });
        if self.residuals.len() > MAX_JOB_RESIDUALS {
            let drop = self.residuals.len() - MAX_JOB_RESIDUALS;
            self.residuals.drain(0..drop);
        }
    }

    /// Live residual history in the [`crate::plots::residual_plot`] shape:
    /// `(iteration, named residuals)` pairs, oldest first. This plotting
    /// projection intentionally drops `time`; the retained
    /// [`ResidualPoint`] records in [`JobState::residuals`] (and
    /// [`JobState::residual_history_with_time`]) preserve it for transient
    /// runs (W10-16).
    #[must_use]
    pub fn residual_history(&self) -> Vec<(u64, Vec<(String, f64)>)> {
        self.residuals
            .iter()
            .map(|record| (record.iteration, record.values.clone()))
            .collect()
    }

    /// Additive W10-16 accessor: live residual history including the
    /// transient physical time, oldest first.
    #[must_use]
    pub fn residual_history_with_time(&self) -> Vec<ResidualHistoryEntry> {
        self.residuals
            .iter()
            .map(|record| (record.iteration, record.time, record.values.clone()))
            .collect()
    }

    /// Additive W10-16 accessor: the retained residual records themselves
    /// (iteration, optional transient time and named values), oldest first.
    #[must_use]
    pub fn residual_records(&self) -> &[ResidualPoint] {
        &self.residuals
    }
}

/// Reporter sink forwarding pipeline progress events into the job channel.
struct EventSink {
    tx: Sender<JobEvent>,
    repaint: Option<EguiContext>,
}

impl EventSink {
    /// Sends one event and wakes the UI, ignoring a closed receiver.
    fn send(&self, event: JobEvent) {
        if self.tx.send(event).is_ok()
            && let Some(ctx) = &self.repaint
        {
            ctx.request_repaint();
        }
    }
}

impl ProgressSink for EventSink {
    fn event(&self, ev: ProgressEvent) {
        match ev {
            ProgressEvent::StageStarted { stage } => self.send(JobEvent::Stage(stage)),
            ProgressEvent::StageFinished {
                stage,
                elapsed,
                summary,
            } => {
                let elapsed_s = elapsed.as_secs_f64();
                let line = match summary {
                    Some(summary) => {
                        format!("{} finished in {elapsed_s:.2}s: {summary}", stage.label())
                    }
                    None => format!("{} finished in {elapsed_s:.2}s", stage.label()),
                };
                self.send(JobEvent::Log {
                    level: LogLevel::Info,
                    source: "fema".to_owned(),
                    line,
                });
                self.send(JobEvent::Progress {
                    message: format!("{} finished", stage.label()),
                    fraction: Some(1.0),
                });
            }
            ProgressEvent::StageProgress {
                stage: _,
                fraction,
                message,
            } => self.send(JobEvent::Progress { message, fraction }),
            ProgressEvent::Log {
                level,
                source,
                line,
            } => self.send(JobEvent::Log {
                level,
                source,
                line,
            }),
            ProgressEvent::Residuals {
                iteration,
                time,
                values,
            } => self.send(JobEvent::Residuals {
                iteration,
                time,
                values,
            }),
        }
    }
}

/// Data moved into the worker thread (owned copies only — no GUI state).
struct Worker {
    kind: JobKind,
    case_path: PathBuf,
    opts: RunOptions,
    tools: ToolPaths,
    cancel: Arc<CancelToken>,
    tx: Sender<JobEvent>,
    repaint: Option<EguiContext>,
    /// Set only by [`start_report_image`]: turns a [`JobKind::Report`] job
    /// into a report regeneration from existing results instead of a full
    /// pipeline run.
    report_image: Option<ReportImageJob>,
}

impl Worker {
    /// Runs the job to completion and always terminates with a `Done` event.
    fn run(self) {
        // Deterministic tests: pause at a test-installed barrier before
        // touching the cancellation token or pipeline (no-op in production
        // and when no test gate targets this case path).
        #[cfg(test)]
        test_gate::wait_at_start(&self.case_path);
        let sink = Arc::new(EventSink {
            tx: self.tx,
            repaint: self.repaint,
        });
        let progress: Arc<dyn ProgressSink> = Arc::clone(&sink) as Arc<dyn ProgressSink>;
        let ctx = RunContext {
            progress,
            cancel: (*self.cancel).clone(),
            tools: self.tools,
        };
        let result = if ctx.is_cancelled() {
            JobResult::Cancelled
        } else {
            match self.kind {
                JobKind::ImportGeometry => run_geometry_import(&self.case_path, &ctx),
                JobKind::Mesh | JobKind::Solve | JobKind::Report => match self.report_image {
                    Some(report) => run_report_regeneration(report, &ctx),
                    None => run_pipeline(self.kind, &self.case_path, &self.opts, &ctx),
                },
            }
        };
        sink.send(JobEvent::Done(result));
    }
}

/// Deterministic test barrier for job workers (W9-9).
///
/// `start` spawns the worker before returning, so a test that immediately
/// cancels or starts a second job could race with a worker that already
/// finished. A gated test installs a one-shot barrier for its unique case
/// path before `start`, waits for `entered`, performs the actions under
/// test while the worker is provably alive, then releases it.
///
/// `GateHandle` serializes gated tests through [`SERIAL`] and releases +
/// clears the barrier on drop (poison-safe), so a panicking test cannot
/// leave another test's worker blocked or a stale gate behind.
#[cfg(test)]
mod test_gate {
    use std::path::{Path, PathBuf};
    use std::sync::mpsc::{self, Receiver, Sender};
    use std::sync::{Mutex, MutexGuard};
    use std::time::Duration;

    struct Gate {
        case_path: PathBuf,
        entered_tx: Sender<()>,
        release_rx: Receiver<()>,
    }

    static GATE: Mutex<Option<Gate>> = Mutex::new(None);
    static SERIAL: Mutex<()> = Mutex::new(());

    /// Test-owned barrier handle; dropping it releases the worker and
    /// removes any unconsumed gate.
    pub(crate) struct GateHandle {
        _serial: MutexGuard<'static, ()>,
        entered_rx: Receiver<()>,
        release_tx: Option<Sender<()>>,
    }

    impl GateHandle {
        /// Installs a barrier matching `case_path` (the next worker for that
        /// exact case pauses before running the job).
        pub(crate) fn install(case_path: &Path) -> Self {
            let serial = SERIAL
                .lock()
                .unwrap_or_else(|poisoned| poisoned.into_inner());
            let (entered_tx, entered_rx) = mpsc::channel();
            let (release_tx, release_rx) = mpsc::channel();
            {
                let mut slot = GATE.lock().unwrap_or_else(|poisoned| poisoned.into_inner());
                *slot = Some(Gate {
                    case_path: case_path.to_path_buf(),
                    entered_tx,
                    release_rx,
                });
            }
            Self {
                _serial: serial,
                entered_rx,
                release_tx: Some(release_tx),
            }
        }

        /// Blocks until the target worker has reached the barrier (proving it
        /// is alive and paused) or panics after a timeout.
        pub(crate) fn wait_until_entered(&self) {
            self.entered_rx
                .recv_timeout(Duration::from_secs(5))
                .expect("job worker did not reach the test gate within 5s");
        }

        /// Releases the worker from the barrier.
        pub(crate) fn release(&mut self) {
            if let Some(tx) = self.release_tx.take() {
                let _ = tx.send(());
            }
        }
    }

    impl Drop for GateHandle {
        fn drop(&mut self) {
            // Always release a waiting worker, even on panic.
            self.release();
            let mut slot = GATE.lock().unwrap_or_else(|poisoned| poisoned.into_inner());
            *slot = None;
        }
    }

    /// Called at the start of [`super::Worker::run`] in tests. Takes the gate
    /// when it targets this worker's case path, signals entry and waits for
    /// release; a closed release channel (test panicked) also continues.
    pub(crate) fn wait_at_start(case_path: &Path) {
        let gate = {
            let mut slot = GATE.lock().unwrap_or_else(|poisoned| poisoned.into_inner());
            match slot.as_ref() {
                Some(gate) if gate.case_path.as_path() == case_path => slot.take(),
                _ => None,
            }
        };
        if let Some(gate) = gate {
            let _ = gate.entered_tx.send(());
            let _ = gate.release_rx.recv();
        }
    }
}

/// Runs one pipeline job on `case_path`; maps cancellation to
/// [`JobResult::Cancelled`].
fn run_pipeline(kind: JobKind, case_path: &Path, opts: &RunOptions, ctx: &RunContext) -> JobResult {
    let mut run_opts = opts.clone();
    if kind == JobKind::Mesh {
        run_opts.stop_after = StopAfter::Mesh;
    }
    match fema_pipeline::run(case_path, &run_opts, ctx) {
        Ok(outcome) => {
            if ctx.is_cancelled() {
                return JobResult::Cancelled;
            }
            let results_dir = outcome.results_dir;
            // CFD results store an unstructured mesh (not a Tet10 FEM mesh):
            // `read_mesh` only reads Tet10 meshes, so skip it for that kind
            // and let `load_results` load the `ResultSet` (including the
            // unstructured mesh and patches) on the GUI thread.
            let unstructured = ResultsDir::open(&results_dir)
                .and_then(|dir| dir.read_manifest())
                .is_ok_and(|manifest| {
                    manifest.mesh_kind == fema_post::store::MESH_KIND_UNSTRUCTURED
                });
            let mesh = if unstructured {
                None
            } else {
                match ResultsDir::open(&results_dir).and_then(|dir| dir.read_mesh()) {
                    Ok(mesh) => Some(Arc::new(mesh)),
                    Err(err) if kind == JobKind::Mesh => {
                        return JobResult::Failed(format!(
                            "reading mesh from {} failed: {err}",
                            results_dir.display()
                        ));
                    }
                    Err(err) => {
                        ctx.log(
                            LogLevel::Warn,
                            "results",
                            format!("reading mesh from {} failed: {err}", results_dir.display()),
                        );
                        None
                    }
                }
            };
            if ctx.is_cancelled() {
                return JobResult::Cancelled;
            }
            JobResult::Completed(Box::new(JobOutput {
                results_dir: Some(results_dir),
                mesh,
                quality: outcome.quality,
                summary: outcome.summary,
                geometry: None,
            }))
        }
        Err(err) => {
            if ctx.is_cancelled() || matches!(err, PipelineError::Cancelled(_)) {
                JobResult::Cancelled
            } else {
                JobResult::Failed(err.to_string())
            }
        }
    }
}

/// Imports the geometry file of the case at `case_path` (no pipeline run).
fn run_geometry_import(case_path: &Path, ctx: &RunContext) -> JobResult {
    let loaded = match fema_core::LoadedCase::load(case_path) {
        Ok(loaded) => loaded,
        Err(err) => {
            return if ctx.is_cancelled() {
                JobResult::Cancelled
            } else {
                JobResult::Failed(format!(
                    "loading case {} failed: {err}",
                    case_path.display()
                ))
            };
        }
    };
    if ctx.is_cancelled() {
        return JobResult::Cancelled;
    }
    let work_dir = loaded.results_dir().join("geometry");
    match fema_geometry::load_geometry(&loaded.case.geometry, &loaded.dir, &work_dir, ctx) {
        Ok(model) => {
            if ctx.is_cancelled() {
                return JobResult::Cancelled;
            }
            JobResult::Completed(Box::new(JobOutput {
                geometry: Some(Arc::new(model)),
                ..JobOutput::default()
            }))
        }
        Err(err) => {
            if ctx.is_cancelled() {
                JobResult::Cancelled
            } else {
                JobResult::Failed(err.to_string())
            }
        }
    }
}

/// Regenerates the report of an existing results directory with a fresh
/// embedded viewport image (the "Use in report" job, M4-25): writes the PNG
/// under `report/images/` and re-renders the report without re-running the
/// pipeline. The completion log line names the regenerated report path.
fn run_report_regeneration(job: ReportImageJob, ctx: &RunContext) -> JobResult {
    match crate::export::use_in_report_with_context(&job.results_dir, &job.png, ctx) {
        Ok(report) => {
            if ctx.is_cancelled() {
                return JobResult::Cancelled;
            }
            ctx.log(
                LogLevel::Info,
                "report",
                format!(
                    "regenerated report {} (viewport image embedded)",
                    report.display()
                ),
            );
            // No pipeline outputs: the results are already loaded; the
            // report files were refreshed on disk.
            JobResult::Completed(Box::default())
        }
        Err(err) => {
            if ctx.is_cancelled() {
                JobResult::Cancelled
            } else {
                JobResult::Failed(err.to_string())
            }
        }
    }
}

/// Starts a background job on `case_path` and installs its event receiver in
/// `state.jobs`.
///
/// Refuses when another job is already running (only one job at a time): the
/// error message is returned and mirrored into [`JobState::toast`]. On success
/// the job's kind, a progress placeholder and a fresh cancellation token are
/// installed; the worker owns no GUI state and only sends [`JobEvent`]s that
/// [`poll`] applies on the frame loop.
///
/// For [`JobKind::Mesh`], `opts.stop_after` is forced to [`StopAfter::Mesh`];
/// the other pipeline kinds pass `opts` through to `fema_pipeline::run`.
/// [`JobKind::ImportGeometry`] loads the case's geometry file instead of
/// running the pipeline.
///
/// # Errors
/// Returns the refusal message when a job is already running, or when the
/// worker thread cannot be spawned.
pub fn start(
    kind: JobKind,
    case_path: &Path,
    opts: &RunOptions,
    state: &mut AppState,
) -> Result<(), String> {
    if let Some(running) = state.jobs.kind {
        let message = format!(
            "a {} job is already running — cancel it before starting {}",
            running.label(),
            kind.label()
        );
        state.jobs.toast = Some(message.clone());
        state.push_log(LogLevel::Warn, "jobs", message.clone());
        return Err(message);
    }

    let (tx, rx) = unbounded();
    let cancel = Arc::new(CancelToken::new());
    install_job(
        kind,
        case_path.display().to_string(),
        rx,
        Arc::clone(&cancel),
        state,
    );

    let worker = Worker {
        kind,
        case_path: case_path.to_path_buf(),
        opts: opts.clone(),
        tools: state.tools.clone(),
        cancel,
        tx,
        repaint: state.jobs.repaint.clone(),
        report_image: None,
    };
    spawn_worker(worker, state)
}

/// Starts a background [`JobKind::Report`] job that embeds a fresh viewport
/// PNG into the loaded results directory's report and regenerates the report
/// (the "Use in report" action, M4-25). The capture itself stays on the UI
/// thread (it renders through the shared offscreen renderer); the PNG write
/// and the Typst report rendering happen on the worker so the UI never
/// freezes. On completion the log panel records the regenerated report path.
///
/// # Errors
/// Returns the refusal message when `png` is empty, a job is already
/// running, or the worker thread cannot be spawned.
pub fn start_report_image(
    png: Vec<u8>,
    results_dir: &Path,
    state: &mut AppState,
) -> Result<(), String> {
    if png.is_empty() {
        let message = "the viewport image is empty; nothing to use in the report".to_owned();
        state.jobs.toast = Some(message.clone());
        state.push_log(LogLevel::Warn, "jobs", message.clone());
        return Err(message);
    }
    if let Some(running) = state.jobs.kind {
        let message = format!(
            "a {} job is already running — cancel it before starting {}",
            running.label(),
            JobKind::Report.label()
        );
        state.jobs.toast = Some(message.clone());
        state.push_log(LogLevel::Warn, "jobs", message.clone());
        return Err(message);
    }

    let (tx, rx) = unbounded();
    let cancel = Arc::new(CancelToken::new());
    let subject = format!("{} (viewport image)", results_dir.display());
    install_job(JobKind::Report, subject, rx, Arc::clone(&cancel), state);

    let worker = Worker {
        kind: JobKind::Report,
        // The stored case inside the results directory is what the report
        // regeneration reads; keep it for the worker's log/test paths.
        case_path: results_dir.join("case.toml"),
        opts: RunOptions::default(),
        tools: state.tools.clone(),
        cancel,
        tx,
        repaint: state.jobs.repaint.clone(),
        report_image: Some(ReportImageJob {
            png,
            results_dir: results_dir.to_path_buf(),
        }),
    };
    spawn_worker(worker, state)
}

/// Installs a freshly started job into [`JobState`] (single writer: the
/// frame loop) and logs the start line.
fn install_job(
    kind: JobKind,
    subject: String,
    events: Receiver<JobEvent>,
    cancel: Arc<CancelToken>,
    state: &mut AppState,
) {
    state.jobs.kind = Some(kind);
    state.jobs.progress = Some((format!("{} ...", kind.label()), 0.0));
    state.jobs.stage = None;
    state.jobs.toast = None;
    state.jobs.residuals.clear();
    state.jobs.cancel = cancel;
    state.jobs.events = events;
    state.push_log(
        LogLevel::Info,
        "jobs",
        format!("starting {} job for {subject}", kind.label()),
    );
}

/// Spawns `worker` and maps a spawn failure to the refused-start state.
fn spawn_worker(worker: Worker, state: &mut AppState) -> Result<(), String> {
    let kind = worker.kind;
    let spawn = std::thread::Builder::new()
        .name(format!("fema-job-{}", kind.slug()))
        .spawn(move || worker.run());
    if let Err(err) = spawn {
        let message = format!("could not start {} job: {err}", kind.label());
        state.jobs.finish();
        state.jobs.toast = Some(message.clone());
        state.push_log(LogLevel::Error, "jobs", message.clone());
        return Err(message);
    }
    Ok(())
}

/// Drains all pending job events and applies them to `state`.
///
/// Call once per frame from the egui loop (the frame loop is the single
/// writer of `AppState`). Returns `true` when at least one event was applied,
/// so the caller can request a repaint. If a job thread disappears without
/// sending [`JobEvent::Done`] (e.g. a panic), the job is failed and cleared
/// instead of leaving [`JobState::is_busy`] stuck.
pub fn poll(state: &mut AppState) -> bool {
    let events = state.jobs.events.clone();
    let mut applied = false;
    loop {
        match events.try_recv() {
            Ok(event) => {
                apply_event(state, event);
                applied = true;
            }
            Err(TryRecvError::Empty) => break,
            Err(TryRecvError::Disconnected) => {
                if state.jobs.is_busy() {
                    let kind = state.jobs.kind.map_or("background", JobKind::label);
                    apply_event(
                        state,
                        JobEvent::Done(JobResult::Failed(format!(
                            "{kind} job thread ended without reporting a result"
                        ))),
                    );
                    applied = true;
                }
                break;
            }
        }
    }
    applied
}

/// Applies one job event to the shared state (the frame-loop side of the
/// single-writer contract).
pub fn apply_event(state: &mut AppState, event: JobEvent) {
    match event {
        JobEvent::Stage(stage) => {
            state.jobs.stage = Some(stage);
            state.jobs.progress = Some((format!("{} ...", stage.label()), 0.0));
        }
        JobEvent::Progress { message, fraction } => {
            let previous = state.jobs.progress.as_ref().map_or(0.0, |(_, f)| *f);
            let fraction = fraction.unwrap_or(previous).clamp(0.0, 1.0);
            state.jobs.progress = Some((message, fraction));
        }
        JobEvent::Log {
            level,
            source,
            line,
        } => state.push_log(level, source, line),
        JobEvent::Residuals {
            iteration,
            time,
            values,
        } => {
            let message = format!("iteration {iteration}: {}", format_residuals(&values));
            let previous = state.jobs.progress.as_ref().map_or(0.0, |(_, f)| *f);
            state.jobs.progress = Some((message.clone(), previous));
            state.push_log(LogLevel::Info, "cfd", message);
            state.jobs.record_residual(iteration, time, values);
        }
        JobEvent::Done(result) => apply_done(state, result),
    }
}

/// Applies a terminal result: installs outputs and bumps `scene_version`,
/// or records a failure/cancellation without touching derived state.
fn apply_done(state: &mut AppState, result: JobResult) {
    let kind = state.jobs.kind;
    match result {
        JobResult::Completed(output) => {
            let output = *output;
            let mut scene_changed = false;
            if let Some(geometry) = output.geometry {
                state.geometry = Some(geometry);
                state.view.display = DisplayMode::Geometry;
                scene_changed = true;
            }
            if let Some(mesh) = output.mesh {
                state.mesh = Some(mesh);
                state.view.display = DisplayMode::Mesh;
                scene_changed = true;
            }
            if let Some(quality) = output.quality {
                state.quality = Some(quality);
                scene_changed = true;
            }
            if scene_changed {
                state.touch_scene();
            }
            // Only full analysis runs write a result set; a mesh-only run
            // has no manifest/summary, so `load_results` is not attempted.
            if let Some(results_dir) = &output.results_dir
                && matches!(kind, Some(JobKind::Solve | JobKind::Report))
                && let Err(err) = crate::results_view::load_results(results_dir, state)
            {
                let message = format!(
                    "results from {} could not be loaded: {err}",
                    results_dir.display()
                );
                state.push_log(LogLevel::Error, "results", message.clone());
                state.jobs.toast = Some(message);
            }
            if let Some(kind) = kind {
                state.push_log(
                    LogLevel::Info,
                    "jobs",
                    format!("{} job finished", kind.label()),
                );
            }
        }
        JobResult::Cancelled => {
            let label = kind.map_or("background", JobKind::label);
            state.push_log(LogLevel::Info, "jobs", format!("{label} job cancelled"));
        }
        JobResult::Failed(message) => {
            state.push_log(LogLevel::Error, "jobs", message.clone());
            state.jobs.toast = Some(message);
        }
    }
    state.jobs.finish();
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeMap;
    use std::time::{Duration, Instant};

    use fema_core::case::{BcSpec, LoadSpec};
    use fema_geometry::write_msh_tet10;
    use fema_pipeline::RunOptions;
    use fema_testkit::box_mesh::{BoxMeshSpec, box_mesh, face};
    use fema_testkit::cases::{face_group, isotropic_material, structural_case};
    use tempfile::TempDir;

    use super::test_gate::GateHandle;
    use super::*;

    /// Writes a tiny pre-meshed unit box (decision D8 — no gmsh needed) and a
    /// structurally valid case TOML referencing it. Returns the case path.
    fn write_mesh_case(dir: &TempDir) -> PathBuf {
        let groups = BTreeMap::from([
            ("clamp".to_owned(), face_group(&[face::XMIN])),
            ("tip".to_owned(), face_group(&[face::XMAX])),
        ]);
        let mut case = structural_case(
            "job-box",
            groups,
            vec![isotropic_material(
                "steel",
                Vec::new(),
                210.0e9,
                0.3,
                7850.0,
            )],
            vec![BcSpec::Fixed {
                group: "clamp".to_owned(),
            }],
            vec![LoadSpec::Force {
                group: "tip".to_owned(),
                vector: [0.0, 0.0, -100.0],
            }],
        );
        case.geometry.file = PathBuf::from("box.msh");
        let mesh = box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 1.0, 1.0],
            divisions: [2, 2, 2],
        });
        write_msh_tet10(&mesh, &dir.path().join("box.msh")).expect("write box.msh");
        let path = dir.path().join("case.toml");
        std::fs::write(&path, case.to_toml_string().expect("serialize case"))
            .expect("write case.toml");
        path
    }

    /// Polls `poll` until the job is idle or `timeout` elapses.
    fn poll_until_idle(state: &mut AppState, timeout: Duration) {
        let deadline = Instant::now() + timeout;
        loop {
            poll(state);
            if !state.jobs.is_busy() {
                return;
            }
            assert!(
                Instant::now() < deadline,
                "job did not finish within {timeout:?}"
            );
            std::thread::sleep(Duration::from_millis(2));
        }
    }

    #[test]
    fn mesh_job_runs_in_background_and_populates_state() {
        let dir = TempDir::new().expect("tempdir");
        let case_path = write_mesh_case(&dir);
        let mut state = AppState::for_tests();
        let version_before = state.scene_version;

        start(
            JobKind::Mesh,
            &case_path,
            &RunOptions::default(),
            &mut state,
        )
        .expect("start mesh job");
        assert!(state.jobs.is_busy(), "job is active right after start");
        assert_eq!(state.jobs.kind, Some(JobKind::Mesh));

        poll_until_idle(&mut state, Duration::from_secs(15));

        assert!(state.jobs.kind.is_none(), "job state cleared on Done");
        assert!(state.jobs.progress.is_none());
        assert!(
            !state.jobs.cancel.is_cancelled(),
            "cancel token must be clean after a successful job"
        );
        let mesh = state.mesh.as_ref().expect("mesh populated on Done");
        assert_eq!(mesh.n_tets(), 48, "2×2×2 box = 48 Kuhn tets");
        let quality = state.quality.as_ref().expect("quality populated on Done");
        assert_eq!(quality.n_tets, 48);
        assert!(
            state.scene_version > version_before,
            "Done bumps scene_version"
        );
        assert_eq!(state.view.display, DisplayMode::Mesh);
        assert!(
            state.results.is_none(),
            "mesh-only runs write no result set"
        );
        assert!(
            state
                .log
                .iter()
                .any(|line| line.source == "jobs" && line.text.contains("finished")),
            "log records the job completion: {:?}",
            state.log
        );
    }

    #[test]
    fn immediate_cancel_reports_cancelled_and_leaves_state_unchanged() {
        let dir = TempDir::new().expect("tempdir");
        let case_path = write_mesh_case(&dir);
        let mut state = AppState::for_tests();
        let version_before = state.scene_version;

        let mut gate = GateHandle::install(&case_path);
        start(
            JobKind::Mesh,
            &case_path,
            &RunOptions::default(),
            &mut state,
        )
        .expect("start mesh job");
        // Deterministic: the worker is provably alive and paused at the
        // gate, so `cancel()` cannot race with a finished worker.
        gate.wait_until_entered();
        state.jobs.cancel();
        assert!(state.jobs.cancel.is_cancelled(), "token armed by cancel");
        gate.release();

        let events = state.jobs.events.clone();
        let deadline = Instant::now() + Duration::from_secs(15);
        loop {
            match events.try_recv() {
                Ok(JobEvent::Done(result)) => {
                    assert!(
                        matches!(&result, JobResult::Cancelled),
                        "expected Done(Cancelled), got {result:?}"
                    );
                    apply_event(&mut state, JobEvent::Done(result));
                    break;
                }
                Ok(event) => apply_event(&mut state, event),
                Err(TryRecvError::Empty) => {
                    assert!(
                        Instant::now() < deadline,
                        "cancelled job did not finish within 15s"
                    );
                    std::thread::sleep(Duration::from_millis(2));
                }
                Err(TryRecvError::Disconnected) => {
                    panic!("job thread ended without sending Done(Cancelled)")
                }
            }
        }

        assert!(state.jobs.kind.is_none());
        assert!(
            !state.jobs.cancel.is_cancelled(),
            "cancel token is reset clean after cancellation"
        );
        assert!(state.mesh.is_none(), "cancelled job must not populate mesh");
        assert!(state.quality.is_none());
        assert!(state.results.is_none());
        assert!(state.geometry.is_none());
        assert_eq!(
            state.scene_version, version_before,
            "cancelled job must not bump scene_version"
        );
        assert!(
            state.log.iter().any(|line| line.text.contains("cancelled")),
            "log records the cancellation"
        );
    }

    #[test]
    fn import_geometry_job_populates_geometry() {
        let dir = TempDir::new().expect("tempdir");
        let case_path = write_mesh_case(&dir);
        let mut state = AppState::for_tests();
        let version_before = state.scene_version;

        start(
            JobKind::ImportGeometry,
            &case_path,
            &RunOptions::default(),
            &mut state,
        )
        .expect("start geometry import");
        poll_until_idle(&mut state, Duration::from_secs(15));

        assert!(state.geometry.is_some(), "geometry populated on Done");
        assert!(state.scene_version > version_before);
        assert_eq!(state.view.display, DisplayMode::Geometry);
    }

    #[test]
    fn residual_events_are_retained_capped_and_logged() {
        let mut state = AppState::for_tests();
        for iteration in 1..=(MAX_JOB_RESIDUALS as u64 + 5) {
            apply_event(
                &mut state,
                JobEvent::Residuals {
                    iteration,
                    time: None,
                    values: vec![("p".to_owned(), 1.0 / iteration as f64)],
                },
            );
        }
        assert_eq!(state.jobs.residuals.len(), MAX_JOB_RESIDUALS);
        assert_eq!(
            state.jobs.residuals.first().map(|record| record.iteration),
            Some(6),
            "the oldest five events were dropped first"
        );
        assert_eq!(
            state.jobs.residuals.last().map(|record| record.iteration),
            Some(MAX_JOB_RESIDUALS as u64 + 5)
        );
        let history = state.jobs.residual_history();
        assert_eq!(history.len(), MAX_JOB_RESIDUALS);
        assert!(history.iter().all(|(_, values)| values[0].0 == "p"));
        assert!(
            state
                .log
                .iter()
                .any(|line| line.source == "cfd" && line.text.contains("iteration"))
        );
    }

    /// W10-16: a transient `ProgressEvent::Residuals` keeps its physical time
    /// all the way through the `EventSink` -> `JobEvent` -> `JobState`
    /// residual history, while the residual plot projection stays compatible.
    #[test]
    fn event_sink_preserves_transient_residual_time() {
        let (tx, rx) = unbounded();
        let sink = EventSink { tx, repaint: None };
        ProgressSink::event(
            &sink,
            ProgressEvent::Residuals {
                iteration: 3,
                time: Some(0.75),
                values: vec![("Ux".to_owned(), 1.0e-2), ("p".to_owned(), 2.0e-3)],
            },
        );
        let event = rx.try_recv().expect("sink forwarded the residual event");
        match &event {
            JobEvent::Residuals {
                iteration,
                time,
                values,
            } => {
                assert_eq!(*iteration, 3);
                assert_eq!(*time, Some(0.75), "time crosses EventSink unchanged");
                assert_eq!(values.len(), 2);
            }
            other => panic!("expected Residuals event, got {other:?}"),
        }

        let mut state = AppState::for_tests();
        apply_event(&mut state, event);
        assert_eq!(state.jobs.residuals.len(), 1);
        assert_eq!(state.jobs.residuals[0].iteration, 3);
        assert_eq!(state.jobs.residuals[0].time, Some(0.75));
        assert_eq!(
            state.jobs.residual_history_with_time(),
            vec![(3, Some(0.75), state.jobs.residuals[0].values.clone())]
        );
        assert_eq!(
            state.jobs.residual_history(),
            vec![(3, state.jobs.residuals[0].values.clone())],
            "plot projection remains (iteration, values)"
        );
        assert_eq!(state.jobs.residual_records()[0].time, Some(0.75));
    }

    #[test]
    fn second_start_while_busy_is_refused() {
        let dir = TempDir::new().expect("tempdir");
        let case_path = write_mesh_case(&dir);
        let mut state = AppState::for_tests();

        let mut gate = GateHandle::install(&case_path);
        start(
            JobKind::Mesh,
            &case_path,
            &RunOptions::default(),
            &mut state,
        )
        .expect("first start");
        // The first worker is alive and paused, so the refusal is tested
        // against a provably running job rather than a scheduling race.
        gate.wait_until_entered();
        let err = start(
            JobKind::Solve,
            &case_path,
            &RunOptions::default(),
            &mut state,
        )
        .expect_err("second concurrent start must be refused");
        assert!(err.contains("already running"), "message: {err}");
        assert_eq!(
            state.jobs.kind,
            Some(JobKind::Mesh),
            "first job stays active"
        );
        assert!(state.jobs.toast.is_some(), "refusal is a toast");

        state.jobs.cancel();
        gate.release();
        poll_until_idle(&mut state, Duration::from_secs(15));
        assert!(state.jobs.kind.is_none());
    }
}
