//! Progress reporting, cooperative cancellation, and the per-run context.
//!
//! Both the CLI and the GUI observe long runs through [`ProgressSink`]; cancellation
//! is cooperative through [`CancelToken`]. Long loops must call
//! [`CancelToken::check`] (or [`RunContext::check`]) at least every ~100 ms of work.

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc;
use std::time::{Duration, Instant};

use serde::{Deserialize, Serialize};
use thiserror::Error;

use crate::tools::ToolPaths;

/// One analysis stage.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum Stage {
    /// Case file loading and validation.
    LoadCase,
    /// Geometry import (STEP/STL/MSH).
    Geometry,
    /// FEM/CFD mesh generation.
    Mesh,
    /// Finite element assembly.
    Assemble,
    /// Solving (linear, eigen, Newton, CFD plateau).
    Solve,
    /// Post-processing (strains, safety factors, probes).
    PostProcess,
    /// Writing VTK / report inputs.
    WriteResults,
    /// Rendering the report.
    Report,
    /// CFD case setup (dicts, decomposition).
    CfdSetup,
    /// CFD background mesh and snappy refinement.
    CfdMesh,
    /// CFD solver run.
    CfdSolve,
    /// CFD export (foamToVTK, forces).
    CfdExport,
}

impl Stage {
    /// Human-readable label, e.g. `"Load case"`.
    #[inline]
    #[must_use]
    pub fn label(&self) -> &'static str {
        match self {
            Stage::LoadCase => "Load case",
            Stage::Geometry => "Geometry",
            Stage::Mesh => "Mesh",
            Stage::Assemble => "Assemble",
            Stage::Solve => "Solve",
            Stage::PostProcess => "Post-process",
            Stage::WriteResults => "Write results",
            Stage::Report => "Report",
            Stage::CfdSetup => "CFD setup",
            Stage::CfdMesh => "CFD mesh",
            Stage::CfdSolve => "CFD solve",
            Stage::CfdExport => "CFD export",
        }
    }
}

/// Severity for [`ProgressEvent::Log`] lines.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum LogLevel {
    /// Internal detail, usually hidden in the GUI.
    Debug,
    /// Informational message from the run or a tool.
    Info,
    /// User-relevant problem that does not abort the run.
    Warn,
    /// Error message from the run or a tool.
    Error,
}

/// A single progress event emitted by the pipeline.
#[derive(Debug, Clone)]
pub enum ProgressEvent {
    /// A stage started.
    StageStarted {
        /// The stage that started.
        stage: Stage,
    },
    /// A stage finished.
    StageFinished {
        /// The stage that finished.
        stage: Stage,
        /// Wall time spent inside the stage.
        elapsed: Duration,
        /// Optional one-line summary (e.g. element count, final residual).
        summary: Option<String>,
    },
    /// Fine-grained progress within a stage.
    StageProgress {
        /// The stage making progress.
        stage: Stage,
        /// Estimated completion 0..=1, or `None` when not quantifiable.
        fraction: Option<f32>,
        /// Human-readable progress message.
        message: String,
    },
    /// A line of output from an external tool or an informational message.
    Log {
        /// Message severity.
        level: LogLevel,
        /// Where the line came from, e.g. `"gmsh"` or `"simpleFoam"`.
        source: String,
        /// The log line itself, without trailing newline.
        line: String,
    },
    /// Iterative-solver convergence data (CFD residuals, Newton residuals, Lanczos).
    Residuals {
        /// Iteration number (1-based).
        iteration: u64,
        /// Physical time [s] for transient analyses.
        time: Option<f64>,
        /// Named residual/quantity values (e.g. `("Ux", 1e-6)`), on the solver's own scale.
        values: Vec<(String, f64)>,
    },
}

/// Receives progress events during a run.
pub trait ProgressSink: Send + Sync {
    /// Handles one progress event.
    fn event(&self, ev: ProgressEvent);
}

/// Progress sink that discards every event.
#[derive(Debug, Clone, Copy, Default)]
pub struct NullSink;

impl ProgressSink for NullSink {
    fn event(&self, _ev: ProgressEvent) {}
}

/// Progress sink that forwards events to an mpsc channel (the GUI uses this).
///
/// Send errors, i.e. a dropped receiver, are ignored so a closed UI never
/// crashes a running analysis.
#[derive(Debug, Clone)]
pub struct ChannelSink(
    /// The channel every event is sent to.
    pub mpsc::Sender<ProgressEvent>,
);

impl ProgressSink for ChannelSink {
    fn event(&self, ev: ProgressEvent) {
        let _ = self.0.send(ev);
    }
}

/// Progress sink that emits events through [`tracing`] (the CLI default).
///
/// Stage start/finish milestones log at `info!`, everything else at `debug!`,
/// except [`ProgressEvent::Log`] events which keep their own [`LogLevel`].
#[derive(Debug, Clone, Copy, Default)]
pub struct TracingSink;

impl ProgressSink for TracingSink {
    fn event(&self, ev: ProgressEvent) {
        match ev {
            ProgressEvent::StageStarted { stage } => {
                tracing::info!(stage = stage.label(), "stage started");
            }
            ProgressEvent::StageFinished {
                stage,
                elapsed,
                summary,
            } => match summary.as_deref() {
                Some(summary) => {
                    tracing::info!(
                        stage = stage.label(),
                        elapsed_ms = elapsed.as_millis() as u64,
                        summary,
                        "stage finished"
                    );
                }
                None => {
                    tracing::info!(
                        stage = stage.label(),
                        elapsed_ms = elapsed.as_millis() as u64,
                        "stage finished"
                    );
                }
            },
            ProgressEvent::StageProgress {
                stage,
                fraction,
                message,
            } => {
                tracing::debug!(stage = stage.label(), ?fraction, "{message}");
            }
            ProgressEvent::Log {
                level,
                source,
                line,
            } => match level {
                LogLevel::Debug => tracing::debug!(source = source.as_str(), "{line}"),
                LogLevel::Info => tracing::info!(source = source.as_str(), "{line}"),
                LogLevel::Warn => tracing::warn!(source = source.as_str(), "{line}"),
                LogLevel::Error => tracing::error!(source = source.as_str(), "{line}"),
            },
            ProgressEvent::Residuals {
                iteration,
                time,
                values,
            } => {
                tracing::debug!(
                    iteration,
                    ?time,
                    n_values = values.len(),
                    values = format_residuals(&values),
                    "residuals"
                );
            }
        }
    }
}

/// Formats residual `(field, value)` pairs for logging, e.g.
/// `"Ux=1e-6, Uy=2.5e-7"`.
///
/// The values are the actual residuals of the solver, on its own scale.
#[must_use]
pub fn format_residuals(values: &[(String, f64)]) -> String {
    values
        .iter()
        .map(|(field, value)| format!("{field}={value:e}"))
        .collect::<Vec<_>>()
        .join(", ")
}

/// Error returned when an operation was cancelled through a [`CancelToken`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Error)]
#[error("operation cancelled")]
pub struct Cancelled;

/// Cooperative cancellation token; clones share the same state.
#[derive(Debug, Clone, Default)]
pub struct CancelToken(Arc<AtomicBool>);

impl CancelToken {
    /// Creates a token in the not-cancelled state.
    #[inline]
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Marks the token as cancelled; all clones observe this immediately.
    #[inline]
    pub fn cancel(&self) {
        self.0.store(true, Ordering::SeqCst);
    }

    /// Returns whether the token has been cancelled.
    #[inline]
    #[must_use]
    pub fn is_cancelled(&self) -> bool {
        self.0.load(Ordering::SeqCst)
    }

    /// Returns `Err(Cancelled)` if the token was cancelled, `Ok(())` otherwise.
    #[inline]
    pub fn check(&self) -> Result<(), Cancelled> {
        if self.is_cancelled() {
            Err(Cancelled)
        } else {
            Ok(())
        }
    }
}

/// Per-run services: progress reporting, cancellation and detected tool paths.
///
/// Clones share the same cancellation token and the same `Arc`'d sink, so the
/// whole pipeline plus any spawned threads can observe one cancellation.
#[derive(Clone)]
pub struct RunContext {
    /// Sink receiving all progress events.
    pub progress: Arc<dyn ProgressSink>,
    /// Cooperative cancellation token for long-running work.
    pub cancel: CancelToken,
    /// Paths of external tools (contracts §7).
    pub tools: ToolPaths,
}

impl RunContext {
    /// Creates a context with a [`NullSink`], a fresh [`CancelToken`] and
    /// [`ToolPaths::detect()`].
    #[must_use]
    pub fn new_silent() -> Self {
        Self {
            progress: Arc::new(NullSink),
            cancel: CancelToken::new(),
            tools: ToolPaths::detect(),
        }
    }

    /// Runs `f` as a stage, emitting `StageStarted` before and
    /// `StageFinished { elapsed }` after the closure.
    pub fn stage<T>(&self, stage: Stage, f: impl FnOnce() -> T) -> T {
        self.stage_with_summary(stage, move || (f(), None))
    }

    /// Like [`RunContext::stage`], but the closure returns an optional summary
    /// reported in the `StageFinished` event (e.g. `"6 tets"` or the final residual).
    pub fn stage_with_summary<T>(
        &self,
        stage: Stage,
        f: impl FnOnce() -> (T, Option<String>),
    ) -> T {
        self.progress.event(ProgressEvent::StageStarted { stage });
        let start = Instant::now();
        let (result, summary) = f();
        let elapsed = start.elapsed();
        self.progress.event(ProgressEvent::StageFinished {
            stage,
            elapsed,
            summary,
        });
        result
    }

    /// Reports a log line from the run or from an external tool.
    pub fn log(&self, level: LogLevel, source: &str, line: impl Into<String>) {
        self.progress.event(ProgressEvent::Log {
            level,
            source: source.to_owned(),
            line: line.into(),
        });
    }

    /// Reports fine-grained progress within a stage.
    pub fn progress(&self, stage: Stage, fraction: Option<f32>, msg: impl Into<String>) {
        self.progress.event(ProgressEvent::StageProgress {
            stage,
            fraction,
            message: msg.into(),
        });
    }

    /// Cancels the run; every clone of the context observes it.
    #[inline]
    pub fn cancel(&self) {
        self.cancel.cancel();
    }

    /// Returns whether the run has been cancelled.
    #[inline]
    #[must_use]
    pub fn is_cancelled(&self) -> bool {
        self.cancel.is_cancelled()
    }

    /// Returns `Err(Cancelled)` if the run has been cancelled.
    #[inline]
    pub fn check(&self) -> Result<(), Cancelled> {
        self.cancel.check()
    }
}

// Compile-time assertion: `RunContext` and all sinks must be `Send + Sync`.
const fn assert_send_sync<T: ?Sized + Send + Sync>() {}
const _: () = {
    assert_send_sync::<RunContext>();
    assert_send_sync::<Arc<dyn ProgressSink>>();
    assert_send_sync::<NullSink>();
    assert_send_sync::<ChannelSink>();
    assert_send_sync::<TracingSink>();
    assert_send_sync::<CancelToken>();
};

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::Mutex;

    /// Records every event so tests can assert order and content.
    struct RecordingSink(Mutex<Vec<ProgressEvent>>);

    impl ProgressSink for RecordingSink {
        fn event(&self, ev: ProgressEvent) {
            self.0.lock().expect("recording sink poisoned").push(ev);
        }
    }

    fn ctx(sink: &Arc<RecordingSink>) -> RunContext {
        RunContext {
            progress: sink.clone(),
            cancel: CancelToken::new(),
            tools: ToolPaths::default(),
        }
    }

    #[test]
    fn stage_reports_started_then_finished_with_elapsed() {
        let sink = Arc::new(RecordingSink(Mutex::new(Vec::new())));
        let ctx = ctx(&sink);

        ctx.stage(Stage::Solve, || {
            std::thread::sleep(Duration::from_millis(5))
        });
        let events = sink.0.lock().expect("recording sink poisoned").clone();
        assert_eq!(events.len(), 2, "expected exactly Started then Finished");
        assert!(
            matches!(
                events[0],
                ProgressEvent::StageStarted {
                    stage: Stage::Solve
                }
            ),
            "first event must be StageStarted"
        );
        assert!(
            matches!(
                events[1],
                ProgressEvent::StageFinished {
                    stage: Stage::Solve,
                    ..
                }
            ),
            "second event must be StageFinished, got {:?}",
            events[1]
        );
        let Some(ProgressEvent::StageFinished {
            stage,
            elapsed,
            summary,
        }) = events.into_iter().nth(1)
        else {
            panic!("second event must be StageFinished");
        };
        assert_eq!(stage, Stage::Solve);
        assert_eq!(summary, None);
        // Tolerance: elapsed must cover the whole 5 ms sleep (never less).
        assert!(
            elapsed >= Duration::from_millis(5),
            "elapsed {elapsed:?} shorter than the closure's 5 ms sleep"
        );
    }

    #[test]
    fn stage_with_summary_reports_summary_and_returns_value() {
        let sink = Arc::new(RecordingSink(Mutex::new(Vec::new())));
        let ctx = ctx(&sink);

        let n = ctx.stage_with_summary(Stage::Mesh, || {
            let (n, summary) = (6usize, Some("6 tets".to_owned()));
            (n, summary)
        });

        assert_eq!(n, 6);
        let events = sink.0.lock().expect("recording sink poisoned").clone();
        assert_eq!(events.len(), 2);
        assert!(
            matches!(
                events[0],
                ProgressEvent::StageStarted { stage: Stage::Mesh }
            ),
            "first event must be StageStarted"
        );
        let Some(ProgressEvent::StageFinished { summary, .. }) = events.into_iter().last() else {
            panic!("second event must be StageFinished");
        };
        assert_eq!(summary.as_deref(), Some("6 tets"));
    }

    #[test]
    fn cloned_cancel_tokens_share_state() {
        let token = CancelToken::new();
        let clone = token.clone();

        assert!(!token.is_cancelled());
        assert_eq!(clone.check(), Ok(()));

        token.cancel();

        assert!(clone.is_cancelled(), "clone must observe the cancellation");
        assert_eq!(clone.check(), Err(Cancelled));
        assert!(token.check().is_err());
    }

    #[test]
    fn channel_sink_ignores_dropped_receiver() {
        let (tx, rx) = mpsc::channel::<ProgressEvent>();
        drop(rx);
        let sink = ChannelSink(tx);
        // Must not panic even though the receiver is gone.
        sink.event(ProgressEvent::StageStarted { stage: Stage::Mesh });
        sink.event(ProgressEvent::Log {
            level: LogLevel::Info,
            source: "gmsh".to_owned(),
            line: "done".to_owned(),
        });
    }

    #[test]
    fn tracing_sink_handles_every_event_kind() {
        let sink = &TracingSink as &dyn ProgressSink;
        sink.event(ProgressEvent::StageStarted {
            stage: Stage::LoadCase,
        });
        sink.event(ProgressEvent::StageFinished {
            stage: Stage::LoadCase,
            elapsed: Duration::from_millis(12),
            summary: Some("case.toml loaded".to_owned()),
        });
        sink.event(ProgressEvent::StageProgress {
            stage: Stage::Solve,
            fraction: Some(0.5),
            message: "halfway".to_owned(),
        });
        sink.event(ProgressEvent::Log {
            level: LogLevel::Warn,
            source: "gmsh".to_owned(),
            line: "degenerate element ignored".to_owned(),
        });
        sink.event(ProgressEvent::Residuals {
            iteration: 7,
            time: Some(0.5),
            values: vec![("Ux".to_owned(), 1.0e-6)],
        });
    }

    #[test]
    fn residual_values_are_formatted_with_their_field_names() {
        let formatted = format_residuals(&[("Ux".to_owned(), 1.0e-6), ("Uy".to_owned(), 2.5e-7)]);
        assert!(formatted.contains("Ux"), "field name missing: {formatted}");
        assert!(formatted.contains("1e-6"), "value missing: {formatted}");
        assert!(formatted.contains("Uy"), "field name missing: {formatted}");
        assert!(formatted.contains("2.5e-7"), "value missing: {formatted}");
    }

    #[test]
    fn tracing_sink_logs_the_residual_values() {
        let subscriber = CapturingSubscriber::default();

        let sink = TracingSink;
        tracing::subscriber::with_default(subscriber.clone(), || {
            // Rebuild the callsite interest cache: without it the global
            // level filter stays at `off` and no event is ever emitted.
            tracing::callsite::rebuild_interest_cache();
            sink.event(ProgressEvent::Residuals {
                iteration: 3,
                time: Some(0.25),
                values: vec![("Ux".to_owned(), 1.0e-6), ("Uy".to_owned(), 2.5e-7)],
            });
        });

        let logged = subscriber
            .logged
            .lock()
            .expect("captured events poisoned")
            .clone()
            .join("\n");
        assert!(
            logged.contains("Ux"),
            "the residual field name must be logged: {logged}"
        );
        assert!(
            logged.contains("1e-6"),
            "the residual value must be logged: {logged}"
        );
        assert!(
            logged.contains("Uy"),
            "the residual field name must be logged: {logged}"
        );
        assert!(
            logged.contains("2.5e-7"),
            "the residual value must be logged: {logged}"
        );
    }

    /// Subscriber that records the fields of every event it sees.
    #[derive(Clone, Default)]
    struct CapturingSubscriber {
        /// One string per event, with all its fields.
        logged: Arc<Mutex<Vec<String>>>,
    }

    impl tracing::Subscriber for CapturingSubscriber {
        fn enabled(&self, _metadata: &tracing::Metadata<'_>) -> bool {
            true
        }

        fn new_span(&self, _span: &tracing::span::Attributes<'_>) -> tracing::Id {
            tracing::Id::from_u64(1)
        }

        fn record(&self, _span: &tracing::Id, _values: &tracing::span::Record<'_>) {}

        fn record_follows_from(&self, _span: &tracing::Id, _follows: &tracing::Id) {}

        fn event(&self, event: &tracing::Event<'_>) {
            let mut visitor = FieldVisitor(String::new());
            event.record(&mut visitor);
            self.logged
                .lock()
                .expect("captured events poisoned")
                .push(visitor.0);
        }

        fn enter(&self, _span: &tracing::Id) {}

        fn exit(&self, _span: &tracing::Id) {}
    }

    /// Records every field of an event as `name=value` pairs.
    struct FieldVisitor(String);

    impl tracing::field::Visit for FieldVisitor {
        fn record_debug(&mut self, field: &tracing::field::Field, value: &dyn std::fmt::Debug) {
            use std::fmt::Write;
            let _ = write!(self.0, "{}={:?} ", field.name(), value);
        }
    }

    #[test]
    fn stage_labels_are_human_readable() {
        assert_eq!(Stage::LoadCase.label(), "Load case");
        assert_eq!(Stage::CfdMesh.label(), "CFD mesh");
        assert_eq!(Stage::WriteResults.label(), "Write results");
    }

    #[test]
    fn empty_stage_elapsed_is_tiny() {
        let sink = Arc::new(RecordingSink(Mutex::new(Vec::new())));
        let ctx = ctx(&sink);
        ctx.stage(Stage::Assemble, || ());
        let events = sink.0.lock().expect("recording sink poisoned").clone();
        let Some(ProgressEvent::StageFinished { elapsed, .. }) = events.into_iter().last() else {
            panic!("second event must be StageFinished");
        };
        assert!(
            elapsed < Duration::from_millis(100),
            "empty closure must not take long, got {elapsed:?}"
        );
    }
}
