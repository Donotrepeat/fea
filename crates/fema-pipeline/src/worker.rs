//! Isolated pipeline worker protocol.
//!
//! The GUI can run pipeline jobs in a child process so an out-of-memory kill
//! (systemd-oomd or the kernel) only takes down the worker, not the GUI and
//! its terminal multiplexer. The child is selected by
//! [`WORKER_ENV`] and reads a [`WorkerRequest`] from the JSON file named by
//! [`REQUEST_ENV`]. It writes one [`WorkerMessage`] JSON object per line to
//! stdout; the final line is always [`WorkerMessage::Result`].

use std::io::{Read, Write};
use std::path::Path;
use std::sync::{Arc, Mutex};
use std::time::Duration;

use fema_core::progress::{LogLevel, ProgressEvent, ProgressSink, RunContext, Stage};
use fema_post::{CheckMeshSummary, MeshQualityReport, Summary};
use serde::{Deserialize, Serialize};

use crate::{PipelineError, RunOptions, RunOutcome};

/// Environment variable that switches a fema binary into worker mode.
pub const WORKER_ENV: &str = "FEMA_PIPELINE_WORKER";
/// Environment variable holding the request JSON path.
pub const REQUEST_ENV: &str = "FEMA_PIPELINE_WORKER_REQUEST";
/// Wire protocol version.
pub const PROTOCOL_VERSION: u32 = 1;

/// Request passed from the GUI to a pipeline worker process.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct WorkerRequest {
    /// Protocol version, must equal [`PROTOCOL_VERSION`].
    pub protocol: u32,
    /// Case file to run.
    pub case_path: std::path::PathBuf,
    /// Pipeline options.
    pub options: RunOptions,
}

/// One NDJSON message emitted by the worker.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum WorkerMessage {
    /// A stage started.
    StageStarted {
        /// Stage.
        stage: Stage,
    },
    /// A stage finished.
    StageFinished {
        /// Stage.
        stage: Stage,
        /// Elapsed wall seconds.
        elapsed_s: f64,
        /// Optional summary.
        summary: Option<String>,
    },
    /// Fine-grained progress.
    StageProgress {
        /// Stage.
        stage: Stage,
        /// Completion fraction.
        fraction: Option<f32>,
        /// Message.
        message: String,
    },
    /// Log line.
    Log {
        /// Level.
        level: LogLevel,
        /// Source label.
        source: String,
        /// Text.
        line: String,
    },
    /// Residual event.
    Residuals {
        /// Iteration.
        iteration: u64,
        /// Physical time.
        time: Option<f64>,
        /// Named values.
        values: Vec<(String, f64)>,
    },
    /// Terminal result event.
    Result {
        /// Whether the run succeeded.
        ok: bool,
        /// Error text on failure.
        error: Option<String>,
        /// Results directory on success.
        results_dir: Option<std::path::PathBuf>,
        /// Summary on success.
        summary: Option<Box<Summary>>,
        /// Mesh quality report on success.
        quality: Option<Box<MeshQualityReport>>,
        /// CFD checkMesh summary on success.
        check_mesh: Option<CheckMeshSummary>,
        /// Completed stage times `(stage, seconds)`.
        stage_times: Vec<(Stage, f64)>,
    },
}

impl WorkerMessage {
    /// Converts a pipeline progress event into a wire message.
    #[must_use]
    pub fn from_progress(ev: ProgressEvent) -> Self {
        match ev {
            ProgressEvent::StageStarted { stage } => Self::StageStarted { stage },
            ProgressEvent::StageFinished {
                stage,
                elapsed,
                summary,
            } => Self::StageFinished {
                stage,
                elapsed_s: elapsed.as_secs_f64(),
                summary,
            },
            ProgressEvent::StageProgress {
                stage,
                fraction,
                message,
            } => Self::StageProgress {
                stage,
                fraction,
                message,
            },
            ProgressEvent::Log {
                level,
                source,
                line,
            } => Self::Log {
                level,
                source,
                line,
            },
            ProgressEvent::Residuals {
                iteration,
                time,
                values,
            } => Self::Residuals {
                iteration,
                time,
                values,
            },
        }
    }

    /// Converts a wire message back into a pipeline progress event, if it is
    /// a progress event (i.e. not a terminal `Result`).
    #[must_use]
    pub fn to_progress(&self) -> Option<ProgressEvent> {
        Some(match self {
            Self::StageStarted { stage } => ProgressEvent::StageStarted { stage: *stage },
            Self::StageFinished {
                stage,
                elapsed_s,
                summary,
            } => ProgressEvent::StageFinished {
                stage: *stage,
                elapsed: Duration::from_secs_f64(*elapsed_s),
                summary: summary.clone(),
            },
            Self::StageProgress {
                stage,
                fraction,
                message,
            } => ProgressEvent::StageProgress {
                stage: *stage,
                fraction: *fraction,
                message: message.clone(),
            },
            Self::Log {
                level,
                source,
                line,
            } => ProgressEvent::Log {
                level: *level,
                source: source.clone(),
                line: line.clone(),
            },
            Self::Residuals {
                iteration,
                time,
                values,
            } => ProgressEvent::Residuals {
                iteration: *iteration,
                time: *time,
                values: values.clone(),
            },
            Self::Result { .. } => return None,
        })
    }
}

/// Terminal payload extracted from [`WorkerMessage::Result`].
#[derive(Debug, Clone, Default)]
pub struct WorkerResult {
    /// Success flag.
    pub ok: bool,
    /// Error text on failure.
    pub error: Option<String>,
    /// Results directory on success.
    pub results_dir: Option<std::path::PathBuf>,
    /// Summary on success.
    pub summary: Option<Summary>,
    /// Mesh quality report on success.
    pub quality: Option<MeshQualityReport>,
    /// CFD check mesh summary on success.
    pub check_mesh: Option<CheckMeshSummary>,
    /// Completed stage times.
    pub stage_times: Vec<(Stage, f64)>,
}

/// Sink that serialises every event as one NDJSON line.
struct WireSink {
    out: Mutex<Box<dyn Write + Send>>,
}

impl WireSink {
    fn write_message(&self, msg: &WorkerMessage) {
        if let Ok(mut out) = self.out.lock()
            && serde_json::to_writer(&mut *out, msg).is_ok()
        {
            let _ = out.write_all(b"\n");
            let _ = out.flush();
        }
    }
}

impl ProgressSink for WireSink {
    fn event(&self, ev: ProgressEvent) {
        self.write_message(&WorkerMessage::from_progress(ev));
    }
}

fn result_message_from_outcome(outcome: RunOutcome) -> WorkerMessage {
    WorkerMessage::Result {
        ok: true,
        error: None,
        results_dir: Some(outcome.results_dir),
        summary: outcome.summary.map(Box::new),
        quality: outcome.quality.map(Box::new),
        check_mesh: outcome.check_mesh,
        stage_times: outcome
            .stage_times
            .into_iter()
            .map(|(stage, elapsed)| (stage, elapsed.as_secs_f64()))
            .collect(),
    }
}

fn result_message_from_error(err: &PipelineError) -> WorkerMessage {
    WorkerMessage::Result {
        ok: false,
        error: Some(err.to_string()),
        results_dir: None,
        summary: None,
        quality: None,
        check_mesh: None,
        stage_times: Vec::new(),
    }
}

/// Runs a worker request, writing NDJSON events to `out`.
///
/// Returns `0` on success and `1` on failure (the failure is also reported
/// in the terminal `Result` message).
pub fn run_worker_request(
    request: &WorkerRequest,
    out: Box<dyn Write + Send>,
    ctx: &RunContext,
) -> i32 {
    let sink = Arc::new(WireSink {
        out: Mutex::new(out),
    });
    if request.protocol != PROTOCOL_VERSION {
        let err = PipelineError::Stage {
            stage: Stage::LoadCase,
            source: anyhow::anyhow!(
                "worker protocol mismatch: parent sent {}, worker speaks {}",
                request.protocol,
                PROTOCOL_VERSION
            ),
        };
        sink.write_message(&result_message_from_error(&err));
        return 1;
    }
    let worker_ctx = RunContext {
        progress: Arc::clone(&sink) as Arc<dyn ProgressSink>,
        ..ctx.clone()
    };
    match crate::run(&request.case_path, &request.options, &worker_ctx) {
        Ok(outcome) => {
            sink.write_message(&result_message_from_outcome(outcome));
            0
        }
        Err(err) => {
            sink.write_message(&result_message_from_error(&err));
            1
        }
    }
}

/// Worker-mode entry point called early by the `fema` and `fema-gui` binaries.
///
/// Reads the request path from [`REQUEST_ENV`], runs the pipeline and writes
/// NDJSON to stdout. Returns a process exit code.
pub fn run_from_env() -> i32 {
    let _ = tracing_subscriber::fmt()
        .with_env_filter(
            tracing_subscriber::EnvFilter::try_from_env("FEMA_LOG")
                .unwrap_or_else(|_| tracing_subscriber::EnvFilter::new("info")),
        )
        .with_writer(std::io::stderr)
        .try_init();
    let path = match std::env::var(REQUEST_ENV) {
        Ok(path) => path,
        Err(_) => {
            eprintln!("fema worker: {REQUEST_ENV} is not set");
            return 1;
        }
    };
    let mut text = String::new();
    if let Err(err) = std::fs::File::open(&path).and_then(|mut f| f.read_to_string(&mut text)) {
        eprintln!("fema worker: reading request {path} failed: {err}");
        return 1;
    }
    let request: WorkerRequest = match serde_json::from_str(&text) {
        Ok(request) => request,
        Err(err) => {
            eprintln!("fema worker: parsing request {path} failed: {err}");
            return 1;
        }
    };
    let ctx = RunContext::new_silent();
    run_worker_request(&request, Box::new(std::io::stdout()), &ctx)
}

/// Writes a request to `path` (used by the GUI launcher and tests).
///
/// # Errors
/// I/O or serialization errors.
pub fn write_request(path: &Path, request: &WorkerRequest) -> std::io::Result<()> {
    let text =
        serde_json::to_string(request).map_err(|err| std::io::Error::other(err.to_string()))?;
    std::fs::write(path, text)
}

#[cfg(test)]
mod tests {
    use fema_core::progress::NullSink;

    use super::*;

    #[test]
    fn progress_messages_round_trip() {
        let ev = ProgressEvent::Log {
            level: LogLevel::Warn,
            source: "solve".to_owned(),
            line: "hello".to_owned(),
        };
        let msg = WorkerMessage::from_progress(ev);
        let json = serde_json::to_string(&msg).expect("serialize");
        let back: WorkerMessage = serde_json::from_str(&json).expect("deserialize");
        match back.to_progress().expect("progress event") {
            ProgressEvent::Log {
                level,
                source,
                line,
            } => {
                assert_eq!(level, LogLevel::Warn);
                assert_eq!(source, "solve");
                assert_eq!(line, "hello");
            }
            other => panic!("unexpected event: {other:?}"),
        }
    }

    #[test]
    fn result_message_round_trips_with_error() {
        let msg = WorkerMessage::Result {
            ok: false,
            error: Some("boom".to_owned()),
            results_dir: None,
            summary: None,
            quality: None,
            check_mesh: None,
            stage_times: vec![(Stage::Solve, 1.5)],
        };
        let json = serde_json::to_string(&msg).expect("serialize");
        let back: WorkerMessage = serde_json::from_str(&json).expect("deserialize");
        assert!(matches!(back, WorkerMessage::Result { ok: false, .. }));
        assert!(back.to_progress().is_none());
    }

    #[test]
    fn worker_reports_protocol_mismatch() {
        let request = WorkerRequest {
            protocol: PROTOCOL_VERSION + 1,
            case_path: "/nonexistent/case.toml".into(),
            options: RunOptions::default(),
        };
        let buf = Arc::new(Mutex::new(Vec::<u8>::new()));
        struct SharedWriter(Arc<Mutex<Vec<u8>>>);
        impl Write for SharedWriter {
            fn write(&mut self, data: &[u8]) -> std::io::Result<usize> {
                self.0.lock().expect("lock").extend_from_slice(data);
                Ok(data.len())
            }
            fn flush(&mut self) -> std::io::Result<()> {
                Ok(())
            }
        }
        let ctx = RunContext {
            progress: Arc::new(NullSink),
            cancel: fema_core::CancelToken::new(),
            tools: fema_core::ToolPaths::default(),
        };
        let code = run_worker_request(&request, Box::new(SharedWriter(Arc::clone(&buf))), &ctx);
        assert_eq!(code, 1);
        let text = String::from_utf8(buf.lock().expect("lock").clone()).expect("utf8");
        assert!(text.contains("protocol mismatch"), "{text}");
    }
}
