//! Pipeline file logging — task M1-28.
//!
//! [`FileLogSink`] appends one human-readable line per progress event to
//! `<results>/logs/fema.log` and then forwards the event to the sink it
//! wraps (the CLI's printer or the GUI's channel). Line format:
//!
//! ```text
//! [12.345s] [mesh] message
//! ```
//!
//! — elapsed seconds since run start, the event's stage (or, for
//! [`ProgressEvent::Log`] tool output, its source) as a short tag, then the
//! message. Write failures are ignored (a closed/unwritable log file must
//! never abort a run).

use std::fs::{File, OpenOptions};
use std::io::Write;
use std::path::Path;
use std::sync::{Arc, Mutex};
use std::time::Instant;

use fema_core::progress::{LogLevel, ProgressEvent, ProgressSink, Stage, format_residuals};

/// Sink that appends every progress event to a log file and forwards it.
///
/// Created by `run_loaded` (task M1-28, step 3) once the results directory
/// exists, so events from the load-case stage are not in the file.
pub struct FileLogSink {
    /// Run-start instant; the `[12.345s]` prefix is relative to it.
    start: Instant,
    /// Append-mode handle of `logs/fema.log`.
    file: Mutex<File>,
    /// Sink every event is forwarded to after being written.
    inner: Arc<dyn ProgressSink>,
}

impl FileLogSink {
    /// Opens (or creates) `log_path` in append mode and wraps `inner`.
    ///
    /// # Errors
    /// [`std::io::Error`] if the file cannot be opened.
    pub fn open(
        log_path: &Path,
        start: Instant,
        inner: Arc<dyn ProgressSink>,
    ) -> std::io::Result<Self> {
        let file = OpenOptions::new()
            .create(true)
            .append(true)
            .open(log_path)?;
        Ok(Self {
            start,
            file: Mutex::new(file),
            inner,
        })
    }
}

impl ProgressSink for FileLogSink {
    fn event(&self, ev: ProgressEvent) {
        let line = format_line(self.start.elapsed().as_secs_f64(), &ev);
        if let Ok(mut file) = self.file.lock() {
            let _ = writeln!(file, "{line}");
        }
        self.inner.event(ev);
    }
}

/// Formats one event as a `[12.345s] [tag] message` log line.
///
/// Tags: the stage's short name for stage events, the tool/source name for
/// [`ProgressEvent::Log`], and `solve` for residual events.
#[must_use]
pub fn format_line(elapsed_s: f64, ev: &ProgressEvent) -> String {
    match ev {
        ProgressEvent::StageStarted { stage } => {
            format!(
                "[{elapsed_s:.3}s] [{}] {} started",
                stage_tag(stage),
                stage.label()
            )
        }
        ProgressEvent::StageFinished {
            stage,
            elapsed,
            summary,
        } => {
            let elapsed = elapsed.as_secs_f64();
            match summary {
                Some(summary) => format!(
                    "[{elapsed_s:.3}s] [{}] {} finished in {elapsed:.3}s: {summary}",
                    stage_tag(stage),
                    stage.label()
                ),
                None => format!(
                    "[{elapsed_s:.3}s] [{}] {} finished in {elapsed:.3}s",
                    stage_tag(stage),
                    stage.label()
                ),
            }
        }
        ProgressEvent::StageProgress {
            stage,
            fraction,
            message,
        } => match fraction {
            Some(fraction) => format!(
                "[{elapsed_s:.3}s] [{}] {} ({:.0}%)",
                stage_tag(stage),
                message,
                f64::from(*fraction) * 100.0
            ),
            None => format!("[{elapsed_s:.3}s] [{}] {}", stage_tag(stage), message),
        },
        ProgressEvent::Log {
            level,
            source,
            line,
        } => match level {
            LogLevel::Warn => format!("[{elapsed_s:.3}s] [{source}] warning: {line}"),
            LogLevel::Error => format!("[{elapsed_s:.3}s] [{source}] error: {line}"),
            LogLevel::Debug | LogLevel::Info => {
                format!("[{elapsed_s:.3}s] [{source}] {line}")
            }
        },
        ProgressEvent::Residuals {
            iteration,
            time,
            values,
        } => {
            let time_suffix = time.map_or_else(String::new, |t| format!(" (t = {t}s)"));
            format!(
                "[{elapsed_s:.3}s] [solve] iteration {iteration}{time_suffix}: {}",
                format_residuals(values)
            )
        }
    }
}

/// Short lower-case tag of a stage for log lines (`"mesh"`, `"load_case"`,
/// ...).
fn stage_tag(stage: &Stage) -> &'static str {
    match stage {
        Stage::LoadCase => "load_case",
        Stage::Geometry => "geometry",
        Stage::Mesh => "mesh",
        Stage::Assemble => "assemble",
        Stage::Solve => "solve",
        Stage::PostProcess => "post_process",
        Stage::WriteResults => "write_results",
        Stage::Report => "report",
        Stage::CfdSetup => "cfd_setup",
        Stage::CfdMesh => "cfd_mesh",
        Stage::CfdSolve => "cfd_solve",
        Stage::CfdExport => "cfd_export",
    }
}

#[cfg(test)]
mod tests {
    use std::fs;
    use std::sync::Mutex as StdMutex;
    use std::time::Duration;

    use tempfile::TempDir;

    use super::*;

    /// Records every forwarded event.
    #[derive(Default)]
    struct RecordingSink(StdMutex<Vec<ProgressEvent>>);

    impl ProgressSink for RecordingSink {
        fn event(&self, ev: ProgressEvent) {
            self.0.lock().expect("recording sink poisoned").push(ev);
        }
    }

    #[test]
    fn formats_lines_exactly_as_tagged_stage_messages() {
        let line = format_line(
            12.345,
            &ProgressEvent::StageProgress {
                stage: Stage::Mesh,
                fraction: None,
                message: "meshing".to_owned(),
            },
        );
        assert_eq!(line, "[12.345s] [mesh] meshing");
    }

    #[test]
    fn stage_events_use_the_stage_label_and_elapsed() {
        let line = format_line(
            0.5,
            &ProgressEvent::StageFinished {
                stage: Stage::LoadCase,
                elapsed: Duration::from_millis(12),
                summary: Some("validated".to_owned()),
            },
        );
        assert_eq!(
            line,
            "[0.500s] [load_case] Load case finished in 0.012s: validated"
        );

        let line = format_line(0.5, &ProgressEvent::StageStarted { stage: Stage::Mesh });
        assert_eq!(line, "[0.500s] [mesh] Mesh started");
    }

    #[test]
    fn tool_lines_use_their_source_and_severity() {
        let line = format_line(
            1.0,
            &ProgressEvent::Log {
                level: LogLevel::Info,
                source: "gmsh".to_owned(),
                line: "Info : meshing".to_owned(),
            },
        );
        assert_eq!(line, "[1.000s] [gmsh] Info : meshing");

        let line = format_line(
            1.0,
            &ProgressEvent::Log {
                level: LogLevel::Warn,
                source: "gmsh".to_owned(),
                line: "watch out".to_owned(),
            },
        );
        assert_eq!(line, "[1.000s] [gmsh] warning: watch out");
    }

    #[test]
    fn residuals_use_the_solve_tag() {
        let line = format_line(
            3.25,
            &ProgressEvent::Residuals {
                iteration: 7,
                time: Some(0.25),
                values: vec![("Ux".to_owned(), 1.0e-6)],
            },
        );
        assert!(
            line.starts_with("[3.250s] [solve] iteration 7 (t = 0.25s): Ux=1e-6"),
            "{line}"
        );
    }

    #[test]
    fn appends_lines_and_forwards_events() {
        let dir = TempDir::new().expect("tempdir");
        let path = dir.path().join("fema.log");
        let inner = Arc::new(RecordingSink::default());
        let sink = FileLogSink::open(&path, Instant::now(), inner.clone()).expect("open log file");

        sink.event(ProgressEvent::StageProgress {
            stage: Stage::Mesh,
            fraction: None,
            message: "hello world".to_owned(),
        });
        sink.event(ProgressEvent::StageProgress {
            stage: Stage::Mesh,
            fraction: None,
            message: "second".to_owned(),
        });

        let text = fs::read_to_string(&path).expect("read log");
        let mut lines = text.lines();
        let first = lines.next().expect("first line");
        assert!(
            first.starts_with('[') && first.ends_with("] [mesh] hello world"),
            "unexpected first line: {first}"
        );
        assert!(
            lines.all(|line| line.contains("] [mesh] ")),
            "every line must be tagged: {text}"
        );
        assert_eq!(
            inner.0.lock().expect("recording sink poisoned").len(),
            2,
            "every event must be forwarded to the inner sink"
        );
    }
}
