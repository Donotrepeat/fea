//! CLI progress printer — a terminal [`ProgressSink`] (contracts §6).
//!
//! The event → output mapping lives in a *pure* [`Renderer`] so unit tests can
//! assert on rendered lines without a TTY. [`ConsolePrinter`] applies the
//! rendered items to the terminal: styled lines (`console::style`) and an
//! `indicatif` spinner for the latest tool-log / progress line when not
//! verbose. All state sits behind a [`Mutex`], so the printer is
//! `Send + Sync` and can be shared as `Arc<dyn ProgressSink>`.

use std::sync::Mutex;
use std::time::{Duration, Instant};

use console::style;
use fema_core::progress::{LogLevel, ProgressEvent, ProgressSink, Stage, format_residuals};
use indicatif::ProgressBar;

/// Minimum delay between two rendered [`ProgressEvent::Residuals`] updates.
const RESIDUAL_INTERVAL: Duration = Duration::from_secs(1);

/// How often the spinner animates while it exists.
const SPINNER_TICK: Duration = Duration::from_millis(100);

/// One rendered piece of output, applied by [`ConsolePrinter`].
#[derive(Debug, Clone, PartialEq)]
pub(crate) enum Rendered {
    /// A complete line to print on stderr (progress and diagnostics).
    Line(String),
    /// Ensure the spinner is visible and show `message` on it.
    Spinner(String),
    /// Remove the spinner; the stage it belonged to has finished.
    SpinnerStop,
}

/// Pure mapping from [`ProgressEvent`]s to [`Rendered`] output items.
///
/// Output policy:
/// * `--quiet`: error-level log lines only.
/// * `StageStarted`/`StageFinished`: the `▸ Mesh …` / `✓ Mesh 3.21 s` marks.
/// * Log lines: `Warn` and `Error` always print (they are user-relevant);
///   `Info`/`Debug` print only with `--verbose`, otherwise the latest one
///   goes into the spinner.
/// * `Residuals`: at most once per [`RESIDUAL_INTERVAL`].
#[derive(Debug)]
struct Renderer {
    verbose: bool,
    quiet: bool,
    last_residual: Option<Instant>,
}

impl Renderer {
    fn new(verbose: bool, quiet: bool) -> Self {
        Self {
            verbose,
            quiet,
            last_residual: None,
        }
    }

    fn render(&mut self, ev: &ProgressEvent) -> Vec<Rendered> {
        use ProgressEvent as Ev;

        if self.quiet {
            return match ev {
                Ev::Log {
                    level: LogLevel::Error,
                    source,
                    line,
                } => vec![Rendered::Line(log_text(LogLevel::Error, source, line))],
                _ => Vec::new(),
            };
        }

        match ev {
            Ev::StageStarted { stage } => {
                vec![Rendered::Line(format!(
                    "{} {} {}",
                    style("▸").cyan().bold(),
                    style(stage.label()).bold(),
                    style("…").dim()
                ))]
            }
            Ev::StageFinished {
                stage,
                elapsed,
                summary,
            } => vec![
                Rendered::Line(finish_text(*stage, *elapsed, summary.as_deref())),
                Rendered::SpinnerStop,
            ],
            Ev::StageProgress { message, .. } => {
                if self.verbose {
                    // Verbose output already shows every tool log line; the
                    // fine-grained progress message would only repeat it.
                    Vec::new()
                } else {
                    vec![Rendered::Spinner(message.clone())]
                }
            }
            Ev::Log {
                level,
                source,
                line,
            } => match level {
                LogLevel::Error | LogLevel::Warn => {
                    vec![Rendered::Line(log_text(*level, source, line))]
                }
                LogLevel::Info | LogLevel::Debug => {
                    if self.verbose {
                        vec![Rendered::Line(log_text(*level, source, line))]
                    } else {
                        vec![Rendered::Spinner(format!("{source}: {line}"))]
                    }
                }
            },
            Ev::Residuals {
                iteration,
                time,
                values,
            } => {
                if self
                    .last_residual
                    .is_some_and(|last| last.elapsed() < RESIDUAL_INTERVAL)
                {
                    return Vec::new();
                }
                self.last_residual = Some(Instant::now());
                let text = residuals_text(*iteration, *time, values);
                if self.verbose {
                    vec![Rendered::Line(text)]
                } else {
                    vec![Rendered::Spinner(text)]
                }
            }
        }
    }
}

/// The `✓ Mesh  3.21 s  (summary)` line for a finished stage.
fn finish_text(stage: Stage, elapsed: Duration, summary: Option<&str>) -> String {
    let mut text = format!(
        "{} {}  {}",
        style("✓").green().bold(),
        style(stage.label()).bold(),
        style(format_duration(elapsed)).dim()
    );
    if let Some(summary) = summary {
        text.push_str(&format!("  ({})", style(summary).dim()));
    }
    text
}

/// A tool/run log line, colored by level (`{source}: {line}`).
fn log_text(level: LogLevel, source: &str, line: &str) -> String {
    let body = format!("{source}: {line}");
    match level {
        LogLevel::Error => format!("{}", style(body).red().bold()),
        LogLevel::Warn => format!("{}", style(body).yellow()),
        LogLevel::Info => body,
        LogLevel::Debug => format!("{}", style(body).dim()),
    }
}

/// The throttled residual line, e.g. `it 42  Ux=1e-6, Uy=2.5e-7`.
fn residuals_text(iteration: u64, time: Option<f64>, values: &[(String, f64)]) -> String {
    let prefix = time.map(|t| format!("t = {t:.3} s  ")).unwrap_or_default();
    format!("{prefix}it {iteration}  {}", format_residuals(values))
}

/// Wall time as a short human string: `3.21 s`, `1 m 15 s`, `2.3 h`.
fn format_duration(elapsed: Duration) -> String {
    let secs = elapsed.as_secs_f64();
    if secs < 60.0 {
        format!("{secs:.2} s")
    } else if secs < 3600.0 {
        format!("{:.0} m {:.0} s", secs / 60.0, secs % 60.0)
    } else {
        format!("{:.1} h", secs / 3600.0)
    }
}

/// Terminal state of the printer (guarded by a [`Mutex`]).
#[derive(Debug)]
struct Inner {
    renderer: Renderer,
    spinner: Option<ProgressBar>,
}

/// Terminal [`ProgressSink`]: stage marks, log lines and a spinner.
///
/// Constructor takes `verbose`/`quiet`; all state is behind a [`Mutex`], so
/// the printer is `Send + Sync` and can be shared as `Arc<dyn ProgressSink>`.
#[derive(Debug)]
pub(crate) struct ConsolePrinter {
    inner: Mutex<Inner>,
}

impl ConsolePrinter {
    /// Creates a printer: `verbose` shows every log line, `quiet` shows
    /// errors only.
    #[must_use]
    pub(crate) fn new(verbose: bool, quiet: bool) -> Self {
        Self {
            inner: Mutex::new(Inner {
                renderer: Renderer::new(verbose, quiet),
                spinner: None,
            }),
        }
    }
}

impl ProgressSink for ConsolePrinter {
    fn event(&self, ev: ProgressEvent) {
        // The mutex guards both the pure renderer state and the spinner.
        let mut inner = self.inner.lock().expect("console printer poisoned");
        for item in inner.renderer.render(&ev) {
            match item {
                Rendered::Line(text) => match inner.spinner.as_ref() {
                    // `println` redraws the spinner below the printed line so
                    // log output and the spinner never overwrite each other.
                    Some(spinner) => spinner.println(text),
                    None => eprintln!("{text}"),
                },
                Rendered::Spinner(message) => {
                    let spinner = inner.spinner.get_or_insert_with(|| {
                        let pb = ProgressBar::new_spinner();
                        pb.enable_steady_tick(SPINNER_TICK);
                        pb
                    });
                    spinner.set_message(message);
                }
                Rendered::SpinnerStop => {
                    if let Some(spinner) = inner.spinner.take() {
                        spinner.finish_and_clear();
                    }
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn renderer(verbose: bool, quiet: bool) -> Renderer {
        Renderer::new(verbose, quiet)
    }

    #[test]
    fn started_then_finished_renders_label_and_seconds() {
        let mut r = renderer(false, false);
        let out = r.render(&ProgressEvent::StageStarted { stage: Stage::Mesh });
        assert!(
            out.iter()
                .any(|item| matches!(item, Rendered::Line(text) if text.contains("Mesh"))),
            "started must render a line naming the stage: {out:?}"
        );

        let out = r.render(&ProgressEvent::StageFinished {
            stage: Stage::Mesh,
            elapsed: Duration::from_millis(3_210),
            summary: Some("17 tets".to_owned()),
        });
        assert!(
            out.iter().any(|item| matches!(item, Rendered::Line(text)
                if text.contains("Mesh") && text.contains("3.21 s") && text.contains("17 tets"))),
            "finished must render label, seconds and summary: {out:?}"
        );
        assert!(
            out.contains(&Rendered::SpinnerStop),
            "a finished stage must stop the spinner: {out:?}"
        );
    }

    #[test]
    fn quiet_renders_errors_only() {
        let mut r = renderer(false, true);

        let out = r.render(&ProgressEvent::StageStarted {
            stage: Stage::Solve,
        });
        assert!(out.is_empty(), "quiet must suppress stage marks: {out:?}");

        let out = r.render(&ProgressEvent::StageFinished {
            stage: Stage::Solve,
            elapsed: Duration::from_millis(1),
            summary: None,
        });
        assert!(out.is_empty(), "quiet must suppress stage marks: {out:?}");

        let out = r.render(&ProgressEvent::Log {
            level: LogLevel::Info,
            source: "gmsh".to_owned(),
            line: "chattering".to_owned(),
        });
        assert!(out.is_empty(), "quiet must suppress info logs: {out:?}");

        let out = r.render(&ProgressEvent::Log {
            level: LogLevel::Error,
            source: "gmsh".to_owned(),
            line: "bad element".to_owned(),
        });
        assert!(
            out.iter().any(
                |item| matches!(item, Rendered::Line(text) if text.contains("gmsh: bad element"))
            ),
            "quiet must still show errors: {out:?}"
        );
    }

    #[test]
    fn info_logs_go_to_spinner_unless_verbose() {
        let mut r = renderer(false, false);
        let out = r.render(&ProgressEvent::Log {
            level: LogLevel::Info,
            source: "gmsh".to_owned(),
            line: "meshing 3d".to_owned(),
        });
        assert_eq!(
            out,
            vec![Rendered::Spinner("gmsh: meshing 3d".to_owned())],
            "non-verbose info logs feed the spinner"
        );

        let mut r = renderer(true, false);
        let out = r.render(&ProgressEvent::Log {
            level: LogLevel::Info,
            source: "gmsh".to_owned(),
            line: "meshing 3d".to_owned(),
        });
        assert!(
            out.iter().any(
                |item| matches!(item, Rendered::Line(text) if text.contains("gmsh: meshing 3d"))
            ),
            "verbose prints info log lines: {out:?}"
        );
    }

    #[test]
    fn warnings_always_print() {
        let mut r = renderer(false, false);
        let out = r.render(&ProgressEvent::Log {
            level: LogLevel::Warn,
            source: "gmsh".to_owned(),
            line: "degenerate element".to_owned(),
        });
        assert!(
            out.iter().any(
                |item| matches!(item, Rendered::Line(text) if text.contains("degenerate element"))
            ),
            "warn-level logs must not hide in the spinner: {out:?}"
        );
    }

    #[test]
    fn residuals_are_throttled_to_once_per_second() {
        let mut r = renderer(false, false);
        let residuals = || ProgressEvent::Residuals {
            iteration: 7,
            time: Some(0.5),
            values: vec![("Ux".to_owned(), 1.0e-6)],
        };

        let out = r.render(&residuals());
        assert_eq!(out.len(), 1, "the first residual update must render");
        assert!(
            matches!(&out[0], Rendered::Spinner(text) if text.contains("it 7") && text.contains("Ux=1e-6")),
            "residual line must carry iteration and values: {out:?}"
        );

        let out = r.render(&residuals());
        assert!(
            out.is_empty(),
            "a second update within 1 s must be throttled: {out:?}"
        );

        // Simulate that the last render was over a second ago.
        r.last_residual = Instant::now().checked_sub(Duration::from_secs(2));
        let out = r.render(&residuals());
        assert_eq!(out.len(), 1, "after 1 s a new update must render");
    }

    #[test]
    fn durations_format_as_seconds_minutes_hours() {
        assert_eq!(format_duration(Duration::from_millis(3_210)), "3.21 s");
        assert_eq!(format_duration(Duration::from_secs(75)), "1 m 15 s");
        assert_eq!(format_duration(Duration::from_secs(8_300)), "2.3 h");
    }
}
