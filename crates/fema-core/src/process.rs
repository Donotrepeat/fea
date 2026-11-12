//! Streaming subprocess runner (`fema-core::process`, contracts §7).
//!
//! Spawns a process in its **own process group**, streams `stdout`/`stderr`
//! lines live, tees them into a log file, forwards them as
//! [`ProgressEvent::Log`] events, and kills the whole process group
//! (`SIGTERM`, then `SIGKILL` after 2 s) when the run is cancelled.
//!
//! `mpirun` and friends spawn their own children, so cancellation always
//! targets the process **group**, never just the direct child.

use std::collections::VecDeque;
use std::fs::OpenOptions;
use std::io::{BufRead, BufReader, Read, Write};
use std::os::unix::process::CommandExt;
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::mpsc;
use std::time::{Duration, Instant};

use nix::sys::signal::{Signal, killpg};
use nix::unistd::Pid;

use crate::progress::{Cancelled, LogLevel, ProgressEvent, RunContext};

/// How long a `SIGTERM`'d process group gets to exit before `SIGKILL`.
const TERM_GRACE: Duration = Duration::from_secs(2);
/// Main-loop poll interval; also the granularity of the cancellation check
/// (contracts §6: check at least every ~100 ms).
const POLL: Duration = Duration::from_millis(100);
/// After killing a cancelled group, drain still-buffered lines for at most
/// this long so `on_line` / the log file still see them.
const DRAIN_AFTER_CANCEL: Duration = Duration::from_secs(1);
/// Length of [`ProcessOutput::stdout_tail`] / [`ProcessOutput::stderr_tail`].
const TAIL_LINES: usize = 50;
/// Number of lines in the tail of a [`ProcessError::Failed`].
const FAILED_TAIL_LINES: usize = 20;

/// Specification of an external process to run (contracts §7).
#[derive(Debug, Clone, Default)]
pub struct ProcessSpec {
    /// Executable to run.
    pub program: PathBuf,
    /// Arguments (no shell involved; use [`bash_with_env`] for shell
    /// commands).
    pub args: Vec<String>,
    /// Working directory, or `None` to inherit the caller's.
    pub cwd: Option<PathBuf>,
    /// Extra environment variables layered on top of the inherited
    /// environment.
    pub env: Vec<(String, String)>,
    /// All stdout+stderr lines are appended here when given.
    pub log_file: Option<PathBuf>,
    /// Source label used in [`ProgressEvent::Log`] events, e.g. `"gmsh"`,
    /// `"simpleFoam"`.
    pub source_label: String,
}

/// Which of the two output pipes a streamed line came from (contracts §7).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StreamKind {
    /// Standard output.
    Stdout,
    /// Standard error.
    Stderr,
}

/// Result of a run that exited successfully (contracts §7).
#[derive(Debug, Clone)]
pub struct ProcessOutput {
    /// Exit code, or `None` when the process was killed by a signal.
    pub status_code: Option<i32>,
    /// Last 50 stdout lines.
    pub stdout_tail: Vec<String>,
    /// Last 50 stderr lines.
    pub stderr_tail: Vec<String>,
    /// PID of the spawned process (== its process group id, see
    /// [`run_streaming`]). Additive extension to the contract, needed for
    /// cancellation liveness checks in tests.
    pub pid: Option<u32>,
}

/// Errors from [`run_streaming`] (contracts §7).
#[derive(Debug, thiserror::Error)]
pub enum ProcessError {
    /// The program could not be spawned (not found, not executable, ...).
    #[error("failed to spawn {program}: {source}")]
    Spawn {
        /// Program that failed to spawn.
        program: String,
        /// Underlying OS error.
        #[source]
        source: std::io::Error,
    },
    /// The process ran but exited with a non-zero status (or died from a
    /// signal).
    #[error("{label} exited with code {code:?}\n{tail}")]
    Failed {
        /// Same as [`ProcessSpec::source_label`].
        label: String,
        /// Exit code, or `None` when killed by a signal.
        code: Option<i32>,
        /// Last 20 stderr lines (stdout lines when stderr is empty).
        tail: String,
    },
    /// The run was cancelled through [`RunContext::cancel`].
    #[error(transparent)]
    Cancelled(#[from] Cancelled),
    /// Log file / pipe I/O failure.
    #[error("io error: {0}")]
    Io(#[from] std::io::Error),
}

/// Convenience: build a spec that runs
/// `bash -c "source <bashrc> >/dev/null 2>&1 && <command>"` in `cwd`
/// (contracts §7; used for OpenFOAM's `etc/bashrc`).
pub fn bash_with_env(bashrc: &Path, command: &str, cwd: &Path) -> ProcessSpec {
    ProcessSpec {
        program: "bash".into(),
        args: vec![
            "-c".into(),
            format!("source '{}' >/dev/null 2>&1 && {command}", bashrc.display()),
        ],
        cwd: Some(cwd.to_path_buf()),
        env: Vec::new(),
        log_file: None,
        source_label: command
            .split_whitespace()
            .next()
            .unwrap_or("bash")
            .to_owned(),
    }
}

/// Spawns `spec` in its own process group, streams lines to `on_line` (and
/// `ctx.progress` as [`ProgressEvent::Log`] events), appends them to
/// `spec.log_file`, and kills the whole process group (`SIGTERM`, then
/// `SIGKILL` after 2 s) when `ctx.cancel` fires (returning
/// [`ProcessError::Cancelled`]).
///
/// A non-zero exit yields [`ProcessError::Failed`] carrying the last 20
/// stderr lines (stdout lines when stderr is empty) as `tail`.
pub fn run_streaming(
    spec: &ProcessSpec,
    ctx: &RunContext,
    on_line: &mut dyn FnMut(StreamKind, &str),
) -> Result<ProcessOutput, ProcessError> {
    let mut command = Command::new(&spec.program);
    command
        .args(&spec.args)
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        // Safe std API: puts the child in its own process group with
        // pgid == pid, so `kill_group` below reaches `mpirun`'s children too.
        .process_group(0);
    if let Some(cwd) = &spec.cwd {
        command.current_dir(cwd);
    }
    command.envs(spec.env.iter().map(|(k, v)| (k.as_str(), v.as_str())));

    tracing::debug!(
        program = %spec.program.display(),
        args = ?spec.args,
        cwd = ?spec.cwd,
        "spawning process"
    );
    let mut child = command.spawn().map_err(|source| ProcessError::Spawn {
        program: spec.program.to_string_lossy().into_owned(),
        source,
    })?;
    let pgid = child.id();

    let mut log = match &spec.log_file {
        Some(path) => Some(
            OpenOptions::new()
                .create(true)
                .append(true)
                .open(path)
                .map_err(ProcessError::Io)?,
        ),
        None => None,
    };

    // Two reader threads feed a channel; the main loop below drives on_line,
    // the log file, the Log events, and the cancellation checks.
    let (tx, rx) = mpsc::channel::<(StreamKind, String)>();
    let stdout = child.stdout.take().expect("stdout was piped");
    let stderr = child.stderr.take().expect("stderr was piped");
    let threads = [
        spawn_reader(stdout, StreamKind::Stdout, tx.clone()),
        spawn_reader(stderr, StreamKind::Stderr, tx),
    ];

    let mut stdout_tail = VecDeque::new();
    let mut stderr_tail = VecDeque::new();
    let mut status_code: Option<i32> = None;
    let mut cancelled = false;
    let mut kill_deadline: Option<Instant> = None;

    // Handles one streamed line: tail buffers, on_line, log file, Log event.
    let mut handle_line = |kind: StreamKind, line: &str| {
        let tail = match kind {
            StreamKind::Stdout => &mut stdout_tail,
            StreamKind::Stderr => &mut stderr_tail,
        };
        if tail.len() == TAIL_LINES {
            tail.pop_front();
        }
        tail.push_back(line.to_owned());
        on_line(kind, line);
        if let Some(file) = log.as_mut() {
            let _ = writeln!(file, "{line}");
        }
        ctx.progress.event(ProgressEvent::Log {
            level: match kind {
                StreamKind::Stdout => LogLevel::Info,
                StreamKind::Stderr => LogLevel::Warn,
            },
            source: spec.source_label.clone(),
            line: line.to_owned(),
        });
    };

    loop {
        match rx.recv_timeout(POLL) {
            Ok((kind, line)) => handle_line(kind, &line),
            Err(mpsc::RecvTimeoutError::Timeout) => {}
            Err(mpsc::RecvTimeoutError::Disconnected) => break,
        }

        if !cancelled && ctx.cancel.is_cancelled() {
            cancelled = true;
            tracing::debug!(pgid, "cancel: sending SIGTERM to process group");
            kill_group(pgid, Signal::SIGTERM);
            kill_deadline = Some(Instant::now() + TERM_GRACE);
        }
        if cancelled {
            if let Some(code) = try_wait(&mut child) {
                status_code = code;
                break;
            }
            if kill_deadline.is_some_and(|d| Instant::now() >= d) {
                tracing::debug!(pgid, "cancel: SIGTERM grace expired, sending SIGKILL");
                kill_group(pgid, Signal::SIGKILL);
                status_code = try_wait(&mut child).flatten();
                break;
            }
        }
    }

    // A cancelled group was just killed; its readers may still hold buffered
    // lines — drain them (bounded) so the log file and on_line stay complete.
    if cancelled {
        let deadline = Instant::now() + DRAIN_AFTER_CANCEL;
        loop {
            match rx.recv_timeout(Duration::from_millis(50)) {
                Ok((kind, line)) => handle_line(kind, &line),
                Err(mpsc::RecvTimeoutError::Disconnected) => break,
                Err(mpsc::RecvTimeoutError::Timeout) => {
                    if Instant::now() >= deadline {
                        break;
                    }
                }
            }
        }
    }
    for thread in threads {
        let _ = thread.join();
    }

    if cancelled {
        return Err(ProcessError::Cancelled(Cancelled));
    }

    // Reap the child (fast: it has exited or the group was killed).
    let status_code = status_code.or_else(|| child.wait().ok().and_then(|status| status.code()));
    match status_code {
        Some(0) | None => {}
        code => {
            // stdout tail is used when the tool produced nothing on stderr.
            let tail_source = if stderr_tail.is_empty() {
                &stdout_tail
            } else {
                &stderr_tail
            };
            let start = tail_source.len().saturating_sub(FAILED_TAIL_LINES);
            let tail = tail_source
                .iter()
                .skip(start)
                .map(String::as_str)
                .collect::<Vec<_>>()
                .join("\n");
            return Err(ProcessError::Failed {
                label: spec.source_label.clone(),
                code,
                tail,
            });
        }
    }

    Ok(ProcessOutput {
        status_code,
        stdout_tail: stdout_tail.into(),
        stderr_tail: stderr_tail.into(),
        pid: Some(pgid),
    })
}

/// Spawns a background reader thread pumping `rdr` lines into `tx`.
fn spawn_reader(
    rdr: impl Read + Send + 'static,
    kind: StreamKind,
    tx: mpsc::Sender<(StreamKind, String)>,
) -> std::thread::JoinHandle<()> {
    std::thread::Builder::new()
        .name("fema-proc-reader".into())
        .spawn(move || reader_loop(rdr, kind, tx))
        .expect("failed to spawn reader thread")
}

/// Reads `\n`-terminated chunks (lossily decoded for non-UTF-8 output),
/// strips the trailing newline, and forwards them until EOF or a closed
/// channel.
fn reader_loop(rdr: impl Read, kind: StreamKind, tx: mpsc::Sender<(StreamKind, String)>) {
    let mut reader = BufReader::new(rdr);
    let mut buf = Vec::new();
    loop {
        buf.clear();
        match reader.read_until(b'\n', &mut buf) {
            Ok(0) => break,
            Ok(_) => {
                while matches!(buf.last(), Some(b'\n') | Some(b'\r')) {
                    buf.pop();
                }
                let line = String::from_utf8_lossy(&buf).into_owned();
                if tx.send((kind, line)).is_err() {
                    break; // main loop is gone; nothing left to do
                }
            }
            Err(_) => break,
        }
    }
}

/// Non-blocking reaping: maps the child's status to its exit code.
fn try_wait(child: &mut Child) -> Option<Option<i32>> {
    child.try_wait().ok().flatten().map(|status| status.code())
}

/// Sends `sig` to a process group, ignoring "already gone" (`ESRCH`) errors.
fn kill_group(pgid: u32, sig: Signal) {
    let _ = killpg(Pid::from_raw(pgid as i32), sig);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bash_with_env_builds_sourcing_command() {
        let spec = bash_with_env(
            Path::new("/opt/foam/etc/bashrc"),
            "simpleFoam",
            Path::new("/run"),
        );
        assert_eq!(spec.program, PathBuf::from("bash"));
        assert_eq!(spec.args.len(), 2);
        assert_eq!(spec.args[0], "-c");
        assert_eq!(
            spec.args[1],
            "source '/opt/foam/etc/bashrc' >/dev/null 2>&1 && simpleFoam"
        );
        assert_eq!(spec.cwd.as_deref(), Some(Path::new("/run")));
        assert_eq!(spec.source_label, "simpleFoam");
    }
}
