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
use std::os::unix::process::{CommandExt, ExitStatusExt};
use std::path::{Path, PathBuf};
use std::process::{Child, Command, ExitStatus, Stdio};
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
/// After the child exited, drain still-buffered lines for at most this long.
/// The bound matters: a descendant process may still hold the pipe open, and
/// the run must not stall on it.
const DRAIN_AFTER_EXIT: Duration = Duration::from_millis(250);
/// How long the reader threads are given to finish before they are detached
/// (a thread blocked on a pipe held open by a descendant must not block the
/// run forever).
const JOIN_GRACE: Duration = Duration::from_millis(200);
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
    /// Exit code of the process (always `Some` for a successful run: a
    /// process killed by a signal is reported as an error).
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
    #[error("{label} exited with code {code:?}{}\n{tail}", signal_note(.signal))]
    Failed {
        /// Same as [`ProcessSpec::source_label`].
        label: String,
        /// Exit code, or `None` when killed by a signal.
        code: Option<i32>,
        /// Signal that killed the process, if it died from one.
        signal: Option<i32>,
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

/// Single-quotes a path for `bash -c` (POSIX-ish safety, no `~` expansion).
///
/// A single quote inside the path is escaped as `'\''`, so the quoted string
/// can never be terminated early — everything after it would otherwise be
/// interpreted as shell code.
pub fn shell_quote(path: &Path) -> String {
    let text = path.display().to_string();
    if text.is_empty() {
        return "''".to_owned();
    }
    format!("'{}'", text.replace('\'', r"'\''"))
}

/// Convenience: build a spec that runs
/// `bash -c "source <bashrc> >/dev/null 2>&1 && <command>"` in `cwd`
/// (contracts §7; used for OpenFOAM's `etc/bashrc`).
pub fn bash_with_env(bashrc: &Path, command: &str, cwd: &Path) -> ProcessSpec {
    ProcessSpec {
        program: "bash".into(),
        args: vec![
            "-c".into(),
            format!(
                "source {} >/dev/null 2>&1 && {command}",
                shell_quote(bashrc)
            ),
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
/// The run ends when the *child* exits, not when the pipes close: a
/// descendant process may keep them open long after the tool is gone.
///
/// A non-zero exit — and a child killed by a signal — yields
/// [`ProcessError::Failed`] carrying the last 20 stderr lines (stdout lines
/// when stderr is empty) as `tail`.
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
    // Open the log file *before* spawning: it needs no child state, and a
    // failure here (unwritable results dir, removed parent) must not leave
    // an orphaned child running.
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
    let mut child = retry_on_executable_file_busy(|| command.spawn()).map_err(|source| {
        ProcessError::Spawn {
            program: spec.program.to_string_lossy().into_owned(),
            source,
        }
    })?;
    let pgid = child.id();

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

    // The loop ends when the child exits (not when the pipes close: a
    // descendant process may hold them open long after the child is gone).
    let status: ExitStatus = loop {
        match rx.recv_timeout(POLL) {
            Ok((kind, line)) => handle_line(kind, &line),
            Err(mpsc::RecvTimeoutError::Timeout) => {}
            Err(mpsc::RecvTimeoutError::Disconnected) => {
                // Both pipes are closed, but the child itself may still be
                // running: keep polling it (and the cancel flag) instead of
                // blocking in `wait()`.
                std::thread::sleep(POLL);
            }
        }

        if !cancelled && ctx.cancel.is_cancelled() {
            cancelled = true;
            tracing::debug!(pgid, "cancel: sending SIGTERM to process group");
            kill_group(pgid, Signal::SIGTERM);
            kill_deadline = Some(Instant::now() + TERM_GRACE);
        }
        if cancelled {
            if let Some(exit) = try_wait(&mut child) {
                break exit;
            }
            if kill_deadline.is_some_and(|d| Instant::now() >= d) {
                tracing::debug!(pgid, "cancel: SIGTERM grace expired, sending SIGKILL");
                kill_group(pgid, Signal::SIGKILL);
                break child.wait().map_err(ProcessError::Io)?;
            }
        } else if let Some(exit) = try_wait(&mut child) {
            // The child has exited: the run is over, even if a descendant
            // process still holds the pipes open.
            tracing::debug!(pgid, "child exited; stopping the stream loop");
            break exit;
        }
    };

    // Drain what is still buffered in the pipes (bounded: a descendant
    // process may hold the write end open long after the child exited).
    let drain_budget = if cancelled {
        DRAIN_AFTER_CANCEL
    } else {
        DRAIN_AFTER_EXIT
    };
    let deadline = Instant::now() + drain_budget;
    let mut pipes_closed = false;
    loop {
        match rx.recv_timeout(Duration::from_millis(50)) {
            Ok((kind, line)) => handle_line(kind, &line),
            Err(mpsc::RecvTimeoutError::Disconnected) => {
                pipes_closed = true;
                break;
            }
            Err(mpsc::RecvTimeoutError::Timeout) => {
                if Instant::now() >= deadline {
                    break;
                }
            }
        }
    }
    // Never block indefinitely on the reader threads: one of them may still
    // wait for a pipe that a descendant process holds open.
    join_readers(threads, pipes_closed);

    if cancelled {
        return Err(ProcessError::Cancelled(Cancelled));
    }

    // Reap the child (it has exited; the status is already known).
    let status_code = status.code();
    // A child killed by a signal has no exit code: it must be reported as a
    // failure, not as a successful run.
    if !status.success() {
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
            code: status_code,
            signal: status.signal(),
            tail,
        });
    }

    Ok(ProcessOutput {
        status_code,
        stdout_tail: stdout_tail.into(),
        stderr_tail: stderr_tail.into(),
        pid: Some(pgid),
    })
}

/// Retries `op` while it fails with `ExecutableFileBusy`.
///
/// Why: a concurrent `Command::spawn` copies the whole fd table of the
/// forking process between `clone` and the child's `execve`. When another
/// thread is inside `std::fs::write` on a freshly written executable (the
/// test stub scripts), its transient write fd can be inherited by the
/// forking child, and the first thread's `execve` then fails with
/// `ETXTBSY` ("Text file busy"). This is the fd-inheritance race tracked
/// upstream as rust-lang/rust#114554 (still open). The race window is
/// microscopic, so a few short backoffs are enough; any other error
/// propagates immediately.
fn retry_on_executable_file_busy<T>(
    mut op: impl FnMut() -> std::io::Result<T>,
) -> std::io::Result<T> {
    const BUSY_RETRIES: [u64; 4] = [2, 4, 8, 16];
    match op() {
        Ok(ok) => Ok(ok),
        Err(err) if err.kind() == std::io::ErrorKind::ExecutableFileBusy => {
            let mut err = err;
            for backoff in BUSY_RETRIES {
                tracing::debug!(
                    backoff_ms = backoff,
                    "spawn failed with `Text file busy` (fd-inheritance race, \
                     rust-lang/rust#114554); retrying"
                );
                std::thread::sleep(Duration::from_millis(backoff));
                match op() {
                    Ok(ok) => return Ok(ok),
                    Err(retry_err) => err = retry_err,
                }
            }
            Err(err)
        }
        Err(err) => Err(err),
    }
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

/// Non-blocking reaping: returns the child's exit status once it has
/// exited, `None` while it is still running.
fn try_wait(child: &mut Child) -> Option<ExitStatus> {
    child.try_wait().ok().flatten()
}

/// Waits for the reader threads to finish, detaching them when they are
/// still blocked on a pipe after [`JOIN_GRACE`].
///
/// A descendant process may keep the pipe open long after the child exited;
/// joining such a thread unconditionally would stall the run forever.
/// `pipes_closed` says whether the pipes were closed (EOF seen on both of
/// them): if they are not, the readers are blocked on a pipe somebody else
/// holds open and are detached right away.
fn join_readers(threads: [std::thread::JoinHandle<()>; 2], pipes_closed: bool) {
    let deadline = Instant::now() + JOIN_GRACE;
    for thread in threads {
        while !thread.is_finished() {
            if !pipes_closed {
                tracing::debug!(
                    "reader thread is blocked on a pipe that is still open; detaching it"
                );
                return;
            }
            if Instant::now() >= deadline {
                tracing::debug!("reader thread is still blocked on a pipe; detaching it");
                return;
            }
            std::thread::sleep(Duration::from_millis(10));
        }
        let _ = thread.join();
    }
}

/// Formats the signal part of a [`ProcessError::Failed`] message.
fn signal_note(signal: &Option<i32>) -> String {
    match signal {
        Some(signal) => format!(" (killed by signal {})", signal_name(*signal)),
        None => String::new(),
    }
}

/// Name of a signal number, e.g. `11` → `SIGSEGV`.
fn signal_name(signal: i32) -> String {
    match Signal::try_from(signal) {
        Ok(signal) => signal.as_str().to_owned(),
        Err(_) => format!("signal {signal}"),
    }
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

    #[test]
    fn bash_with_env_quotes_bashrc_path() {
        // A bashrc path containing a single quote must not terminate the
        // quoted string early: everything after it would run as shell code.
        let spec = bash_with_env(
            Path::new("/opt/openfoam v2312 (user's)/etc/bashrc"),
            "simpleFoam",
            Path::new("/run"),
        );
        assert_eq!(
            spec.args[1],
            "source '/opt/openfoam v2312 (user'\\''s)/etc/bashrc' \
             >/dev/null 2>&1 && simpleFoam"
        );
    }

    #[test]
    fn shell_quote_escapes() {
        assert_eq!(
            shell_quote(Path::new("/usr/lib/openfoam/openfoam2412/etc/bashrc")),
            "'/usr/lib/openfoam/openfoam2412/etc/bashrc'"
        );
        assert_eq!(shell_quote(Path::new("it's")), r"'it'\''s'");
        assert_eq!(shell_quote(Path::new("")), "''");
    }

    fn busy_err() -> std::io::Error {
        std::io::Error::from(std::io::ErrorKind::ExecutableFileBusy)
    }

    #[test]
    fn retry_helper_succeeds_immediately_without_retries() {
        let mut calls = 0;
        let result = retry_on_executable_file_busy(|| {
            calls += 1;
            Ok(())
        });
        assert!(result.is_ok());
        assert_eq!(calls, 1, "a clean spawn must not be retried");
    }

    #[test]
    fn retry_helper_recovers_after_n_busy_failures() {
        // Fails `BUSY_RETRIES.len()` times, then succeeds on the last
        // allowed retry — exercises the entire 2/4/8/16 ms backoff.
        let busy_budget = 4;
        let mut calls = 0;
        let result = retry_on_executable_file_busy(|| {
            calls += 1;
            if calls <= busy_budget {
                Err(busy_err())
            } else {
                Ok(calls)
            }
        });
        assert_eq!(result.expect("must recover"), 5);
        assert_eq!(
            calls, 5,
            "first attempt + 4 retries (2/4/8/16 ms) before success"
        );
    }

    #[test]
    fn retry_helper_gives_up_after_all_busy_retries() {
        let mut calls = 0;
        let result: Result<(), std::io::Error> = retry_on_executable_file_busy(|| {
            calls += 1;
            Err(busy_err())
        });
        let err = result.expect_err("persistent busy must fail");
        assert_eq!(err.kind(), std::io::ErrorKind::ExecutableFileBusy);
        assert_eq!(calls, 5, "first attempt + 4 retries, then give up");
    }

    #[test]
    fn retry_helper_propagates_other_errors_immediately() {
        let mut calls = 0;
        let result: Result<(), std::io::Error> = retry_on_executable_file_busy(|| {
            calls += 1;
            Err(std::io::Error::from(std::io::ErrorKind::PermissionDenied))
        });
        let err = result.expect_err("non-busy errors must not be retried");
        assert_eq!(err.kind(), std::io::ErrorKind::PermissionDenied);
        assert_eq!(calls, 1, "other error kinds propagate on the first call");
    }
}
