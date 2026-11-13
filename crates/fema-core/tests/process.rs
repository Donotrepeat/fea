//! Streaming subprocess runner tests — task M0-11 acceptance criteria
//! (contracts §7). All tests use real `sh`/`bash`, always available on Linux.

use std::io::Read;
use std::path::Path;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use fema_core::process::{ProcessError, ProcessSpec, StreamKind, bash_with_env, run_streaming};
use fema_core::progress::{CancelToken, LogLevel, ProgressEvent, ProgressSink, RunContext};
use tempfile::TempDir;

/// Records every streamed line.
type LineLog = Arc<Mutex<Vec<(StreamKind, String)>>>;

/// Progress sink recording `Log` events for assertions.
#[derive(Default)]
struct RecordingSink {
    logs: Mutex<Vec<(LogLevel, String, String)>>,
}

impl ProgressSink for RecordingSink {
    fn event(&self, ev: ProgressEvent) {
        if let ProgressEvent::Log {
            level,
            source,
            line,
        } = ev
        {
            self.logs
                .lock()
                .expect("recording sink")
                .push((level, source, line));
        }
    }
}

fn ctx_with(sink: &Arc<RecordingSink>) -> RunContext {
    RunContext {
        progress: sink.clone(),
        cancel: CancelToken::new(),
        tools: fema_core::ToolPaths::default(),
    }
}

fn ctx() -> RunContext {
    RunContext {
        progress: Arc::new(fema_core::NullSink),
        cancel: CancelToken::new(),
        tools: fema_core::ToolPaths::default(),
    }
}

fn sh_spec(script: &str, label: &str, log_file: Option<&Path>) -> ProcessSpec {
    ProcessSpec {
        program: "sh".into(),
        args: vec!["-c".into(), script.to_owned()],
        cwd: None,
        env: Vec::new(),
        log_file: log_file.map(Path::to_path_buf),
        source_label: label.to_owned(),
    }
}

/// `sh -c "echo a; echo b 1>&2; echo c"` → `on_line` sees a, b, c with the
/// right [`StreamKind`], the log file contains all 3, and `Log` events are
/// emitted with the spec's source label.
#[test]
fn streams_and_tees_stdout_stderr_lines() {
    let temp = TempDir::new().expect("tempdir");
    let log_file = temp.path().join("run.log");
    let lines: LineLog = Arc::new(Mutex::new(Vec::new()));
    let sink = Arc::new(RecordingSink::default());

    let recorder = lines.clone();
    let mut on_line = move |kind: StreamKind, line: &str| {
        recorder
            .lock()
            .expect("line log")
            .push((kind, line.to_owned()));
    };
    let out = run_streaming(
        &sh_spec("echo a; echo b 1>&2; echo c", "sh-test", Some(&log_file)),
        &ctx_with(&sink),
        &mut on_line,
    )
    .expect("process must succeed");

    let lines = lines.lock().expect("line log").clone();
    // Same three lines, compared as a set (cross-stream interleaving is
    // allowed); each with the correct stream kind.
    assert_eq!(
        lines.len(),
        3,
        "on_line must see exactly a, b, c: {lines:?}"
    );
    for expected in [
        (StreamKind::Stdout, "a"),
        (StreamKind::Stderr, "b"),
        (StreamKind::Stdout, "c"),
    ] {
        assert!(
            lines.contains(&(expected.0, expected.1.to_owned())),
            "on_line must see {expected:?}"
        );
    }

    // Tails split by stream.
    assert_eq!(out.stdout_tail, vec!["a".to_owned(), "c".to_owned()]);
    assert_eq!(out.stderr_tail, vec!["b".to_owned()]);
    assert!(out.status_code == Some(0));
    assert!(out.pid.is_some(), "spawned pid must be recorded");

    // The log file contains all 3 lines.
    let mut log = String::new();
    std::fs::File::open(&log_file)
        .expect("log file")
        .read_to_string(&mut log)
        .expect("read log file");
    let mut log_lines: Vec<&str> = log.lines().collect();
    log_lines.sort_unstable();
    assert_eq!(
        log_lines,
        vec!["a", "b", "c"],
        "log file must contain a, b, c"
    );

    // ProgressEvent::Log forwarded with the source label.
    let logs = sink.logs.lock().expect("sink logs").clone();
    assert_eq!(logs.len(), 3);
    assert!(logs.iter().all(|(_, source, _)| source == "sh-test"));
}

/// `sh -c "exit 3"` → `Failed { code: Some(3) }`.
#[test]
fn non_zero_exit_is_failed() {
    let err = run_streaming(&sh_spec("exit 3", "sh-exit", None), &ctx(), &mut |_, _| {})
        .expect_err("must fail");
    match err {
        ProcessError::Failed {
            label,
            code,
            signal,
            tail,
        } => {
            assert_eq!(label, "sh-exit");
            assert_eq!(code, Some(3));
            assert_eq!(signal, None, "an exit code is not a signal");
            assert!(tail.is_empty(), "no output => empty tail, got {tail:?}");
        }
        other => panic!("expected Failed, got {other:?}"),
    }
}

/// A child killed by a signal has no exit code: it must be reported as a
/// failure, not as a successful run.
#[test]
fn a_child_killed_by_a_signal_is_a_failure() {
    let err = run_streaming(
        &sh_spec("kill -SEGV $$", "segv", None),
        &ctx(),
        &mut |_, _| {},
    )
    .expect_err("a signal-killed child must not be reported as a success");
    match &err {
        ProcessError::Failed {
            label,
            code,
            signal,
            ..
        } => {
            assert_eq!(label, "segv");
            assert_eq!(*code, None, "a signal-killed child has no exit code");
            assert_eq!(*signal, Some(11), "the killing signal must be reported");
        }
        other => panic!("expected Failed, got {other:?}"),
    }
    let message = err.to_string();
    assert!(
        message.contains("SIGSEGV"),
        "the message must name the signal: {message}"
    );
}

/// A background process that keeps stdout open must not stall the run: the
/// run ends with the direct child, not with the pipe EOF.
#[test]
fn a_background_process_holding_stdout_does_not_stall_the_run() {
    let start = Instant::now();
    let out = run_streaming(
        &sh_spec("sleep 5 & exit 0", "background", None),
        &ctx(),
        &mut |_, _| {},
    )
    .expect("the direct child exited successfully");
    let elapsed = start.elapsed();

    assert_eq!(out.status_code, Some(0));
    assert!(
        elapsed < Duration::from_secs(3),
        "the run must not wait for the background child, took {elapsed:?}"
    );
}

/// `Failed.tail` carries the last 20 lines of stderr.
#[test]
fn failed_tail_has_last_20_stderr_lines() {
    let script = "i=1; while [ $i -le 25 ]; do echo \"E$i\" 1>&2; i=$((i+1)); done; exit 1";
    let err = run_streaming(&sh_spec(script, "tail", None), &ctx(), &mut |_, _| {})
        .expect_err("must fail");
    let ProcessError::Failed { tail, .. } = err else {
        panic!("expected Failed, got {err:?}");
    };
    assert!(
        tail.contains("E25"),
        "tail must contain the last line, got {tail:?}"
    );
    assert!(tail.contains("E6"), "20 lines back from E25 starts at E6");
    assert!(
        !tail.contains("E5"),
        "tail must stop at 20 lines, got {tail:?}"
    );
}

/// A missing program → `Spawn` error.
#[test]
fn missing_program_is_spawn_error() {
    let spec = ProcessSpec {
        program: "/nonexistent/fema-missing-program-xyz".into(),
        args: vec!["-c".into(), "true".into()],
        source_label: "missing".into(),
        ..ProcessSpec::default()
    };
    let err = run_streaming(&spec, &ctx(), &mut |_, _| {}).expect_err("must fail");
    match err {
        ProcessError::Spawn { program, .. } => {
            assert!(program.contains("fema-missing-program-xyz"));
        }
        other => panic!("expected Spawn, got {other:?}"),
    }
}

/// Non-UTF-8 output is handled with `String::from_utf8_lossy`.
#[test]
fn non_utf8_output_is_lossy_decoded() {
    let lines: LineLog = Arc::new(Mutex::new(Vec::new()));
    let recorder = lines.clone();
    let mut on_line = move |kind: StreamKind, line: &str| {
        recorder
            .lock()
            .expect("line log")
            .push((kind, line.to_owned()));
    };
    let out = run_streaming(
        &sh_spec("printf 'x\\xffy\\n'", "lossy", None),
        &ctx(),
        &mut on_line,
    )
    .expect("process must succeed");
    assert_eq!(out.stdout_tail, vec!["x\u{FFFD}y".to_owned()]);
    let lines = lines.lock().expect("line log").clone();
    assert!(lines.contains(&(StreamKind::Stdout, "x\u{FFFD}y".to_owned())));
}

/// Cancellation after 200 ms must return `Cancelled` in < 3 s and kill the
/// `sleep` child: the recorded child pid (via `$!`) must be gone.
#[test]
fn cancel_kills_process_group_and_returns_cancelled() {
    let temp = TempDir::new().expect("tempdir");
    let log_file = temp.path().join("run.log");
    let lines: LineLog = Arc::new(Mutex::new(Vec::new()));
    let ctx = ctx();

    // `sleep 30 &` in the background; `$!` is that sleep child's pid. The
    // foreground `wait` keeps the shell alive until the group is killed.
    let recorder = lines.clone();
    let mut on_line = move |kind: StreamKind, line: &str| {
        recorder
            .lock()
            .expect("line log")
            .push((kind, line.to_owned()));
    };

    let canceller = ctx.cancel.clone();
    std::thread::spawn(move || {
        std::thread::sleep(Duration::from_millis(200));
        canceller.cancel();
    });

    let start = Instant::now();
    let result = run_streaming(
        &sh_spec("sleep 30 & echo $!; wait", "cancel-test", Some(&log_file)),
        &ctx,
        &mut on_line,
    );
    let elapsed = start.elapsed();

    let err = result.expect_err("cancelled run must return Cancelled");
    assert!(
        matches!(err, ProcessError::Cancelled(_)),
        "expected Cancelled, got {err:?}"
    );
    assert!(
        elapsed < Duration::from_secs(3),
        "cancellation must return in < 3 s, took {elapsed:?}"
    );

    // The recorded child pid (the background `sleep`) must be gone. This
    // requires the process *group* kill: the sleep is not the direct child.
    let recorded = lines.lock().expect("line log").clone();
    let sleep_pid: u32 = recorded
        .iter()
        .find_map(|(kind, line)| (kind == &StreamKind::Stdout).then(|| line.trim().parse().ok())?)
        .unwrap_or_else(|| panic!("expected the sleep child pid on stdout, got {recorded:?}"));
    let proc_entry = format!("/proc/{sleep_pid}");
    let proc_entry = Path::new(&proc_entry);
    let deadline = Instant::now() + Duration::from_secs(3);
    while proc_entry.exists() {
        assert!(
            Instant::now() < deadline,
            "sleep child (pid {sleep_pid}) must be killed with its process group"
        );
        std::thread::sleep(Duration::from_millis(50));
    }
}

/// `bash_with_env` runs the command after sourcing the given bashrc, in cwd.
#[test]
fn bash_with_env_sources_bashrc_and_runs_command() {
    let temp = TempDir::new().expect("tempdir");
    let bashrc = temp.path().join("env.sh");
    let work = temp.path().join("work");
    std::fs::create_dir_all(&work).expect("work dir");
    std::fs::write(&bashrc, "export FEMA_TEST_MARKER=fema-was-here\n").expect("bashrc");

    let mut spec = bash_with_env(&bashrc, "echo $FEMA_TEST_MARKER", &work);
    spec.source_label = "env-test".into();
    let lines: LineLog = Arc::new(Mutex::new(Vec::new()));
    let recorder = lines.clone();
    let mut on_line = move |kind: StreamKind, line: &str| {
        recorder
            .lock()
            .expect("line log")
            .push((kind, line.to_owned()));
    };
    let out = run_streaming(&spec, &ctx(), &mut on_line).expect("env run must succeed");
    assert_eq!(out.status_code, Some(0));
    let lines = lines.lock().expect("line log").clone();
    assert!(
        lines.contains(&(StreamKind::Stdout, "fema-was-here".to_owned())),
        "command must run with the sourced env, got {lines:?}"
    );
}
