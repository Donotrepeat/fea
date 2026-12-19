//! OpenFOAM environment and command runner (contracts §7, decision D10).
//!
//! Locates the OpenFOAM `etc/bashrc` of an ESI/OpenCFD installation and runs
//! commands inside its bash environment. Every command is a *fresh*
//! `bash -c "source <bashrc> >/dev/null 2>&1 && <cmd>"`, so the PATH and
//! `WM_PROJECT_DIR` exported by the bashrc are re-derived each time — nothing
//! is cached across commands.
//!
//! Target: OpenFOAM ESI/OpenCFD ≥ v2312 (recommended), ≥ v2206 (hard
//! minimum); see [`check_version`].
//!
//! # CI / container runner notes (decision D10)
//!
//! CI runs OpenFOAM in the pinned `opencfd/openfoam-default:<tag>` container
//! configured in `.github/workflows/ci.yml` (the authoritative source for the
//! container env — `FEMA_OPENFOAM_BASHRC`, root OpenMPI flags and the
//! `blockMesh -help` probe). `bash_with_env` sources the bashrc through a
//! non-errexit `bash -c` because its config helpers return 1 internally; root
//! container mpirun needs the OpenMPI root env flags the workflow sets. The
//! M5-20/M5-21 benchmarks run serially (`processes = 1`).

use std::path::{Path, PathBuf};
use std::sync::Arc;

use fema_core::process::{ProcessError, ProcessOutput, bash_with_env, run_streaming};
use fema_core::progress::{CancelToken, NullSink, RunContext};
use fema_core::{Tool, ToolError, ToolPaths};

/// Lowest ESI/OpenCFD version fema is tested against (v2312).
pub const RECOMMENDED_VERSION: u32 = 2312;
/// Lowest ESI/OpenCFD version fema accepts at all (v2206); below this, runs error out.
pub const REQUIRED_VERSION: u32 = 2206;

/// A discovered OpenFOAM installation, identified by its `etc/bashrc`.
///
/// Sourcing that file in a fresh `bash -c` puts `blockMesh`, `snappyHexMesh`,
/// the solvers and utilities on `PATH` and exports `WM_PROJECT_DIR`, which is
/// all subprocesses need.
#[derive(Debug, Clone, PartialEq)]
pub struct OpenfoamEnv {
    /// Absolute path of the OpenFOAM `etc/bashrc` to source before every command.
    pub bashrc: PathBuf,
}

/// Locates the OpenFOAM installation from a [`ToolPaths`] configuration
/// (env override `FEMA_OPENFOAM_BASHRC`, `[tools] openfoam_bashrc` in the fema
/// config, or auto-detection — all handled by `ToolPaths` / M0-10).
///
/// # Errors
/// [`ToolError::NotFound`] when no usable `etc/bashrc` is configured or found.
pub fn discover(config: &ToolPaths) -> Result<OpenfoamEnv, ToolError> {
    let bashrc = config.require(Tool::OpenFoam)?;
    tracing::debug!("openfoam bashrc: {}", bashrc.display());
    Ok(OpenfoamEnv {
        bashrc: bashrc.to_path_buf(),
    })
}

/// Runs `cmd` inside the OpenFOAM bash environment, in `cwd`.
///
/// Each call spawns a fresh `bash -c "source <bashrc> >/dev/null 2>&1 &&
/// <cmd>"` (contracts §7) so the sourced `PATH` / `WM_PROJECT_DIR` are
/// re-derived per command. Output lines are forwarded to `ctx` as
/// [`ProgressEvent::Log`] events (labelled with the command's first word) and
/// the whole process group is killed when `ctx.cancel` fires.
///
/// # Errors
/// [`ProcessError`] from `fema_core::process::run_streaming`: spawn failure,
/// non-zero exit (with a tail of the output), or cancellation.
pub fn run_cmd(
    env: &OpenfoamEnv,
    cwd: &Path,
    cmd: &str,
    ctx: &RunContext,
) -> Result<ProcessOutput, ProcessError> {
    let spec = bash_with_env(&env.bashrc, cmd, cwd);
    run_streaming(&spec, ctx, &mut |_, _| {})
}

/// Like [`run_cmd`], but also hands every output line to `on_line` as it
/// arrives (task M5-15: the solver's live residual parser consumes these).
/// Progress events are still forwarded to `ctx` as in [`run_cmd`].
///
/// # Errors
/// [`ProcessError`] from `fema_core::process::run_streaming`: spawn failure,
/// non-zero exit (with a tail of the output), or cancellation.
pub fn run_cmd_lines(
    env: &OpenfoamEnv,
    cwd: &Path,
    cmd: &str,
    ctx: &RunContext,
    on_line: &mut dyn FnMut(&str),
) -> Result<ProcessOutput, ProcessError> {
    let spec = bash_with_env(&env.bashrc, cmd, cwd);
    run_streaming(&spec, ctx, &mut |_, line| on_line(line))
}

/// Returns the OpenFOAM version of `env`, e.g. `"v2312"`.
///
/// Prefers `$WM_PROJECT_VERSION` (exported by the ESI bashrc); falls back to
/// the `blockMesh -help` banner (`Version: vXXXX`) when the variable is not
/// exported. Does not apply the support gate — callers decide via
/// [`check_version`].
///
/// # Errors
/// [`ToolError::Failed`] when neither probe yields a parseable version.
pub fn openfoam_version(env: &OpenfoamEnv) -> Result<String, ToolError> {
    // A silent context: version probing must not spam progress/log events.
    let ctx = RunContext {
        progress: Arc::new(NullSink),
        cancel: CancelToken::new(),
        tools: ToolPaths::default(),
    };
    // The probes run nothing from the case; any writable directory will do.
    let cwd = std::env::temp_dir();

    if let Ok(out) = run_cmd(env, &cwd, "printf '%s\\n' \"$WM_PROJECT_VERSION\"", &ctx)
        && let Some(version) = out
            .stdout_tail
            .iter()
            .map(|line| line.trim())
            .find(|line| !line.is_empty())
    {
        tracing::info!("OpenFOAM version (WM_PROJECT_VERSION): {version}");
        return Ok(version.to_owned());
    }

    // Fallback: the banner of a trivial utility invocation.
    let out = run_cmd(env, &cwd, "blockMesh -help", &ctx).map_err(|err| ToolError::Failed {
        tool: "OpenFOAM",
        msg: format!("version probe failed: {err}"),
    })?;
    let combined = out
        .stdout_tail
        .iter()
        .chain(&out.stderr_tail)
        .cloned()
        .collect::<Vec<_>>()
        .join("\n");
    match parse_esi_version(&combined) {
        Some(_) => {
            let version = first_version_token(&combined);
            tracing::info!("OpenFOAM version (blockMesh banner): {version}");
            Ok(version)
        }
        None => Err(ToolError::Failed {
            tool: "OpenFOAM",
            msg: "could not parse the OpenFOAM version from $WM_PROJECT_VERSION or the \
                  blockMesh banner"
                .to_owned(),
        }),
    }
}

/// Checks a reported OpenFOAM version against the support gate (decision D10):
///
/// * ≥ v2312 — fully supported (logged at `info`).
/// * v2206..v2312 — supported, but warned about.
/// * < v2206 — error.
/// * unparseable (e.g. a Foundation or versionless build) — allowed with a
///   warning: fema cannot tell, so it must not hard-fail.
///
/// # Errors
/// [`ToolError::Failed`] when the version is a parseable ESI version below
/// [`REQUIRED_VERSION`].
pub fn check_version(version: &str) -> Result<(), ToolError> {
    match parse_esi_version(version) {
        Some(v) if v < REQUIRED_VERSION => Err(ToolError::Failed {
            tool: "OpenFOAM",
            msg: format!(
                "OpenFOAM {version} is too old: fema requires ESI/OpenCFD v{REQUIRED_VERSION} \
                 or newer (recommended v{RECOMMENDED_VERSION})"
            ),
        }),
        Some(v) if v < RECOMMENDED_VERSION => {
            tracing::warn!(
                "OpenFOAM v{v} is below the recommended v{RECOMMENDED_VERSION}; \
                 some features may not work"
            );
            Ok(())
        }
        Some(v) => {
            tracing::info!("OpenFOAM v{v} satisfies the version gate (≥ v{RECOMMENDED_VERSION})");
            Ok(())
        }
        None => {
            tracing::warn!("could not parse OpenFOAM version '{version}'; continuing anyway");
            Ok(())
        }
    }
}

/// Parses an ESI/OpenCFD version number out of free-form text: accepts `v2312`
/// or `2312` as a standalone token, the token after `Version:` in a banner
/// line, or the first token containing a bare version number.
///
/// Non-ESI schemes (`2.4.0`, `10` Foundation-style) parse only when they are
/// bare numbers; dotted versions return `None`.
#[must_use]
pub fn parse_esi_version(text: &str) -> Option<u32> {
    let tokens: Vec<&str> = text.split_whitespace().collect();
    // Prefer the token right after `Version:` (OpenFOAM banner style).
    for (i, token) in tokens.iter().enumerate() {
        if token.trim_end_matches(':').eq_ignore_ascii_case("Version")
            && let Some(next) = tokens.get(i + 1).and_then(|token| version_token(token))
        {
            return Some(next);
        }
    }
    tokens.iter().find_map(|token| version_token(token))
}

/// Extracts the first version-looking token of `text` as a display string
/// (`"v2312"`), given that [`parse_esi_version`] already found one.
fn first_version_token(text: &str) -> String {
    let tokens: Vec<&str> = text.split_whitespace().collect();
    for (i, token) in tokens.iter().enumerate() {
        if token.trim_end_matches(':').eq_ignore_ascii_case("Version")
            && let Some(next) = tokens.get(i + 1)
            && version_token(next).is_some()
        {
            return (*next).to_owned();
        }
    }
    tokens
        .iter()
        .find(|token| version_token(token).is_some())
        .map(|token| (*token).to_owned())
        .unwrap_or_default()
}

/// `"v2312"`, `"2312"`, `"(v2312)"`, `"v2312,"` → `Some(2312)`; anything
/// without a `v`+digit or bare-digit core → `None`.
fn version_token(token: &str) -> Option<u32> {
    let trimmed = token.trim_matches(|c: char| c != 'v' && !c.is_ascii_digit());
    let core = trimmed.strip_prefix('v').unwrap_or(trimmed);
    core.parse::<u32>().ok().filter(|v| *v > 0)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::Mutex;
    use std::time::{Duration, Instant};

    use fema_core::progress::{ProgressEvent, ProgressSink};
    use tempfile::TempDir;

    /// Checked-in fake `etc/bashrc`: exports `WM_PROJECT_VERSION=v2312` and
    /// `WM_PROJECT_DIR` pointing at its own fake install root. See
    /// `tests/fixtures/openfoam-v2312/`.
    fn fake_bashrc() -> PathBuf {
        Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/openfoam-v2312/etc/bashrc")
    }

    /// A silent run context with a fresh cancel token.
    fn ctx() -> RunContext {
        RunContext {
            progress: Arc::new(NullSink),
            cancel: CancelToken::new(),
            tools: ToolPaths::default(),
        }
    }

    /// Progress sink that records log lines, for inspecting command output
    /// through the `ctx` side channel.
    #[derive(Clone, Default)]
    struct LineSink(Arc<Mutex<Vec<String>>>);

    impl ProgressSink for LineSink {
        fn event(&self, ev: ProgressEvent) {
            if let ProgressEvent::Log { line, .. } = ev {
                self.0.lock().expect("line log").push(line);
            }
        }
    }

    fn env_with_bashrc(bashrc: &Path) -> OpenfoamEnv {
        discover(&ToolPaths {
            openfoam_bashrc: Some(bashrc.to_path_buf()),
            ..ToolPaths::default()
        })
        .expect("configured bashrc must be discoverable")
    }

    /// True while any *live* (non-zombie) process remains in process group
    /// `pgid`; used to assert that cancellation killed the whole group.
    fn group_has_live_process(pgid: u32) -> bool {
        let Ok(entries) = std::fs::read_dir("/proc") else {
            return false; // no /proc — cannot check, do not fail the test
        };
        for entry in entries.flatten() {
            if entry.file_name().to_string_lossy().parse::<u32>().is_err() {
                continue; // not a /proc/<pid> entry
            }
            let Ok(stat) = std::fs::read_to_string(entry.path().join("stat")) else {
                continue; // process may have exited while we read
            };
            let Some((_, rest)) = stat.rsplit_once(')') else {
                continue;
            };
            let fields: Vec<&str> = rest.split_whitespace().collect();
            if fields.len() < 3 {
                continue;
            }
            // After "pid (comm)": state, ppid, pgrp, ...
            if fields[2].parse::<u32>() == Ok(pgid) && fields[0] != "Z" {
                return true;
            }
        }
        false
    }

    #[test]
    fn discover_errors_without_openfoam() {
        let err = discover(&ToolPaths::default()).expect_err("must fail");
        assert!(
            matches!(
                err,
                ToolError::NotFound {
                    tool: "OpenFOAM",
                    key: "openfoam_bashrc",
                    env: "FEMA_OPENFOAM_BASHRC"
                }
            ),
            "unexpected error: {err}"
        );
        assert!(err.to_string().contains("FEMA_OPENFOAM_BASHRC"));
    }

    #[test]
    fn discover_errors_for_nonexistent_bashrc() {
        let paths = ToolPaths {
            openfoam_bashrc: Some(PathBuf::from("/nonexistent/etc/bashrc")),
            ..ToolPaths::default()
        };
        assert!(matches!(discover(&paths), Err(ToolError::NotFound { .. })));
    }

    #[test]
    fn discover_finds_fixture_bashrc() {
        let env = discover(&ToolPaths {
            openfoam_bashrc: Some(fake_bashrc()),
            ..ToolPaths::default()
        })
        .expect("fixture bashrc must be discoverable");
        assert_eq!(env.bashrc, fake_bashrc());
    }

    #[test]
    fn run_cmd_sees_sourced_env() {
        let env = env_with_bashrc(&fake_bashrc());
        let work = TempDir::new().expect("tempdir");
        let out = run_cmd(&env, work.path(), "echo \"$WM_PROJECT_VERSION\"", &ctx())
            .expect("run must succeed");
        assert_eq!(out.status_code, Some(0));
        assert!(
            out.stdout_tail.iter().any(|line| line.trim() == "v2312"),
            "command must see WM_PROJECT_VERSION from the bashrc, got {:?}",
            out.stdout_tail
        );
    }

    #[test]
    fn run_cmd_exports_project_dir() {
        let env = env_with_bashrc(&fake_bashrc());
        let work = TempDir::new().expect("tempdir");
        let out = run_cmd(
            &env,
            work.path(),
            "test -n \"$WM_PROJECT_DIR\" && echo dir-set",
            &ctx(),
        )
        .expect("run must succeed");
        assert!(
            out.stdout_tail.iter().any(|line| line.trim() == "dir-set"),
            "WM_PROJECT_DIR must be exported, got {:?}",
            out.stdout_tail
        );
    }

    #[test]
    fn run_cmd_reports_nonzero_exit() {
        let env = env_with_bashrc(&fake_bashrc());
        let work = TempDir::new().expect("tempdir");
        let err = run_cmd(&env, work.path(), "exit 3", &ctx()).expect_err("must fail");
        assert!(
            matches!(&err, ProcessError::Failed { code: Some(3), .. }),
            "unexpected error: {err}"
        );
    }

    #[test]
    fn run_cmd_is_fresh_bash_each_time() {
        // A variable set in one command must not leak into the next.
        let env = env_with_bashrc(&fake_bashrc());
        let work = TempDir::new().expect("tempdir");
        run_cmd(&env, work.path(), "export FEMA_LEAK=1", &ctx()).expect("set must succeed");
        let out = run_cmd(&env, work.path(), "echo \"${FEMA_LEAK:-unset}\"", &ctx())
            .expect("probe must succeed");
        assert!(
            out.stdout_tail.iter().any(|line| line.trim() == "unset"),
            "env must not leak between commands, got {:?}",
            out.stdout_tail
        );
    }

    #[test]
    fn openfoam_version_reads_wm_project_version() {
        let env = env_with_bashrc(&fake_bashrc());
        let version = openfoam_version(&env).expect("version must parse");
        assert_eq!(version, "v2312");
        assert_eq!(parse_esi_version(&version), Some(2312));
    }

    #[test]
    fn parse_esi_version_forms() {
        assert_eq!(parse_esi_version("v2312"), Some(2312));
        assert_eq!(parse_esi_version("2312"), Some(2312));
        assert_eq!(parse_esi_version("Version: v2412"), Some(2412));
        assert_eq!(
            parse_esi_version(" \\ / O peration | Version: v2312 "),
            Some(2312)
        );
        assert_eq!(parse_esi_version("v2412,"), Some(2412));
        assert_eq!(parse_esi_version("installed: (v2312)"), Some(2312));
        assert_eq!(parse_esi_version("no version here"), None);
        assert_eq!(parse_esi_version(""), None);
        assert_eq!(parse_esi_version("2.4.0"), None);
        assert_eq!(parse_esi_version("Version: unknown"), None);
    }

    #[test]
    fn check_version_gates() {
        check_version("v2312").expect("recommended version passes");
        check_version("v2412").expect("newer version passes");
        check_version("2312").expect("unadorned form passes");
        // 2206..2312 warns but passes.
        check_version("v2206").expect("hard minimum passes");
        check_version("2306").expect("between gates passes with a warning");
        // Below v2206 errors.
        let err = check_version("2112").expect_err("too old must fail");
        assert!(
            matches!(
                err,
                ToolError::Failed {
                    tool: "OpenFOAM",
                    ..
                }
            ),
            "unexpected error: {err}"
        );
        assert!(err.to_string().contains("v2206"));
        // Unparseable versions are allowed with a warning.
        check_version("2.4.0").expect("non-ESI version string must not hard-fail");
        check_version("").expect("empty must not hard-fail");
    }

    #[test]
    fn cancelled_run_kills_whole_process_group() {
        let temp = TempDir::new().expect("tempdir");
        let bashrc = temp.path().join("bashrc");
        std::fs::write(&bashrc, "true\n").expect("bashrc");
        let env = env_with_bashrc(&bashrc);

        let lines = LineSink::default();
        let ctx = RunContext {
            progress: Arc::new(lines.clone()),
            cancel: CancelToken::new(),
            tools: ToolPaths::default(),
        };
        // The bash pid (== process group id, see run_streaming) plus the pid
        // of its background child, both printed before the long sleep.
        let cancel = ctx.cancel.clone();
        std::thread::spawn(move || {
            std::thread::sleep(Duration::from_millis(300));
            cancel.cancel();
        });

        let started = Instant::now();
        let err = run_cmd(
            &env,
            temp.path(),
            "echo $$; sleep 30 & echo $!; sleep 30; wait",
            &ctx,
        )
        .expect_err("cancelled run must return an error");
        assert!(
            started.elapsed() < Duration::from_secs(5),
            "must return promptly"
        );
        assert!(
            matches!(err, ProcessError::Cancelled(_)),
            "exit path must be cancellation, got {err}"
        );

        let logged = lines.0.lock().expect("line log").clone();
        let bash_pid: u32 = logged
            .first()
            .and_then(|line| line.trim().parse().ok())
            .unwrap_or_else(|| panic!("expected the bash pid on stdout, got {logged:?}"));

        // The whole group (bash + both sleeps) must be gone shortly after.
        let deadline = Instant::now() + Duration::from_secs(3);
        while group_has_live_process(bash_pid) {
            assert!(
                Instant::now() < deadline,
                "process group {bash_pid} must be killed on cancellation"
            );
            std::thread::sleep(Duration::from_millis(50));
        }
    }

    /// Real-OpenFOAM smoke test, only run with `--features test-openfoam`.
    #[test]
    #[cfg_attr(
        not(feature = "test-openfoam"),
        ignore = "requires openfoam: enable feature test-openfoam"
    )]
    fn real_openfoam_discovery_blockmesh_and_version() {
        let _ = fema_testkit::require_tool(fema_core::Tool::OpenFoam);
        let env = discover(&ToolPaths::detect())
            .expect("OpenFOAM must be discoverable after require_tool succeeded");
        let ctx = ctx();

        // blockMesh -help exits 0 and prints a usage banner (contracts §7).
        let out = run_cmd(&env, &std::env::temp_dir(), "blockMesh -help", &ctx)
            .expect("blockMesh -help must run");
        assert_eq!(out.status_code, Some(0));
        assert!(
            out.stdout_tail
                .iter()
                .chain(&out.stderr_tail)
                .any(|line| line.contains("Usage")),
            "blockMesh -help must print a usage banner, got {:?} / {:?}",
            out.stdout_tail,
            out.stderr_tail
        );

        // The version must parse and satisfy the support gate.
        let version = openfoam_version(&env).expect("version must parse");
        assert!(
            parse_esi_version(&version).is_some(),
            "unparseable version: {version}"
        );
        check_version(&version).expect("installed OpenFOAM must satisfy the version gate");
    }
}
