//! External tool locator (`fema-core::tools`, contracts §7).
//!
//! Resolution precedence for every tool: environment variable, then config
//! file, then auto-detection. Auto-detection searches `PATH` (`which`) — or,
//! for OpenFOAM, well-known install locations.
//!
//! The real [`ToolPaths::detect`] reads `~/.config/fema/config.toml`
//! ([`crate::config::FemaConfig`]) and the process environment; injectable
//! versions of both ([`ToolPaths::detect_with`]) make detection unit-testable.

use std::cmp::Ordering;
use std::io::{self, Read};
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::time::{Duration, Instant};

use serde::{Deserialize, Serialize};

use crate::config::FemaConfig;

/// Timeout for the `version()` probes (contracts §7: ~10 s).
const VERSION_TIMEOUT: Duration = Duration::from_secs(10);
/// Poll interval while waiting on a version probe.
const VERSION_POLL: Duration = Duration::from_millis(25);

/// Paths to the external analysis tools. `None` = not found / not configured.
// `deny_unknown_fields` so a typo'd key in `~/.config/fema/config.toml`
// ([toolz] gmsm = ...) is reported instead of silently ignored.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ToolPaths {
    /// Gmsh executable (meshing).
    pub gmsh: Option<PathBuf>,
    /// OpenFOAM `etc/bashrc` (sourced before running OpenFOAM commands).
    pub openfoam_bashrc: Option<PathBuf>,
    /// CalculiX solver executable (`ccx`).
    pub calculix: Option<PathBuf>,
    /// Elmer solver executable (`ElmerSolver`).
    pub elmer: Option<PathBuf>,
}

/// Identifies one external tool.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Tool {
    /// Gmsh (meshing).
    Gmsh,
    /// OpenFOAM (CFD).
    OpenFoam,
    /// CalculiX (structural FEM).
    CalculiX,
    /// Elmer (thermal / multiphysics FEM).
    Elmer,
}

/// Static naming metadata of a [`Tool`], used for user-facing error messages
/// (name, `[tools]` config key, env override).
#[derive(Debug, Clone, Copy)]
struct ToolMeta {
    /// Display name, e.g. "Gmsh".
    name: &'static str,
    /// Key inside the `[tools]` table of `~/.config/fema/config.toml`.
    key: &'static str,
    /// Environment variable that overrides the config file.
    env: &'static str,
}

impl Tool {
    const fn meta(self) -> ToolMeta {
        match self {
            Self::Gmsh => ToolMeta {
                name: "Gmsh",
                key: "gmsh",
                env: "FEMA_GMSH",
            },
            Self::OpenFoam => ToolMeta {
                name: "OpenFOAM",
                key: "openfoam_bashrc",
                env: "FEMA_OPENFOAM_BASHRC",
            },
            Self::CalculiX => ToolMeta {
                name: "CalculiX",
                key: "calculix",
                env: "FEMA_CCX",
            },
            Self::Elmer => ToolMeta {
                name: "Elmer",
                key: "elmer",
                env: "FEMA_ELMER",
            },
        }
    }
}

/// Errors locating or version-probing an external tool (contracts §7).
#[derive(Debug, thiserror::Error)]
pub enum ToolError {
    /// The tool is neither configured (env/config file) nor auto-detected.
    #[error(
        "{tool} not found. Install it or set its path in ~/.config/fema/config.toml ([tools] {key} = \"...\") or ${env}"
    )]
    NotFound {
        /// Display name of the tool, e.g. "Gmsh".
        tool: &'static str,
        /// `[tools]` key of `~/.config/fema/config.toml` to set.
        key: &'static str,
        /// Environment variable that overrides the config file.
        env: &'static str,
    },
    /// The tool was found but invoking it failed (so we report the probe).
    #[error("failed to run {tool}: {msg}")]
    Failed {
        /// Display name of the tool, e.g. "Gmsh".
        tool: &'static str,
        /// What went wrong (plus an output excerpt when available).
        msg: String,
    },
}

impl ToolPaths {
    /// Detects tools from the config file, environment overrides and `PATH`.
    ///
    /// Configuration errors (a broken `config.toml`) are logged via `tracing`
    /// and ignored — detection must never fail; unparseable config entries
    /// behave as if unset.
    #[must_use]
    pub fn detect() -> Self {
        let cfg = match FemaConfig::load() {
            Ok(cfg) => Some(cfg),
            Err(err) => {
                tracing::warn!("ignoring ~/.config/fema/config.toml: {err}");
                None
            }
        };
        Self::detect_with(
            &|name| {
                std::env::var(name)
                    .ok()
                    .filter(|value| !value.trim().is_empty())
            },
            cfg,
            &|name| which::which(name).ok(),
        )
    }

    /// [`ToolPaths::detect`] with injected environment / config / `which`
    /// lookup, so detection can be unit-tested.
    ///
    /// * `env` — environment variable lookup (`None` = not set).
    /// * `cfg` — parsed config file, if present.
    /// * `which` — `PATH` lookup for a command name or path.
    #[must_use]
    pub fn detect_with(
        env: &dyn Fn(&str) -> Option<String>,
        cfg: Option<FemaConfig>,
        which: &dyn Fn(&str) -> Option<PathBuf>,
    ) -> Self {
        let cfg_items = cfg.map(|cfg| cfg.tools).unwrap_or_default();

        let gmsh = resolve_tool(
            tool_env(env, "FEMA_GMSH")
                .or(cfg_items.gmsh.clone())
                .map(|p| expand_tilde(&p)),
            which("gmsh"),
        );
        let calculix = resolve_tool(
            tool_env(env, "FEMA_CCX")
                .or(cfg_items.calculix.clone())
                .map(|p| expand_tilde(&p)),
            calculix_auto(which),
        );
        let elmer = resolve_tool(
            tool_env(env, "FEMA_ELMER")
                .or(cfg_items.elmer.clone())
                .map(|p| expand_tilde(&p)),
            which("ElmerSolver"),
        );
        let openfoam_bashrc = resolve_tool(
            tool_env(env, "FEMA_OPENFOAM_BASHRC")
                .or(cfg_items.openfoam_bashrc)
                .map(|p| expand_tilde(&p)),
            openfoam_auto(env),
        );

        let paths = Self {
            gmsh,
            openfoam_bashrc,
            calculix,
            elmer,
        };
        tracing::debug!(
            "tool detection: gmsh={:?} openfoam_bashrc={:?} calculix={:?} elmer={:?}",
            paths.gmsh,
            paths.openfoam_bashrc,
            paths.calculix,
            paths.elmer
        );
        paths
    }

    /// Returns a tool path if present.
    #[must_use]
    pub fn get(&self, tool: Tool) -> Option<&Path> {
        let path = match tool {
            Tool::Gmsh => &self.gmsh,
            Tool::OpenFoam => &self.openfoam_bashrc,
            Tool::CalculiX => &self.calculix,
            Tool::Elmer => &self.elmer,
        };
        path.as_deref()
    }

    /// Returns the tool path, or [`ToolError::NotFound`] with a hint naming
    /// the config key and env var when the tool is unavailable.
    ///
    /// Configured absolute paths must exist; a bare command name (e.g.
    /// `calculix = "ccx"`) is accepted and resolved through `PATH` at spawn
    /// time.
    ///
    /// # Errors
    /// [`ToolError::NotFound`] when the tool has no usable path.
    pub fn require(&self, tool: Tool) -> Result<&Path, ToolError> {
        let meta = tool.meta();
        self.get(tool)
            .filter(|path| path_is_spawnable(path))
            .ok_or(ToolError::NotFound {
                tool: meta.name,
                key: meta.key,
                env: meta.env,
            })
    }

    /// Probes the version string of a tool.
    ///
    /// * Gmsh: `gmsh --version`
    /// * CalculiX: `ccx -v` (prints to stderr)
    /// * Elmer: `ElmerSolver --version`
    /// * OpenFOAM: `$WM_PROJECT_VERSION` when exported, else
    ///   `bash -c "source <bashrc> && foamVersion"`
    ///
    /// Each probe is limited to [`VERSION_TIMEOUT`] (10 s).
    ///
    /// # Errors
    /// [`ToolError::NotFound`] when the tool is not installed/configured;
    /// [`ToolError::Failed`] when the probe exits non-zero, prints nothing or
    /// hits the timeout.
    pub fn version(&self, tool: Tool) -> Result<String, ToolError> {
        let meta = tool.meta();
        let program = self.require(tool)?.to_path_buf();
        match tool {
            Tool::Gmsh => {
                let mut cmd = Command::new(&program);
                cmd.arg("--version");
                probe_cmd(meta, cmd, &format!("{} --version", program.display()))
            }
            Tool::CalculiX => {
                let mut cmd = Command::new(&program);
                cmd.arg("-v");
                probe_cmd(meta, cmd, &format!("{} -v", program.display()))
            }
            Tool::Elmer => {
                let mut cmd = Command::new(&program);
                cmd.arg("--version");
                probe_cmd(meta, cmd, &format!("{} --version", program.display()))
            }
            Tool::OpenFoam => {
                // A sourced shell (usually the user's) often exports the
                // version already; prefer that over spawning a login-ish bash.
                if let Some(version) = std::env::var("WM_PROJECT_VERSION")
                    .ok()
                    .filter(|value| !value.trim().is_empty())
                {
                    return Ok(format!("OpenFOAM {version}"));
                }
                let bashrc = self.openfoam_bashrc.as_deref().unwrap_or(Path::new(""));
                let script = format!(
                    "source {} && foamVersion",
                    crate::process::shell_quote(bashrc)
                );
                let mut cmd = Command::new("bash");
                cmd.arg("-c").arg(&script);
                probe_cmd(meta, cmd, &format!("bash -c {:?}", script))
            }
        }
    }
}

// ---------------------------------------------------------------- helpers ---

/// Picks `explicit` (env override or config entry) over `auto` (detection).
/// Auto-detected OpenFOAM candidates already verified `etc/bashrc` existence.
fn resolve_tool(explicit: Option<PathBuf>, auto: Option<PathBuf>) -> Option<PathBuf> {
    explicit.or(auto)
}

/// Environment override `FEMA_*`, as a raw path (tilde expanded later).
fn tool_env(env: &dyn Fn(&str) -> Option<String>, name: &str) -> Option<PathBuf> {
    env(name).map(PathBuf::from)
}

/// OpenFOAM auto-detection: `$WM_PROJECT_DIR/etc/bashrc` when set (trusted
/// as-is), else the newest `/usr/lib/openfoam/openfoam*/etc/bashrc`, else the
/// newest `/opt/openfoam*/etc/bashrc`.
fn openfoam_auto(env: &dyn Fn(&str) -> Option<String>) -> Option<PathBuf> {
    if let Some(project_dir) = env("WM_PROJECT_DIR").filter(|dir| !dir.trim().is_empty()) {
        return Some(PathBuf::from(project_dir).join("etc").join("bashrc"));
    }
    newest_openfoam_bashrc(Path::new("/usr/lib/openfoam"))
        .or_else(|| newest_openfoam_bashrc(Path::new("/opt")))
}

/// Finds `openfoam*/etc/bashrc` directly inside `parent` and returns the
/// one with the highest version (numeric-aware when the suffix parses).
fn newest_openfoam_bashrc(parent: &Path) -> Option<PathBuf> {
    let mut best: Option<(String, PathBuf)> = None;
    let entries = std::fs::read_dir(parent).ok()?;
    for entry in entries.flatten() {
        let name = entry.file_name();
        if !name.to_string_lossy().starts_with("openfoam") {
            continue;
        }
        let bashrc_path = entry.path().join("etc").join("bashrc");
        if !bashrc_path.is_file() {
            continue;
        }
        let better = match &best {
            None => true,
            Some((best_name, _)) => matches!(
                openfoam_version_cmp(&name.to_string_lossy(), best_name),
                Ordering::Greater
            ),
        };
        if better {
            best = Some((name.to_string_lossy().into_owned(), bashrc_path));
        }
    }
    best.map(|(_, bashrc)| bashrc)
}

/// Compares two `openfoam<v>`-style directory names: numerically when both
/// suffixes parse as a version number, else lexicographically.
fn openfoam_version_cmp(a: &str, b: &str) -> Ordering {
    let (av, bv) = (
        a.trim_start_matches(|c: char| !c.is_ascii_digit()),
        b.trim_start_matches(|c: char| !c.is_ascii_digit()),
    );
    match (av.parse::<u32>(), bv.parse::<u32>()) {
        (Ok(av), Ok(bv)) => av.cmp(&bv),
        _ => a.cmp(b),
    }
}

/// CalculiX auto-detection: `ccx` on PATH, else the newest `ccx_2.*` binary
/// found in the PATH directories.
fn calculix_auto(which: &dyn Fn(&str) -> Option<PathBuf>) -> Option<PathBuf> {
    if let Some(path) = which("ccx") {
        return Some(path);
    }
    calculix_versioned_in_path()
}

/// Scans the `PATH` directories for a `ccx_2.<x>[…]` executable and returns
/// the highest version found.
fn calculix_versioned_in_path() -> Option<PathBuf> {
    let mut best: Option<(Version, PathBuf)> = None;
    for dir in path_dirs() {
        let entries = match std::fs::read_dir(&dir) {
            Ok(entries) => entries,
            Err(_) => continue,
        };
        for entry in entries.flatten() {
            let name = entry.file_name().to_string_lossy().into_owned();
            let Some(version) = parse_ccx_version(&name) else {
                continue;
            };
            let path = entry.path();
            if !path.is_file() {
                continue;
            }
            let better = match &best {
                None => true,
                Some((best_version, _)) => version > *best_version,
            };
            if better {
                best = Some((version, path));
            }
        }
    }
    best.map(|(_, path)| path)
}

/// Parsed CalculiX sort key for names like `ccx_2.22`; only minor versions of
/// the `2.x` series are recognized (other names return `None` from the parser).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
struct Version(u32, u32);

/// Parses a `ccx_2.<minor>` binary name into a [`Version`].
fn parse_ccx_version(name: &str) -> Option<Version> {
    let rest = name.strip_prefix("ccx_2.")?;
    let digits: String = rest.chars().take_while(|c| c.is_ascii_digit()).collect();
    if digits.is_empty() {
        return None;
    }
    Some(Version(2, digits.parse().ok()?))
}

/// `PATH` entries as directories.
fn path_dirs() -> Vec<PathBuf> {
    std::env::var("PATH")
        .map(|value| std::env::split_paths(&value).collect())
        .unwrap_or_default()
}

/// A configured path is spawnable when it is a bare command name (resolved
/// through `PATH` later) or an existing file.
fn path_is_spawnable(path: &Path) -> bool {
    path.file_name() == Some(path.as_os_str()) || path.is_file()
}

/// Expands a leading `~` (or `~/`) to the user's home directory.
fn expand_tilde(path: &Path) -> PathBuf {
    let Some(text) = path.to_str() else {
        return path.to_path_buf();
    };
    let Some(rest) = text
        .strip_prefix("~/")
        .or_else(|| (text == "~").then_some(""))
    else {
        return path.to_path_buf();
    };
    match dirs::home_dir() {
        Some(home) if !home.as_os_str().is_empty() => home.join(rest),
        _ => path.to_path_buf(),
    }
}

// ------------------------------------------------------------ version run ---

/// Runs a version probe with a timeout, returning its stdout+stderr.
///
/// Both pipes are drained by reader threads while the child runs: a probe
/// that prints more than the pipe buffer (~64 KB) would otherwise block on
/// write and turn a quick version line into a full timeout.
fn run_with_timeout(
    cmd: &mut Command,
    timeout: Duration,
) -> Result<(std::process::ExitStatus, Vec<u8>, Vec<u8>), io::Error> {
    cmd.stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped());
    let mut child = cmd.spawn()?;
    let mut stdout = child.stdout.take().expect("stdout was just piped");
    let mut stderr = child.stderr.take().expect("stderr was just piped");
    let out_handle = std::thread::spawn(move || {
        let mut out = Vec::new();
        let _ = stdout.read_to_end(&mut out);
        out
    });
    let err_handle = std::thread::spawn(move || {
        let mut err = Vec::new();
        let _ = stderr.read_to_end(&mut err);
        err
    });

    let deadline = Instant::now() + timeout;
    let status = loop {
        if let Some(status) = child.try_wait()? {
            break status;
        }
        if Instant::now() >= deadline {
            let _ = child.kill();
            let _ = child.wait();
            return Err(io::Error::new(
                io::ErrorKind::TimedOut,
                format!("timed out after {timeout:?}"),
            ));
        }
        std::thread::sleep(VERSION_POLL);
    };
    // The readers see EOF once the child (and any descendants holding the
    // write end) are gone, so they finish shortly after exit/kill.
    let out = out_handle
        .join()
        .unwrap_or_else(|_| panic!("stdout reader panicked"));
    let err = err_handle
        .join()
        .unwrap_or_else(|_| panic!("stderr reader panicked"));
    Ok((status, out, err))
}

/// Runs a prepared version-probe [`Command`] with [`VERSION_TIMEOUT`] and
/// extracts the version line (first non-empty stdout line, else stderr).
fn probe_cmd(meta: ToolMeta, mut cmd: Command, shown: &str) -> Result<String, ToolError> {
    match run_with_timeout(&mut cmd, VERSION_TIMEOUT) {
        Ok((status, stdout, stderr)) if status.success() => first_nonempty_line(&stdout)
            .or_else(|| first_nonempty_line(&stderr))
            .ok_or(ToolError::Failed {
                tool: meta.name,
                msg: format!("{shown} exited successfully but printed no version"),
            }),
        Ok((status, stdout, stderr)) => Err(ToolError::Failed {
            tool: meta.name,
            msg: format!(
                "{shown} exited with status {status}\n{}",
                output_excerpt(&stdout, &stderr)
            ),
        }),
        Err(err) => Err(ToolError::Failed {
            tool: meta.name,
            msg: format!("{shown}: {err}\n{}", output_excerpt(b"", b"")),
        }),
    }
}

/// First non-empty, trimmed line of a captured stream.
fn first_nonempty_line(data: &[u8]) -> Option<String> {
    let text = String::from_utf8_lossy(data);
    text.lines()
        .map(str::trim)
        .find(|line| !line.is_empty())
        .map(str::to_owned)
}

/// A short (≤400 chars) excerpt of the combined probe output for error notes.
fn output_excerpt(stdout: &[u8], stderr: &[u8]) -> String {
    let mut text = String::new();
    if !stdout.is_empty() {
        text.push_str(&String::from_utf8_lossy(stdout));
    }
    if !stderr.is_empty() {
        if !text.is_empty() {
            text.push(' ');
        }
        text.push_str(&String::from_utf8_lossy(stderr));
    }
    let text = text.trim();
    if text.is_empty() {
        "(no output)".to_owned()
    } else if text.len() > 400 {
        let cut = text
            .char_indices()
            .nth(400)
            .map(|(idx, _)| idx)
            .unwrap_or(text.len());
        format!("{}…", &text[..cut])
    } else {
        text.to_owned()
    }
}

// ------------------------------------------------------------------- tests ---

#[cfg(test)]
mod tests {
    use super::*;

    /// `PATH` lookup stub: returns fixed results for the three probe-able names.
    fn fake_which(name: &str) -> Option<PathBuf> {
        match name {
            "gmsh" => Some(PathBuf::from("/usr/bin/gmsh")),
            "ccx" => Some(PathBuf::from("/usr/bin/ccx")),
            "ElmerSolver" => Some(PathBuf::from("/opt/elmer/ElmerSolver")),
            _ => None,
        }
    }

    fn config(tools: ToolPaths) -> Option<FemaConfig> {
        Some(FemaConfig { tools })
    }

    #[test]
    fn env_beats_config_beats_which() {
        let env = |name: &str| -> Option<String> {
            match name {
                "FEMA_GMSH" => Some("/env/gmsh".to_owned()),
                _ => None,
            }
        };
        let cfg = config(ToolPaths {
            gmsh: Some(PathBuf::from("/cfg/gmsh")),
            openfoam_bashrc: None,
            calculix: None,
            elmer: None,
        });
        let paths = ToolPaths::detect_with(&env, cfg, &fake_which);
        // env > config > which
        assert_eq!(paths.gmsh.as_deref(), Some(Path::new("/env/gmsh")));
        // config unset for elmer -> which wins
        assert_eq!(
            paths.elmer.as_deref(),
            Some(Path::new("/opt/elmer/ElmerSolver"))
        );
        // config unset for calculix -> which("ccx") wins
        assert_eq!(paths.calculix.as_deref(), Some(Path::new("/usr/bin/ccx")));
    }

    #[test]
    fn config_beats_which_when_env_unset() {
        let cfg = config(ToolPaths {
            gmsh: Some(PathBuf::from("/cfg/gmsh")),
            openfoam_bashrc: None,
            calculix: None,
            elmer: Some(PathBuf::from("/cfg/ElmerSolver")),
        });
        let paths = ToolPaths::detect_with(&|_| None, cfg, &fake_which);
        assert_eq!(paths.gmsh.as_deref(), Some(Path::new("/cfg/gmsh")));
        assert_eq!(paths.elmer.as_deref(), Some(Path::new("/cfg/ElmerSolver")));
    }

    #[test]
    fn which_is_last_resort() {
        let paths = ToolPaths::detect_with(&|_| None, None, &fake_which);
        assert_eq!(paths.gmsh.as_deref(), Some(Path::new("/usr/bin/gmsh")));
        assert_eq!(paths.calculix.as_deref(), Some(Path::new("/usr/bin/ccx")));
        assert_eq!(
            paths.elmer.as_deref(),
            Some(Path::new("/opt/elmer/ElmerSolver"))
        );
    }

    #[test]
    fn nothing_found_yields_defaults() {
        let paths = ToolPaths::detect_with(&|_| None, None, &|_| None);
        assert_eq!(paths, ToolPaths::default());
    }

    #[test]
    fn tilde_is_expanded() {
        let home = dirs::home_dir().expect("test needs a home directory");
        let paths = ToolPaths::detect_with(
            &|name| (name == "FEMA_ELMER").then(|| "~/bin/ElmerSolver".to_owned()),
            None,
            &|_| None,
        );
        assert_eq!(paths.elmer, Some(home.join("bin/ElmerSolver")));
    }

    #[test]
    fn config_tilde_is_expanded() {
        let home = dirs::home_dir().expect("test needs a home directory");
        let paths = ToolPaths::detect_with(
            &|_| None,
            config(ToolPaths {
                gmsh: Some(PathBuf::from("~/bin/gmsh")),
                ..ToolPaths::default()
            }),
            &|_| None,
        );
        assert_eq!(paths.gmsh, Some(home.join("bin/gmsh")));
    }

    #[test]
    fn openfoam_env_project_dir_beats_config() {
        // WM_PROJECT_DIR is part of the *auto-detect* tier: the FEMA_* env
        // override and the config file both rank above it.
        let env = |name: &str| -> Option<String> {
            match name {
                "WM_PROJECT_DIR" => Some("/wm-2412".to_owned()),
                _ => None,
            }
        };
        let paths = ToolPaths::detect_with(&env, None, &|_| None);
        assert_eq!(
            paths.openfoam_bashrc.as_deref(),
            Some(Path::new("/wm-2412/etc/bashrc"))
        );

        let paths = ToolPaths::detect_with(
            &env,
            config(ToolPaths {
                gmsh: None,
                openfoam_bashrc: Some(PathBuf::from("/cfg/bashrc")),
                calculix: None,
                elmer: None,
            }),
            &|_| None,
        );
        assert_eq!(
            paths.openfoam_bashrc.as_deref(),
            Some(Path::new("/cfg/bashrc"))
        );
    }

    #[test]
    fn openfoam_env_override_beats_everything() {
        let env = |name: &str| -> Option<String> {
            match name {
                "FEMA_OPENFOAM_BASHRC" => Some("/env/bashrc".to_owned()),
                "WM_PROJECT_DIR" => Some("/wm-2412".to_owned()),
                _ => None,
            }
        };
        let paths = ToolPaths::detect_with(&env, None, &|_| None);
        assert_eq!(
            paths.openfoam_bashrc.as_deref(),
            Some(Path::new("/env/bashrc"))
        );
    }

    #[test]
    fn require_not_found_mentions_config_and_env() {
        let err = ToolPaths::default()
            .require(Tool::Gmsh)
            .expect_err("empty paths must fail");
        let msg = err.to_string();
        assert!(msg.contains("config.toml"), "unexpected message: {msg}");
        assert!(msg.contains("FEMA_GMSH"), "unexpected message: {msg}");
        assert!(msg.contains("Gmsh"), "unexpected message: {msg}");
    }

    #[test]
    fn require_reports_all_tools_not_found() {
        let paths = ToolPaths::default();
        for tool in [Tool::Gmsh, Tool::OpenFoam, Tool::CalculiX, Tool::Elmer] {
            assert!(
                matches!(paths.require(tool), Err(ToolError::NotFound { .. })),
                "{tool:?}"
            );
        }
    }

    #[test]
    fn require_checks_configured_path_existence() {
        let paths = ToolPaths {
            calculix: Some(PathBuf::from("/nonexistent/ccx")),
            ..ToolPaths::default()
        };
        assert!(matches!(
            paths.require(Tool::CalculiX),
            Err(ToolError::NotFound { .. })
        ));
    }

    #[test]
    fn require_accepts_bare_command_name() {
        let paths = ToolPaths {
            calculix: Some(PathBuf::from("ccx")),
            ..ToolPaths::default()
        };
        assert_eq!(paths.require(Tool::CalculiX).ok(), Some(Path::new("ccx")));
    }

    #[test]
    fn version_not_found_without_tool() {
        let paths = ToolPaths::default();
        let err = paths
            .version(Tool::Gmsh)
            .expect_err("must fail without gmsh");
        assert!(matches!(
            err,
            ToolError::NotFound {
                tool: "Gmsh",
                key: "gmsh",
                env: "FEMA_GMSH"
            }
        ));
    }

    #[test]
    fn version_not_found_for_nonexistent_path() {
        let paths = ToolPaths {
            gmsh: Some(PathBuf::from("/nonexistent/gmsh")),
            ..ToolPaths::default()
        };
        assert!(matches!(
            paths.version(Tool::Gmsh),
            Err(ToolError::NotFound { .. })
        ));
    }

    #[test]
    fn expand_tilde_cases() {
        let home = dirs::home_dir().expect("test needs a home directory");
        assert_eq!(expand_tilde(Path::new("~/x/a")), home.join("x/a"));
        assert_eq!(expand_tilde(Path::new("~")), home);
        assert_eq!(
            expand_tilde(Path::new("/abs/~/p")),
            PathBuf::from("/abs/~/p")
        );
    }

    #[test]
    fn openfoam_version_compare_numeric() {
        assert_eq!(
            openfoam_version_cmp("openfoam10", "openfoam9"),
            Ordering::Greater
        );
        assert_eq!(
            openfoam_version_cmp("openfoam2412", "openfoam2312"),
            Ordering::Greater
        );
        assert_eq!(
            openfoam_version_cmp("openfoam2412", "openfoam2412"),
            Ordering::Equal
        );
    }

    #[test]
    fn parse_ccx_version_names() {
        assert_eq!(parse_ccx_version("ccx_2.22"), Some(Version(2, 22)));
        assert_eq!(parse_ccx_version("ccx_2.19"), Some(Version(2, 19)));
        assert!(parse_ccx_version("ccx").is_none());
        assert!(parse_ccx_version("ccx_2").is_none());
        assert!(parse_ccx_version("other").is_none());
    }

    #[test]
    fn first_nonempty_line_picks_stdout() {
        assert_eq!(
            first_nonempty_line(b"\n\n 4.13.1 \n"),
            Some("4.13.1".to_owned())
        );
        assert_eq!(first_nonempty_line(b""), None);
    }
}
