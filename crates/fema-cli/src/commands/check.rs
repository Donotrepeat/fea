//! `fema check` — validate a case file and its dependencies (task M1-30).
//!
//! Prints a ✓/✗ checklist to stdout: case parse, semantic validation
//! diagnostics, geometry file, and the external tools the case actually
//! needs (gmsh only for STEP/STL geometry — a pre-meshed `.msh` needs no
//! tool; OpenFOAM for CFD analyses).
//!
//! Since task M4-24 the *core* of this command (checks, plain-text checklist
//! lines, suggested exit status) lives in [`fema_pipeline::check`] so the GUI
//! can share it; this module only applies the `console` styling, detects the
//! tools honoring the global `--config` flag, and maps the result to the
//! exit codes (contracts §15): `0` no problems, `2` validation error
//! (including parse failures), `3` a required tool is missing.

use std::path::Path;

use anyhow::Result;
use console::style;
use fema_core::config::FemaConfig;
use fema_core::tools::ToolPaths;
use fema_pipeline::check::{CheckAbort, CheckExit, CheckLine, CheckLineKind};

/// Usage or case-validation error (contracts §15).
const EXIT_VALIDATION: i32 = 2;
/// A required external tool is missing (contracts §15).
const EXIT_TOOL: i32 = 3;

/// Validates the case file at `path` and prints the checklist to stdout.
///
/// `config` is the global `--config DIR` flag: it moves both the material
/// file (`<DIR>/fema/materials.toml`, so the checked materials match what
/// `fema --config DIR materials list` shows) and the tool-path config file
/// (`<DIR>/fema/config.toml`, see [`tool_paths`]) away from the default XDG
/// location.
///
/// # Errors
/// Only for failures that abort the check itself (unreadable/unparseable
/// case file, unusable material library). Validation *findings* are not
/// errors here — they decide the exit code instead. `main` maps the
/// propagated errors to exit codes (contracts §15): `CaseError` → 2,
/// `MaterialError` → 2, `ToolError` → 3, cancelled → 130.
pub fn run(path: &Path, config: Option<&Path>) -> Result<i32> {
    let tools = tool_paths(config);
    let outcome = fema_pipeline::check::check_case_with(path, &tools, config);
    print_lines(&outcome.lines);
    match outcome.result {
        Err(CheckAbort::Case(err)) => Err(err.into()),
        // Same context the command used to add around the library error, so
        // the printed error chain is unchanged.
        Err(CheckAbort::Library(err)) => {
            Err(anyhow::Error::from(err).context("loading the material library"))
        }
        Ok(exit) => Ok(match exit {
            CheckExit::Ok => 0,
            CheckExit::Validation => EXIT_VALIDATION,
            CheckExit::MissingTool => EXIT_TOOL,
        }),
    }
}

/// Tool detection for this invocation (contracts §7): environment overrides
/// beat the config file, which beats `PATH` auto-detection — exactly
/// [`ToolPaths::detect`], except that the global `--config DIR` flag moves
/// the config file from `~/.config/fema/config.toml` to
/// `<DIR>/fema/config.toml`.
pub(crate) fn tool_paths(config: Option<&Path>) -> ToolPaths {
    let cfg = config.and_then(load_tool_config);
    ToolPaths::detect_with(
        &|name| {
            std::env::var(name)
                .ok()
                .filter(|value| !value.trim().is_empty())
        },
        cfg,
        &|name| which::which(name).ok(),
    )
}

/// Reads `<dir>/fema/config.toml` for [`tool_paths`]. An absent file is
/// normal (`None`); a present but broken one is warned about and ignored —
/// detection must never fail, mirroring [`ToolPaths::detect`].
fn load_tool_config(dir: &Path) -> Option<FemaConfig> {
    let path = dir.join("fema").join("config.toml");
    match std::fs::read_to_string(&path) {
        Ok(text) => match FemaConfig::from_toml_str(&text) {
            Ok(cfg) => Some(cfg),
            Err(err) => {
                tracing::warn!("ignoring {}: {err}", path.display());
                None
            }
        },
        Err(err) if err.kind() == std::io::ErrorKind::NotFound => None,
        Err(err) => {
            tracing::warn!("ignoring {}: {err}", path.display());
            None
        }
    }
}

/// Prints the checklist lines with their `console` styling (the symbols and
/// emphasis the checklist has always used; see [`CheckLineKind`]).
fn print_lines(lines: &[CheckLine]) {
    for line in lines {
        match line.kind {
            CheckLineKind::PassStrong => {
                println!("{} {}", style("✓").green().bold(), line.text);
            }
            CheckLineKind::Pass => println!("{} {}", style("✓").green(), line.text),
            CheckLineKind::Fail => println!("{} {}", style("✗").red(), line.text),
            CheckLineKind::FailStrong => {
                println!("{} {}", style("✗").red().bold(), line.text);
            }
            CheckLineKind::Warn => println!("{} {}", style("⚠").yellow(), line.text),
            CheckLineKind::DiagnosticError => {
                println!("    {}: {}", style("error").red().bold(), line.text);
            }
            CheckLineKind::DiagnosticWarning => {
                println!("    {}: {}", style("warning").yellow(), line.text);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use fema_pipeline::check::CheckLine;

    #[test]
    fn print_lines_covers_every_kind_without_panic() {
        let lines = vec![
            CheckLine {
                kind: CheckLineKind::PassStrong,
                text: "case file parsed".to_owned(),
            },
            CheckLine {
                kind: CheckLineKind::DiagnosticError,
                text: "bc[0].group: unknown group 'x'".to_owned(),
            },
            CheckLine {
                kind: CheckLineKind::DiagnosticWarning,
                text: "load: no loads".to_owned(),
            },
            CheckLine {
                kind: CheckLineKind::Warn,
                text: "0 errors, 1 warnings".to_owned(),
            },
            CheckLine {
                kind: CheckLineKind::FailStrong,
                text: "1 errors, 0 warnings".to_owned(),
            },
            CheckLine {
                kind: CheckLineKind::Fail,
                text: "geometry file missing: box.msh".to_owned(),
            },
            CheckLine {
                kind: CheckLineKind::Pass,
                text: "no validation problems".to_owned(),
            },
        ];
        print_lines(&lines);
    }

    /// `--config DIR` moves the tool config file: `<DIR>/fema/config.toml`
    /// overrides are picked up (`[tools] gmsh = ...`), a nonexistent path
    /// stays pinned and makes `require` fail — the deterministic basis of
    /// the exit-3 integration test in `tests/check.rs`.
    #[test]
    fn tool_paths_reads_the_config_dir() {
        let dir = tempfile::TempDir::new().expect("tempdir");
        std::fs::create_dir_all(dir.path().join("fema")).expect("create <config>/fema");
        std::fs::write(
            dir.path().join("fema").join("config.toml"),
            "[tools]\ngmsh = \"/nonexistent/gmsh\"\n",
        )
        .expect("write config.toml");

        // Note: a `FEMA_GMSH` env var set in the test environment would beat
        // the config entry; the integration test clears it instead. Here the
        // assertion only checks that the config entry lands in the result.
        let paths = tool_paths(Some(dir.path()));
        assert_eq!(paths.gmsh.as_deref(), Some(Path::new("/nonexistent/gmsh")));
        assert!(matches!(
            paths.require(fema_core::tools::Tool::Gmsh),
            Err(fema_core::tools::ToolError::NotFound { .. })
        ));
    }

    /// An absent `<DIR>/fema/config.toml` is not an error, and a broken one
    /// is ignored with a warning (detection must never fail).
    #[test]
    fn tool_paths_tolerates_missing_and_broken_config() {
        let dir = tempfile::TempDir::new().expect("tempdir");
        assert_eq!(load_tool_config(dir.path()), None);

        std::fs::create_dir_all(dir.path().join("fema")).expect("create <config>/fema");
        std::fs::write(
            dir.path().join("fema").join("config.toml"),
            "[tools]\ngmsh = no-quotes\n",
        )
        .expect("write broken config.toml");
        assert_eq!(load_tool_config(dir.path()), None);
    }
}
