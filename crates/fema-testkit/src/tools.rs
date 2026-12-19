//! External-tool gating and scratch directories for gated tests (task M0-14).
//!
//! Tests that shell out to gmsh / OpenFOAM / CalculiX / Elmer must fail with a
//! *readable* message when the tool is missing, instead of an obscure spawn
//! error deep inside the test. [`require_tool`] centralizes that check; their
//! feature-gated tests call it before doing any work.
//!
//! [`temp_dir`] gives such tests an isolated scratch directory that is cleaned
//! up automatically.

use std::path::PathBuf;

use fema_core::tools::{Tool, ToolPaths};

/// Returns the detected path of an external tool, panicking with a
/// human-readable message when it is not installed.
///
/// The panic message names the tool, the `[tools]` config-file key and the
/// environment override (e.g. `FEMA_GMSH`), taken from
/// [`ToolError`]'s Display — the same text a user sees from the CLI:
///
/// ```text
/// Gmsh not found. Install it or set its path in
/// ~/.config/fema/config.toml ([tools] gmsh = "...") or $FEMA_GMSH
/// ```
///
/// Feature-gated tests use this as `let gmsh = fema_testkit::require_tool(
/// fema_core::Tool::Gmsh);` in their first line so a missing tool aborts the
/// test with that message instead of a spawn failure.
///
/// # Panics
///
/// When [`ToolPaths::detect`] finds no usable path for `tool` — including a
/// configured absolute path that does not exist.
#[track_caller]
pub fn require_tool(tool: Tool) -> PathBuf {
    require_from(&ToolPaths::detect(), tool)
}

/// [`require_tool`] against explicit paths; separate so the panic message is
/// unit-testable without depending on the machine's installed tools.
#[track_caller]
fn require_from(paths: &ToolPaths, tool: Tool) -> PathBuf {
    match paths.require(tool) {
        Ok(path) => path.to_path_buf(),
        Err(err) => panic!("test requires an external tool that is not available: {err}"),
    }
}

/// Creates a unique temporary directory for a test, removed on drop.
///
/// # Panics
///
/// When the operating system denies the creation (out of space, no `/tmp`),
/// which no test can meaningfully recover from.
#[track_caller]
#[must_use]
pub fn temp_dir() -> tempfile::TempDir {
    tempfile::Builder::new()
        .prefix("fema-testkit-")
        .tempdir()
        .expect("failed to create a temporary directory for the test")
}

#[cfg(test)]
mod tests {
    use std::path::{Path, PathBuf};

    use fema_core::tools::{Tool, ToolPaths};

    use super::{require_from, temp_dir};

    #[test]
    fn configured_existing_path_is_returned() {
        // `require` checks that configured absolute paths exist, so point it
        // at a real (temporary) file.
        let dir = temp_dir();
        let gmsh = dir.path().join("gmsh");
        std::fs::write(&gmsh, b"#!/bin/sh\n").expect("write probe binary");
        let paths = ToolPaths {
            gmsh: Some(gmsh.clone()),
            ..ToolPaths::default()
        };
        assert_eq!(require_from(&paths, Tool::Gmsh), gmsh);
    }

    #[test]
    fn bare_command_name_is_accepted() {
        let paths = ToolPaths {
            calculix: Some(PathBuf::from("ccx")),
            ..ToolPaths::default()
        };
        assert_eq!(require_from(&paths, Tool::CalculiX), PathBuf::from("ccx"));
    }

    #[test]
    #[should_panic(expected = "Gmsh not found")]
    fn missing_tool_panics_with_tool_name() {
        require_from(&ToolPaths::default(), Tool::Gmsh);
    }

    #[test]
    #[should_panic(expected = "FEMA_OPENFOAM_BASHRC")]
    fn missing_tool_panic_names_the_env_override() {
        require_from(&ToolPaths::default(), Tool::OpenFoam);
    }

    #[test]
    fn nonexistent_configured_path_counts_as_missing() {
        let paths = ToolPaths {
            elmer: Some(Path::new("/nonexistent/ElmerSolver").to_path_buf()),
            ..ToolPaths::default()
        };
        let msg = std::panic::catch_unwind(|| require_from(&paths, Tool::Elmer))
            .expect_err("must panic for a nonexistent path");
        let msg = msg
            .downcast_ref::<String>()
            .cloned()
            .or_else(|| msg.downcast_ref::<&str>().map(|s| (*s).to_owned()))
            .unwrap_or_default();
        assert!(msg.contains("Elmer not found"), "unexpected panic: {msg}");
    }

    #[test]
    fn temp_dir_exists_and_is_empty() {
        let dir = temp_dir();
        assert!(dir.path().is_dir());
        assert!(
            dir.path()
                .read_dir()
                .map(|entries| entries.count() == 0)
                .unwrap_or(false)
        );
    }
}
