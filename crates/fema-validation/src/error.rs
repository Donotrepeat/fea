//! Errors from the Elmer and CalculiX exports/runners — contracts §17
//! (`fema-validation`).
//!
//! Contracts §17 does not name a validation-crate error type yet; these enums
//! are the baseline for the Elmer export (task M3-18), the Elmer runner
//! (task M3-19), and the CalculiX exporter/runner (tasks M2-19 / M2-20).
//! Extend additively: existing variant names, fields and messages must stay
//! stable once published.

use std::path::PathBuf;

use thiserror::Error;

use fema_core::process::ProcessError;
use fema_core::tools::ToolError;

/// Errors produced when exporting a model for ElmerSolver (task M3-18).
#[derive(Debug, Error)]
pub enum ElmerError {
    /// A mesh or SIF file (or its directory) could not be written.
    #[error("io error writing {path}: {source}")]
    Io {
        /// The file (or directory) that could not be written.
        path: String,
        /// The underlying file-system error.
        #[source]
        source: std::io::Error,
    },
    /// A BC or load references a group name that is not defined in the
    /// case's `[groups]` (carries the closest defined name, if any).
    #[error("{path}: unknown group '{name}'{}", suggestion.as_ref().map(|s| format!(" (did you mean '{s}'?)")).unwrap_or_default())]
    UnknownGroup {
        /// Case-file location referencing the group (`bc[0].group`, ...).
        path: String,
        /// Group name that was not found.
        name: String,
        /// Closest defined group name, if any.
        suggestion: Option<String>,
    },
    /// The case or mesh is inconsistent for the Elmer export. `path` names the
    /// offending case-file location (`bc[0].group`, `[time]`, `mesh`, ...).
    #[error("{path}: {reason}")]
    InvalidCase {
        /// Case-file location (or `"mesh"`) where the problem is.
        path: String,
        /// What is wrong and what the export needs instead.
        reason: String,
    },
    /// A v1 export limitation that the caller must work around (see the
    /// message; the module documentation of [`crate::elmer`] lists them).
    #[error("unsupported for the Elmer export: {0}")]
    Unsupported(String),
    /// ElmerSolver is not installed / not configured (contracts §7
    /// `ToolPaths::require`).
    #[error("elmer tool error: {0}")]
    Tool(#[from] ToolError),
    /// The ElmerSolver process could not be spawned, was cancelled, or exited
    /// non-zero (contracts §7 `run_streaming`; the error carries the output
    /// tail).
    #[error("elmer process error: {0}")]
    Process(#[from] ProcessError),
    /// ElmerSolver ran but its log carries `ERROR::` lines (even with exit
    /// code 0 — the same rule as gmsh). Mirrors
    /// [`fema_core::process`]-style error reporting with a log tail.
    #[error("ElmerSolver failed: {message}\nlast solver output:\n{log_tail}")]
    Log {
        /// The joined `ERROR::` lines (trimmed).
        message: String,
        /// Last lines of the solver log, for the report / GUI display.
        log_tail: String,
    },
    /// The run finished but no usable `.vtu` output was found in the case
    /// directory.
    #[error("no Elmer VTU output in {dir}: {reason}")]
    MissingOutput {
        /// The case directory that was scanned.
        dir: PathBuf,
        /// What was looked for (file-name pattern / the reason nothing was
        /// usable).
        reason: String,
    },
    /// An Elmer `.vtu` output file could not be parsed by the minimal local
    /// reader, or does not agree with the exported mesh (wrong node count,
    /// missing `temperature` field, malformed XML/binary block).
    #[error("invalid VTU output {path}: {message}")]
    VtuParse {
        /// Path of the offending `.vtu` file.
        path: String,
        /// What exactly is wrong.
        message: String,
    },
}

/// Errors produced when exporting a model for CalculiX or running ccx
/// (tasks M2-19 / M2-20).
///
/// Mirrors [`ElmerError`]; see the module documentation of [`crate::calculix`]
/// for the documented v1 limitations behind [`CalculixError::Unsupported`]
/// and the runner/parser failure mapping.
#[derive(Debug, Error)]
pub enum CalculixError {
    /// The input deck (or its directory) could not be written.
    #[error("io error writing {path}: {source}")]
    Io {
        /// The file (or directory) that could not be written.
        path: String,
        /// The underlying file-system error.
        #[source]
        source: std::io::Error,
    },
    /// A BC or load references a group name that is not defined in the
    /// case's `[groups]` (carries the closest defined name, if any).
    #[error("{path}: unknown group '{name}'{}", suggestion.as_ref().map(|s| format!(" (did you mean '{s}'?)")).unwrap_or_default())]
    UnknownGroup {
        /// Case-file location referencing the group (`bc[0].group`, ...).
        path: String,
        /// Group name that was not found.
        name: String,
        /// Closest defined group name, if any.
        suggestion: Option<String>,
    },
    /// The case or mesh is inconsistent for the CalculiX export. `path`
    /// names the offending case-file location (`bc[0].group`,
    /// `load[1].value`, `material[0].density`, `mesh`, ...).
    #[error("{path}: {reason}")]
    InvalidCase {
        /// Case-file location (or `"mesh"`) where the problem is.
        path: String,
        /// What is wrong and what the export needs instead.
        reason: String,
    },
    /// A v1 export limitation that the caller must work around (see the
    /// message; the module documentation of [`crate::calculix`] lists them).
    #[error("unsupported for the CalculiX export: {0}")]
    Unsupported(String),
    /// CalculiX is not installed / not configured (contracts §7
    /// `ToolPaths::require`).
    #[error("calculix tool error: {0}")]
    Tool(#[from] ToolError),
    /// The ccx process could not be spawned, was cancelled, or exited non-zero
    /// for a reason other than exit code 201 (which maps to
    /// [`CalculixError::Input`]).
    #[error("calculix process error: {0}")]
    Process(#[from] ProcessError),
    /// ccx rejected the input deck with exit code 201. Carries the stderr
    /// output (or the stdout tail when ccx wrote nothing to stderr).
    #[error("CalculiX rejected the input deck (ccx exit code 201):\n{stderr}")]
    Input {
        /// Captured ccx stderr tail (or stdout tail fallback) describing the
        /// rejected input.
        stderr: String,
    },
    /// Reading the generated `.dat` output failed.
    #[error("io error reading {path}: {source}")]
    Read {
        /// Path of the `.dat` file that could not be read.
        path: String,
        /// The underlying file-system error.
        #[source]
        source: std::io::Error,
    },
    /// A stale `.dat` output from an earlier run could not be removed before
    /// starting ccx.
    #[error("io error removing stale output {path}: {source}")]
    RemoveOutput {
        /// Path of the stale `.dat` file that could not be removed.
        path: String,
        /// The underlying file-system error.
        #[source]
        source: std::io::Error,
    },
    /// ccx ran successfully but wrote no `.dat` file next to the deck.
    #[error("missing CalculiX output {path}: {reason}")]
    MissingOutput {
        /// Path where the `.dat` file was expected.
        path: String,
        /// What was missing and what to check.
        reason: String,
    },
    /// The generated `.dat` file could not be parsed (missing blocks,
    /// malformed headers/data lines).
    #[error("invalid CalculiX .dat output {path}: {message}")]
    DatParse {
        /// Path of the offending `.dat` file.
        path: String,
        /// What is wrong and where (usually including the line number).
        message: String,
    },
}
