//! Geometry errors — tasks M1-21 / M1-22 / M1-23.
//!
//! One `thiserror` error enum per crate (contracts §17). Variants follow the
//! list in `docs/M1-structural-core.md` (M1-21). The `Tool(ToolError)` and
//! `Process(ProcessError)` variants wrap the `fema_core` equivalents
//! (contracts §7).

use std::path::PathBuf;

use thiserror::Error;

use fema_core::process::ProcessError;
use fema_core::tools::ToolError;

use crate::msh::MshError;

/// Errors from geometry import (STEP/STL/MSH) and preview generation.
#[derive(Debug, Error)]
pub enum GeometryError {
    /// The file extension is not a supported geometry format.
    #[error("unsupported geometry format '{0}' — use .step, .stp, .stl or .msh")]
    UnsupportedFormat(String),
    /// The geometry file does not exist.
    #[error("geometry file not found: {0}")]
    FileNotFound(PathBuf),
    /// The STL surface mesh is not closed and watertight.
    #[error(
        "STL is not watertight: {open_edges} open edges, {nonmanifold_edges} non-manifold edges, \
         {inconsistent_edges} inconsistently oriented edges{example}; \
         repair the mesh (e.g. in your CAD/mesh tool) and export again"
    )]
    StlNotWatertight {
        /// Number of edges used by exactly one triangle.
        open_edges: usize,
        /// Number of edges used by more than two triangles.
        nonmanifold_edges: usize,
        /// Number of edges used twice in the same direction (inconsistent
        /// orientation).
        inconsistent_edges: usize,
        /// Pre-formatted " (e.g. near (x, y, z))" hint or an empty string.
        example: String,
    },
    /// The STL file could not be interpreted (neither binary nor ASCII, truncated, ...)
    /// or the mesh data handed to the writer is invalid.
    #[error("invalid STL data in {path}: {message}")]
    StlParse {
        /// Path of the offending file.
        path: PathBuf,
        /// What exactly went wrong.
        message: String,
    },
    /// An I/O error occurred while reading or writing geometry files.
    #[error("io error: {0}")]
    Io(#[from] std::io::Error),
    /// An MSH 4.1 file could not be parsed or written (contracts §8.1).
    #[error("msh: {0}")]
    Msh(#[from] MshError),
    /// Gmsh reported an error (an `Error :` line in its output, a missing
    /// output mesh, or no closed volume) even though it may have exited 0.
    #[error("gmsh failed: {message}\nlast gmsh output:\n{log_tail}")]
    Gmsh {
        /// What went wrong (joined `Error :` lines, or a friendly summary).
        message: String,
        /// Last lines of the gmsh log, for the report / GUI display.
        log_tail: String,
    },
    /// The gmsh executable is not installed / not configured (contracts §7).
    #[error("gmsh tool error: {0}")]
    Tool(#[from] ToolError),
    /// The gmsh process could not be spawned, died by signal, was cancelled
    /// or exited non-zero (contracts §7).
    #[error("gmsh process error: {0}")]
    Process(#[from] ProcessError),
    /// A geometry model JSON file (`GeometryModel::save_json` /
    /// `load_json`, contracts §8.2) could not be written or parsed.
    #[error("geometry model json error for {path}: {source}")]
    Json {
        /// Path of the file being read or written.
        path: PathBuf,
        /// The underlying serde_json error.
        #[source]
        source: serde_json::Error,
    },
}
