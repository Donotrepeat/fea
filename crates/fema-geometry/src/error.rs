//! Geometry errors — tasks M1-21 / M1-22.
//!
//! One `thiserror` error enum per crate (contracts §17). Variants follow the list
//! in `docs/M1-structural-core.md` (M1-21). The `Tool(ToolError)`
//! and `Process(ProcessError)` variants are added by M1-21 once
//! `fema_core::tools::ToolError` and `fema_core::process::ProcessError` exist;
//! this task (M1-22) only defines what it needs.

use std::path::PathBuf;

use thiserror::Error;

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
}
