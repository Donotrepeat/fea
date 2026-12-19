//! Mesh generation errors — tasks M1-24 / M1-25.
//!
//! One `thiserror` error enum per crate (contracts §17). `Geometry`,
//! `Mesh` and `Io` wrap the errors of the underlying crates; `Spec`,
//! `Gmsh`, `FirstOrder` and `Empty` are produced by the mesher itself.
//! Every message names the offending case-file path (`mesh.refine[0].group`),
//! entity tag or file — never a bare "invalid input".

use thiserror::Error;

use fema_core::mesh::MeshError;
use fema_geometry::error::GeometryError;

/// Errors from FEM mesh generation (contracts §8.3).
#[derive(Debug, Error)]
pub enum MeshGenError {
    /// The case's `[mesh]` spec or `[groups]` definitions cannot be turned
    /// into a meshing script — e.g. no `[mesh]` table at all, or a
    /// `[[mesh.refine]]` entry naming a group that is not defined or defines
    /// no faces. The message names the case-file path (e.g.
    /// `mesh.refine[0].group`).
    #[error("{0}")]
    Spec(String),
    /// Geometry import (STEP/STL via gmsh, or reading the input file)
    /// failed (contracts §8.2).
    #[error("geometry: {0}")]
    Geometry(#[from] GeometryError),
    /// Gmsh reported an error (an `Error :` line in its output, a missing
    /// output mesh, or a non-zero exit) even though it may have been given
    /// a well-formed script.
    #[error("gmsh failed: {message}\nlast gmsh output:\n{log_tail}")]
    Gmsh {
        /// What went wrong (joined `Error :` lines, or a friendly summary).
        message: String,
        /// Last lines of the gmsh log, for the report / GUI display.
        log_tail: String,
    },
    /// The meshed/loaded file contains only first-order elements (Tet4,
    /// tri3) although quadratic Tet10 elements are required (contracts §2.1).
    #[error(
        "mesh contains only first-order elements (Tet4/tri3) but Tet10 is required — \
         mesh with element order 2 (the generated script sets Mesh.ElementOrder = 2; \
         a pre-meshed input .msh must be saved with second-order elements)"
    )]
    FirstOrder,
    /// The parsed mesh failed its structural checks (contracts §2.2).
    #[error("mesh: {0}")]
    Mesh(#[from] MeshError),
    /// Gmsh (or the input `.msh`) produced no volume elements at all.
    #[error(
        "gmsh produced no volume elements — the geometry is probably not a closed \
         solid, or [mesh] size is too coarse (or too fine) for the part"
    )]
    Empty,
    /// An I/O error occurred while writing the script or reading mesh/log
    /// files.
    #[error("io error: {0}")]
    Io(#[from] std::io::Error),
}
