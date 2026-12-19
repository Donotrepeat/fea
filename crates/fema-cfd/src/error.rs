//! CFD errors — contracts §17 (`fema-cfd` → `CfdError`).
//!
//! BOOTSTRAP NOTE (task M5-04): the full variant set is owned by task M5-14;
//! this baseline carries the variants the dictionary generators need so that
//! M5-04 can land before M5-14. Extend additively, keep every existing
//! variant/name intact.

use std::io;

use fema_core::ids::EntityTag;
use fema_post::VtkError;
use thiserror::Error;

use crate::foam_dict::FoamDictError;

/// Errors from CFD case generation and execution (contracts §17).
#[derive(Debug, Error)]
pub enum CfdError {
    /// A case file or directory could not be written.
    #[error("io error writing {path}: {source}")]
    Io {
        /// The file (or directory) that could not be written.
        path: String,
        /// The underlying file-system error.
        #[source]
        source: io::Error,
    },
    /// A generated dictionary is not valid OpenFOAM syntax (rejected by
    /// `foam_file_checked` before it reaches disk).
    #[error("{path}: invalid OpenFOAM dictionary: {source}")]
    FoamDict {
        /// The dictionary file that failed validation.
        path: String,
        /// The offending key/value (from M5-01's validator).
        #[source]
        source: FoamDictError,
    },
    /// The [`crate::plan::CfdPlan`] is inconsistent and cannot be turned into
    /// case files.
    #[error("invalid CFD plan: {0}")]
    InvalidPlan(String),
    /// A `[cfd]` case-file section is inconsistent for dictionary
    /// generation; the message names the offending entry
    /// (e.g. `cfd.mesh.surface_level`).
    #[error("invalid CFD case file: {0}")]
    InvalidCase(String),
    /// The `[cfd] fluid` name is not a known preset (`air`, `water`) nor
    /// `custom` (task M5-07); a Jaro–Winkler suggestion is attached when a
    /// close preset name exists.
    #[error("unknown cfd fluid '{name}'{}", suggestion.as_ref().map(|s| format!(" (did you mean '{s}'?)")).unwrap_or_default())]
    UnknownFluid {
        /// The unknown fluid name from the case file.
        name: String,
        /// The closest known preset name, if any.
        suggestion: Option<String>,
    },
    /// The parsed log is not recognizable `checkMesh` output: it contains no
    /// "Mesh stats" block (task M5-06).
    #[error("checkMesh log: no 'Mesh stats' block found (is this checkMesh output?)")]
    NoMeshStats,
    /// A `postProcessing` `.dat` file (task M5-12) contains a malformed
    /// row: the message names the canonical file name, the 1-based line
    /// number and what is wrong with it.
    #[error("{file}: line {line}: {message}")]
    DatParse {
        /// Canonical name of the parsed `.dat` file (`forces.dat`,
        /// `coefficients.dat`, `yPlus.dat`, `fieldMinMax.dat`,
        /// `residuals.dat`).
        file: &'static str,
        /// 1-based line number of the offending line.
        line: usize,
        /// What is wrong with the line.
        message: String,
    },
    /// A `postProcessing` `.dat` file (task M5-12) contains no `#` comment
    /// header naming its columns, i.e. it is not recognizable function-object
    /// output.
    #[error(
        "{file}: no '#' header line naming the columns (is this OpenFOAM postProcessing .dat output?)"
    )]
    DatNoHeader {
        /// Canonical name of the parsed `.dat` file (see [`CfdError::DatParse`]).
        file: &'static str,
    },
    /// A face entity is claimed by two groups referenced by CFD BCs, so the
    /// patch ownership is ambiguous (task M5-03); the error names both
    /// groups.
    #[error(
        "face {face} belongs to referenced groups '{first}' and '{second}': patch ownership is ambiguous, remove it from one group"
    )]
    AmbiguousPatch {
        /// The disputed face entity tag.
        face: EntityTag,
        /// The first referenced group claiming the face.
        first: String,
        /// The second referenced group claiming the face.
        second: String,
    },
    /// Two referenced group names sanitize to the same STL solid name (task
    /// M5-03: every character outside `[A-Za-z0-9_]` becomes `_`), or a
    /// group is named `part` while ungrouped faces exist — snappyHexMesh
    /// would merge their surfaces into one region.
    #[error(
        "referenced groups {groups:?} all map to the STL solid name '{name}'; rename the groups so their solid names differ"
    )]
    SolidNameCollision {
        /// The colliding (sanitized) solid name.
        name: String,
        /// The distinct group names that sanitize to it.
        groups: Vec<String>,
    },
    /// The [`fema_geometry::model::GeometryModel`] surface cannot be exported
    /// (task M5-03): the message says what is wrong (no triangles at all, or
    /// a unique-vertex count beyond the STL `u32` index space).
    #[error("cannot export the surface STL: {0}")]
    UnusableSurface(
        /// What makes the surface unusable.
        String,
    ),
    /// The exported part surface is not watertight (task M5-03).
    ///
    /// snappyHexMesh fails confusingly on leaky geometry, so the export
    /// pre-empts it: M1-22's checker runs on the combined surface of all
    /// solids and any open, non-manifold or inconsistently oriented edge is
    /// a hard error.
    #[error(
        "exported surface is not watertight: {open_edges} open, {nonmanifold_edges} non-manifold, {inconsistent_edges} inconsistently oriented edges{example} — check the geometry file and the [groups] face selections"
    )]
    LeakySurface {
        /// Undirected edges used by exactly one triangle.
        open_edges: usize,
        /// Undirected edges used by more than two triangles.
        nonmanifold_edges: usize,
        /// Edges used twice in the same direction.
        inconsistent_edges: usize,
        /// `" (e.g. near (x, y, z))"` suffix naming one problematic edge.
        example: String,
    },
    /// A legacy VTK file of the finished CFD run could not be read or parsed
    /// (task M5-16 wraps the M5-13 [`fema_post::VtkError`] with the file
    /// path, since the import walks the run directory for candidate files).
    #[error("failed to read {path}: {source}")]
    VtkRead {
        /// The VTK file that could not be read or parsed.
        path: String,
        /// The underlying parse error.
        #[source]
        source: VtkError,
    },
    /// No volume VTK file was found under the run directory (task M5-16):
    /// the `foamToVTK` output is missing or contains patch files only. A
    /// volume file is a legacy `UNSTRUCTURED_GRID` dataset whose cells are
    /// volume cells (VTK ids ≥ 10) — `<case>.vtk` or `internal.vtk`.
    #[error(
        "no CFD volume VTK file (foamToVTK '<case>.vtk' or 'internal.vtk', UNSTRUCTURED_GRID with volume cells) found under {dir}"
    )]
    MissingVolumeVtk {
        /// The run directory that was searched.
        dir: String,
    },
    /// The OpenFOAM environment could not be discovered or probed (task
    /// M5-15).
    #[error(transparent)]
    Tool(#[from] fema_core::ToolError),
    /// The CFD run was cancelled through the [`RunContext`] token (task
    /// M5-15).
    #[error(transparent)]
    Cancelled(#[from] fema_core::Cancelled),
    /// One command of the CFD run sequence failed (task M5-15); names the
    /// step and the log file holding its output.
    #[error("OpenFOAM step '{step}' failed (log: {log_path}): {message}")]
    RunStep {
        /// The orchestration step that failed (e.g. `"snappyHexMesh"`, `"solver"`).
        step: String,
        /// Path of the step's log file under `logs/openfoam/`.
        log_path: String,
        /// The underlying process error / fatal log message.
        message: String,
    },
}
