//! Case file schema — contracts §5.
//!
//! [`schema`] holds the case tables (`[case]`, `[geometry]`, `[mesh]`, ...),
//! [`cfd`] the CFD-specific tables (`[cfd]`), [`validate`] the semantic
//! validation data model and [`write`] the TOML writer.

pub mod cfd;

pub mod schema;

pub mod validate;

pub mod write;

pub use cfd::{
    CfdMeshSpec, CfdSpec, DomainSpec, FlowType, FluidProperties, ReferenceSpec, RefinementRegion,
    TurbulenceModel,
};

pub use schema::{
    AnalysisKind, BcSpec, Case, CaseMeta, Coupling, Dof, GeometrySpec, LoadSpec, LoadedCase,
    MaterialAssignment, MeshSpec, ModalSpec, OutputSpec, Physics, ProbeSpec, RefineSpec,
    ReportFormat, SolverMethod, SolverSpec, TimeScheme, TimeSpec,
};

pub use validate::{Diagnostic, MeshTags, Severity, ValidationContext, ValidationReport};

/// Errors from case-file parsing, loading and writing (contracts §5, §17).
#[derive(Debug, thiserror::Error)]
pub enum CaseError {
    /// The TOML text could not be parsed; the message carries the line/column
    /// and an input snippet from the `toml` crate.
    #[error("{path}: {message}")]
    Parse {
        /// Case file that failed to parse (as given, e.g. `"<string>"`).
        path: String,
        /// Parse error message with location and snippet.
        message: String,
    },
    /// The case file could not be read (or its directory canonicalized).
    #[error("io error reading {path}: {source}")]
    Io {
        /// Case file that could not be read.
        path: String,
        /// Underlying I/O error.
        #[source]
        source: std::io::Error,
    },
    /// The case could not be serialized back to TOML.
    #[error("serialize error: {0}")]
    Serialize(String),
}
