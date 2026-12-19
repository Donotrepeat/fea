//! Pipeline errors — contracts §15 (task M1-28).

use fema_core::case::{CaseError, ValidationReport};
use fema_core::progress::{Cancelled, Stage};
use fema_core::tools::ToolError;

/// Errors from [`run`](crate::run) / [`run_loaded`](crate::run_loaded)
/// (contracts §15).
///
/// CLI exit codes (contracts §15): `Case` / `Validation` → 2, `Tool` → 3,
/// `Cancelled` → 130, everything else → 1. `Stage` keeps its source as an
/// `anyhow::Error` so per-crate error types (`MeshGenError`, `AssignError`,
/// `ToolError`, ...) stay downcast-able through the chain for that mapping.
#[derive(Debug, thiserror::Error)]
pub enum PipelineError {
    /// The case file could not be read or parsed.
    #[error("{0}")]
    Case(#[from] CaseError),
    /// Semantic case validation found errors — before meshing, or after
    /// meshing with the mesh's entity tags (unknown face tags become errors
    /// there). The `Display` lists every diagnostic with its case-file path.
    #[error("case validation failed:\n{0}")]
    Validation(ValidationReport),
    /// A required external tool is missing or failed to run.
    #[error(transparent)]
    Tool(#[from] ToolError),
    /// The run was cancelled through the context's [`Cancelled`] token.
    #[error(transparent)]
    Cancelled(#[from] Cancelled),
    /// A pipeline stage failed. `stage` names which one; `source` is the
    /// underlying error (wrapped with its stage).
    #[error("{stage:?} failed: {source}")]
    Stage {
        /// The stage that failed.
        stage: Stage,
        /// The underlying error, with its own chain preserved.
        #[source]
        source: anyhow::Error,
    },
}

impl PipelineError {
    /// Wraps `source` as a [`PipelineError::Stage`] failure of `stage`.
    ///
    /// Cancellation bubbling up through the source chain (`Cancelled` stored
    /// by a nested process/tool error) is surfaced as
    /// [`PipelineError::Cancelled`] instead, per the contracts §6/§15 flow.
    pub(crate) fn stage(stage: Stage, source: impl Into<anyhow::Error>) -> Self {
        let source = source.into();
        if source
            .chain()
            .any(|cause| cause.downcast_ref::<Cancelled>().is_some())
        {
            return Self::Cancelled(Cancelled);
        }
        Self::Stage { stage, source }
    }
}
