//! Errors raised by the structural crate — contracts §10 and §17.
//!
//! `StructuralError` is the single error type of `fema-structural`: it wraps the
//! FEM kernel and solver errors and adds case-level structural problems
//! (missing material properties, unsupported features, insufficient constraints).

use fema_core::Cancelled;
use fema_core::ids::NodeIdx;
use fema_fem::SolverError;
use fema_fem::error::FemError;
use thiserror::Error;

/// Errors raised by structural static and modal analysis (contracts §10/§17).
#[derive(Debug, Error)]
pub enum StructuralError {
    /// FEM element, DOF-map, or assembly error.
    #[error(transparent)]
    Fem(#[from] FemError),
    /// Sparse factorization / solve error.
    #[error(transparent)]
    Solver(#[from] SolverError),
    /// Group resolution error (from `fema_core::groups`; contracts §17/§3).
    #[error(transparent)]
    Group(#[from] fema_core::groups::GroupError),
    /// A material lacks a property that this analysis needs.
    #[error("material '{material}' is missing property '{property}' (needed for {needed_for})")]
    MissingProperty {
        /// Name of the offending material.
        material: String,
        /// The missing property, e.g. `"elastic model"`.
        property: &'static str,
        /// What could not be done without it, e.g. `"structural analysis"`.
        needed_for: &'static str,
    },
    /// A material's elastic properties are physically invalid: an out-of-range
    /// modulus or Poisson's ratio, or a stiffness that is not positive definite.
    #[error("material '{material}': {reason}")]
    InvalidMaterial {
        /// Name of the offending material (empty when only the `Elastic` model
        /// is available, which carries no name).
        material: String,
        /// What is wrong, including the offending value.
        reason: String,
    },
    /// The face group of a *distributing* (`rbe3`) remote load is degenerate:
    /// it has zero total area, or its area-inertia tensor is so close to
    /// singular (dimensionless eigenvalue ratio `λ_min/λ_max < 1e-12` — a
    /// sliver- or line-like patch) that no equivalent traction exists.
    /// Remedy: distribute over a bigger, better-shaped/meshed face group.
    #[error(
        "load[{load_index}] (remote, group '{group}'): the face group is \
             degenerate (zero total area or singular area-inertia tensor); \
             an equivalent distributing traction needs a bigger, \
             better-meshed face group"
    )]
    DegenerateRemoteGroup {
        /// Zero-based index into `Case::loads` of the offending remote load.
        load_index: usize,
        /// Name of the degenerate group.
        group: String,
    },
    /// A face node of a *rigid* (`rbe2`) remote load is already constrained:
    /// it is prescribed by a support or tied by another rigid coupling.
    /// `DofMapBuilder::tie` rejects overlapping constraints, so the load is
    /// rejected naming the load and the offending mesh node.
    #[error(
        "load[{load_index}] (remote, rigid): node {node} is already prescribed \
             by a support or tied by another rigid remote coupling; remove the \
             overlapping support/coupling"
    )]
    RbeConflict {
        /// Zero-based index into `Case::loads` of the offending rigid load.
        load_index: usize,
        /// Mesh node index whose structural DOF is already constrained.
        node: NodeIdx,
    },
    /// This structural feature is not implemented yet.
    #[error("unsupported: {0}")]
    Unsupported(String),
    /// A material required by the analysis has no density.
    #[error("material '{material}' has no density (required for modal analysis)")]
    MissingDensity {
        /// Name of the offending material.
        material: String,
    },
    /// Eigenvalue solver failure (from `fema_fem::eigen`).
    #[error(transparent)]
    Eigen(#[from] fema_fem::EigenError),
    /// The model is insufficiently constrained for the requested solve.
    #[error("model is insufficiently constrained: {0}")]
    Unconstrained(String),
    /// The operation was cancelled.
    #[error(transparent)]
    Cancelled(#[from] Cancelled),
    /// A case or component value is invalid.
    #[error("{0}")]
    Invalid(String),
}
