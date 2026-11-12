//! Errors raised by the structural crate — contracts §10 and §17.
//!
//! `StructuralError` is the single error type of `fema-structural`: it wraps the
//! FEM kernel and solver errors and adds case-level structural problems
//! (missing material properties, unsupported features, insufficient constraints).

use fema_core::Cancelled;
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
    // TODO(M0-17): change to `Group(#[from] fema_core::groups::GroupError)` once
    // `GroupError` exists in `fema-core`; until then the message is carried as a String.
    /// Group resolution error (temporary String form until `GroupError` exists).
    #[error("group error: {0}")]
    Group(String),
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
    /// This structural feature is not implemented yet.
    #[error("unsupported: {0}")]
    Unsupported(String),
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
