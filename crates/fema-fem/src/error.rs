//! FEM errors — task M1-04.

use thiserror::Error;

/// Errors raised by FEM element routines, DOF handling, and assembly.
#[derive(Debug, Error)]
pub enum FemError {
    /// An element has a non-positive Jacobian determinant.
    #[error("negative Jacobian determinant {det} in element {elem:?}")]
    NegativeJacobian {
        /// Zero-based element index, when known.
        elem: Option<u32>,
        /// The non-positive determinant.
        det: f64,
    },
    /// Conflicting or chained DOF constraints.
    #[error("{0}")]
    DofConflict(String),
    /// Sparsity-pattern construction failed.
    #[error("sparsity pattern error: {0}")]
    Pattern(String),
    /// A physical parameter passed to an element routine is invalid (e.g. a
    /// non-positive or non-finite density in `element_mass`).
    #[error("invalid element input: {0}")]
    InvalidInput(String),
    /// The operation was cancelled.
    #[error(transparent)]
    Cancelled(#[from] fema_core::Cancelled),
}

impl FemError {
    /// Attaches an element index to a negative-Jacobian error.
    pub fn at_elem(self, elem: u32) -> Self {
        match self {
            FemError::NegativeJacobian { elem: None, det } => FemError::NegativeJacobian {
                elem: Some(elem),
                det,
            },
            other => other,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn at_elem_attaches_index_to_fresh_negative_jacobian_only() {
        let bare = FemError::NegativeJacobian {
            elem: None,
            det: -2.5,
        };
        assert!(matches!(
            bare.at_elem(3),
            FemError::NegativeJacobian {
                elem: Some(3),
                det: -2.5
            }
        ));

        // An index that is already set, or any other variant, passes through.
        let tagged = FemError::NegativeJacobian {
            elem: Some(1),
            det: -2.5,
        };
        assert!(matches!(
            tagged.at_elem(9),
            FemError::NegativeJacobian {
                elem: Some(1),
                det: -2.5
            }
        ));
        assert!(matches!(
            FemError::DofConflict(String::from("u")).at_elem(0),
            FemError::DofConflict(_)
        ));
    }
}
