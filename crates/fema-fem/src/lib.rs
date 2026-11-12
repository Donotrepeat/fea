//! Finite-element shape functions, assembly, and solvers.

pub mod assembly;

pub mod dofmap;
pub use dofmap::{DofKind, DofMap, DofMapBuilder};

pub mod eigen;
pub use eigen::{EigenError, EigenOptions, EigenResult, shift_invert_lanczos};

pub mod error;

pub mod geometry;
pub use geometry::{Tet10Point, gather, tet10_point, tet10_volume};

pub mod integrate;

pub mod pattern;
pub use pattern::{SpMat, SparsityPattern};

pub mod quadrature;

pub mod shape;
pub use shape::tri6::{Tri6Point, tri6_point};

pub mod solver;
pub use solver::{FactorKind, LinearOperator, SolverError, SparseFactor};
