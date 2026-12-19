//! Finite-element shape functions, assembly, and solvers.

pub mod assembly;
pub use assembly::{AssembledSystem, ElementBuffer, assemble, element_residual, spmv};

pub mod dofmap;
pub use dofmap::{DofKind, DofMap, DofMapBuilder};

pub mod extrapolate;
pub use extrapolate::gauss_to_nodes;

pub mod eigen;
pub use eigen::{EigenError, EigenOptions, EigenResult, shift_invert_lanczos};

pub mod error;

pub mod geometry;
pub use geometry::{Tet10Point, gather, tet10_point, tet10_volume};

pub mod integrate;
pub use integrate::{
    FaceSetGeometry, add_line_vector_load, add_surface_scalar_load, add_surface_vector_load,
    add_volume_scalar_load, add_volume_vector_load, face_set_geometry, tets_volume,
};

pub mod pattern;
pub use pattern::{SpMat, SparsityPattern};

pub mod quadrature;

pub mod shape;
pub use shape::tri6::{Tri6Point, tri6_point};

pub mod solver;
pub use solver::{FactorKind, LinearOperator, SolverError, SparseFactor};
