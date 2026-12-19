//! Analytical benchmarks and external-solver cross-checks.

pub mod calculix;

pub mod elmer;

pub mod error;

pub mod statics;

pub use calculix::{CalculixResult, run_calculix, write_inp};

pub use statics::run_static;

pub use elmer::{ElmerResult, run_elmer, write_elmer_mesh, write_sif};

pub mod vtu_reader;

pub use error::{CalculixError, ElmerError};
