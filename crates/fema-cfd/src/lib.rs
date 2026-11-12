//! OpenFOAM case generation, execution, and result import.

pub mod block_mesh;

pub mod case_writer;

pub mod check_mesh;

pub mod compressible;

pub mod env;

pub mod error;

pub mod fields;

pub mod foam_dict;

pub mod log_parser;

pub mod plan;

pub mod post_dat;

pub mod properties;

pub mod results;

pub mod run;

pub mod snappy;

pub mod stl_export;

pub mod system;

pub mod turbulence;

pub use turbulence::InletTurbulence;

pub use env::{OpenfoamEnv, check_version, discover, openfoam_version, parse_esi_version, run_cmd};
