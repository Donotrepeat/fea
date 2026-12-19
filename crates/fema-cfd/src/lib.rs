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

pub use turbulence::{InletTurbulence, ras_model_name, turbulence_properties_dict};

pub use block_mesh::{block_mesh_dict, cells_for, write_block_mesh};
pub use case_writer::write_case;
pub use check_mesh::parse_check_mesh;
pub use env::{
    OpenfoamEnv, check_version, discover, openfoam_version, parse_esi_version, run_cmd,
    run_cmd_lines,
};
pub use error::CfdError;
pub use fields::field_files_0;
pub use plan::{
    CfdPlan, DEFAULT_P_REFERENCE_PRESSURE, PatchKind, PatchPlan, ResolvedReference, plan_case,
    validate_patch_consistency,
};
pub use post_dat::{parse_coeffs, parse_field_min_max, parse_forces, parse_residuals, parse_yplus};
pub use properties::{FluidProperties, R_UNIVERSAL, constant_dicts, resolve_fluid};
pub use results::import_results;
pub use run::{
    CfdRunInfo, CommandRunner, OpenfoamRunner, run_case, run_case_mesh, run_case_mesh_with,
    run_case_with,
};
pub use snappy::{
    feature_extract_dict, snappy_dict, write_feature_extract_dict, write_snappy_dict,
};
pub use stl_export::export_surface_stl;
pub use system::{solution_fields, system_dicts};
