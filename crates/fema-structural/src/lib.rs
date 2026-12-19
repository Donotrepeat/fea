//! Linear structural static and modal analysis.

pub mod bmatrix;

pub mod constitutive;

pub mod error;

pub mod loads;

pub mod mass;

pub mod modal;

pub mod model;

pub mod participation;

pub mod rbe2;

pub mod rbe3;

pub mod reactions;

pub mod recovery;

pub mod results;

pub mod static_solve;

pub mod stiffness;

pub mod supports;

pub use bmatrix::b_matrix;
pub use constitutive::{
    ElasticityTable, ElementMaterials, ResolvedMaterial, Voigt6, d_of_material, isotropic_d,
    orthotropic_d, rotate_d, tensor_to_voigt_stress, voigt_stress_to_tensor,
};

pub use error::StructuralError;
pub use loads::{load_vector, structural_mass};
pub use mass::element_mass;
pub use modal::{ModalSolution, solve_modal, solve_modal_with_stats};
pub use model::{RemoteCoupling, StructuralModel, apply_rigid_couplings, build_model};
pub use participation::participation;
pub use rbe2::{add_rbe2, rbe2_loads};
pub use rbe3::rbe3_traction;
pub use reactions::reactions;
pub use recovery::{NodalStressStrain, recover_stress_strain};
pub use results::{modal_result_set, modal_summary, static_result_set};
pub use stiffness::element_stiffness;
pub use supports::{SupportMap, build_supports};
// SolveStats / RemotePointResult live in fema-post::summary (their home, to
// avoid dependency cycles); re-exported here per contracts §10/§12.3.
pub use fema_post::summary::{GroupReaction, ModeParticipation, RemotePointResult, SolveStats};

pub use static_solve::{StaticSolution, solve_static};
