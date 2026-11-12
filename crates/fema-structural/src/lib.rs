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

pub use constitutive::{
    ElasticityTable, ElementMaterials, ResolvedMaterial, Voigt6, d_of_material, isotropic_d,
    orthotropic_d, rotate_d, tensor_to_voigt_stress, voigt_stress_to_tensor,
};

pub use error::StructuralError;
