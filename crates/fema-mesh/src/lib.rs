//! Tet10 mesh generation, conversion, and quality reporting.

pub mod convert;

pub mod error;

pub mod mesher;

pub mod quality;

pub mod script;

pub use convert::mesh_from_msh;

pub use error::MeshGenError;

pub use mesher::generate_mesh;

pub use quality::{MeshQualityReport, element_quality, quality_report};

pub use script::mesh_script;
