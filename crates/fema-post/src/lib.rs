//! Result storage, post-processing, and visualization helpers.

pub mod derived;
pub use derived::{
    engineering_to_tensor_strain, equivalent_strain, extremum_max, extremum_min, principal,
    safety_factor, von_mises,
};

pub mod error;

pub mod locate;

pub mod names;

pub mod results;

pub mod store;

pub mod streamlines;

pub mod summary;

pub mod viz;

pub use viz::{ColorScale, Colormap, SkinMesh, extract_skin};

pub mod vtk_legacy;

pub mod vtu;
