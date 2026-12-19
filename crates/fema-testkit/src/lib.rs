//! Shared meshing and assertion utilities for tests.

pub mod analytic;

pub mod annulus_mesh;

#[doc(inline)]
pub use annulus_mesh::{AnnulusSpec, annulus_face, annulus_mesh};

pub mod assert;

#[doc(inline)]
pub use assert::assert_rel;

pub mod box_mesh;

pub mod cases;

pub mod convergence;

#[doc(inline)]
pub use convergence::{assert_convergence, observed_rates};

pub mod sphere;

#[doc(inline)]
pub use sphere::{SphereMesh, icosphere};

pub mod tools;

#[doc(inline)]
pub use tools::{require_tool, temp_dir};
