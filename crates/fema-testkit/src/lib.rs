//! Shared meshing and assertion utilities for tests.

pub mod analytic;

pub mod annulus_mesh;

#[doc(inline)]
pub use annulus_mesh::{AnnulusSpec, annulus_face, annulus_mesh};

pub mod assert;

pub mod box_mesh;

pub mod cases;

pub mod convergence;

pub mod tools;
