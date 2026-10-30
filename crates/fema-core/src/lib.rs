//! Core data models, case files, materials, and runtime services.

pub mod assign;

pub mod case;

pub mod config;

pub mod constants;

pub mod error;

pub mod fem_input;

pub mod groups;

pub mod ids;

pub mod material;

pub mod math;

pub mod mesh;

pub mod process;

pub mod progress;

pub mod tools;

pub mod topology;

pub use ids::*;
pub use math::{Aabb, add, cross, dot, norm, normalize, scale, sub};
