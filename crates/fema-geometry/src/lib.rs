//! Geometry import and MSH 4.1 input/output.

pub mod error;

pub mod gmsh;

pub mod model;

pub mod msh;

pub mod stl;

pub use msh::{
    MshElementBlock, MshEntities, MshError, MshFile, nodes_per_element, parse_msh, read_msh,
    write_msh_tet10,
};
