//! Geometry import and MSH 4.1 input/output.

pub mod error;

pub mod gmsh;

pub mod model;

pub mod msh;

pub mod stl;

pub use gmsh::{
    GmshRun, default_thread_count, import_snippet, prepare_geometry_file, run_gmsh,
    surface_preview_script,
};

pub use model::{GeoEdge, GeoFace, GeometryKind, GeometryModel, load_geometry, model_from_msh};

pub use msh::{
    MshElementBlock, MshEntities, MshError, MshFile, nodes_per_element, parse_msh, read_msh,
    write_msh_tet10,
};
