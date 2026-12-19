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

pub use assign::{AssignError, ElementMaterials, ResolvedMaterial, resolve_materials};
pub use case::{Case, CaseError, LoadedCase};
pub use config::{ConfigError, FemaConfig};
pub use fem_input::FemInput;
pub use groups::{GroupDef, GroupError, ResolvedGroup, ResolvedGroups, resolve_groups};
pub use ids::*;
pub use material::{
    BUILTIN_NAMES, Conductivity, Elastic, ElasticModel, Material, MaterialError, MaterialFile,
    MaterialLibrary, MaterialRecord, MaterialSource, NamedMaterialRecord, Orientation,
};

pub use math::{Aabb, add, cross, dot, norm, normalize, scale, sub};
pub use mesh::{Mesh, MeshError, TriParent};
pub use process::{
    ProcessError, ProcessOutput, ProcessSpec, StreamKind, bash_with_env, run_streaming, shell_quote,
};
pub use progress::{
    CancelToken, Cancelled, ChannelSink, LogLevel, NullSink, ProgressEvent, ProgressSink,
    RunContext, Stage, TracingSink,
};
pub use tools::{Tool, ToolError, ToolPaths};
pub use topology::{
    GMSH_TET10_TO_FEMA, TET10_EDGES, TET10_FACES, TET10_FLIP, TET10_SUBTETS, TRI6_FLIP,
    TRI6_SUBTRIS,
};
