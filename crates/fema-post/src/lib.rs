//! Result storage, post-processing, and visualization helpers.

pub mod derived;
pub use derived::{
    engineering_to_tensor_strain, equivalent_strain, extremum_max, extremum_min, principal,
    safety_factor, von_mises,
};

pub mod error;

pub mod locate;
pub use locate::{PointLocator, ProbeLocation};

pub mod names;

pub mod results;

pub mod store;

pub mod streamlines;
pub use streamlines::{
    STAGNATION_EPS_REL, Streamline, StreamlineSettingsPost, Tet10VelField, UnstructuredVelField,
    VelField, VelSample, integrate, integrate_unstructured, integrate_with,
};

pub mod summary;

pub use error::{StoreError, VtkError};

pub use names::{
    CFD_TEMPERATURE, DISPLACEMENT, DISPLACEMENT_MAG, ELEMENT_QUALITY, EQUIVALENT_STRAIN, HEAT_FLUX,
    MATERIAL_ID, MODE_SHAPE, MODE_SHAPE_MAG, PRESSURE, PRINCIPAL_STRESS, SAFETY_FACTOR, STRAIN,
    STRESS, TEMPERATURE, TURBULENCE_EPSILON, TURBULENCE_K, TURBULENCE_OMEGA, TURBULENT_VISCOSITY,
    VELOCITY, VON_MISES, WALL_SHEAR_STRESS, Y_PLUS,
};

pub use results::{
    Field, Location, ResultMesh, ResultSet, ResultStep, SurfacePatch, UnstructuredMesh,
};

pub use store::{FieldEntry, MeshHeader, PatchEntry, ResultsDir, ResultsManifest, StepEntry};

pub use summary::{
    CfdSummary, CheckMeshSummary, Extremum, ForceResult, GroupHeatFlow, GroupReaction,
    MeshQualityReport, MeshStats, ModalSummary, ModeInfo, ModeParticipation, ProbeHistory,
    RemotePointResult, SolveStats, StaticSummary, Summary, ThermalSummary, YPlusStats,
};

pub mod viz;

pub use viz::{
    ColorScale, Colormap, NO_PARENT_TET, Plane, SkinMesh, SliceMesh, extract_skin,
    remap_skin_to_internal_points, skin_from_unstructured, slice_tet10, slice_unstructured,
};

pub mod vtk_legacy;

pub mod vtu;

pub use vtu::{
    VtuEncoding, write_pvd, write_result_set_vtk, write_vtu_tet10, write_vtu_unstructured,
};

pub use vtk_legacy::{LegacyVtk, read_legacy_vtk, read_patch_vtk};
