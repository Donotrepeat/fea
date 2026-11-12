//! CFD-specific case section — contracts §5 (CFD tables).
//!
//! These types live under `[cfd]` in a case file and are only present for
//! `cfd.*` analyses; all other physics use the tables in
//! [`super::schema`].

use serde::{Deserialize, Serialize};

use crate::ids::Vec3;

/// `[cfd]` table: flow setup for `cfd.*` analyses.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CfdSpec {
    /// External (open flow around a part) or internal (filled cavity) flow.
    #[serde(rename = "type")]
    pub flow: FlowType,
    /// Turbulence model (default `kOmegaSST`).
    #[serde(default)]
    pub turbulence: TurbulenceModel,
    /// Working fluid preset: `"air"` | `"water"` | `"custom"` (default `air`).
    #[serde(default = "default_fluid")]
    pub fluid: String,
    /// Physical properties; required for `fluid = "custom"`, overrides the
    /// preset otherwise.
    #[serde(default)]
    pub fluid_properties: Option<FluidProperties>,
    /// Internal flow: point inside the cavity [m] (REQUIRED).
    #[serde(default)]
    pub location_in_mesh: Option<Vec3>,
    /// External flow: domain padding around the part bbox [m] (REQUIRED).
    #[serde(default)]
    pub domain: Option<DomainSpec>,
    /// Background mesh and surface refinement options (`[cfd.mesh]`).
    pub mesh: CfdMeshSpec,
    /// Force/drag coefficient reference quantities (`[cfd.reference]`).
    #[serde(default)]
    pub reference: Option<ReferenceSpec>,
}

/// External (free stream around a part) vs internal (cavity/pipe) flow.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FlowType {
    /// Open flow domain around the part; needs `[cfd.domain]`.
    External,
    /// Closed cavity flow domain; needs `location_in_mesh`.
    Internal,
}

/// Turbulence closures supported by the CFD solver.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum TurbulenceModel {
    /// No turbulence model (laminar flow).
    #[serde(rename = "laminar")]
    Laminar,
    /// k-epsilon model.
    #[serde(rename = "kEpsilon")]
    KEpsilon,
    /// Realizable k-epsilon model.
    #[serde(rename = "realizableKE")]
    RealizableKE,
    /// k-omega SST model (default).
    #[default]
    #[serde(rename = "kOmegaSST")]
    KOmegaSst,
}

/// Custom fluid physical properties.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FluidProperties {
    /// Density [kg/m³] (incompressible; reference density for compressible).
    pub density: f64,
    /// Kinematic viscosity [m²/s].
    pub kinematic_viscosity: f64,
    /// Specific heat [J/(kg·K)] (compressible).
    #[serde(default)]
    pub specific_heat: Option<f64>,
    /// Prandtl number.
    #[serde(default)]
    pub prandtl: Option<f64>,
    /// Molar mass [kg/kmol] (compressible).
    #[serde(default)]
    pub molar_mass: Option<f64>,
}

/// `[cfd.domain]` table: external-flow domain padding around the part bbox.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DomainSpec {
    /// Padding upstream (direction of inflow) [m].
    pub upstream: f64,
    /// Padding downstream of the part [m].
    pub downstream: f64,
    /// Padding to each lateral side [m].
    pub lateral: f64,
}

/// `[cfd.mesh]` table: background mesh, refinement and boundary layers.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CfdMeshSpec {
    /// Background cell size [m].
    pub background_size: f64,
    /// snappy (min, max) refinement level on part surfaces.
    pub surface_level: [u32; 2],
    /// Refinement level for feature edges; default = `surface_level.1`.
    #[serde(default)]
    pub feature_level: Option<u32>,
    /// Boundary-layer count (0 = no layers).
    #[serde(default)]
    pub layers: u32,
    /// Boundary-layer thickness expansion ratio, default 1.2.
    #[serde(default = "default_expansion")]
    pub expansion_ratio: f64,
    /// Absolute first-layer thickness [m]; None ⇒ relative final layer
    /// thickness 0.3.
    #[serde(default)]
    pub first_layer_thickness: Option<f64>,
    /// Box refinement regions (`[[cfd.mesh.region]]`).
    #[serde(default, rename = "region", skip_serializing_if = "Vec::is_empty")]
    pub regions: Vec<RefinementRegion>,
}

/// `[[cfd.mesh.region]]` table: Box refinement region.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RefinementRegion {
    /// Minimum corner [m].
    pub min: Vec3,
    /// Maximum corner [m].
    pub max: Vec3,
    /// Refinement level inside the box.
    pub level: u32,
}

/// `[cfd.reference]` table: reference quantities for force coefficients.
///
/// All values optional; missing ones are derived from the geometry and inlet
/// conditions (see field docs).
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct ReferenceSpec {
    /// Force-coefficient reference area [m²]; default = projected bbox area
    /// normal to the flow.
    pub area: Option<f64>,
    /// Moment reference length [m]; default = bbox extent along the flow.
    pub length: Option<f64>,
    /// Velocity used for the Reynolds number [m/s]; default = inlet velocity.
    pub velocity: Option<f64>,
    /// Moment reference point [m]; default = bbox center.
    pub center: Option<Vec3>,
    /// Lift direction unit vector; default +z (or +y when flow ∥ z).
    pub lift_direction: Option<Vec3>,
    /// Absolute operating pressure [Pa] (compressible); default 101325.
    pub pressure: Option<f64>,
}

// serde default providers (path strings in the attributes above).
fn default_fluid() -> String {
    "air".to_owned()
}

fn default_expansion() -> f64 {
    1.2
}
