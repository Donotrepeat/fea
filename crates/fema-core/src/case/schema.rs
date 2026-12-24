//! Case file schema — contracts §5.
//!
//! One TOML case file per analysis; all physical quantities are SI
//! (m, kg, s, N, Pa, K, W, J). Parsing uses [`toml::from_str::<Case>`], whose
//! errors already carry line/column and an input snippet; they are wrapped as
//! [`CaseError::Parse`]. `deny_unknown_fields` is applied everywhere except
//! where `#[serde(flatten)]` is used (serde limitation).

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

use serde::de::{Error as _, IgnoredAny, MapAccess, Visitor};
use serde::{Deserialize, Deserializer, Serialize};

use crate::groups::GroupDef;
use crate::ids::Vec3;
use crate::material::record::{read_record_field, unknown_key_message};
use crate::material::{MaterialRecord, Orientation};

use super::CaseError;
use super::cfd::CfdSpec;

/// A complete analysis case: geometry, meshing, groups, materials, BCs, loads
/// and output options (TOML tables `[case]`, `[geometry]`, ...).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Case {
    /// Identity and analysis kind (`[case]`).
    pub case: CaseMeta,
    /// CAD input file (`[geometry]`).
    pub geometry: GeometrySpec,
    /// FEM meshing options (`[mesh]`); absent for CFD-only cases.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mesh: Option<MeshSpec>,
    /// Named entity selectors (`[groups]`, BTreeMap for deterministic order).
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub groups: BTreeMap<String, GroupDef>,
    /// Material assignments (`[[material]]`).
    #[serde(default, rename = "material", skip_serializing_if = "Vec::is_empty")]
    pub materials: Vec<MaterialAssignment>,
    /// Boundary conditions (`[[bc]]`).
    #[serde(default, rename = "bc", skip_serializing_if = "Vec::is_empty")]
    pub bcs: Vec<BcSpec>,
    /// Loads (`[[load]]`).
    #[serde(default, rename = "load", skip_serializing_if = "Vec::is_empty")]
    pub loads: Vec<LoadSpec>,
    /// Modal analysis options (`[modal]`), `structural.modal` only.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub modal: Option<ModalSpec>,
    /// Transient time-stepping options (`[time]`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub time: Option<TimeSpec>,
    /// Result probe points (`[[probe]]`).
    #[serde(default, rename = "probe", skip_serializing_if = "Vec::is_empty")]
    pub probes: Vec<ProbeSpec>,
    /// CFD-specific options (`[cfd]`), `cfd.*` analyses only.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cfd: Option<CfdSpec>,
    /// Solver tuning knobs (`[solver]`); all keys optional.
    #[serde(default)]
    pub solver: SolverSpec,
    /// Output options (`[output]`).
    #[serde(default)]
    pub output: OutputSpec,
}

impl Case {
    /// Parses a case file from a TOML string (e.g. the contents of a `.toml`
    /// file opened via `LoadedCase::load`).
    ///
    /// # Errors
    /// [`CaseError::Parse`] with the toml error's message (it contains the
    /// line/column and an input snippet).
    pub fn from_toml_str(s: &str) -> Result<Case, CaseError> {
        toml::from_str(s).map_err(|e| CaseError::Parse {
            path: "<string>".to_owned(),
            message: e.to_string(),
        })
    }
}

/// `[case]` table: case name and analysis kind.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CaseMeta {
    /// Case name over `[A-Za-z0-9_.-]+`; used for `<name>.results/`.
    pub name: String,
    /// Which analysis to run.
    pub analysis: AnalysisKind,
    /// Free-form description shown in listings/reports.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub description: Option<String>,
}

/// The kind of physics/solver pipeline a case runs.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum AnalysisKind {
    /// Linear static structural analysis (`"structural.static"`).
    #[serde(rename = "structural.static")]
    StructuralStatic,
    /// Eigenvalue / modal analysis (`"structural.modal"`).
    #[serde(rename = "structural.modal")]
    StructuralModal,
    /// Steady-state heat conduction (`"thermal.steady"`).
    #[serde(rename = "thermal.steady")]
    ThermalSteady,
    /// Transient heat conduction (`"thermal.transient"`).
    #[serde(rename = "thermal.transient")]
    ThermalTransient,
    /// Incompressible steady CFD (`"cfd.incompressible.steady"`).
    #[serde(rename = "cfd.incompressible.steady")]
    CfdIncompressibleSteady,
    /// Incompressible transient CFD (`"cfd.incompressible.transient"`).
    #[serde(rename = "cfd.incompressible.transient")]
    CfdIncompressibleTransient,
    /// Compressible steady CFD (`"cfd.compressible.steady"`).
    #[serde(rename = "cfd.compressible.steady")]
    CfdCompressibleSteady,
    /// Compressible transient CFD (`"cfd.compressible.transient"`).
    #[serde(rename = "cfd.compressible.transient")]
    CfdCompressibleTransient,
}

impl AnalysisKind {
    /// The physics domain this analysis belongs to.
    #[must_use]
    pub fn physics(&self) -> Physics {
        match self {
            Self::StructuralStatic | Self::StructuralModal => Physics::Structural,
            Self::ThermalSteady | Self::ThermalTransient => Physics::Thermal,
            Self::CfdIncompressibleSteady
            | Self::CfdIncompressibleTransient
            | Self::CfdCompressibleSteady
            | Self::CfdCompressibleTransient => Physics::Cfd,
        }
    }

    /// `true` if the analysis steps through time (needs `[time]`).
    #[must_use]
    pub fn is_transient(&self) -> bool {
        matches!(
            self,
            Self::ThermalTransient
                | Self::CfdIncompressibleTransient
                | Self::CfdCompressibleTransient
        )
    }

    /// The canonical case-file string, e.g. `"structural.static"`.
    #[must_use]
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::StructuralStatic => "structural.static",
            Self::StructuralModal => "structural.modal",
            Self::ThermalSteady => "thermal.steady",
            Self::ThermalTransient => "thermal.transient",
            Self::CfdIncompressibleSteady => "cfd.incompressible.steady",
            Self::CfdIncompressibleTransient => "cfd.incompressible.transient",
            Self::CfdCompressibleSteady => "cfd.compressible.steady",
            Self::CfdCompressibleTransient => "cfd.compressible.transient",
        }
    }
}

/// The physics domain of an [`AnalysisKind`] (structural, thermal or CFD).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Physics {
    /// Displacement/stress (structural static or modal).
    Structural,
    /// Temperature/heat flow (thermal steady or transient).
    Thermal,
    /// Fluid flow (CFD).
    Cfd,
}

/// `[geometry]` table: the CAD input file.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct GeometrySpec {
    /// CAD input file, relative to the case file directory
    /// (`.step`/`.stp`/`.stl`/`.msh`).
    pub file: PathBuf,
    /// STL only: unit scale factor, default 1.0 (e.g. 0.001 for mm STL).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stl_scale: Option<f64>,
    /// STL only: feature edge detection angle [deg], default 40.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stl_feature_angle: Option<f64>,
}

/// `[mesh]` table: FEM mesh generation options.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MeshSpec {
    /// Global max element size target [m].
    pub size: f64,
    /// Element interpolation order; must be 2 in v1.
    #[serde(default = "default_order")]
    pub order: u8,
    /// Globally enforced minimum element size [m] (None = auto).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_size: Option<f64>,
    /// Curvature refinement elements per 2π; `None`/0 = off.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub curvature: Option<u32>,
    /// Whether Gmsh optimization is applied to the final mesh (default true).
    #[serde(default = "default_true")]
    pub optimize: bool,
    /// Face-group local refinements (`[[mesh.refine]]`).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub refine: Vec<RefineSpec>,
}

/// [[mesh.refine]] table: local refinement on one face group.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RefineSpec {
    /// Face group to refine.
    pub group: String,
    /// Target element size inside the group [m].
    pub size: f64,
    /// Maximum size transition distance [m]; default 3 × global size.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub transition: Option<f64>,
}

/// One `[[material]]` table: a named record assigned to volume groups.
///
/// Unknown keys are rejected (a misspelled `group = [...]` would otherwise be
/// dropped, leaving an empty `groups` list, i.e. the implicit "all" volume
/// group). `#[serde(deny_unknown_fields)]` cannot be used here because the
/// record is flattened into [`crate::material::MaterialRecord`]; the custom
/// deserializer below therefore walks the raw key/value map itself.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct MaterialAssignment {
    /// Material name for library lookup (or the inline definition's name).
    pub name: String,
    /// Volume groups this material is assigned to; empty = `all`.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub groups: Vec<String>,
    /// Local orthotropic coordinate system (case file key `orientation`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub orientation: Option<Orientation>,
    /// Material properties; an inline definition when `model` is present.
    #[serde(flatten)]
    pub properties: MaterialRecord,
}

impl<'de> Deserialize<'de> for MaterialAssignment {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        // `deserialize_map` (not `deserialize_struct`) is deliberate: it makes
        // serde hand over *every* key of the table, so unknown ones can be
        // rejected instead of being silently dropped.
        deserializer.deserialize_map(MaterialAssignmentVisitor)
    }
}

/// Visitor for one `[[material]]` table of a case file.
struct MaterialAssignmentVisitor;

/// The assignment keys of a `[[material]]` table of a case file (the
/// material-record keys are listed by the material module).
const ASSIGNMENT_KEYS: &[&str] = &["name", "groups", "orientation"];

impl<'de> Visitor<'de> for MaterialAssignmentVisitor {
    type Value = MaterialAssignment;

    fn expecting(&self, formatter: &mut std::fmt::Formatter) -> std::fmt::Result {
        formatter.write_str("a material assignment table")
    }

    fn visit_map<A: MapAccess<'de>>(self, mut map: A) -> Result<Self::Value, A::Error> {
        let mut name: Option<String> = None;
        let mut groups: Vec<String> = Vec::new();
        let mut orientation: Option<Orientation> = None;
        let mut properties = MaterialRecord::default();
        let mut unknown: Option<String> = None;

        while let Some(key) = map.next_key::<String>()? {
            match key.as_str() {
                "name" => name = Some(map.next_value()?),
                "groups" => groups = map.next_value()?,
                "orientation" => orientation = Some(map.next_value()?),
                _ => {
                    if !read_record_field(&mut map, &key, &mut properties)? {
                        if unknown.is_none() {
                            unknown = Some(key);
                        }
                        let _: IgnoredAny = map.next_value()?;
                    }
                }
            }
        }

        if let Some(key) = unknown {
            return Err(A::Error::custom(unknown_key_message(
                &key,
                name.as_deref(),
                ASSIGNMENT_KEYS,
            )));
        }
        let name = name.ok_or_else(|| A::Error::missing_field("name"))?;
        Ok(MaterialAssignment {
            name,
            groups,
            orientation,
            properties,
        })
    }
}

/// Boundary condition, tagged by the case file key `type`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum BcSpec {
    // --- structural ---
    /// Fully fixed support (all 3 translations).
    Fixed {
        /// Group the BC applies to.
        group: String,
    },
    /// Partial support fixing the listed translation components.
    #[serde(alias = "partial")]
    Pinned {
        /// Group the BC applies to.
        group: String,
        /// Fixed translation components, e.g. `dofs = ["z"]`.
        dofs: Vec<Dof>,
    },
    // --- thermal ---
    /// Prescribed temperature.
    Temperature {
        /// Group the BC applies to.
        group: String,
        /// Prescribed temperature [K].
        value: f64,
    },
    /// Prescribed heat flux, positive = INTO the body.
    HeatFlux {
        /// Group the BC applies to.
        group: String,
        /// Heat flux [W/m²], positive into the body.
        flux: f64,
    },
    /// Convective heat transfer with a surrounding coolant.
    Convection {
        /// Group the BC applies to.
        group: String,
        /// Convection coefficient [W/(m²·K)].
        h: f64,
        /// Ambient (coolant) temperature [K].
        ambient: f64,
    },
    /// Radiative heat transfer with a surrounding enclosure.
    Radiation {
        /// Group the BC applies to.
        group: String,
        /// Emissivity in [0, 1]; defaults to the material's emissivity.
        #[serde(default)]
        emissivity: Option<f64>,
        /// Surrounding enclosure temperature [K].
        ambient: f64,
    },
    // --- cfd ---
    /// Velocity inlet patch (group-less = external-domain `inlet`).
    VelocityInlet {
        /// Face group (external flow may omit it → `inlet` patch).
        #[serde(default)]
        group: Option<String>,
        /// Inflow velocity [m/s].
        velocity: Vec3,
        /// Inflow temperature [K] (compressible only).
        #[serde(default)]
        temperature: Option<f64>,
        /// Turbulence intensity as a fraction (0.05 = 5 %).
        #[serde(default)]
        turbulence_intensity: Option<f64>,
        /// Turbulence length scale [m].
        #[serde(default)]
        length_scale: Option<f64>,
    },
    /// Mass flow inlet (`[[bc]] type = "mass_flow_inlet"`).
    MassFlowInlet {
        /// Group the BC applies to.
        group: String,
        /// Inflow mass flow rate [kg/s].
        mass_flow: f64,
        /// Inflow temperature [K] (compressible only).
        #[serde(default)]
        temperature: Option<f64>,
        /// Turbulence intensity as a fraction (0.05 = 5 %).
        #[serde(default)]
        turbulence_intensity: Option<f64>,
        /// Turbulence length scale [m].
        #[serde(default)]
        length_scale: Option<f64>,
    },
    /// Static-pressure outlet patch (group-less = external `outlet`).
    PressureOutlet {
        /// Face group (external flow may omit it → `outlet` patch).
        #[serde(default)]
        group: Option<String>,
        /// Static pressure [Pa, gauge].
        pressure: f64,
    },
    /// No-slip wall with optional fixed temperature.
    Wall {
        /// Group the BC applies to.
        group: String,
        /// Optional wall temperature [K] (thermal CFD).
        #[serde(default)]
        temperature: Option<f64>,
    },
    /// Slip (free-slip, zero normal gradient) wall.
    Slip {
        /// Group the BC applies to.
        group: String,
    },
    /// Symmetry plane.
    Symmetry {
        /// Group the BC applies to.
        group: String,
    },
    /// Far-field (external flow, small perturbation) boundary.
    FarField {
        /// Face group (external flow may omit it).
        #[serde(default)]
        group: Option<String>,
        /// Free-stream velocity [m/s].
        velocity: Vec3,
        /// Free-stream static pressure [Pa, gauge].
        pressure: f64,
        /// Free-stream temperature [K].
        temperature: f64,
    },
}

/// Translation components selectable by a `pinned` BC.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Dof {
    /// Translation along x.
    X,
    /// Translation along y.
    Y,
    /// Translation along z.
    Z,
}

impl BcSpec {
    /// The group this BC references, if it has one.
    #[must_use]
    pub fn group(&self) -> Option<&str> {
        match self {
            Self::Fixed { group }
            | Self::Pinned { group, .. }
            | Self::Temperature { group, .. }
            | Self::HeatFlux { group, .. }
            | Self::Convection { group, .. }
            | Self::Radiation { group, .. }
            | Self::MassFlowInlet { group, .. }
            | Self::Wall { group, .. }
            | Self::Slip { group }
            | Self::Symmetry { group } => Some(group),
            Self::VelocityInlet { group, .. }
            | Self::PressureOutlet { group, .. }
            | Self::FarField { group, .. } => group.as_deref(),
        }
    }

    /// The BC type tag as written in the case file, e.g. `"fixed"`.
    #[must_use]
    pub fn type_name(&self) -> &'static str {
        match self {
            Self::Fixed { .. } => "fixed",
            Self::Pinned { .. } => "pinned",
            Self::Temperature { .. } => "temperature",
            Self::HeatFlux { .. } => "heat_flux",
            Self::Convection { .. } => "convection",
            Self::Radiation { .. } => "radiation",
            Self::VelocityInlet { .. } => "velocity_inlet",
            Self::MassFlowInlet { .. } => "mass_flow_inlet",
            Self::PressureOutlet { .. } => "pressure_outlet",
            Self::Wall { .. } => "wall",
            Self::Slip { .. } => "slip",
            Self::Symmetry { .. } => "symmetry",
            Self::FarField { .. } => "far_field",
        }
    }

    /// Which physics solver consumes this BC.
    #[must_use]
    pub fn physics(&self) -> Physics {
        match self {
            Self::Fixed { .. } | Self::Pinned { .. } => Physics::Structural,
            Self::Temperature { .. }
            | Self::HeatFlux { .. }
            | Self::Convection { .. }
            | Self::Radiation { .. } => Physics::Thermal,
            Self::VelocityInlet { .. }
            | Self::MassFlowInlet { .. }
            | Self::PressureOutlet { .. }
            | Self::Wall { .. }
            | Self::Slip { .. }
            | Self::Symmetry { .. }
            | Self::FarField { .. } => Physics::Cfd,
        }
    }
}

/// Load, tagged by the case file key `type`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum LoadSpec {
    // --- structural ---
    /// Total force distributed uniformly over the group's area.
    Force {
        /// Face group the load applies to.
        group: String,
        /// Total force vector [N], distributed uniformly by area.
        vector: Vec3,
    },
    /// Pressure load, positive pushes INTO the surface (along −normal).
    Pressure {
        /// Face group the load applies to.
        group: String,
        /// Pressure value [Pa], positive into the surface.
        value: f64,
    },
    /// Gravity-type body force (applies to every material-assigned volume).
    Gravity {
        /// Acceleration vector [m/s²]; body force density = ρ·vector.
        vector: Vec3,
    },
    /// Remote point coupling (RBE2) on a face group.
    Remote {
        /// Face group coupled to the remote point.
        group: String,
        /// Remote point location [m].
        point: Vec3,
        /// Force applied at the remote point [N] (default zero).
        #[serde(default)]
        force: Vec3,
        /// Moment applied at the remote point [N·m] (default zero).
        #[serde(default)]
        moment: Vec3,
        /// Coupling type (default `distributing`).
        #[serde(default)]
        coupling: Coupling,
    },
    // --- thermal ---
    /// Volumetric heat generation on a volume group.
    VolumeHeat {
        /// Volume group the load applies to.
        group: String,
        /// Heat source power density [W/m³].
        power_density: f64,
    },
    /// Surface heat source on a face group (positive = into the body).
    SurfaceHeat {
        /// Face group the load applies to.
        group: String,
        /// Total power [W] injected into the body.
        power: f64,
    },
}

/// How remote-point (RBE2) coupling transfers motion to the coupled nodes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Coupling {
    /// Coupled DOFs follow the remote point's weighted average (default).
    #[default]
    Distributing,
    /// Coupled DOFs deform rigidly with the remote point.
    Rigid,
}

impl LoadSpec {
    /// The group this load references, if it has one.
    #[must_use]
    pub fn group(&self) -> Option<&str> {
        match self {
            Self::Force { group, .. }
            | Self::Pressure { group, .. }
            | Self::Remote { group, .. }
            | Self::VolumeHeat { group, .. }
            | Self::SurfaceHeat { group, .. } => Some(group),
            Self::Gravity { .. } => None,
        }
    }

    /// The load type tag as written in the case file, e.g. `"force"`.
    #[must_use]
    pub fn type_name(&self) -> &'static str {
        match self {
            Self::Force { .. } => "force",
            Self::Pressure { .. } => "pressure",
            Self::Gravity { .. } => "gravity",
            Self::Remote { .. } => "remote",
            Self::VolumeHeat { .. } => "volume_heat",
            Self::SurfaceHeat { .. } => "surface_heat",
        }
    }

    /// Which physics solver consumes this load.
    #[must_use]
    pub fn physics(&self) -> Physics {
        match self {
            Self::Force { .. }
            | Self::Pressure { .. }
            | Self::Gravity { .. }
            | Self::Remote { .. } => Physics::Structural,
            Self::VolumeHeat { .. } | Self::SurfaceHeat { .. } => Physics::Thermal,
        }
    }
}

/// `[modal]` table: eigenvalue analysis options.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ModalSpec {
    /// Number of modes to compute, default 6.
    #[serde(default = "default_modes")]
    pub modes: usize,
    /// Shift for which modes are found [Hz]; default: auto (see contracts
    /// §9.5).
    #[serde(default)]
    pub shift_hz: Option<f64>,
    /// Eigen residual tolerance, default 1e-8.
    #[serde(default = "default_eig_tol")]
    pub tolerance: f64,
    /// Free-free modal analysis: build the model without supports (additive
    /// schema extension, task M2-03; omitted from TOML when false).
    #[serde(default, skip_serializing_if = "is_false")]
    pub free_free: bool,
}

/// `[time]` table: transient time-stepping options.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TimeSpec {
    /// Initial temperature [K] (required for `thermal.transient`).
    #[serde(default)]
    pub initial_temperature: Option<f64>,
    /// End time [s].
    pub end: f64,
    /// Fixed time step [s].
    pub step: f64,
    /// Time integration scheme (default `backward_euler`).
    #[serde(default)]
    pub scheme: TimeScheme,
    /// Snapshot output times [s] (`t = 0` is always included).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub output_times: Vec<f64>,
    /// Snapshot every N steps, if `output_times` is empty.
    #[serde(default)]
    pub output_every: Option<u32>,
    /// CFD transient write interval [s].
    #[serde(default)]
    pub write_interval: Option<f64>,
    /// CFD transient max Courant number (enables `adjustTimeStep`).
    #[serde(default)]
    pub max_courant: Option<f64>,
}

/// Time integration scheme for transient analyses.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum TimeScheme {
    /// Implicit first-order backward Euler (default).
    #[default]
    BackwardEuler,
    /// Second-order trapezoidal (Crank–Nicolson).
    CrankNicolson,
}

/// `[[probe]]` table: a named point whose value is tracked over a run.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ProbeSpec {
    /// Probe name used in output files/reports.
    pub name: String,
    /// Probe location [m].
    pub point: Vec3,
}

/// Which linear-solver strategy to use for SPD FEM systems.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum SolverMethod {
    /// Direct sparse Cholesky when its memory estimate fits the budget,
    /// otherwise the iterative PCG fallback.
    #[default]
    Auto,
    /// Direct sparse Cholesky only; refuse with a clear error when the
    /// estimated factor memory exceeds the budget.
    Direct,
    /// Preconditioned conjugate gradient (Jacobi-preconditioned PCG).
    Pcg,
}

/// `[solver]` table: solver tuning knobs; all keys optional.
///
/// Listed defaults are applied when the key is absent.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct SolverSpec {
    /// FEM rayon thread count (None = all cores).
    pub threads: Option<usize>,
    /// Thermal radiation Newton tolerance (relative), default 1e-8.
    pub newton_tolerance: Option<f64>,
    /// Max Newton iterations, default 30.
    pub max_newton_iterations: Option<u32>,
    /// CFD steady iterations (default 1000).
    pub iterations: Option<u32>,
    /// CFD MPI ranks (default 1 = serial).
    pub processes: Option<u32>,
    /// CFD residualControl (default 1e-5).
    pub residual_tolerance: Option<f64>,
    /// SPD linear solver choice (None = auto).
    pub method: Option<SolverMethod>,
    /// Upper bound for solver working memory in MiB (None = automatic).
    pub max_memory_mb: Option<u64>,
    /// PCG relative residual tolerance, default 1e-8.
    pub pcg_tolerance: Option<f64>,
    /// PCG maximum iterations, default 5000.
    pub pcg_max_iterations: Option<u32>,
}

/// `[output]` table: what artifacts a run leaves behind.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct OutputSpec {
    /// Write VTK files for each result step, default true.
    pub vtk: bool,
    /// Report formats to render (default none).
    pub report: Vec<ReportFormat>,
    /// Required safety factor for the pass/fail verdict, default 1.0.
    pub min_safety_factor: f64,
    /// Render result images for reports, default true.
    pub images: bool,
}

impl Default for OutputSpec {
    fn default() -> Self {
        Self {
            vtk: true,
            report: Vec::new(),
            min_safety_factor: 1.0,
            images: true,
        }
    }
}

/// Report output format.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum ReportFormat {
    /// HTML report.
    Html,
    /// PDF report.
    Pdf,
}

// serde default providers (path strings in the attributes above).
fn default_order() -> u8 {
    2
}

fn default_true() -> bool {
    true
}

fn is_false(value: &bool) -> bool {
    !*value
}

fn default_modes() -> usize {
    6
}

fn default_eig_tol() -> f64 {
    1.0e-8
}

/// A parsed case together with the directory it was loaded from.
///
/// All relative paths inside the case (geometry, tool outputs) are interpreted
/// against [`LoadedCase::dir`].
#[derive(Debug, Clone, PartialEq)]
pub struct LoadedCase {
    /// The parsed case.
    pub case: Case,
    /// Path of the case TOML file as given to [`LoadedCase::load`].
    pub path: PathBuf,
    /// Canonicalized directory containing the case TOML file.
    pub dir: PathBuf,
}

impl LoadedCase {
    /// Reads and parses the case file at `path`; resolves `dir` to the
    /// canonicalized parent directory.
    ///
    /// # Errors
    /// [`CaseError::Io`] when the file cannot be read or canonicalized,
    /// [`CaseError::Parse`] when the TOML text is invalid.
    pub fn load(path: &Path) -> Result<LoadedCase, CaseError> {
        let path_display = path.display().to_string();
        let text = std::fs::read_to_string(path).map_err(|source| CaseError::Io {
            path: path_display.clone(),
            source,
        })?;
        let case = Case::from_toml_str(&text).map_err(|e| match e {
            CaseError::Parse { message, .. } => CaseError::Parse {
                path: path_display.clone(),
                message,
            },
            other => other,
        })?;
        let dir = path
            .canonicalize()
            .map_err(|source| CaseError::Io {
                path: path_display.clone(),
                source,
            })?
            .parent()
            .unwrap_or(Path::new("."))
            .to_path_buf();
        Ok(LoadedCase {
            case,
            path: path.to_path_buf(),
            dir,
        })
    }

    /// Absolute path of the geometry file (absolute input passes through).
    #[must_use]
    pub fn geometry_path(&self) -> PathBuf {
        let file = Path::new(&self.case.geometry.file);
        if file.is_absolute() {
            file.to_path_buf()
        } else {
            self.dir.join(file)
        }
    }

    /// Directory where this case's results are stored.
    #[must_use]
    pub fn results_dir(&self) -> PathBuf {
        self.dir.join(format!("{}.results", self.case.case.name))
    }
}
