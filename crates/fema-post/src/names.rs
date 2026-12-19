//! Standard result field names — contracts §12.2.
//!
//! Use these constants everywhere a field is written, read, or selected in
//! the GUI/report, so that names stay consistent across crates. CFD names are
//! exactly the OpenFOAM field names (`U`, `p`, `yPlus`, ...).

/// Per-node displacement `[m]`, 3 components.
pub const DISPLACEMENT: &str = "displacement";
/// Per-node displacement magnitude `[m]`, 1 component.
pub const DISPLACEMENT_MAG: &str = "displacement_magnitude";
/// Per-node Cauchy stress `[Pa]`, 6 components in Voigt order `[xx, yy, zz, xy, yz, xz]`.
pub const STRESS: &str = "stress";
/// Per-node strain (dimensionless), 6 components in Voigt order with
/// **tensor** shear (`strain[3] = γ_xy / 2`).
pub const STRAIN: &str = "strain";
/// Per-node von Mises equivalent stress `[Pa]`, 1 component.
pub const VON_MISES: &str = "von_mises";
/// Per-node principal stresses `[Pa]`, 3 components with `σ1 ≥ σ2 ≥ σ3`.
pub const PRINCIPAL_STRESS: &str = "principal_stress";
/// Per-node equivalent strain `√(2/3 εᵈᵉᵛ : εᵈᵉᵛ)` (dimensionless), 1 component.
pub const EQUIVALENT_STRAIN: &str = "equivalent_strain";
/// Per-node safety factor `min(yield / von Mises, 1e6)`, 1 component.
pub const SAFETY_FACTOR: &str = "safety_factor";
/// Per-node mode shape of one modal step (display-normalized so the maximum
/// nodal magnitude is 1), 3 components.
pub const MODE_SHAPE: &str = "mode_shape";
/// Per-node magnitude of the display-normalized mode shape, 1 component.
pub const MODE_SHAPE_MAG: &str = "mode_shape_mag";
/// Per-node temperature `[K]`, 1 component.
pub const TEMPERATURE: &str = "temperature";
/// Per-node heat flux `[W/m²]`, 3 components.
pub const HEAT_FLUX: &str = "heat_flux";
/// Per-element material index into the resolved material table, 1 component.
pub const MATERIAL_ID: &str = "material_id";
/// Per-element normalized element quality (1 = regular tetrahedron), 1 component.
pub const ELEMENT_QUALITY: &str = "element_quality";

// CFD fields — names are exactly the OpenFOAM field names.

/// Per-point velocity `[m/s]`, 3 components (OpenFOAM `U`).
pub const VELOCITY: &str = "U";
/// Per-cell static pressure `[Pa]`, 1 component (OpenFOAM `p`, kinematic
/// pressure converted to physical pressure for incompressible flow).
pub const PRESSURE: &str = "p";
/// Per-point temperature `[K]`, 1 component (OpenFOAM `T`).
pub const CFD_TEMPERATURE: &str = "T";
/// Per-cell turbulent kinetic energy `[m²/s²]`, 1 component (OpenFOAM `k`).
pub const TURBULENCE_K: &str = "k";
/// Per-cell turbulent dissipation `[m²/s³]`, 1 component (OpenFOAM `epsilon`).
pub const TURBULENCE_EPSILON: &str = "epsilon";
/// Per-cell specific dissipation rate `[1/s]`, 1 component (OpenFOAM `omega`).
pub const TURBULENCE_OMEGA: &str = "omega";
/// Per-cell kinematic turbulent viscosity `[m²/s]`, 1 component (OpenFOAM `nut`).
pub const TURBULENT_VISCOSITY: &str = "nut";
/// Per-point wall `y+` (dimensionless), 1 component (OpenFOAM `yPlus`).
pub const Y_PLUS: &str = "yPlus";
/// Per-point wall shear stress `[Pa]`, 3 components (OpenFOAM `wallShearStress`).
pub const WALL_SHEAR_STRESS: &str = "wallShearStress";
