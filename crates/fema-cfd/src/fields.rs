//! `0/` field files for the *incompressible* solvers — task M5-09 (spec §8.4,
//! contracts §13 patch naming).
//!
//! Generates the boundary-condition files consumed by the incompressible
//! solver family (`simpleFoam`, `pimpleFoam`), in write order:
//!
//! | file | class | written when |
//! |---|---|---|
//! | `0/U` | `volVectorField` | always |
//! | `0/p` | `volScalarField` | always |
//! | `0/k` + `0/epsilon` | `volScalarField` | `kEpsilon` / `realizableKE` |
//! | `0/k` + `0/omega` | `volScalarField` | `kOmegaSST` |
//! | `0/nut` | `volScalarField` | always |
//! | `0/alphat` | `volScalarField` | always (inert placeholder) |
//!
//! Laminar flow ([`TurbulenceModel::Laminar`]) gets no turbulence scalar
//! files at all (`k`/`epsilon`/`omega` are absent).
//!
//! # Kinematic pressure (IMPORTANT)
//!
//! OpenFOAM's *incompressible* solvers carry pressure as the **kinematic
//! pressure p/ρ [m²/s²]** (field dimensions `[0 2 -2]`), not as static
//! pressure in Pa. The case file specifies outlet pressures in **Pa (gauge)**
//! (spec §9.3: `pressure = 0.0 # Pa (gauge)`), so the conversion
//!
//! ```text
//! p_kinematic [m²/s²] = p_Pa [Pa] / ρ [kg/m³]
//! ```
//!
//! happens here, at generation time (`0/p` and `totalPressure p0`).
//! Reporting (task M5-16, contracts §12.2) converts **back**:
//! `p_Pa = p_kinematic · ρ`. Example: 100 Pa with ρ = 1.2 kg/m³ → `0/p`
//! carries 83.333… m²/s².
//!
//! # Boundary conditions per patch (spec §8.4)
//!
//! The BC-to-patch mapping follows [`PatchPlan::bc`] (contracts §13); the
//! patch kind decides the constraint patches and the fallbacks:
//!
//! | patch kind | BC | `U` | `p` | `k`/`ε`/`ω` | `nut` |
//! |---|---|---|---|---|---|
//! | inlet | `velocity_inlet` | `fixedValue` | `zeroGradient` | `fixedValue` (M5-08 values) | `calculated` |
//! | inlet | `far_field` | `freestreamVelocity` | `totalPressure` (p₀ kinematic) | `fixedValue` | `calculated` |
//! | inlet | `mass_flow_inlet` | `zeroGradient` + warn¹ | `zeroGradient` + warn¹ | `fixedValue` (from U_ref) | `calculated` |
//! | outlet | `pressure_outlet` | `pressureInletOutletVelocity` | `fixedValue` (gauge, kinematic) | `inletOutlet` | `calculated` |
//! | outlet | `far_field` | `freestreamVelocity` | `totalPressure` | `inletOutlet` | `calculated` |
//! | wall / background | — | `noSlip` | `zeroGradient` | `kqRWallFunction` / `epsilonWallFunction` / `omegaWallFunction` | `nutUSpaldingWallFunction` |
//! | slip | — | `slip` | `slip` | `slip` | `slip` |
//! | symmetry | — | `symmetry` | `symmetry` | `symmetry` | `symmetry` |
//! | any | *no BC* | `zeroGradient` + warn | `zeroGradient` + warn | `zeroGradient` + warn | `calculated` |
//!
//! ¹ `mass_flow_inlet` is compressible-only in v1 (M0-07 rejects it for
//! incompressible analyses; the `flowRateInletVelocity` variant is task
//! M5-17). The dict writer assumes validated input but stays defensive: it
//! skips the patch BC with a [`tracing::warn!`]. The inlet turbulence
//! quantities for that path fall back to `CfdPlan::reference.velocity`.
//!
//! Inlet turbulence (v1): plain `fixedValue` of the computed k/ε/ω from
//! [`crate::turbulence::inlet_turbulence_checked`] — simpler and predictable
//! than `turbulentIntensityKineticEnergyInlet` /
//! `turbulentMixingLengthFrequencyInlet` (advanced inlet profiles are out of
//! scope, M5-17+).
//!
//! The constraint types (`symmetry`, `slip`) follow the blockMesh/snappyHexMesh
//! patch *types* (contracts §13): an OpenFOAM `symmetry` constraint patch must
//! carry a `symmetry`/`slip`-style entry in the field files, so the patch kind
//! wins over whatever BC happens to reference it.
//!
//! # Initial fields
//!
//! `U`, `p`, `nut` and `alphat` are initialised `uniform 0` (v1 policy; a
//! potentialFoam pre-initialisation is a v2 nicety).
//!
//! DEVIATION from the task's "internalField uniform zeros" for the turbulence
//! scalars: `k`, `epsilon` and `omega` are initialised to the computed *inlet*
//! values instead of zero. Reason: the turbulence `correctNut()` call at
//! solver start-up divides by these fields (e.g. ν_t = a₁·k/max(a₁·ω, β*·√S₂)
//! for kOmegaSST), and an all-zero initial state makes it a 0/0 → NaN crash
//! (documented repeatedly on the OpenFOAM forums: "there is an error in
//! initial and boundary condition for omega … use value 162.5 instead 0").
//! The motorBike tutorial convention is exactly this: `internalField uniform
//! $turbulentOmega` from `0/include/initialConditions`, i.e. the inlet values.
//! The wall-function `value` entries mirror the internal field, as the
//! tutorials do with `value $internalField`.
//!
//! # Wall-function names (ESI/OpenCFD v2312 — verified)
//!
//! Chosen from the v2312 ESI `tutorials/incompressible/simpleFoam/motorBike/0/`
//! set (the kOmegaSST reference case used by M5-05/M5-07), cross-checked
//! against the ESI documentation (doc.openfoam.com v2312/v2306 boundary
//! condition reference; this environment has no OpenFOAM installation to
//! grep locally):
//!
//! * `nut` walls → **`nutUSpaldingWallFunction`** — the Spalding-law wall
//!   function computed from `U`, giving a continuous ν_t profile valid for
//!   *all* y⁺ (low- and high-Reynolds); chosen deliberately for that
//!   robustness (the doc.openfoam.com entry: "Using Spalding's law gives a
//!   continuous nut profile to the wall"; the motorBike tutorial uses it on
//!   every wall patch).
//! * `k` walls → **`kqRWallFunction`** (motorBike `0/k`).
//! * `omega` walls → **`omegaWallFunction`** (motorBike `0/omega`).
//! * `epsilon` walls → **`epsilonWallFunction`** (the standard v2312 k–ε
//!   tutorial wall function; kqR is k-omega-family specific).
//!
//! `nutUSpaldingWallFunction`, `kqRWallFunction`, `omegaWallFunction` and
//! `epsilonWallFunction` are all registered in the v2312 ESI source tree
//! (`src/MomentumTransportModels`/`src/TurbulenceModels` wall-function
//! registries) — see also the resolved-name notes in [`crate::turbulence`]
//! and [`crate::properties`] (M5-07).

use fema_core::case::{BcSpec, Case, TurbulenceModel};
use fema_core::{Vec3, norm};

use crate::error::CfdError;
use crate::foam_dict::{FoamDict, FoamValue};
use crate::plan::{CfdPlan, PatchKind, PatchPlan};
use crate::turbulence::{InletTurbulence, inlet_turbulence_checked};

/// Builds the `0/` field-file bodies for the incompressible solvers of
/// `plan` (contracts §13, task M5-09).
///
/// Returns `(relative case path, dictionary body)` pairs in write order
/// (`0/U`, `0/p`, the turbulence scalars of `plan.turbulence`, `0/nut`,
/// `0/alphat`); the case writer (M5-14) wraps each body with
/// [`foam_file_checked`](crate::foam_dict::foam_file_checked) under the
/// returned path. The BC-to-patch mapping follows [`PatchPlan::bc`]; the
/// patch kinds decide the constraint entries (`symmetry`/`slip`) and the
/// wall functions (see the module docs).
///
/// # Errors
///
/// When `plan.compressible` is set, dispatches to
/// [`crate::compressible::compressible_field_files_0`], which returns
/// [`CfdError::InvalidPlan`] for unusable compressible plan quantities
/// (`reference.p_ref`, `fluid.gamma`, `reference.length`) and
/// [`CfdError::InvalidCase`] for unusable BC values (including the required
/// inlet temperature [K]).
///
/// For incompressible plans: [`CfdError::InvalidPlan`] when the fluid density
/// cannot drive the kinematic pressure conversion; [`CfdError::InvalidCase`]
/// when `case` has no `[cfd]` section or a user-supplied BC value (velocity,
/// pressure) is not finite.
/// Patches without a usable BC are *not* errors: they get a documented
/// fallback entry and a [`tracing::warn!`] (the dict writer assumes
/// M0-07-validated input but stays defensive).
pub fn field_files_0(plan: &CfdPlan, case: &Case) -> Result<Vec<(String, FoamDict)>, CfdError> {
    if case.cfd.is_none() {
        return Err(CfdError::InvalidCase(
            "the case has no [cfd] section to write field files for".to_owned(),
        ));
    }
    if plan.compressible {
        return crate::compressible::compressible_field_files_0(plan, case);
    }
    let rho = plan.fluid.rho;
    if !(rho.is_finite() && rho > 0.0) {
        return Err(CfdError::InvalidPlan(format!(
            "fluid.rho = {rho} is not finite and positive; the kinematic pressure \
             conversion p/ρ needs a usable density"
        )));
    }

    let turbulence = inlet_turbulence_for(plan);

    let mut files = vec![
        ("0/U".to_owned(), u_field(plan)?),
        ("0/p".to_owned(), p_field(plan, rho)?),
    ];
    files.extend(turbulence_scalar_files(plan, &turbulence)?);
    files.push(("0/nut".to_owned(), nut_field(plan)?));
    files.push(("0/alphat".to_owned(), alphat_field(plan)?));
    Ok(files)
}

/// Builds the turbulence scalar field files (`0/k` plus `0/epsilon` or
/// `0/omega`) of `plan` from the computed `turbulence` inlet quantities
/// (shared by the incompressible and compressible `0/` generators; laminar
/// flow gets no turbulence scalar files).
pub(crate) fn turbulence_scalar_files(
    plan: &CfdPlan,
    turbulence: &InletTurbulence,
) -> Result<Vec<(String, FoamDict)>, CfdError> {
    let mut files = Vec::new();
    match plan.turbulence {
        TurbulenceModel::Laminar => {}
        TurbulenceModel::KEpsilon | TurbulenceModel::RealizableKE => {
            files.push((
                "0/k".to_owned(),
                turbulence_scalar_field(plan, "kqRWallFunction", "[0 2 -2 0 0 0 0]", turbulence.k)?,
            ));
            files.push((
                "0/epsilon".to_owned(),
                turbulence_scalar_field(
                    plan,
                    "epsilonWallFunction",
                    "[0 2 -3 0 0 0 0]",
                    turbulence.epsilon,
                )?,
            ));
        }
        TurbulenceModel::KOmegaSst => {
            files.push((
                "0/k".to_owned(),
                turbulence_scalar_field(plan, "kqRWallFunction", "[0 2 -2 0 0 0 0]", turbulence.k)?,
            ));
            files.push((
                "0/omega".to_owned(),
                turbulence_scalar_field(
                    plan,
                    "omegaWallFunction",
                    "[0 0 -1 0 0 0 0]",
                    turbulence.omega,
                )?,
            ));
        }
    }
    Ok(files)
}

// ---------------------------------------------------------------------------
// Field-file bodies
// ---------------------------------------------------------------------------

/// `U` field body: internalField `uniform (0 0 0)` (v1 zeros) and the
/// per-patch entries of the module-doc table.
fn u_field(plan: &CfdPlan) -> Result<FoamDict, CfdError> {
    with_boundary(
        plan,
        "[0 1 -1 0 0 0 0]",
        FoamValue::Raw("uniform (0 0 0)".to_owned()),
        &|patch| u_patch_entry(patch),
    )
}

/// `p` field body: kinematic pressure (p/ρ, see the module docs),
/// internalField `uniform 0`.
fn p_field(plan: &CfdPlan, rho: f64) -> Result<FoamDict, CfdError> {
    with_boundary(
        plan,
        "[0 2 -2 0 0 0 0]",
        FoamValue::Raw("uniform 0".to_owned()),
        &|patch| p_patch_entry(patch, rho),
    )
}

/// One turbulence scalar field body (`k`, `epsilon` or `omega`).
///
/// `wall_type` is the v2312 wall function of the model family, `dimensions`
/// the field dimensions and `internal` the initial value — all computed by
/// [`field_files_0`]. The internal field and every `value`/`inletValue`
/// entry carry `internal` (the tutorial `value $internalField` convention;
/// see the module docs for why not zero).
fn turbulence_scalar_field(
    plan: &CfdPlan,
    wall_type: &'static str,
    dimensions: &'static str,
    internal: f64,
) -> Result<FoamDict, CfdError> {
    let uniform = uniform_scalar(internal, "turbulence field initial value")?;
    with_boundary(
        plan,
        dimensions,
        FoamValue::Raw(format!("uniform {internal}")),
        &|patch| turbulence_patch_entry(patch, wall_type, &uniform),
    )
}

/// `nut` field body: internalField `uniform 0` (the turbulence model
/// recomputes ν_t), wall-function walls, `calculated` flow-through patches
/// (motorBike idiom).
pub(crate) fn nut_field(plan: &CfdPlan) -> Result<FoamDict, CfdError> {
    with_boundary(
        plan,
        "[0 2 -1 0 0 0 0]",
        FoamValue::Raw("uniform 0".to_owned()),
        &|patch| Ok(nut_patch_entry(patch)),
    )
}

/// `alphat` field body: the isothermal incompressible placeholder (uniform 0,
/// `zeroGradient` everywhere; the thermal ν_t/Pr coupling is v2).
fn alphat_field(plan: &CfdPlan) -> Result<FoamDict, CfdError> {
    with_boundary(
        plan,
        "[0 2 -1 0 0 0 0]",
        FoamValue::Raw("uniform 0".to_owned()),
        &|_| Ok(typed_entry("zeroGradient")),
    )
}

/// Builds a field body with the `dimensions`/`internalField` entries and one
/// boundaryField entry per [`CfdPlan::patches`] entry, in patch order.
pub(crate) fn with_boundary(
    plan: &CfdPlan,
    dimensions: &'static str,
    internal_field: FoamValue,
    patch_entry: &dyn Fn(&PatchPlan) -> Result<FoamDict, CfdError>,
) -> Result<FoamDict, CfdError> {
    let mut field = FoamDict::new();
    field.set("dimensions", FoamValue::Raw(dimensions.to_owned()));
    field.set("internalField", internal_field);
    let mut boundary = FoamDict::new();
    for patch in &plan.patches {
        let entry = patch_entry(patch)?;
        boundary.set(&patch.name, entry);
    }
    field.set("boundaryField", boundary);
    Ok(field)
}

// ---------------------------------------------------------------------------
// Per-patch entries
// ---------------------------------------------------------------------------

/// The `U` boundary entry of one patch.
fn u_patch_entry(patch: &PatchPlan) -> Result<FoamDict, CfdError> {
    match patch.kind {
        PatchKind::Symmetry => Ok(typed_entry("symmetry")),
        PatchKind::Slip => Ok(typed_entry("slip")),
        // `background` is declared a wall by blockMesh and removed by
        // snappyHexMesh; the entry keeps the file complete either way.
        PatchKind::Wall | PatchKind::Background => Ok(typed_entry("noSlip")),
        PatchKind::Inlet => match &patch.bc {
            Some(BcSpec::VelocityInlet { velocity, .. }) => {
                let uniform = uniform_vector(*velocity, &inlet_context(patch, "inlet velocity"))?;
                Ok(typed_value_entry("fixedValue", &uniform))
            }
            Some(BcSpec::FarField { velocity, .. }) => freestream_velocity_entry(patch, velocity),
            Some(bc) => {
                warn_unexpected_bc(patch, "0/U", bc);
                Ok(typed_entry("zeroGradient"))
            }
            None => {
                warn_missing_bc(patch, "0/U");
                Ok(typed_entry("zeroGradient"))
            }
        },
        PatchKind::Outlet => match &patch.bc {
            Some(BcSpec::PressureOutlet { .. }) => Ok(typed_value_entry(
                "pressureInletOutletVelocity",
                &FoamValue::Raw("uniform (0 0 0)".to_owned()),
            )),
            Some(BcSpec::FarField { velocity, .. }) => freestream_velocity_entry(patch, velocity),
            Some(bc) => {
                warn_unexpected_bc(patch, "0/U", bc);
                Ok(typed_entry("zeroGradient"))
            }
            None => {
                warn_missing_bc(patch, "0/U");
                Ok(typed_entry("zeroGradient"))
            }
        },
        // A far-field group patch: free-stream velocity (a plain
        // `velocity_inlet` on it means the same thing, so both are accepted).
        PatchKind::FarField => match &patch.bc {
            Some(BcSpec::FarField { velocity, .. })
            | Some(BcSpec::VelocityInlet { velocity, .. }) => {
                freestream_velocity_entry(patch, velocity)
            }
            Some(bc) => {
                warn_unexpected_bc(patch, "0/U", bc);
                Ok(typed_entry("zeroGradient"))
            }
            None => {
                warn_missing_bc(patch, "0/U");
                Ok(typed_entry("zeroGradient"))
            }
        },
    }
}

/// `type freestreamVelocity; freestreamValue <uniform>;` with the
/// freestream velocity of `velocity` (validated).
fn freestream_velocity_entry(patch: &PatchPlan, velocity: &Vec3) -> Result<FoamDict, CfdError> {
    let uniform = uniform_vector(*velocity, &inlet_context(patch, "freestream velocity"))?;
    Ok(freestream_entry(&uniform))
}

/// The `p` boundary entry of one patch (kinematic pressure, module docs).
fn p_patch_entry(patch: &PatchPlan, rho: f64) -> Result<FoamDict, CfdError> {
    match patch.kind {
        PatchKind::Symmetry => Ok(typed_entry("symmetry")),
        PatchKind::Slip => Ok(typed_entry("slip")),
        PatchKind::Wall | PatchKind::Background => Ok(typed_entry("zeroGradient")),
        PatchKind::Inlet => match &patch.bc {
            // A velocity inlet lets the pressure float.
            Some(BcSpec::VelocityInlet { .. }) | Some(BcSpec::MassFlowInlet { .. }) => {
                Ok(typed_entry("zeroGradient"))
            }
            Some(BcSpec::FarField { pressure, .. }) => total_pressure_entry(patch, *pressure, rho),
            Some(bc) => {
                warn_unexpected_bc(patch, "0/p", bc);
                Ok(typed_entry("zeroGradient"))
            }
            None => {
                warn_missing_bc(patch, "0/p");
                Ok(typed_entry("zeroGradient"))
            }
        },
        PatchKind::Outlet => match &patch.bc {
            // Gauge static pressure in Pa → kinematic p/ρ (module docs).
            Some(BcSpec::PressureOutlet { pressure, .. }) => {
                let what = inlet_context(patch, "gauge static pressure");
                let kinematic = kinematic_pressure(*pressure, rho, &what)?;
                let uniform = FoamValue::Raw(format!("uniform {kinematic}"));
                Ok(typed_value_entry("fixedValue", &uniform))
            }
            Some(BcSpec::FarField { pressure, .. }) => total_pressure_entry(patch, *pressure, rho),
            Some(bc) => {
                warn_unexpected_bc(patch, "0/p", bc);
                Ok(typed_entry("zeroGradient"))
            }
            None => {
                warn_missing_bc(patch, "0/p");
                Ok(typed_entry("zeroGradient"))
            }
        },
        // A far-field group patch: total pressure with the kinematic p₀.
        PatchKind::FarField => match &patch.bc {
            Some(BcSpec::FarField { pressure, .. }) => total_pressure_entry(patch, *pressure, rho),
            Some(bc) => {
                warn_unexpected_bc(patch, "0/p", bc);
                Ok(typed_entry("zeroGradient"))
            }
            None => {
                warn_missing_bc(patch, "0/p");
                Ok(typed_entry("zeroGradient"))
            }
        },
    }
}

/// `type totalPressure; p0 <uniform>;` with the kinematic far-field pressure
/// p₀ = p/ρ (validated).
fn total_pressure_entry(patch: &PatchPlan, pressure: f64, rho: f64) -> Result<FoamDict, CfdError> {
    let what = inlet_context(patch, "far-field static pressure");
    let p0 = kinematic_pressure(pressure, rho, &what)?;
    let mut entry = typed_entry("totalPressure");
    entry.set("p0", FoamValue::Raw(format!("uniform {p0}")));
    Ok(entry)
}

/// The boundary entry of one patch of a turbulence scalar field (`k`,
/// `epsilon` or `omega`).
///
/// `uniform` is the pre-rendered `uniform <value>` string shared by the
/// internal field, the wall-function values and the `inletOutlet` entries
/// (the tutorial `value $internalField` convention).
fn turbulence_patch_entry(
    patch: &PatchPlan,
    wall_type: &str,
    uniform: &FoamValue,
) -> Result<FoamDict, CfdError> {
    match patch.kind {
        PatchKind::Symmetry => Ok(typed_entry("symmetry")),
        PatchKind::Slip => Ok(typed_entry("slip")),
        PatchKind::Wall | PatchKind::Background => Ok(typed_value_entry(wall_type, uniform)),
        PatchKind::Inlet => match &patch.bc {
            Some(BcSpec::VelocityInlet { .. })
            | Some(BcSpec::MassFlowInlet { .. })
            | Some(BcSpec::FarField { .. }) => Ok(typed_value_entry("fixedValue", uniform)),
            Some(bc) => {
                warn_unexpected_bc(patch, "turbulence field", bc);
                Ok(typed_entry("zeroGradient"))
            }
            None => {
                warn_missing_bc(patch, "turbulence field");
                Ok(typed_entry("zeroGradient"))
            }
        },
        PatchKind::Outlet => match &patch.bc {
            Some(BcSpec::PressureOutlet { .. }) | Some(BcSpec::FarField { .. }) => {
                Ok(inlet_outlet_entry(uniform))
            }
            Some(bc) => {
                warn_unexpected_bc(patch, "turbulence field", bc);
                Ok(typed_entry("zeroGradient"))
            }
            None => {
                warn_missing_bc(patch, "turbulence field");
                Ok(typed_entry("zeroGradient"))
            }
        },
        // A far-field group patch: free-stream turbulence.
        PatchKind::FarField => Ok(typed_value_entry("fixedValue", uniform)),
    }
}

/// The `nut` boundary entry of one patch.
fn nut_patch_entry(patch: &PatchPlan) -> FoamDict {
    match patch.kind {
        PatchKind::Symmetry => typed_entry("symmetry"),
        PatchKind::Slip => typed_entry("slip"),
        // Spalding's law: continuous ν_t wall function valid for all y⁺
        // (see the module docs for the verification trail).
        PatchKind::Wall | PatchKind::Background => typed_value_entry(
            "nutUSpaldingWallFunction",
            &FoamValue::Raw("uniform 0".to_owned()),
        ),
        // Flow-through patches: ν_t comes from the turbulence model
        // (motorBike `0/nut` idiom).
        PatchKind::Inlet | PatchKind::Outlet | PatchKind::FarField => {
            typed_value_entry("calculated", &FoamValue::Raw("uniform 0".to_owned()))
        }
    }
}

/// `type freestreamVelocity; freestreamValue <uniform>;`
fn freestream_entry(uniform: &FoamValue) -> FoamDict {
    let mut entry = typed_entry("freestreamVelocity");
    entry.set("freestreamValue", uniform.clone());
    entry
}

/// `type inletOutlet; inletValue <uniform>; value <uniform>;`
fn inlet_outlet_entry(uniform: &FoamValue) -> FoamDict {
    let mut entry = typed_entry("inletOutlet");
    entry.set("inletValue", uniform.clone());
    entry.set("value", uniform.clone());
    entry
}

/// `type <ty>;` (constraint-style entry, no value).
pub(crate) fn typed_entry(boundary_type: &str) -> FoamDict {
    let mut entry = FoamDict::new();
    entry.set("type", boundary_type);
    entry
}

/// `type <ty>; value <uniform>;`
pub(crate) fn typed_value_entry(boundary_type: &str, uniform: &FoamValue) -> FoamDict {
    let mut entry = typed_entry(boundary_type);
    entry.set("value", uniform.clone());
    entry
}

// ---------------------------------------------------------------------------
// Value helpers
// ---------------------------------------------------------------------------

/// `uniform <v>` for a scalar, rejected when `value` is not finite (a `Raw`
/// value bypasses dictionary validation, so the finiteness check happens
/// here).
pub(crate) fn uniform_scalar(value: f64, what: &str) -> Result<FoamValue, CfdError> {
    if !value.is_finite() {
        return Err(CfdError::InvalidCase(format!(
            "{what}: value {value} is not finite"
        )));
    }
    Ok(FoamValue::Raw(format!("uniform {value}")))
}

/// `uniform (x y z)` for a velocity vector, rejected when any component is
/// not finite.
pub(crate) fn uniform_vector(vector: Vec3, what: &str) -> Result<FoamValue, CfdError> {
    for (axis, component) in vector.iter().enumerate() {
        if !component.is_finite() {
            return Err(CfdError::InvalidCase(format!(
                "{what}: component {axis} = {component} is not finite"
            )));
        }
    }
    Ok(FoamValue::Raw(format!(
        "uniform ({} {} {})",
        vector[0], vector[1], vector[2]
    )))
}

/// Kinematic pressure p/ρ [m²/s²] from a gauge static pressure [Pa] and the
/// fluid density [kg/m³] (the documented conversion; `rho` is validated by
/// [`field_files_0`]).
fn kinematic_pressure(pressure: f64, rho: f64, what: &str) -> Result<f64, CfdError> {
    if !pressure.is_finite() {
        return Err(CfdError::InvalidCase(format!(
            "{what}: {pressure} Pa is not finite"
        )));
    }
    Ok(pressure / rho)
}

/// Error context for a user-supplied BC value: `bc '<type>' on patch
/// '<name>': <what>`.
pub(crate) fn inlet_context(patch: &PatchPlan, what: &str) -> String {
    let bc_type = patch.bc.as_ref().map_or("unknown", |bc| bc.type_name());
    format!("bc '{bc_type}' on patch '{}': {what}", patch.name)
}

// ---------------------------------------------------------------------------
// Inlet turbulence (M5-08)
// ---------------------------------------------------------------------------

/// The inlet turbulence quantities of the plan (spec §8.4, M5-08 formulas).
///
/// Walks the patches for the (validated: exactly one) inlet BC and applies
/// [`inlet_turbulence_checked`] with the case values
/// (`turbulence_intensity`, `length_scale`) — the M5-08 defaults cover absent
/// values. `far_field` has no turbulence fields in the schema, so it gets the
/// defaults. A `mass_flow_inlet` (compressible-only in v1, defensive path)
/// falls back to `CfdPlan::reference.velocity`. When no usable inlet BC is
/// found at all, the quantities are zero and a warning is emitted.
pub(crate) fn inlet_turbulence_for(plan: &CfdPlan) -> InletTurbulence {
    for patch in &plan.patches {
        let Some(bc) = &patch.bc else {
            continue;
        };
        let (u_ref, intensity, length) = match bc {
            BcSpec::VelocityInlet {
                velocity,
                turbulence_intensity,
                length_scale,
                ..
            } => (norm(*velocity), *turbulence_intensity, *length_scale),
            BcSpec::FarField { velocity, .. } => (norm(*velocity), None, None),
            BcSpec::MassFlowInlet {
                turbulence_intensity,
                length_scale,
                ..
            } => {
                tracing::warn!(
                    patch = patch.name,
                    "mass_flow_inlet is compressible-only in v1 (task M5-17); using the \
                     reference velocity for the inlet turbulence quantities"
                );
                (
                    plan.reference.velocity,
                    *turbulence_intensity,
                    *length_scale,
                )
            }
            _ => continue,
        };
        return inlet_turbulence_checked(
            u_ref,
            intensity,
            length,
            plan.reference.length,
            plan.fluid.nu,
        )
        .0;
    }
    tracing::warn!(
        "no velocity inlet BC resolves to any patch of the CFD plan; the inlet \
         turbulence quantities are zero"
    );
    inlet_turbulence_checked(0.0, None, None, plan.reference.length, plan.fluid.nu).0
}

// ---------------------------------------------------------------------------
// Defensive-fallback warnings
// ---------------------------------------------------------------------------

/// Warns that no `[bc]` entry resolves to the patch (defensive fallback).
pub(crate) fn warn_missing_bc(patch: &PatchPlan, field: &str) {
    tracing::warn!(
        patch = patch.name,
        "{field}: no [bc] entry resolves to patch '{}'; emitting zeroGradient",
        patch.name
    );
}

/// Warns that the BC resolving to the patch cannot drive it (defensive
/// fallback).
pub(crate) fn warn_unexpected_bc(patch: &PatchPlan, field: &str, bc: &BcSpec) {
    tracing::warn!(
        patch = patch.name,
        "{field}: BC '{}' cannot drive a {:?} patch; emitting zeroGradient",
        bc.type_name(),
        patch.kind
    );
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::foam_dict::foam_file_checked;
    use crate::plan::{PatchPlan, ResolvedReference};
    use crate::properties::FluidProperties;
    use approx::assert_relative_eq;
    use fema_core::{Aabb, case::TurbulenceModel};

    /// Air-like resolved fluid (same as the snappy/block_mesh fixtures).
    fn air() -> FluidProperties {
        FluidProperties {
            name: "air".to_owned(),
            rho: 1.2,
            nu: 1.516e-5,
            mu: 1.8e-5,
            cp: 1005.0,
            gamma: 1.4,
            r_specific: 287.0,
            pr: 0.71,
        }
    }

    /// Neutral resolved reference quantities.
    fn reference() -> ResolvedReference {
        ResolvedReference {
            area: 1.0,
            length: 1.0,
            velocity: 10.0,
            center: [0.5, 0.5, 0.5],
            drag_dir: [1.0, 0.0, 0.0],
            lift_dir: [0.0, 0.0, 1.0],
            pitch_axis: [0.0, 1.0, 0.0],
            rho: 1.2,
            p_ref: 101_325.0,
        }
    }

    /// External fixture case: air, kOmegaSST, steady incompressible, with a
    /// velocity_inlet (10 m/s, I = 5 %, ℓ = 0.1 m), a zero-gauge pressure
    /// outlet, a `body` wall and a `spoiler` symmetry group.
    fn fixture_case() -> Case {
        Case::from_toml_str(
            r#"
[case]
name = "m5_09"
analysis = "cfd.incompressible.steady"

[geometry]
file = "part.step"

[cfd]
type = "external"
fluid = "air"
turbulence = "kOmegaSST"

[cfd.domain]
upstream = 1.0
downstream = 2.0
lateral = 1.0

[cfd.mesh]
background_size = 0.1
surface_level = [2, 3]

[[bc]]
type = "velocity_inlet"
velocity = [10.0, 0.0, 0.0]
turbulence_intensity = 0.05
length_scale = 0.1

[[bc]]
type = "pressure_outlet"
pressure = 0.0

[[bc]]
type = "wall"
group = "body"

[[bc]]
type = "symmetry"
group = "spoiler"
"#,
        )
        .expect("the test case TOML must parse")
    }

    /// External plan around [`fixture_case`]: unit-cube part (AABB [0,1]³,
    /// flow +x); patches per contracts §13 with the BCs linked (M5-14 wires
    /// `PatchPlan::bc`).
    fn external_plan() -> CfdPlan {
        let case = fixture_case();
        let bc = |index: usize| case.bcs[index].clone();
        CfdPlan {
            solver: "simpleFoam",
            compressible: false,
            transient: false,
            flow_direction: [1.0, 0.0, 0.0],
            domain: Aabb {
                min: [-1.0, -0.5, -0.5],
                max: [3.0, 1.5, 1.5],
            },
            cells: [8, 4, 4],
            patches: vec![
                PatchPlan {
                    name: "inlet".to_owned(),
                    kind: PatchKind::Inlet,
                    faces: Vec::new(),
                    bc: Some(bc(0)),
                },
                PatchPlan {
                    name: "outlet".to_owned(),
                    kind: PatchKind::Outlet,
                    faces: Vec::new(),
                    bc: Some(bc(1)),
                },
                PatchPlan {
                    name: "sides".to_owned(),
                    kind: PatchKind::Symmetry,
                    faces: Vec::new(),
                    bc: None,
                },
                PatchPlan {
                    name: "body".to_owned(),
                    kind: PatchKind::Wall,
                    faces: vec![1, 2],
                    bc: Some(bc(2)),
                },
                PatchPlan {
                    name: "spoiler".to_owned(),
                    kind: PatchKind::Symmetry,
                    faces: vec![3],
                    bc: Some(bc(3)),
                },
                PatchPlan {
                    name: "part".to_owned(),
                    kind: PatchKind::Wall,
                    faces: vec![7],
                    bc: None,
                },
            ],
            fluid: air(),
            turbulence: TurbulenceModel::KOmegaSst,
            location_in_mesh: [2.5, 1.25, 1.25],
            reference: reference(),
            processes: 1,
        }
    }

    /// Internal plan: part-enclosing box with the removable `background`
    /// patch, a grouped inlet and the leftover `walls` patch.
    fn internal_plan() -> CfdPlan {
        let case = fixture_case();
        CfdPlan {
            flow_direction: [0.0, 0.0, 0.0],
            domain: Aabb {
                min: [0.0, 0.0, 0.0],
                max: [2.0, 1.0, 1.0],
            },
            cells: [4, 2, 2],
            patches: vec![
                PatchPlan {
                    name: "background".to_owned(),
                    kind: PatchKind::Background,
                    faces: Vec::new(),
                    bc: None,
                },
                PatchPlan {
                    name: "inlet_face".to_owned(),
                    kind: PatchKind::Inlet,
                    faces: vec![6],
                    bc: Some(case.bcs[0].clone()),
                },
                PatchPlan {
                    name: "walls".to_owned(),
                    kind: PatchKind::Wall,
                    faces: vec![5],
                    bc: None,
                },
            ],
            location_in_mesh: [1.0, 0.5, 0.5],
            ..external_plan()
        }
    }

    /// The files of the external fixture plan (the standard fixture).
    fn external_files() -> Vec<(String, FoamDict)> {
        let case = fixture_case();
        let plan = external_plan();
        field_files_0(&plan, &case).expect("the fixture plan generates field files")
    }

    /// The dictionary behind a key (test helper).
    fn sub<'a>(dict: &'a FoamDict, key: &str) -> &'a FoamDict {
        match dict.entries.iter().find(|(name, _)| name == key) {
            Some((_, FoamValue::Dict(dict))) => dict,
            other => panic!("{key} must be a sub-dictionary, got {other:?}"),
        }
    }

    /// The value behind a dictionary entry (test helper).
    fn value<'a>(dict: &'a FoamDict, key: &str) -> &'a FoamValue {
        dict.entries
            .iter()
            .find(|(name, _)| name == key)
            .map(|(_, value)| value)
            .unwrap_or_else(|| panic!("{key} is missing"))
    }

    /// The word behind an entry (test helper).
    fn word(dict: &FoamDict, key: &str) -> String {
        match value(dict, key) {
            FoamValue::Word(word) => word.clone(),
            other => panic!("{key} must be a word, got {other:?}"),
        }
    }

    /// The raw value behind an entry (test helper).
    fn raw(dict: &FoamDict, key: &str) -> String {
        match value(dict, key) {
            FoamValue::Raw(raw) => raw.clone(),
            other => panic!("{key} must be raw, got {other:?}"),
        }
    }

    /// The `boundaryField` sub-dictionary of a field body (test helper).
    fn boundary(field: &FoamDict) -> &FoamDict {
        sub(field, "boundaryField")
    }

    /// The scalar of a `uniform <v>` value (test helper).
    fn uniform_scalar_value(value: &FoamValue) -> f64 {
        let text = match value {
            FoamValue::Raw(text) | FoamValue::Word(text) => text.as_str(),
            FoamValue::Num(number) => return *number,
            other => panic!("expected a uniform scalar, got {other:?}"),
        };
        let number = text
            .strip_prefix("uniform")
            .unwrap_or_else(|| panic!("expected a uniform value, got {text:?}"))
            .trim();
        number
            .parse()
            .unwrap_or_else(|_| panic!("expected a number, got {number:?}"))
    }

    /// The vector of a `uniform (x y z)` value (test helper).
    fn uniform_vector_value(value: &FoamValue) -> Vec3 {
        let text = match value {
            FoamValue::Raw(text) | FoamValue::Word(text) => text.as_str(),
            other => panic!("expected a uniform vector, got {other:?}"),
        };
        let inner = text
            .strip_prefix("uniform")
            .unwrap_or_else(|| panic!("expected a uniform value, got {text:?}"))
            .trim()
            .trim_start_matches('(')
            .trim_end_matches(')');
        let components: Vec<f64> = inner
            .split_whitespace()
            .map(|component| {
                component
                    .parse()
                    .unwrap_or_else(|_| panic!("expected a number, got {component:?}"))
            })
            .collect();
        [components[0], components[1], components[2]]
    }

    /// M5-08 reference values for the fixture inlet (U = 10, I = 0.05,
    /// ℓ = 0.1, ν = 1.516e-5): k = 0.375, ω ≈ 11.1803, ε ≈ 0.3773.
    const FIXTURE_K: f64 = 0.375;

    fn fixture_omega() -> f64 {
        FIXTURE_K.sqrt() / (crate::turbulence::C_MU.powf(0.25) * 0.1)
    }

    fn fixture_epsilon() -> f64 {
        crate::turbulence::C_MU.powf(0.75) * FIXTURE_K.powf(1.5) / 0.1
    }

    // --- file set -----------------------------------------------------------

    /// kOmegaSST: exactly `0/U`, `0/p`, `0/k`, `0/omega`, `0/nut`, `0/alphat`.
    #[test]
    fn external_komega_sst_field_file_set() {
        let files = external_files();
        let paths = files
            .iter()
            .map(|(path, _)| path.as_str())
            .collect::<Vec<_>>();
        assert_eq!(paths, ["0/U", "0/p", "0/k", "0/omega", "0/nut", "0/alphat"]);
    }

    /// Every file body must render into a valid OpenFOAM dictionary (the
    /// same validation the case writer applies).
    #[test]
    fn field_files_are_valid_openfoam_dictionaries() {
        for (path, body) in external_files() {
            let object = path.rsplit('/').next().unwrap_or_default();
            let class = match path.as_str() {
                "0/U" => "volVectorField",
                _ => "volScalarField",
            };
            foam_file_checked(class, object, Some("0"), &body)
                .unwrap_or_else(|error| panic!("{path}: {error}"));
        }
    }

    // --- U ------------------------------------------------------------------

    /// The exact U patch entries of the external kOmegaSST fixture.
    #[test]
    fn external_komega_sst_u_entries() {
        let files = external_files();
        let u = &files.iter().find(|(path, _)| path == "0/U").unwrap().1;

        assert_eq!(raw(u, "dimensions"), "[0 1 -1 0 0 0 0]");
        assert_eq!(raw(u, "internalField"), "uniform (0 0 0)");

        let boundary = boundary(u);
        let inlet = sub(boundary, "inlet");
        assert_eq!(word(inlet, "type"), "fixedValue");
        assert_eq!(
            uniform_vector_value(value(inlet, "value")),
            [10.0, 0.0, 0.0]
        );

        let outlet = sub(boundary, "outlet");
        assert_eq!(word(outlet, "type"), "pressureInletOutletVelocity");
        assert_eq!(
            uniform_vector_value(value(outlet, "value")),
            [0.0, 0.0, 0.0]
        );

        // The `sides` blockMesh patch and the symmetry group patch are
        // constraint patches, matching the blockMesh/snappy patch types.
        assert_eq!(word(sub(boundary, "sides"), "type"), "symmetry");
        assert_eq!(word(sub(boundary, "spoiler"), "type"), "symmetry");

        // Wall kind (with and without a `wall` BC) → noSlip.
        assert_eq!(word(sub(boundary, "body"), "type"), "noSlip");
        assert_eq!(word(sub(boundary, "part"), "type"), "noSlip");
    }

    /// Full-file snapshot of the fixture `0/U`.
    #[test]
    fn external_komega_sst_u_file_snapshot() {
        let files = external_files();
        let (path, u) = files.iter().find(|(path, _)| path == "0/U").unwrap();
        let file = foam_file_checked("volVectorField", "U", Some("0"), u)
            .expect("the fixture 0/U must be valid");
        assert_eq!(path, "0/U");
        insta::assert_snapshot!(file);
    }

    /// Internal flow: the removable `background` patch and the leftover
    /// `walls` patch behave like walls, the grouped inlet is a fixedValue.
    #[test]
    fn internal_flow_u_entries() {
        let case = fixture_case();
        let plan = internal_plan();
        let files = field_files_0(&plan, &case).expect("the internal plan generates files");
        let u = &files.iter().find(|(path, _)| path == "0/U").unwrap().1;
        let boundary = boundary(u);

        assert_eq!(word(sub(boundary, "background"), "type"), "noSlip");
        assert_eq!(word(sub(boundary, "walls"), "type"), "noSlip");
        let inlet = sub(boundary, "inlet_face");
        assert_eq!(word(inlet, "type"), "fixedValue");
        assert_eq!(
            uniform_vector_value(value(inlet, "value")),
            [10.0, 0.0, 0.0]
        );
    }

    // --- p ------------------------------------------------------------------

    /// The exact p patch entries: inlet zeroGradient, outlet fixedValue
    /// (kinematic), walls zeroGradient, constraint patches.
    #[test]
    fn external_komega_sst_p_entries() {
        let files = external_files();
        let p = &files.iter().find(|(path, _)| path == "0/p").unwrap().1;

        // Kinematic pressure dimensions.
        assert_eq!(raw(p, "dimensions"), "[0 2 -2 0 0 0 0]");
        assert_eq!(raw(p, "internalField"), "uniform 0");

        let boundary = boundary(p);
        assert_eq!(word(sub(boundary, "inlet"), "type"), "zeroGradient");
        let outlet = sub(boundary, "outlet");
        assert_eq!(word(outlet, "type"), "fixedValue");
        assert_relative_eq!(
            uniform_scalar_value(value(outlet, "value")),
            0.0 / 1.2,
            epsilon = 1e-12
        );
        assert_eq!(word(sub(boundary, "body"), "type"), "zeroGradient");
        assert_eq!(word(sub(boundary, "part"), "type"), "zeroGradient");
        assert_eq!(word(sub(boundary, "sides"), "type"), "symmetry");
        assert_eq!(word(sub(boundary, "spoiler"), "type"), "symmetry");
    }

    /// Kinematic conversion (the acceptance criterion): pressure = 100 Pa,
    /// ρ = 1.2 kg/m³ → the p file carries 100/1.2 ≈ 83.333 m²/s².
    #[test]
    fn kinematic_pressure_conversion() {
        let case = fixture_case();
        let mut plan = external_plan();
        for patch in &mut plan.patches {
            if patch.kind == PatchKind::Outlet {
                patch.bc = Some(BcSpec::PressureOutlet {
                    group: None,
                    pressure: 100.0,
                });
            }
        }
        let files = field_files_0(&plan, &case).expect("the plan generates files");
        let p = &files.iter().find(|(path, _)| path == "0/p").unwrap().1;

        let outlet = sub(boundary(p), "outlet");
        assert_eq!(word(outlet, "type"), "fixedValue");
        let kinematic = uniform_scalar_value(value(outlet, "value"));
        // 100 Pa / 1.2 kg/m³ = 83.333… m²/s² (exact division tolerance).
        assert_relative_eq!(kinematic, 100.0 / 1.2, epsilon = 1e-12);
        assert_relative_eq!(kinematic, 83.3333, max_relative = 1e-4);
    }

    /// A non-finite outlet pressure is rejected with case-path context.
    #[test]
    fn non_finite_pressure_is_rejected() {
        let case = fixture_case();
        let mut plan = external_plan();
        for patch in &mut plan.patches {
            if patch.kind == PatchKind::Outlet {
                patch.bc = Some(BcSpec::PressureOutlet {
                    group: None,
                    pressure: f64::NAN,
                });
            }
        }
        let error = field_files_0(&plan, &case).expect_err("NaN pressure must be rejected");
        assert!(
            matches!(error, CfdError::InvalidCase(ref message)
                if message.contains("pressure_outlet") && message.contains("outlet")),
            "unexpected error: {error}"
        );
    }

    // --- k / omega ----------------------------------------------------------

    /// The exact k and omega patch entries of the external kOmegaSST fixture.
    #[test]
    fn external_komega_sst_k_and_omega_entries() {
        let files = external_files();
        let k = &files.iter().find(|(path, _)| path == "0/k").unwrap().1;
        let omega = &files.iter().find(|(path, _)| path == "0/omega").unwrap().1;

        // M5-08 inlet values as the initial field (module docs: not zero).
        assert_relative_eq!(
            uniform_scalar_value(value(k, "internalField")),
            FIXTURE_K,
            epsilon = 1e-12
        );
        assert_relative_eq!(
            uniform_scalar_value(value(omega, "internalField")),
            fixture_omega(),
            epsilon = 1e-9
        );

        let k_boundary = boundary(k);
        let k_inlet = sub(k_boundary, "inlet");
        assert_eq!(word(k_inlet, "type"), "fixedValue");
        assert_relative_eq!(
            uniform_scalar_value(value(k_inlet, "value")),
            FIXTURE_K,
            epsilon = 1e-12
        );

        // Outlet: inletOutlet with the internal field as the inflow value.
        let k_outlet = sub(k_boundary, "outlet");
        assert_eq!(word(k_outlet, "type"), "inletOutlet");
        assert_relative_eq!(
            uniform_scalar_value(value(k_outlet, "inletValue")),
            FIXTURE_K,
            epsilon = 1e-12
        );

        // Walls: kqRWallFunction / omegaWallFunction (v2312 motorBike).
        assert_eq!(word(sub(k_boundary, "body"), "type"), "kqRWallFunction");
        assert_eq!(word(sub(k_boundary, "part"), "type"), "kqRWallFunction");
        assert_eq!(
            word(sub(boundary(omega), "body"), "type"),
            "omegaWallFunction"
        );
        assert_eq!(
            word(sub(boundary(omega), "part"), "type"),
            "omegaWallFunction"
        );

        // Constraint patches.
        assert_eq!(word(sub(k_boundary, "sides"), "type"), "symmetry");
        assert_eq!(word(sub(k_boundary, "spoiler"), "type"), "symmetry");
    }

    // --- nut / alphat -------------------------------------------------------

    /// nut: Spalding wall function on walls, `calculated` on flow-through
    /// patches; alphat: the inert zero placeholder.
    #[test]
    fn external_komega_sst_nut_and_alphat_entries() {
        let files = external_files();
        let nut = &files.iter().find(|(path, _)| path == "0/nut").unwrap().1;
        let alphat = &files.iter().find(|(path, _)| path == "0/alphat").unwrap().1;

        assert_eq!(raw(nut, "dimensions"), "[0 2 -1 0 0 0 0]");
        assert_eq!(raw(nut, "internalField"), "uniform 0");
        let nut_boundary = boundary(nut);
        assert_eq!(
            word(sub(nut_boundary, "body"), "type"),
            "nutUSpaldingWallFunction"
        );
        assert_eq!(
            word(sub(nut_boundary, "part"), "type"),
            "nutUSpaldingWallFunction"
        );
        assert_eq!(word(sub(nut_boundary, "inlet"), "type"), "calculated");
        assert_eq!(word(sub(nut_boundary, "outlet"), "type"), "calculated");
        assert_eq!(word(sub(nut_boundary, "sides"), "type"), "symmetry");

        // alphat placeholder: uniform 0, zeroGradient on every patch.
        assert_eq!(raw(alphat, "dimensions"), "[0 2 -1 0 0 0 0]");
        assert_eq!(raw(alphat, "internalField"), "uniform 0");
        for (name, _) in &boundary(alphat).entries {
            let entry = sub(boundary(alphat), name);
            assert_eq!(word(entry, "type"), "zeroGradient", "patch {name}");
        }
    }

    // --- laminar ------------------------------------------------------------

    /// Laminar: no k/epsilon/omega files at all; nut and alphat remain.
    #[test]
    fn laminar_has_no_turbulence_field_files() {
        let case = fixture_case();
        let mut plan = external_plan();
        plan.turbulence = TurbulenceModel::Laminar;
        let files = field_files_0(&plan, &case).expect("the laminar plan generates files");
        let paths = files
            .iter()
            .map(|(path, _)| path.as_str())
            .collect::<Vec<_>>();
        assert_eq!(paths, ["0/U", "0/p", "0/nut", "0/alphat"]);
        assert!(!paths.iter().any(|path| path.contains('k')), "{paths:?}");
    }

    // --- kEpsilon -----------------------------------------------------------

    /// The kEpsilon family writes `0/k` + `0/epsilon` with the
    /// `epsilonWallFunction` walls.
    #[test]
    fn kepsilon_writes_k_and_epsilon() {
        let case = fixture_case();
        let mut plan = external_plan();
        plan.turbulence = TurbulenceModel::KEpsilon;
        let files = field_files_0(&plan, &case).expect("the kEpsilon plan generates files");
        let paths = files
            .iter()
            .map(|(path, _)| path.as_str())
            .collect::<Vec<_>>();
        assert_eq!(
            paths,
            ["0/U", "0/p", "0/k", "0/epsilon", "0/nut", "0/alphat"]
        );

        let epsilon = &files
            .iter()
            .find(|(path, _)| path == "0/epsilon")
            .unwrap()
            .1;
        let epsilon_boundary = boundary(epsilon);
        assert_eq!(
            word(sub(epsilon_boundary, "body"), "type"),
            "epsilonWallFunction"
        );
        let epsilon_inlet = sub(epsilon_boundary, "inlet");
        assert_eq!(word(epsilon_inlet, "type"), "fixedValue");
        assert_relative_eq!(
            uniform_scalar_value(value(epsilon_inlet, "value")),
            fixture_epsilon(),
            epsilon = 1e-9
        );
    }

    // --- defensive fallbacks -------------------------------------------------

    /// A patch without a BC gets `zeroGradient` (with a warning) instead of
    /// failing.
    #[test]
    fn missing_bc_patch_falls_back_to_zero_gradient() {
        let case = fixture_case();
        let mut plan = external_plan();
        for patch in &mut plan.patches {
            if patch.name == "inlet" {
                patch.bc = None;
            }
        }
        let files = field_files_0(&plan, &case).expect("the plan still generates files");

        let u = &files.iter().find(|(path, _)| path == "0/U").unwrap().1;
        assert_eq!(word(sub(boundary(u), "inlet"), "type"), "zeroGradient");

        let k = &files.iter().find(|(path, _)| path == "0/k").unwrap().1;
        assert_eq!(word(sub(boundary(k), "inlet"), "type"), "zeroGradient");
    }

    /// A compressible-only `mass_flow_inlet` BC (defensive path) yields
    /// zeroGradient on U and M5-08 turbulence values from the reference
    /// velocity.
    #[test]
    fn mass_flow_inlet_falls_back_for_incompressible() {
        let case = fixture_case();
        let mut plan = external_plan();
        for patch in &mut plan.patches {
            if patch.kind == PatchKind::Inlet {
                patch.bc = Some(BcSpec::MassFlowInlet {
                    group: "inlet".to_owned(),
                    mass_flow: 1.0,
                    temperature: None,
                    turbulence_intensity: Some(0.05),
                    length_scale: Some(0.1),
                });
            }
        }
        let files = field_files_0(&plan, &case).expect("the plan still generates files");

        let u = &files.iter().find(|(path, _)| path == "0/U").unwrap().1;
        assert_eq!(word(sub(boundary(u), "inlet"), "type"), "zeroGradient");

        // The reference velocity (10 m/s) drives the turbulence values.
        let k = &files.iter().find(|(path, _)| path == "0/k").unwrap().1;
        let k_inlet = sub(boundary(k), "inlet");
        assert_eq!(word(k_inlet, "type"), "fixedValue");
        assert_relative_eq!(
            uniform_scalar_value(value(k_inlet, "value")),
            FIXTURE_K,
            epsilon = 1e-12
        );
    }

    /// A BC type that cannot drive its patch (defensive path) falls back to
    /// zeroGradient with a warning.
    #[test]
    fn unexpected_bc_falls_back_to_zero_gradient() {
        let case = fixture_case();
        let mut plan = external_plan();
        for patch in &mut plan.patches {
            if patch.kind == PatchKind::Outlet {
                patch.bc = Some(BcSpec::VelocityInlet {
                    group: None,
                    velocity: [10.0, 0.0, 0.0],
                    temperature: None,
                    turbulence_intensity: None,
                    length_scale: None,
                });
            }
        }
        let files = field_files_0(&plan, &case).expect("the plan still generates files");
        let u = &files.iter().find(|(path, _)| path == "0/U").unwrap().1;
        assert_eq!(word(sub(boundary(u), "outlet"), "type"), "zeroGradient");
    }

    // --- far field (defensive for incompressible) ----------------------------

    /// A far-field inlet: `freestreamVelocity` on U, `totalPressure` with the
    /// kinematic p₀ on p, `fixedValue` turbulence.
    #[test]
    fn far_field_entries() {
        let case = fixture_case();
        let mut plan = external_plan();
        let far_field = BcSpec::FarField {
            group: None,
            velocity: [10.0, 0.0, 0.0],
            pressure: 1000.0,
            temperature: 293.15,
        };
        for patch in &mut plan.patches {
            if patch.kind == PatchKind::Inlet {
                patch.bc = Some(far_field.clone());
            }
        }
        let files = field_files_0(&plan, &case).expect("the plan generates files");

        let u = &files.iter().find(|(path, _)| path == "0/U").unwrap().1;
        let u_inlet = sub(boundary(u), "inlet");
        assert_eq!(word(u_inlet, "type"), "freestreamVelocity");
        assert_eq!(
            uniform_vector_value(value(u_inlet, "freestreamValue")),
            [10.0, 0.0, 0.0]
        );

        let p = &files.iter().find(|(path, _)| path == "0/p").unwrap().1;
        let p_inlet = sub(boundary(p), "inlet");
        assert_eq!(word(p_inlet, "type"), "totalPressure");
        assert_relative_eq!(
            uniform_scalar_value(value(p_inlet, "p0")),
            1000.0 / 1.2,
            epsilon = 1e-12
        );

        let k = &files.iter().find(|(path, _)| path == "0/k").unwrap().1;
        assert_eq!(word(sub(boundary(k), "inlet"), "type"), "fixedValue");
    }

    // --- plan / case validation ----------------------------------------------

    /// A compressible plan dispatches to the compressible field set (M5-17):
    /// the incompressible fixture inlet has no temperature, so the T field
    /// rejects it with a clear error instead of the old InvalidPlan stub.
    #[test]
    fn compressible_plan_dispatches_to_the_compressible_field_set() {
        let case = fixture_case();
        let mut plan = external_plan();
        plan.compressible = true;
        let error = field_files_0(&plan, &case).expect_err("inlet lacks temperature");
        assert!(
            matches!(error, CfdError::InvalidCase(ref message) if message.contains("temperature")),
            "unexpected error: {error}"
        );
    }

    /// A case without a `[cfd]` section is rejected.
    #[test]
    fn case_without_cfd_section_is_rejected() {
        let case = Case::from_toml_str(
            r#"
[case]
name = "structural"
analysis = "structural.static"

[geometry]
file = "part.step"
"#,
        )
        .expect("the test case TOML must parse");
        let plan = external_plan();
        let error = field_files_0(&plan, &case).expect_err("must be rejected");
        assert!(
            matches!(error, CfdError::InvalidCase(ref message) if message.contains("[cfd]")),
            "unexpected error: {error}"
        );
    }

    /// A non-finite inlet velocity is rejected with patch context.
    #[test]
    fn non_finite_velocity_is_rejected() {
        let case = fixture_case();
        let mut plan = external_plan();
        for patch in &mut plan.patches {
            if patch.kind == PatchKind::Inlet {
                patch.bc = Some(BcSpec::VelocityInlet {
                    group: None,
                    velocity: [10.0, f64::NAN, 0.0],
                    temperature: None,
                    turbulence_intensity: None,
                    length_scale: None,
                });
            }
        }
        let error = field_files_0(&plan, &case).expect_err("NaN velocity must be rejected");
        assert!(
            matches!(error, CfdError::InvalidCase(ref message)
                if message.contains("velocity_inlet") && message.contains("inlet")),
            "unexpected error: {error}"
        );
    }

    /// A non-positive fluid density cannot drive the kinematic conversion.
    #[test]
    fn invalid_density_is_rejected() {
        let case = fixture_case();
        let mut plan = external_plan();
        plan.fluid.rho = 0.0;
        let error = field_files_0(&plan, &case).expect_err("must be rejected");
        assert!(
            matches!(error, CfdError::InvalidPlan(ref message) if message.contains("fluid.rho")),
            "unexpected error: {error}"
        );
    }
}
