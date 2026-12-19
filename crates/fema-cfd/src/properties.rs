//! Fluid properties & `constant/` dictionaries — task M5-07.
//!
//! BOOTSTRAP NOTE (task M5-04): the *resolved* [`FluidProperties`] record of
//! contracts §13 is defined here (exactly the module the M5-07 task text
//! assigns it to) so that M5-04 can consume it from
//! [`crate::plan::CfdPlan`] before M5-07 lands. M5-07 adds
//! `resolve_fluid(&Case) -> Result<FluidProperties, CfdError>` on top; do not
//! re-define the struct elsewhere.
//!
//! This is a DIFFERENT type from the case-file override
//! `fema_core::case::cfd::FluidProperties` (contracts §5): that one is the
//! `[cfd.fluid_properties]` INPUT to `resolve_fluid`, this one is the OUTPUT.
//!
//! # Resolved OpenFOAM ESI/OpenCFD v2312 dictionary names (verified)
//!
//! The task text assumed the OpenFOAM *Foundation* (openfoam.org v10+)
//! naming (`physicalProperties`, `momentumTransport`). Decision D10 targets
//! **ESI/OpenCFD (openfoam.com) v2312+**, and the verified v2312 source (the
//! OpenCFD mirror at gitlab.com/openfoam/core/openfoam, tag
//! `OpenFOAM-v2312`; v2312/openfoam.com banners) reads:
//!
//! | regime | transport / thermo dictionary | turbulence dictionary |
//! |---|---|---|
//! | incompressible | `constant/transportProperties` | `constant/turbulenceProperties` |
//! | compressible | `constant/thermophysicalProperties` | `constant/turbulenceProperties` |
//!
//! Verified against the v2312 tutorials
//! `tutorials/incompressible/simpleFoam/motorBike/constant/…` and
//! `tutorials/compressible/rhoSimpleFoam/aerofoilNACA0012/constant/…`, and
//! against the model registry in `src/TurbulenceModels/incompressible/
//! turbulentTransportModels/turbulentTransportModels.C` — see
//! [`crate::turbulence`] for the resolved RAS model names (the realizable
//! k–ε model is **`realizableKE`**).
//!
//! # Fluid presets
//!
//! * `air` — incompressible: ν = 1.516e-5 m²/s, ρ = 1.2 kg/m³ (20 °C);
//!   compressible: γ = 1.4, R_specific = 287.058 J/(kg·K) (⇒ `molWeight`
//!   = R_universal/R_specific ≈ 28.96 g/mol), cp = γ·R/(γ−1) ≈ 1004.7
//!   J/(kg·K), Pr = 0.71, with μ from the Sutherland law (As = 1.458e-6,
//!   Ts = 110.4 K; μ(293 K) ≈ 1.8e-5 Pa·s — the task's μ value).
//! * `water` — incompressible: ν = 1.0e-6 m²/s, ρ = 998 kg/m³;
//!   compressible: ρ = 998 kg/m³ (reference), μ = ρ·ν = 9.98e-4 Pa·s,
//!   Pr = 7.0, cp = 4182 J/(kg·K), γ = 1.4, R_specific = 461.5 J/(kg·K)
//!   (molar mass 18.02 g/mol). Liquid water is of course not a perfect
//!   gas; the compressible water preset exists for completeness (it
//!   models low-Mach behaviour only).
//! * `custom` — inline `[cfd.fluid_properties]` (schema §5: `density`,
//!   `kinematic_viscosity`, `specific_heat`, `prandtl`, `molar_mass`).
//!   Required for `fluid = "custom"`; overrides the preset otherwise.
//!   A compressible custom fluid additionally requires `specific_heat`
//!   and `molar_mass` (R_specific = [`R_UNIVERSAL`]/molar_mass); γ
//!   defaults to [`DEFAULT_GAMMA`] and Pr to [`DEFAULT_PRANDTL`] (γ is
//!   not a schema field; both are inert for the generated dictionaries).
//!
//! In all cases μ = ρ·ν for the resolved record; the dynamic viscosity
//! written to a compressible dictionary is that μ (except for `air`,
//! whose viscosity comes from the Sutherland law).

use fema_core::case::{AnalysisKind, Case};

use crate::error::CfdError;
use crate::foam_dict::FoamDict;
use crate::plan::CfdPlan;
use crate::turbulence::turbulence_properties_dict;

/// Universal (molar) gas constant R = 8314.462618 J/(kmol·K) (CODATA 2018);
/// converts between the case-file `molar_mass` [kg/kmol] and the resolved
/// `r_specific` [J/(kg·K)], and between R_specific and the dictionary
/// `molWeight` [g/mol].
pub const R_UNIVERSAL: f64 = 8_314.462_618;

/// Default specific heat ratio γ [-] for custom compressible fluids (the
/// case schema has no γ field; inert for the generated dictionaries).
pub const DEFAULT_GAMMA: f64 = 1.4;

/// Default Prandtl number [-] for a custom fluid without
/// `[cfd.fluid_properties] prandtl`.
pub const DEFAULT_PRANDTL: f64 = 0.71;

/// Sutherland law coefficient As [kg/(m·s·√K)] for air
/// (μ(T) = As·√T/(1 + Ts/T)); μ(293.15 K) ≈ 1.82e-5 Pa·s.
pub const AIR_SUTHERLAND_AS: f64 = 1.458e-6;

/// Sutherland reference temperature Ts [K] for air.
pub const AIR_SUTHERLAND_TS: f64 = 110.4;

/// The fluid preset names accepted by `[cfd] fluid` (suggestion candidates).
const PRESET_NAMES: [&str; 3] = ["air", "water", "custom"];

/// Case-insensitive Jaro–Winkler threshold for "did you mean …" suggestions,
/// as in `fema-core`'s group/material suggestions.
const SUGGESTION_THRESHOLD: f64 = 0.8;

/// Resolved fluid physical properties (contracts §13).
///
/// Built by `resolve_fluid` (M5-07) from the `[cfd]` fluid preset
/// (`"air"`/`"water"`/`"custom"`) and any case-file overrides; every value is
/// SI. Incompressible runs leave the compressible-only fields inert.
#[derive(Debug, Clone, PartialEq)]
pub struct FluidProperties {
    /// Fluid preset name (`"air"`, `"water"`, or the custom name).
    pub name: String,
    /// Density [kg/m³] (incompressible; reference density for compressible).
    pub rho: f64,
    /// Kinematic viscosity [m²/s].
    pub nu: f64,
    /// Dynamic viscosity [Pa·s] (= ρ·ν).
    pub mu: f64,
    /// Specific heat at constant pressure [J/(kg·K)] (compressible).
    pub cp: f64,
    /// Ratio of specific heats [-] (compressible; inert for incompressible).
    pub gamma: f64,
    /// Specific gas constant [J/(kg·K)] (compressible; inert otherwise).
    pub r_specific: f64,
    /// Prandtl number [-].
    pub pr: f64,
}

/// A built-in fluid preset (SI values).
struct Preset {
    rho: f64,
    nu: f64,
    cp: f64,
    gamma: f64,
    r_specific: f64,
    pr: f64,
}

/// `air` at 20 °C (task M5-07 / spec §8.1). cp = γ·R/(γ−1) ≈ 1004.703
/// J/(kg·K); μ is produced by the Sutherland law, not by the preset.
const AIR: Preset = Preset {
    rho: 1.2,
    nu: 1.516e-5,
    cp: 1.4 * 287.058 / 0.4,
    gamma: 1.4,
    r_specific: 287.058,
    pr: 0.71,
};

/// `water` at 20 °C (task M5-07). The compressible values (cp = 4182,
/// R_specific = 461.5, Pr = 7.0, μ = ρ·ν) are for the (low-Mach)
/// `perfectGas` compressible case; see the module docs.
const WATER: Preset = Preset {
    rho: 998.0,
    nu: 1.0e-6,
    cp: 4182.0,
    gamma: 1.4,
    r_specific: 461.5,
    pr: 7.0,
};

/// The known fluid preset for a (lower-cased) case fluid name.
fn preset(name: &str) -> Option<&'static Preset> {
    match name {
        "air" => Some(&AIR),
        "water" => Some(&WATER),
        _ => None,
    }
}

/// Resolves the fluid of a case into [`FluidProperties`] (contracts §13,
/// task M5-07).
///
/// The preset (`"air"`, `"water"`) provides the base properties; an inline
/// `[cfd.fluid_properties]` table overrides it (`density` and
/// `kinematic_viscosity` always; `specific_heat`, `prandtl` and
/// `molar_mass` when present, with `r_specific = R_UNIVERSAL/molar_mass`).
/// For `fluid = "custom"` the inline table is required; a compressible
/// analysis (`cfd.compressible.*`) additionally requires `specific_heat`
/// and `molar_mass` there. The dynamic viscosity is always `ρ·ν`.
///
/// # Errors
///
/// [`CfdError::UnknownFluid`] for a fluid name that is neither a preset nor
/// `"custom"` (with a Jaro–Winkler "did you mean …" suggestion),
/// [`CfdError::InvalidCase`] for a missing or invalid
/// `[cfd.fluid_properties]` value (the message names the offending
/// case-file path such as `cfd.fluid_properties.density`).
pub fn resolve_fluid(case: &Case) -> Result<FluidProperties, CfdError> {
    let Some(spec) = case.cfd.as_ref() else {
        return Err(CfdError::InvalidCase(
            "the case has no [cfd] section to resolve a fluid from".to_owned(),
        ));
    };
    let compressible = matches!(
        case.case.analysis,
        AnalysisKind::CfdCompressibleSteady | AnalysisKind::CfdCompressibleTransient
    );

    let name = spec.fluid.trim();
    match preset(&name.to_ascii_lowercase()) {
        Some(preset) => from_preset(name, preset, spec.fluid_properties.as_ref()),
        None if name.eq_ignore_ascii_case("custom") => {
            from_custom(spec.fluid_properties.as_ref(), compressible)
        }
        None => Err(CfdError::UnknownFluid {
            name: name.to_owned(),
            suggestion: suggest(name, &PRESET_NAMES),
        }),
    }
}

/// Builds the resolved fluid from a preset plus any `[cfd.fluid_properties]`
/// overrides.
fn from_preset(
    name: &str,
    preset: &Preset,
    over: Option<&fema_core::case::FluidProperties>,
) -> Result<FluidProperties, CfdError> {
    let mut fluid = FluidProperties {
        name: name.to_owned(),
        rho: preset.rho,
        nu: preset.nu,
        mu: preset.rho * preset.nu,
        cp: preset.cp,
        gamma: preset.gamma,
        r_specific: preset.r_specific,
        pr: preset.pr,
    };
    if let Some(over) = over {
        fluid.rho = checked(over.density, "cfd.fluid_properties.density")?;
        fluid.nu = checked(
            over.kinematic_viscosity,
            "cfd.fluid_properties.kinematic_viscosity",
        )?;
        fluid.mu = fluid.rho * fluid.nu;
        if let Some(cp) = over.specific_heat {
            fluid.cp = checked(cp, "cfd.fluid_properties.specific_heat")?;
        }
        if let Some(pr) = over.prandtl {
            fluid.pr = checked(pr, "cfd.fluid_properties.prandtl")?;
        }
        if let Some(molar_mass) = over.molar_mass {
            fluid.r_specific =
                R_UNIVERSAL / checked(molar_mass, "cfd.fluid_properties.molar_mass")?;
        }
    }
    Ok(fluid)
}

/// Builds the resolved fluid from the inline `[cfd.fluid_properties]` table
/// (`fluid = "custom"`).
fn from_custom(
    over: Option<&fema_core::case::FluidProperties>,
    compressible: bool,
) -> Result<FluidProperties, CfdError> {
    let Some(over) = over else {
        return Err(CfdError::InvalidCase(
            "fluid = \"custom\" requires an inline [cfd.fluid_properties] table \
             (density and kinematic_viscosity are mandatory)"
                .to_owned(),
        ));
    };
    let rho = checked(over.density, "cfd.fluid_properties.density")?;
    let nu = checked(
        over.kinematic_viscosity,
        "cfd.fluid_properties.kinematic_viscosity",
    )?;
    let cp = match over.specific_heat {
        Some(cp) => checked(cp, "cfd.fluid_properties.specific_heat")?,
        None if compressible => {
            return Err(CfdError::InvalidCase(
                "fluid = \"custom\" for a compressible analysis requires \
                 cfd.fluid_properties.specific_heat [J/(kg·K)]"
                    .to_owned(),
            ));
        }
        None => 0.0,
    };
    let r_specific = match over.molar_mass {
        Some(molar_mass) => R_UNIVERSAL / checked(molar_mass, "cfd.fluid_properties.molar_mass")?,
        None if compressible => {
            return Err(CfdError::InvalidCase(
                "fluid = \"custom\" for a compressible analysis requires \
                 cfd.fluid_properties.molar_mass [kg/kmol] (perfectGas needs \
                 a molWeight)"
                    .to_owned(),
            ));
        }
        None => 0.0,
    };
    let pr = match over.prandtl {
        Some(pr) => checked(pr, "cfd.fluid_properties.prandtl")?,
        None => DEFAULT_PRANDTL,
    };
    Ok(FluidProperties {
        name: "custom".to_owned(),
        rho,
        nu,
        mu: rho * nu,
        cp,
        gamma: DEFAULT_GAMMA,
        r_specific,
        pr,
    })
}

/// Rejects a non-positive/non-finite case-file value, naming its path.
fn checked(value: f64, path: &'static str) -> Result<f64, CfdError> {
    if value.is_finite() && value > 0.0 {
        Ok(value)
    } else {
        Err(CfdError::InvalidCase(format!(
            "{path}: value {value} must be finite and positive"
        )))
    }
}

/// Case-insensitive Jaro–Winkler similarity of two strings (standard
/// definition; the Winkler boost applies above a Jaro similarity of 0.7 and
/// the common-prefix length is capped at 4).
fn jaro_winkler(a: &str, b: &str) -> f64 {
    let a: Vec<char> = a.chars().collect();
    let b: Vec<char> = b.chars().collect();
    let jaro = jaro(&a, &b);
    if jaro < 0.7 {
        return jaro;
    }
    let prefix = a
        .iter()
        .zip(b.iter())
        .take(4)
        .take_while(|(x, y)| x == y)
        .count();
    jaro + 0.1 * prefix as f64 * (1.0 - jaro)
}

/// Jaro similarity of two character sequences.
fn jaro(a: &[char], b: &[char]) -> f64 {
    if a.is_empty() && b.is_empty() {
        return 1.0;
    }
    if a.is_empty() || b.is_empty() {
        return 0.0;
    }
    if a == b {
        return 1.0;
    }
    let window = (a.len().max(b.len()) / 2).saturating_sub(1);
    let mut a_matched = vec![false; a.len()];
    let mut b_matched = vec![false; b.len()];
    let mut matches = 0;
    for (i, ca) in a.iter().enumerate() {
        let lo = i.saturating_sub(window);
        let hi = (i + window + 1).min(b.len());
        for j in lo..hi {
            if !b_matched[j] && b[j] == *ca {
                a_matched[i] = true;
                b_matched[j] = true;
                matches += 1;
                break;
            }
        }
    }
    if matches == 0 {
        return 0.0;
    }
    let mut transpositions = 0;
    let mut k = 0;
    for (i, matched) in a_matched.iter().enumerate() {
        if !matched {
            continue;
        }
        while !b_matched[k] {
            k += 1;
        }
        if a[i] != b[k] {
            transpositions += 1;
        }
        k += 1;
    }
    let m = matches as f64;
    (m / a.len() as f64 + m / b.len() as f64 + (m - transpositions as f64 / 2.0) / m) / 3.0
}

/// Best "did you mean" candidate by case-insensitive Jaro–Winkler similarity
/// above [`SUGGESTION_THRESHOLD`] (ties go to the first candidate) — the
/// same rule as `fema-core`'s group/material suggestions, re-implemented
/// locally (`strsim` is not a `fema-cfd` dependency).
fn suggest(name: &str, candidates: &[&str]) -> Option<String> {
    let lowered = name.to_ascii_lowercase();
    let mut best: Option<(f64, &str)> = None;
    for candidate in candidates {
        let score = jaro_winkler(&lowered, candidate);
        if score > SUGGESTION_THRESHOLD && best.is_none_or(|(best_score, _)| score > best_score) {
            best = Some((score, candidate));
        }
    }
    best.map(|(_, candidate)| candidate.to_owned())
}

/// Dictionary `molWeight` [g/mol] from the specific gas constant
/// R_specific [J/(kg·K)]: [`R_UNIVERSAL`] / R_specific. A non-positive
/// R_specific yields an invalid number that dictionary validation rejects
/// at write time (the caller is expected to have resolved the fluid).
fn mol_weight(r_specific: f64) -> f64 {
    R_UNIVERSAL / r_specific
}

/// Builds the `constant/transportProperties` dictionary body (ESI/OpenCFD
/// v2312 *incompressible*; verified against the v2312 simpleFoam tutorials):
/// a Newtonian fluid with the kinematic viscosity ν [m²/s] and the density
/// ρ [kg/m³] of the resolved fluid.
fn transport_properties_dict(fluid: &FluidProperties) -> FoamDict {
    let mut dict = FoamDict::new();
    dict.set("transportModel", "Newtonian")
        .set("nu", fluid.nu)
        .set("rho", fluid.rho);
    dict
}

/// Builds the `constant/thermophysicalProperties` dictionary body (ESI/OpenCFD
/// v2312 *compressible*; verified against the v2312 rhoSimpleFoam/rhoPimpleFoam
/// tutorials): `hePsiThermo` with a `pureMixture` `perfectGas` of constant cp
/// (`hConst`, `sensibleEnthalpy`), and either the Sutherland viscosity law
/// (`air`) or constant μ and Pr (every other fluid).
fn thermophysical_properties_dict(fluid: &FluidProperties) -> FoamDict {
    let sutherland = fluid.name.eq_ignore_ascii_case("air");

    let mut dict = FoamDict::new();
    dict.sub("thermoType")
        .set("type", "hePsiThermo")
        .set("mixture", "pureMixture")
        .set("transport", if sutherland { "sutherland" } else { "const" })
        .set("thermo", "hConst")
        .set("equationOfState", "perfectGas")
        .set("specie", "specie")
        .set("energy", "sensibleEnthalpy");

    let mixture = dict.sub("mixture");
    mixture
        .sub("specie")
        .set("molWeight", mol_weight(fluid.r_specific));
    mixture
        .sub("thermodynamics")
        .set("Cp", fluid.cp)
        .set("Hf", 0.0);
    if sutherland {
        mixture
            .sub("transport")
            .set("As", AIR_SUTHERLAND_AS)
            .set("Ts", AIR_SUTHERLAND_TS);
    } else {
        mixture
            .sub("transport")
            .set("mu", fluid.mu)
            .set("Pr", fluid.pr);
    }
    dict
}

/// The `constant/` dictionaries of `plan` (contracts §13, task M5-07),
/// ESI/OpenCFD v2312 naming (see the module docs for the verification):
///
/// * incompressible: `constant/transportProperties` +
///   `constant/turbulenceProperties`;
/// * compressible: `constant/thermophysicalProperties` +
///   `constant/turbulenceProperties`.
///
/// Returns `(relative case path, dictionary body)` pairs in write order; the
/// case writer (M5-14) wraps each body with
/// [`foam_file_checked`](crate::foam_dict::foam_file_checked) under the
/// returned path. The plan's [`FluidProperties`] are assumed resolved
/// ([`resolve_fluid`]); a manually built plan with invalid values fails
/// dictionary validation at write time.
#[must_use]
pub fn constant_dicts(plan: &CfdPlan) -> Vec<(String, FoamDict)> {
    let mut dicts = Vec::with_capacity(2);
    if plan.compressible {
        dicts.push((
            "constant/thermophysicalProperties".to_owned(),
            thermophysical_properties_dict(&plan.fluid),
        ));
    } else {
        dicts.push((
            "constant/transportProperties".to_owned(),
            transport_properties_dict(&plan.fluid),
        ));
    }
    dicts.push((
        "constant/turbulenceProperties".to_owned(),
        turbulence_properties_dict(plan.turbulence),
    ));
    dicts
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::foam_dict::{FoamValue, foam_file_checked};
    use crate::plan::ResolvedReference;
    use approx::assert_relative_eq;
    use fema_core::{Aabb, case::TurbulenceModel};

    /// A minimal external-flow case with the given fluid settings.
    fn case(fluid: &str, analysis: &str, fluid_properties: &str) -> Case {
        Case::from_toml_str(&format!(
            r#"
[case]
name = "m5_07"
analysis = "{analysis}"

[geometry]
file = "part.step"

[cfd]
type = "external"
fluid = "{fluid}"

[cfd.domain]
upstream = 1.0
downstream = 2.0
lateral = 1.0

[cfd.mesh]
background_size = 0.1
surface_level = [2, 3]
{fluid_properties}
"#
        ))
        .expect("the test case TOML must parse")
    }

    /// A plan around a resolved fluid (patches are irrelevant here).
    fn plan(
        fluid: FluidProperties,
        compressible: bool,
        transient: bool,
        turbulence: TurbulenceModel,
    ) -> CfdPlan {
        CfdPlan {
            solver: match (compressible, transient) {
                (false, false) => "simpleFoam",
                (false, true) => "pimpleFoam",
                (true, false) => "rhoSimpleFoam",
                (true, true) => "rhoPimpleFoam",
            },
            compressible,
            transient,
            flow_direction: [1.0, 0.0, 0.0],
            domain: Aabb {
                min: [-1.0, -0.5, -0.5],
                max: [3.0, 1.5, 1.5],
            },
            cells: [8, 4, 4],
            patches: Vec::new(),
            fluid,
            turbulence,
            location_in_mesh: [2.5, 1.25, 1.25],
            reference: ResolvedReference {
                area: 1.0,
                length: 1.0,
                velocity: 10.0,
                center: [0.5, 0.5, 0.5],
                drag_dir: [1.0, 0.0, 0.0],
                lift_dir: [0.0, 0.0, 1.0],
                pitch_axis: [0.0, 1.0, 0.0],
                rho: 1.2,
                p_ref: 101_325.0,
            },
            processes: 1,
        }
    }

    /// The scalar value behind a dictionary entry (test helper).
    fn word(dict: &FoamDict, key: &str) -> String {
        match dict.entries.iter().find(|(name, _)| name == key) {
            Some((_, FoamValue::Word(word))) => word.clone(),
            other => panic!("{key} must be a word, got {other:?}"),
        }
    }

    /// The number behind a dictionary entry (test helper).
    fn number(dict: &FoamDict, key: &str) -> f64 {
        match dict.entries.iter().find(|(name, _)| name == key) {
            Some((_, FoamValue::Num(value))) => *value,
            other => panic!("{key} must be a number, got {other:?}"),
        }
    }

    /// The sub-dictionary behind a key (test helper).
    fn sub<'a>(dict: &'a FoamDict, key: &str) -> &'a FoamDict {
        match dict.entries.iter().find(|(name, _)| name == key) {
            Some((_, FoamValue::Dict(dict))) => dict,
            other => panic!("{key} must be a sub-dictionary, got {other:?}"),
        }
    }

    // --- presets & resolve_fluid -------------------------------------------

    #[test]
    fn air_incompressible_preset_values() {
        let case = case("air", "cfd.incompressible.steady", "");
        let fluid = resolve_fluid(&case).expect("air resolves");

        assert_eq!(fluid.name, "air");
        assert_relative_eq!(fluid.rho, 1.2, epsilon = 1e-12);
        assert_relative_eq!(fluid.nu, 1.516e-5, epsilon = 1e-12);
        assert_relative_eq!(fluid.mu, 1.2 * 1.516e-5, epsilon = 1e-15);
        assert_relative_eq!(fluid.cp, 1.4 * 287.058 / 0.4, epsilon = 1e-9);
        assert_relative_eq!(fluid.gamma, 1.4, epsilon = 1e-12);
        assert_relative_eq!(fluid.r_specific, 287.058, epsilon = 1e-12);
        assert_relative_eq!(fluid.pr, 0.71, epsilon = 1e-12);
    }

    #[test]
    fn water_incompressible_preset_values() {
        let case = case("water", "cfd.incompressible.transient", "");
        let fluid = resolve_fluid(&case).expect("water resolves");

        assert_eq!(fluid.name, "water");
        assert_relative_eq!(fluid.rho, 998.0, epsilon = 1e-12);
        assert_relative_eq!(fluid.nu, 1.0e-6, epsilon = 1e-12);
        assert_relative_eq!(fluid.mu, 9.98e-4, max_relative = 1e-12);
        assert_relative_eq!(fluid.pr, 7.0, epsilon = 1e-12);
    }

    #[test]
    fn air_compressible_uses_the_task_reference_values() {
        let case = case("air", "cfd.compressible.transient", "");
        let fluid = resolve_fluid(&case).expect("air resolves");

        assert_relative_eq!(fluid.rho, 1.2, epsilon = 1e-12);
        assert_relative_eq!(fluid.gamma, 1.4, epsilon = 1e-12);
        assert_relative_eq!(fluid.r_specific, 287.058, epsilon = 1e-12);
        // cp = γ·R/(γ−1) ≈ 1004.7 J/(kg·K)
        assert_relative_eq!(fluid.cp, 1004.703, max_relative = 1e-9);
        assert_relative_eq!(fluid.pr, 0.71, epsilon = 1e-12);
        // μ = ρ·ν ≈ 1.82e-5 Pa·s (the task's 1.8e-5 value at 20 °C).
        assert_relative_eq!(fluid.mu, 1.82e-5, max_relative = 1e-2);
    }

    #[test]
    fn preset_override_replaces_rho_and_nu() {
        let case = case(
            "air",
            "cfd.incompressible.steady",
            r#"
[cfd.fluid_properties]
density = 1.225
kinematic_viscosity = 1.46e-5
prandtl = 0.7
"#,
        );
        let fluid = resolve_fluid(&case).expect("overridden air resolves");

        assert_relative_eq!(fluid.rho, 1.225, epsilon = 1e-12);
        assert_relative_eq!(fluid.nu, 1.46e-5, epsilon = 1e-12);
        assert_relative_eq!(fluid.mu, 1.225 * 1.46e-5, epsilon = 1e-15);
        // cp stays at the preset value; the explicit prandtl wins.
        assert_relative_eq!(fluid.cp, 1.4 * 287.058 / 0.4, epsilon = 1e-9);
        assert_relative_eq!(fluid.pr, 0.7, epsilon = 1e-12);
        assert_relative_eq!(fluid.r_specific, 287.058, epsilon = 1e-12);
    }

    #[test]
    fn override_molar_mass_resolves_the_gas_constant() {
        let case = case(
            "air",
            "cfd.compressible.steady",
            r#"
[cfd.fluid_properties]
density = 1.2
kinematic_viscosity = 1.516e-5
molar_mass = 18.02
"#,
        );
        let fluid = resolve_fluid(&case).expect("overridden air resolves");
        assert_relative_eq!(fluid.r_specific, R_UNIVERSAL / 18.02, max_relative = 1e-12);
    }

    #[test]
    fn invalid_override_values_are_rejected_with_a_case_path() {
        for (props, path) in [
            ("density = 0.0\nkinematic_viscosity = 1.5e-5", "density"),
            (
                "density = 1.2\nkinematic_viscosity = -1.0e-5",
                "kinematic_viscosity",
            ),
        ] {
            let case = case(
                "air",
                "cfd.incompressible.steady",
                &format!("[cfd.fluid_properties]\n{props}"),
            );
            let error = resolve_fluid(&case).expect_err("must be rejected");
            assert!(
                matches!(error, CfdError::InvalidCase(ref message) if message.contains(path) && message.contains("cfd.fluid_properties")),
                "unexpected error: {error}"
            );
        }
    }

    #[test]
    fn custom_fluid_requires_fluid_properties() {
        let case = case("custom", "cfd.incompressible.steady", "");
        let error = resolve_fluid(&case).expect_err("must be rejected");
        assert!(
            matches!(error, CfdError::InvalidCase(ref message)
                if message.contains("custom") && message.contains("fluid_properties")),
            "unexpected error: {error}"
        );
    }

    #[test]
    fn custom_fluid_uses_the_inline_properties() {
        let case = case(
            "custom",
            "cfd.incompressible.steady",
            r#"
[cfd.fluid_properties]
density = 1050.0
kinematic_viscosity = 8.9e-7
"#,
        );
        let fluid = resolve_fluid(&case).expect("custom resolves");

        assert_eq!(fluid.name, "custom");
        assert_relative_eq!(fluid.rho, 1050.0, epsilon = 1e-12);
        assert_relative_eq!(fluid.nu, 8.9e-7, epsilon = 1e-12);
        assert_relative_eq!(fluid.mu, 1050.0 * 8.9e-7, max_relative = 1e-12);
        // Absent compressible-only fields: inert documented defaults.
        assert_relative_eq!(fluid.cp, 0.0, epsilon = 1e-12);
        assert_relative_eq!(fluid.gamma, DEFAULT_GAMMA, epsilon = 1e-12);
        assert_relative_eq!(fluid.r_specific, 0.0, epsilon = 1e-12);
        assert_relative_eq!(fluid.pr, DEFAULT_PRANDTL, epsilon = 1e-12);
    }

    #[test]
    fn compressible_custom_requires_specific_heat_and_molar_mass() {
        let base = case(
            "custom",
            "cfd.compressible.steady",
            r#"
[cfd.fluid_properties]
density = 1.2
kinematic_viscosity = 1.5e-5
"#,
        );
        let error = resolve_fluid(&base).expect_err("specific_heat is required");
        assert!(
            matches!(error, CfdError::InvalidCase(ref message)
                if message.contains("specific_heat")),
            "unexpected error: {error}"
        );

        let with_cp = case(
            "custom",
            "cfd.compressible.steady",
            r#"
[cfd.fluid_properties]
density = 1.2
kinematic_viscosity = 1.5e-5
specific_heat = 1005.0
"#,
        );
        let error = resolve_fluid(&with_cp).expect_err("molar_mass is required");
        assert!(
            matches!(error, CfdError::InvalidCase(ref message)
                if message.contains("molar_mass")),
            "unexpected error: {error}"
        );
    }

    #[test]
    fn compressible_custom_resolves_fully() {
        let case = case(
            "custom",
            "cfd.compressible.transient",
            r#"
[cfd.fluid_properties]
density = 2.0
kinematic_viscosity = 5.0e-6
specific_heat = 900.0
prandtl = 0.75
molar_mass = 44.01
"#,
        );
        let fluid = resolve_fluid(&case).expect("custom resolves");

        assert_relative_eq!(fluid.cp, 900.0, epsilon = 1e-12);
        assert_relative_eq!(fluid.pr, 0.75, epsilon = 1e-12);
        assert_relative_eq!(fluid.r_specific, R_UNIVERSAL / 44.01, max_relative = 1e-12);
        assert_relative_eq!(fluid.mu, 2.0 * 5.0e-6, max_relative = 1e-12);
    }

    #[test]
    fn unknown_fluid_gets_a_jaro_winkler_suggestion() {
        let error = resolve_fluid(&case("watter", "cfd.incompressible.steady", ""))
            .expect_err("must be rejected");
        match error {
            CfdError::UnknownFluid { name, suggestion } => {
                assert_eq!(name, "watter");
                assert_eq!(suggestion.as_deref(), Some("water"));
            }
            other => panic!("unexpected error: {other}"),
        }
        // The message carries the suggestion.
        let error = resolve_fluid(&case("watter", "cfd.incompressible.steady", ""))
            .expect_err("must be rejected");
        assert!(
            error.to_string().contains("did you mean 'water'?"),
            "unexpected error: {error}"
        );

        // "custm" suggests "custom"; a distant name gets no suggestion.
        let error = resolve_fluid(&case("custm", "cfd.incompressible.steady", ""))
            .expect_err("must be rejected");
        assert!(
            matches!(error, CfdError::UnknownFluid { ref suggestion, .. }
                if suggestion.as_deref() == Some("custom")),
            "unexpected error: {error}"
        );
        assert!(matches!(
            resolve_fluid(&case("zzzzzzzz", "cfd.incompressible.steady", "")),
            Err(CfdError::UnknownFluid {
                suggestion: None,
                ..
            })
        ));
    }

    #[test]
    fn resolve_fluid_needs_a_cfd_section() {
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
        assert!(matches!(
            resolve_fluid(&case),
            Err(CfdError::InvalidCase(_))
        ));
    }

    // --- constant_dicts ----------------------------------------------------

    /// The exact render of a dict body under its `constant/` path (test
    /// helper; validates the body through `foam_file_checked`).
    fn rendered(path: &str, dict: &FoamDict) -> String {
        let object = path.rsplit('/').next().unwrap_or_default();
        foam_file_checked("dictionary", object, Some("constant"), dict)
            .expect("the generated constant/ dictionary must be valid")
    }

    /// Air incompressible steady: `transportProperties` +
    /// `turbulenceProperties` (ESI/OpenCFD v2312 names), snapshot of both
    /// files.
    #[test]
    fn air_incompressible_steady_constant_dicts_snapshot() {
        let case = case("air", "cfd.incompressible.steady", "");
        let plan = plan(
            resolve_fluid(&case).expect("air resolves"),
            false,
            false,
            TurbulenceModel::KOmegaSst,
        );
        let dicts = constant_dicts(&plan);
        assert_eq!(
            dicts
                .iter()
                .map(|(path, _)| path.as_str())
                .collect::<Vec<_>>(),
            [
                "constant/transportProperties",
                "constant/turbulenceProperties"
            ]
        );

        insta::assert_snapshot!(
            "air_transport_properties",
            rendered(&dicts[0].0, &dicts[0].1)
        );
        insta::assert_snapshot!(
            "air_turbulence_properties",
            rendered(&dicts[1].0, &dicts[1].1)
        );
    }

    /// Water transient compressible: `thermophysicalProperties` (const
    /// transport: μ = ρ·ν, Pr) + `turbulenceProperties`.
    #[test]
    fn water_compressible_transient_constant_dicts_snapshot() {
        let case = case("water", "cfd.compressible.transient", "");
        let plan = plan(
            resolve_fluid(&case).expect("water resolves"),
            true,
            true,
            TurbulenceModel::KOmegaSst,
        );
        let dicts = constant_dicts(&plan);
        assert_eq!(
            dicts
                .iter()
                .map(|(path, _)| path.as_str())
                .collect::<Vec<_>>(),
            [
                "constant/thermophysicalProperties",
                "constant/turbulenceProperties"
            ]
        );

        insta::assert_snapshot!(
            "water_thermophysical_properties",
            rendered(&dicts[0].0, &dicts[0].1)
        );
        insta::assert_snapshot!(
            "water_turbulence_properties",
            rendered(&dicts[1].0, &dicts[1].1)
        );
    }

    #[test]
    fn water_compressible_thermo_dict_values() {
        let case = case("water", "cfd.compressible.transient", "");
        let plan = plan(
            resolve_fluid(&case).expect("water resolves"),
            true,
            true,
            TurbulenceModel::KOmegaSst,
        );
        let (path, dict) = &constant_dicts(&plan)[0];
        assert_eq!(path, "constant/thermophysicalProperties");

        let thermo_type = sub(dict, "thermoType");
        assert_eq!(word(thermo_type, "type"), "hePsiThermo");
        assert_eq!(word(thermo_type, "mixture"), "pureMixture");
        assert_eq!(word(thermo_type, "transport"), "const");
        assert_eq!(word(thermo_type, "thermo"), "hConst");
        assert_eq!(word(thermo_type, "equationOfState"), "perfectGas");
        assert_eq!(word(thermo_type, "specie"), "specie");
        assert_eq!(word(thermo_type, "energy"), "sensibleEnthalpy");

        let mixture = sub(dict, "mixture");
        let mol_weight = number(sub(mixture, "specie"), "molWeight");
        assert_relative_eq!(mol_weight, R_UNIVERSAL / 461.5, max_relative = 1e-12);
        let thermodynamics = sub(mixture, "thermodynamics");
        assert_relative_eq!(number(thermodynamics, "Cp"), 4182.0, epsilon = 1e-12);
        assert_relative_eq!(number(thermodynamics, "Hf"), 0.0, epsilon = 1e-12);
        let transport = sub(mixture, "transport");
        // μ = ρ·ν = 998·1e-6 Pa·s.
        assert_relative_eq!(number(transport, "mu"), 9.98e-4, max_relative = 1e-9);
        assert_relative_eq!(number(transport, "Pr"), 7.0, epsilon = 1e-12);
    }

    #[test]
    fn air_compressible_thermo_dict_uses_sutherland() {
        let case = case("air", "cfd.compressible.steady", "");
        let plan = plan(
            resolve_fluid(&case).expect("air resolves"),
            true,
            false,
            TurbulenceModel::KEpsilon,
        );
        let (path, dict) = &constant_dicts(&plan)[0];
        assert_eq!(path, "constant/thermophysicalProperties");

        assert_eq!(word(sub(dict, "thermoType"), "transport"), "sutherland");
        let mixture = sub(dict, "mixture");
        assert_relative_eq!(
            number(sub(mixture, "specie"), "molWeight"),
            R_UNIVERSAL / 287.058,
            max_relative = 1e-12
        );
        assert_relative_eq!(
            number(sub(mixture, "thermodynamics"), "Cp"),
            1004.703,
            max_relative = 1e-9
        );
        let transport = sub(mixture, "transport");
        assert_relative_eq!(number(transport, "As"), AIR_SUTHERLAND_AS, epsilon = 1e-15);
        assert_relative_eq!(number(transport, "Ts"), AIR_SUTHERLAND_TS, epsilon = 1e-12);
        assert!(
            !transport.entries.iter().any(|(name, _)| name == "mu"),
            "the Sutherland law carries the viscosity, no constant mu"
        );
    }

    #[test]
    fn incompressible_transport_dict_values() {
        let case = case("water", "cfd.incompressible.transient", "");
        let plan = plan(
            resolve_fluid(&case).expect("water resolves"),
            false,
            true,
            TurbulenceModel::Laminar,
        );
        let dicts = constant_dicts(&plan);
        assert_eq!(dicts[0].0, "constant/transportProperties");
        let dict = &dicts[0].1;
        assert_eq!(word(dict, "transportModel"), "Newtonian");
        assert_relative_eq!(number(dict, "nu"), 1.0e-6, epsilon = 1e-12);
        assert_relative_eq!(number(dict, "rho"), 998.0, epsilon = 1e-12);

        // Laminar: simulationType only (no RAS sub-dictionary).
        assert_eq!(dicts[1].0, "constant/turbulenceProperties");
        assert_eq!(word(&dicts[1].1, "simulationType"), "laminar");
    }

    // --- jaro–winkler suggestion helper ------------------------------------

    #[test]
    fn jaro_winkler_matches_the_reference_cases() {
        // Identical strings (upper bound).
        assert_relative_eq!(jaro_winkler("water", "water"), 1.0, epsilon = 1e-12);
        // Empty inputs.
        assert_relative_eq!(jaro_winkler("", ""), 1.0, epsilon = 1e-12);
        assert_relative_eq!(jaro_winkler("", "air"), 0.0, epsilon = 1e-12);
        assert_relative_eq!(jaro_winkler("air", ""), 0.0, epsilon = 1e-12);
        // Classic Jaro reference pair (martha/marhta: Jaro 0.944, boosted
        // with the 3-character common prefix).
        assert_relative_eq!(jaro_winkler("martha", "marhta"), 0.9611, epsilon = 1e-3);
        // A single-character difference keeps the similarity high.
        assert_relative_eq!(jaro_winkler("airr", "air"), 0.9417, epsilon = 1e-3);
        // Distant strings stay below the boost threshold.
        assert_relative_eq!(jaro_winkler("water", "custom"), 0.4556, epsilon = 1e-3);
    }
}
