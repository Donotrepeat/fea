//! Turbulence inlet quantities (spec §8.4) — task M5-08.
//!
//! Computes the inlet boundary values for the k–ε / k–ω / k–ω SST families
//! from an inlet turbulence **intensity** `I` (fraction, e.g. 0.05 = 5 %) and a
//! **mixing length** `ℓ` [m], following the standard OpenFOAM formulas.
//!
//! All returned turbulence quantities are *specific* (per unit mass), so the
//! same values apply to incompressible and compressible inlets:
//!
//! - `k = 1.5·(U·I)²`
//! - `ε = C_μ^0.75·k^1.5/ℓ`
//! - `ω = k^0.5/(C_μ^0.25·ℓ)`
//! - `ν_t = C_μ·k²/ε`
//!
//! Thermal turbulence (alphat / Prandtl_t) is handled in the field files
//! (tasks M5-09/17), not here. This is a pure math module — no I/O.
//!
//! # Defaults
//!
//! When the case omits the inlet turbulence spec, `Intensity = 0.05` (5 %) and
//! `ℓ = 0.07·L_char` are used, where `L_char` is the CFD reference length
//! (`CfdPlan::reference.length`). The pipeline companion
//! [`inlet_turbulence_checked`] applies the defaults for absent/zero inputs;
//! callers pass concrete values there until CfdPlan (M5-05) is wired in.

use fema_core::case::TurbulenceModel;
use tracing::warn;

use crate::foam_dict::FoamDict;

/// k–ε / k–ω model constant C_μ (standard value used by OpenFOAM).
pub const C_MU: f64 = 0.09;

/// Default inlet turbulence intensity `I` [-] (dimensionless fraction): 5 %.
pub const DEFAULT_INTENSITY: f64 = 0.05;

/// Default mixing length as a fraction of the characteristic length: `ℓ = 0.07·L_char`.
pub const DEFAULT_LENGTH_FRACTION: f64 = 0.07;

/// Inlet turbulence boundary values for one velocity inlet.
///
/// All turbulence quantities are specific (per unit mass), valid for both
/// incompressible and compressible solvers.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct InletTurbulence {
    /// Turbulent kinetic energy k [m²/s²].
    pub k: f64,
    /// Turbulent dissipation rate ε [m²/s³].
    pub epsilon: f64,
    /// Specific dissipation rate ω [1/s].
    pub omega: f64,
    /// Turbulent (eddy) kinematic viscosity ν_t [m²/s].
    pub nut: f64,
    /// Turbulence intensity `I` actually used [-] (fraction, e.g. 0.05 = 5 %).
    pub intensity: f64,
    /// Mixing length ℓ actually used [m].
    pub length: f64,
}

/// Computes inlet turbulence quantities from a reference inlet speed.
///
/// # Arguments
///
/// * `u_ref` — reference inlet speed |U| [m/s]
/// * `intensity` — turbulence intensity `I` [-] (fraction, e.g. 0.05 = 5 %)
/// * `length` — mixing length ℓ [m]
/// * `nu` — kinematic viscosity ν [m²/s] of the fluid (used for ν_t)
///
/// Non-positive or non-finite `intensity`/`length`/`u_ref` yield all-zero
/// *derived* quantities (`k`, `ε`, `ω`, `ν_t`) and a [`tracing::warn!`];
/// zero inputs are treated as "omitted" by [`inlet_turbulence_checked`], which
/// applies the documented defaults.
///
/// The reported `intensity` and `length` are always the values that were
/// actually used (they are zero only when they are themselves invalid), so
/// the caller can still see which turbulence specification was applied even
/// when the derived quantities are zero.
pub fn inlet_turbulence(u_ref: f64, intensity: f64, length: f64, nu: f64) -> InletTurbulence {
    if !(nu.is_finite() && nu > 0.0) {
        warn!(nu, "inlet kinematic viscosity ν is not positive/finite");
    }
    let valid = |v: f64| v.is_finite() && v > 0.0;
    // The intensity and the length that were used are reported even when the
    // reference velocity is invalid (only the derived quantities are zero).
    let used_intensity = if valid(intensity) { intensity } else { 0.0 };
    let used_length = if valid(length) { length } else { 0.0 };
    if !valid(u_ref) || !valid(intensity) || !valid(length) {
        warn!(
            u_ref,
            intensity, length, "invalid inlet turbulence input; returning zero quantities"
        );
        return InletTurbulence {
            k: 0.0,
            epsilon: 0.0,
            omega: 0.0,
            nut: 0.0,
            intensity: used_intensity,
            length: used_length,
        };
    }

    let k = 1.5 * (u_ref * intensity).powi(2);
    let epsilon = C_MU.powf(0.75) * k.powf(1.5) / length;
    let omega = k.sqrt() / (C_MU.powf(0.25) * length);
    let nut = if valid(epsilon) {
        C_MU * k * k / epsilon
    } else {
        0.0
    };

    InletTurbulence {
        k,
        epsilon,
        omega,
        nut,
        intensity,
        length,
    }
}

/// Pipeline companion to [`inlet_turbulence`]: applies the case defaults for
/// absent/zero inputs and validates the result.
///
/// # Arguments
///
/// * `u_ref` — reference inlet speed |U| [m/s]
/// * `intensity` — turbulence intensity from the case; `None` or ≤ 0 falls
///   back to [`DEFAULT_INTENSITY`] (0.05)
/// * `length` — mixing length from the case; `None` or ≤ 0 falls back to
///   `0.07·L_char` ([`DEFAULT_LENGTH_FRACTION`])
/// * `l_char` — characteristic length L_char [m] (CfdPlan reference length);
///   used only for the length default
/// * `nu` — kinematic viscosity ν [m²/s] of the fluid
///
/// Returns the quantities together with a list of human-readable warnings:
///
/// - an invalid (non-positive/non-finite) reference velocity `u_ref`: the
///   turbulence quantities are zero, but the resolved `intensity` and
///   `length` are still reported
/// - ν_t/ν outside the sanity range [1, 1000] at the inlet (skipped when
///   ν_t is zero because the input was invalid — the ratio would be
///   meaningless)
/// - non-positive/non-finite ν (kept as-is; OpenFOAM will reject the case)
/// - `L_char` unset (≤ 0) while the length default was needed (assumed 1.0 m)
///
/// Every warning is also emitted via [`tracing::warn!`].
pub fn inlet_turbulence_checked(
    u_ref: f64,
    intensity: Option<f64>,
    length: Option<f64>,
    l_char: f64,
    nu: f64,
) -> (InletTurbulence, Vec<String>) {
    let mut warnings: Vec<String> = Vec::new();

    let intensity = match intensity {
        Some(v) if v.is_finite() && v > 0.0 => v,
        _ => DEFAULT_INTENSITY,
    };

    let length = match length {
        Some(v) if v.is_finite() && v > 0.0 => v,
        _ if l_char.is_finite() && l_char > 0.0 => DEFAULT_LENGTH_FRACTION * l_char,
        _ => {
            warnings.push(
                "turbulence length scale omitted and reference length unset; \
                 assuming characteristic length of 1.0 m"
                    .to_owned(),
            );
            DEFAULT_LENGTH_FRACTION
        }
    };

    let turb = inlet_turbulence(u_ref, intensity, length, nu);

    if !(u_ref.is_finite() && u_ref > 0.0) {
        warnings.push(format!(
            "inlet reference velocity u_ref = {u_ref} is not positive/finite; \
             the inlet turbulence quantities are zero"
        ));
    }

    if nu.is_finite() && nu > 0.0 {
        // A zero ν_t means the input was invalid (already reported above);
        // the ratio check would only produce a misleading warning.
        if turb.nut > 0.0 {
            let ratio = turb.nut / nu;
            if !(1.0..=1000.0).contains(&ratio) {
                warnings.push(format!(
                    "inlet turbulent-to-laminar viscosity ratio ν_t/ν = {ratio:.3} \
                     outside the sanity range [1, 1000]"
                ));
            }
        }
    } else {
        warnings.push(format!("inlet kinematic viscosity ν = {nu} is not usable"));
    }

    for w in &warnings {
        warn!("{w}");
    }

    (turb, warnings)
}

// ---------------------------------------------------------------------------
// `constant/turbulenceProperties` dictionary (task M5-07)
// ---------------------------------------------------------------------------
//
// RESOLVED OpenFOAM ESI/OpenCFD v2312 names (the task text was deliberately
// confused about them; verified against the v2312 source, the OpenCFD mirror
// at gitlab.com/openfoam/core/openfoam, tag `OpenFOAM-v2312`):
//
// * The turbulence dictionary is **`constant/turbulenceProperties`** for both
//   the incompressible (simpleFoam/pimpleFoam) and the compressible
//   (rhoSimpleFoam/rhoPimpleFoam) solvers — see
//   `tutorials/incompressible/simpleFoam/motorBike/constant/turbulenceProperties`
//   and
//   `tutorials/compressible/rhoSimpleFoam/aerofoilNACA0012/constant/turbulenceProperties`.
//   (The `momentumTransport` filename from the task text is OpenFOAM
//   *Foundation* (openfoam.org v10+) naming, not ESI v2312.)
// * The model is selected with the keyword **`RASModel`** inside the `RAS`
//   sub-dictionary (ESI v2312; the Foundation's `model` keyword does not
//   apply here).
// * RAS model names registered in `src/TurbulenceModels/incompressible/
//   turbulentTransportModels/turbulentTransportModels.C` (v2312):
//   `kEpsilon`, `RNGkEpsilon`, **`realizableKE`**, `kOmegaSST`,
//   `kOmegaSSTLM`, `kOmegaSSTSAS`, `SpalartAllmaras`, `LaunderSharmaKE`,
//   `kEpsilonPhitF`, ... — the realizable k–ε model is therefore
//   **`realizableKE`** (recorded here and in the fixture snapshots;
//   `kRealizable`/`kEpsilonRealizable` do not exist).

/// The ESI/OpenCFD v2312 RAS model name for a case turbulence model, or
/// [`None`] for [`TurbulenceModel::Laminar`] (laminar flow is selected via
/// `simulationType laminar`, not through a RAS model).
///
/// The names are the ones registered in the v2312 source tree
/// (`src/TurbulenceModels/incompressible/turbulentTransportModels/
/// turbulentTransportModels.C`, `makeRASModel(...)` entries) — see the
/// module-level note above for the full verification trail.
#[must_use]
pub fn ras_model_name(model: TurbulenceModel) -> Option<&'static str> {
    match model {
        TurbulenceModel::Laminar => None,
        TurbulenceModel::KEpsilon => Some("kEpsilon"),
        TurbulenceModel::RealizableKE => Some("realizableKE"),
        TurbulenceModel::KOmegaSst => Some("kOmegaSST"),
    }
}

/// Builds the `constant/turbulenceProperties` dictionary body (ESI/OpenCFD
/// v2312; see the module-level note above for the resolved names):
///
/// * [`TurbulenceModel::Laminar`] → `simulationType laminar;`
/// * any RAS model → `simulationType RAS;` plus the `RAS` sub-dictionary
///   with `RASModel <name>; turbulence on; printCoeffs on;`
///
/// The body is meant to be wrapped by
/// [`foam_file_checked`](crate::foam_dict::foam_file_checked) under
/// `constant/turbulenceProperties`.
#[must_use]
pub fn turbulence_properties_dict(model: TurbulenceModel) -> FoamDict {
    let mut dict = FoamDict::new();
    if let Some(name) = ras_model_name(model) {
        dict.set("simulationType", "RAS");
        dict.sub("RAS")
            .set("RASModel", name)
            .set("turbulence", true)
            .set("printCoeffs", true);
    } else {
        dict.set("simulationType", "laminar");
    }
    dict
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::foam_dict::FoamValue;
    use approx::assert_relative_eq;

    /// Hand-computed reference values for U = 10, I = 0.05, ℓ = 0.1.
    #[test]
    fn reference_values() {
        let t = inlet_turbulence(10.0, 0.05, 0.1, 1.0);

        // k = 1.5·(U·I)² = 1.5·(0.5)²
        assert_relative_eq!(t.k, 0.375, epsilon = 1e-12);
        assert_relative_eq!(t.k, 1.5 * (10.0_f64 * 0.05).powi(2), epsilon = 1e-12);

        // ε = C_μ^0.75·k^1.5/ℓ
        let expected_epsilon = C_MU.powf(0.75) * t.k.powf(1.5) / 0.1;
        assert_relative_eq!(t.epsilon, expected_epsilon, epsilon = 1e-12);

        // ω = k^0.5/(C_μ^0.25·ℓ)
        let expected_omega = t.k.sqrt() / (C_MU.powf(0.25) * 0.1);
        assert_relative_eq!(t.omega, expected_omega, epsilon = 1e-12);

        // ν_t = C_μ·k²/ε
        let expected_nut = C_MU * t.k * t.k / t.epsilon;
        assert_relative_eq!(t.nut, expected_nut, epsilon = 1e-12);

        // Cross-checks of the rounded decimals (≈).
        assert_relative_eq!(t.epsilon, 0.377_35, max_relative = 1e-3);
        assert_relative_eq!(t.omega, 11.18, max_relative = 1e-3);
        assert_relative_eq!(t.nut, 0.033_545, max_relative = 1e-3);
    }

    /// Zero/absent inputs get the documented defaults.
    #[test]
    fn defaults_applied_when_absent() {
        let (t, warnings) = inlet_turbulence_checked(10.0, None, None, 1.0, 0.01);
        assert_relative_eq!(t.intensity, DEFAULT_INTENSITY, epsilon = 1e-12);
        assert_relative_eq!(t.length, DEFAULT_LENGTH_FRACTION * 1.0, epsilon = 1e-12);
        assert!(warnings.is_empty(), "unexpected warnings: {warnings:?}");

        // Same defaults when the case provides 0 (treated as omitted).
        let (t0, _) = inlet_turbulence_checked(10.0, Some(0.0), Some(0.0), 1.0, 0.01);
        assert_eq!(t, t0);

        // Explicit values win over defaults; L_char only matters then.
        let (t, _) = inlet_turbulence_checked(10.0, Some(0.02), Some(0.5), 1.0, 0.01);
        assert_relative_eq!(t.intensity, 0.02, epsilon = 1e-12);
        assert_relative_eq!(t.length, 0.5, epsilon = 1e-12);
    }

    /// ν_t/ν ratio outside [1, 1000] produces exactly one warning each.
    #[test]
    fn ratio_warnings() {
        // ν_t = C_μ^0.25·√1.5·U·I·ℓ ≈ 0.0335 m²/s for the reference case.
        // Ratio ~3.35 with ν = 0.01 → in bounds.
        let (_, warnings) = inlet_turbulence_checked(10.0, Some(0.05), Some(0.1), 1.0, 0.01);
        assert!(warnings.is_empty(), "unexpected warnings: {warnings:?}");

        // ν = 1e-6 → ratio ≈ 33 500 → too high.
        let (t, warnings) = inlet_turbulence_checked(10.0, Some(0.05), Some(0.1), 1.0, 1e-6);
        assert_relative_eq!(t.nut / 1e-6, 33_500.0, max_relative = 1e-2);
        assert_eq!(warnings.len(), 1);
        assert!(warnings[0].contains("ν_t/ν"));

        // Large ν → ratio < 1 → too low.
        let (_, warnings) = inlet_turbulence_checked(10.0, Some(0.05), Some(0.1), 1.0, 10.0);
        assert_eq!(warnings.len(), 1);
        assert!(warnings[0].contains("ν_t/ν"));
    }

    /// Degenerate inputs: unset L_char warns; non-positive ν warns.
    #[test]
    fn degenerate_input_warnings() {
        let (_, warnings) = inlet_turbulence_checked(10.0, None, None, 0.0, 0.01);
        assert_eq!(warnings.len(), 1);
        assert!(warnings[0].contains("reference length unset"));

        let (_, warnings) = inlet_turbulence_checked(10.0, None, None, 1.0, 0.0);
        assert_eq!(warnings.len(), 1);
        assert!(warnings[0].contains("ν"));

        // Fully invalid input to the pure fn stays NaN-free; the intensity and
        // the length that were used are still reported.
        let t = inlet_turbulence(0.0, 0.05, 0.1, 1.0);
        assert_eq!(
            t,
            InletTurbulence {
                k: 0.0,
                epsilon: 0.0,
                omega: 0.0,
                nut: 0.0,
                intensity: 0.05,
                length: 0.1,
            }
        );
    }

    /// An invalid reference velocity is reported, and the resolved intensity
    /// and length survive it (no misleading ν_t/ν warning).
    #[test]
    fn invalid_reference_velocity_is_reported_without_a_ratio_warning() {
        let (t, warnings) = inlet_turbulence_checked(0.0, None, None, 1.0, 0.01);

        // The defaults that `inlet_turbulence_checked` resolved are reported.
        assert_relative_eq!(t.intensity, DEFAULT_INTENSITY, epsilon = 1e-12);
        assert_relative_eq!(t.length, DEFAULT_LENGTH_FRACTION * 1.0, epsilon = 1e-12);

        // The derived quantities are zero (no usable reference velocity).
        assert_eq!(t.k, 0.0);
        assert_eq!(t.epsilon, 0.0);
        assert_eq!(t.omega, 0.0);
        assert_eq!(t.nut, 0.0);

        assert_eq!(warnings.len(), 1, "unexpected warnings: {warnings:?}");
        assert!(
            warnings[0].contains("u_ref"),
            "the invalid reference velocity must be reported: {warnings:?}"
        );
        assert!(
            !warnings.iter().any(|w| w.contains("ν_t/ν")),
            "no viscosity-ratio warning for an invalid u_ref: {warnings:?}"
        );
    }

    // --- constant/turbulenceProperties (task M5-07) -------------------------

    /// The scalar value behind a dictionary entry (test helper).
    fn scalar<'a>(dict: &'a FoamDict, key: &str) -> &'a str {
        match &dict.entries.iter().find(|(name, _)| name == key) {
            Some((_, FoamValue::Word(word))) => word,
            other => panic!("{key} must be a word, got {other:?}"),
        }
    }

    /// The `RAS` sub-dictionary of the dictionary (test helper).
    fn ras(dict: &FoamDict) -> &FoamDict {
        match &dict.entries.iter().find(|(name, _)| name == "RAS") {
            Some((_, FoamValue::Dict(ras))) => ras,
            other => panic!("RAS must be a sub-dictionary, got {other:?}"),
        }
    }

    /// RESOLVED names (task M5-07): the registered v2312 model names —
    /// realizable k-ε is `realizableKE`, NOT `kRealizable`/`kEpsilonRealizable`
    /// (verified in `turbulentTransportModels.C`, see the module docs).
    #[test]
    fn ras_model_names_are_the_v2312_registered_names() {
        assert_eq!(ras_model_name(TurbulenceModel::KEpsilon), Some("kEpsilon"));
        assert_eq!(
            ras_model_name(TurbulenceModel::RealizableKE),
            Some("realizableKE")
        );
        assert_eq!(
            ras_model_name(TurbulenceModel::KOmegaSst),
            Some("kOmegaSST")
        );
        assert_eq!(ras_model_name(TurbulenceModel::Laminar), None);
    }

    #[test]
    fn laminar_uses_the_simulation_type_only() {
        let dict = turbulence_properties_dict(TurbulenceModel::Laminar);

        assert_eq!(dict.entries.len(), 1);
        assert_eq!(scalar(&dict, "simulationType"), "laminar");
        assert!(
            !dict.entries.iter().any(|(name, _)| name == "RAS"),
            "laminar has no RAS sub-dictionary"
        );
    }

    #[test]
    fn ras_selection_uses_the_rasmodel_keyword() {
        let dict = turbulence_properties_dict(TurbulenceModel::RealizableKE);

        assert_eq!(scalar(&dict, "simulationType"), "RAS");
        assert_eq!(scalar(ras(&dict), "RASModel"), "realizableKE");
        assert_eq!(
            ras(&dict)
                .entries
                .iter()
                .find(|(name, _)| name == "turbulence")
                .map(|(_, value)| value.clone()),
            Some(FoamValue::Bool(true))
        );
        assert_eq!(
            ras(&dict)
                .entries
                .iter()
                .find(|(name, _)| name == "printCoeffs")
                .map(|(_, value)| value.clone()),
            Some(FoamValue::Bool(true))
        );
    }

    /// The realizable k-ε fixture: the resolved model name is recorded in the
    /// snapshot (the grep-the-source rule of task M5-07).
    #[test]
    fn realizable_ke_turbulence_properties_snapshot() {
        let dict = turbulence_properties_dict(TurbulenceModel::RealizableKE);
        let file = crate::foam_dict::foam_file_checked(
            "dictionary",
            "turbulenceProperties",
            Some("constant"),
            &dict,
        )
        .expect("the turbulenceProperties fixture must be valid");
        insta::assert_snapshot!(file);
    }
}
