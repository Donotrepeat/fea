//! `system/` dictionaries & runtime function objects — task M5-10 (spec
//! §8.5/8.6, contracts §13).
//!
//! [`system_dicts`] generates the four dictionaries every CFD run needs
//! under `system/`, in write order:
//!
//! | file | contents |
//! |---|---|
//! | `system/controlDict` | application, time stepping, write control and the inline runtime `functions` block (residuals, forces, y⁺, field min/max) |
//! | `system/fvSchemes` | discretisation schemes (steadyState vs Euler/CrankNicolson, divergence schemes per field) |
//! | `system/fvSolution` | linear solvers (GAMG for `p`, `smoothSolver` for the rest), SIMPLE/PIMPLE with `residualControl` and relaxation factors |
//! | `system/decomposeParDict` | `numberOfSubdomains` = [`CfdPlan::processes`], `method scotch` |
//!
//! (`blockMeshDict`, `snappyHexMeshDict`, … are written by their own
//! modules — task M5-04/M5-05.)
//!
//! # End-time semantics
//!
//! * **Steady** (`simpleFoam`/`rhoSimpleFoam`): simpleFoam's time value IS
//!   the iteration counter, so `endTime` = `[solver] iterations` (default
//!   [`DEFAULT_ITERATIONS`] = 1000) and `deltaT 1` — one "second" per
//!   SIMPLE iteration. `writeControl timeStep` with
//!   `writeInterval = iterations / 10`.
//! * **Transient** (`pimpleFoam`/`rhoPimpleFoam`): `endTime` = `[time] end`,
//!   `deltaT` = `[time] step` (contracts §5 `TimeSpec` — both are consumed
//!   from the existing schema, no additive fields needed). `writeControl`
//!   is `adjustableRunTime` with `writeInterval` in seconds when
//!   `[time] write_interval` is given (contracts §5: "CFD transient write
//!   interval [s]"), falling back to `writeControl timeStep` with
//!   `[time] output_every` steps or a default of `⌈n_steps / 20⌉`. A
//!   `[time] max_courant` enables `adjustTimeStep yes` + `maxCo` with
//!   `maxDeltaT` = the fixed step as the cap.
//!
//! # residualControl & consistency with the log parser (M5-11)
//!
//! `[solver] residual_tolerance` (contracts §5, default
//! [`DEFAULT_RESIDUAL_TOLERANCE`] = 1e-5 per the schema docs) is written as
//! the `residualControl` value of every solution field. The monitored field
//! list ([`solution_fields`]) is `U`, `p`, the turbulence scalars of
//! [`CfdPlan::turbulence`] (`k` + `epsilon`/`omega`), and `h` for
//! compressible runs (M5-07's `thermophysicalProperties` uses
//! `sensibleEnthalpy`). OpenFOAM prints one initial residual per
//! *component* of `U` (`Ux`, `Uy`, `Uz`) plus one per scalar field — exactly
//! what the M5-11 log parser captures (`Solving for Ux, …`). The
//! consistency contract is: every `residualControl` key is either a scalar
//! the parser records verbatim (`p`, `k`, `epsilon`, `omega`, `h`) or the
//! vector field `U` whose components the parser records as `Ux`/`Uy`/`Uz`;
//! `solution_fields` exposes the list for the M5-16 importer. A test below
//! pins this against the committed log-parser fixtures.
//!
//! # Runtime function objects (v2312 ESI syntax)
//!
//! One inline block per object in `controlDict` `functions` (v1 policy; the
//! `system/functions/` file layout is a v2 nicety):
//!
//! * `residuals` — `libutilityFunctionObjects.so`, every step,
//!   `fields (U p …)`.
//! * `forces` — `libforces.so`, `patches` = every [`PatchKind::Wall`] patch
//!   of [`CfdPlan::patches`] (`part`, the referenced wall groups and the
//!   leftover internal `walls`), `rho rhoInf` with `rhoInf` = the fluid
//!   density (isothermal runs have a constant ρ), `CofR` =
//!   [`CfdPlan::reference`]'s moment centre so moments are taken about the
//!   right point, plus `dragDir`/`liftDir`/`pitchAxis`/`magUInf`/`lRef`/
//!   `Aref` from the resolved reference quantities.
//! * `forceCoeffs` — `libforces.so`, same patches/`CofR`/reference
//!   quantities, writing the `Cd`/`Cl` series to
//!   `postProcessing/forceCoeffs/<start>/coefficients.dat` (the v2312 `forces`
//!   object only integrates forces/moments; coefficients need this
//!   separate object; source of `CfdSummary::drag_coefficient`/
//!   `lift_coefficient`). The output lands in
//!   `postProcessing/forceCoeffs/<start>/*.dat` (parsed by M5-12). Both objects are
//!   omitted (with a warning) when the plan has no wall patches at all.
//! * `yPlus` — `libfieldFunctionObjects.so`, executed every step, written
//!   at write times (source of `CfdSummary::y_plus`).
//! * `fieldMinMax` — `libfieldFunctionObjects.so`, every step (spec §8.6
//!   field min/max monitoring).
//!
//! # Tutorial provenance of the defaults
//!
//! Tutorial-level defaults follow the ESI/OpenCFD v2312 motorBike tutorial
//! (`tutorials/incompressible/simpleFoam/motorBike/system/{controlDict,
//! fvSchemes,fvSolution}` — `bounded Gauss linearUpwind grad(U)` for
//! `div(phi,U)`, `limitedLinear 1` for `k`/`epsilon`/`omega`, GAMG/
//! GaussSeidel with `tolerance 1e-7`, `smoothSolver`/`symGaussSeidel` for
//! `U`/`k`/`epsilon`/`omega`, `consistent yes` (SIMPLEC), relaxation
//! `p 0.3` / `U 0.7` / `.* 0.7`) and the compressible equivalents
//! (`div(phi,h)`, `div(phid,p)`, the `muEff` viscous term) from the v2312
//! `rhoSimpleFoam` steady tutorials. PIMPLE settings follow the task text
//! (`nOuterCorrectors 1` — isothermal incompressible/compressible without
//! coupling loops — and `nCorrectors 2`). Compressible numerics tuning
//! beyond these tutorial defaults is task M5-17's scope; the compressible
//! dict set generated here is complete for the M5-07 thermo
//! (`hePsiThermo`, `sensibleEnthalpy` ⇒ the energy field is `h`).

use fema_core::case::{Case, TimeScheme, TurbulenceModel};

use crate::error::CfdError;
use crate::foam_dict::{FoamDict, FoamValue};
use crate::plan::{CfdPlan, PatchKind};

/// Default steady iteration count for `endTime` (when `[solver] iterations`
/// is absent), per the contracts §5 schema docs.
pub const DEFAULT_ITERATIONS: u32 = 1000;

/// Default `residualControl` tolerance (when `[solver] residual_tolerance`
/// is absent), per the contracts §5 schema docs.
pub const DEFAULT_RESIDUAL_TOLERANCE: f64 = 1e-5;

/// The solver application names [`system_dicts`] accepts (contracts §13).
pub const SOLVER_NAMES: [&str; 4] = ["simpleFoam", "pimpleFoam", "rhoSimpleFoam", "rhoPimpleFoam"];

/// Solver flavour implied by [`CfdPlan::solver`], cross-checked against
/// [`CfdPlan::transient`]/[`CfdPlan::compressible`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Flavour {
    /// `simpleFoam` — steady incompressible (SIMPLE).
    Simple,
    /// `pimpleFoam` — transient incompressible (PIMPLE).
    Pimple,
    /// `rhoSimpleFoam` — steady compressible.
    RhoSimple,
    /// `rhoPimpleFoam` — transient compressible.
    RhoPimple,
}

impl Flavour {
    /// Derives the flavour from the plan and rejects an inconsistent or
    /// unknown `plan.solver`.
    ///
    /// # Errors
    ///
    /// [`CfdError::InvalidPlan`] when `plan.solver` is not one of
    /// [`SOLVER_NAMES`] or contradicts `plan.transient`/`plan.compressible`
    /// (e.g. `simpleFoam` on a transient plan).
    fn from_plan(plan: &CfdPlan) -> Result<Self, CfdError> {
        match plan.solver {
            "simpleFoam" if !plan.transient && !plan.compressible => Ok(Self::Simple),
            "pimpleFoam" if plan.transient && !plan.compressible => Ok(Self::Pimple),
            "rhoSimpleFoam" if !plan.transient && plan.compressible => Ok(Self::RhoSimple),
            "rhoPimpleFoam" if plan.transient && plan.compressible => Ok(Self::RhoPimple),
            "simpleFoam" | "pimpleFoam" | "rhoSimpleFoam" | "rhoPimpleFoam" => {
                Err(CfdError::InvalidPlan(format!(
                    "plan.solver '{}' does not match the plan (plan.transient = {}, \
                     plan.compressible = {})",
                    plan.solver, plan.transient, plan.compressible
                )))
            }
            other => Err(CfdError::InvalidPlan(format!(
                "plan.solver '{other}' is not one of {}",
                SOLVER_NAMES.join(", ")
            ))),
        }
    }

    /// Steady (SIMPLE) vs transient (PIMPLE).
    fn transient(self) -> bool {
        matches!(self, Self::Pimple | Self::RhoPimple)
    }

    /// Compressible (rho* solver family).
    fn compressible(self) -> bool {
        matches!(self, Self::RhoSimple | Self::RhoPimple)
    }
}

/// Resolved transient time-stepping parameters (contracts §5 `TimeSpec`).
#[derive(Debug, Clone, Copy, PartialEq)]
struct TransientTime {
    /// End time [s] (`[time] end`).
    end: f64,
    /// Fixed time step [s] (`[time] step`).
    step: f64,
    /// `writeControl` value: `adjustableRunTime` (interval in seconds) or
    /// `timeStep` (interval in steps).
    write_control: &'static str,
    /// `writeInterval`: seconds when `write_control` is
    /// `adjustableRunTime`, steps otherwise.
    write_interval: f64,
    /// Maximum Courant number (`[time] max_courant`); `None` keeps the
    /// fixed step.
    max_courant: Option<f64>,
    /// Time integration scheme (`[time] scheme`).
    scheme: TimeScheme,
}

/// Builds the `system/` dictionaries for `plan` (contracts §13, task
/// M5-10): `system/controlDict`, `system/fvSchemes`, `system/fvSolution`
/// and `system/decomposeParDict`, in write order. The case writer (M5-14)
/// wraps each body with
/// [`foam_file_checked`](crate::foam_dict::foam_file_checked) under the
/// returned path.
///
/// `MESH`-time dictionaries (`blockMeshDict`, `snappyHexMeshDict`,
/// `surfaceFeatureExtractDict`) are *not* part of this set — they live in
/// their own modules (M5-04/M5-05).
///
/// # Errors
///
/// [`CfdError::InvalidCase`] when `case` has no `[cfd]` section, or a
/// user-supplied value is invalid: `[solver] residual_tolerance` (default
/// [`DEFAULT_RESIDUAL_TOLERANCE`]) or `[solver] iterations` (default
/// [`DEFAULT_ITERATIONS`]) not finite/positive, or a transient plan
/// without a usable `[time]` section (`end`/`step` must be finite and
/// positive; `write_interval`/`max_courant`/`output_every` too when
/// present) — every message names the case path.
/// [`CfdError::InvalidPlan`] when `plan.solver` is unknown or contradicts
/// the plan's transient/compressible flags, or when the force-coefficient
/// reference quantities needed by the `forces` function object are not
/// finite/positive.
pub fn system_dicts(plan: &CfdPlan, case: &Case) -> Result<Vec<(String, FoamDict)>, CfdError> {
    if case.cfd.is_none() {
        return Err(CfdError::InvalidCase(
            "the case has no [cfd] section to write system dictionaries for".to_owned(),
        ));
    }
    let flavour = Flavour::from_plan(plan)?;
    let tolerance = residual_tolerance(case)?;
    let transient = if flavour.transient() {
        Some(transient_time(case)?)
    } else {
        None
    };

    let dicts = vec![
        (
            "system/controlDict".to_owned(),
            control_dict(plan, case, transient)?,
        ),
        (
            "system/fvSchemes".to_owned(),
            fv_schemes_dict(flavour, plan, transient),
        ),
        (
            "system/fvSolution".to_owned(),
            fv_solution_dict(flavour, plan, tolerance),
        ),
        (
            "system/decomposeParDict".to_owned(),
            decompose_par_dict(plan),
        ),
    ];
    // The bodies are only consumed through `foam_file_checked` downstream;
    // validating here keeps the error attached to `system_dicts` (defensive:
    // every plan/case value is checked on the way in).
    for (path, body) in &dicts {
        if let Err(source) = body.validate() {
            return Err(CfdError::FoamDict {
                path: path.clone(),
                source,
            });
        }
    }
    Ok(dicts)
}

/// The solution fields monitored by `residualControl` (contracts §13,
/// task M5-10) — the consistency anchor between the generated
/// `fvSolution`, the M5-11 log parser and the M5-16 importer.
///
/// Returns `U`, `p`, the energy field `h` for compressible plans (M5-07
/// thermo: `sensibleEnthalpy`), and the turbulence scalars of
/// [`CfdPlan::turbulence`] (`k` + `epsilon` or `omega`). OpenFOAM prints
/// `U`'s residuals per *component* (`Ux`/`Uy`/`Uz`) — the log parser
/// records those components verbatim plus every scalar name unchanged, so
/// mapping `U → {Ux, Uy, Uz}` recovers the full parsed set (pinned by
/// tests against the committed log fixtures).
#[must_use]
pub fn solution_fields(plan: &CfdPlan) -> Vec<&'static str> {
    let mut fields = vec!["U", "p"];
    if plan.compressible {
        fields.push("h");
    }
    fields.extend_from_slice(turbulence_fields(plan.turbulence));
    fields
}

/// The turbulence scalar fields of a model (`k` + `epsilon`/`omega`),
/// empty for laminar.
fn turbulence_fields(model: TurbulenceModel) -> &'static [&'static str] {
    match model {
        TurbulenceModel::Laminar => &[],
        TurbulenceModel::KEpsilon | TurbulenceModel::RealizableKE => &["k", "epsilon"],
        TurbulenceModel::KOmegaSst => &["k", "omega"],
    }
}

/// `[solver] residual_tolerance` (default [`DEFAULT_RESIDUAL_TOLERANCE`]),
/// validated finite and positive.
///
/// # Errors
///
/// [`CfdError::InvalidCase`] when the value is present but not finite and
/// positive; the message names the case path `solver.residual_tolerance`.
fn residual_tolerance(case: &Case) -> Result<f64, CfdError> {
    let Some(tolerance) = case.solver.residual_tolerance else {
        return Ok(DEFAULT_RESIDUAL_TOLERANCE);
    };
    if !(tolerance.is_finite() && tolerance > 0.0) {
        return Err(CfdError::InvalidCase(format!(
            "solver.residual_tolerance = {tolerance} must be finite and positive"
        )));
    }
    Ok(tolerance)
}

/// `[solver] iterations` (default [`DEFAULT_ITERATIONS`]), validated ≥ 1.
///
/// # Errors
///
/// [`CfdError::InvalidCase`] when the value is present but < 1; the message
/// names the case path `solver.iterations`.
fn steady_iterations(case: &Case) -> Result<u32, CfdError> {
    let Some(iterations) = case.solver.iterations else {
        return Ok(DEFAULT_ITERATIONS);
    };
    if iterations == 0 {
        return Err(CfdError::InvalidCase(
            "solver.iterations = 0 must be at least 1 (it is the steady endTime \
             in simpleFoam iteration units)"
                .to_owned(),
        ));
    }
    Ok(iterations)
}

/// Resolves the transient time-stepping parameters from `[time]`
/// (contracts §5 `TimeSpec`).
///
/// # Errors
///
/// [`CfdError::InvalidCase`] when `[time]` is missing, `end`/`step` are not
/// finite and positive, or `write_interval`/`max_courant`/`output_every`
/// (when present) are not valid; every message names the case path.
fn transient_time(case: &Case) -> Result<TransientTime, CfdError> {
    let Some(time) = &case.time else {
        return Err(CfdError::InvalidCase(
            "a transient CFD plan needs a [time] section with 'end' and 'step' \
             (the endTime/deltaT of the generated controlDict)"
                .to_owned(),
        ));
    };
    let valid = |value: f64, what: &str| -> Result<f64, CfdError> {
        if !(value.is_finite() && value > 0.0) {
            return Err(CfdError::InvalidCase(format!(
                "time.{what} = {value} must be finite and positive"
            )));
        }
        Ok(value)
    };
    let end = valid(time.end, "end")?;
    let step = valid(time.step, "step")?;
    if step > end {
        tracing::warn!(
            end = time.end,
            step = time.step,
            "[time] step is larger than [time] end; the run will stop after the \
             first time step"
        );
    }
    let max_courant = match time.max_courant {
        Some(max) => Some(valid(max, "max_courant")?),
        None => None,
    };
    // `write_interval` is in *seconds* (contracts §5) → adjustableRunTime;
    // without it, write every `output_every` steps or the default.
    let (write_control, write_interval) = match time.write_interval {
        Some(interval) => ("adjustableRunTime", valid(interval, "write_interval")?),
        None => (
            "timeStep",
            i64::from(match time.output_every {
                Some(every) => {
                    if every == 0 {
                        return Err(CfdError::InvalidCase(
                            "time.output_every = 0 must be at least 1".to_owned(),
                        ));
                    }
                    every
                }
                None => default_write_interval_steps(end, step),
            }) as f64,
        ),
    };
    Ok(TransientTime {
        end,
        step,
        write_control,
        write_interval,
        max_courant,
        scheme: time.scheme,
    })
}

/// Default transient `writeInterval` in steps: one write per twentieth of
/// the run (`⌈n_steps / 20⌉`, at least 1).
fn default_write_interval_steps(end: f64, step: f64) -> u32 {
    let steps = (end / step).ceil();
    ((steps / 20.0).ceil() as u32).max(1)
}

/// The steady `writeInterval` in steps: one write per tenth of the run.
fn steady_write_interval(iterations: u32) -> u32 {
    (iterations / 10).max(1)
}

// ---------------------------------------------------------------------------
// controlDict
// ---------------------------------------------------------------------------

/// `system/controlDict` body: application, time/write control and the
/// runtime `functions` block (residuals, forces, y⁺, fieldMinMax).
///
/// # Errors
///
/// Forwards the [`CfdError`]s of [`steady_iterations`] and
/// [`functions_dict`] (force reference values).
fn control_dict(
    plan: &CfdPlan,
    case: &Case,
    transient: Option<TransientTime>,
) -> Result<FoamDict, CfdError> {
    let mut dict = FoamDict::new();
    dict.set("application", plan.solver)
        .set("startFrom", "latestTime")
        .set("stopAt", "endTime");

    let (end_time, delta_t): (FoamValue, FoamValue) = match transient {
        Some(time) => (FoamValue::from(time.end), FoamValue::from(time.step)),
        None => {
            let iterations = i64::from(steady_iterations(case)?);
            // simpleFoam's time value IS the iteration counter: deltaT 1.
            (FoamValue::Int(iterations), FoamValue::Int(1))
        }
    };
    dict.set("endTime", end_time).set("deltaT", delta_t);

    match transient {
        Some(time) => {
            match time.max_courant {
                Some(max) => {
                    dict.set("adjustTimeStep", true)
                        .set("maxCo", max)
                        .set("maxDeltaT", time.step);
                }
                None => {
                    dict.set("adjustTimeStep", false);
                }
            }
            dict.set("writeControl", time.write_control)
                .set("writeInterval", time.write_interval);
        }
        None => {
            let iterations = steady_iterations(case)?;
            dict.set("writeControl", "timeStep").set(
                "writeInterval",
                i64::from(steady_write_interval(iterations)),
            );
        }
    }

    dict.set("writeFormat", "ascii")
        .set("writePrecision", 7_i64)
        .set("writeCompression", "off")
        .set("timeFormat", "general")
        .set("timePrecision", 6_i64)
        .set("runTimeModifiable", true)
        .set("functions", functions_dict(plan)?);
    Ok(dict)
}

/// The `functions` block of `controlDict` (spec §8.5/8.6): `residuals`,
/// `forces` (when the plan has wall patches), `yPlus` and `fieldMinMax`,
/// one inline block each (v1 policy).
///
/// # Errors
///
/// [`CfdError::InvalidPlan`] when the force-coefficient reference
/// quantities (`plan.reference` / `plan.fluid.rho`) needed by the `forces`
/// function object are not finite/positive; the message names the plan
/// field.
fn functions_dict(plan: &CfdPlan) -> Result<FoamDict, CfdError> {
    let mut functions = FoamDict::new();
    let mut fields: Vec<FoamValue> = solution_fields(plan)
        .into_iter()
        .map(FoamValue::from)
        .collect();

    let mut residuals = function_object("residuals", "libutilityFunctionObjects.so");
    residuals
        .set("writeControl", "timeStep")
        .set("writeInterval", 1_i64)
        .set("fields", fields.clone());
    functions.set("residuals", residuals);

    let walls: Vec<String> = plan
        .patches
        .iter()
        .filter(|patch| patch.kind == PatchKind::Wall)
        .map(|patch| patch.name.clone())
        .collect();
    if walls.is_empty() {
        tracing::warn!(
            "no wall patches in the CFD plan; omitting the forces function object \
             (spec §8.5)"
        );
    } else {
        functions.set("forces", forces_dict(plan, &walls)?);
        functions.set("forceCoeffs", force_coeffs_dict(plan, &walls)?);
    }

    let mut y_plus = function_object("yPlus", "libfieldFunctionObjects.so");
    y_plus
        .set("writeControl", "writeTime")
        .set("executeControl", "timeStep")
        .set("executeInterval", 1_i64);
    functions.set("yPlus", y_plus);

    let mut field_min_max = function_object("fieldMinMax", "libfieldFunctionObjects.so");
    field_min_max
        .set("writeControl", "timeStep")
        .set("writeInterval", 1_i64)
        .set("fields", std::mem::take(&mut fields));
    functions.set("fieldMinMax", field_min_max);

    Ok(functions)
}

/// `type <ty>; libs ("<lib>");` skeleton of a function object block.
fn function_object(kind: &str, library: &str) -> FoamDict {
    let mut object = FoamDict::new();
    object.set("type", kind).set(
        "libs",
        FoamValue::List(vec![FoamValue::Str(library.to_owned())]),
    );
    object
}

/// The `forces` function object block (spec §8.5): wall patches, `rho
/// rhoInf` (constant-density isothermal runs), the moment centre `CofR`
/// from [`CfdPlan::reference`] and the coefficient inputs
/// (`dragDir`/`liftDir`/`pitchAxis`/`magUInf`/`lRef`/`Aref`).
///
/// # Errors
///
/// [`CfdError::InvalidPlan`] when a reference quantity is not
/// finite/positive; the message names the plan field.
fn forces_dict(plan: &CfdPlan, walls: &[String]) -> Result<FoamDict, CfdError> {
    let reference = &plan.reference;
    let positive = |value: f64, what: &str| -> Result<f64, CfdError> {
        if !(value.is_finite() && value > 0.0) {
            return Err(CfdError::InvalidPlan(format!(
                "plan.{what} = {value} must be finite and positive for the forces \
                 function object"
            )));
        }
        Ok(value)
    };
    let finite = |vector: fema_core::Vec3, what: &str| -> Result<fema_core::Vec3, CfdError> {
        if !vector.iter().all(|component| component.is_finite()) {
            return Err(CfdError::InvalidPlan(format!(
                "plan.{what} = {vector:?} must be finite for the forces function object"
            )));
        }
        Ok(vector)
    };
    let rho = positive(plan.fluid.rho, "fluid.rho")?;
    positive(reference.rho, "reference.rho")?;
    let mag_u_inf = positive(reference.velocity, "reference.velocity")?;
    let l_ref = positive(reference.length, "reference.length")?;
    let a_ref = positive(reference.area, "reference.area")?;
    let cof_r = finite(reference.center, "reference.center")?;
    let drag_dir = finite(reference.drag_dir, "reference.drag_dir")?;
    let lift_dir = finite(reference.lift_dir, "reference.lift_dir")?;
    let pitch_axis = finite(reference.pitch_axis, "reference.pitch_axis")?;

    let mut forces = function_object("forces", "libforces.so");
    forces
        .set("writeControl", "timeStep")
        .set("writeInterval", 1_i64)
        .set("log", true)
        .set("writeFields", false)
        .set(
            "patches",
            FoamValue::List(
                walls
                    .iter()
                    .map(|name| FoamValue::from(name.as_str()))
                    .collect(),
            ),
        )
        .set("rho", "rhoInf")
        .set("rhoInf", rho)
        .set("CofR", cof_r)
        .set("dragDir", drag_dir)
        .set("liftDir", lift_dir)
        .set("pitchAxis", pitch_axis)
        .set("magUInf", mag_u_inf)
        .set("lRef", l_ref)
        .set("Aref", a_ref);
    Ok(forces)
}

/// The `forceCoeffs` function object block (M5-12 additive extension):
/// same patches, `CofR` and reference quantities as the `forces` block, so
/// OpenFOAM writes `postProcessing/forceCoeffs/<start>/coefficients.dat`
/// (the output directory is derived from the function-object name) with
/// the `Cd`/`Cl` series parsed by `crate::post_dat::parse_coeffs` (source
/// of `CfdSummary::drag_coefficient`/`lift_coefficient`). The v2312
/// `forces` object itself only integrates forces/moments; coefficients
/// come from this separate object.
///
/// # Errors
///
/// [`CfdError::InvalidPlan`] when a reference quantity is not
/// finite/positive; the message names the plan field.
fn force_coeffs_dict(plan: &CfdPlan, walls: &[String]) -> Result<FoamDict, CfdError> {
    let mut coeffs = forces_dict(plan, walls)?;
    coeffs.set("type", "forceCoeffs");
    Ok(coeffs)
}

// ---------------------------------------------------------------------------
// fvSchemes
// ---------------------------------------------------------------------------

/// `system/fvSchemes` body (motorBike tutorial style, see the module
/// docs): `steadyState` for steady runs, `Euler`/`CrankNicolson` (from
/// `[time] scheme`) for transient; `bounded Gauss linearUpwind grad(U)`
/// for `div(phi,U)` on steady runs; `limitedLinear 1` for the turbulence
/// scalars; the viscous-stress term with the regime's effective viscosity
/// (`nuEff`/`muEff`); compressible adds `div(phi,h)`, `div(phi,K)` and
/// `div(phid,p)` (refined by task M5-17).
fn fv_schemes_dict(flavour: Flavour, plan: &CfdPlan, transient: Option<TransientTime>) -> FoamDict {
    let mut dict = FoamDict::new();

    let ddt = match transient {
        Some(time) => match time.scheme {
            TimeScheme::BackwardEuler => "Euler",
            TimeScheme::CrankNicolson => "CrankNicolson",
        },
        None => "steadyState",
    };
    dict.sub("ddtSchemes").set("default", ddt);

    let mut grads = FoamDict::new();
    grads
        .set(
            "default",
            FoamValue::Raw("cellLimited Gauss linear 1".to_owned()),
        )
        .set(
            "grad(U)",
            FoamValue::Raw("cellLimited Gauss linear 1".to_owned()),
        );
    if flavour.compressible() {
        grads.set(
            "grad(rho)",
            FoamValue::Raw("cellLimited Gauss linear 1".to_owned()),
        );
    }
    dict.set("gradSchemes", grads);
    dict.set("divSchemes", div_schemes_dict(flavour, plan.turbulence));
    let mut laplacian = FoamDict::new();
    laplacian.set(
        "default",
        FoamValue::Raw("Gauss linear corrected".to_owned()),
    );
    let mut interpolation = FoamDict::new();
    interpolation.set("default", "linear");
    let mut sn_grad = FoamDict::new();
    sn_grad.set("default", "corrected");
    dict.set("laplacianSchemes", laplacian)
        .set("interpolationSchemes", interpolation)
        .set("snGradSchemes", sn_grad);
    dict
}

/// The `divSchemes` sub-dictionary: flux-transport terms per field, per
/// regime (module docs). Multi-token scheme values are [`FoamValue::Raw`]
/// so they render as the exact token sequence the scheme parser expects.
fn div_schemes_dict(flavour: Flavour, model: TurbulenceModel) -> FoamDict {
    let mut div = FoamDict::new();
    div.set("default", "none");

    let viscous_key = if flavour.compressible() {
        "div((muEff*dev2(T(grad(U)))))"
    } else {
        "div((nuEff*dev2(T(grad(U)))))"
    };
    let bounded = if flavour.transient() { "" } else { "bounded " };
    let upwind = format!("{bounded}Gauss linearUpwind grad(U)");
    let limited = format!("{bounded}Gauss limitedLinear 1");

    div.set("div(phi,U)", FoamValue::Raw(upwind));
    if flavour.compressible() {
        // Kinetic-energy and enthalpy transport of the M5-07 thermo
        // (sensibleEnthalpy) and the compressible pressure-equation flux.
        div.set("div(phi,K)", FoamValue::Raw("Gauss linear".to_owned()));
        div.set("div(phi,h)", FoamValue::Raw(limited.clone()));
        div.set("div(phid,p)", FoamValue::Raw(limited.clone()));
    }
    for field in turbulence_fields(model) {
        div.set(
            &format!("div(phi,{field})"),
            FoamValue::Raw(limited.clone()),
        );
    }
    div.set(viscous_key, FoamValue::Raw("Gauss linear".to_owned()));
    div
}

// ---------------------------------------------------------------------------
// fvSolution
// ---------------------------------------------------------------------------

/// `system/fvSolution` body: GAMG for `p` (GaussSeidel smoother,
/// `tolerance 1e-7`), `smoothSolver`/`symGaussSeidel` for the momentum and
/// turbulence fields, the SIMPLE (steady, `consistent yes`) or PIMPLE
/// (transient, `nOuterCorrectors 1`, `nCorrectors 2`) block with
/// `residualControl` = `[solver] residual_tolerance` for every
/// [`solution_fields`] entry, `*Final` solver entries for the transient
/// flavours and the motorBike relaxation factors for steady runs.
fn fv_solution_dict(flavour: Flavour, plan: &CfdPlan, tolerance: f64) -> FoamDict {
    let is_transient = flavour.transient();
    let mut dict = FoamDict::new();

    let mut momentum_fields: Vec<&str> = vec!["U"];
    momentum_fields.extend_from_slice(turbulence_fields(plan.turbulence));
    if flavour.compressible() {
        momentum_fields.push("h");
    }
    let momentum_key = momentum_key_regex(&momentum_fields, false);

    let mut solvers = FoamDict::new();
    solvers.set("p", pressure_solver(0.01));
    solvers.set(&momentum_key, momentum_solver(1e-8, 0.1));
    if is_transient {
        solvers.set("pFinal", pressure_solver(0.0));
        solvers.set(
            &momentum_key_regex(&momentum_fields, true),
            momentum_solver(1e-8, 0.0),
        );
    }
    dict.set("solvers", solvers);

    let mut residual_control = FoamDict::new();
    for field in solution_fields(plan) {
        residual_control.set(field, tolerance);
    }

    if is_transient {
        let pimple = dict.sub("PIMPLE");
        pimple
            .set("momentumPredictor", true)
            .set("nOuterCorrectors", 1_i64)
            .set("nCorrectors", 2_i64)
            .set("nNonOrthogonalCorrectors", 0_i64)
            .set("residualControl", residual_control);
        // M5-17: low-Mach v1 keeps OpenFOAM's transonic pressure algorithm off.
        if flavour.compressible() {
            pimple.set("transonic", false);
        }
    } else {
        let simple = dict.sub("SIMPLE");
        simple
            .set("nNonOrthogonalCorrectors", 0_i64)
            .set("consistent", true)
            .set("residualControl", residual_control);
        if flavour.compressible() {
            simple.set("transonic", false);
        }
        dict.set("relaxationFactors", relaxation_factors_dict());
    }
    dict
}

/// The solver-selection regex key of the momentum/turbulence/energy
/// solvers, e.g. `"(U|k|omega)"` and, for the PIMPLE final correctors,
/// `"(U|k|omega)Final"` — the ESI tutorial form: already quoted (an
/// [`is_quoted_key`](crate::foam_dict::is_quoted_key) string, rendered
/// verbatim). OpenFOAM matches these keys against the solved field names.
fn momentum_key_regex(fields: &[&str], with_final: bool) -> String {
    let pattern = fields.join("|");
    if with_final {
        format!("\"({pattern})Final\"")
    } else {
        format!("\"({pattern})\"")
    }
}

/// The GAMG `p` solver entry (motorBike): GaussSeidel smoother,
/// `tolerance 1e-7`, `relTol` as given (0.01 per corrector, 0 for the
/// final corrector).
fn pressure_solver(rel_tol: f64) -> FoamDict {
    let mut solver = FoamDict::new();
    solver
        .set("solver", "GAMG")
        .set("tolerance", 1e-7)
        .set("relTol", rel_tol)
        .set("smoother", "GaussSeidel")
        .set("nPreSweeps", 0_i64)
        .set("nPostSweeps", 2_i64)
        .set("cacheAgglomeration", true)
        .set("nCellsInCoarsestLevel", 10_i64)
        .set("agglomerator", "faceAreaPair")
        .set("mergeLevels", 1_i64);
    solver
}

/// The `smoothSolver` entry for `U`/`k`/`epsilon`/`omega`/`h`
/// (`symGaussSeidel` smoother, motorBike).
fn momentum_solver(tolerance: f64, rel_tol: f64) -> FoamDict {
    let mut solver = FoamDict::new();
    solver
        .set("solver", "smoothSolver")
        .set("smoother", "symGaussSeidel")
        .set("tolerance", tolerance)
        .set("relTol", rel_tol);
    solver
}

/// The steady relaxation factors (motorBike): `p 0.3`, `U 0.7`, all other
/// equations `0.7` via the `.*` regex key.
fn relaxation_factors_dict() -> FoamDict {
    let mut fields = FoamDict::new();
    fields.set("p", 0.3);
    let mut equations = FoamDict::new();
    equations.set("U", 0.7).set(".*", 0.7);
    let mut relaxation = FoamDict::new();
    relaxation.set("fields", fields).set("equations", equations);
    relaxation
}

// ---------------------------------------------------------------------------
// decomposeParDict
// ---------------------------------------------------------------------------

/// `system/decomposeParDict` body: `numberOfSubdomains` =
/// [`CfdPlan::processes`] and `method scotch` (scotch needs no manual
/// weights).
fn decompose_par_dict(plan: &CfdPlan) -> FoamDict {
    let mut dict = FoamDict::new();
    dict.set("numberOfSubdomains", i64::from(plan.processes))
        .set("method", "scotch");
    dict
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
    use fema_core::Aabb;

    /// Air-like resolved fluid (same as the fields/snappy fixtures).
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

    /// Neutral resolved reference quantities (moment centre at the part
    /// centre, flow +x, lift +z).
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

    /// The raw fixture-case TOML (reusable with extra sections).
    fn fixture_case_text() -> String {
        r#"
[case]
name = "m5_10"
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

[[bc]]
type = "pressure_outlet"
pressure = 0.0

[[bc]]
type = "wall"
group = "body"

[[bc]]
type = "symmetry"
group = "spoiler"
"#
        .to_owned()
    }

    /// External steady incompressible fixture case (the fields.rs
    /// fixture): air, kOmegaSST, velocity inlet 10 m/s, zero-gauge outlet,
    /// a `body` wall and a `spoiler` symmetry group.
    fn fixture_case() -> Case {
        Case::from_toml_str(&fixture_case_text()).expect("the test case TOML must parse")
    }

    /// A copy of [`fixture_case`] with an extra `[solver]` table.
    fn case_with_solver(toml_solver: &str) -> Case {
        Case::from_toml_str(&format!(
            "{}\n[solver]\n{toml_solver}\n",
            fixture_case_text()
        ))
        .expect("the [solver] fixture case must parse")
    }

    /// Transient fixture case (`[time]` present): end 1.0 s, step 0.002 s,
    /// CrankNicolson, write every 0.1 s, maxCo 0.5.
    fn transient_case() -> Case {
        Case::from_toml_str(&format!(
            "{}\n[time]\nend = 1.0\nstep = 0.002\nscheme = \"crank_nicolson\"\n\
             write_interval = 0.1\nmax_courant = 0.5\n",
            fixture_case_text()
        ))
        .expect("the transient fixture case must parse")
    }

    /// External steady simpleFoam plan (contracts §13 patch naming).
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

    /// Internal transient pimpleFoam plan: `background` box patch, grouped
    /// inlet, leftover `walls` patch.
    fn internal_plan() -> CfdPlan {
        let case = transient_case();
        CfdPlan {
            solver: "pimpleFoam",
            transient: true,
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

    /// Compressible steady fixture (rhoSimpleFoam, kEpsilon).
    fn rho_simple_plan() -> CfdPlan {
        CfdPlan {
            solver: "rhoSimpleFoam",
            compressible: true,
            turbulence: TurbulenceModel::KEpsilon,
            ..external_plan()
        }
    }

    /// Compressible transient fixture (rhoPimpleFoam, Realizable k–ε).
    fn rho_pimple_plan() -> CfdPlan {
        CfdPlan {
            solver: "rhoPimpleFoam",
            compressible: true,
            transient: true,
            turbulence: TurbulenceModel::RealizableKE,
            ..internal_plan()
        }
    }

    /// The files of the external fixture (the standard fixture).
    fn external_dicts() -> Vec<(String, FoamDict)> {
        let case = fixture_case();
        let plan = external_plan();
        system_dicts(&plan, &case).expect("the fixture plan generates system dicts")
    }

    /// The entry behind a dictionary (test helper).
    fn file<'a>(dicts: &'a [(String, FoamDict)], path: &str) -> &'a FoamDict {
        &dicts
            .iter()
            .find(|(name, _)| name == path)
            .unwrap_or_else(|| panic!("{path} is missing"))
            .1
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

    /// The integer behind an entry (test helper).
    fn int(dict: &FoamDict, key: &str) -> i64 {
        match value(dict, key) {
            FoamValue::Int(number) => *number,
            other => panic!("{key} must be an integer, got {other:?}"),
        }
    }

    /// The scalar behind an entry (test helper).
    fn num(dict: &FoamDict, key: &str) -> f64 {
        match value(dict, key) {
            FoamValue::Num(number) => *number,
            other => panic!("{key} must be a number, got {other:?}"),
        }
    }

    /// The boolean behind an entry (test helper).
    fn boolean(dict: &FoamDict, key: &str) -> bool {
        match value(dict, key) {
            FoamValue::Bool(value) => *value,
            other => panic!("{key} must be a boolean, got {other:?}"),
        }
    }

    /// The word behind an entry (test helper).
    fn word(dict: &FoamDict, key: &str) -> String {
        match value(dict, key) {
            FoamValue::Word(word) => word.clone(),
            other => panic!("{key} must be a word, got {other:?}"),
        }
    }

    /// The raw multi-token value behind an entry (test helper).
    fn raw(dict: &FoamDict, key: &str) -> String {
        match value(dict, key) {
            FoamValue::Raw(raw) => raw.clone(),
            other => panic!("{key} must be a raw value, got {other:?}"),
        }
    }

    /// The word list behind an entry (test helper).
    fn strings(dict: &FoamDict, key: &str) -> Vec<String> {
        match value(dict, key) {
            FoamValue::List(values) => values
                .iter()
                .map(|value| match value {
                    FoamValue::Word(word) | FoamValue::Str(word) => word.clone(),
                    other => panic!("list must contain words, got {other:?}"),
                })
                .collect(),
            other => panic!("{key} must be a list, got {other:?}"),
        }
    }

    /// The vector behind an entry (test helper).
    fn vector(dict: &FoamDict, key: &str) -> fema_core::Vec3 {
        match value(dict, key) {
            FoamValue::Vector(vector) => *vector,
            other => panic!("{key} must be a vector, got {other:?}"),
        }
    }

    /// Renders a body to the exact file the case writer would produce.
    fn rendered_file(path: &str, body: &FoamDict) -> String {
        let object = path.rsplit('/').next().unwrap_or_default();
        foam_file_checked("dictionary", object, Some("system"), body)
            .unwrap_or_else(|error| panic!("{path}: {error}"))
    }

    // --- file set & validity -------------------------------------------------

    /// Exactly `system/controlDict`, `system/fvSchemes`,
    /// `system/fvSolution`, `system/decomposeParDict` — always all four.
    #[test]
    fn system_dict_file_set() {
        let dicts = external_dicts();
        let paths = dicts
            .iter()
            .map(|(path, _)| path.as_str())
            .collect::<Vec<_>>();
        assert_eq!(
            paths,
            [
                "system/controlDict",
                "system/fvSchemes",
                "system/fvSolution",
                "system/decomposeParDict"
            ]
        );
    }

    /// Every dict of every solver flavour renders into a valid OpenFOAM
    /// dictionary (the same validation the case writer applies) — this is
    /// where the compound/regex keys of fvSchemes/fvSolution earn their
    /// keep.
    #[test]
    fn all_flavours_render_valid_openfoam_dictionaries() {
        let transient = transient_case();
        let plans = [
            (external_plan(), fixture_case()),
            (internal_plan(), transient),
            (rho_simple_plan(), fixture_case()),
            (rho_pimple_plan(), transient_case()),
        ];
        for (plan, case) in plans {
            for (path, body) in system_dicts(&plan, &case)
                .unwrap_or_else(|error| panic!("{}: {error}", plan.solver))
            {
                rendered_file(&path, &body);
            }
        }
    }

    // --- endTime semantics (acceptance criterion) -----------------------------

    /// Steady: `endTime` = `[solver] iterations` (iteration units) with
    /// `deltaT 1`, `writeControl timeStep`, `writeInterval = iterations/10`.
    #[test]
    fn steady_end_time_is_the_iteration_count() {
        let case = case_with_solver("iterations = 500");
        let dicts = system_dicts(&external_plan(), &case).expect("system dicts");
        let control = file(&dicts, "system/controlDict");

        assert_eq!(word(control, "application"), "simpleFoam");
        assert_eq!(word(control, "startFrom"), "latestTime");
        assert_eq!(word(control, "stopAt"), "endTime");
        assert_eq!(int(control, "endTime"), 500, "iterations as endTime");
        assert_eq!(int(control, "deltaT"), 1, "one unit per SIMPLE iteration");
        assert_eq!(word(control, "writeControl"), "timeStep");
        assert_eq!(int(control, "writeInterval"), 50, "one write per tenth");
    }

    /// Steady defaults: `[solver]` omitted → 1000 iterations, write every
    /// 100.
    #[test]
    fn steady_defaults() {
        let dicts = external_dicts();
        let control = file(&dicts, "system/controlDict");
        assert_eq!(int(control, "endTime"), 1000);
        assert_eq!(int(control, "writeInterval"), 100);
    }

    /// Transient: `endTime` = `[time] end`, `deltaT` = `[time] step`,
    /// `adjustableRunTime` writes, Courant adaptive stepping.
    #[test]
    fn transient_end_time_is_the_end_time() {
        let dicts = system_dicts(&internal_plan(), &transient_case()).expect("system dicts");
        let control = file(&dicts, "system/controlDict");

        assert_eq!(word(control, "application"), "pimpleFoam");
        assert!((num(control, "endTime") - 1.0).abs() < 1e-12);
        assert!((num(control, "deltaT") - 0.002).abs() < 1e-12);
        assert_eq!(word(control, "writeControl"), "adjustableRunTime");
        assert!((num(control, "writeInterval") - 0.1).abs() < 1e-12);
        assert!(boolean(control, "adjustTimeStep"));
        assert!((num(control, "maxCo") - 0.5).abs() < 1e-12);
        assert!((num(control, "maxDeltaT") - 0.002).abs() < 1e-12);
    }

    /// Transient without a `[time]` section is rejected (endTime/deltaT
    /// have no source).
    #[test]
    fn transient_without_time_section_is_rejected() {
        let error =
            system_dicts(&internal_plan(), &fixture_case()).expect_err("transient needs [time]");
        assert!(
            matches!(&error, CfdError::InvalidCase(message) if message.contains("[time]")),
            "unexpected error: {error}"
        );
    }

    /// Non-finite/non-positive `[solver]` and `[time]` values are rejected
    /// with the case path named.
    #[test]
    fn invalid_case_values_are_rejected_with_case_path_context() {
        // residual_tolerance.
        let case = case_with_solver("residual_tolerance = -1.0");
        let error = system_dicts(&external_plan(), &case).expect_err("must be rejected");
        assert!(
            matches!(&error, CfdError::InvalidCase(message)
                if message.contains("solver.residual_tolerance")),
            "unexpected error: {error}"
        );

        // iterations.
        let case = case_with_solver("iterations = 0");
        let error = system_dicts(&external_plan(), &case).expect_err("must be rejected");
        assert!(
            matches!(&error, CfdError::InvalidCase(message)
                if message.contains("solver.iterations")),
            "unexpected error: {error}"
        );

        // [time] end.
        let bad_time = Case::from_toml_str(&format!(
            "{}\n[time]\nend = 0.0\nstep = 0.002\n",
            fixture_case_text()
        ))
        .expect("case must parse");
        let error = system_dicts(&internal_plan(), &bad_time).expect_err("must be rejected");
        assert!(
            matches!(&error, CfdError::InvalidCase(message) if message.contains("time.end")),
            "unexpected error: {error}"
        );
    }

    // --- flavour & error handling ---------------------------------------------

    /// A plan whose `solver` name contradicts its flags is rejected.
    #[test]
    fn inconsistent_flavour_is_rejected() {
        let case = fixture_case();
        let mut plan = external_plan();
        plan.solver = "simpleFoam";
        plan.transient = true;
        let error = system_dicts(&plan, &case).expect_err("must be rejected");
        assert!(
            matches!(&error, CfdError::InvalidPlan(message)
                if message.contains("plan.solver 'simpleFoam'") && message.contains("transient")),
            "unexpected error: {error}"
        );

        plan.solver = "someFoam";
        plan.transient = false;
        let error = system_dicts(&plan, &case).expect_err("must be rejected");
        assert!(
            matches!(&error, CfdError::InvalidPlan(message) if message.contains("someFoam")),
            "unexpected error: {error}"
        );
    }

    /// A case without `[cfd]` is rejected.
    #[test]
    fn case_without_cfd_section_is_rejected() {
        let bare = Case::from_toml_str(
            r#"
[case]
name = "bare"
analysis = "structural.static"

[geometry]
file = "part.step"
"#,
        )
        .expect("case must parse");
        let error = system_dicts(&external_plan(), &bare).expect_err("must be rejected");
        assert!(
            matches!(&error, CfdError::InvalidCase(message) if message.contains("[cfd]")),
            "unexpected error: {error}"
        );
    }

    // --- residuals & residualControl (log-parser consistency) ------------------

    /// `residualControl` carries `[solver] residual_tolerance` for every
    /// solution field of the flavour.
    #[test]
    fn residual_control_covers_all_solution_fields() {
        let case = case_with_solver("residual_tolerance = 1e-4");
        let dicts = system_dicts(&external_plan(), &case).expect("system dicts");
        let solution = file(&dicts, "system/fvSolution");
        let simple = sub(solution, "SIMPLE");
        let residual_control = sub(simple, "residualControl");

        assert!((num(residual_control, "p") - 1e-4).abs() < 1e-18);
        assert!((num(residual_control, "U") - 1e-4).abs() < 1e-18);
        assert!((num(residual_control, "k") - 1e-4).abs() < 1e-18);
        assert!((num(residual_control, "omega") - 1e-4).abs() < 1e-18);
        assert!(
            residual_control.entries.len() == 4,
            "exactly U, p, k, omega: {residual_control:?}"
        );
        // The SIMPLE block also keeps the SIMPLEC switch and orthogonality
        // correctors.
        assert!(boolean(simple, "consistent"));
        assert_eq!(int(simple, "nNonOrthogonalCorrectors"), 0);
    }

    /// Compressible `residualControl` adds the energy field `h` (M5-07
    /// `sensibleEnthalpy`).
    #[test]
    fn compressible_residual_control_includes_enthalpy() {
        let dicts = system_dicts(&rho_simple_plan(), &fixture_case()).expect("system dicts");
        let solution = file(&dicts, "system/fvSolution");
        let residual_control = sub(sub(solution, "SIMPLE"), "residualControl");
        let names: Vec<&str> = residual_control
            .entries
            .iter()
            .map(|(name, _)| name.as_str())
            .collect();
        assert_eq!(names, ["U", "p", "h", "k", "epsilon"]);
    }

    /// CONSISTENCY with the M5-11 log parser: every `residualControl`
    /// field is either a scalar the parser records verbatim or the vector
    /// `U` whose components the parser records as `Ux`/`Uy`/`Uz`. Pinned
    /// against the committed solver-log fixtures.
    #[test]
    fn residual_control_matches_the_log_parser_field_names() {
        // The simpleFoam fixture log solves k–ε; the pimpleFoam one k–ω.
        let mut kepsilon_plan = external_plan();
        kepsilon_plan.turbulence = TurbulenceModel::KEpsilon;
        let fixtures = [
            ("solver-log-simplefoam.txt", kepsilon_plan),
            ("solver-log-pimplefoam.txt", internal_plan()),
        ];
        for (fixture, plan) in fixtures {
            let text = std::fs::read_to_string(
                std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
                    .join("tests/fixtures")
                    .join(fixture),
            )
            .unwrap_or_else(|error| panic!("{fixture}: {error}"));
            let log = crate::log_parser::parse_solver_log(&text);
            let parsed: Vec<String> = log
                .residual_history
                .last()
                .map(|(_, fields)| fields.iter().map(|(field, _)| field.clone()).collect())
                .unwrap_or_default();

            // Map the monitored solution fields onto parser component
            // names: `U` → {Ux, Uy, Uz}; scalars verbatim.
            let monitored: Vec<String> = solution_fields(&plan)
                .iter()
                .flat_map(|field| match *field {
                    "U" => vec!["Ux".to_owned(), "Uy".to_owned(), "Uz".to_owned()],
                    other => vec![other.to_owned()],
                })
                .collect();
            for field in &monitored {
                assert!(
                    parsed.contains(field),
                    "{fixture}: monitored field '{field}' is not recorded by the \
                     log parser (parsed: {parsed:?})"
                );
            }
            // And the parser never records a field outside the monitored
            // set for these runs.
            let unmonitored: Vec<&String> = parsed
                .iter()
                .filter(|field| !monitored.contains(field))
                .collect();
            assert!(
                unmonitored.is_empty(),
                "{fixture}: the log parser records unmonitored fields {unmonitored:?}"
            );
        }
    }

    /// Laminar: no turbulence scalars in residualControl or the FO field
    /// lists.
    #[test]
    fn laminar_monitors_only_u_and_p() {
        let case = fixture_case();
        let mut plan = external_plan();
        plan.turbulence = TurbulenceModel::Laminar;
        assert_eq!(solution_fields(&plan), vec!["U", "p"]);

        let dicts = system_dicts(&plan, &case).expect("system dicts");
        let residuals = sub(file(&dicts, "system/controlDict"), "functions");
        assert_eq!(
            strings(sub(residuals, "residuals"), "fields"),
            vec!["U", "p"]
        );

        let div = sub(file(&dicts, "system/fvSchemes"), "divSchemes");
        assert!(
            !div.entries.iter().any(|(name, _)| name.contains("phi,k")),
            "laminar must not carry turbulence div schemes: {div:?}"
        );
    }

    // --- functions block --------------------------------------------------------

    /// `forces` patches = every wall-kind patch (`part` + wall groups), the
    /// moment centre is the plan reference centre, `rhoInf` = fluid ρ and
    /// the coefficient inputs come from the resolved reference.
    #[test]
    fn forces_patches_and_reference_quantities() {
        let dicts = external_dicts();
        let control = file(&dicts, "system/controlDict");
        let forces = sub(sub(control, "functions"), "forces");

        assert_eq!(word(forces, "type"), "forces");
        assert_eq!(word(forces, "rho"), "rhoInf");
        assert!((num(forces, "rhoInf") - 1.2).abs() < 1e-12);
        assert_eq!(vector(forces, "CofR"), [0.5, 0.5, 0.5]);
        assert_eq!(
            strings(forces, "patches"),
            vec!["body", "part"],
            "every PatchKind::Wall patch, in patch order"
        );
        assert_eq!(vector(forces, "dragDir"), [1.0, 0.0, 0.0]);
        assert_eq!(vector(forces, "liftDir"), [0.0, 0.0, 1.0]);
        assert!((num(forces, "magUInf") - 10.0).abs() < 1e-12);
        assert!((num(forces, "lRef") - 1.0).abs() < 1e-12);
        assert!((num(forces, "Aref") - 1.0).abs() < 1e-12);
        assert_eq!(word(forces, "writeControl"), "timeStep");
        assert_eq!(int(forces, "writeInterval"), 1);

        // forceCoeffs (M5-12 additive extension): same patches and
        // reference quantities, but `type forceCoeffs`.
        let coeffs = sub(sub(control, "functions"), "forceCoeffs");
        assert_eq!(word(coeffs, "type"), "forceCoeffs");
        assert_eq!(
            strings(coeffs, "patches"),
            vec!["body", "part"],
            "same wall patches as the forces object"
        );
        assert_eq!(vector(coeffs, "CofR"), [0.5, 0.5, 0.5]);
        assert_eq!(vector(coeffs, "dragDir"), [1.0, 0.0, 0.0]);
        assert_eq!(vector(coeffs, "liftDir"), [0.0, 0.0, 1.0]);
        assert!((num(coeffs, "magUInf") - 10.0).abs() < 1e-12);
        assert!((num(coeffs, "lRef") - 1.0).abs() < 1e-12);
        assert!((num(coeffs, "Aref") - 1.0).abs() < 1e-12);

        // Internal flow: the leftover `walls` patch joins the forces list.
        let dicts = system_dicts(&internal_plan(), &transient_case()).expect("system dicts");
        let control = file(&dicts, "system/controlDict");
        let forces = sub(sub(control, "functions"), "forces");
        assert_eq!(strings(forces, "patches"), vec!["walls"]);
        let coeffs = sub(sub(control, "functions"), "forceCoeffs");
        assert_eq!(strings(coeffs, "patches"), vec!["walls"]);
    }

    /// No wall patches → no `forces` block (with a warning), but the other
    /// function objects remain.
    #[test]
    fn forces_are_omitted_without_wall_patches() {
        let case = fixture_case();
        let mut plan = external_plan();
        plan.patches.retain(|patch| patch.kind != PatchKind::Wall);
        let dicts = system_dicts(&plan, &case).expect("system dicts");
        let functions = sub(file(&dicts, "system/controlDict"), "functions");
        assert!(
            !functions.entries.iter().any(|(name, _)| name == "forces"),
            "no walls → no forces object: {functions:?}"
        );
        assert!(
            !functions
                .entries
                .iter()
                .any(|(name, _)| name == "forceCoeffs"),
            "no walls → no forceCoeffs object: {functions:?}"
        );
        for object in ["residuals", "yPlus", "fieldMinMax"] {
            assert!(
                functions.entries.iter().any(|(name, _)| name == object),
                "{object} must remain"
            );
        }
    }

    /// A non-finite force reference value is rejected with plan context.
    #[test]
    fn invalid_force_reference_is_rejected() {
        let case = fixture_case();
        let mut plan = external_plan();
        plan.reference.velocity = f64::NAN;
        let error = system_dicts(&plan, &case).expect_err("must be rejected");
        assert!(
            matches!(&error, CfdError::InvalidPlan(message)
                if message.contains("reference.velocity")),
            "unexpected error: {error}"
        );
    }

    // --- fvSchemes ---------------------------------------------------------------

    /// Steady schemes: `steadyState` ddt, bounded convection, limitedLinear
    /// turbulence scalars, `nuEff` viscous term.
    #[test]
    fn steady_schemes() {
        let dicts = external_dicts();
        let schemes = file(&dicts, "system/fvSchemes");
        assert_eq!(word(sub(schemes, "ddtSchemes"), "default"), "steadyState");

        let div = sub(schemes, "divSchemes");
        assert_eq!(word(div, "default"), "none");
        assert_eq!(raw(div, "div(phi,U)"), "bounded Gauss linearUpwind grad(U)");
        assert_eq!(raw(div, "div(phi,k)"), "bounded Gauss limitedLinear 1");
        assert_eq!(raw(div, "div(phi,omega)"), "bounded Gauss limitedLinear 1");
        assert!(
            div.entries
                .iter()
                .any(|(name, _)| name == "div((nuEff*dev2(T(grad(U)))))"),
            "incompressible viscous term: {div:?}"
        );
        assert!(
            !div.entries.iter().any(|(name, _)| name == "div(phi,h)"),
            "incompressible runs solve no enthalpy equation"
        );

        assert_eq!(
            raw(sub(schemes, "gradSchemes"), "grad(U)"),
            "cellLimited Gauss linear 1"
        );
        assert_eq!(
            raw(sub(schemes, "laplacianSchemes"), "default"),
            "Gauss linear corrected"
        );
        assert_eq!(word(sub(schemes, "snGradSchemes"), "default"), "corrected");
    }

    /// Transient schemes: `Euler` (backward_euler) / `CrankNicolson` from
    /// `[time] scheme`, unbounded convection.
    #[test]
    fn transient_schemes_follow_the_time_scheme() {
        let dicts = system_dicts(&internal_plan(), &transient_case()).expect("system dicts");
        let schemes = file(&dicts, "system/fvSchemes");
        assert_eq!(word(sub(schemes, "ddtSchemes"), "default"), "CrankNicolson");
        let div = sub(schemes, "divSchemes");
        assert_eq!(raw(div, "div(phi,U)"), "Gauss linearUpwind grad(U)");

        // backward_euler (the schema default) → Euler.
        let euler_case = Case::from_toml_str(&format!(
            "{}\n[time]\nend = 1.0\nstep = 0.002\n",
            fixture_case_text()
        ))
        .expect("case must parse");
        let dicts = system_dicts(&internal_plan(), &euler_case).expect("system dicts");
        let schemes = file(&dicts, "system/fvSchemes");
        assert_eq!(word(sub(schemes, "ddtSchemes"), "default"), "Euler");
    }

    /// Compressible schemes: `muEff` viscous term, enthalpy and pressure
    /// flux terms, `grad(rho)`.
    #[test]
    fn compressible_schemes() {
        let dicts = system_dicts(&rho_simple_plan(), &fixture_case()).expect("system dicts");
        let schemes = file(&dicts, "system/fvSchemes");
        let div = sub(schemes, "divSchemes");
        for key in [
            "div(phi,h)",
            "div(phi,K)",
            "div(phid,p)",
            "div((muEff*dev2(T(grad(U)))))",
        ] {
            assert!(
                div.entries.iter().any(|(name, _)| name == key),
                "compressible runs need {key}: {div:?}"
            );
        }
        assert_eq!(
            raw(div, "div(phi,epsilon)"),
            "bounded Gauss limitedLinear 1"
        );
        let grads = sub(schemes, "gradSchemes");
        assert!(grads.entries.iter().any(|(name, _)| name == "grad(rho)"));
    }

    // --- fvSolution --------------------------------------------------------------

    /// fvSolution solver entries: GAMG `p` (GaussSeidel, tol 1e-7), smooth
    /// solver for the momentum/turbulence regex, PIMPLE block for
    /// transient runs with the `*Final` entries and nCorrectors 2.
    #[test]
    fn fv_solution_solver_entries() {
        let dicts = external_dicts();
        let solution = file(&dicts, "system/fvSolution");
        let solvers = sub(solution, "solvers");
        let p = sub(solvers, "p");
        assert_eq!(word(p, "solver"), "GAMG");
        assert!((num(p, "tolerance") - 1e-7).abs() < 1e-18);
        assert_eq!(word(p, "smoother"), "GaussSeidel");
        assert!((num(p, "relTol") - 0.01).abs() < 1e-12);

        let momentum = sub(solvers, "\"(U|k|omega)\"");
        assert_eq!(word(momentum, "solver"), "smoothSolver");
        assert_eq!(word(momentum, "smoother"), "symGaussSeidel");
        assert!((num(momentum, "tolerance") - 1e-8).abs() < 1e-18);

        // No `Final` entries for steady runs.
        assert!(
            !solvers
                .entries
                .iter()
                .any(|(name, _)| name.contains("Final"))
        );

        // Transient: PIMPLE with nOuterCorrectors 1, nCorrectors 2, Final
        // entries with relTol 0.
        let dicts = system_dicts(&internal_plan(), &transient_case()).expect("system dicts");
        let solution = file(&dicts, "system/fvSolution");
        let pimple = sub(solution, "PIMPLE");
        assert_eq!(int(pimple, "nOuterCorrectors"), 1);
        assert_eq!(int(pimple, "nCorrectors"), 2);
        assert!(boolean(pimple, "momentumPredictor"));
        let solvers = sub(solution, "solvers");
        let p_final = sub(solvers, "pFinal");
        assert!((num(p_final, "relTol") - 0.0).abs() < 1e-18);
        let momentum_final = sub(solvers, "\"(U|k|omega)Final\"");
        assert!((num(momentum_final, "relTol") - 0.0).abs() < 1e-18);

        // Steady runs carry relaxation factors, transient runs do not.
        let dicts = external_dicts();
        let steady_solution = file(&dicts, "system/fvSolution");
        let relaxation = sub(steady_solution, "relaxationFactors");
        assert!((num(sub(relaxation, "fields"), "p") - 0.3).abs() < 1e-12);
        assert!((num(sub(relaxation, "equations"), ".*") - 0.7).abs() < 1e-12);
        assert!(
            !solution
                .entries
                .iter()
                .any(|(name, _)| name == "relaxationFactors"),
            "transient runs carry no relaxation factors: {solution:?}"
        );
    }

    // --- decomposeParDict ----------------------------------------------------------

    /// `numberOfSubdomains` = `plan.processes`, `method scotch`.
    #[test]
    fn decompose_par_dict_carries_the_process_count() {
        let case = fixture_case();
        let mut plan = external_plan();
        plan.processes = 4;
        let dicts = system_dicts(&plan, &case).expect("system dicts");
        let decompose = file(&dicts, "system/decomposeParDict");
        assert_eq!(int(decompose, "numberOfSubdomains"), 4);
        assert_eq!(word(decompose, "method"), "scotch");
    }

    // --- snapshots -------------------------------------------------------------------

    /// Full controlDict snapshot: simpleFoam external (kOmegaSST).
    #[test]
    fn simplefoam_external_control_dict_snapshot() {
        let dicts = external_dicts();
        let (path, body) = dicts
            .iter()
            .find(|(path, _)| path == "system/controlDict")
            .unwrap();
        insta::assert_snapshot!(rendered_file(path, body));
    }

    /// Full fvSchemes snapshot: simpleFoam external (kOmegaSST).
    #[test]
    fn simplefoam_external_fv_schemes_snapshot() {
        let dicts = external_dicts();
        let (path, body) = dicts
            .iter()
            .find(|(path, _)| path == "system/fvSchemes")
            .unwrap();
        insta::assert_snapshot!(rendered_file(path, body));
    }

    /// Full fvSolution snapshot: simpleFoam external (kOmegaSST).
    #[test]
    fn simplefoam_external_fv_solution_snapshot() {
        let dicts = external_dicts();
        let (path, body) = dicts
            .iter()
            .find(|(path, _)| path == "system/fvSolution")
            .unwrap();
        insta::assert_snapshot!(rendered_file(path, body));
    }

    /// Full decomposeParDict snapshot (2 processes).
    #[test]
    fn decompose_par_dict_snapshot() {
        let case = fixture_case();
        let mut plan = external_plan();
        plan.processes = 2;
        let dicts = system_dicts(&plan, &case).expect("system dicts");
        let (path, body) = dicts
            .iter()
            .find(|(path, _)| path == "system/decomposeParDict")
            .unwrap();
        insta::assert_snapshot!(rendered_file(path, body));
    }

    /// pimpleFoam internal controlDict snapshot (CrankNicolson, maxCo).
    #[test]
    fn pimplefoam_internal_control_dict_snapshot() {
        let dicts = system_dicts(&internal_plan(), &transient_case()).expect("system dicts");
        let (path, body) = dicts
            .iter()
            .find(|(path, _)| path == "system/controlDict")
            .unwrap();
        insta::assert_snapshot!(rendered_file(path, body));
    }

    /// pimpleFoam internal fvSolution snapshot (PIMPLE block, Final
    /// entries).
    #[test]
    fn pimplefoam_internal_fv_solution_snapshot() {
        let dicts = system_dicts(&internal_plan(), &transient_case()).expect("system dicts");
        let (path, body) = dicts
            .iter()
            .find(|(path, _)| path == "system/fvSolution")
            .unwrap();
        insta::assert_snapshot!(rendered_file(path, body));
    }

    /// rhoSimpleFoam controlDict snapshot (compressible steady, kEpsilon).
    #[test]
    fn rho_simplefoam_control_dict_snapshot() {
        let dicts = system_dicts(&rho_simple_plan(), &fixture_case()).expect("system dicts");
        let (path, body) = dicts
            .iter()
            .find(|(path, _)| path == "system/controlDict")
            .unwrap();
        insta::assert_snapshot!(rendered_file(path, body));
    }

    /// rhoSimpleFoam fvSchemes snapshot (compressible steady).
    #[test]
    fn rho_simplefoam_fv_schemes_snapshot() {
        let dicts = system_dicts(&rho_simple_plan(), &fixture_case()).expect("system dicts");
        let (path, body) = dicts
            .iter()
            .find(|(path, _)| path == "system/fvSchemes")
            .unwrap();
        insta::assert_snapshot!(rendered_file(path, body));
    }

    /// rhoPimpleFoam fvSolution snapshot (compressible transient,
    /// Realizable k–ε).
    #[test]
    fn rho_pimplefoam_fv_solution_snapshot() {
        let dicts = system_dicts(&rho_pimple_plan(), &transient_case()).expect("system dicts");
        let (path, body) = dicts
            .iter()
            .find(|(path, _)| path == "system/fvSolution")
            .unwrap();
        insta::assert_snapshot!(rendered_file(path, body));
    }

    // --- gated OpenFOAM smoke ----------------------------------------------------------

    /// The four generated `system/` dictionaries pass `foamDictionary`
    /// sanity (`-expand` reads them back without parse errors). Only run
    /// with `--features test-openfoam` (same gating as M5-01's parity
    /// test); it *fails* — it does not skip — when OpenFOAM is missing.
    #[test]
    #[cfg_attr(
        not(feature = "test-openfoam"),
        ignore = "requires openfoam: enable feature test-openfoam"
    )]
    fn generated_system_dicts_pass_foam_dictionary() {
        use fema_core::{RunContext, ToolPaths};

        let _ = fema_testkit::require_tool(fema_core::Tool::OpenFoam);
        let env = crate::env::discover(&ToolPaths::detect())
            .expect("OpenFOAM must be discoverable after require_tool succeeded");
        let ctx = RunContext::new_silent();
        let dir = tempfile::tempdir().unwrap();
        let system_dir = dir.path().join("system");
        std::fs::create_dir_all(&system_dir).unwrap();

        for (path, body) in system_dicts(&external_plan(), &fixture_case())
            .expect("the fixture plan generates system dicts")
        {
            let full = dir.path().join(&path);
            std::fs::write(&full, rendered_file(&path, &body)).unwrap();

            let cmd = format!("foamDictionary {} -expand", full.display());
            let out = crate::env::run_cmd(&env, dir.path(), &cmd, &ctx)
                .unwrap_or_else(|error| panic!("{path}: foamDictionary failed: {error}"));
            assert_eq!(
                out.status_code,
                Some(0),
                "{path} must parse cleanly: {:?}",
                out.stderr_tail
            );
        }
    }

    /// The documented defaults (contracts §5 schema docs) and interval
    /// helpers.
    #[test]
    fn documented_defaults_and_intervals() {
        assert_eq!(DEFAULT_ITERATIONS, 1000);
        assert!((DEFAULT_RESIDUAL_TOLERANCE - 1e-5).abs() < 1e-18);
        assert_eq!(steady_write_interval(1000), 100);
        assert_eq!(steady_write_interval(5), 1);
        assert_eq!(default_write_interval_steps(1.0, 0.002), 25, "⌈500/20⌉");
        assert_eq!(default_write_interval_steps(0.001, 0.002), 1, "at least 1");
    }
}
