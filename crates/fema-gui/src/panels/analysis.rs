//! Analysis & solver settings panel — task M4-15.
//!
//! Edits `[case] analysis` and the per-kind sub-tables of
//! [`AppState::case`] in place: the analysis-kind dropdown, the modal
//! (`[modal]`), transient (`[time]`) and CFD (`[cfd]`) sub-forms, and the
//! `[solver]` knobs. Switching the analysis kind **keeps** groups and
//! materials (they are shared across physics) and keeps BC/load entries —
//! entries that no longer apply are listed as an inline note
//! ([`inapplicable_entries`]) instead of being deleted.
//!
//! Numeric editing happens directly on the case struct (the serde types of
//! M0-06); every mutation sets [`AppState::dirty`], and analysis settings do
//! not affect the scene, so `scene_version` is never bumped here.
//!
//! Live validation: every mutation re-runs [`Case::validate`] via the M4-12
//! [`crate::panels::materials::refresh_validation`] hook; the diagnostics
//! whose path is `case.*`/`modal*`/`time*`/`solver*`/`cfd*` are shown inline
//! ([`panel_diagnostics`]). Per-entry `bc[i]`/`load[i]` findings are the job
//! of the BC/load and validation panels.
//!
//! Documented deviations / notes:
//! - **`[modal] free_free` is editable.** The additive M2-03 schema field
//!   (contracts §5 `ModalSpec::free_free`) is a checkbox in the modal
//!   section: `true` builds the eigenmodel without supports (rigid modes
//!   near 0 Hz), and it is omitted from TOML when false. The schema
//!   default is false; [`set_modal_fields`] preserves an existing value
//!   while [`set_modal_free_free`] changes it.
//! - **`[time] output_times` exists** in the M0-06 schema (with the
//!   `output_every` fallback), so the additive-schema note of the task does
//!   not apply.
//! - **"Every N steps" helper.** The editor keeps explicit `output_times`;
//!   the helper ([`expand_every_n`] + [`apply_every_n`]) expands "every N
//!   steps up to end" into that explicit list. The schema's `output_every`
//!   key (used when `output_times` is empty) is left untouched by the panel
//!   and preserved for loaded cases.
//! - **Transient sub-form scope.** `[time] end/step` and the output-times
//!   editor show for every transient kind (`thermal.transient` and the
//!   transient CFD kinds); `scheme` and `initial_temperature` are thermal
//!   integration options and show for `thermal.transient` only; the CFD
//!   `write_interval`/`max_courant` keys show in the CFD section.
//! - **CFD options.** All eight analysis kinds are selectable here; this
//!   panel edits the `[cfd]` settings, while CFD validation, the Run CFD job
//!   and the residual plot live in [`crate::panels::cfd`] (M5-19). For CFD
//!   analyses the tree-selection property host shows both panels together.
//! - **Run wiring.** The **Solve…** / **Report…** buttons start
//!   [`JobKind::Solve`] / [`JobKind::Report`] background jobs on the saved
//!   case file through the shared job system ([`crate::jobs`]), exactly like
//!   the mesh and CFD panels. Blocked buttons explain why (busy job slot,
//!   unsaved document, unsaved edits) through the
//!   [`solve_run_blocker`]/[`report_run_blocker`] pattern.
//! - **Property panel docking.** This panel is mounted by the
//!   tree-selection-driven host in [`crate::panels::properties`] (W10-1): it
//!   opens when the model tree's Analysis item is selected (and the CFD
//!   panel follows for CFD analysis kinds). All helpers remain pub and
//!   headlessly testable.

use egui::Ui;
use egui::emath::Numeric;

use fema_core::case::{
    AnalysisKind, Case, CfdMeshSpec, CfdSpec, Diagnostic, DomainSpec, FlowType, FluidProperties,
    ModalSpec, Physics, ReferenceSpec, RefinementRegion, Severity, SolverMethod, TimeScheme,
    TimeSpec, TurbulenceModel, ValidationReport,
};
use fema_core::ids::Vec3;
use fema_core::progress::LogLevel;

use fema_pipeline::RunOptions;

use crate::jobs::{self, JobKind};
use crate::panels::common::{self, combo, diagnostic_line, drag};
use crate::panels::materials::refresh_validation;
use crate::state::AppState;

// ---------------------------------------------------------------------------
// Documented editing defaults (shown in tooltips / used by ＋ buttons)
// ---------------------------------------------------------------------------

/// Modal modes when `[modal]` is added (the schema default, contracts §5).
const DEFAULT_MODAL_MODES: usize = 6;

/// Eigen residual tolerance when `[modal]` is added (the schema default).
const DEFAULT_MODAL_TOLERANCE: f64 = 1.0e-8;

/// `shift_hz` value when the optional shift field is added.
const DEFAULT_SHIFT_HZ: f64 = 1.0;

/// `[time] end` when the table is added.
const DEFAULT_TIME_END: f64 = 1.0;

/// `[time] step` when the table is added.
const DEFAULT_TIME_STEP: f64 = 0.01;

/// `initial_temperature` [K] when the field is added (20 °C).
const DEFAULT_INITIAL_TEMPERATURE: f64 = 293.15;

/// `[cfd.mesh] background_size` [m] when `[cfd]` is added.
const DEFAULT_BACKGROUND_SIZE: f64 = 0.1;

/// `[cfd.mesh] surface_level` (min, max) when `[cfd]` is added.
const DEFAULT_SURFACE_LEVEL: [u32; 2] = [0, 2];

/// `[cfd.mesh] layers` when `[cfd]` is added.
const DEFAULT_LAYERS: u32 = 1;

/// `[cfd.mesh] expansion_ratio` when `[cfd]` is added (the schema default).
const DEFAULT_EXPANSION_RATIO: f64 = 1.2;

/// `[cfd.mesh] first_layer_thickness` [m] when the field is added.
const DEFAULT_FIRST_LAYER_THICKNESS: f64 = 0.001;

/// `[cfd.domain]` padding [m] on each side when `[cfd]` is added (external
/// flow requires the table; the user edits the values for the part size).
const DEFAULT_DOMAIN_PADDING: f64 = 1.0;

/// Custom fluid density [kg/m³] when `fluid = "custom"` is picked (air at
/// ~20 °C, 1 atm).
const DEFAULT_FLUID_DENSITY: f64 = 1.2;

/// Custom fluid kinematic viscosity [m²/s] when `fluid = "custom"` is picked.
const DEFAULT_FLUID_KINEMATIC_VISCOSITY: f64 = 1.5e-5;

/// Defensive cap for the "every N steps" expansion (a pathological
/// `step ≪ end` must not build an unbounded vector).
const MAX_OUTPUT_TIMES: usize = 1_000_000;

/// DragValue speeds for the numeric fields.
const SPEED_TIME: f64 = 0.05;
const SPEED_TEMPERATURE: f64 = 1.0;
const SPEED_SIZE: f64 = 0.01;
const SPEED_PADDING: f64 = 0.1;
const SPEED_DENSITY: f64 = 0.1;
const SPEED_VISCOSITY: f64 = 1.0e-6;
const SPEED_COUNT: f64 = 1.0;
const SPEED_TOLERANCE: f64 = 1.0e-9;
const SPEED_PRESSURE: f64 = 1000.0;
const SPEED_AREA: f64 = 0.1;
const SPEED_VELOCITY: f64 = 0.5;

// ---------------------------------------------------------------------------
// Pure helpers (no egui; covered by unit tests)
// ---------------------------------------------------------------------------

/// Switches the analysis kind in `[case] analysis`. Groups and materials are
/// kept (shared across physics); BC/load entries are **kept** too — the ones
/// that no longer apply are reported by [`inapplicable_entries`] and shown
/// as an inline note. Switching does not touch the scene.
pub fn switch_analysis_kind(state: &mut AppState, kind: AnalysisKind) {
    if state.case.case.analysis == kind {
        return;
    }
    state.case.case.analysis = kind;
    state.dirty = true;
    refresh_validation(state);
}

/// The BC/load entries of `case` that would **not** apply under `new_kind`:
/// every entry whose physics differs from the new analysis (structural vs
/// thermal vs CFD), plus the loads a modal analysis ignores (they do not
/// affect eigenmodes). Entries are listed, never deleted (the task's
/// "inline note, not deletion" rule).
#[must_use]
pub fn inapplicable_entries(case: &Case, new_kind: AnalysisKind) -> Vec<String> {
    let physics = new_kind.physics();
    let mut entries = Vec::new();
    for (i, bc) in case.bcs.iter().enumerate() {
        if bc.physics() != physics {
            entries.push(format!(
                "bc[{i}]: {} ({}, does not apply to {})",
                bc.type_name(),
                physics_name(bc.physics()),
                new_kind.as_str()
            ));
        }
    }
    for (i, load) in case.loads.iter().enumerate() {
        if load.physics() != physics {
            entries.push(format!(
                "load[{i}]: {} ({}, does not apply to {})",
                load.type_name(),
                physics_name(load.physics()),
                new_kind.as_str()
            ));
        } else if new_kind == AnalysisKind::StructuralModal {
            entries.push(format!(
                "load[{i}]: {} (ignored in a modal analysis)",
                load.type_name()
            ));
        }
    }
    entries
}

/// Human-readable physics label for the inapplicability notes.
#[must_use]
fn physics_name(physics: Physics) -> &'static str {
    match physics {
        Physics::Structural => "structural",
        Physics::Thermal => "thermal",
        Physics::Cfd => "cfd",
    }
}

/// Sets all `[modal]` numeric fields at once, creating the table if absent.
/// `modes` is clamped to ≥ 1. An existing `free_free` flag is preserved
/// (schema default false when the table is created); change it through
/// [`set_modal_free_free`] or the modal-section checkbox.
pub fn set_modal_fields(state: &mut AppState, modes: usize, shift_hz: Option<f64>, tolerance: f64) {
    let free_free = state.case.modal.as_ref().is_some_and(|spec| spec.free_free);
    let spec = state.case.modal.get_or_insert(ModalSpec {
        modes: DEFAULT_MODAL_MODES,
        shift_hz: None,
        tolerance: DEFAULT_MODAL_TOLERANCE,
        free_free,
    });
    spec.modes = modes.max(1);
    spec.shift_hz = shift_hz;
    spec.tolerance = tolerance;
    spec.free_free = free_free;
    state.dirty = true;
    refresh_validation(state);
}

/// Sets `[modal] free_free` (supportless eigenmodel, additive M2-03 schema
/// field), creating the `[modal]` table with defaults if absent. The modal
/// section's checkbox edits the same flag.
pub fn set_modal_free_free(state: &mut AppState, free_free: bool) {
    let spec = state.case.modal.get_or_insert(ModalSpec {
        modes: DEFAULT_MODAL_MODES,
        shift_hz: None,
        tolerance: DEFAULT_MODAL_TOLERANCE,
        free_free,
    });
    spec.free_free = free_free;
    state.dirty = true;
    refresh_validation(state);
}

/// Sets the core `[time]` fields at once, creating the table if absent.
/// Covers every transient kind; `initial_temperature` is only meaningful for
/// `thermal.transient` (the caller passes `None` for CFD).
pub fn set_transient_fields(
    state: &mut AppState,
    end: f64,
    step: f64,
    scheme: TimeScheme,
    initial_temperature: Option<f64>,
) {
    let spec = state.case.time.get_or_insert_with(|| TimeSpec {
        initial_temperature: None,
        end: DEFAULT_TIME_END,
        step: DEFAULT_TIME_STEP,
        scheme: TimeScheme::BackwardEuler,
        output_times: Vec::new(),
        output_every: None,
        write_interval: None,
        max_courant: None,
    });
    spec.end = end;
    spec.step = step;
    spec.scheme = scheme;
    spec.initial_temperature = initial_temperature;
    state.dirty = true;
    refresh_validation(state);
}

/// Replaces the explicit `[time] output_times` list. A no-op when the case
/// has no `[time]` table (create it with [`set_transient_fields`] first).
pub fn set_output_times(state: &mut AppState, times: Vec<f64>) {
    let Some(time) = state.case.time.as_mut() else {
        return;
    };
    time.output_times = times;
    state.dirty = true;
    refresh_validation(state);
}

/// Expands "snapshot every `n` steps up to `end`" into explicit times:
/// `n·step, 2n·step, … ≤ end` (`t = 0` is always included by the schema, so
/// it is not in the list — validation wants times in `(0, end]`). Returns an
/// empty list for `n = 0` or non-positive / ill-finite inputs.
#[must_use]
pub fn expand_every_n(end: f64, step: f64, n: u32) -> Vec<f64> {
    if n == 0 || !is_usable(step) || !is_usable(end) {
        return Vec::new();
    }
    let stride = f64::from(n) * step;
    let mut times = Vec::new();
    for k in 1..=u32::MAX {
        let t = f64::from(k) * stride;
        if !is_usable(t) || t > end || times.len() >= MAX_OUTPUT_TIMES {
            break;
        }
        times.push(t);
    }
    times
}

/// `v` is finite and > 0 (mirrors the validation rules of fema-core).
#[must_use]
fn is_usable(v: f64) -> bool {
    v.is_finite() && v > 0.0
}

/// Applies the "every N steps" helper of the current `[time]` table:
/// replaces `output_times` with [`expand_every_n`] over the table's own
/// `end`/`step`. A no-op without a `[time]` table or for `n = 0`.
pub fn apply_every_n(state: &mut AppState, n: u32) {
    let Some(time) = state.case.time.as_ref() else {
        return;
    };
    if n == 0 {
        return;
    }
    let times = expand_every_n(time.end, time.step, n);
    set_output_times(state, times);
}

/// The next output time the "＋ time" button appends: `largest + step`
/// clamped to `end`, or `None` when the list already reaches `end` — the
/// button must never append a duplicate `end` (W8-19).
#[must_use]
fn next_output_time(times: &[f64], step: f64, end: f64) -> Option<f64> {
    let end = end.max(0.0);
    let largest = times.iter().copied().fold(0.0_f64, f64::max);
    if largest >= end {
        return None;
    }
    Some((largest + step).min(end))
}

/// Sets `[solver] threads` (the rayon pool size the pipeline uses,
/// contracts §15 `RunOptions::threads`). `Some(n)` is clamped to ≥ 1;
/// `None` keeps "all cores".
pub fn set_threads(state: &mut AppState, threads: Option<usize>) {
    state.case.solver.threads = threads.map(|n| n.max(1));
    state.dirty = true;
    refresh_validation(state);
}

/// Sets `[solver] processes` (CFD MPI ranks). `Some(n)` is clamped to ≥ 1;
/// `None` keeps the schema default (serial).
pub fn set_processes(state: &mut AppState, processes: Option<u32>) {
    state.case.solver.processes = processes.map(|n| n.max(1));
    state.dirty = true;
    refresh_validation(state);
}

/// Sets `[solver] method` (`auto`, `direct`, `pcg`); `Auto` is stored as
/// `None` so the default is omitted from the case file.
pub fn set_solver_method(state: &mut AppState, method: Option<SolverMethod>) {
    state.case.solver.method = match method.unwrap_or_default() {
        SolverMethod::Auto => None,
        other => Some(other),
    };
    state.dirty = true;
    refresh_validation(state);
}

/// Sets `[solver] max_memory_mb`, clamped to ≥ 16 MiB (the validation floor).
pub fn set_max_memory_mb(state: &mut AppState, max_memory_mb: Option<u64>) {
    state.case.solver.max_memory_mb = max_memory_mb.map(|n| n.max(16));
    state.dirty = true;
    refresh_validation(state);
}

/// Sets `[solver] pcg_tolerance`, keeping only finite positive values.
pub fn set_pcg_tolerance(state: &mut AppState, tolerance: Option<f64>) {
    state.case.solver.pcg_tolerance = tolerance.filter(|t| t.is_finite() && *t > 0.0);
    state.dirty = true;
    refresh_validation(state);
}

/// Sets `[solver] pcg_max_iterations`, clamped to ≥ 1.
pub fn set_pcg_max_iterations(state: &mut AppState, iterations: Option<u32>) {
    state.case.solver.pcg_max_iterations = iterations.map(|n| n.max(1));
    state.dirty = true;
    refresh_validation(state);
}

// --- CFD section ([cfd] settings editor; validation/run wiring is in panels::cfd, M5-19) ---

/// Adds a default `[cfd]` section (external flow, kOmegaSST, air, the
/// documented mesh/domain defaults) if the case has none; otherwise a no-op.
pub fn add_cfd_section(state: &mut AppState) {
    if state.case.cfd.is_none() {
        state.case.cfd = Some(default_cfd_spec());
        state.dirty = true;
        refresh_validation(state);
    }
}

/// The `[cfd]` section the ＋ button creates (all values documented and
/// editable afterwards).
#[must_use]
pub fn default_cfd_spec() -> CfdSpec {
    CfdSpec {
        flow: FlowType::External,
        turbulence: TurbulenceModel::default(),
        fluid: "air".to_owned(),
        fluid_properties: None,
        location_in_mesh: None,
        domain: Some(DomainSpec {
            upstream: DEFAULT_DOMAIN_PADDING,
            downstream: DEFAULT_DOMAIN_PADDING,
            lateral: DEFAULT_DOMAIN_PADDING,
        }),
        mesh: CfdMeshSpec {
            background_size: DEFAULT_BACKGROUND_SIZE,
            surface_level: DEFAULT_SURFACE_LEVEL,
            feature_level: None,
            layers: DEFAULT_LAYERS,
            expansion_ratio: DEFAULT_EXPANSION_RATIO,
            first_layer_thickness: None,
            regions: Vec::new(),
        },
        reference: None,
    }
}

/// The `[cfd.fluid_properties]` values a `fluid = "custom"` switch prefills
/// (air at ~20 °C, 1 atm) and the ＋ button of the properties editor uses.
#[must_use]
pub fn default_fluid_properties() -> FluidProperties {
    FluidProperties {
        density: DEFAULT_FLUID_DENSITY,
        kinematic_viscosity: DEFAULT_FLUID_KINEMATIC_VISCOSITY,
        specific_heat: None,
        prandtl: None,
        molar_mass: None,
    }
}

/// Switches the `[cfd]` flow type. The per-flow required field is kept
/// symmetric: switching to internal drops the external domain padding, and
/// switching to external (re)creates a default domain table — the other
/// flow's `location_in_mesh` is not kept as dead data. A no-op without a
/// `[cfd]` section.
pub fn set_cfd_flow(state: &mut AppState, flow: FlowType) {
    let Some(cfd) = state.case.cfd.as_mut() else {
        return;
    };
    cfd.flow = flow;
    match flow {
        FlowType::External => {
            cfd.location_in_mesh = None;
            if cfd.domain.is_none() {
                cfd.domain = Some(DomainSpec {
                    upstream: DEFAULT_DOMAIN_PADDING,
                    downstream: DEFAULT_DOMAIN_PADDING,
                    lateral: DEFAULT_DOMAIN_PADDING,
                });
            }
        }
        FlowType::Internal => cfd.domain = None,
    }
    state.dirty = true;
    refresh_validation(state);
}

/// Sets the `[cfd]` turbulence model. A no-op without a `[cfd]` section.
pub fn set_cfd_turbulence(state: &mut AppState, model: TurbulenceModel) {
    let Some(cfd) = state.case.cfd.as_mut() else {
        return;
    };
    cfd.turbulence = model;
    state.dirty = true;
    refresh_validation(state);
}

/// Sets the `[cfd]` fluid preset (`"air"`/`"water"`/`"custom"`). An existing
/// `[cfd.fluid_properties]` table is **kept**: per the schema it is an
/// override for *any* fluid (not just `custom` — it round-trips and beats
/// the preset), so switching presets must not delete it; it is dropped only
/// through the properties editor's explicit "✕ clear properties" affordance
/// ([`set_cfd_fluid_properties`] with `None`). Picking `custom` without
/// properties prefills documented air-like values so the section stays
/// valid. A no-op without `[cfd]`.
pub fn set_cfd_fluid(state: &mut AppState, fluid: &str) {
    let Some(cfd) = state.case.cfd.as_mut() else {
        return;
    };
    cfd.fluid = fluid.to_owned();
    if fluid == "custom" && cfd.fluid_properties.is_none() {
        cfd.fluid_properties = Some(default_fluid_properties());
    }
    state.dirty = true;
    refresh_validation(state);
}

/// Replaces `[cfd.fluid_properties]` wholesale. A no-op without `[cfd]`.
pub fn set_cfd_fluid_properties(state: &mut AppState, properties: Option<FluidProperties>) {
    let Some(cfd) = state.case.cfd.as_mut() else {
        return;
    };
    cfd.fluid_properties = properties;
    state.dirty = true;
    refresh_validation(state);
}

/// Sets `location_in_mesh` (internal flow: a point inside the cavity).
/// A no-op without a `[cfd]` section.
pub fn set_cfd_location_in_mesh(state: &mut AppState, point: Option<Vec3>) {
    let Some(cfd) = state.case.cfd.as_mut() else {
        return;
    };
    cfd.location_in_mesh = point;
    state.dirty = true;
    refresh_validation(state);
}

/// Replaces `[cfd.domain]` (external-flow padding). A no-op without `[cfd]`.
pub fn set_cfd_domain(state: &mut AppState, domain: Option<DomainSpec>) {
    let Some(cfd) = state.case.cfd.as_mut() else {
        return;
    };
    cfd.domain = domain;
    state.dirty = true;
    refresh_validation(state);
}

/// Sets `[cfd.mesh] background_size` [m]. A no-op without `[cfd]`.
pub fn set_cfd_background_size(state: &mut AppState, size: f64) {
    let Some(cfd) = state.case.cfd.as_mut() else {
        return;
    };
    cfd.mesh.background_size = size;
    state.dirty = true;
    refresh_validation(state);
}

/// Sets `[cfd.mesh] surface_level` (min, max). A no-op without `[cfd]`.
pub fn set_cfd_surface_level(state: &mut AppState, levels: [u32; 2]) {
    let Some(cfd) = state.case.cfd.as_mut() else {
        return;
    };
    cfd.mesh.surface_level = levels;
    state.dirty = true;
    refresh_validation(state);
}

/// Sets `[cfd.mesh] layers` (boundary-layer count; 0 = none).
/// A no-op without a `[cfd]` section.
pub fn set_cfd_layers(state: &mut AppState, layers: u32) {
    let Some(cfd) = state.case.cfd.as_mut() else {
        return;
    };
    cfd.mesh.layers = layers;
    state.dirty = true;
    refresh_validation(state);
}

/// The validation diagnostics shown inline in this panel: paths of the
/// analysis/solver/time/modal/cfd tables (`case.*`, `modal*`, `time*`,
/// `solver*`, `cfd*`). Per-entry `bc[i]`/`load[i]` findings belong to the
/// BC/load and validation panels; `material*` findings to the materials
/// panel.
#[must_use]
pub fn panel_diagnostics(report: &ValidationReport) -> Vec<&Diagnostic> {
    report
        .diagnostics
        .iter()
        .filter(|d| {
            ["case.", "modal", "time", "solver", "cfd"]
                .iter()
                .any(|prefix| d.path.starts_with(prefix))
        })
        .collect()
}

// ---------------------------------------------------------------------------
// Background-job wiring (the Solve/Report run section)
// ---------------------------------------------------------------------------

/// Why the "Solve…" action is unavailable, or `None` when ready to start.
///
/// Mirrors the mesh/CFD blocker pattern: a busy job slot, an unsaved
/// document and unsaved edits each block the run with an explaining message
/// (the job reads the saved case file, so stale edits would be ignored).
#[must_use]
pub fn solve_run_blocker(state: &AppState) -> Option<String> {
    if state.jobs.is_busy() {
        return Some("A background job is already running — wait or cancel it first.".to_owned());
    }
    if state.case_path.is_none() {
        return Some("Save the case to a file before solving.".to_owned());
    }
    if state.dirty {
        return Some(
            "Save the case before solving — the job reads the saved case file.".to_owned(),
        );
    }
    None
}

/// Why the "Report…" action is unavailable, or `None` when ready to start.
#[must_use]
pub fn report_run_blocker(state: &AppState) -> Option<String> {
    if state.jobs.is_busy() {
        return Some("A background job is already running — wait or cancel it first.".to_owned());
    }
    if state.case_path.is_none() {
        return Some("Save the case to a file before generating the report.".to_owned());
    }
    if state.dirty {
        return Some(
            "Save the case before generating the report — the job reads the saved case file."
                .to_owned(),
        );
    }
    None
}

/// Starts the structural/thermal analysis pipeline as a background
/// [`JobKind::Solve`] job (the same job system the CFD panel uses). Results
/// load automatically when the job finishes ([`crate::jobs::apply_done`]).
///
/// # Errors
/// The blocker message when the case is unsaved/dirty or a job is running,
/// or the job-start refusal.
pub fn start_solve_job(state: &mut AppState) -> Result<(), String> {
    if let Some(blocker) = solve_run_blocker(state) {
        return Err(blocker);
    }
    let Some(path) = state.case_path.clone() else {
        return Err("Save the case to a file before solving.".to_owned());
    };
    jobs::start(JobKind::Solve, &path, &RunOptions::default(), state)
}

/// Starts the pipeline through report generation as a background
/// [`JobKind::Report`] job; the results (including the report) load
/// automatically when the job finishes.
///
/// # Errors
/// The blocker message when the case is unsaved/dirty or a job is running,
/// or the job-start refusal.
pub fn start_report_job(state: &mut AppState) -> Result<(), String> {
    if let Some(blocker) = report_run_blocker(state) {
        return Err(blocker);
    }
    let Some(path) = state.case_path.clone() else {
        return Err("Save the case to a file before generating the report.".to_owned());
    };
    jobs::start(JobKind::Report, &path, &RunOptions::default(), state)
}

// ---------------------------------------------------------------------------
// egui rendering
// ---------------------------------------------------------------------------

/// Renders the Analysis & solver settings panel (kind dropdown, per-kind
/// sub-forms, solver knobs, inline diagnostics).
pub fn show(ui: &mut Ui, state: &mut AppState) {
    ui.heading("Analysis & solver");
    ui.add_space(4.0);

    let mut edited = false;
    kind_row(ui, state);
    kind_notes(ui, state);
    kind_subforms(ui, state, &mut edited);
    solver_section(ui, state, &mut edited);
    run_section(ui, state);

    let lines: Vec<(Severity, String)> =
        state.validation.as_ref().map_or_else(Vec::new, |report| {
            panel_diagnostics(report)
                .iter()
                .map(|d| (d.severity, d.message.clone()))
                .collect()
        });
    if !lines.is_empty() {
        ui.add_space(4.0);
        for (severity, message) in lines {
            diagnostic_line(ui, severity, &message);
        }
    }

    // Direct (non-helper) edits flag themselves; helpers refresh the
    // validation report themselves, so only direct edits need the final
    // hook here (the M4-12 materials-panel pattern).
    if edited {
        refresh_validation(state);
    }
}

/// Solve/Report run controls with the mesh/CFD blocker pattern: disabled
/// buttons explain why, and a running job shows its spinner + progress.
fn run_section(ui: &mut Ui, state: &mut AppState) {
    ui.add_space(6.0);
    ui.separator();
    ui.strong("Run");

    let solve_blocker = solve_run_blocker(state);
    let report_blocker = report_run_blocker(state);
    ui.horizontal(|ui| {
        let solve = ui.add_enabled(solve_blocker.is_none(), egui::Button::new("Solve…"));
        let solve = if let Some(blocker) = &solve_blocker {
            solve.on_disabled_hover_text(blocker.clone())
        } else {
            solve.on_hover_text(
                "Run the analysis pipeline as a background job; results load \
                 automatically when it finishes.",
            )
        };
        if solve.clicked()
            && let Err(error) = start_solve_job(state)
        {
            state.push_log(LogLevel::Warn, "analysis", error);
        }

        let report = ui.add_enabled(report_blocker.is_none(), egui::Button::new("Report…"));
        let report = if let Some(blocker) = &report_blocker {
            report.on_disabled_hover_text(blocker.clone())
        } else {
            report.on_hover_text(
                "Run the pipeline through report generation as a background job; \
                 the results and report load automatically when it finishes.",
            )
        };
        if report.clicked()
            && let Err(error) = start_report_job(state)
        {
            state.push_log(LogLevel::Warn, "analysis", error);
        }
    });
    // Blocked buttons must explain why (also inline, not only in the hover).
    if let Some(blocker) = solve_blocker {
        ui.label(
            egui::RichText::new(format!("Solve: {blocker}"))
                .weak()
                .small(),
        );
    }
    if let Some(blocker) = report_blocker {
        ui.label(
            egui::RichText::new(format!("Report: {blocker}"))
                .weak()
                .small(),
        );
    }

    if state.jobs.is_busy() {
        ui.add_space(4.0);
        ui.horizontal(|ui| {
            ui.spinner();
            match &state.jobs.progress {
                Some((message, fraction)) => {
                    ui.label(format!("{message} ({:.0}%)", fraction * 100.0));
                }
                None => {
                    ui.label("background job running…");
                }
            }
        });
    }
}

/// The analysis-kind dropdown (helper-driven: `switch_analysis_kind`
/// refreshes the validation report itself).
fn kind_row(ui: &mut Ui, state: &mut AppState) {
    let current = state.case.case.analysis;
    egui::ComboBox::from_id_salt("fema_analysis_kind")
        .selected_text(current.as_str())
        .show_ui(ui, |ui| {
            for kind in analysis_kinds() {
                if ui
                    .selectable_label(kind == current, kind.as_str())
                    .clicked()
                {
                    switch_analysis_kind(state, kind);
                }
            }
        })
        .response
        .on_hover_text(
            "Which solver pipeline runs on this case. Switching keeps groups, \
             materials and BC/load entries; entries that no longer apply are \
             listed below (nothing is deleted).",
        );
}

/// Every analysis kind in dropdown order (the contracts §5 variants).
#[must_use]
fn analysis_kinds() -> [AnalysisKind; 8] {
    [
        AnalysisKind::StructuralStatic,
        AnalysisKind::StructuralModal,
        AnalysisKind::ThermalSteady,
        AnalysisKind::ThermalTransient,
        AnalysisKind::CfdIncompressibleSteady,
        AnalysisKind::CfdIncompressibleTransient,
        AnalysisKind::CfdCompressibleSteady,
        AnalysisKind::CfdCompressibleTransient,
    ]
}

/// The inline notes under the dropdown: BC/load entries that no longer apply
/// (pure [`inapplicable_entries`], recomputed every frame so the note stays
/// until the entries are fixed) and the CFD run-wiring hint.
fn kind_notes(ui: &mut Ui, state: &mut AppState) {
    let kind = state.case.case.analysis;
    for note in inapplicable_entries(&state.case, kind) {
        ui.horizontal_wrapped(|ui| {
            ui.colored_label(egui::Color32::YELLOW, "⚠");
            ui.label(note);
        });
    }
    if kind.physics() == Physics::Cfd {
        ui.label(
            egui::RichText::new(
                "CFD settings are stored here; validation, the Run CFD button \
                 and result display live in the CFD setup panel.",
            )
            .weak()
            .small(),
        );
    }
}

/// The per-kind sub-forms: modal options, transient time options and the CFD
/// section. `edited` accumulates direct (non-helper) edits.
fn kind_subforms(ui: &mut Ui, state: &mut AppState, edited: &mut bool) {
    let kind = state.case.case.analysis;
    if kind == AnalysisKind::StructuralModal {
        modal_section(ui, state, edited);
    }
    if kind.is_transient() {
        time_section(ui, state, edited, kind == AnalysisKind::ThermalTransient);
    }
    if kind.physics() == Physics::Cfd {
        cfd_section(ui, state, edited);
    }
}

/// The `[modal]` sub-form (structural.modal only).
fn modal_section(ui: &mut Ui, state: &mut AppState, edited: &mut bool) {
    ui.add_space(4.0);
    ui.strong("Modal options ([modal])");

    if state.case.modal.is_none()
        && ui
            .button("＋ [modal] options")
            .on_hover_text(format!(
                "Add the modal options table (modes = {DEFAULT_MODAL_MODES}, \
                 shift = auto, tolerance = {DEFAULT_MODAL_TOLERANCE})."
            ))
            .clicked()
    {
        set_modal_fields(state, DEFAULT_MODAL_MODES, None, DEFAULT_MODAL_TOLERANCE);
        return;
    }
    let Some(spec) = state.case.modal.as_mut() else {
        return;
    };

    egui::Grid::new("fema_analysis_modal")
        .num_columns(2)
        .spacing([8.0, 4.0])
        .show(ui, |ui| {
            ui.label("modes")
                .on_hover_text("Number of eigenmodes to compute (≥ 1).");
            let mut modes = spec.modes;
            if ui
                .add(
                    egui::DragValue::new(&mut modes)
                        .speed(SPEED_COUNT)
                        .range(1..=usize::MAX),
                )
                .changed()
            {
                spec.modes = modes.max(1);
                state.dirty = true;
                *edited = true;
            }
            ui.end_row();

            ui.label("shift_hz")
                .on_hover_text("Shift for which modes are found [Hz]; empty = auto.");
            *edited |= optional_drag(
                ui,
                &mut spec.shift_hz,
                DEFAULT_SHIFT_HZ,
                SPEED_VELOCITY,
                "Hz",
            );
            ui.end_row();

            ui.label("tolerance")
                .on_hover_text("Eigen residual tolerance (default 1e-8).");
            *edited |= drag(ui, &mut spec.tolerance, SPEED_TOLERANCE, "");
            ui.end_row();

            ui.label("free_free").on_hover_text(
                "Free-free modal analysis: build the model without supports \
                 (rigid-body modes appear near 0 Hz). Requires material density; \
                 omitted from TOML when false.",
            );
            let mut free_free = spec.free_free;
            if ui
                .checkbox(&mut free_free, "no supports")
                .on_hover_text(
                    "Free-free modal analysis: build the model without supports \
                     (rigid-body modes appear near 0 Hz). Requires material \
                     density; omitted from TOML when false.",
                )
                .changed()
            {
                spec.free_free = free_free;
                state.dirty = true;
                *edited = true;
            }
            ui.end_row();
        });
}

/// The `[time]` sub-form (every transient kind). `thermal` additionally
/// shows the integration scheme and initial temperature.
fn time_section(ui: &mut Ui, state: &mut AppState, edited: &mut bool, thermal: bool) {
    ui.add_space(4.0);
    ui.strong("Time integration ([time])");

    if state.case.time.is_none() {
        let label = if thermal {
            format!(
                "＋ [time] table (end = {DEFAULT_TIME_END} s, step = \
                 {DEFAULT_TIME_STEP} s, T₀ = {DEFAULT_INITIAL_TEMPERATURE} K)"
            )
        } else {
            format!(
                "＋ [time] table (end = {DEFAULT_TIME_END} s, step = \
                 {DEFAULT_TIME_STEP} s)"
            )
        };
        if ui
            .button(label)
            .on_hover_text("Add the transient time-stepping table.")
            .clicked()
        {
            let initial = thermal.then_some(DEFAULT_INITIAL_TEMPERATURE);
            set_transient_fields(
                state,
                DEFAULT_TIME_END,
                DEFAULT_TIME_STEP,
                TimeScheme::BackwardEuler,
                initial,
            );
        }
        return;
    }

    {
        let Some(spec) = state.case.time.as_mut() else {
            return;
        };
        egui::Grid::new("fema_analysis_time")
            .num_columns(2)
            .spacing([8.0, 4.0])
            .show(ui, |ui| {
                ui.label("end").on_hover_text("End time [s] (> 0).");
                *edited |= drag(ui, &mut spec.end, SPEED_TIME, "s");
                ui.end_row();

                ui.label("step")
                    .on_hover_text("Fixed time step [s] (0 < step ≤ end).");
                *edited |= drag(ui, &mut spec.step, SPEED_TIME, "s");
                ui.end_row();

                if thermal {
                    ui.label("scheme").on_hover_text(
                        "Time integration scheme: backward Euler (first-order, \
                         robust) or Crank–Nicolson (second-order).",
                    );
                    if let Some(scheme) = combo(
                        ui,
                        "fema_analysis_time_scheme",
                        spec.scheme,
                        &[
                            (TimeScheme::BackwardEuler, "backward_euler"),
                            (TimeScheme::CrankNicolson, "crank_nicolson"),
                        ],
                    ) {
                        spec.scheme = scheme;
                        state.dirty = true;
                        *edited = true;
                    }
                    ui.end_row();

                    ui.label("T₀")
                        .on_hover_text("Initial temperature [K] (thermal.transient requires it).");
                    *edited |= optional_drag(
                        ui,
                        &mut spec.initial_temperature,
                        DEFAULT_INITIAL_TEMPERATURE,
                        SPEED_TEMPERATURE,
                        "K",
                    );
                    ui.end_row();
                }
            });
    }

    output_times_editor(ui, state);
}

/// The explicit `output_times` list editor with the "every N steps"
/// expansion helper. All edits go through [`set_output_times`] /
/// [`apply_every_n`], which refresh the validation report themselves.
fn output_times_editor(ui: &mut Ui, state: &mut AppState) {
    ui.add_space(4.0);
    ui.strong("Output times");
    ui.label(
        egui::RichText::new(
            "Explicit snapshot times [s] (t = 0 is always included; validation \
             wants them in (0, end]).",
        )
        .weak()
        .small(),
    );

    // Snapshot: the edits below reapply the list wholesale.
    let (end, step, times) = {
        let Some(spec) = state.case.time.as_ref() else {
            return;
        };
        (spec.end, spec.step, spec.output_times.clone())
    };

    let mut new_times: Option<Vec<f64>> = None;
    if times.is_empty() {
        ui.label(
            egui::RichText::new("No explicit output times.")
                .weak()
                .small(),
        );
    }
    for (i, t) in times.iter().enumerate() {
        ui.horizontal(|ui| {
            let mut value = *t;
            if ui
                .add(
                    egui::DragValue::new(&mut value)
                        .speed(SPEED_TIME)
                        .suffix(" s"),
                )
                .changed()
            {
                let mut next = times.clone();
                next[i] = value;
                new_times = Some(next);
            }
            if ui
                .small_button("✕")
                .on_hover_text("Remove this output time.")
                .clicked()
            {
                let mut next = times.clone();
                next.remove(i);
                new_times = Some(next);
            }
        });
    }
    if ui
        .button("＋ time")
        .on_hover_text("Append an output time (largest + step, clamped to end).")
        .clicked()
    {
        // None = the list already reaches `end`; pushing again would append
        // a duplicate `end` (W8-19), so the button becomes a no-op then.
        if let Some(candidate) = next_output_time(&times, step, end) {
            let mut next = times.clone();
            next.push(candidate);
            new_times = Some(next);
        }
    }
    if let Some(next) = new_times {
        set_output_times(state, next);
    }

    // "Every N steps" helper: expands into explicit times on click. The N
    // value lives in egui's temp data (panels are stateless).
    let id = egui::Id::unique("fema_analysis_every_n");
    let mut n = ui.ctx().data_mut(|d| d.get_temp::<u32>(id).unwrap_or(1));
    ui.horizontal(|ui| {
        ui.label("every");
        if ui
            .add(
                egui::DragValue::new(&mut n)
                    .speed(SPEED_COUNT)
                    .range(1..=u32::MAX),
            )
            .changed()
        {
            ui.ctx().data_mut(|d| d.insert_temp(id, n));
        }
        ui.label("steps");
        if ui
            .button("⇒ explicit times")
            .on_hover_text(format!(
                "Replace the output-times list with every {n} step(s) up to end \
                 ({end:.3} s, step {step:.3} s)."
            ))
            .clicked()
        {
            apply_every_n(state, n);
        }
    });
}

/// The `[cfd]` settings section (validation highlights, the Run CFD job and
/// the residual plot live in [`crate::panels::cfd`]). Edits the flow type,
/// turbulence model, fluid (preset or custom properties), the per-flow
/// domain/location point, the `[cfd.mesh]` fields and the optional
/// `[cfd.reference]` quantities. Helper-driven choices read a snapshot; the
/// direct field editors use short scoped borrows (the materials-panel phase
/// pattern).
fn cfd_section(ui: &mut Ui, state: &mut AppState, edited: &mut bool) {
    ui.add_space(4.0);
    ui.strong("CFD setup ([cfd])");

    if state.case.cfd.is_none() {
        if ui
            .button("＋ [cfd] section")
            .on_hover_text(
                "Add the CFD setup table (external flow, kOmegaSST, air, \
                 documented mesh/domain defaults).",
            )
            .clicked()
        {
            add_cfd_section(state);
        }
        return;
    }
    // Snapshot for the helper-driven choices (helpers mutate `state`, so the
    // values they compare against must not be borrowed from it).
    let Some(snap) = state.case.cfd.clone() else {
        return;
    };

    // --- flow type + per-flow required field ---
    ui.label("flow type");
    ui.horizontal(|ui| {
        if ui
            .selectable_label(snap.flow == FlowType::External, "external")
            .clicked()
        {
            set_cfd_flow(state, FlowType::External);
        }
        if ui
            .selectable_label(snap.flow == FlowType::Internal, "internal")
            .clicked()
        {
            set_cfd_flow(state, FlowType::Internal);
        }
    })
    .response
    .on_hover_text(
        "External = open flow domain around the part ([cfd.domain]); internal \
         = closed cavity (location_in_mesh).",
    );
    match snap.flow {
        FlowType::External => domain_editor(ui, state, edited),
        FlowType::Internal => {
            ui.label("location_in_mesh").on_hover_text(
                "A point inside the cavity [m] (required for internal flow; \
                 tells snappy where the fluid region is).",
            );
            cfd_point_editor(ui, state, edited);
        }
    }

    // --- turbulence + fluid ---
    ui.label("turbulence");
    if let Some(model) = combo(
        ui,
        "fema_analysis_cfd_turbulence",
        snap.turbulence,
        &[
            (TurbulenceModel::Laminar, "laminar"),
            (TurbulenceModel::KEpsilon, "kEpsilon"),
            (TurbulenceModel::RealizableKE, "realizableKE"),
            (TurbulenceModel::KOmegaSst, "kOmegaSST"),
        ],
    ) {
        set_cfd_turbulence(state, model);
    }

    ui.label("fluid")
        .on_hover_text("Working fluid preset; \"custom\" uses [cfd.fluid_properties].");
    if let Some(fluid) = combo(
        ui,
        "fema_analysis_cfd_fluid",
        snap.fluid.as_str(),
        &[("air", "air"), ("water", "water"), ("custom", "custom")],
    ) {
        set_cfd_fluid(state, fluid);
    }
    if snap.fluid == "custom" {
        fluid_properties_editor(ui, state, edited);
    }

    // --- [cfd.mesh] ---
    ui.add_space(4.0);
    ui.strong("CFD mesh ([cfd.mesh])");
    cfd_mesh_editor(ui, state, edited);
    region_editor(ui, state, edited);

    // --- CFD transient [time] extras ---
    if state.case.case.analysis.is_transient() {
        ui.add_space(4.0);
        ui.strong("CFD transient output");
        let Some(time) = state.case.time.as_mut() else {
            ui.label(
                egui::RichText::new(
                    "Add a [time] table above to configure the transient CFD \
                     output.",
                )
                .weak()
                .small(),
            );
            return;
        };
        egui::Grid::new("fema_analysis_cfd_time")
            .num_columns(2)
            .spacing([8.0, 4.0])
            .show(ui, |ui| {
                ui.label("write_interval").on_hover_text(
                    "CFD transient write interval [s] (fields written every \
                     this much simulation time).",
                );
                *edited |= optional_drag(
                    ui,
                    &mut time.write_interval,
                    DEFAULT_TIME_STEP * 10.0,
                    SPEED_TIME,
                    "s",
                );
                ui.end_row();
                ui.label("max_courant").on_hover_text(
                    "Max Courant number; set to enable adjustTimeStep \
                     (empty = fixed step).",
                );
                *edited |= optional_drag(ui, &mut time.max_courant, 1.0, SPEED_SIZE, "");
                ui.end_row();
            });
    }

    // --- [cfd.reference] ---
    ui.add_space(4.0);
    ui.strong("Force-coefficient reference ([cfd.reference])");
    reference_editor(ui, state, edited);
}

/// The `[cfd.domain]` padding editor (external flow).
fn domain_editor(ui: &mut Ui, state: &mut AppState, edited: &mut bool) {
    ui.label("Domain padding around the part bbox [m] ([cfd.domain]):");
    if state
        .case
        .cfd
        .as_ref()
        .and_then(|cfd| cfd.domain.as_ref())
        .is_none()
    {
        if ui
            .button("＋ [cfd.domain]")
            .on_hover_text(format!(
                "Add the external-flow domain table (padding \
                 {DEFAULT_DOMAIN_PADDING} m on each side)."
            ))
            .clicked()
        {
            set_cfd_domain(
                state,
                Some(DomainSpec {
                    upstream: DEFAULT_DOMAIN_PADDING,
                    downstream: DEFAULT_DOMAIN_PADDING,
                    lateral: DEFAULT_DOMAIN_PADDING,
                }),
            );
        }
        return;
    }
    let Some(domain) = state.case.cfd.as_mut().and_then(|cfd| cfd.domain.as_mut()) else {
        return;
    };
    egui::Grid::new("fema_analysis_cfd_domain")
        .num_columns(2)
        .spacing([8.0, 4.0])
        .show(ui, |ui| {
            ui.label("upstream")
                .on_hover_text("Padding in the inflow direction [m].");
            *edited |= drag(ui, &mut domain.upstream, SPEED_PADDING, "m");
            ui.end_row();
            ui.label("downstream")
                .on_hover_text("Padding behind the part [m].");
            *edited |= drag(ui, &mut domain.downstream, SPEED_PADDING, "m");
            ui.end_row();
            ui.label("lateral")
                .on_hover_text("Padding to each lateral side [m].");
            *edited |= drag(ui, &mut domain.lateral, SPEED_PADDING, "m");
            ui.end_row();
        });
    if ui
        .small_button("✕ clear domain")
        .on_hover_text("Remove [cfd.domain] (validation flags external flow without one).")
        .clicked()
    {
        set_cfd_domain(state, None);
    }
}

/// The `＋`/`✕` vec3 editor for `location_in_mesh`. Direct edits on the case
/// struct; the pure setters cover the round-trip tests.
fn cfd_point_editor(ui: &mut Ui, state: &mut AppState, edited: &mut bool) {
    let Some(point) = state
        .case
        .cfd
        .as_mut()
        .and_then(|cfd| cfd.location_in_mesh.as_mut())
    else {
        if ui
            .button("＋ point")
            .on_hover_text("Set the point (defaults to the origin; drag afterwards).")
            .clicked()
        {
            set_cfd_location_in_mesh(state, Some([0.0, 0.0, 0.0]));
        }
        return;
    };
    let mut next = *point;
    ui.horizontal(|ui| {
        for component in &mut next {
            *edited |= drag(ui, component, SPEED_PADDING, "m");
        }
    });
    if next != *point {
        if let Some(target) = state
            .case
            .cfd
            .as_mut()
            .and_then(|cfd| cfd.location_in_mesh.as_mut())
        {
            *target = next;
        }
        state.dirty = true;
        *edited = true;
    }
    if ui
        .small_button("✕ clear point")
        .on_hover_text("Remove the point (validation flags internal flow without one).")
        .clicked()
    {
        set_cfd_location_in_mesh(state, None);
    }
}

/// The `[cfd.mesh]` field grid (background size, surface levels, feature
/// level, layers, expansion ratio, first-layer thickness).
fn cfd_mesh_editor(ui: &mut Ui, state: &mut AppState, edited: &mut bool) {
    let Some(spec) = state.case.cfd.as_mut() else {
        return;
    };
    egui::Grid::new("fema_analysis_cfd_mesh")
        .num_columns(2)
        .spacing([8.0, 4.0])
        .show(ui, |ui| {
            ui.label("background_size")
                .on_hover_text("Background cell size [m].");
            *edited |= drag(ui, &mut spec.mesh.background_size, SPEED_SIZE, "m");
            ui.end_row();

            ui.label("surface_level")
                .on_hover_text("snappy (min, max) refinement level on part surfaces.");
            *edited |= drag(ui, &mut spec.mesh.surface_level[0], SPEED_COUNT, "");
            *edited |= drag(ui, &mut spec.mesh.surface_level[1], SPEED_COUNT, "");
            ui.end_row();

            ui.label("feature_level")
                .on_hover_text("Feature-edge refinement level; empty = surface_level.1.");
            let default_feature = spec.mesh.surface_level[1];
            *edited |= optional_drag(
                ui,
                &mut spec.mesh.feature_level,
                default_feature,
                SPEED_COUNT,
                "",
            );
            ui.end_row();

            ui.label("layers")
                .on_hover_text("Boundary-layer count (0 = no layers).");
            *edited |= drag(ui, &mut spec.mesh.layers, SPEED_COUNT, "");
            ui.end_row();

            ui.label("expansion_ratio")
                .on_hover_text("Boundary-layer thickness expansion ratio (≥ 1, default 1.2).");
            *edited |= drag(ui, &mut spec.mesh.expansion_ratio, SPEED_SIZE, "");
            ui.end_row();

            ui.label("first_layer_thickness").on_hover_text(
                "Absolute first-layer thickness [m]; empty ⇒ relative final \
                 layer thickness 0.3.",
            );
            *edited |= optional_drag(
                ui,
                &mut spec.mesh.first_layer_thickness,
                DEFAULT_FIRST_LAYER_THICKNESS,
                SPEED_SIZE,
                "m",
            );
            ui.end_row();
        });
}

/// The `[[cfd.mesh.region]]` list editor: box refinement regions with
/// min/max corners and a level.
fn region_editor(ui: &mut Ui, state: &mut AppState, edited: &mut bool) {
    ui.label("Refinement regions");
    let Some(spec) = state.case.cfd.as_mut() else {
        return;
    };
    let mut remove: Option<usize> = None;
    for (i, region) in spec.mesh.regions.iter_mut().enumerate() {
        ui.horizontal_wrapped(|ui| {
            ui.label(format!("region #{i}"));
            ui.label("min");
            for component in &mut region.min {
                *edited |= drag(ui, component, SPEED_PADDING, "m");
            }
            ui.label("max");
            for component in &mut region.max {
                *edited |= drag(ui, component, SPEED_PADDING, "m");
            }
            ui.label("level");
            *edited |= drag(ui, &mut region.level, SPEED_COUNT, "");
            if ui
                .small_button("✕")
                .on_hover_text("Remove this refinement region.")
                .clicked()
            {
                remove = Some(i);
            }
        });
    }
    if let Some(i) = remove {
        spec.mesh.regions.remove(i);
        state.dirty = true;
        *edited = true;
    }
    if ui
        .button("＋ region")
        .on_hover_text("Add a box refinement region (unit cube at the origin, level 1).")
        .clicked()
    {
        spec.mesh.regions.push(RefinementRegion {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 1.0, 1.0],
            level: 1,
        });
        state.dirty = true;
        *edited = true;
    }
}

/// The `[cfd.fluid_properties]` editor (custom fluid only): ＋/✕ plus the
/// five property fields.
fn fluid_properties_editor(ui: &mut Ui, state: &mut AppState, edited: &mut bool) {
    ui.label("fluid properties (custom)");
    let Some(properties) = state
        .case
        .cfd
        .as_mut()
        .and_then(|cfd| cfd.fluid_properties.as_mut())
    else {
        if ui
            .button("＋ properties")
            .on_hover_text("Add [cfd.fluid_properties] (prefilled with air-like values).")
            .clicked()
        {
            set_cfd_fluid_properties(state, Some(default_fluid_properties()));
        }
        return;
    };
    egui::Grid::new("fema_analysis_cfd_fluid_props")
        .num_columns(2)
        .spacing([8.0, 4.0])
        .show(ui, |ui| {
            ui.label("ρ").on_hover_text("Density [kg/m³].");
            *edited |= drag(ui, &mut properties.density, SPEED_DENSITY, "kg/m³");
            ui.end_row();
            ui.label("ν").on_hover_text("Kinematic viscosity [m²/s].");
            *edited |= drag(
                ui,
                &mut properties.kinematic_viscosity,
                SPEED_VISCOSITY,
                "m²/s",
            );
            ui.end_row();
            ui.label("cₚ")
                .on_hover_text("Specific heat [J/(kg·K)] (compressible).");
            *edited |= optional_drag(
                ui,
                &mut properties.specific_heat,
                1000.0,
                SPEED_DENSITY * 10.0,
                "J/(kg·K)",
            );
            ui.end_row();
            ui.label("Pr").on_hover_text("Prandtl number.");
            *edited |= optional_drag(ui, &mut properties.prandtl, 0.7, SPEED_SIZE, "");
            ui.end_row();
            ui.label("M")
                .on_hover_text("Molar mass [kg/kmol] (compressible).");
            *edited |= optional_drag(
                ui,
                &mut properties.molar_mass,
                0.029,
                SPEED_VISCOSITY * 1000.0,
                "kg/kmol",
            );
            ui.end_row();
        });
    if ui
        .small_button("✕ clear properties")
        .on_hover_text("Drop [cfd.fluid_properties] (validation requires it for custom).")
        .clicked()
    {
        set_cfd_fluid_properties(state, None);
    }
}

/// The `[cfd.reference]` editor: ＋/✕ plus the six optional reference
/// quantities (area, length, velocity, center, lift direction, pressure).
fn reference_editor(ui: &mut Ui, state: &mut AppState, edited: &mut bool) {
    let Some(spec) = state.case.cfd.as_mut() else {
        return;
    };
    let Some(reference) = spec.reference.as_mut() else {
        if ui
            .button("＋ reference")
            .on_hover_text(
                "Add [cfd.reference]; missing values are derived from the \
                 geometry and inlet conditions.",
            )
            .clicked()
        {
            spec.reference = Some(ReferenceSpec::default());
            state.dirty = true;
            *edited = true;
        }
        return;
    };

    egui::Grid::new("fema_analysis_cfd_reference")
        .num_columns(2)
        .spacing([8.0, 4.0])
        .show(ui, |ui| {
            ui.label("area")
                .on_hover_text("Reference area [m²] (force coefficients).");
            *edited |= optional_drag(ui, &mut reference.area, 1.0, SPEED_AREA, "m²");
            ui.end_row();
            ui.label("length")
                .on_hover_text("Reference length [m] (moments, Re).");
            *edited |= optional_drag(ui, &mut reference.length, 1.0, SPEED_AREA, "m");
            ui.end_row();
            ui.label("velocity")
                .on_hover_text("Reference velocity [m/s] (Re).");
            *edited |= optional_drag(ui, &mut reference.velocity, 1.0, SPEED_VELOCITY, "m/s");
            ui.end_row();
            ui.label("pressure")
                .on_hover_text("Absolute operating pressure [Pa] (compressible; default 101325).");
            *edited |= optional_drag(ui, &mut reference.pressure, 101_325.0, SPEED_PRESSURE, "Pa");
            ui.end_row();
        });

    ui.horizontal(|ui| {
        ui.label("center");
        match reference.center.as_mut() {
            Some(point) => {
                for component in point {
                    *edited |= drag(ui, component, SPEED_PADDING, "m");
                }
                if ui
                    .small_button("✕")
                    .on_hover_text("Reset to the derived bbox center.")
                    .clicked()
                {
                    reference.center = None;
                    state.dirty = true;
                    *edited = true;
                }
            }
            None => {
                if ui
                    .button("＋")
                    .on_hover_text("Set the moment reference point [m].")
                    .clicked()
                {
                    reference.center = Some([0.0, 0.0, 0.0]);
                    state.dirty = true;
                    *edited = true;
                }
            }
        }
    });
    ui.horizontal(|ui| {
        ui.label("lift_direction");
        match reference.lift_direction.as_mut() {
            Some(dir) => {
                for component in dir {
                    *edited |= drag(ui, component, SPEED_VELOCITY, "");
                }
                if ui
                    .small_button("✕")
                    .on_hover_text("Reset to the derived lift direction (+z).")
                    .clicked()
                {
                    reference.lift_direction = None;
                    state.dirty = true;
                    *edited = true;
                }
            }
            None => {
                if ui
                    .button("＋")
                    .on_hover_text("Set the lift direction unit vector.")
                    .clicked()
                {
                    reference.lift_direction = Some([0.0, 0.0, 1.0]);
                    state.dirty = true;
                    *edited = true;
                }
            }
        }
    });

    if ui
        .small_button("✕ clear reference")
        .on_hover_text("Drop [cfd.reference] entirely (all values revert to derived).")
        .clicked()
    {
        spec.reference = None;
        state.dirty = true;
        *edited = true;
    }
}

/// The `[solver]` section (always visible): rayon threads, Newton knobs,
/// CFD steady iterations / MPI ranks / residual tolerance. `threads` and
/// `processes` are clamped to ≥ 1 on edit.
fn solver_section(ui: &mut Ui, state: &mut AppState, edited: &mut bool) {
    ui.add_space(4.0);
    ui.strong("Solver ([solver])");

    egui::Grid::new("fema_analysis_solver")
        .num_columns(2)
        .spacing([8.0, 4.0])
        .show(ui, |ui| {
            ui.label("threads").on_hover_text(
                "Rayon threads for the FEM pipeline (contracts §15 \
                 RunOptions::threads). Empty = all cores; edited values are \
                 clamped to ≥ 1.",
            );
            if optional_drag(
                ui,
                &mut state.case.solver.threads,
                available_threads(),
                SPEED_COUNT,
                "threads",
            ) {
                state.case.solver.threads = state.case.solver.threads.map(|n| n.max(1));
                state.dirty = true;
                *edited = true;
            }
            ui.end_row();

            ui.label("processes").on_hover_text(
                "CFD MPI ranks (empty = serial, default 1; edited values are \
                 clamped to ≥ 1).",
            );
            if optional_drag(
                ui,
                &mut state.case.solver.processes,
                1,
                SPEED_COUNT,
                "ranks",
            ) {
                state.case.solver.processes = state.case.solver.processes.map(|n| n.max(1));
                state.dirty = true;
                *edited = true;
            }
            ui.end_row();

            ui.label("iterations")
                .on_hover_text("CFD steady iterations (empty = the solver default, 1000).");
            *edited |= optional_drag(
                ui,
                &mut state.case.solver.iterations,
                1000,
                SPEED_COUNT * 100.0,
                "",
            );
            ui.end_row();

            ui.label("residual_tolerance")
                .on_hover_text("CFD residualControl tolerance (empty = 1e-5).");
            *edited |= optional_drag(
                ui,
                &mut state.case.solver.residual_tolerance,
                1.0e-5,
                SPEED_TOLERANCE * 1_000.0,
                "",
            );
            ui.end_row();

            ui.label("newton_tolerance")
                .on_hover_text("Thermal radiation Newton tolerance, relative (empty = 1e-8).");
            *edited |= optional_drag(
                ui,
                &mut state.case.solver.newton_tolerance,
                1.0e-8,
                SPEED_TOLERANCE,
                "",
            );
            ui.end_row();

            ui.label("max_newton_iterations")
                .on_hover_text("Max Newton iterations for thermal radiation (empty = 30).");
            *edited |= optional_drag(
                ui,
                &mut state.case.solver.max_newton_iterations,
                30,
                SPEED_COUNT,
                "",
            );
            ui.end_row();

            ui.label("method").on_hover_text(
                "Linear solver for SPD FEM systems: auto (direct when the \
                 estimated factor fits the memory budget, otherwise PCG), \
                 direct (Cholesky), or pcg (Jacobi-preconditioned conjugate \
                 gradient).",
            );
            let current = state.case.solver.method.unwrap_or_default();
            if let Some(picked) = combo(
                ui,
                "fema_solver_method",
                current,
                &[
                    (SolverMethod::Auto, "auto"),
                    (SolverMethod::Direct, "direct"),
                    (SolverMethod::Pcg, "pcg"),
                ],
            ) && picked != current
            {
                state.case.solver.method = match picked {
                    SolverMethod::Auto => None,
                    other => Some(other),
                };
                state.dirty = true;
                *edited = true;
            }
            ui.end_row();

            ui.label("max_memory_mb").on_hover_text(
                "Upper bound for direct-factor working memory (MiB; empty = \
                 automatic 70 % of available RAM).",
            );
            if optional_drag(
                ui,
                &mut state.case.solver.max_memory_mb,
                1024,
                SPEED_COUNT * 64.0,
                "MiB",
            ) {
                state.case.solver.max_memory_mb =
                    state.case.solver.max_memory_mb.map(|n| n.max(16));
                state.dirty = true;
                *edited = true;
            }
            ui.end_row();

            ui.label("pcg_tolerance")
                .on_hover_text("Relative residual tolerance for PCG (empty = 1e-8).");
            if optional_drag(
                ui,
                &mut state.case.solver.pcg_tolerance,
                1.0e-8,
                SPEED_TOLERANCE,
                "",
            ) {
                state.case.solver.pcg_tolerance = state
                    .case
                    .solver
                    .pcg_tolerance
                    .filter(|t| t.is_finite() && *t > 0.0);
                state.dirty = true;
                *edited = true;
            }
            ui.end_row();

            ui.label("pcg_max_iterations")
                .on_hover_text("Maximum PCG iterations (empty = 5000).");
            if optional_drag(
                ui,
                &mut state.case.solver.pcg_max_iterations,
                100,
                SPEED_COUNT * 100.0,
                "",
            ) {
                state.case.solver.pcg_max_iterations =
                    state.case.solver.pcg_max_iterations.map(|n| n.max(1));
                state.dirty = true;
                *edited = true;
            }
            ui.end_row();
        });
}

/// The thread count the ＋ button for `threads` prefills: the machine's
/// available parallelism, falling back to 4.
#[must_use]
fn available_threads() -> usize {
    std::thread::available_parallelism().map_or(4, |n| n.get().max(1))
}

// --- shared egui building blocks (see panels::common) ---

/// Edits one `Option<T>` numeric field in place using the shared optional
/// numeric widget with analysis-panel tooltip wording.
fn optional_drag<T: Numeric>(
    ui: &mut Ui,
    value: &mut Option<T>,
    default: T,
    speed: f64,
    unit: &str,
) -> bool {
    common::optional_drag(
        ui,
        value,
        default,
        speed,
        unit,
        "Clear this setting (the documented default applies).",
        "value",
    )
}

// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use approx::assert_relative_eq;

    use fema_core::case::{BcSpec, LoadSpec, MaterialAssignment, TimeSpec};
    use fema_core::groups::GroupDef;
    use fema_core::material::MaterialRecord;

    use super::*;
    use crate::state::blank_case;

    /// A fixture state with two groups, one material, one structural BC and
    /// one structural load.
    fn fixture_state() -> AppState {
        let mut state = AppState::for_tests();
        state.case = blank_case();
        state.case.groups.insert(
            "top".to_owned(),
            GroupDef {
                faces: vec![1],
                ..GroupDef::default()
            },
        );
        state.case.groups.insert(
            "body".to_owned(),
            GroupDef {
                volumes: vec![1],
                ..GroupDef::default()
            },
        );
        state.case.materials.push(MaterialAssignment {
            name: "Steel".to_owned(),
            groups: vec!["body".to_owned()],
            orientation: None,
            properties: MaterialRecord::default(),
        });
        state.case.bcs.push(BcSpec::Fixed {
            group: "top".to_owned(),
        });
        state.case.loads.push(LoadSpec::Force {
            group: "top".to_owned(),
            vector: [0.0, 0.0, -100.0],
        });
        state.dirty = false;
        state
    }

    #[test]
    fn switch_analysis_kind_updates_and_keeps_shared_entries() {
        let mut state = fixture_state();
        let version_before = state.scene_version;
        let (groups_before, materials_before, bcs_before, loads_before) = (
            state.case.groups.clone(),
            state.case.materials.clone(),
            state.case.bcs.clone(),
            state.case.loads.clone(),
        );

        switch_analysis_kind(&mut state, AnalysisKind::ThermalSteady);
        assert_eq!(state.case.case.analysis, AnalysisKind::ThermalSteady);
        assert!(state.dirty, "the kind switch flags the document dirty");
        assert_eq!(
            state.scene_version, version_before,
            "the analysis kind does not affect the scene"
        );
        assert_eq!(state.case.groups, groups_before, "groups are kept");
        assert_eq!(state.case.materials, materials_before, "materials are kept");
        assert_eq!(
            state.case.bcs, bcs_before,
            "BCs are kept (warned about, not deleted)"
        );
        assert_eq!(state.case.loads, loads_before, "loads are kept");
        // Live validation ran: the structural BC no longer applies and the
        // report says so.
        let report = state.validation.as_ref().expect("report stored");
        assert!(
            report
                .diagnostics
                .iter()
                .any(|d| d.path == "bc[0]" && d.message.contains("structural")),
            "the switched-off BC must be flagged:\n{report}"
        );

        // Switching to the current kind is a no-op.
        state.dirty = false;
        switch_analysis_kind(&mut state, AnalysisKind::ThermalSteady);
        assert!(!state.dirty, "no change, no dirty flag");
    }

    #[test]
    fn inapplicable_entries_lists_mismatches_and_modal_ignored_loads() {
        let mut state = fixture_state();

        // Structural static: everything applies.
        assert!(inapplicable_entries(&state.case, AnalysisKind::StructuralStatic).is_empty());

        // Thermal transient: both entries are structural.
        let thermal = inapplicable_entries(&state.case, AnalysisKind::ThermalTransient);
        assert_eq!(thermal.len(), 2, "{thermal:?}");
        assert!(thermal[0].starts_with("bc[0]: fixed (structural"));
        assert!(thermal[1].starts_with("load[0]: force (structural"));

        // Modal: the load still "applies" (structural) but is ignored.
        switch_analysis_kind(&mut state, AnalysisKind::StructuralModal);
        let modal = inapplicable_entries(&state.case, AnalysisKind::StructuralModal);
        assert_eq!(modal.len(), 1, "{modal:?}");
        assert!(
            modal[0].starts_with("load[0]: force") && modal[0].contains("ignored in a modal"),
            "{modal:?}"
        );

        // CFD: both entries again.
        let cfd = inapplicable_entries(&state.case, AnalysisKind::CfdIncompressibleSteady);
        assert_eq!(cfd.len(), 2, "{cfd:?}");
    }

    #[test]
    fn solver_method_and_pcg_fields_round_trip_through_toml() {
        let mut state = fixture_state();
        set_solver_method(&mut state, Some(SolverMethod::Pcg));
        set_max_memory_mb(&mut state, Some(2048));
        set_pcg_tolerance(&mut state, Some(1.0e-9));
        set_pcg_max_iterations(&mut state, Some(250));
        assert_eq!(state.case.solver.method, Some(SolverMethod::Pcg));
        assert_eq!(state.case.solver.max_memory_mb, Some(2048));
        assert_eq!(state.case.solver.pcg_tolerance, Some(1.0e-9));
        assert_eq!(state.case.solver.pcg_max_iterations, Some(250));

        let text = state.case.to_toml_string().expect("serialize");
        assert!(text.contains("method = \"pcg\""), "{text}");
        let parsed = fema_core::case::Case::from_toml_str(&text).expect("parse");
        assert_eq!(parsed.solver, state.case.solver);

        // Auto is stored as None (default omitted); invalid values are
        // clamped or ignored.
        set_solver_method(&mut state, Some(SolverMethod::Auto));
        assert_eq!(state.case.solver.method, None);
        set_max_memory_mb(&mut state, Some(0));
        assert_eq!(state.case.solver.max_memory_mb, Some(16));
        set_pcg_tolerance(&mut state, Some(-1.0));
        assert_eq!(state.case.solver.pcg_tolerance, None);
        set_pcg_max_iterations(&mut state, Some(0));
        assert_eq!(state.case.solver.pcg_max_iterations, Some(1));
    }

    #[test]
    fn modal_fields_set_and_round_trip_through_toml() {
        let mut state = fixture_state();
        switch_analysis_kind(&mut state, AnalysisKind::StructuralModal);

        set_modal_fields(&mut state, 0, Some(5.0), 1.0e-6); // modes clamped ≥ 1
        let spec = state.case.modal.as_ref().expect("modal created");
        assert_eq!(spec.modes, 1, "modes clamped to ≥ 1");
        assert_eq!(spec.shift_hz, Some(5.0));
        assert_relative_eq!(spec.tolerance, 1.0e-6, epsilon = 1e-15);
        assert!(!spec.free_free, "schema default when the table is created");

        // Toggling free_free = true round-trips and is preserved (not reset
        // to false) by set_modal_fields.
        set_modal_free_free(&mut state, true);
        assert!(
            state.case.modal.as_ref().expect("modal kept").free_free,
            "set_modal_free_free sets the schema flag"
        );
        set_modal_fields(&mut state, 12, None, 1.0e-8);
        let spec = state.case.modal.as_ref().expect("modal kept");
        assert_eq!(spec.modes, 12);
        assert_eq!(spec.shift_hz, None);
        assert!(
            spec.free_free,
            "set_modal_fields preserves the case's free_free value"
        );

        // TOML round-trip preserves the whole table including free_free = true.
        let text = state.case.to_toml_string().expect("serialize");
        assert!(text.contains("free_free = true"), "TOML:\n{text}");
        let parsed = fema_core::case::Case::from_toml_str(&text).expect("parse");
        assert_eq!(parsed.modal, state.case.modal);
        assert!(
            parsed.modal.as_ref().is_some_and(|spec| spec.free_free),
            "free_free = true survives the round trip"
        );
    }

    #[test]
    fn transient_fields_and_output_times_round_trip_through_toml() {
        let mut state = fixture_state();
        switch_analysis_kind(&mut state, AnalysisKind::ThermalTransient);

        set_transient_fields(
            &mut state,
            2.0,
            0.1,
            TimeScheme::CrankNicolson,
            Some(293.15),
        );
        let spec = state.case.time.as_ref().expect("time created");
        assert_relative_eq!(spec.end, 2.0, epsilon = 1e-12);
        assert_relative_eq!(spec.step, 0.1, epsilon = 1e-12);
        assert_eq!(spec.scheme, TimeScheme::CrankNicolson);
        assert_eq!(spec.initial_temperature, Some(293.15));

        set_output_times(&mut state, vec![0.5, 1.0, 2.0]);
        let spec = state.case.time.as_ref().expect("time kept");
        assert_eq!(spec.output_times, vec![0.5, 1.0, 2.0]);

        // TOML round-trip preserves the whole table.
        let text = state.case.to_toml_string().expect("serialize");
        let parsed = fema_core::case::Case::from_toml_str(&text).expect("parse");
        assert_eq!(parsed.time, state.case.time);

        // set_output_times without a [time] table is a no-op.
        let mut fresh = fixture_state();
        fresh.dirty = false;
        set_output_times(&mut fresh, vec![1.0]);
        assert!(fresh.case.time.is_none());
        assert!(!fresh.dirty, "no-op helpers must not set the dirty flag");
    }

    #[test]
    fn expand_every_n_produces_strictly_positive_times() {
        // Every 2nd step of 0.1 s up to 1.0 s: 0.2 … 1.0 (t = 0 excluded —
        // the schema always includes it and validation wants (0, end]).
        let times = expand_every_n(1.0, 0.1, 2);
        assert_eq!(times.len(), 5);
        for (k, t) in times.iter().enumerate() {
            assert_relative_eq!(*t, 0.2 * (k as f64 + 1.0), epsilon = 1e-12);
        }
        assert_relative_eq!(times[4], 1.0, epsilon = 1e-12);

        // Every step: 10 times, the last exactly end.
        let times = expand_every_n(1.0, 0.1, 1);
        assert_eq!(times.len(), 10);
        assert_relative_eq!(times[9], 1.0, epsilon = 1e-12);

        // A stride beyond end yields nothing; n = 0 yields nothing.
        assert!(expand_every_n(1.0, 0.1, 20).is_empty());
        assert!(expand_every_n(1.0, 0.1, 0).is_empty());
        // Non-finite / non-positive inputs yield nothing.
        assert!(expand_every_n(1.0, 0.0, 1).is_empty());
        assert!(expand_every_n(1.0, -0.1, 1).is_empty());
        assert!(expand_every_n(f64::NAN, 0.1, 1).is_empty());

        // apply_every_n uses the table's own end/step.
        let mut state = fixture_state();
        switch_analysis_kind(&mut state, AnalysisKind::ThermalTransient);
        set_transient_fields(
            &mut state,
            1.0,
            0.1,
            TimeScheme::BackwardEuler,
            Some(293.15),
        );
        apply_every_n(&mut state, 3);
        let spec = state.case.time.as_ref().expect("time kept");
        let expected = [0.3, 0.6, 0.9]; // every 3rd step of 0.1 s up to 1.0 s
        assert_eq!(spec.output_times.len(), expected.len());
        for (actual, expected) in spec.output_times.iter().zip(expected) {
            assert_relative_eq!(*actual, expected, epsilon = 1e-12);
        }
        // n = 0 is a no-op (does not wipe the list).
        apply_every_n(&mut state, 0);
        let spec = state.case.time.as_ref().expect("kept");
        assert_eq!(spec.output_times.len(), 3);
        for (actual, expected) in spec.output_times.iter().zip(expected) {
            assert_relative_eq!(*actual, expected, epsilon = 1e-12);
        }
    }

    /// W8-19: the "＋ time" helper never appends a duplicate `end` — once
    /// the largest time reaches `end` there is no further candidate.
    #[test]
    fn next_output_time_stops_at_end() {
        // From an empty list: min(step, end).
        assert_relative_eq!(
            next_output_time(&[], 0.1, 1.0).expect("candidate"),
            0.1,
            epsilon = 1e-12
        );
        // From an existing list: largest + step, clamped to end.
        assert_relative_eq!(
            next_output_time(&[0.1, 0.2], 0.1, 1.0).expect("candidate"),
            0.3,
            epsilon = 1e-12
        );
        assert_relative_eq!(
            next_output_time(&[0.95], 0.1, 1.0).expect("candidate"),
            1.0,
            epsilon = 1e-12 // clamped to end
        );
        // The largest time already equals end: nothing to append.
        assert!(next_output_time(&[0.3, 1.0], 0.1, 1.0).is_none());
        // end == 0 (degenerate): nothing to append either.
        assert!(next_output_time(&[], 0.1, 0.0).is_none());
    }

    #[test]
    fn threads_and_processes_clamp_to_at_least_one() {
        let mut state = fixture_state();
        state.dirty = false;

        set_threads(&mut state, Some(0));
        assert_eq!(state.case.solver.threads, Some(1), "threads clamped ≥ 1");
        assert!(state.dirty);

        set_threads(&mut state, Some(8));
        assert_eq!(state.case.solver.threads, Some(8));

        set_threads(&mut state, None);
        assert_eq!(state.case.solver.threads, None, "None keeps all cores");

        set_processes(&mut state, Some(0));
        assert_eq!(
            state.case.solver.processes,
            Some(1),
            "processes clamped ≥ 1"
        );

        set_processes(&mut state, None);
        assert_eq!(state.case.solver.processes, None);
    }

    #[test]
    fn cfd_fields_set_and_round_trip_through_toml() {
        let mut state = fixture_state();
        switch_analysis_kind(&mut state, AnalysisKind::CfdIncompressibleSteady);

        add_cfd_section(&mut state);
        let spec = state.case.cfd.as_ref().expect("cfd created");
        assert_eq!(spec.flow, FlowType::External);
        assert_eq!(spec.turbulence, TurbulenceModel::KOmegaSst);
        assert_eq!(spec.fluid, "air");
        assert!(
            spec.domain.is_some(),
            "external flow is created with a default domain table"
        );

        // Internal flow drops the domain padding (dead data) and wants a point.
        set_cfd_flow(&mut state, FlowType::Internal);
        let spec = state.case.cfd.as_ref().expect("cfd kept");
        assert_eq!(spec.flow, FlowType::Internal);
        assert!(spec.domain.is_none(), "external padding cleared");
        set_cfd_location_in_mesh(&mut state, Some([0.5, 0.5, 0.1]));

        set_cfd_turbulence(&mut state, TurbulenceModel::KEpsilon);
        set_cfd_fluid(&mut state, "custom");
        let spec = state.case.cfd.as_ref().expect("cfd kept");
        assert_eq!(spec.turbulence, TurbulenceModel::KEpsilon);
        assert!(
            spec.fluid_properties.is_some(),
            "custom fluid prefills documented properties"
        );
        set_cfd_fluid_properties(
            &mut state,
            Some(FluidProperties {
                density: 998.0,
                kinematic_viscosity: 1.0e-6,
                specific_heat: Some(4184.0),
                prandtl: Some(7.0),
                molar_mass: None,
            }),
        );
        set_cfd_background_size(&mut state, 0.05);
        set_cfd_surface_level(&mut state, [1, 3]);
        set_cfd_layers(&mut state, 4);

        // Back to external: the point is dropped, a default domain returns.
        set_cfd_flow(&mut state, FlowType::External);
        let spec = state.case.cfd.as_ref().expect("cfd kept");
        assert!(spec.location_in_mesh.is_none(), "internal point cleared");
        assert!(spec.domain.is_some(), "external domain (re)created");
        set_cfd_domain(
            &mut state,
            Some(DomainSpec {
                upstream: 2.0,
                downstream: 4.0,
                lateral: 2.0,
            }),
        );

        // TOML round-trip preserves the whole section.
        let text = state.case.to_toml_string().expect("serialize");
        let parsed = fema_core::case::Case::from_toml_str(&text).expect("parse");
        assert_eq!(parsed.cfd, state.case.cfd);

        // CFD helpers are no-ops without a [cfd] section.
        let mut fresh = fixture_state();
        fresh.dirty = false;
        set_cfd_flow(&mut fresh, FlowType::Internal);
        set_cfd_turbulence(&mut fresh, TurbulenceModel::Laminar);
        set_cfd_fluid(&mut fresh, "water");
        set_cfd_fluid_properties(&mut fresh, None);
        set_cfd_location_in_mesh(&mut fresh, Some([0.0, 0.0, 0.0]));
        set_cfd_domain(&mut fresh, None);
        set_cfd_background_size(&mut fresh, 1.0);
        set_cfd_surface_level(&mut fresh, [2, 2]);
        set_cfd_layers(&mut fresh, 0);
        assert!(fresh.case.cfd.is_none());
        assert!(!fresh.dirty, "no-op helpers must not set the dirty flag");
    }

    #[test]
    fn transient_cfd_diagnoses_missing_tables_then_clears() {
        let mut state = fixture_state();
        switch_analysis_kind(&mut state, AnalysisKind::CfdIncompressibleTransient);

        // Without [cfd], validation demands it first (the [time] check of the
        // CFD validator runs after the [cfd] census); the panel filter carries
        // the analysis/time/cfd findings but excludes the per-entry
        // bc/load/material paths (their panels show those).
        let report = state.validation.as_ref().expect("report stored");
        let filtered = panel_diagnostics(report);
        assert!(
            filtered.iter().all(|d| {
                ["case.", "modal", "time", "solver", "cfd"]
                    .iter()
                    .any(|p| d.path.starts_with(p))
            }),
            "the panel filter must exclude bc/load/material paths:\n{report}"
        );
        assert!(
            filtered.iter().any(|d| d.path == "cfd"),
            "the missing [cfd] table must surface:\n{report}"
        );

        // Adding the tables clears the table-level findings; what remains of
        // the CFD census sits on bc-level paths (excluded from this panel).
        add_cfd_section(&mut state);
        let report = state.validation.as_ref().expect("report stored");
        assert!(
            report.diagnostics.iter().any(|d| d.path == "time"),
            "a transient CFD without [time] must surface once [cfd] exists:\n{report}"
        );
        set_transient_fields(
            &mut state,
            5.0,
            0.01,
            TimeScheme::BackwardEuler,
            None, // CFD has no initial temperature
        );
        let report = state.validation.as_ref().expect("report stored");
        assert!(
            report.diagnostics.iter().all(|d| d.path != "time"),
            "the [time] error must clear once the table is valid:\n{report}"
        );
        assert!(
            report.diagnostics.iter().all(|d| d.path != "cfd"),
            "the [cfd] error must clear once the section exists:\n{report}"
        );
        let spec = state.case.time.as_ref().expect("time created");
        assert_eq!(spec.initial_temperature, None);
        assert_relative_eq!(spec.end, 5.0, epsilon = 1e-12);
    }

    /// W8-9: the schema makes `[cfd.fluid_properties]` an override for *any*
    /// fluid preset, so switching air → water → air must never delete a
    /// legal user table; only the properties editor's explicit clear
    /// ([`set_cfd_fluid_properties`] with `None`) removes it.
    #[test]
    fn fluid_preset_switches_keep_the_fluid_properties_override() {
        let mut state = fixture_state();
        switch_analysis_kind(&mut state, AnalysisKind::CfdIncompressibleSteady);
        add_cfd_section(&mut state);

        let custom = FluidProperties {
            density: 1234.5,
            kinematic_viscosity: 2.5e-5,
            specific_heat: None,
            prandtl: None,
            molar_mass: None,
        };
        set_cfd_fluid(&mut state, "custom");
        set_cfd_fluid_properties(&mut state, Some(custom.clone()));

        // air → water: the override table survives (schema: it wins anyway).
        set_cfd_fluid(&mut state, "air");
        set_cfd_fluid(&mut state, "water");
        let spec = state.case.cfd.as_ref().expect("cfd kept");
        assert_eq!(spec.fluid, "water");
        assert_eq!(
            spec.fluid_properties,
            Some(custom),
            "a legal [cfd.fluid_properties] override must survive preset switches"
        );

        // The explicit clear affordance is the only removal path.
        set_cfd_fluid_properties(&mut state, None);
        let spec = state.case.cfd.as_ref().expect("cfd kept");
        assert_eq!(spec.fluid, "water", "the preset is untouched by the clear");
        assert!(spec.fluid_properties.is_none(), "explicit clear removes it");

        // Switching to custom without properties prefills again.
        set_cfd_fluid(&mut state, "custom");
        let spec = state.case.cfd.as_ref().expect("cfd kept");
        assert_eq!(
            spec.fluid_properties,
            Some(default_fluid_properties()),
            "custom without properties prefills documented air-like values"
        );
    }

    #[test]
    fn set_transient_fields_requires_time_for_validation_to_clear() {
        let mut state = fixture_state();
        switch_analysis_kind(&mut state, AnalysisKind::ThermalTransient);
        // Without [time], validation demands the table.
        let report = state.validation.as_ref().expect("report stored");
        assert!(
            report
                .diagnostics
                .iter()
                .any(|d| d.path == "time" && d.message.contains("[time]")),
            "diagnostics:\n{report}"
        );
        // Adding the fields (with the initial temperature) clears it.
        set_transient_fields(
            &mut state,
            1.0,
            0.01,
            TimeScheme::BackwardEuler,
            Some(293.15),
        );
        let report = state.validation.as_ref().expect("report stored");
        assert!(
            report
                .diagnostics
                .iter()
                .all(|d| !d.path.starts_with("time")),
            "the [time] errors must clear once the table is valid:\n{report}"
        );
    }

    /// The Solve…/Report… buttons exist in the panel and are blocked with an
    /// inline explanation while the document is unsaved; the headless render
    /// drives `show` through `panels::common::render_texts`.
    #[test]
    fn run_section_renders_solve_and_report_buttons_with_blockers() {
        let mut state = fixture_state();

        // Unsaved document: both buttons are blocked with a message that
        // names the reason and the fix.
        assert!(solve_run_blocker(&state).is_some_and(|m| m.contains("Save the case")));
        assert!(report_run_blocker(&state).is_some_and(|m| m.contains("Save the case")));
        let texts = crate::panels::common::render_texts(&mut state, 320.0, 600.0, show);
        assert!(
            texts.iter().any(|text| text.contains("Solve…")),
            "the Solve… button must render: {texts:?}"
        );
        assert!(
            texts.iter().any(|text| text.contains("Report…")),
            "the Report… button must render: {texts:?}"
        );
        assert!(
            texts
                .iter()
                .any(|text| text.contains("Solve: Save the case")),
            "the blocker must be visible inline: {texts:?}"
        );

        // Saved and clean: both blockers clear.
        state.case_path = Some(std::path::PathBuf::from("/tmp/case.toml"));
        state.dirty = false;
        assert_eq!(solve_run_blocker(&state), None);
        assert_eq!(report_run_blocker(&state), None);
        let texts = crate::panels::common::render_texts(&mut state, 320.0, 600.0, show);
        assert!(
            !texts.iter().any(|text| text.contains("Solve: ")),
            "no inline blocker once saved: {texts:?}"
        );

        // A busy job slot and a dirty document block both actions again.
        state.jobs.kind = Some(crate::jobs::JobKind::Mesh);
        assert!(
            solve_run_blocker(&state).is_some_and(|m| m.contains("already running")),
            "a busy job slot blocks Solve"
        );
        assert!(
            report_run_blocker(&state).is_some_and(|m| m.contains("already running")),
            "a busy job slot blocks Report"
        );
        state.jobs.kind = None;
        state.dirty = true;
        assert!(
            solve_run_blocker(&state).is_some_and(|m| m.contains("Save the case before solving"))
        );
        assert!(
            report_run_blocker(&state)
                .is_some_and(|m| m.contains("Save the case before generating the report"))
        );
    }

    #[test]
    fn solver_and_time_optional_extras_survive_a_round_trip() {
        let mut state = fixture_state();
        set_threads(&mut state, Some(4));
        set_processes(&mut state, Some(2));

        let text = state.case.to_toml_string().expect("serialize");
        let parsed = fema_core::case::Case::from_toml_str(&text).expect("parse");
        assert_eq!(parsed.solver.threads, Some(4));
        assert_eq!(parsed.solver.processes, Some(2));

        // A TimeSpec round-trips including its optional extras.
        switch_analysis_kind(&mut state, AnalysisKind::ThermalTransient);
        set_transient_fields(&mut state, 1.0, 0.1, TimeScheme::BackwardEuler, Some(300.0));
        if let Some(time) = state.case.time.as_mut() {
            time.write_interval = Some(0.5);
            time.max_courant = Some(2.0);
        }
        let text = state.case.to_toml_string().expect("serialize");
        let parsed = fema_core::case::Case::from_toml_str(&text).expect("parse");
        assert_eq!(
            parsed.time,
            Some(TimeSpec {
                initial_temperature: Some(300.0),
                end: 1.0,
                step: 0.1,
                scheme: TimeScheme::BackwardEuler,
                output_times: Vec::new(),
                output_every: None,
                write_interval: Some(0.5),
                max_courant: Some(2.0),
            })
        );
    }
}
