//! CFD setup, validation, run wiring and result display — task M5-19.
//!
//! The panel is a free function [`show`] with the contracts §16 signature
//! `pub fn show(ui: &mut egui::Ui, state: &mut AppState)`. It complements the
//! M4-15 `[cfd]` form (the settings editor) with the CFD-specific workflow:
//!
//! 1. **Validation highlights.** The M0-07 case validation diagnostics that
//!    concern CFD settings and BCs ([`cfd_case_diagnostics`]) are listed
//!    inline (missing inlet/outlet, bad flow padding, compressible inlet
//!    temperature, …). When geometry is loaded the full
//!    [`fema_cfd::plan_case`] check runs too ([`cfd_plan_result`]), surfacing
//!    patch-naming conflicts (`AmbiguousPatch`, duplicate/sanitized group
//!    collisions) and other plan errors before anything is written. Without
//!    geometry the panel shows guidance and validates the case-only findings
//!    first.
//! 2. **Run via the background job system.** [`start_cfd_job`] starts a
//!    [`JobKind::Solve`] job on the saved case file (the same job pipeline as
//!    the CLI; unsaved edits block the run). Live solver residuals arrive as
//!    additive [`crate::jobs::JobEvent::Residuals`] events: they are streamed
//!    into the log panel, retained (last
//!    [`crate::jobs::MAX_JOB_RESIDUALS`] events) in
//!    [`crate::jobs::JobState::residuals`], and drawn with M4-23's
//!    [`crate::plots::residual_plot`] while the job runs. The panel requests
//!    repaints every [`LIVE_RESIDUAL_REPAINT_MS`] (4 Hz, above the required
//!    2 Hz floor) while a job is active.
//! 3. **Result display.** The loaded CFD `ResultSet` is shown through the
//!    shared results selector/contour/glyph/streamline controls
//!    ([`crate::results_view::show_tree_section`]); the CFD summary cards
//!    ([`show_summary_cards`]), drag/lift force plots, residual convergence
//!    plots and the wall y+ table ([`show_yplus_table`]) are rendered from
//!    `Summary::Cfd`. Unstructured skins come from
//!    `fema_post::viz::skin_from_unstructured`; their vertices are remapped
//!    onto global volume point ids (W10-9) so CFD Point fields (`U`, `T`, …)
//!    contour correctly, volume Cell fields (`p`, turbulence scalars) are
//!    sampled by nearest cell centre, and patch-only fields (`yPlus`,
//!    `wallShearStress`) map through the patch-local skin layout (W10-6).
//!
//! # Manual smoke checklist (gated OpenFOAM integration is too heavy for GUI
//! tests)
//!
//! 1. Open a valid external CFD case with a geometry file and an imported
//!    mesh/geometry; confirm the inline CFD validation section shows
//!    `✓ plan OK` and the planned solver/patch list.
//! 2. Remove the outlet BC (or make two groups claim one face) and confirm
//!    the inline highlight names the offending `bc`/`cfd` path or patch
//!    conflict from `plan_case`.
//! 3. Save the case, press **Run CFD** and watch the log panel receive
//!    `[info] cfd: iteration N: …` lines while the mini residual plot grows
//!    at ≥ 2 Hz; cancel from the log panel or Ctrl+C and confirm a clean
//!    cancellation with no results loaded. (End-to-end execution is blocked
//!    on M5-18 / wave 14; the panel shows a notice and the job surfaces the
//!    pipeline error until then.)
//! 4. After a successful run, confirm the results load automatically:
//!    - the field selector lists CFD names (`U`, `p`, `T`, `k`, `epsilon`,
//!      `omega`, `nut`, `yPlus`, `wallShearStress` present in the data);
//!    - selecting a Point field (`U` magnitude/component) contours the
//!      unstructured patch skin and the legend updates;
//!    - Vector glyphs on `U` and Streamlines draw on the unstructured mesh;
//!    - the CFD summary cards show solver/iterations/converged/Cd/Cl/forces;
//!    - the y+ table lists each wall patch;
//!    - the residual and force-history plots render from `summary.json`.
//! 5. Patch boundaries in the viewport are colored distinctly per CFD patch
//!    (inlet/outlet/walls/…) when no contour is active.

use std::path::PathBuf;
use std::sync::Arc;

use egui::{Color32, RichText, Ui};

use fema_cfd::{CfdPlan, PatchKind, plan_case, validate_patch_consistency};
use fema_core::case::{
    AnalysisKind, Diagnostic, FlowType, LoadedCase, Physics, Severity, TurbulenceModel,
    ValidationReport,
};
use fema_core::progress::LogLevel;
use fema_pipeline::RunOptions;
use fema_post::summary::{CfdSummary, YPlusStats};

use crate::jobs::{self, JobKind};
use crate::state::AppState;

/// Repaint interval while live residuals/job progress are shown [ms]
/// (4 Hz; the task requires at least 2 Hz).
pub const LIVE_RESIDUAL_REPAINT_MS: u64 = 250;

/// User-visible notice that end-to-end CFD GUI job execution is blocked on
/// task M5-18 (pipeline CFD stage, wave 14) while validation/preview/residual
/// state logic is complete (W10-16).
pub const CFD_PIPELINE_BLOCKED_ON_M5_18: &str = "End-to-end CFD job execution through the pipeline CFD stage \
     is blocked on M5-18 (pipeline CFD stage, wave 14). Validation, plan preview \
     and live residual state handling are complete now.";

// ---------------------------------------------------------------------------
// Pure helpers (no egui; covered by unit tests)
// ---------------------------------------------------------------------------

/// The M0-07 validation diagnostics relevant to CFD: `[cfd]` settings
/// (`cfd`, `cfd.*`), CFD BC entries (`bc`, `bc[...]`), transient output
/// (`time*`) and solver process/thread settings (`solver*`). Materials,
/// mesh sizing, groups and loads belong to their own panels.
#[must_use]
pub fn cfd_case_diagnostics(report: &ValidationReport) -> Vec<&Diagnostic> {
    report
        .diagnostics
        .iter()
        .filter(|diagnostic| {
            let path = diagnostic.path.as_str();
            path == "cfd"
                || path.starts_with("cfd.")
                || path == "bc"
                || path.starts_with("bc[")
                || path == "time"
                || path.starts_with("time.")
                || path == "solver"
                || path.starts_with("solver.")
        })
        .collect()
}

/// Wraps the in-memory GUI document as a [`LoadedCase`] for `plan_case`
/// (which only reads the case and uses `path` for error messages). An
/// unsaved document gets a synthetic `<name>.toml` path and `.` directory.
#[must_use]
pub fn loaded_case_from_state(state: &AppState) -> LoadedCase {
    let path = state
        .case_path
        .clone()
        .unwrap_or_else(|| PathBuf::from(format!("{}.toml", state.case.case.name)));
    let dir = state
        .case_path
        .as_ref()
        .and_then(|case_path| case_path.parent())
        .map(|parent| {
            parent
                .canonicalize()
                .unwrap_or_else(|_| parent.to_path_buf())
        })
        .unwrap_or_else(|| PathBuf::from("."));
    LoadedCase {
        case: state.case.clone(),
        path,
        dir,
    }
}

/// Runs the full CFD plan validation (`plan_case` + patch-consistency
/// check) against the GUI document and loaded geometry.
///
/// Returns `None` when no geometry is loaded yet (case-only diagnostics are
/// still available from [`cfd_case_diagnostics`]); `Some(Ok(plan))` for a
/// consistent plan; `Some(Err(message))` with the user-facing
/// `plan_case`/consistency error text naming the offending case entry,
/// patch or face.
#[must_use]
pub fn cfd_plan_result(state: &AppState) -> Option<Result<CfdPlan, String>> {
    let geometry = state.geometry.as_deref()?;
    let loaded = loaded_case_from_state(state);
    Some(match plan_case(&loaded, geometry) {
        Ok(plan) => match validate_patch_consistency(&plan) {
            Ok(()) => Ok(plan),
            Err(error) => Err(error.to_string()),
        },
        Err(error) => Err(error.to_string()),
    })
}

/// Stable key of all state that affects CFD case validation and
/// [`plan_case`]: the serialized case document (a content fingerprint that
/// changes on every document edit), `scene_version`, and the identity of the
/// loaded geometry/mesh/material-library Arcs plus the case path (which
/// determines the relative geometry directory and validation context).
///
/// Used by [`CfdValidationCache`] so the CFD panel does not re-run
/// `run_validation` + `plan_case` every frame while open (W10-17).
#[must_use]
pub fn cfd_validation_cache_key(state: &AppState) -> u64 {
    use std::hash::{Hash, Hasher};

    let mut hasher = std::collections::hash_map::DefaultHasher::new();
    state.scene_version.hash(&mut hasher);
    state.case_path.hash(&mut hasher);
    state
        .geometry
        .as_ref()
        .map_or(0_usize, |geometry| Arc::as_ptr(geometry) as usize)
        .hash(&mut hasher);
    state
        .mesh
        .as_ref()
        .map_or(0_usize, |mesh| Arc::as_ptr(mesh) as usize)
        .hash(&mut hasher);
    (Arc::as_ptr(&state.library) as usize).hash(&mut hasher);
    match state.case.to_toml_string() {
        Ok(text) => text.hash(&mut hasher),
        // Serialization is expected to succeed for an in-memory Case; the
        // Debug fallback still changes on document edits if it ever fails.
        Err(_) => format!("{:?}", state.case).hash(&mut hasher),
    }
    hasher.finish()
}

/// Cached CFD validation report and plan result (W10-17): recomputed only
/// when [`cfd_validation_cache_key`] changes or an explicit refresh is
/// requested.
#[derive(Debug, Clone)]
pub struct CfdValidationCache {
    /// [`cfd_validation_cache_key`] of the state this entry was computed from.
    pub key: u64,
    /// Case validation report (input to [`cfd_case_diagnostics`]).
    pub report: ValidationReport,
    /// Full `plan_case` + patch-consistency result (`None` without geometry).
    pub plan: Option<Result<CfdPlan, String>>,
}

impl CfdValidationCache {
    /// Computes a fresh cache entry for `state`.
    #[must_use]
    pub fn compute(state: &AppState) -> Self {
        let key = cfd_validation_cache_key(state);
        Self::compute_for_key(state, key)
    }

    /// Computes a fresh entry under an already calculated `key`.
    fn compute_for_key(state: &AppState, key: u64) -> Self {
        Self {
            key,
            report: crate::panels::validation::run_validation(state),
            plan: cfd_plan_result(state),
        }
    }

    /// Reuses `previous` when its key matches the current state and
    /// `refresh` is false; otherwise computes a fresh entry. The returned
    /// bool is `true` when a recomputation happened.
    #[must_use]
    pub fn get(state: &AppState, previous: Option<Self>, refresh: bool) -> (Self, bool) {
        let key = cfd_validation_cache_key(state);
        if !refresh
            && let Some(cached) = previous
            && cached.key == key
        {
            return (cached, false);
        }
        (Self::compute_for_key(state, key), true)
    }
}

/// Solver name for a CFD analysis kind (mirrors contracts §13 `CfdPlan`),
/// or `None` for non-CFD kinds.
#[must_use]
pub fn cfd_solver_for_kind(kind: AnalysisKind) -> Option<&'static str> {
    match kind {
        AnalysisKind::CfdIncompressibleSteady => Some("simpleFoam"),
        AnalysisKind::CfdIncompressibleTransient => Some("pimpleFoam"),
        AnalysisKind::CfdCompressibleSteady => Some("rhoSimpleFoam"),
        AnalysisKind::CfdCompressibleTransient => Some("rhoPimpleFoam"),
        _ => None,
    }
}

/// Human-readable patch-kind label for the plan summary.
#[must_use]
pub fn patch_kind_label(kind: PatchKind) -> &'static str {
    match kind {
        PatchKind::Inlet => "inlet",
        PatchKind::Outlet => "outlet",
        PatchKind::Wall => "wall",
        PatchKind::Slip => "slip",
        PatchKind::Symmetry => "symmetry",
        PatchKind::FarField => "far_field",
        PatchKind::Background => "background",
    }
}

/// One-line summary of a validated [`CfdPlan`] (solver, cell counts, flow
/// type, patches with kinds) for the inline validation highlight.
#[must_use]
pub fn cfd_plan_summary(plan: &CfdPlan) -> String {
    let patches: Vec<String> = plan
        .patches
        .iter()
        .map(|patch| format!("{} ({})", patch.name, patch_kind_label(patch.kind)))
        .collect();
    format!(
        "{} · {} flow · cells {}×{}×{} · patches: {}",
        plan.solver,
        if plan.is_internal() {
            "internal"
        } else {
            "external"
        },
        plan.cells[0],
        plan.cells[1],
        plan.cells[2],
        if patches.is_empty() {
            "none".to_owned()
        } else {
            patches.join(", ")
        }
    )
}

/// Why the "Run CFD" action is unavailable, or `None` when ready to start.
#[must_use]
pub fn cfd_run_blocker(state: &AppState) -> Option<String> {
    if state.jobs.is_busy() {
        return Some("A background job is already running — wait or cancel it first.".to_owned());
    }
    if state.case.case.analysis.physics() != Physics::Cfd {
        return Some("Switch the analysis kind to a CFD analysis first.".to_owned());
    }
    if state.case.cfd.is_none() {
        return Some("Add [cfd] settings first.".to_owned());
    }
    if state.case_path.is_none() {
        return Some("Save the case to a file before running CFD.".to_owned());
    }
    if state.dirty {
        return Some(
            "Save the case before running CFD — the job reads the saved case file.".to_owned(),
        );
    }
    None
}

/// Starts the CFD pipeline run as a background [`JobKind::Solve`] job.
///
/// On success the shared job system streams logs and residuals into
/// [`AppState`] and auto-loads the result set (including the unstructured
/// CFD mesh and `Summary::Cfd`) when the job finishes. End-to-end execution
/// is currently blocked on task M5-18 (pipeline CFD stage, wave 14); until
/// then the pipeline returns its "not implemented yet" error through the
/// normal job failure path.
///
/// # Errors
/// The blocker message when the case is unsaved/dirty, not a CFD case, has
/// no `[cfd]` table, or another job is running; or the job-start refusal.
pub fn start_cfd_job(state: &mut AppState) -> Result<(), String> {
    if let Some(blocker) = cfd_run_blocker(state) {
        return Err(blocker);
    }
    let Some(path) = state.case_path.clone() else {
        return Err("Save the case to a file before running CFD.".to_owned());
    };
    jobs::start(JobKind::Solve, &path, &RunOptions::default(), state)
}

/// Formats an optional scalar for the CFD summary cards (`—` when absent or
/// non-finite).
fn fmt_optional(value: Option<f64>) -> String {
    match value {
        Some(value) if value.is_finite() => format!("{value:.6}"),
        _ => "—".to_owned(),
    }
}

/// Formats a 3-vector compactly for the summary cards.
fn fmt_vec3(vector: [f64; 3]) -> String {
    if vector.iter().all(|value| value.is_finite()) {
        format!("({:.4e}, {:.4e}, {:.4e})", vector[0], vector[1], vector[2])
    } else {
        "—".to_owned()
    }
}

/// Key CFD result cards derived from a [`CfdSummary`]: solver, iterations,
/// convergence, drag/lift coefficients, pressure drop, force/moment
/// components, `checkMesh` verdict and mesh counts. Rows are
/// `(label, value)` pairs; missing optional results show `—`.
#[must_use]
pub fn cfd_summary_cards(summary: &CfdSummary) -> Vec<(String, String)> {
    let mut cards = vec![
        (
            "Solver".to_owned(),
            if summary.solver.is_empty() {
                "—".to_owned()
            } else {
                summary.solver.clone()
            },
        ),
        ("Iterations".to_owned(), summary.iterations.to_string()),
        (
            "Converged".to_owned(),
            if summary.converged {
                "yes".to_owned()
            } else {
                "no".to_owned()
            },
        ),
        ("Cd".to_owned(), fmt_optional(summary.drag_coefficient)),
        ("Cl".to_owned(), fmt_optional(summary.lift_coefficient)),
        (
            "Pressure drop [Pa]".to_owned(),
            fmt_optional(summary.pressure_drop),
        ),
    ];
    if let Some(force) = &summary.force {
        cards.push(("Total force [N]".to_owned(), fmt_vec3(force.total)));
        cards.push(("Pressure force [N]".to_owned(), fmt_vec3(force.pressure)));
        cards.push(("Viscous force [N]".to_owned(), fmt_vec3(force.viscous)));
        cards.push(("Moment [N·m]".to_owned(), fmt_vec3(force.moment)));
    } else {
        cards.push(("Total force [N]".to_owned(), "—".to_owned()));
    }
    if let Some(check) = &summary.check_mesh {
        cards.push((
            "checkMesh".to_owned(),
            if check.ok {
                format!("OK ({} cells)", check.cells)
            } else {
                format!("{} failed check(s)", check.failed_checks)
            },
        ));
    }
    cards.push((
        "Mesh".to_owned(),
        format!(
            "{} points · {} cells",
            summary.mesh.n_nodes, summary.mesh.n_elements
        ),
    ));
    cards
}

/// Formats one y+ statistic row `(patch, min, max, average)`.
#[must_use]
pub fn yplus_row(stats: &YPlusStats) -> (String, String, String, String) {
    (
        stats.patch.clone(),
        fmt_optional(Some(stats.min)),
        fmt_optional(Some(stats.max)),
        fmt_optional(Some(stats.average)),
    )
}

// ---------------------------------------------------------------------------
// egui rendering (shared with results_view)
// ---------------------------------------------------------------------------

/// CFD result summary cards (forces, coefficients, convergence, mesh).
pub fn show_summary_cards(ui: &mut Ui, summary: &CfdSummary) {
    ui.add_space(4.0);
    ui.separator();
    ui.label(RichText::new("CFD key results").strong());
    egui::Grid::new("fema_cfd_summary_cards")
        .num_columns(2)
        .spacing([8.0, 2.0])
        .show(ui, |ui| {
            for (label, value) in cfd_summary_cards(summary) {
                ui.label(RichText::new(label).weak().small());
                ui.label(value);
                ui.end_row();
            }
        });
}

/// Wall y+ statistics table (one row per wall patch from `summary.json`).
pub fn show_yplus_table(ui: &mut Ui, rows: &[YPlusStats]) {
    ui.add_space(4.0);
    ui.separator();
    ui.label(RichText::new("y+ by wall patch").strong());
    if rows.is_empty() {
        ui.label(
            RichText::new("no wall y+ statistics in this summary")
                .weak()
                .small(),
        );
        return;
    }
    egui::Grid::new("fema_cfd_yplus_table")
        .num_columns(4)
        .spacing([10.0, 2.0])
        .striped(true)
        .show(ui, |ui| {
            ui.strong("Patch");
            ui.strong("min");
            ui.strong("max");
            ui.strong("average");
            ui.end_row();
            for stats in rows {
                let (patch, min, max, average) = yplus_row(stats);
                ui.label(patch);
                ui.label(min);
                ui.label(max);
                ui.label(average);
                ui.end_row();
            }
        });
}

/// Renders the CFD setup, validation, run and results panel (contracts §16
/// panel signature).
pub fn show(ui: &mut Ui, state: &mut AppState) {
    ui.heading("CFD setup");
    ui.add_space(4.0);

    let kind = state.case.case.analysis;
    if kind.physics() != Physics::Cfd {
        ui.horizontal_wrapped(|ui| {
            ui.colored_label(Color32::YELLOW, "⚠");
            ui.label(format!(
                "The current analysis is '{}'; choose a CFD analysis in the \
                 Analysis & solver panel to run CFD.",
                kind.as_str()
            ));
        });
    }

    if state.case.cfd.is_none() {
        ui.label(
            RichText::new("No [cfd] table yet — add one to configure the CFD case.")
                .weak()
                .small(),
        );
        if ui
            .button("＋ [cfd] section")
            .on_hover_text("Add the default [cfd] setup (external flow, kOmegaSST, air).")
            .clicked()
        {
            crate::panels::analysis::add_cfd_section(state);
        }
    } else {
        setup_summary(ui, state);
    }

    ui.add_space(6.0);
    ui.separator();
    validation_section(ui, state);

    ui.add_space(6.0);
    ui.separator();
    run_section(ui, state);

    if kind.physics() == Physics::Cfd || state.results.is_some() {
        ui.add_space(6.0);
        ui.separator();
        ui.strong("CFD results");
        crate::results_view::show_tree_section(ui, state);
    }
}

/// Compact read-only summary of the `[cfd]` settings (the editable form
/// lives in the M4-15 Analysis & solver panel).
fn setup_summary(ui: &mut Ui, state: &AppState) {
    let Some(cfd) = state.case.cfd.as_ref() else {
        return;
    };
    let solver = cfd_solver_for_kind(state.case.case.analysis).unwrap_or("(not a CFD analysis)");
    let flow = match cfd.flow {
        FlowType::External => "external",
        FlowType::Internal => "internal",
    };
    let turbulence = match cfd.turbulence {
        TurbulenceModel::Laminar => "laminar",
        TurbulenceModel::KEpsilon => "k-epsilon",
        TurbulenceModel::RealizableKE => "realizable k-epsilon",
        TurbulenceModel::KOmegaSst => "k-omega SST",
    };
    ui.label(format!(
        "{solver} · {flow} flow · {turbulence} · fluid {}",
        cfd.fluid
    ));
    ui.label(
        RichText::new("Edit the [cfd] fields in the Analysis & solver panel.")
            .weak()
            .small(),
    );
}

/// egui temp-data key of the cached CFD validation/plan result.
fn validation_cache_id() -> egui::Id {
    egui::Id::unique("fema_cfd_validation_cache")
}

/// Inline CFD validation highlights: M0-07 case diagnostics plus the full
/// `plan_case` result when geometry is loaded. Both are cached in egui temp
/// data keyed by [`cfd_validation_cache_key`] (W10-17), so an unchanged
/// document reuses the previous result instead of recomputing every frame;
/// the "Refresh" button is the explicit refresh path.
fn validation_section(ui: &mut Ui, state: &AppState) {
    let mut refresh = false;
    ui.horizontal(|ui| {
        ui.label(RichText::new("CFD validation").strong());
        if ui
            .small_button("Refresh")
            .on_hover_text("Re-run case validation and the full CFD plan check now.")
            .clicked()
        {
            refresh = true;
        }
    });

    let cache_id = validation_cache_id();
    let previous = ui
        .ctx()
        .data_mut(|d| d.get_temp::<CfdValidationCache>(cache_id));
    let (cache, recomputed) = CfdValidationCache::get(state, previous, refresh);
    if recomputed {
        ui.ctx()
            .data_mut(|d| d.insert_temp(cache_id, cache.clone()));
    }

    let diagnostics = cfd_case_diagnostics(&cache.report);
    if diagnostics.is_empty() {
        ui.label(RichText::new("✓ no CFD case-validation findings").color(Color32::GREEN));
    } else {
        for diagnostic in diagnostics {
            let (icon, color) = match diagnostic.severity {
                Severity::Error => ("✗", Color32::RED),
                Severity::Warning => ("⚠", Color32::YELLOW),
            };
            ui.horizontal_wrapped(|ui| {
                ui.colored_label(color, icon);
                ui.label(format!("{}: {}", diagnostic.path, diagnostic.message));
            });
        }
    }

    match cache.plan.as_ref() {
        None => {
            ui.label(
                RichText::new(
                    "Import geometry to validate the full CFD plan (patch naming, \
                     inlet/outlet patches, reference quantities).",
                )
                .weak()
                .small(),
            );
        }
        Some(Ok(plan)) => {
            ui.horizontal_wrapped(|ui| {
                ui.colored_label(Color32::GREEN, "✓");
                ui.label(format!("plan OK: {}", cfd_plan_summary(plan)));
            });
        }
        Some(Err(message)) => {
            ui.horizontal_wrapped(|ui| {
                ui.colored_label(Color32::RED, "✗");
                ui.label(message);
            });
        }
    }
}

/// Run button, blocker/guidance and live residual mini plot.
fn run_section(ui: &mut Ui, state: &mut AppState) {
    let blocker = cfd_run_blocker(state);
    let response = ui.add_enabled(blocker.is_none(), egui::Button::new("Run CFD"));
    let response = if let Some(blocker) = &blocker {
        response.on_disabled_hover_text(blocker.clone())
    } else {
        response.on_hover_text(
            "Run the CFD pipeline as a background job; residuals stream into the \
             log panel and the mini plot below.",
        )
    };
    if response.clicked()
        && let Err(error) = start_cfd_job(state)
    {
        state.push_log(LogLevel::Warn, "cfd", error);
    }
    if let Some(blocker) = blocker {
        ui.label(RichText::new(blocker).weak().small());
    }
    ui.horizontal_wrapped(|ui| {
        ui.colored_label(Color32::YELLOW, "⚠");
        ui.label(RichText::new(CFD_PIPELINE_BLOCKED_ON_M5_18).weak().small());
    });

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

    if !state.jobs.residuals.is_empty() {
        if let Some(latest) = state.jobs.residuals.last() {
            let time = latest
                .time
                .map(|time| format!(" · t = {time:.6} s"))
                .unwrap_or_default();
            ui.label(
                RichText::new(format!(
                    "live residuals: iteration {}{time}",
                    latest.iteration
                ))
                .weak()
                .small(),
            );
        }
        let history = state.jobs.residual_history();
        crate::plots::residual_plot(ui, &history);
        if state.jobs.is_busy() {
            ui.ctx()
                .request_repaint_after(std::time::Duration::from_millis(LIVE_RESIDUAL_REPAINT_MS));
        }
    } else if state.jobs.is_busy() {
        ui.label(
            RichText::new("Waiting for the first residual iteration…")
                .weak()
                .small(),
        );
        ui.ctx()
            .request_repaint_after(std::time::Duration::from_millis(LIVE_RESIDUAL_REPAINT_MS));
    }
}

#[cfg(test)]
mod tests {
    use std::path::PathBuf;
    use std::sync::Arc;

    use fema_core::Aabb;
    use fema_core::case::{BcSpec, Diagnostic, Severity, ValidationReport};
    use fema_geometry::model::{GeoFace, GeometryModel};
    use fema_post::summary::{ForceResult, YPlusStats};

    use super::*;
    use crate::state::blank_case;

    fn cube_geometry() -> GeometryModel {
        let corners = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 1.0],
            [1.0, 1.0, 1.0],
            [0.0, 1.0, 1.0],
        ];
        let quads = [
            (1, [0, 3, 2, 1]),
            (2, [4, 5, 6, 7]),
            (3, [0, 1, 5, 4]),
            (4, [2, 3, 7, 6]),
            (5, [0, 4, 7, 3]),
            (6, [1, 2, 6, 5]),
        ];
        let faces = quads
            .into_iter()
            .map(|(id, ids)| GeoFace {
                id,
                area: 1.0,
                positions: ids.iter().map(|&index| corners[index]).collect(),
                triangles: vec![[0, 1, 2], [0, 2, 3]],
                adjacent_volumes: vec![1],
            })
            .collect();
        GeometryModel {
            source: PathBuf::from("box.stl"),
            bbox: Aabb {
                min: [0.0, 0.0, 0.0],
                max: [1.0, 1.0, 1.0],
            },
            faces,
            volumes: vec![1],
            edges: Vec::new(),
            vertices: Vec::new(),
        }
    }

    fn valid_cfd_state() -> AppState {
        let mut state = AppState::for_tests();
        state.case = blank_case();
        state.case.case.analysis = AnalysisKind::CfdIncompressibleSteady;
        state.case.cfd = Some(crate::panels::analysis::default_cfd_spec());
        state.case.bcs = vec![
            BcSpec::VelocityInlet {
                group: None,
                velocity: [10.0, 0.0, 0.0],
                temperature: None,
                turbulence_intensity: None,
                length_scale: None,
            },
            BcSpec::PressureOutlet {
                group: None,
                pressure: 0.0,
            },
        ];
        state.geometry = Some(Arc::new(cube_geometry()));
        state
    }

    #[test]
    fn cfd_case_diagnostics_filters_to_cfd_entries() {
        let diagnostic = |path: &str| Diagnostic {
            severity: Severity::Error,
            path: path.to_owned(),
            message: format!("problem at {path}"),
        };
        let report = ValidationReport {
            diagnostics: vec![
                diagnostic("cfd.mesh.background_size"),
                diagnostic("cfd"),
                diagnostic("bc"),
                diagnostic("bc[0].velocity"),
                diagnostic("time"),
                diagnostic("solver.processes"),
                diagnostic("material[0].name"),
                diagnostic("mesh.size"),
                diagnostic("groups.walls.faces"),
            ],
        };
        let paths: Vec<&str> = cfd_case_diagnostics(&report)
            .iter()
            .map(|diagnostic| diagnostic.path.as_str())
            .collect();
        assert_eq!(
            paths,
            vec![
                "cfd.mesh.background_size",
                "cfd",
                "bc",
                "bc[0].velocity",
                "time",
                "solver.processes",
            ]
        );
    }

    #[test]
    fn cfd_plan_result_handles_missing_geometry_missing_inlet_and_valid_plan() {
        let mut state = valid_cfd_state();
        state.geometry = None;
        assert_eq!(cfd_plan_result(&state), None, "no geometry: case-only");

        state.geometry = Some(Arc::new(cube_geometry()));
        // Remove the inlet BC: plan_case reports the inlet census error.
        state.case.bcs = vec![BcSpec::PressureOutlet {
            group: None,
            pressure: 0.0,
        }];
        let message = cfd_plan_result(&state)
            .expect("geometry loaded")
            .expect_err("missing inlet must fail planning");
        assert!(
            message.contains("inlet"),
            "plan error names the missing inlet: {message}"
        );

        let mut state = valid_cfd_state();
        let plan = cfd_plan_result(&state)
            .expect("geometry loaded")
            .expect("valid external CFD plan");
        assert_eq!(plan.solver, "simpleFoam");
        assert_eq!(
            cfd_solver_for_kind(state.case.case.analysis),
            Some("simpleFoam")
        );
        let summary = cfd_plan_summary(&plan);
        assert!(summary.contains("simpleFoam"), "{summary}");
        assert!(summary.contains("external"), "{summary}");
        assert!(summary.contains("inlet"), "{summary}");

        // Patch naming conflict: two referenced groups claim face 1.
        state.case.groups.insert(
            "inlet_group".to_owned(),
            fema_core::groups::GroupDef {
                faces: vec![1],
                ..fema_core::groups::GroupDef::default()
            },
        );
        state.case.groups.insert(
            "outlet_group".to_owned(),
            fema_core::groups::GroupDef {
                faces: vec![1],
                ..fema_core::groups::GroupDef::default()
            },
        );
        state.case.bcs = vec![
            BcSpec::VelocityInlet {
                group: Some("inlet_group".to_owned()),
                velocity: [10.0, 0.0, 0.0],
                temperature: None,
                turbulence_intensity: None,
                length_scale: None,
            },
            BcSpec::PressureOutlet {
                group: Some("outlet_group".to_owned()),
                pressure: 0.0,
            },
        ];
        let conflict = cfd_plan_result(&state)
            .expect("geometry loaded")
            .expect_err("overlapping referenced groups must conflict");
        assert!(
            conflict.contains("inlet_group") && conflict.contains("outlet_group"),
            "patch conflict names both groups: {conflict}"
        );
    }

    #[test]
    fn cfd_run_blocker_requires_saved_clean_cfd_case() {
        let mut state = valid_cfd_state();
        assert!(
            cfd_run_blocker(&state).is_some_and(|message| message.contains("Save the case")),
            "unsaved case is blocked"
        );
        state.case_path = Some(PathBuf::from("/tmp/case.toml"));
        state.dirty = true;
        assert!(
            cfd_run_blocker(&state)
                .is_some_and(|message| message.contains("Save the case before running CFD"))
        );
        state.dirty = false;
        assert_eq!(cfd_run_blocker(&state), None, "saved clean CFD case runs");
        state.jobs.kind = Some(JobKind::Mesh);
        assert!(
            cfd_run_blocker(&state).is_some_and(|message| message.contains("already running")),
            "a busy job slot blocks a second CFD run"
        );

        let mut state = valid_cfd_state();
        state.case_path = Some(PathBuf::from("/tmp/case.toml"));
        state.case.case.analysis = AnalysisKind::StructuralStatic;
        assert!(
            cfd_run_blocker(&state)
                .is_some_and(|message| message.contains("Switch the analysis kind"))
        );
    }

    #[test]
    fn summary_cards_and_yplus_rows_format_results() {
        let summary = CfdSummary {
            solver: "simpleFoam".to_owned(),
            iterations: 250,
            converged: true,
            force: Some(ForceResult {
                total: [1.0, 0.0, 0.0],
                pressure: [0.8, 0.0, 0.0],
                viscous: [0.2, 0.0, 0.0],
                moment: [0.0, 0.0, 0.5],
                about: [0.5, 0.5, 0.5],
            }),
            drag_coefficient: Some(0.42),
            lift_coefficient: Some(0.01),
            pressure_drop: Some(12.5),
            y_plus: vec![YPlusStats {
                patch: "walls".to_owned(),
                min: 1.0,
                max: 30.0,
                average: 12.5,
            }],
            ..CfdSummary::default()
        };
        let cards = cfd_summary_cards(&summary);
        let lookup = |label: &str| {
            cards
                .iter()
                .find(|(key, _)| key == label)
                .map(|(_, value)| value.as_str())
        };
        assert_eq!(lookup("Solver"), Some("simpleFoam"));
        assert_eq!(lookup("Iterations"), Some("250"));
        assert_eq!(lookup("Converged"), Some("yes"));
        assert!(lookup("Cd").is_some_and(|value| value.contains("0.42")));
        assert!(lookup("Cl").is_some_and(|value| value.contains("0.01")));
        assert!(lookup("Total force [N]").is_some_and(|value| value.contains("1.0000e0")));

        let row = yplus_row(&summary.y_plus[0]);
        assert_eq!(row.0, "walls");
        assert!(row.1.contains('1'));
        assert!(row.2.contains("30"));
        assert!(row.3.contains("12.5"));
    }

    /// W10-17: the validation/plan cache is reused for an unchanged key,
    /// recomputed on explicit refresh, and invalidated by document edits,
    /// scene_version bumps or a new geometry identity.
    #[test]
    fn validation_cache_reuses_until_key_changes_or_refresh() {
        let mut state = valid_cfd_state();
        let (first, recomputed) = CfdValidationCache::get(&state, None, false);
        assert!(recomputed, "the first call computes");
        assert!(
            first.plan.as_ref().is_some_and(Result::is_ok),
            "valid state plans cleanly"
        );
        let key = first.key;

        let (second, recomputed) = CfdValidationCache::get(&state, Some(first.clone()), false);
        assert!(!recomputed, "unchanged state reuses the cached result");
        assert_eq!(second.key, key);
        assert_eq!(second.report, first.report);
        assert_eq!(second.plan, first.plan);

        let (third, recomputed) = CfdValidationCache::get(&state, Some(second), true);
        assert!(recomputed, "explicit refresh forces recomputation");
        assert_eq!(third.key, key, "refresh keeps the same state key");

        // Editing the document changes the content fingerprint.
        state
            .case
            .bcs
            .retain(|bc| !matches!(bc, BcSpec::VelocityInlet { .. }));
        assert_ne!(
            cfd_validation_cache_key(&state),
            key,
            "document edits change the cache key"
        );
        let (fourth, recomputed) = CfdValidationCache::get(&state, Some(third), false);
        assert!(recomputed, "a document edit invalidates the cache");
        assert!(
            fourth.plan.as_ref().is_some_and(Result::is_err),
            "the cached plan reflects the removed inlet"
        );
        let edited_key = fourth.key;

        // Bumping scene_version invalidates too.
        state.touch_scene();
        assert_ne!(cfd_validation_cache_key(&state), edited_key);
        let (fifth, recomputed) = CfdValidationCache::get(&state, Some(fourth), false);
        assert!(recomputed, "scene_version changes invalidate the cache");

        // Replacing the geometry Arc (identity change) invalidates.
        let key_before_geometry = fifth.key;
        state.geometry = Some(Arc::new(cube_geometry()));
        assert_ne!(cfd_validation_cache_key(&state), key_before_geometry);
        let (sixth, recomputed) = CfdValidationCache::get(&state, Some(fifth), false);
        assert!(recomputed, "a new geometry identity invalidates the cache");
        assert_eq!(sixth.key, cfd_validation_cache_key(&state));
    }

    #[test]
    fn residual_event_streams_into_job_state_and_log() {
        let mut state = AppState::for_tests();
        let event = crate::jobs::JobEvent::Residuals {
            iteration: 7,
            time: Some(0.25),
            values: vec![("Ux".to_owned(), 0.01), ("p".to_owned(), 0.002)],
        };
        crate::jobs::apply_event(&mut state, event);
        assert_eq!(state.jobs.residuals.len(), 1);
        let record = &state.jobs.residuals[0];
        assert_eq!(record.iteration, 7);
        assert_eq!(record.time, Some(0.25));
        assert_eq!(record.values.len(), 2);
        assert_eq!(
            state.jobs.residual_history(),
            vec![(7, record.values.clone())]
        );
        assert!(
            state.log.iter().any(|line| line.source == "solver"
                && line.text.contains("iteration 7")
                && line.text.contains("Ux")),
            "residual event is streamed to the log: {:?}",
            state.log
        );
    }
}
