//! Results loading & field selector — task M4-17.
//!
//! Loads a `<case>.results/` directory (contracts §12.4) into
//! [`AppState::results`](crate::state::AppState::results) ([`LoadedResults`],
//! contracts §16) and provides the field/step selectors shown in the model
//! tree's Results section (and in the standalone results panel).
//!
//! # Loading pipeline
//!
//! `ResultsDir::open` → `read_result_set` (M0-15) → skin extraction once:
//! [`fema_post::viz::extract_skin`] for Tet10 meshes,
//! [`fema_post::viz::skin_from_unstructured`] (contracts §12.6) for
//! unstructured CFD meshes. For unstructured results the patch point lists
//! are independent of the volume mesh, so the skin vertices are additionally
//! remapped onto global volume point indices with
//! [`fema_post::viz::remap_skin_to_internal_points`] before the
//! [`LoadedResults`] is installed (the contour/glyph lookup then indexes the
//! volume Point fields correctly; unmatched vertices stay `u32::MAX` and are
//! rejected by the contour support check / skipped by glyphs). The skin is
//! what the contour renderer (M4-18) colors; extracting it once at load time
//! keeps every frame cheap.
//!
//! # Unstructured patches
//!
//! `skin_from_unstructured` tags every triangle with
//! `tri_face = patch index + 1`; [`patch_names`] / [`patch_name_for_tag`]
//! expose the mapping back to the `SurfacePatch` names, and
//! [`crate::scene::unstructured_patch_groups`] turns the patch list into a
//! group map so the scene colors each boundary patch distinctly.
//!
//! # Notes
//!
//! * **Performance.** Loading is deliberately synchronous and inline — the
//!   store reads plain little-endian array files, which is fast. If a results
//!   directory ever exceeds ~50 MB, the read should move off-thread (the GUI
//!   already has a job system from M4-16); that optimization is deferred
//!   until real cases show a need.
//! * **Auto-load after a solve.** [`crate::jobs::apply_done`] calls
//!   [`load_results`] automatically when a `Solve` or `Report` job finishes
//!   with a results directory; mesh-only and geometry-import jobs have no
//!   result set. The "Load results…" button is the manual path (and both go
//!   through the same loader).
//!
//! Selecting a field or step in the UI sets
//! [`ViewSettings::display`](crate::state::ViewSettings::display) to
//! [`DisplayMode::Result`](crate::state::DisplayMode::Result) and
//! [`ContourSettings::field`](crate::state::ContourSettings::field) /
//! [`LoadedResults::step`]; *loading* results only switches the display mode
//! and leaves the contour field untouched (the user picks the field).

use std::collections::BTreeSet;
use std::path::Path;
use std::sync::Arc;

use anyhow::Context as _;
use egui::Ui;
use tracing::{debug, info, warn};

use fema_core::case::{AnalysisKind, Physics};
use fema_core::ids::EntityTag;
use fema_post::names;
use fema_post::results::{Field, ResultMesh, ResultSet, SurfacePatch};
use fema_post::store::ResultsDir;
use fema_post::viz::{SkinMesh, skin_from_unstructured};

pub use fema_post::viz::remap_skin_to_internal_points;

use crate::state::{AppState, DisplayMode, LoadedResults};

// ---------------------------------------------------------------------------
// Pure loading / selection helpers (no egui; covered by unit tests)
// ---------------------------------------------------------------------------

/// Loads a results directory (`<case>.results/`) into the app state.
///
/// Opens and reads the store (M0-15), extracts the boundary skin once and
/// replaces [`AppState::results`]. The view switches to
/// [`DisplayMode::Result`]; the contour field is left for the user to pick.
/// `scene_version` is bumped so the renderer re-uploads.
///
/// The default displayed step is the **last** step for CFD analyses ("final
/// step") and the first step for everything else.
///
/// # Errors
/// [`anyhow::Error`] naming the directory when it is missing, is not a
/// results directory, or was written by an incompatible/legacy fema version
/// (the store errors carry the offending file). The state is left untouched
/// on failure.
pub fn load_results(dir: &Path, state: &mut AppState) -> anyhow::Result<()> {
    let results_dir = ResultsDir::open(dir).with_context(|| {
        format!(
            "opening results directory {} failed (expected a `<case>.results/` directory)",
            dir.display()
        )
    })?;
    let set = Arc::new(results_dir.read_result_set().with_context(|| {
        format!(
            "reading results from {} failed (missing, legacy or corrupt results directory?)",
            dir.display()
        )
    })?);

    let skin = match &set.mesh {
        ResultMesh::Tet10(mesh) => Arc::new(fema_post::viz::extract_skin(mesh)),
        ResultMesh::Unstructured { internal, patches } => {
            let mut skin = skin_from_unstructured(patches);
            remap_skin_to_internal_points(&mut skin, internal);
            Arc::new(skin)
        }
    };
    let step = default_step(set.analysis, set.steps.len());

    info!(
        dir = %dir.display(),
        steps = set.steps.len(),
        analysis = set.analysis.as_str(),
        "results loaded"
    );
    state.push_log(
        fema_core::progress::LogLevel::Info,
        "results",
        format!(
            "loaded {} ({} steps, {})",
            dir.display(),
            set.steps.len(),
            set.analysis.as_str()
        ),
    );
    state.results = Some(LoadedResults {
        dir: dir.to_path_buf(),
        set: Arc::clone(&set),
        skin,
        step,
    });
    // The probe plot's visibility list is rebuilt on **every** load (M4-23,
    // W8-18): clear it first so a stale set from a previous results
    // directory can never survive a non-thermal load, then seed it with all
    // probe names for thermal summaries (the plot shows every `[[probe]]`
    // until the user toggles one off).
    state.probe_visibility = BTreeSet::new();
    if let fema_post::Summary::Thermal(thermal) = &set.summary {
        state.probe_visibility = thermal
            .probes
            .iter()
            .map(|probe| probe.name.clone())
            .collect();
    }
    state.view.display = DisplayMode::Result;
    state.streamline_cache.clear();
    state.touch_scene();
    Ok(())
}

/// The initially displayed step index: the final step for CFD, the first
/// step otherwise.
#[must_use]
fn default_step(analysis: AnalysisKind, n_steps: usize) -> usize {
    match analysis.physics() {
        Physics::Cfd => n_steps.saturating_sub(1),
        Physics::Structural | Physics::Thermal => 0,
    }
}

/// The fields of `rs`, deduplicated across all steps and ordered
/// analysis-kind-aware (contracts §12.2 names first in their canonical
/// order, then any non-standard fields in name order). The names are the
/// raw contract names — exactly what [`LoadedResults`] fields carry and what
/// [`crate::state::ContourSettings::field`] stores.
///
/// For unstructured CFD result meshes the patch point/cell fields are
/// included as well: fields such as `yPlus`/`wallShearStress` live only on
/// boundary patches and never enter a [`fema_post::results::ResultStep`].
/// Multiple patches sharing one canonical name (e.g. `yPlus` on several wall
/// patches) are presented as a single selectable field; contouring
/// aggregates the patches per vertex/patch at draw time (patches lacking the
/// field fall back to the scale minimum).
#[must_use]
pub fn field_list(rs: &ResultSet) -> Vec<String> {
    let names = rs
        .steps
        .iter()
        .flat_map(|step| step.fields.iter().map(|field| field.name.as_str()))
        .chain(patch_field_names(rs));
    ordered_field_names(rs.analysis, names)
}

/// Like [`field_list`], but restricted to the fields of step `step`
/// (empty when the index is out of range). Unstructured CFD result meshes
/// also expose their patch-only point/cell field names.
#[must_use]
pub fn field_list_step(rs: &ResultSet, step: usize) -> Vec<String> {
    match rs.steps.get(step) {
        Some(step) => {
            let names = step
                .fields
                .iter()
                .map(|field| field.name.as_str())
                .chain(patch_field_names(rs));
            ordered_field_names(rs.analysis, names)
        }
        None => Vec::new(),
    }
}

/// Field names carried by the boundary patches of an unstructured result
/// mesh (point fields first, then cell fields, in patch order). Empty for
/// Tet10 meshes.
fn patch_field_names(rs: &ResultSet) -> impl Iterator<Item = &str> {
    let patches: &[SurfacePatch] = match &rs.mesh {
        ResultMesh::Tet10(_) => &[],
        ResultMesh::Unstructured { patches, .. } => patches,
    };
    patches.iter().flat_map(|patch| {
        patch
            .point_fields
            .iter()
            .chain(patch.cell_fields.iter())
            .map(|field| field.name.as_str())
    })
}

/// One patch-local field with the same canonical name as the selected field.
#[derive(Debug, Clone, Copy)]
pub(crate) struct PatchFieldRef<'a> {
    /// Index into `ResultMesh::Unstructured { patches, .. }`.
    pub patch: usize,
    /// The patch-local field.
    pub field: &'a Field,
    /// `true` for `SurfacePatch::point_fields`, `false` for `cell_fields`.
    pub point: bool,
}

/// The field named `name` of displayed step `step`, if present.
pub(crate) fn step_field<'a>(rs: &'a ResultSet, step: usize, name: &str) -> Option<&'a Field> {
    rs.steps
        .get(step)?
        .fields
        .iter()
        .find(|field| field.name == name)
}

/// All patch-local fields named `name` on an unstructured result mesh, in
/// patch order (point fields before cell fields within a patch).
pub(crate) fn patch_fields<'a>(rs: &'a ResultSet, name: &str) -> Vec<PatchFieldRef<'a>> {
    let ResultMesh::Unstructured { patches, .. } = &rs.mesh else {
        return Vec::new();
    };
    let mut refs = Vec::new();
    for (patch, surface) in patches.iter().enumerate() {
        for field in &surface.point_fields {
            if field.name == name {
                refs.push(PatchFieldRef {
                    patch,
                    field,
                    point: true,
                });
            }
        }
        for field in &surface.cell_fields {
            if field.name == name {
                refs.push(PatchFieldRef {
                    patch,
                    field,
                    point: false,
                });
            }
        }
    }
    refs
}

/// Representative field for `name` at `step`: the step's own field takes
/// priority, otherwise the first matching patch-local field (patch-only CFD
/// fields such as `yPlus`). Used by the selector, contour controls and
/// legend to read components/range metadata.
pub(crate) fn representative_field<'a>(
    rs: &'a ResultSet,
    step: usize,
    name: &str,
) -> Option<&'a Field> {
    step_field(rs, step, name).or_else(|| patch_fields(rs, name).first().map(|r| r.field))
}

/// Field names of the displayed step that can actually be contoured on the
/// loaded skin. Tet10 results accept nodal (`Node`/mapped `Point`) fields;
/// unstructured CFD results accept volume `Point` fields (mapped through the
/// remapped skin), volume `Cell` fields (sampled by nearest cell centre on
/// the volume `UnstructuredMesh`) and patch-local point/cell fields
/// (`yPlus`, `wallShearStress`, …) mapped per patch via the skin layout /
/// `tri_face` tags. Unsupported `Element` fields and invalid mappings are
/// excluded. The same [`crate::panels::results::contour_field_support`]
/// check gates the active color application.
#[must_use]
pub fn contour_field_list_step(results: &LoadedResults) -> Vec<String> {
    if results.set.steps.get(results.step).is_none() {
        return Vec::new();
    }
    field_list_step(&results.set, results.step)
        .into_iter()
        .filter(|name| {
            representative_field(&results.set, results.step, name).is_some_and(|field| {
                crate::panels::results::contour_field_support(results, field).is_ok()
            })
        })
        .collect()
}

/// Orders the given field names per the analysis kind: the contracts §12.2
/// standard fields first in their canonical GUI order (the task context's
/// "structural: displacement magnitude/components, von Mises, principal, SF;
/// modal: per-mode shape; thermal: temperature/flux; CFD: U/p/T/…"), then
/// non-standard fields in name order.
#[must_use]
fn ordered_field_names<'a>(
    analysis: AnalysisKind,
    names: impl Iterator<Item = &'a str>,
) -> Vec<String> {
    let present: std::collections::BTreeSet<&str> = names.collect();
    let order = canonical_order(analysis);
    let mut out: Vec<String> = Vec::new();
    for name in order {
        if present.contains(name) {
            out.push((*name).to_owned());
        }
    }
    let standard: std::collections::BTreeSet<&str> = order.iter().copied().collect();
    for name in present {
        if !standard.contains(name) {
            out.push(name.to_owned());
        }
    }
    out
}

/// Canonical GUI display order of the standard field names per analysis kind
/// (contracts §12.2).
fn canonical_order(analysis: AnalysisKind) -> &'static [&'static str] {
    match analysis {
        AnalysisKind::StructuralModal => &[
            names::MODE_SHAPE,
            names::DISPLACEMENT_MAG,
            names::DISPLACEMENT,
            names::MATERIAL_ID,
            names::ELEMENT_QUALITY,
        ],
        AnalysisKind::StructuralStatic => &[
            names::DISPLACEMENT_MAG,
            names::DISPLACEMENT,
            names::VON_MISES,
            names::PRINCIPAL_STRESS,
            names::SAFETY_FACTOR,
            names::EQUIVALENT_STRAIN,
            names::STRESS,
            names::STRAIN,
            names::MATERIAL_ID,
            names::ELEMENT_QUALITY,
        ],
        AnalysisKind::ThermalSteady | AnalysisKind::ThermalTransient => {
            &[names::TEMPERATURE, names::HEAT_FLUX]
        }
        // All four CFD kinds share the OpenFOAM field list.
        AnalysisKind::CfdIncompressibleSteady
        | AnalysisKind::CfdIncompressibleTransient
        | AnalysisKind::CfdCompressibleSteady
        | AnalysisKind::CfdCompressibleTransient => &[
            names::VELOCITY,
            names::PRESSURE,
            names::CFD_TEMPERATURE,
            names::TURBULENCE_K,
            names::TURBULENCE_EPSILON,
            names::TURBULENCE_OMEGA,
            names::TURBULENT_VISCOSITY,
            names::Y_PLUS,
            names::WALL_SHEAR_STRESS,
        ],
    }
}

/// Human-readable labels of all steps (contracts §12.1 `ResultStep::label`):
/// the static load case, the mode list, or the time labels.
#[must_use]
pub fn step_labels(rs: &ResultSet) -> Vec<String> {
    rs.steps.iter().map(|step| step.label.clone()).collect()
}

/// Selects the displayed step. Out-of-range indices clamp to the last step;
/// without loaded results this is a no-op.
///
/// Changing the step is a **scene change** (contracts §16): the contour scene
/// is built from the selected step's fields, so [`AppState::scene_version`]
/// is bumped (via [`AppState::touch_scene`]) so the renderer re-uploads —
/// selecting a new step with the same value would otherwise leave a stale
/// viewport (no-op when the selection does not actually change).
pub fn select_step(state: &mut AppState, index: usize) {
    let Some(results) = state.results.as_mut() else {
        return;
    };
    let last = results.set.steps.len().saturating_sub(1);
    let step = index.min(last);
    if results.step != step {
        results.step = step;
        // Contract §16: the streamline cache is cleared on result changes
        // (step selection, W10-4).
        state.streamline_cache.clear();
        state.touch_scene();
    }
}

/// Selects the contoured field: sets
/// [`ContourSettings::field`](crate::state::ContourSettings::field) and
/// switches the display to [`DisplayMode::Result`]. Component selection for
/// vector fields is task M4-18.
///
/// Changing the field is a **scene change** (contracts §16): the vertex
/// colors of the contour scene come from the selected field, so
/// [`AppState::scene_version`] is bumped (via [`AppState::touch_scene`]) so
/// the renderer re-uploads (no-op when the selection does not actually
/// change).
pub fn select_field(state: &mut AppState, name: &str) {
    let field = Some(name.to_owned());
    if state.view.contour.field == field && state.view.display == DisplayMode::Result {
        return;
    }
    state.view.contour.field = field;
    state.view.display = DisplayMode::Result;
    // Contract §16: the streamline cache is cleared on result/field changes
    // (W10-4).
    state.streamline_cache.clear();
    state.touch_scene();
}

/// Builds the unstructured patch skin via the canonical
/// [`fema_post::viz::skin_from_unstructured`] (contracts §12.6).
///
/// Kept as a thin compatibility wrapper for callers/tests of the earlier
/// M4-17 local stand-in; new code should call `skin_from_unstructured`
/// directly. Polygons are fan-triangulated and `tri_face = patch index + 1`;
/// `node_of_vertex` is skin-local. Callers that need volume Point-field
/// lookup must pass the returned skin through
/// [`remap_skin_to_internal_points`] with the internal volume mesh (as
/// [`load_results`] does).
#[must_use]
pub fn patch_skin(patches: &[SurfacePatch]) -> SkinMesh {
    skin_from_unstructured(patches)
}

/// Names of the unstructured boundary patches in `ResultMesh::Unstructured`
/// order — index `i` corresponds to skin face tag `i + 1` (contracts §12.6).
/// Empty for Tet10 result meshes.
#[must_use]
pub fn patch_names(rs: &ResultSet) -> Vec<String> {
    match &rs.mesh {
        ResultMesh::Tet10(_) => Vec::new(),
        ResultMesh::Unstructured { patches, .. } => {
            patches.iter().map(|patch| patch.name.clone()).collect()
        }
    }
}

/// Resolves a skin face tag back to its patch name for unstructured results
/// (`tri_face = patch index + 1`); `None` for Tet10 meshes or out-of-range
/// tags.
#[must_use]
pub fn patch_name_for_tag(rs: &ResultSet, tag: EntityTag) -> Option<&str> {
    let index = usize::try_from(tag).ok()?.checked_sub(1)?;
    match &rs.mesh {
        ResultMesh::Tet10(_) => None,
        ResultMesh::Unstructured { patches, .. } => {
            patches.get(index).map(|patch| patch.name.as_str())
        }
    }
}

// ---------------------------------------------------------------------------
// egui rendering
// ---------------------------------------------------------------------------

/// Renders the full results panel (used by `panels::results`): load button,
/// step/field selectors and a small summary block.
pub fn show_panel(ui: &mut Ui, state: &mut AppState) {
    ui.heading("Results");
    ui.add_space(4.0);
    load_button(ui, state);
    selectors(ui, state);

    let Some(results) = state.results.as_ref() else {
        return;
    };
    ui.add_space(6.0);
    ui.separator();
    ui.label(egui::RichText::new(format!("Directory: {}", results.dir.display())).weak());
    ui.label(egui::RichText::new(format!("Analysis: {}", results.set.analysis.as_str())).weak());
    for line in summary_lines(&results.set) {
        ui.label(egui::RichText::new(line).weak());
    }
    plots_section(ui, state);
}

/// Compact content for the tree's Results section (hooked in by
/// `panels::tree::results_section`): the load button and, once results are
/// loaded, the step and field selectors.
pub fn show_tree_section(ui: &mut Ui, state: &mut AppState) {
    ui.add_space(2.0);
    load_button(ui, state);
    if state.results.is_none() {
        ui.label(
            egui::RichText::new(
                "No results loaded. Load a `<case>.results/` directory, or run \
                 Solve / Report to load results automatically.",
            )
            .weak()
            .small(),
        );
        return;
    }
    selectors(ui, state);
    plots_section(ui, state);
}

/// Probe time-history / residual & force convergence plots appended below
/// the step/field selectors (M4-23): thermal summaries show the
/// `[[probe]]` histories, CFD summaries show the residual and force
/// convergence plots (reused by the M5-19 CFD panel). Modal summaries
/// intentionally get no plots here (tables only, M4-10).
fn plots_section(ui: &mut Ui, state: &mut AppState) {
    // Own the result set through a cheap `Arc` clone so the borrow of
    // `state.results` ends before `&mut state.probe_visibility`.
    let Some(set) = state
        .results
        .as_ref()
        .map(|results| Arc::clone(&results.set))
    else {
        return;
    };
    match &set.summary {
        fema_post::Summary::Thermal(thermal) if !thermal.probes.is_empty() => {
            crate::plots::probe_plot(ui, &thermal.probes, &mut state.probe_visibility);
        }
        fema_post::Summary::Cfd(cfd) => {
            crate::plots::residual_plot(ui, &cfd.residual_history);
            crate::plots::force_plot(ui, &cfd.force_history);
            crate::panels::cfd::show_summary_cards(ui, cfd);
            crate::panels::cfd::show_yplus_table(ui, &cfd.y_plus);
        }
        _ => {}
    }
}

/// The "Load results…" button: opens a folder dialog and loads the chosen
/// results directory. Failures are reported as an error log line (no panic).
fn load_button(ui: &mut Ui, state: &mut AppState) {
    if ui.button("Load results…").clicked() {
        debug!("opening the results-directory dialog");
        match rfd::FileDialog::new().pick_folder() {
            Some(dir) => {
                if let Err(err) = load_results(&dir, state) {
                    warn!(dir = %dir.display(), error = %err, "loading results failed");
                    // `{:#}` renders the full anyhow chain, so the log line
                    // names the offending file (e.g. "…: manifest.json: …").
                    state.push_log(
                        fema_core::progress::LogLevel::Error,
                        "results",
                        format!("{err:#}"),
                    );
                }
            }
            None => debug!("results dialog cancelled"),
        }
    }
}

/// Step selector + field selector (shared by the tree section and the full
/// panel). Transient analyses with more than one step get a time slider;
/// everything else gets a combo box over the step labels.
fn selectors(ui: &mut Ui, state: &mut AppState) {
    // Snapshot the selector data (owned) so the `state.results` borrow ends
    // before the mutating callbacks run.
    let (step, transient, labels, all_fields, fields) = match state.results.as_ref() {
        Some(results) => (
            results.step,
            results.set.analysis.is_transient(),
            step_labels(&results.set),
            field_list_step(&results.set, results.step),
            contour_field_list_step(results),
        ),
        None => return,
    };
    let hidden_fields = all_fields.len().saturating_sub(fields.len());

    // Step selector.
    if transient && labels.len() > 1 {
        let mut index = step;
        let text = labels.get(step).cloned().unwrap_or_default();
        let slider = ui.add(egui::Slider::new(&mut index, 0..=labels.len() - 1).text(text));
        if slider.changed() {
            select_step(state, index);
        }
    } else {
        let current = labels.get(step).cloned().unwrap_or_else(|| "—".to_owned());
        egui::ComboBox::from_label("Step")
            .selected_text(current)
            .show_ui(ui, |ui| {
                for (index, label) in labels.iter().enumerate() {
                    if ui.selectable_label(index == step, label).clicked() {
                        select_step(state, index);
                    }
                }
            });
    }

    // Field selector: selecting sets display = Result and the contour field.
    let selected = state.view.contour.field.clone();
    let current = selected.clone().unwrap_or_else(|| "none".to_owned());
    egui::ComboBox::from_label("Field")
        .selected_text(current)
        .show_ui(ui, |ui| {
            if fields.is_empty() {
                let message = if all_fields.is_empty() {
                    "no fields in this step"
                } else {
                    "no contourable fields in this step"
                };
                ui.label(egui::RichText::new(message).weak().small());
            }
            for name in &fields {
                let is_selected = selected.as_deref() == Some(name.as_str());
                if ui.selectable_label(is_selected, name).clicked() {
                    select_field(state, name);
                }
            }
            if hidden_fields > 0 {
                ui.label(
                    egui::RichText::new(format!(
                        "{hidden_fields} field(s) not contourable on this result mesh"
                    ))
                    .weak()
                    .small(),
                );
            }
        });

    // M4-18: component/colormap/range contour controls for the selected
    // field (shown in the Results section and the full results panel).
    crate::panels::results::contour_controls(ui, state);
    // M4-19 deformed shape / mode animation, M4-20 vectors, M4-22 streamlines.
    crate::panels::results::deformation_controls(ui, state);
    crate::glyphs::show_controls(ui, state);
    crate::streamlines_view::show_controls(ui, state);
}

/// One-line key results from the summary (contracts §12.3), for the info
/// block of the full panel.
fn summary_lines(rs: &ResultSet) -> Vec<String> {
    match &rs.summary {
        fema_post::Summary::StructuralStatic(s) => {
            let mut lines = vec![
                format!("max displacement: {} m", fmt_e(s.max_displacement.value)),
                format!("max von Mises: {} Pa", fmt_e(s.max_von_mises.value)),
            ];
            if let Some(pass) = s.pass {
                lines.push(format!(
                    "strength check: {}",
                    if pass { "PASS" } else { "FAIL" }
                ));
            }
            lines
        }
        fema_post::Summary::StructuralModal(m) => {
            let first = m.modes.first().map(|mode| mode.frequency_hz);
            let last = m.modes.last().map(|mode| mode.frequency_hz);
            match (first, last) {
                (Some(first), Some(last)) => vec![format!(
                    "{} modes: {} – {} Hz",
                    m.modes.len(),
                    fmt_e(first),
                    fmt_e(last)
                )],
                _ => vec![format!("{} modes", m.modes.len())],
            }
        }
        fema_post::Summary::Thermal(t) => vec![
            format!(
                "temperature: {} – {} K",
                fmt_e(t.min_temperature.value),
                fmt_e(t.max_temperature.value)
            ),
            format!(
                "{} ({} heat flows reported)",
                if t.transient {
                    "transient"
                } else {
                    "steady state"
                },
                t.heat_flows.len()
            ),
        ],
        fema_post::Summary::Cfd(c) => vec![format!(
            "{}: {} iterations, {}",
            c.solver,
            c.iterations,
            if c.converged {
                "converged"
            } else {
                "not converged"
            }
        )],
    }
}

/// Formats a physics value compactly for the summary block (`{:.3e}`).
fn fmt_e(value: f64) -> String {
    format!("{value:.3e}")
}

// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use std::path::PathBuf;

    /// VTK cell types used by the patch fixtures (contracts §2.3).
    const VTK_TRIANGLE: u8 = 5;
    const VTK_QUAD: u8 = 9;

    use fema_core::case::AnalysisKind;
    use fema_core::mesh::Mesh;
    use fema_post::results::{Field, Location, ResultMesh, ResultStep, UnstructuredMesh};
    use fema_post::summary::{
        CfdSummary, Extremum, ForceResult, MeshStats, ModalSummary, SolveStats, StaticSummary,
        Summary, ThermalSummary, YPlusStats,
    };
    use fema_post::viz::extract_skin;
    use fema_testkit::box_mesh::{self, BoxMeshSpec};

    use super::*;
    use crate::state::blank_case;

    /// A fresh hermetic state: built-in library, empty recents, no reads of
    /// the user's `~/.config/fema` (see [`AppState::for_tests`]).
    fn fresh_state() -> AppState {
        AppState {
            case: blank_case(),
            ..AppState::for_tests()
        }
    }

    /// A unit-box Tet10 mesh ([1, 1, 1] divisions).
    fn box_fixture() -> Mesh {
        box_mesh::box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 1.0, 1.0],
            divisions: [1, 1, 1],
        })
    }

    /// Number of distinct nodes appearing in the mesh's boundary triangles.
    fn boundary_node_count(mesh: &Mesh) -> usize {
        mesh.tris
            .iter()
            .flat_map(|tri| tri.iter())
            .collect::<std::collections::HashSet<_>>()
            .len()
    }

    /// Writes a structural-static fixture result set into `dir` and returns
    /// the mesh it was built from (for skin-count assertions).
    fn write_static_fixture(dir: &Path) -> Mesh {
        let mesh = box_fixture();
        let n_nodes = mesh.n_nodes();
        let n_tets = mesh.n_tets();
        let rs = ResultSet {
            analysis: AnalysisKind::StructuralStatic,
            mesh: ResultMesh::Tet10(Arc::new(mesh.clone())),
            steps: vec![ResultStep {
                id: "static".to_owned(),
                label: "static".to_owned(),
                time: None,
                frequency_hz: None,
                fields: vec![
                    Field::vector(
                        names::DISPLACEMENT,
                        Location::Node,
                        &vec![[0.001, 0.0, 0.0]; n_nodes],
                    ),
                    Field::scalar(names::VON_MISES, Location::Node, vec![1.0e6; n_nodes]),
                    Field::scalar(names::SAFETY_FACTOR, Location::Node, vec![2.0; n_nodes]),
                    Field::scalar(names::MATERIAL_ID, Location::Element, vec![1.0; n_tets]),
                ],
            }],
            summary: Summary::StructuralStatic(StaticSummary {
                max_displacement: Extremum {
                    value: 0.001,
                    location: [1.0, 0.0, 0.0],
                    entity: 0,
                },
                max_von_mises: Extremum {
                    value: 1.0e6,
                    location: [0.0, 0.0, 0.0],
                    entity: 0,
                },
                required_safety_factor: 1.0,
                pass: Some(true),
                mesh: MeshStats {
                    n_nodes,
                    n_elements: n_tets,
                    min_quality: Some(0.5),
                    avg_quality: Some(0.5),
                },
                solve: SolveStats::default(),
                ..StaticSummary::default()
            }),
        };
        let results_dir = fema_post::store::ResultsDir::create(dir).expect("create results dir");
        results_dir.write_mesh(&mesh).expect("write mesh");
        results_dir
            .write_result_set(&rs, "fixture")
            .expect("write result set");
        mesh
    }

    /// Writes an unstructured CFD fixture: 4 internal points / 2 tri cells,
    /// one patch with 3 points / 1 tri and patch-only `yPlus`, point field
    /// `U` and cell field `p` in the step.
    fn write_cfd_fixture(dir: &Path) {
        let internal = fema_post::results::UnstructuredMesh {
            points: vec![
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                [0.0, 0.0, 1.0],
            ],
            connectivity: vec![0, 1, 2, 0, 2, 3],
            offsets: vec![0, 3, 6],
            cell_types: vec![VTK_TRIANGLE, VTK_TRIANGLE],
        };
        let patch = SurfacePatch {
            name: "walls".to_owned(),
            mesh: fema_post::results::UnstructuredMesh {
                points: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
                connectivity: vec![0, 1, 2],
                offsets: vec![0, 3],
                cell_types: vec![VTK_TRIANGLE],
            },
            point_fields: vec![Field::scalar(
                names::Y_PLUS,
                Location::Point,
                vec![1.0, 2.0, 3.0],
            )],
            cell_fields: Vec::new(),
        };
        let rs = ResultSet {
            analysis: AnalysisKind::CfdIncompressibleSteady,
            mesh: ResultMesh::Unstructured {
                internal: Arc::new(internal),
                patches: vec![patch],
            },
            steps: vec![ResultStep {
                id: "final".to_owned(),
                label: "final".to_owned(),
                time: None,
                frequency_hz: None,
                fields: vec![
                    Field::vector(
                        names::VELOCITY,
                        Location::Point,
                        &[
                            [0.1, 0.0, 0.0],
                            [0.2, 0.0, 0.0],
                            [0.3, 0.0, 0.0],
                            [0.4, 0.0, 0.0],
                        ],
                    ),
                    Field::scalar(names::PRESSURE, Location::Cell, vec![101_325.0, 101_000.0]),
                ],
            }],
            summary: Summary::Cfd(CfdSummary {
                solver: "simpleFoam".to_owned(),
                iterations: 100,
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
                y_plus: vec![YPlusStats {
                    patch: "walls".to_owned(),
                    min: 1.0,
                    max: 30.0,
                    average: 12.5,
                }],
                residual_history: vec![(1, vec![("Ux".to_owned(), 0.1)])],
                ..CfdSummary::default()
            }),
        };
        let results_dir = fema_post::store::ResultsDir::create(dir).expect("create results dir");
        if let ResultMesh::Unstructured { internal, patches } = &rs.mesh {
            results_dir
                .write_unstructured(internal, patches)
                .expect("write unstructured mesh");
        }
        results_dir
            .write_result_set(&rs, "cfd")
            .expect("write result set");
    }

    #[test]
    fn load_results_round_trip_populates_state() {
        let dir = tempfile::tempdir().expect("tempdir");
        let mesh = write_static_fixture(dir.path());

        let mut state = fresh_state();
        state.view.display = DisplayMode::Mesh;
        load_results(dir.path(), &mut state).expect("load must succeed");

        let results = state.results.as_ref().expect("results loaded");
        assert_eq!(results.dir, dir.path());
        assert_eq!(results.set.analysis, AnalysisKind::StructuralStatic);
        assert_eq!(results.set.steps.len(), 1);
        assert_eq!(results.step, 0, "static results start at the single step");
        let field_names: Vec<&str> = results.set.steps[0]
            .fields
            .iter()
            .map(|field| field.name.as_str())
            .collect();
        assert_eq!(
            field_names,
            vec![
                names::DISPLACEMENT,
                names::VON_MISES,
                names::SAFETY_FACTOR,
                names::MATERIAL_ID
            ]
        );
        // Loading switches the display mode but leaves the field unpicked.
        assert_eq!(state.view.display, DisplayMode::Result);
        assert_eq!(state.view.contour.field, None);

        // Skin consistency (acceptance criterion): the skin covers exactly
        // the distinct boundary nodes, one 4-triangle fan per boundary Tri6.
        assert_eq!(
            results.skin.node_of_vertex.len(),
            boundary_node_count(&mesh)
        );
        assert_eq!(results.skin.triangles.len(), 4 * mesh.tris.len());
        assert_eq!(
            results.skin.positions.len(),
            results.skin.node_of_vertex.len()
        );
    }

    #[test]
    fn load_results_matches_fema_post_skin_vertex_count() {
        let dir = tempfile::tempdir().expect("tempdir");
        write_static_fixture(dir.path());
        let mut state = fresh_state();
        load_results(dir.path(), &mut state).expect("load must succeed");
        let results = state.results.as_ref().expect("results loaded");
        let reference = extract_skin(match &results.set.mesh {
            ResultMesh::Tet10(mesh) => mesh,
            _ => unreachable!("static fixture is Tet10"),
        });
        assert_eq!(results.skin.node_of_vertex, reference.node_of_vertex);
        assert_eq!(results.skin.positions, reference.positions);
    }

    #[test]
    fn load_results_missing_dir_is_a_clean_error() {
        let dir = tempfile::tempdir().expect("tempdir");
        let missing = dir.path().join("does_not_exist.results");
        let mut state = fresh_state();
        let err = load_results(&missing, &mut state).expect_err("missing dir must fail");
        assert!(
            err.to_string().contains("does_not_exist.results"),
            "the message must name the directory: {err}"
        );
        assert!(state.results.is_none(), "state untouched on failure");
    }

    #[test]
    fn load_results_legacy_dir_is_a_clean_error() {
        // A directory without a manifest is a "legacy/missing" results dir.
        let dir = tempfile::tempdir().expect("tempdir");
        let legacy = dir.path().join("case.results");
        std::fs::create_dir(&legacy).expect("mkdir");
        let mut state = fresh_state();
        let err = load_results(&legacy, &mut state).expect_err("no manifest must fail");
        let message = format!("{err:#}", err = err);
        assert!(
            message.contains("manifest.json"),
            "the message must name the offending file: {message}"
        );
        assert!(state.results.is_none());
    }

    /// Writes a thermal-transient fixture with two probes into `dir`.
    fn write_thermal_fixture(dir: &Path) {
        let mesh = box_fixture();
        let n_nodes = mesh.n_nodes();
        let rs = ResultSet {
            analysis: AnalysisKind::ThermalTransient,
            mesh: ResultMesh::Tet10(Arc::new(mesh.clone())),
            steps: vec![ResultStep {
                id: "t_000000".to_owned(),
                label: "t = 0 s".to_owned(),
                time: Some(0.0),
                frequency_hz: None,
                fields: vec![Field::scalar(
                    names::TEMPERATURE,
                    Location::Node,
                    vec![300.0; n_nodes],
                )],
            }],
            summary: Summary::Thermal(ThermalSummary {
                transient: true,
                probes: vec![
                    fema_post::summary::ProbeHistory {
                        name: "center".to_owned(),
                        point: [0.5, 0.5, 0.5],
                        times: vec![0.0, 1.0, 2.0],
                        values: vec![300.0, 320.0, 340.0],
                    },
                    fema_post::summary::ProbeHistory {
                        name: "corner".to_owned(),
                        point: [0.0, 0.0, 0.0],
                        times: vec![0.0, 1.0, 2.0],
                        values: vec![300.0, 305.0, 310.0],
                    },
                ],
                max_temperature: Extremum {
                    value: 340.0,
                    location: [0.5, 0.5, 0.5],
                    entity: 0,
                },
                min_temperature: Extremum {
                    value: 300.0,
                    location: [0.0, 0.0, 0.0],
                    entity: 0,
                },
                ..ThermalSummary::default()
            }),
        };
        let results_dir = fema_post::store::ResultsDir::create(dir).expect("create results dir");
        results_dir.write_mesh(&mesh).expect("write mesh");
        results_dir
            .write_result_set(&rs, "thermal")
            .expect("write result set");
    }

    /// Loading thermal results seeds the probe plot's visibility set with
    /// every probe name (M4-23 acceptance: probes are visible until
    /// toggled off, and a reload re-seeds).
    #[test]
    fn load_results_seeds_probe_visibility() {
        let dir = tempfile::tempdir().expect("tempdir");
        write_thermal_fixture(dir.path());

        let mut state = fresh_state();
        state.probe_visibility.insert("stale".to_owned());
        load_results(dir.path(), &mut state).expect("load must succeed");

        let fema_post::Summary::Thermal(thermal) =
            &state.results.as_ref().expect("results loaded").set.summary
        else {
            panic!("thermal fixture");
        };
        assert_eq!(thermal.probes.len(), 2);
        // The seeded set is exactly the probe names (stale entries gone).
        assert_eq!(
            state.probe_visibility,
            ["center".to_owned(), "corner".to_owned()]
                .into_iter()
                .collect()
        );

        // Toggling flips membership (the plot's checkbox helper).
        crate::plots::toggle_probe(&mut state.probe_visibility, "corner");
        assert_eq!(
            state.probe_visibility,
            ["center".to_owned()].into_iter().collect()
        );
        crate::plots::toggle_probe(&mut state.probe_visibility, "corner");
        assert!(state.probe_visibility.contains("corner"));
    }

    #[test]
    fn cfd_results_default_to_the_final_step_and_patch_skin() {
        let dir = tempfile::tempdir().expect("tempdir");
        write_cfd_fixture(dir.path());

        let mut state = fresh_state();
        load_results(dir.path(), &mut state).expect("load must succeed");
        let results = state.results.as_ref().expect("results loaded");
        assert_eq!(results.step, 0, "the single CFD step is the final step");
        // Patch skin: one patch triangle; the fixture's patch points already
        // match the first three volume points, so the remap is the identity.
        assert_eq!(results.skin.triangles.len(), 1);
        assert_eq!(results.skin.node_of_vertex, vec![0, 1, 2]);
        assert_eq!(results.skin.tri_face, vec![1], "tri_face = patch index + 1");
        assert_eq!(
            results.skin.tri_parent_tet,
            vec![fema_post::viz::NO_PARENT_TET],
            "no owning tets on an unstructured patch"
        );
        assert_eq!(
            contour_field_list_step(results),
            vec![
                names::VELOCITY.to_owned(),
                names::PRESSURE.to_owned(),
                names::Y_PLUS.to_owned()
            ],
            "selector exposes CFD Point U, volume Cell p and patch-only yPlus"
        );
        let fema_post::Summary::Cfd(cfd) = &results.set.summary else {
            panic!("CFD fixture summary");
        };
        assert_eq!(cfd.solver, "simpleFoam");
        assert_eq!(cfd.drag_coefficient, Some(0.42));
        assert_eq!(cfd.lift_coefficient, Some(0.01));
        assert!(cfd.force.is_some());
        assert_eq!(cfd.y_plus.len(), 1);
        assert_eq!(cfd.residual_history.len(), 1);
        assert_eq!(state.view.display, DisplayMode::Result);
        // W8-18: a non-thermal load must clear a stale visibility set, not
        // leave a previous directory's toggles behind.
        let mut state2 = fresh_state();
        state2.probe_visibility.insert("stale".to_owned());
        load_results(dir.path(), &mut state2).expect("load must succeed");
        assert!(
            state2.probe_visibility.is_empty(),
            "non-thermal load_results clears probe_visibility"
        );
    }

    #[test]
    fn field_list_orders_structural_fields_per_contract() {
        let mesh = box_fixture();
        let n_nodes = mesh.n_nodes();
        let n_tets = mesh.n_tets();
        let rs = ResultSet {
            analysis: AnalysisKind::StructuralStatic,
            mesh: ResultMesh::Tet10(Arc::new(mesh)),
            steps: vec![ResultStep {
                id: "static".to_owned(),
                label: "static".to_owned(),
                time: None,
                frequency_hz: None,
                fields: vec![
                    Field::scalar(names::MATERIAL_ID, Location::Element, vec![1.0; n_tets]),
                    Field::scalar(names::VON_MISES, Location::Node, vec![1.0; n_nodes]),
                    Field::scalar(names::SAFETY_FACTOR, Location::Node, vec![1.0; n_nodes]),
                    Field::vector(
                        names::DISPLACEMENT,
                        Location::Node,
                        &vec![[0.0, 0.0, 0.0]; n_nodes],
                    ),
                    Field::scalar("custom_metric", Location::Node, vec![0.0; n_nodes]),
                ],
            }],
            summary: Summary::StructuralStatic(StaticSummary::default()),
        };
        assert_eq!(
            field_list(&rs),
            vec![
                names::DISPLACEMENT.to_owned(),
                names::VON_MISES.to_owned(),
                names::SAFETY_FACTOR.to_owned(),
                names::MATERIAL_ID.to_owned(),
                "custom_metric".to_owned(),
            ],
            "§12.2 constants in canonical order, non-standard fields last"
        );
        assert_eq!(field_list_step(&rs, 0), field_list(&rs));
        assert!(field_list_step(&rs, 9).is_empty(), "out-of-range step");
    }

    #[test]
    fn field_list_for_modal_thermal_and_cfd_kinds() {
        let n = 4usize;
        let make = |analysis, fields: Vec<Field>| ResultSet {
            analysis,
            mesh: ResultMesh::Tet10(Arc::new(box_fixture())),
            steps: vec![ResultStep {
                id: "step".to_owned(),
                label: "step".to_owned(),
                time: None,
                frequency_hz: None,
                fields,
            }],
            summary: Summary::StructuralStatic(StaticSummary::default()),
        };

        let modal = make(
            AnalysisKind::StructuralModal,
            vec![Field::vector(
                names::MODE_SHAPE,
                Location::Node,
                &vec![[0.0, 0.0, 0.0]; n],
            )],
        );
        assert_eq!(
            field_list(&modal),
            vec![names::MODE_SHAPE.to_owned()],
            "modal: per-mode shape"
        );

        let thermal = make(
            AnalysisKind::ThermalSteady,
            vec![
                Field::scalar(names::TEMPERATURE, Location::Node, vec![300.0; n]),
                Field::vector(names::HEAT_FLUX, Location::Node, &vec![[0.0, 0.0, 0.0]; n]),
            ],
        );
        assert_eq!(
            field_list(&thermal),
            vec![names::TEMPERATURE.to_owned(), names::HEAT_FLUX.to_owned()]
        );

        // Scrambled CFD order must come out canonical (U, p, …, yPlus, …).
        let cfd = make(
            AnalysisKind::CfdIncompressibleSteady,
            vec![
                Field::scalar(names::TURBULENT_VISCOSITY, Location::Cell, vec![0.0; 2]),
                Field::scalar(names::Y_PLUS, Location::Point, vec![0.0; n]),
                Field::vector(names::VELOCITY, Location::Point, &vec![[0.0; 3]; n]),
                Field::scalar(names::PRESSURE, Location::Cell, vec![0.0; 2]),
            ],
        );
        assert_eq!(
            field_list(&cfd),
            vec![
                names::VELOCITY.to_owned(),
                names::PRESSURE.to_owned(),
                names::TURBULENT_VISCOSITY.to_owned(),
                names::Y_PLUS.to_owned(),
            ]
        );
    }

    /// M5-19 acceptance: the CFD field selector lists the contracts §12.2 CFD
    /// names in canonical order (then non-standard fields).
    #[test]
    fn field_list_orders_all_cfd_names_canonically() {
        let n = 4usize;
        let step_fields = |fields: Vec<Field>| ResultSet {
            analysis: AnalysisKind::CfdIncompressibleSteady,
            mesh: ResultMesh::Unstructured {
                internal: Arc::new(fema_post::results::UnstructuredMesh::default()),
                patches: Vec::new(),
            },
            steps: vec![ResultStep {
                id: "final".to_owned(),
                label: "Final".to_owned(),
                time: None,
                frequency_hz: None,
                fields,
            }],
            summary: Summary::Cfd(CfdSummary::default()),
        };
        let rs = step_fields(vec![
            Field::vector(
                names::WALL_SHEAR_STRESS,
                Location::Point,
                &vec![[0.0; 3]; n],
            ),
            Field::scalar(names::Y_PLUS, Location::Point, vec![1.0; n]),
            Field::scalar(names::TURBULENT_VISCOSITY, Location::Cell, vec![0.0; 2]),
            Field::scalar(names::TURBULENCE_OMEGA, Location::Cell, vec![0.0; 2]),
            Field::scalar(names::TURBULENCE_EPSILON, Location::Cell, vec![0.0; 2]),
            Field::scalar(names::TURBULENCE_K, Location::Cell, vec![0.0; 2]),
            Field::scalar(names::CFD_TEMPERATURE, Location::Point, vec![300.0; n]),
            Field::scalar(names::PRESSURE, Location::Cell, vec![101_325.0; 2]),
            Field::vector(names::VELOCITY, Location::Point, &vec![[1.0, 0.0, 0.0]; n]),
            Field::scalar("custom_cfd", Location::Point, vec![0.0; n]),
        ]);
        assert_eq!(
            field_list(&rs),
            vec![
                names::VELOCITY.to_owned(),
                names::PRESSURE.to_owned(),
                names::CFD_TEMPERATURE.to_owned(),
                names::TURBULENCE_K.to_owned(),
                names::TURBULENCE_EPSILON.to_owned(),
                names::TURBULENCE_OMEGA.to_owned(),
                names::TURBULENT_VISCOSITY.to_owned(),
                names::Y_PLUS.to_owned(),
                names::WALL_SHEAR_STRESS.to_owned(),
                "custom_cfd".to_owned(),
            ]
        );
    }

    #[test]
    fn unstructured_patch_names_and_global_point_remap() {
        let patch_a = SurfacePatch {
            name: "inlet".to_owned(),
            mesh: fema_post::results::UnstructuredMesh {
                points: vec![[1.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
                connectivity: vec![0, 1, 2],
                offsets: vec![0, 3],
                cell_types: vec![VTK_TRIANGLE],
            },
            point_fields: Vec::new(),
            cell_fields: Vec::new(),
        };
        let patch_b = SurfacePatch {
            name: "walls".to_owned(),
            mesh: fema_post::results::UnstructuredMesh {
                points: vec![[0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
                connectivity: vec![0, 1, 2],
                offsets: vec![0, 3],
                cell_types: vec![VTK_TRIANGLE],
            },
            point_fields: Vec::new(),
            cell_fields: Vec::new(),
        };
        let internal = fema_post::results::UnstructuredMesh {
            points: vec![
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                [0.0, 0.0, 1.0],
            ],
            connectivity: vec![0, 1, 2],
            offsets: vec![0, 3],
            cell_types: vec![VTK_TRIANGLE],
        };
        let patches = vec![patch_a, patch_b];
        let mut skin = fema_post::viz::skin_from_unstructured(&patches);
        assert_eq!(skin.tri_face, vec![1, 2]);
        assert_eq!(
            skin.node_of_vertex,
            vec![0, 1, 2, 3, 4, 5],
            "skin_from_unstructured uses concatenated skin vertex ids"
        );
        remap_skin_to_internal_points(&mut skin, &internal);
        assert_eq!(
            skin.node_of_vertex,
            vec![1, 0, 2, 3, 1, 2],
            "vertices remap by coordinates onto global volume point ids"
        );
        let rs = ResultSet {
            analysis: AnalysisKind::CfdIncompressibleSteady,
            mesh: ResultMesh::Unstructured {
                internal: Arc::new(internal),
                patches,
            },
            steps: Vec::new(),
            summary: Summary::Cfd(CfdSummary::default()),
        };
        assert_eq!(
            patch_names(&rs),
            vec!["inlet".to_owned(), "walls".to_owned()]
        );
        assert_eq!(patch_name_for_tag(&rs, 1), Some("inlet"));
        assert_eq!(patch_name_for_tag(&rs, 2), Some("walls"));
        assert_eq!(patch_name_for_tag(&rs, 0), None);
        assert_eq!(patch_name_for_tag(&rs, 3), None);
    }

    #[test]
    fn field_list_is_the_union_over_all_steps() {
        let mesh = box_fixture();
        let n_nodes = mesh.n_nodes();
        let rs = ResultSet {
            analysis: AnalysisKind::StructuralModal,
            mesh: ResultMesh::Tet10(Arc::new(mesh)),
            steps: vec![
                ResultStep {
                    id: "mode_001".to_owned(),
                    label: "Mode 1 — 417.8 Hz".to_owned(),
                    time: None,
                    frequency_hz: Some(417.8),
                    fields: vec![Field::vector(
                        names::MODE_SHAPE,
                        Location::Node,
                        &vec![[0.0, 0.0, 0.0]; n_nodes],
                    )],
                },
                ResultStep {
                    id: "mode_002".to_owned(),
                    label: "Mode 2 — 912.3 Hz".to_owned(),
                    time: None,
                    frequency_hz: Some(912.3),
                    fields: vec![
                        Field::vector(
                            names::MODE_SHAPE,
                            Location::Node,
                            &vec![[0.0, 0.0, 0.0]; n_nodes],
                        ),
                        Field::scalar(names::ELEMENT_QUALITY, Location::Element, vec![1.0; 6]),
                    ],
                },
            ],
            summary: Summary::StructuralModal(ModalSummary::default()),
        };
        assert_eq!(
            field_list(&rs),
            vec![
                names::MODE_SHAPE.to_owned(),
                names::ELEMENT_QUALITY.to_owned()
            ]
        );
        assert_eq!(
            step_labels(&rs),
            vec![
                "Mode 1 — 417.8 Hz".to_owned(),
                "Mode 2 — 912.3 Hz".to_owned()
            ]
        );
    }

    /// W10-17: the coordinate-match fallback is a spatial grid and matches
    /// near points within `1e-9 × bbox diagonal` while rejecting far ones.
    #[test]
    fn remap_fallback_matches_near_points_within_tolerance_and_rejects_far() {
        let mut points = Vec::new();
        for i in 0..10 {
            for j in 0..10 {
                for k in 0..10 {
                    points.push([
                        f64::from(i) / 10.0,
                        f64::from(j) / 10.0,
                        f64::from(k) / 10.0,
                    ]);
                }
            }
        }
        let target = [0.3, 0.4, 0.5];
        let target_index = points
            .iter()
            .position(|&point| point == target)
            .map(|index| u32::try_from(index).expect("index fits u32"))
            .expect("grid contains target");
        let diagonal = fema_core::math::Aabb::from_points(&points).diagonal();
        let tolerance = 1.0e-9 * diagonal;
        let near = [
            target[0] + 5.0e-10,
            target[1] - 4.0e-10,
            target[2] + 3.0e-10,
        ];
        assert!(
            (near[0] - target[0]).powi(2)
                + (near[1] - target[1]).powi(2)
                + (near[2] - target[2]).powi(2)
                <= tolerance * tolerance
        );
        let far = [0.3, 0.4, 0.5 + 1.0e-5];

        let internal = UnstructuredMesh {
            points,
            connectivity: vec![0, 1, 2],
            offsets: vec![0, 3],
            cell_types: vec![VTK_TRIANGLE],
        };
        let exact_index = 0_u32;
        let mut skin = SkinMesh {
            node_of_vertex: vec![999, 999, 999],
            positions: vec![internal.points[0], near, far],
            triangles: vec![[0, 1, 2]],
            tri_face: vec![1],
            tri_parent_tet: vec![fema_post::viz::NO_PARENT_TET],
        };
        remap_skin_to_internal_points(&mut skin, &internal);
        assert_eq!(
            skin.node_of_vertex,
            vec![exact_index, target_index, u32::MAX],
            "exact bit match, grid near match, and far point rejection"
        );
    }

    /// W10-4: selecting a new step or field clears the streamline cache, and
    /// loading results clears it too (contract §16).
    #[test]
    fn step_field_and_reload_changes_clear_the_streamline_cache() {
        let mesh = box_fixture();
        let n_nodes = mesh.n_nodes();
        let skin = Arc::new(extract_skin(&mesh));
        let mut state = fresh_state();
        state.results = Some(LoadedResults {
            dir: PathBuf::from("/unused"),
            set: Arc::new(ResultSet {
                analysis: AnalysisKind::StructuralModal,
                mesh: ResultMesh::Tet10(Arc::new(mesh)),
                steps: (0..2)
                    .map(|mode| ResultStep {
                        id: format!("mode_{mode:03}"),
                        label: format!("Mode {mode}"),
                        time: None,
                        frequency_hz: Some(100.0 + f64::from(mode)),
                        fields: vec![
                            Field::vector(
                                names::MODE_SHAPE,
                                Location::Node,
                                &vec![[0.0, 0.0, 0.0]; n_nodes],
                            ),
                            Field::vector(
                                names::DISPLACEMENT,
                                Location::Node,
                                &vec![[0.0, 0.0, 0.0]; n_nodes],
                            ),
                        ],
                    })
                    .collect(),
                summary: Summary::StructuralModal(ModalSummary::default()),
            }),
            skin,
            step: 0,
        });

        state.streamline_cache.insert(1, Vec::new());
        select_step(&mut state, 1);
        assert!(
            state.streamline_cache.is_empty(),
            "select_step clears cached streamlines"
        );
        state.streamline_cache.insert(2, Vec::new());
        select_step(&mut state, 0);
        assert!(state.streamline_cache.is_empty());

        state.streamline_cache.insert(3, Vec::new());
        select_field(&mut state, names::DISPLACEMENT);
        assert!(
            state.streamline_cache.is_empty(),
            "select_field clears cached streamlines"
        );

        let dir = tempfile::tempdir().expect("tempdir");
        write_static_fixture(dir.path());
        state.streamline_cache.insert(4, Vec::new());
        load_results(dir.path(), &mut state).expect("load must succeed");
        assert!(
            state.streamline_cache.is_empty(),
            "load_results clears cached streamlines"
        );
    }

    #[test]
    fn select_step_clamps_and_select_field_sets_display() {
        let mesh = box_fixture();
        let n_nodes = mesh.n_nodes();
        let skin = Arc::new(extract_skin(&mesh));
        let mut state = fresh_state();
        state.results = Some(LoadedResults {
            dir: PathBuf::from("/unused"),
            set: Arc::new(ResultSet {
                analysis: AnalysisKind::StructuralModal,
                mesh: ResultMesh::Tet10(Arc::new(mesh)),
                steps: (0..2)
                    .map(|mode| ResultStep {
                        id: format!("mode_{mode:03}"),
                        label: format!("Mode {mode}"),
                        time: None,
                        frequency_hz: Some(100.0 + f64::from(mode)),
                        fields: vec![Field::vector(
                            names::MODE_SHAPE,
                            Location::Node,
                            &vec![[0.0, 0.0, 0.0]; n_nodes],
                        )],
                    })
                    .collect(),
                summary: Summary::StructuralModal(ModalSummary::default()),
            }),
            skin,
            step: 0,
        });

        select_step(&mut state, 1);
        assert_eq!(state.results.as_ref().expect("results").step, 1);
        let version_after_first = state.scene_version;
        select_step(&mut state, 99);
        assert_eq!(
            state.results.as_ref().expect("results").step,
            1,
            "out-of-range clamps to the last step"
        );
        assert_eq!(
            state.scene_version, version_after_first,
            "selecting the same step is not a scene change"
        );
        // Going back to the first step is a real scene change.
        select_step(&mut state, 0);
        assert_eq!(
            state.scene_version,
            version_after_first + 1,
            "changing the step bumps scene_version"
        );

        let version_before_field = state.scene_version;
        select_field(&mut state, names::MODE_SHAPE);
        assert_eq!(state.view.contour.field.as_deref(), Some(names::MODE_SHAPE));
        assert_eq!(state.view.display, DisplayMode::Result);
        assert_eq!(
            state.scene_version,
            version_before_field + 1,
            "changing the field bumps scene_version"
        );
        // Re-selecting the same field is not a scene change.
        select_field(&mut state, names::MODE_SHAPE);
        assert_eq!(
            state.scene_version,
            version_before_field + 1,
            "selecting the same field is not a scene change"
        );
    }

    #[test]
    fn patch_skin_fans_quads_and_polygons() {
        let patch = SurfacePatch {
            name: "inlet".to_owned(),
            mesh: fema_post::results::UnstructuredMesh {
                points: vec![
                    [0.0, 0.0, 0.0],
                    [1.0, 0.0, 0.0],
                    [1.0, 1.0, 0.0],
                    [0.0, 1.0, 0.0],
                    [2.0, 0.0, 0.0],
                    [2.0, 1.0, 0.0],
                ],
                // One quad (4 corners) and one triangle sharing points 4/5.
                connectivity: vec![0, 1, 2, 3, 1, 4, 5, 2],
                offsets: vec![0, 4, 7],
                cell_types: vec![VTK_QUAD, VTK_TRIANGLE],
            },
            point_fields: Vec::new(),
            cell_fields: Vec::new(),
        };
        let skin = patch_skin(std::slice::from_ref(&patch));
        assert_eq!(
            skin.positions.len(),
            6,
            "patch points are the skin vertices"
        );
        assert_eq!(skin.node_of_vertex, vec![0, 1, 2, 3, 4, 5]);
        assert_eq!(skin.triangles.len(), 3, "quad fans into 2, triangle is 1");
        assert_eq!(skin.triangles[0], [0, 1, 2], "quad fan starts at corner 0");
        assert_eq!(
            skin.triangles[1],
            [0, 2, 3],
            "quad fan ends at the last corner"
        );
        assert_eq!(skin.triangles[2], [1, 4, 5]);
        assert_eq!(skin.tri_face, vec![1, 1, 1]);
        assert!(
            skin.tri_parent_tet
                .iter()
                .all(|&t| t == fema_post::viz::NO_PARENT_TET)
        );
    }

    #[test]
    fn summary_lines_cover_all_kinds() {
        let static_lines = summary_lines(&ResultSet {
            analysis: AnalysisKind::StructuralStatic,
            mesh: ResultMesh::Tet10(Arc::new(box_fixture())),
            steps: Vec::new(),
            summary: Summary::StructuralStatic(StaticSummary {
                max_displacement: Extremum {
                    value: 0.001234,
                    location: [0.0, 0.0, 0.0],
                    entity: 0,
                },
                max_von_mises: Extremum {
                    value: 1.0e6,
                    location: [0.0, 0.0, 0.0],
                    entity: 0,
                },
                pass: Some(false),
                ..StaticSummary::default()
            }),
        });
        assert_eq!(static_lines.len(), 3);
        assert!(static_lines[0].contains("1.234e-3 m"), "{:?}", static_lines);
        assert!(static_lines[1].contains("1.000e6 Pa"), "{:?}", static_lines);
        assert!(static_lines[2].contains("FAIL"), "{:?}", static_lines);

        let thermal_lines = summary_lines(&ResultSet {
            analysis: AnalysisKind::ThermalSteady,
            mesh: ResultMesh::Tet10(Arc::new(box_fixture())),
            steps: Vec::new(),
            summary: Summary::Thermal(ThermalSummary {
                max_temperature: Extremum {
                    value: 350.0,
                    location: [0.0, 0.0, 0.0],
                    entity: 0,
                },
                min_temperature: Extremum {
                    value: 300.0,
                    location: [1.0, 0.0, 0.0],
                    entity: 0,
                },
                ..ThermalSummary::default()
            }),
        });
        assert!(thermal_lines[0].contains("3.000e2"), "{:?}", thermal_lines);
        assert!(thermal_lines[0].contains("3.500e2"), "{:?}", thermal_lines);

        let cfd_lines = summary_lines(&ResultSet {
            analysis: AnalysisKind::CfdIncompressibleSteady,
            mesh: ResultMesh::Tet10(Arc::new(box_fixture())),
            steps: Vec::new(),
            summary: Summary::Cfd(CfdSummary {
                solver: "simpleFoam".to_owned(),
                iterations: 250,
                converged: true,
                ..CfdSummary::default()
            }),
        });
        assert!(cfd_lines[0].contains("simpleFoam") && cfd_lines[0].contains("converged"));
    }

    /// The default-step rule: CFD starts at the final step, everything else
    /// at the first.
    #[test]
    fn default_step_rule() {
        assert_eq!(default_step(AnalysisKind::StructuralStatic, 1), 0);
        assert_eq!(default_step(AnalysisKind::StructuralModal, 5), 0);
        assert_eq!(default_step(AnalysisKind::ThermalTransient, 7), 0);
        assert_eq!(
            default_step(AnalysisKind::CfdIncompressibleTransient, 7),
            6,
            "CFD: final step"
        );
        assert_eq!(default_step(AnalysisKind::CfdCompressibleSteady, 0), 0);
    }
}
