//! Mesh settings panel & mesh run — task M4-14.
//!
//! Edits the `[mesh]` table (`size`, fixed quadratic `order = 2`, `optimize`
//! and the `[[mesh.refine]]` list) and starts the background mesh job
//! (M4-16) running the pipeline mesh stage with `StopAfter::Mesh`.
//!
//! The mesh job reads the case file from disk, so the panel requires a saved
//! case (`case_path` set and `dirty == false`); unsaved edits are reported
//! inline instead of silently meshing a stale file. If no geometry is loaded
//! yet, the panel offers "Import geometry" first (the geometry-import job of
//! M4-16). On job completion `jobs::apply_done` installs `state.mesh` /
//! `state.quality` and switches the view to [`DisplayMode::Mesh`], and this
//! panel shows the quality summary (minimum quality, node/tet counts,
//! poor/inverted counts and warnings).
//!
//! Per-face refine sizes are not blocked from being edited: instead the panel
//! shows live inline warnings whenever a refine size is not smaller than the
//! global size (the validation pass M4-24 gates the run/save as well).

use std::path::Path;

use egui::Ui;

use fema_core::case::{MeshSpec, RefineSpec};
use fema_pipeline::RunOptions;
use fema_post::MeshQualityReport;

use crate::jobs::{self, JobKind};
use crate::state::AppState;

/// Element interpolation order in v1: quadratic Tet10 (display-only).
pub const FIXED_MESH_ORDER: u8 = 2;

/// Default global mesh size [m] used when the geometry bbox is unavailable.
const DEFAULT_MESH_SIZE: f64 = 0.1;

// ---------------------------------------------------------------------------
// Pure helpers (no egui; covered by unit tests)
// ---------------------------------------------------------------------------

/// Default `[mesh]` table: size derived from the loaded geometry's bbox
/// diagonal (diagonal / 10) when available, order 2, optimize on, no refine
/// entries.
#[must_use]
pub fn default_mesh_spec(state: &AppState) -> MeshSpec {
    let size = state
        .geometry
        .as_ref()
        .map(|geometry| geometry.bbox.diagonal() / 10.0)
        .filter(|size| size.is_finite() && *size > 0.0)
        .unwrap_or(DEFAULT_MESH_SIZE);
    MeshSpec {
        size,
        order: FIXED_MESH_ORDER,
        min_size: None,
        curvature: None,
        optimize: true,
        refine: Vec::new(),
    }
}

/// Ensures `state.case.mesh` exists (creating the default table if needed)
/// and returns it mutably. Marks the document dirty when the table was
/// created.
pub fn ensure_mesh_spec(state: &mut AppState) -> &mut MeshSpec {
    if state.case.mesh.is_none() {
        state.case.mesh = Some(default_mesh_spec(state));
        state.dirty = true;
    }
    state.case.mesh.as_mut().expect("mesh spec inserted above")
}

/// Sets the global maximum element size [m] on the `[mesh]` table. No-op when
/// there is no `[mesh]` table or the value is unchanged.
pub fn set_mesh_size(state: &mut AppState, size: f64) -> bool {
    let existed = state.case.mesh.is_some();
    let spec = ensure_mesh_spec(state);
    if existed && spec.size == size {
        return false;
    }
    spec.size = size;
    state.dirty = true;
    true
}

/// Sets the `optimize` toggle (decision D19).
pub fn set_mesh_optimize(state: &mut AppState, optimize: bool) -> bool {
    let existed = state.case.mesh.is_some();
    let spec = ensure_mesh_spec(state);
    if existed && spec.optimize == optimize {
        return false;
    }
    spec.optimize = optimize;
    state.dirty = true;
    true
}

/// Appends a `[[mesh.refine]]` row for face group `group` with target size
/// `size` [m]. Creates the default `[mesh]` table first when it is absent
/// (via [`ensure_mesh_spec`], which marks the document dirty). Returns the
/// new row index.
///
/// # Errors
/// Returns an error without mutating the state when the group name is
/// empty/blank or when `size` is not a finite positive number (`size <= 0`),
/// matching the positivity rule enforced by [`refine_warnings`].
pub fn add_refine_entry(state: &mut AppState, group: &str, size: f64) -> Result<usize, String> {
    let group = group.trim();
    if group.is_empty() {
        return Err("Refine entry needs a face group name.".to_owned());
    }
    if !size.is_finite() || size <= 0.0 {
        return Err(format!(
            "Refine size must be a finite positive number (got {size} m)."
        ));
    }
    let spec = ensure_mesh_spec(state);
    spec.refine.push(RefineSpec {
        group: group.to_owned(),
        size,
        transition: None,
    });
    let index = spec.refine.len() - 1;
    state.dirty = true;
    Ok(index)
}

/// Changes the group of refine entry `index`. Returns whether it changed.
pub fn set_refine_group(state: &mut AppState, index: usize, group: &str) -> bool {
    let Some(entry) = state
        .case
        .mesh
        .as_mut()
        .and_then(|spec| spec.refine.get_mut(index))
    else {
        return false;
    };
    let group = group.trim();
    if entry.group == group {
        return false;
    }
    entry.group = group.to_owned();
    state.dirty = true;
    true
}

/// Changes the size [m] of refine entry `index`. Returns whether it changed.
/// Non-finite or non-positive sizes are ignored (returns `false`) so refine
/// entries stay consistent with [`refine_warnings`]'s positivity rule.
pub fn set_refine_size(state: &mut AppState, index: usize, size: f64) -> bool {
    if !size.is_finite() || size <= 0.0 {
        return false;
    }
    let Some(entry) = state
        .case
        .mesh
        .as_mut()
        .and_then(|spec| spec.refine.get_mut(index))
    else {
        return false;
    };
    if entry.size == size {
        return false;
    }
    entry.size = size;
    state.dirty = true;
    true
}

/// Changes the optional transition distance [m] of refine entry `index`.
pub fn set_refine_transition(state: &mut AppState, index: usize, transition: Option<f64>) -> bool {
    let Some(entry) = state
        .case
        .mesh
        .as_mut()
        .and_then(|spec| spec.refine.get_mut(index))
    else {
        return false;
    };
    if entry.transition == transition {
        return false;
    }
    entry.transition = transition;
    state.dirty = true;
    true
}

/// Removes refine entry `index`; `false` for an out-of-range index.
pub fn remove_refine_entry(state: &mut AppState, index: usize) -> bool {
    let Some(spec) = state.case.mesh.as_mut() else {
        return false;
    };
    if index >= spec.refine.len() {
        return false;
    }
    spec.refine.remove(index);
    state.dirty = true;
    true
}

/// Live sanity warnings for the `[mesh]` refine list: every refine target
/// size must be positive and strictly smaller than the global mesh size.
#[must_use]
pub fn refine_warnings(spec: &MeshSpec) -> Vec<String> {
    let mut warnings = Vec::new();
    if !spec.size.is_finite() || spec.size <= 0.0 {
        warnings.push(format!(
            "mesh.size: global size {} m must be positive.",
            spec.size
        ));
    }
    for (index, entry) in spec.refine.iter().enumerate() {
        if entry.group.trim().is_empty() {
            warnings.push(format!(
                "mesh.refine[{index}].group: choose a face group for this refine entry."
            ));
        }
        if !entry.size.is_finite() || entry.size <= 0.0 {
            warnings.push(format!(
                "mesh.refine[{index}].size: refine size {} m must be positive.",
                entry.size
            ));
        } else if spec.size.is_finite() && entry.size >= spec.size {
            warnings.push(format!(
                "mesh.refine[{index}].size: refine size {} m is not smaller than the \
                 global mesh size {} m (local refinement has no effect).",
                entry.size, spec.size
            ));
        }
    }
    warnings
}

/// One-line quality summary shown after a mesh run: minimum/avg quality,
/// node and tetrahedron counts, poor/inverted counts and warning count.
#[must_use]
pub fn mesh_quality_summary(quality: &MeshQualityReport) -> String {
    format!(
        "min quality {:.3} (avg {:.3}) — {} nodes, {} tets, {} poor, {} inverted, {} warning(s)",
        quality.min_quality,
        quality.avg_quality,
        quality.n_nodes,
        quality.n_tets,
        quality.n_poor,
        quality.n_inverted,
        quality.warnings.len()
    )
}

/// Why the "Import geometry" action is unavailable, or `None` when ready.
///
/// Importing uses a snapshot of the in-memory `[geometry]` spec, so a saved
/// case is not required. It blocks only while another job runs, when the
/// configured file does not exist, or when gmsh is needed but unavailable.
#[must_use]
pub fn geometry_import_blocker(state: &AppState) -> Option<String> {
    if state.jobs.is_busy() {
        return Some("A background job is already running — wait or cancel it first.".to_owned());
    }
    let resolved = state.resolve_geometry_path();
    if !resolved.is_file() {
        return Some(format!(
            "Choose a geometry file first — '{}' does not exist.",
            state.case.geometry.file.display()
        ));
    }
    match fema_geometry::GeometryKind::from_path(&state.case.geometry.file) {
        Ok(fema_geometry::GeometryKind::Msh) => {}
        Ok(_) => {
            if let Err(err) = state.tools.require(fema_core::tools::Tool::Gmsh) {
                return Some(format!(
                    "Gmsh is required to import STEP/STL geometry: {err}"
                ));
            }
        }
        Err(err) => return Some(err.to_string()),
    }
    None
}

/// Why the "Mesh" action is unavailable, or `None` when ready to start.
#[must_use]
pub fn mesh_run_blocker(state: &AppState) -> Option<String> {
    if state.jobs.is_busy() {
        return Some("A background job is already running — wait or cancel it first.".to_owned());
    }
    if state.geometry.is_none() {
        return Some("Import geometry first — no geometry is loaded.".to_owned());
    }
    if state.case.mesh.is_none() {
        return Some("Add [mesh] settings first.".to_owned());
    }
    if state.case_path.is_none() {
        return Some("Save the case to a file before meshing.".to_owned());
    }
    if state.dirty {
        return Some(
            "Save the case before meshing — the job reads the saved case file.".to_owned(),
        );
    }
    None
}

/// Starts the geometry-import job for the current `[geometry]` settings.
///
/// Uses a spec snapshot instead of re-reading a saved case file: unsaved
/// documents are allowed, with a temporary work directory owned by the worker.
///
/// # Errors
/// The blocker message when the action is unavailable, or the job-start
/// refusal when the worker cannot be spawned.
pub fn start_geometry_import_job(state: &mut AppState) -> Result<(), String> {
    if let Some(blocker) = geometry_import_blocker(state) {
        return Err(blocker);
    }
    let spec = state.case.geometry.clone();
    let base_dir = state
        .case_path
        .as_deref()
        .and_then(Path::parent)
        .map(Path::to_path_buf)
        .unwrap_or_else(|| {
            std::env::current_dir().unwrap_or_else(|_| std::path::PathBuf::from("."))
        });
    let work_dir = state
        .case_path
        .as_deref()
        .and_then(Path::parent)
        .map(|dir| {
            dir.join(format!("{}.results", state.case.case.name))
                .join("geometry")
        });
    state.geometry_import_error = None;
    jobs::start_geometry_import(spec, base_dir, work_dir, state)
}

/// Starts the pipeline mesh job (`StopAfter::Mesh` is forced by
/// [`jobs::start`] for [`JobKind::Mesh`]).
///
/// # Errors
/// The blocker message when the geometry/mesh settings/case file/job slot is
/// not ready, or the job-start refusal.
pub fn start_mesh_job(state: &mut AppState) -> Result<(), String> {
    if let Some(blocker) = mesh_run_blocker(state) {
        return Err(blocker);
    }
    let Some(path) = state.case_path.clone() else {
        return Err("Save the case to a file before meshing.".to_owned());
    };
    jobs::start(JobKind::Mesh, &path, &RunOptions::default(), state)
}

// ---------------------------------------------------------------------------
// egui rendering
// ---------------------------------------------------------------------------

/// Renders the Mesh settings panel (contracts §16 panel signature).
pub fn show(ui: &mut Ui, state: &mut AppState) {
    ui.heading("Mesh settings");
    ui.add_space(4.0);

    if state.case.mesh.is_none() {
        ui.label(
            egui::RichText::new("No [mesh] table yet — add one to configure meshing.")
                .weak()
                .small(),
        );
        if ui
            .button("＋ add [mesh] settings")
            .on_hover_text("Create the [mesh] table with defaults (order 2, optimize on).")
            .clicked()
        {
            ensure_mesh_spec(state);
        }
    } else {
        settings_form(ui, state);
    }

    ui.add_space(6.0);
    ui.separator();
    run_section(ui, state);

    let diagnostics: Vec<_> = state
        .validation
        .as_ref()
        .map(|report| {
            report
                .diagnostics
                .iter()
                .filter(|diagnostic| {
                    diagnostic.path == "mesh" || diagnostic.path.starts_with("mesh.")
                })
                .cloned()
                .collect()
        })
        .unwrap_or_default();
    if !diagnostics.is_empty() {
        ui.add_space(4.0);
        for diagnostic in &diagnostics {
            crate::panels::common::diagnostic_line(
                ui,
                diagnostic.severity,
                &format!("{}: {}", diagnostic.path, diagnostic.message),
            );
        }
    }
}

/// Global size, order (fixed 2), optimize toggle and refine list.
fn settings_form(ui: &mut Ui, state: &mut AppState) {
    let Some(spec) = state.case.mesh.as_ref() else {
        return;
    };
    let mut size = spec.size;
    let mut optimize = spec.optimize;

    egui::Grid::new("fema_mesh_settings")
        .num_columns(2)
        .spacing([8.0, 4.0])
        .show(ui, |ui| {
            ui.label("Global size [m]")
                .on_hover_text("Target maximum element size [m].");
            if ui
                .add(
                    egui::DragValue::new(&mut size)
                        .speed(0.005)
                        .range(0.0..=1.0e9),
                )
                .changed()
            {
                set_mesh_size(state, size);
            }
            ui.end_row();

            ui.label("Order")
                .on_hover_text("Element interpolation order — fixed at 2 (quadratic Tet10) in v1.");
            ui.label(format!("{FIXED_MESH_ORDER} (fixed, quadratic Tet10)"));
            ui.end_row();

            ui.label("Optimize")
                .on_hover_text("Apply the Gmsh mesh optimizer to the final mesh (D19).");
            if ui.checkbox(&mut optimize, "optimize mesh").changed() {
                set_mesh_optimize(state, optimize);
            }
            ui.end_row();
        });

    ui.add_space(4.0);
    ui.strong("Per-face refinement");
    let Some(spec) = state.case.mesh.as_ref() else {
        return;
    };
    let warnings = refine_warnings(spec);
    let n_refine = spec.refine.len();
    let face_groups: Vec<String> = state
        .case
        .groups
        .iter()
        .filter(|(_, def)| !def.faces.is_empty())
        .map(|(name, _)| name.clone())
        .collect();

    for index in 0..n_refine {
        let Some(entry) = state
            .case
            .mesh
            .as_ref()
            .and_then(|spec| spec.refine.get(index))
        else {
            continue;
        };
        let current_group = entry.group.clone();
        let mut entry_size = entry.size;
        let mut remove = false;
        ui.horizontal_wrapped(|ui| {
            egui::ComboBox::from_id_salt(("fema_mesh_refine_group", index))
                .width(160.0)
                .truncate()
                .selected_text(if current_group.is_empty() {
                    "—".to_owned()
                } else {
                    current_group.clone()
                })
                .show_ui(ui, |ui| {
                    let mut options = face_groups.clone();
                    if !options.contains(&current_group) && !current_group.is_empty() {
                        options.push(current_group.clone());
                    }
                    for group in options {
                        if ui
                            .selectable_label(group == current_group, &group)
                            .clicked()
                        {
                            set_refine_group(state, index, &group);
                        }
                    }
                });
            ui.label("size [m]");
            if ui
                .add(
                    egui::DragValue::new(&mut entry_size)
                        .speed(0.005)
                        .range(0.0..=1.0e9),
                )
                .changed()
            {
                set_refine_size(state, index, entry_size);
            }
            if ui
                .small_button("✕")
                .on_hover_text("Remove refine entry.")
                .clicked()
            {
                remove = true;
            }
        });
        if remove {
            remove_refine_entry(state, index);
            break;
        }
    }

    ui.horizontal_wrapped(|ui| {
        let default_group = face_groups.first().cloned().unwrap_or_default();
        let default_size = state.case.mesh.as_ref().map_or(0.0, |spec| spec.size * 0.5);
        let add = ui.add_enabled(
            !default_group.is_empty(),
            egui::Button::new("＋ add refine entry"),
        );
        if add
            .on_disabled_hover_text("Create a face group first (Named groups panel).")
            .clicked()
            && let Err(err) = add_refine_entry(state, &default_group, default_size)
        {
            state.push_log(fema_core::progress::LogLevel::Warn, "mesh", err);
        }
    });

    for warning in warnings {
        ui.horizontal_wrapped(|ui| {
            ui.colored_label(egui::Color32::YELLOW, "⚠");
            ui.label(warning);
        });
    }
}

/// Geometry import / mesh run controls, job progress and quality report.
fn run_section(ui: &mut Ui, state: &mut AppState) {
    if state.geometry.is_none() {
        let blocker = geometry_import_blocker(state);
        let enabled = blocker.is_none();
        let response = ui.add_enabled(enabled, egui::Button::new("Import geometry"));
        let response = if let Some(blocker) = &blocker {
            response.on_disabled_hover_text(blocker.clone())
        } else {
            response.on_hover_text("Import the geometry file as a background job.")
        };
        if response.clicked()
            && let Err(err) = start_geometry_import_job(state)
        {
            state.push_log(fema_core::progress::LogLevel::Warn, "mesh", err);
        }
        if ui.button("Choose geometry…").clicked() {
            crate::panels::properties::choose_geometry_dialog(state);
        }
        ui.label(
            egui::RichText::new("Mesh generation needs geometry loaded first.")
                .weak()
                .small(),
        );
        if let Some(blocker) = blocker {
            ui.label(egui::RichText::new(blocker).weak().small());
        }
    } else {
        let blocker = mesh_run_blocker(state);
        let enabled = blocker.is_none();
        let response = ui.add_enabled(enabled, egui::Button::new("Mesh"));
        let response = if let Some(blocker) = &blocker {
            response.on_disabled_hover_text(blocker.clone())
        } else {
            response.on_hover_text("Run the pipeline mesh stage as a background job.")
        };
        if response.clicked()
            && let Err(err) = start_mesh_job(state)
        {
            state.push_log(fema_core::progress::LogLevel::Warn, "mesh", err);
        }
        if let Some(blocker) = blocker {
            ui.label(egui::RichText::new(blocker).weak().small());
        }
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

    if let Some(quality) = state.quality.as_ref() {
        ui.add_space(6.0);
        ui.strong("Mesh quality");
        ui.label(mesh_quality_summary(quality));
        for warning in &quality.warnings {
            ui.horizontal_wrapped(|ui| {
                ui.colored_label(egui::Color32::YELLOW, "⚠");
                ui.label(warning);
            });
        }
    }
}

#[cfg(test)]
mod tests {
    use fema_core::case::{Case, MeshSpec};
    use fema_core::groups::GroupDef;

    use super::*;
    use crate::state::blank_case;

    fn fixture_state() -> AppState {
        let mut state = AppState::for_tests();
        state.case = blank_case();
        state.case.mesh = Some(MeshSpec {
            size: 0.1,
            order: 2,
            min_size: None,
            curvature: None,
            optimize: true,
            refine: Vec::new(),
        });
        state.case.groups.insert(
            "top".to_owned(),
            GroupDef {
                faces: vec![1],
                ..GroupDef::default()
            },
        );
        state.dirty = false;
        state
    }

    #[test]
    fn refine_entry_add_edit_remove() {
        let mut state = fixture_state();
        let version = state.scene_version;
        let index = add_refine_entry(&mut state, "top", 0.02).expect("add refine");
        assert_eq!(index, 0);
        assert!(state.dirty);
        assert_eq!(state.case.mesh.as_ref().expect("mesh").refine.len(), 1);
        assert_eq!(
            state.case.mesh.as_ref().expect("mesh").refine[0].group,
            "top"
        );
        assert_eq!(state.case.mesh.as_ref().expect("mesh").refine[0].size, 0.02);
        assert_eq!(
            state.scene_version, version,
            "mesh settings do not affect the scene"
        );

        assert!(set_refine_size(&mut state, 0, 0.05));
        assert!(!set_refine_group(&mut state, 0, "top"), "idempotent");
        assert!(set_refine_group(&mut state, 0, "bottom"));
        assert_eq!(
            state.case.mesh.as_ref().expect("mesh").refine[0].group,
            "bottom"
        );
        assert_eq!(state.case.mesh.as_ref().expect("mesh").refine[0].size, 0.05);

        assert!(remove_refine_entry(&mut state, 0));
        assert!(state.case.mesh.as_ref().expect("mesh").refine.is_empty());
        assert!(!remove_refine_entry(&mut state, 0));
    }

    /// W10-10: non-positive and non-finite refine sizes are rejected without
    /// mutating the document; valid sizes still work.
    #[test]
    fn add_refine_entry_rejects_non_positive_and_non_finite_sizes() {
        let mut state = fixture_state();
        let before = state.case.clone();
        for bad in [0.0, -0.01, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let err = add_refine_entry(&mut state, "top", bad)
                .expect_err("non-positive/non-finite refine size must be rejected");
            assert!(err.contains("positive"), "message names the rule: {err}");
        }
        assert!(add_refine_entry(&mut state, "  ", 0.01).is_err());
        assert_eq!(state.case, before, "rejected adds leave the case untouched");
        assert!(!state.dirty);

        let index = add_refine_entry(&mut state, "top", 0.02).expect("positive size");
        assert_eq!(index, 0);
        assert!(!set_refine_size(&mut state, 0, 0.0));
        assert!(!set_refine_size(&mut state, 0, -1.0));
        assert!(!set_refine_size(&mut state, 0, f64::NAN));
        assert_eq!(
            state.case.mesh.as_ref().expect("mesh").refine[0].size,
            0.02,
            "invalid size edits are ignored"
        );
        assert!(set_refine_size(&mut state, 0, 0.03));
    }

    /// W10-10: the docs and behavior agree — `add_refine_entry` auto-creates
    /// the default `[mesh]` table when absent and marks the document dirty.
    #[test]
    fn add_refine_entry_creates_the_mesh_table_when_missing() {
        let mut state = AppState::for_tests();
        state.case = blank_case();
        assert!(state.case.mesh.is_none());
        assert!(!state.dirty);
        let index = add_refine_entry(&mut state, "top", 0.05).expect("auto-creates [mesh]");
        assert_eq!(index, 0);
        let mesh = state
            .case
            .mesh
            .as_ref()
            .expect("default mesh table inserted");
        assert_eq!(mesh.order, FIXED_MESH_ORDER);
        assert!(mesh.optimize);
        assert_eq!(mesh.refine.len(), 1);
        assert_eq!(mesh.refine[0].group, "top");
        assert_eq!(mesh.refine[0].size, 0.05);
        assert!(state.dirty);
    }

    #[test]
    fn refine_warnings_flag_sizes_not_smaller_than_global() {
        let spec = MeshSpec {
            size: 0.1,
            order: 2,
            min_size: None,
            curvature: None,
            optimize: true,
            refine: vec![
                RefineSpec {
                    group: "top".to_owned(),
                    size: 0.02,
                    transition: None,
                },
                RefineSpec {
                    group: "bottom".to_owned(),
                    size: 0.1,
                    transition: None,
                },
                RefineSpec {
                    group: "side".to_owned(),
                    size: 0.2,
                    transition: None,
                },
            ],
        };
        let warnings = refine_warnings(&spec);
        assert_eq!(warnings.len(), 2, "0.1 and 0.2 both warn: {warnings:?}");
        assert!(warnings[0].contains("mesh.refine[1].size"));
        assert!(warnings[1].contains("mesh.refine[2].size"));
    }

    #[test]
    fn mesh_toml_round_trips_including_refine_entries() {
        let mut state = fixture_state();
        add_refine_entry(&mut state, "top", 0.025).expect("add");
        set_refine_transition(&mut state, 0, Some(0.3));
        set_mesh_size(&mut state, 0.12);
        set_mesh_optimize(&mut state, false);

        let text = state.case.to_toml_string().expect("serialize");
        let parsed = Case::from_toml_str(&text).expect("parse");
        assert_eq!(parsed, state.case);
        let mesh = parsed.mesh.expect("mesh table survives");
        assert_eq!(mesh.size, 0.12);
        assert_eq!(mesh.order, 2);
        assert!(!mesh.optimize);
        assert_eq!(mesh.refine.len(), 1);
        assert_eq!(mesh.refine[0].group, "top");
        assert_eq!(mesh.refine[0].size, 0.025);
        assert_eq!(mesh.refine[0].transition, Some(0.3));
    }

    #[test]
    fn default_mesh_spec_uses_geometry_scale_and_fixed_order() {
        let state = fixture_state();
        let spec = default_mesh_spec(&state);
        assert_eq!(spec.order, FIXED_MESH_ORDER);
        assert!(spec.optimize);
        assert!(spec.size > 0.0);
    }

    #[test]
    fn geometry_import_blocker_checks_file_and_gmsh_not_saved_case() {
        let mut state = fixture_state();
        // Fresh untitled document points at a non-existent file.
        assert!(
            geometry_import_blocker(&state)
                .expect("missing geometry blocked")
                .contains("geometry file")
        );
        assert!(
            mesh_run_blocker(&state)
                .expect("mesh blocked")
                .contains("geometry")
        );

        // An existing .msh needs neither gmsh nor a saved/dirty-free case.
        let dir = tempfile::tempdir().expect("tempdir");
        let msh = dir.path().join("box.msh");
        std::fs::write(&msh, b"fixture").expect("write msh fixture");
        state.case.geometry.file = msh.clone();
        state.dirty = true;
        assert!(
            geometry_import_blocker(&state).is_none(),
            "unsaved .msh import must be allowed without gmsh"
        );
        assert!(
            mesh_run_blocker(&state)
                .expect("still blocked without loaded geometry")
                .contains("geometry")
        );

        // STEP needs gmsh (for_tests has no tools configured).
        let step = dir.path().join("part.step");
        std::fs::write(&step, b"fixture").expect("write step fixture");
        state.case.geometry.file = step;
        assert!(
            geometry_import_blocker(&state)
                .expect("missing gmsh blocked")
                .contains("Gmsh")
        );

        // Any running job blocks starting another.
        state.case.geometry.file = msh;
        state.jobs.kind = Some(crate::jobs::JobKind::Mesh);
        assert!(
            geometry_import_blocker(&state)
                .expect("busy blocked")
                .contains("already running")
        );
        state.jobs.kind = None;
    }

    #[test]
    fn quality_summary_contains_min_quality_and_counts() {
        let quality = MeshQualityReport {
            n_nodes: 120,
            n_tets: 48,
            n_boundary_tris: 24,
            min_quality: 0.42,
            avg_quality: 0.81,
            min_jacobian_ratio: 0.7,
            histogram: [0; 10],
            n_poor: 2,
            n_inverted: 1,
            worst_elements: Vec::new(),
            warnings: vec!["poor elements present".to_owned()],
        };
        let summary = mesh_quality_summary(&quality);
        assert!(summary.contains("0.420"), "{summary}");
        assert!(summary.contains("120 nodes"), "{summary}");
        assert!(summary.contains("48 tets"), "{summary}");
        assert!(summary.contains("2 poor"), "{summary}");
        assert!(summary.contains("1 inverted"), "{summary}");
        assert!(summary.contains("1 warning"), "{summary}");
    }
}
