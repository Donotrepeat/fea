//! Materials panel — task M4-12.
//!
//! Edits the `[[material]]` entries of [`AppState::case`] in place: the list
//! view shows every assignment (name, group chips, inline/library badge),
//! the entry view (opened by selecting a Materials row in the model tree,
//! M4-10) edits the name, the group multi-select, the inline numeric fields
//! (egui [`egui::DragValue`] with SI-unit tooltips), the orthotropic model
//! switch and the orientation vectors.
//!
//! Numeric editing happens **directly on the case struct** (the serde types
//! of M0-06) — there is no shadow copy, invalid intermediate states are fine
//! and [`Case::validate`](fema_core::case::Case::validate) gates save/run.
//! Every mutation sets [`AppState::dirty`]; materials do not affect the
//! scene, so `scene_version` is never bumped here (scene colours stay
//! group-based, per the task's out-of-scope note).
//!
//! Live validation: every mutation re-runs [`Case::validate`] via
//! [`refresh_validation`] and stores the report in [`AppState::validation`];
//! the diagnostics whose path is `material[i]`/`material[i].…` are shown
//! inline under the edited entry (the full report remains the job of the
//! M4-24 panel, which is not duplicated here).
//!
//! Documented deviations from the task sketch:
//! - **Orientation modes.** The task says "dropdown (global axes / local
//!   axes by 3 vectors / axis+angle)". The binding case schema (contracts
//!   §4.2/§5, `Orientation { axis1: Vec3, axis2: Vec3 }` with
//!   `deny_unknown_fields`) can only represent *global axes* (no
//!   `orientation` key) and *local axes by two base vectors*; there is no
//!   kind tag and no axis+angle encoding. The panel therefore offers exactly
//!   those two, editing `axis1`/`axis2` with vector editors; an axis+angle
//!   mode cannot be serialized and is out of scope until the schema grows.
//! - **Raw display of orientation vectors.** The task says "display raw,
//!   store normalized", but panels are stateless (`pub fn show(ui, state)`,
//!   contracts §16) and cannot hold raw editing buffers. The panel
//!   normalizes each axis immediately on edit and displays the stored
//!   (normalized) value. This is semantically equivalent: `Orientation::
//!   rotation` normalizes anyway and Gram-Schmidt is scale-invariant, so
//!   normalizing both axes independently before storing never changes the
//!   resulting rotation. A zero axis cannot be normalized and is stored
//!   as-is (the inline `rotation()` error is shown as a warning).
//! - **`add_material_from_library`.** Already published by the M4-10 tree
//!   panel (`panels::tree::add_material_from_library`); it is reused instead
//!   of duplicated.

use egui::Ui;

use fema_core::case::{Diagnostic, Severity, ValidationReport};
use fema_core::material::{
    Conductivity, ElasticModel, MaterialRecord, MaterialSource, Orientation,
};
use fema_core::math::normalize;

use crate::panels::common::{self, diagnostic_line, drag, drag_vec3};
use crate::panels::tree::{add_material_from_library, remove_item as tree_remove_item};
use crate::state::{AppState, TreeItem};

/// Fallback Young's modulus [Pa] for the inline toggle when the entry's name
/// does not resolve in the library (documented default; the user edits it).
const INLINE_DEFAULT_YOUNGS_MODULUS: f64 = 1.0e9;

/// Fallback Poisson's ratio for the inline toggle without a library match.
const INLINE_DEFAULT_POISSON: f64 = 0.3;

/// Default density [kg/m³] when unsetting a `＋` field (water-ish).
const DEFAULT_DENSITY: f64 = 1000.0;

/// Default isotropic thermal conductivity [W/(m·K)] when added.
const DEFAULT_CONDUCTIVITY: f64 = 1.0;

/// Default specific heat [J/(kg·K)] when added.
const DEFAULT_SPECIFIC_HEAT: f64 = 500.0;

/// Default emissivity when added.
const DEFAULT_EMISSIVITY: f64 = 0.5;

/// Default yield strength [Pa] when added.
const DEFAULT_YIELD_STRENGTH: f64 = 100.0e6;

/// Default ultimate strength [Pa] when added.
const DEFAULT_ULTIMATE_STRENGTH: f64 = 200.0e6;

/// DragValue speed for Young's/shear moduli [Pa] fields.
const SPEED_MODULUS: f64 = 1.0e8;

/// DragValue speed for strength [Pa] fields.
const SPEED_STRENGTH: f64 = 1.0e6;

/// DragValue speed for the density [kg/m³] field.
const SPEED_DENSITY: f64 = 10.0;

/// DragValue speed for Poisson's-ratio fields.
const SPEED_POISSON: f64 = 0.01;

/// DragValue speed for thermal conductivity [W/(m·K)] fields.
const SPEED_CONDUCTIVITY: f64 = 0.1;

/// DragValue speed for the specific heat [J/(kg·K)] field.
const SPEED_SPECIFIC_HEAT: f64 = 5.0;

/// DragValue speed for emissivity (range 0..1).
const SPEED_EMISSIVITY: f64 = 0.01;

/// DragValue speed for orientation axis components.
const SPEED_AXIS: f64 = 0.05;

/// The orientation assigned when the user adds one: local axes = global axes
/// (`e1` = +x, `e2` = +y).
const DEFAULT_ORIENTATION: Orientation = Orientation {
    axis1: [1.0, 0.0, 0.0],
    axis2: [0.0, 1.0, 0.0],
};

// ---------------------------------------------------------------------------
// Pure helpers (no egui; covered by unit tests)
// ---------------------------------------------------------------------------

/// The material names the "add" dropdown lists: built-in + user library
/// entries (M2-10/M2-11), exactly `MaterialLibrary::names`.
#[must_use]
pub fn library_names(state: &AppState) -> Vec<String> {
    state.library.names()
}

/// Where a library name comes from (`None` when it does not resolve).
#[must_use]
pub fn library_source(state: &AppState, name: &str) -> Option<MaterialSource> {
    state.library.source(name)
}

/// Whether `name` selects volumes. The implicit group `all` is always a
/// volume group (decision D17); everything else needs a `[groups]` entry
/// with a non-empty `volumes` list. Unknown/non-volume names return `false`
/// so the panel can flag them before validation does.
#[must_use]
pub fn is_volume_group(state: &AppState, name: &str) -> bool {
    if name == "all" {
        return true;
    }
    state
        .case
        .groups
        .get(name)
        .is_some_and(|def| !def.volumes.is_empty())
}

/// Row label of one assignment in the list view.
#[must_use]
pub fn row_label(state: &AppState, index: usize) -> String {
    let Some(assignment) = state.case.materials.get(index) else {
        return "<missing>".to_owned();
    };
    let groups = if assignment.groups.is_empty() {
        "all volumes".to_owned()
    } else {
        assignment.groups.join(", ")
    };
    let kind = if assignment.properties.model.is_some() {
        "inline"
    } else {
        "library"
    };
    format!("{} — {groups} ({kind})", assignment.name)
}

/// Renames a `[[material]]` entry. A library-reference entry renamed to a
/// library name keeps resolving; an unknown name is flagged by validation
/// (`material[i].name`). Stale indices are a no-op.
pub fn set_material_name(state: &mut AppState, index: usize, name: &str) {
    let Some(assignment) = state.case.materials.get_mut(index) else {
        return;
    };
    assignment.name = name.to_owned();
    state.dirty = true;
    refresh_validation(state);
}

/// Replaces the group list of a `[[material]]` entry. Order is kept,
/// duplicates removed. Stale indices are a no-op.
pub fn set_material_groups(state: &mut AppState, index: usize, groups: Vec<String>) {
    let Some(assignment) = state.case.materials.get_mut(index) else {
        return;
    };
    let mut unique: Vec<String> = Vec::new();
    for group in groups {
        if !unique.contains(&group) {
            unique.push(group);
        }
    }
    assignment.groups = unique;
    state.dirty = true;
    refresh_validation(state);
}

/// Adds/removes one group from a `[[material]]` entry's group list
/// (the group-chip click). Stale indices are a no-op.
pub fn toggle_material_group(state: &mut AppState, index: usize, group: &str) {
    let Some(assignment) = state.case.materials.get_mut(index) else {
        return;
    };
    let groups = &mut assignment.groups;
    if let Some(position) = groups.iter().position(|g| g == group) {
        groups.remove(position);
    } else {
        groups.push(group.to_owned());
    }
    state.dirty = true;
    refresh_validation(state);
}

/// Clears the inline definition: the entry becomes a pure library reference
/// (`properties.model = None`). The inline properties are reset to the empty
/// record — a reference's leftover keys would be serialized into the case
/// file but silently ignored by resolution (contracts §4.3 rules), so they
/// are dropped instead of kept as dead data.
pub fn clear_inline(state: &mut AppState, index: usize) {
    let Some(assignment) = state.case.materials.get_mut(index) else {
        return;
    };
    assignment.properties = MaterialRecord::default();
    state.dirty = true;
    refresh_validation(state);
}

/// Turns a library reference into a full inline definition. The properties
/// are prefilled from the library material of the same name when it
/// resolves; otherwise a documented isotropic fallback
/// (E = 1 e9 Pa, ν = 0.3) is used so the numeric fields start somewhere sane.
pub fn set_inline_from_library(state: &mut AppState, index: usize) {
    let Some(name) = state.case.materials.get(index).map(|a| a.name.clone()) else {
        return;
    };
    let record = match state.library.get(&name) {
        Some(material) => material.to_record(),
        None => MaterialRecord {
            model: Some(ElasticModel::Isotropic),
            youngs_modulus: Some(INLINE_DEFAULT_YOUNGS_MODULUS),
            poisson_ratio: Some(INLINE_DEFAULT_POISSON),
            ..MaterialRecord::default()
        },
    };
    let Some(assignment) = state.case.materials.get_mut(index) else {
        return;
    };
    assignment.properties = record;
    state.dirty = true;
    refresh_validation(state);
}

/// Sets the inline elastic model to isotropic (E, ν) and clears the
/// orthotropic keys — they would otherwise survive as dead data in the
/// serialized case file. Stale indices are a no-op.
pub fn set_inline_isotropic(
    state: &mut AppState,
    index: usize,
    youngs_modulus: f64,
    poisson_ratio: f64,
) {
    let Some(assignment) = state.case.materials.get_mut(index) else {
        return;
    };
    assignment.properties.model = Some(ElasticModel::Isotropic);
    assignment.properties.youngs_modulus = Some(youngs_modulus);
    assignment.properties.poisson_ratio = Some(poisson_ratio);
    assignment.properties.e1 = None;
    assignment.properties.e2 = None;
    assignment.properties.e3 = None;
    assignment.properties.g12 = None;
    assignment.properties.g23 = None;
    assignment.properties.g13 = None;
    assignment.properties.nu12 = None;
    assignment.properties.nu23 = None;
    assignment.properties.nu13 = None;
    state.dirty = true;
    refresh_validation(state);
}

/// Sets the inline elastic model to orthotropic (all nine moduli) and clears
/// the isotropic keys. Stale indices are a no-op.
#[allow(clippy::too_many_arguments)] // the orthotropic model has nine moduli
pub fn set_inline_orthotropic(
    state: &mut AppState,
    index: usize,
    e1: f64,
    e2: f64,
    e3: f64,
    g12: f64,
    g23: f64,
    g13: f64,
    nu12: f64,
    nu23: f64,
    nu13: f64,
) {
    let Some(assignment) = state.case.materials.get_mut(index) else {
        return;
    };
    assignment.properties.model = Some(ElasticModel::Orthotropic);
    assignment.properties.e1 = Some(e1);
    assignment.properties.e2 = Some(e2);
    assignment.properties.e3 = Some(e3);
    assignment.properties.g12 = Some(g12);
    assignment.properties.g23 = Some(g23);
    assignment.properties.g13 = Some(g13);
    assignment.properties.nu12 = Some(nu12);
    assignment.properties.nu23 = Some(nu23);
    assignment.properties.nu13 = Some(nu13);
    assignment.properties.youngs_modulus = None;
    assignment.properties.poisson_ratio = None;
    state.dirty = true;
    refresh_validation(state);
}

/// Sets or clears the orientation of a `[[material]]` entry.
/// `Some(orientation)` is stored with both axes normalized (see the module
/// docs for the display/store deviation); `None` means local axes = global
/// axes. Stale indices are a no-op.
pub fn set_orientation(state: &mut AppState, index: usize, orientation: Option<Orientation>) {
    let Some(assignment) = state.case.materials.get_mut(index) else {
        return;
    };
    assignment.orientation = orientation.map(|mut o| {
        normalize_axes(&mut o);
        o
    });
    state.dirty = true;
    refresh_validation(state);
}

/// Normalizes both orientation axes in place. A zero axis cannot be
/// normalized and is stored as-is (`Orientation::rotation` reports it).
/// Normalizing each axis independently is semantically equivalent to storing
/// raw values: `rotation()` normalizes anyway and its Gram-Schmidt step is
/// scale-invariant.
fn normalize_axes(orientation: &mut Orientation) {
    if let Some(unit) = normalize(orientation.axis1) {
        orientation.axis1 = unit;
    }
    if let Some(unit) = normalize(orientation.axis2) {
        orientation.axis2 = unit;
    }
}

/// Removes a `[[material]]` entry by index (delegates to the tree panel's
/// `remove_item`, which fixes up `tree_selection`); stale indices are a
/// no-op.
pub fn remove_material(state: &mut AppState, index: usize) {
    tree_remove_item(state, &TreeItem::Material(index));
    refresh_validation(state);
}

/// Re-runs [`Case::validate`] against the state's library/case/mesh context
/// and stores the report in [`AppState::validation`] (the live-validation
/// hook of this panel; the M4-24 `validate_now` additionally logs and probes
/// tools, which a per-keystroke hook must not do).
pub fn refresh_validation(state: &mut AppState) {
    state.validation = Some(crate::panels::validation::run_validation(state));
}

/// The diagnostics of a validation report that belong to `[[material]]`
/// entry `index` (`material[i]` or `material[i].…` paths) — shown inline
/// under the edited entry.
#[must_use]
pub fn entry_diagnostics(report: &ValidationReport, index: usize) -> Vec<&Diagnostic> {
    common::entry_diagnostics(report, "material", index)
}

/// The diagnostics of the whole materials section (paths starting with
/// `material` that carry no entry index, e.g. the bare `material` path of
/// "a structural analysis needs at least one [[material]]") — shown in the
/// list view.
#[must_use]
pub fn section_diagnostics(report: &ValidationReport) -> Vec<&Diagnostic> {
    common::section_diagnostics(report, "material")
}

// ---------------------------------------------------------------------------
// egui rendering
// ---------------------------------------------------------------------------

/// Renders the Materials panel: the entry editor when the model tree selects
/// a `[[material]]` row, the assignment list otherwise.
pub fn show(ui: &mut Ui, state: &mut AppState) {
    ui.heading("Materials");
    ui.add_space(4.0);

    let selected = match state.tree_selection {
        TreeItem::Material(index) if index < state.case.materials.len() => Some(index),
        _ => None,
    };

    let edited = match selected {
        Some(index) => entry_editor(ui, state, index),
        None => list_view(ui, state),
    };

    // Direct (non-helper) edits flag themselves; helpers refresh the
    // validation report themselves, so only direct edits need the final
    // hook here.
    if edited {
        refresh_validation(state);
    }
}

/// The `[[material]]` list: add-from-library menu, one selectable row per
/// entry (name, group chips, inline badge) with a delete button, and the
/// section-level diagnostics. Returns whether a direct edit happened.
fn list_view(ui: &mut Ui, state: &mut AppState) -> bool {
    let mut edited = false;
    let library_names = library_names(state);
    let section: Vec<(Severity, String)> =
        state.validation.as_ref().map_or_else(Vec::new, |report| {
            section_diagnostics(report)
                .iter()
                .map(|d| (d.severity, d.message.clone()))
                .collect()
        });

    ui.menu_button("＋ add from library", |ui| {
        if library_names.is_empty() {
            ui.label("The material library is empty.");
        }
        for name in &library_names {
            if ui.button(name).clicked() {
                add_material_from_library(state, name);
                // The M4-10 tree helper does not refresh the validation
                // report; the panel's per-frame hook does it instead.
                edited = true;
                ui.close();
            }
        }
    })
    .response
    .on_hover_text(
        "Append a [[material]] entry referencing a library material \
         (built-in + user file).",
    );

    let count = state.case.materials.len();
    for index in 0..count {
        if state.case.materials.get(index).is_none() {
            continue; // a removal shifted the list under the loop
        }
        let selected = state.tree_selection == TreeItem::Material(index);
        ui.horizontal_wrapped(|ui| {
            let Some(assignment) = state.case.materials.get(index) else {
                return;
            };
            if ui
                .selectable_label(selected, &assignment.name)
                .on_hover_text("Click to edit this material assignment.")
                .clicked()
            {
                state.tree_selection = TreeItem::Material(index);
            }
            if assignment.groups.is_empty() {
                ui.label(egui::RichText::new("[all volumes]").weak());
            } else {
                for group in &assignment.groups {
                    ui.label(egui::RichText::new(format!("[{group}]")).weak());
                }
            }
            if assignment.properties.model.is_some() {
                ui.label(egui::RichText::new("inline").weak().small());
            }
            if ui
                .small_button("✕")
                .on_hover_text("Delete this assignment (no undo in v1).")
                .clicked()
            {
                remove_material(state, index);
            }
        });
    }
    if count == 0 {
        ui.label(
            egui::RichText::new("No materials yet — add one from the library.")
                .weak()
                .small(),
        );
    }

    if !section.is_empty() {
        ui.add_space(4.0);
        for (severity, message) in &section {
            diagnostic_line(ui, *severity, message);
        }
    }

    edited
}

/// The editor of one `[[material]]` entry: name, inline/library toggle,
/// group chips, inline numeric fields, orientation. Returns whether a
/// *direct* edit happened (helpers refresh the validation report
/// themselves).
fn entry_editor(ui: &mut Ui, state: &mut AppState, index: usize) -> bool {
    let mut edited = false;

    // Snapshots taken through immutable borrows before any mutation below.
    let group_names: Vec<String> = state.case.groups.keys().cloned().collect();
    let diagnostics: Vec<(Severity, String)> =
        state.validation.as_ref().map_or_else(Vec::new, |report| {
            entry_diagnostics(report, index)
                .iter()
                .map(|d| (d.severity, d.message.clone()))
                .collect()
        });
    let orientation_error: Option<String> = state.case.materials[index]
        .orientation
        .as_ref()
        .and_then(|o| o.rotation().err().map(|err| err.to_string()));

    ui.add_space(4.0);
    ui.horizontal(|ui| {
        if ui
            .button("← all materials")
            .on_hover_text("Back to the materials list.")
            .clicked()
        {
            state.tree_selection = TreeItem::None;
        }
        ui.strong(format!("material #{index}"));
    });

    // --- name (direct edit on the case struct) ---
    ui.horizontal(|ui| {
        ui.label("Name").on_hover_text(
            "Material name. For a library reference this must match a \
             library material (built-in or user file); for an inline \
             definition it is the definition's name.",
        );
        if ui
            .text_edit_singleline(&mut state.case.materials[index].name)
            .changed()
        {
            state.dirty = true;
            edited = true;
        }
    });

    // --- inline / library toggle ---
    let inline = state.case.materials[index].properties.model.is_some();
    ui.horizontal(|ui| {
        ui.label("Definition");
        if ui
            .button(if inline {
                "↩ use library"
            } else {
                "✎ edit inline"
            })
            .on_hover_text(if inline {
                "Drop the inline properties and reference the library material \
                 of this name instead (the inline fields are reset)."
            } else {
                "Turn this into a full inline definition, prefilled from the \
                 library material of the same name when it resolves."
            })
            .clicked()
        {
            if inline {
                clear_inline(state, index);
            } else {
                set_inline_from_library(state, index);
            }
        }
        ui.label(if inline {
            "inline"
        } else {
            "library reference"
        });
        if !inline && let Some(source) = library_source(state, &state.case.materials[index].name) {
            ui.label(egui::RichText::new(source_label(source)).weak());
        }
    });

    // --- groups multi-select (volume groups highlighted; others selectable
    //     but flagged) ---
    ui.add_space(4.0);
    ui.strong("Groups");
    ui.label(
        egui::RichText::new("Volumes this material is assigned to; empty = all volumes.")
            .weak()
            .small(),
    );
    ui.horizontal_wrapped(|ui| {
        for name in &group_names {
            let assigned = state.case.materials[index]
                .groups
                .iter()
                .any(|g| g == name);
            let volume = is_volume_group(state, name);
            let text = if volume {
                name.clone()
            } else {
                format!("⚠ {name}")
            };
            let tooltip = if volume {
                format!("Toggle the assignment of group '{name}'.")
            } else {
                format!("'{name}' selects no volumes — case validation will flag it as a material group.")
            };
            if ui
                .selectable_label(assigned, text)
                .on_hover_text(tooltip)
                .clicked()
            {
                toggle_material_group(state, index, name);
            }
        }
        if group_names.is_empty() {
            ui.label(
                egui::RichText::new(
                    "No groups defined in the case — the material covers all volumes.",
                )
                .weak()
                .small(),
            );
        }
    });

    // --- inline numeric fields ---
    if inline {
        ui.add_space(4.0);
        ui.strong("Properties (inline)");
        egui::Grid::new(format!("fema_material_props_{index}"))
            .num_columns(2)
            .spacing([8.0, 4.0])
            .show(ui, |ui| {
                ui.label("ρ").on_hover_text("Density [kg/m³]");
                edited |= optional_drag(
                    ui,
                    &mut state.case.materials[index].properties.density,
                    DEFAULT_DENSITY,
                    SPEED_DENSITY,
                    "kg/m³",
                );
                ui.end_row();

                match state.case.materials[index].properties.model {
                    Some(ElasticModel::Isotropic) => {
                        ui.label("E").on_hover_text("Young's modulus [Pa]");
                        edited |= optional_drag(
                            ui,
                            &mut state.case.materials[index].properties.youngs_modulus,
                            INLINE_DEFAULT_YOUNGS_MODULUS,
                            SPEED_MODULUS,
                            "Pa",
                        );
                        ui.end_row();
                        ui.label("ν").on_hover_text("Poisson's ratio, −1 < ν < 0.5");
                        edited |= optional_drag(
                            ui,
                            &mut state.case.materials[index].properties.poisson_ratio,
                            INLINE_DEFAULT_POISSON,
                            SPEED_POISSON,
                            "",
                        );
                        ui.end_row();
                    }
                    Some(ElasticModel::Orthotropic) => {
                        ui.label("E₁")
                            .on_hover_text("Young's modulus along local axis 1 [Pa]");
                        edited |= optional_drag(
                            ui,
                            &mut state.case.materials[index].properties.e1,
                            INLINE_DEFAULT_YOUNGS_MODULUS,
                            SPEED_MODULUS,
                            "Pa",
                        );
                        ui.end_row();
                        ui.label("E₂")
                            .on_hover_text("Young's modulus along local axis 2 [Pa]");
                        edited |= optional_drag(
                            ui,
                            &mut state.case.materials[index].properties.e2,
                            INLINE_DEFAULT_YOUNGS_MODULUS,
                            SPEED_MODULUS,
                            "Pa",
                        );
                        ui.end_row();
                        ui.label("E₃")
                            .on_hover_text("Young's modulus along local axis 3 [Pa]");
                        edited |= optional_drag(
                            ui,
                            &mut state.case.materials[index].properties.e3,
                            INLINE_DEFAULT_YOUNGS_MODULUS,
                            SPEED_MODULUS,
                            "Pa",
                        );
                        ui.end_row();
                        ui.label("G₁₂")
                            .on_hover_text("Shear modulus in the 1–2 plane [Pa]");
                        edited |= optional_drag(
                            ui,
                            &mut state.case.materials[index].properties.g12,
                            INLINE_DEFAULT_YOUNGS_MODULUS,
                            SPEED_MODULUS,
                            "Pa",
                        );
                        ui.end_row();
                        ui.label("G₂₃")
                            .on_hover_text("Shear modulus in the 2–3 plane [Pa]");
                        edited |= optional_drag(
                            ui,
                            &mut state.case.materials[index].properties.g23,
                            INLINE_DEFAULT_YOUNGS_MODULUS,
                            SPEED_MODULUS,
                            "Pa",
                        );
                        ui.end_row();
                        ui.label("G₁₃")
                            .on_hover_text("Shear modulus in the 1–3 plane [Pa]");
                        edited |= optional_drag(
                            ui,
                            &mut state.case.materials[index].properties.g13,
                            INLINE_DEFAULT_YOUNGS_MODULUS,
                            SPEED_MODULUS,
                            "Pa",
                        );
                        ui.end_row();
                        ui.label("ν₁₂")
                            .on_hover_text("Poisson's ratio ν12 (orthotropic)");
                        edited |= optional_drag(
                            ui,
                            &mut state.case.materials[index].properties.nu12,
                            INLINE_DEFAULT_POISSON,
                            SPEED_POISSON,
                            "",
                        );
                        ui.end_row();
                        ui.label("ν₂₃")
                            .on_hover_text("Poisson's ratio ν23 (orthotropic)");
                        edited |= optional_drag(
                            ui,
                            &mut state.case.materials[index].properties.nu23,
                            INLINE_DEFAULT_POISSON,
                            SPEED_POISSON,
                            "",
                        );
                        ui.end_row();
                        ui.label("ν₁₃")
                            .on_hover_text("Poisson's ratio ν13 (orthotropic)");
                        edited |= optional_drag(
                            ui,
                            &mut state.case.materials[index].properties.nu13,
                            INLINE_DEFAULT_POISSON,
                            SPEED_POISSON,
                            "",
                        );
                        ui.end_row();
                    }
                    None => {}
                }

                ui.label("σ_y").on_hover_text("Yield strength [Pa]");
                edited |= optional_drag(
                    ui,
                    &mut state.case.materials[index].properties.yield_strength,
                    DEFAULT_YIELD_STRENGTH,
                    SPEED_STRENGTH,
                    "Pa",
                );
                ui.end_row();
                ui.label("σ_u").on_hover_text("Ultimate strength [Pa]");
                edited |= optional_drag(
                    ui,
                    &mut state.case.materials[index].properties.ultimate_strength,
                    DEFAULT_ULTIMATE_STRENGTH,
                    SPEED_STRENGTH,
                    "Pa",
                );
                ui.end_row();
                ui.label("k").on_hover_text(
                    "Thermal conductivity [W/(m·K)] — scalar, or [k1, k2, k3] \
                     in the material axes.",
                );
                edited |= conductivity_editor(ui, state, index);
                ui.end_row();
                ui.label("cₚ").on_hover_text("Specific heat [J/(kg·K)]");
                edited |= optional_drag(
                    ui,
                    &mut state.case.materials[index].properties.specific_heat,
                    DEFAULT_SPECIFIC_HEAT,
                    SPEED_SPECIFIC_HEAT,
                    "J/(kg·K)",
                );
                ui.end_row();
                ui.label("ε").on_hover_text("Emissivity, in [0, 1]");
                edited |= optional_drag(
                    ui,
                    &mut state.case.materials[index].properties.emissivity,
                    DEFAULT_EMISSIVITY,
                    SPEED_EMISSIVITY,
                    "",
                );
                ui.end_row();
            });
    }

    // --- orientation (global axes = none; local axes = axis1, axis2) ---
    ui.add_space(4.0);
    ui.strong("Orientation");
    ui.label(
        egui::RichText::new(
            "Local material coordinate system (mainly for orthotropic \
             materials); absent = local axes are the global axes.",
        )
        .weak()
        .small(),
    );
    if state.case.materials[index].orientation.is_none() {
        if ui
            .button("＋ orientation")
            .on_hover_text(
                "Add a local material coordinate system, given by two base \
                 vectors (axis1 = local e1, axis2 ≈ local e2). Defaults to \
                 the global axes.",
            )
            .clicked()
        {
            set_orientation(state, index, Some(DEFAULT_ORIENTATION));
        }
    } else {
        if ui
            .button("✕ global axes")
            .on_hover_text("Remove the orientation (local axes = global axes).")
            .clicked()
        {
            set_orientation(state, index, None);
        }
        egui::Grid::new(format!("fema_material_orientation_{index}"))
            .num_columns(2)
            .spacing([8.0, 4.0])
            .show(ui, |ui| {
                let mut axes_changed = false;
                if let Some(orient) = state.case.materials[index].orientation.as_mut() {
                    ui.label("axis1 (local e1)").on_hover_text(
                        "First local axis in global coordinates; normalized on \
                         edit. Need not be perpendicular to axis2 (Gram-Schmidt).",
                    );
                    axes_changed |= drag_vec3(ui, &mut orient.axis1, SPEED_AXIS, "");
                    ui.end_row();
                    ui.label("axis2 (local e2)").on_hover_text(
                        "Second local axis in global coordinates; normalized on \
                         edit and made orthogonal to axis1 by `rotation()`.",
                    );
                    axes_changed |= drag_vec3(ui, &mut orient.axis2, SPEED_AXIS, "");
                    ui.end_row();
                }
                if axes_changed {
                    if let Some(orient) = state.case.materials[index].orientation.as_mut() {
                        normalize_axes(orient);
                    }
                    state.dirty = true;
                    edited = true;
                }
            });
    }
    if let Some(err) = orientation_error {
        ui.colored_label(egui::Color32::YELLOW, format!("⚠ {err}"));
    }

    // --- inline validation lines (live, from `Case::validate`) ---
    if !diagnostics.is_empty() {
        ui.add_space(4.0);
        for (severity, message) in &diagnostics {
            diagnostic_line(ui, *severity, message);
        }
    }

    ui.add_space(4.0);
    if ui
        .button("✕ delete material")
        .on_hover_text("Remove this [[material]] assignment (no undo in v1).")
        .clicked()
    {
        remove_material(state, index);
    }

    edited
}

/// Human-readable label of a [`MaterialSource`].
#[must_use]
fn source_label(source: MaterialSource) -> &'static str {
    match source {
        MaterialSource::BuiltIn => "built-in",
        MaterialSource::User => "user file",
        MaterialSource::Inline => "inline",
    }
}

/// Edits one `Option<f64>` property in place using the shared optional
/// numeric widget with materials-specific tooltip wording.
fn optional_drag(
    ui: &mut Ui,
    value: &mut Option<f64>,
    default: f64,
    speed: f64,
    unit: &str,
) -> bool {
    common::optional_drag(
        ui,
        value,
        default,
        speed,
        unit,
        "Clear this property (required ones are named by validation).",
        "property",
    )
}

/// Edits the thermal conductivity in place, in whatever form it currently
/// has (scalar or orthotropic triple), with buttons to switch forms. Edits
/// the case struct directly.
fn conductivity_editor(ui: &mut Ui, state: &mut AppState, index: usize) -> bool {
    let mut edited = false;

    // Phase 1: edit the existing value (short mutable borrow).
    {
        let Some(assignment) = state.case.materials.get_mut(index) else {
            return false;
        };
        match &mut assignment.properties.conductivity {
            Some(Conductivity::Isotropic(k)) => {
                edited |= drag(ui, k, SPEED_CONDUCTIVITY, "W/(m·K)");
            }
            Some(Conductivity::Orthotropic(k)) => {
                edited |= drag_vec3(ui, k, SPEED_CONDUCTIVITY, "W/(m·K)");
            }
            None => {}
        }
    }

    // Phase 2: form switch / add (fresh mutable borrow per branch).
    match state.case.materials[index].properties.conductivity {
        Some(Conductivity::Isotropic(_)) => {
            if ui
                .small_button("→ k₁,k₂,k₃")
                .on_hover_text(
                    "Switch to orthotropic conductivity (the scalar value is \
                     copied to all three material axes).",
                )
                .clicked()
                && let Some(Conductivity::Isotropic(k)) =
                    state.case.materials[index].properties.conductivity
            {
                state.case.materials[index].properties.conductivity =
                    Some(Conductivity::Orthotropic([k, k, k]));
                state.dirty = true;
                edited = true;
            }
        }
        Some(Conductivity::Orthotropic(_)) => {
            if ui
                .small_button("→ k")
                .on_hover_text("Switch to isotropic conductivity (keeps k₁).")
                .clicked()
                && let Some(Conductivity::Orthotropic(k)) =
                    state.case.materials[index].properties.conductivity
            {
                state.case.materials[index].properties.conductivity =
                    Some(Conductivity::Isotropic(k[0]));
                state.dirty = true;
                edited = true;
            }
        }
        None => {
            if ui
                .button("＋ k")
                .on_hover_text("Set an isotropic thermal conductivity [W/(m·K)].")
                .clicked()
            {
                state.case.materials[index].properties.conductivity =
                    Some(Conductivity::Isotropic(DEFAULT_CONDUCTIVITY));
                state.dirty = true;
                edited = true;
            }
        }
    }

    edited
}

// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use approx::assert_relative_eq;

    use fema_core::case::{MaterialAssignment, Severity};
    use fema_core::groups::GroupDef;
    use fema_core::material::{ElasticModel, MaterialRecord, Orientation};

    use super::*;
    use crate::state::blank_case;

    /// A fixture state with a volume group, a face group and one library
    /// material assignment.
    fn fixture_state() -> AppState {
        // Hermetic: built-in library, no user `~/.config/fema` reads.
        let mut state = AppState::for_tests();
        state.case = blank_case();
        state.case.groups.insert(
            "body".to_owned(),
            GroupDef {
                volumes: vec![1],
                ..GroupDef::default()
            },
        );
        state.case.groups.insert(
            "skin".to_owned(),
            GroupDef {
                faces: vec![1],
                ..GroupDef::default()
            },
        );
        state.case.materials.push(MaterialAssignment {
            name: "Steel".to_owned(),
            groups: Vec::new(),
            orientation: None,
            properties: MaterialRecord::default(),
        });
        state.dirty = false;
        state
    }

    #[test]
    fn add_edit_remove_material_round_trips() {
        let mut state = fixture_state();
        assert!(!state.case.materials.is_empty(), "fixture assignment");

        // Edit groups: duplicates removed, order kept.
        set_material_groups(
            &mut state,
            0,
            vec!["skin".to_owned(), "body".to_owned(), "skin".to_owned()],
        );
        assert_eq!(
            state.case.materials[0].groups,
            vec!["skin".to_owned(), "body".to_owned()]
        );
        assert!(state.dirty, "every mutation sets the dirty flag");

        // Rename.
        set_material_name(&mut state, 0, "MySteel");
        assert_eq!(state.case.materials[0].name, "MySteel");

        // Toggle groups back off.
        toggle_material_group(&mut state, 0, "skin");
        assert_eq!(state.case.materials[0].groups, vec!["body".to_owned()]);
        toggle_material_group(&mut state, 0, "body");
        assert!(state.case.materials[0].groups.is_empty());

        // Inline isotropic: the model key appears, iso fields are set.
        set_inline_isotropic(&mut state, 0, 210.0e9, 0.3);
        assert_eq!(
            state.case.materials[0].properties.model,
            Some(ElasticModel::Isotropic)
        );
        assert_eq!(
            state.case.materials[0].properties.youngs_modulus,
            Some(210.0e9)
        );
        assert_eq!(state.case.materials[0].properties.poisson_ratio, Some(0.3));

        // Switching to orthotropic sets all nine moduli and clears the
        // isotropic keys (no dead data in the serialized case).
        set_inline_orthotropic(
            &mut state, 0, 150e9, 10e9, 10e9, 5e9, 3e9, 5e9, 0.3, 0.3, 0.3,
        );
        assert_eq!(
            state.case.materials[0].properties.model,
            Some(ElasticModel::Orthotropic)
        );
        assert_eq!(state.case.materials[0].properties.e1, Some(150e9));
        assert_eq!(state.case.materials[0].properties.nu13, Some(0.3));
        assert_eq!(
            state.case.materials[0].properties.youngs_modulus, None,
            "stale isotropic keys are cleared on the model switch"
        );
        assert_eq!(state.case.materials[0].properties.poisson_ratio, None);

        // Back to a pure library reference: the inline record is reset.
        clear_inline(&mut state, 0);
        assert_eq!(
            state.case.materials[0].properties,
            MaterialRecord::default()
        );

        // Remove: the entry is gone and the selection is cleared (the tree
        // helper's fix-up).
        state.tree_selection = TreeItem::Material(0);
        state.dirty = false;
        remove_material(&mut state, 0);
        assert!(state.case.materials.is_empty());
        assert!(state.dirty);
        assert_eq!(state.tree_selection, TreeItem::None);
    }

    #[test]
    fn inline_toggle_prefills_from_the_library() {
        let mut state = fixture_state();
        state.case.materials[0].name = "Al6061-T6".to_owned();

        set_inline_from_library(&mut state, 0);
        // The built-in Al6061-T6 of contracts §4.1.
        assert_eq!(
            state.case.materials[0].properties.model,
            Some(ElasticModel::Isotropic)
        );
        assert_eq!(
            state.case.materials[0].properties.youngs_modulus,
            Some(68.9e9)
        );
        assert_eq!(state.case.materials[0].properties.poisson_ratio, Some(0.33));
        assert_eq!(state.case.materials[0].properties.density, Some(2700.0));

        // An unknown name falls back to the documented isotropic defaults.
        state.case.materials[0].name = "Unobtanium".to_owned();
        set_inline_from_library(&mut state, 0);
        assert_eq!(
            state.case.materials[0].properties.youngs_modulus,
            Some(INLINE_DEFAULT_YOUNGS_MODULUS)
        );
        assert_eq!(
            state.case.materials[0].properties.poisson_ratio,
            Some(INLINE_DEFAULT_POISSON)
        );
    }

    #[test]
    fn orientation_is_normalized_and_round_trips() {
        let mut state = fixture_state();
        state.dirty = false;

        set_orientation(
            &mut state,
            0,
            Some(Orientation {
                axis1: [0.0, 3.0, 0.0],
                axis2: [2.0, 1.0, 0.0],
            }),
        );
        let stored = state.case.materials[0].orientation.expect("stored");
        assert_relative_eq!(stored.axis1[1], 1.0, epsilon = 1e-12);
        let norm2 = fema_core::math::norm(stored.axis2);
        assert_relative_eq!(norm2, 1.0, epsilon = 1e-12);
        assert!(state.dirty);

        // TOML round-trip preserves the normalized axes exactly.
        let text = state.case.to_toml_string().expect("serialize");
        let parsed = fema_core::case::Case::from_toml_str(&text).expect("parse");
        assert_eq!(parsed.materials[0].orientation, Some(stored));

        // `None` clears the orientation again.
        set_orientation(&mut state, 0, None);
        assert!(state.case.materials[0].orientation.is_none());

        // The stored normalized axes still produce the same rotation as the
        // raw input (normalization is scale-invariant).
        let raw = Orientation {
            axis1: [0.0, 3.0, 0.0],
            axis2: [2.0, 1.0, 0.0],
        };
        set_orientation(&mut state, 0, Some(raw));
        // e1 = (0,1,0); e2 = axis2 − (axis2·e1)e1 = (2,0,0) → (1,0,0).
        let rotated = state.case.materials[0]
            .orientation
            .expect("stored")
            .rotation()
            .expect("non-parallel axes");
        assert_relative_eq!(rotated[0][1], 1.0, epsilon = 1e-12);
        assert_relative_eq!(rotated[1][0], 1.0, epsilon = 1e-12);
        assert_relative_eq!(rotated[1][1], 0.0, epsilon = 1e-12);
    }

    #[test]
    fn library_dropdown_matches_library_names() {
        let state = fixture_state();
        let names = library_names(&state);
        assert_eq!(names, state.library.names());
        assert!(
            !names.is_empty(),
            "the built-in library must have entries for the dropdown"
        );
        assert!(
            names.iter().any(|name| name == "Al6061-T6"),
            "dropdown contains the built-in materials: {names:?}"
        );
        assert_eq!(
            library_source(&state, "Al6061-T6"),
            Some(MaterialSource::BuiltIn)
        );
        assert_eq!(library_source(&state, "Nope"), None);
    }

    #[test]
    fn missing_e_inline_surfaces_a_material_diagnostic() {
        let mut state = fixture_state();
        // An inline isotropic definition without a Young's modulus — an
        // invalid intermediate state the user can produce by clearing E.
        state.case.materials[0].properties.model = Some(ElasticModel::Isotropic);
        state.case.materials[0].properties.poisson_ratio = Some(0.3);

        refresh_validation(&mut state);
        let report = state.validation.as_ref().expect("report stored");
        let entry = entry_diagnostics(report, 0);
        assert!(
            !entry.is_empty(),
            "the missing-E error must surface for entry 0:\n{report}"
        );
        let diagnostic = entry[0];
        assert_eq!(diagnostic.severity, Severity::Error);
        assert_eq!(diagnostic.path, "material[0]");
        assert!(
            diagnostic.message.contains("youngs_modulus"),
            "the message must name the missing property: {}",
            diagnostic.message
        );

        // The list view's section diagnostics do not include indexed paths.
        assert!(
            section_diagnostics(report)
                .iter()
                .all(|d| common::entry_index(&d.path, "material").is_none())
        );

        // Fixing the entry clears the diagnostic again.
        set_inline_isotropic(&mut state, 0, 210.0e9, 0.3);
        let report = state.validation.as_ref().expect("report stored");
        assert!(
            entry_diagnostics(report, 0).is_empty(),
            "no material[i] diagnostics after E is set:\n{report}"
        );
    }

    #[test]
    fn non_volume_group_is_flagged_by_live_validation() {
        let mut state = fixture_state();
        // `skin` is a face group — materials need volume groups.
        set_material_groups(&mut state, 0, vec!["skin".to_owned()]);

        let report = state.validation.as_ref().expect("report stored");
        assert!(
            report.diagnostics.iter().any(|d| {
                d.path == "material[0].groups[0]" && d.message.contains("must be a volume group")
            }),
            "diagnostics:\n{report}"
        );

        // `body` is a volume group: no flag. The implicit `all` is always a
        // volume group (decision D17).
        assert!(is_volume_group(&state, "body"));
        assert!(!is_volume_group(&state, "skin"));
        assert!(is_volume_group(&state, "all"));
        set_material_groups(&mut state, 0, vec!["body".to_owned()]);
        let report = state.validation.as_ref().expect("report stored");
        assert!(
            report
                .diagnostics
                .iter()
                .all(|d| d.path != "material[0].groups[0]"),
            "diagnostics:\n{report}"
        );
    }

    #[test]
    fn helpers_are_no_ops_on_stale_indices() {
        let mut state = fixture_state();
        state.dirty = false;
        let before = state.case.clone();

        set_material_name(&mut state, 9, "Nope");
        set_material_groups(&mut state, 9, vec!["body".to_owned()]);
        toggle_material_group(&mut state, 9, "body");
        clear_inline(&mut state, 9);
        set_inline_from_library(&mut state, 9);
        set_inline_isotropic(&mut state, 9, 1.0, 0.3);
        set_inline_orthotropic(&mut state, 9, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 0.3, 0.3, 0.3);
        set_orientation(&mut state, 9, Some(DEFAULT_ORIENTATION));
        remove_material(&mut state, 9);

        assert_eq!(state.case, before, "stale indices must not mutate");
        assert!(!state.dirty, "no mutation, no dirty flag");
    }

    #[test]
    fn row_label_summarizes_name_groups_and_kind() {
        let mut state = fixture_state();
        assert_eq!(
            row_label(&state, 0),
            "Steel — all volumes (library)".to_owned()
        );
        set_material_groups(&mut state, 0, vec!["body".to_owned(), "body".to_owned()]);
        set_inline_isotropic(&mut state, 0, 210.0e9, 0.3);
        assert_eq!(
            row_label(&state, 0),
            "Steel — body (inline)".to_owned(),
            "duplicates are dropped by set_material_groups"
        );
        assert_eq!(row_label(&state, 9), "<missing>".to_owned());
    }

    #[test]
    fn entry_and_section_diagnostics_map_paths() {
        // The parse helper must handle indexed and bare paths.
        assert_eq!(
            common::entry_index("material[2].groups[0]", "material"),
            Some(2)
        );
        assert_eq!(common::entry_index("material[0]", "material"), Some(0));
        assert_eq!(common::entry_index("material", "material"), None);
        assert_eq!(common::entry_index("bc[0]", "material"), None);
        assert_eq!(common::entry_index("material[nope]", "material"), None);
    }

    /// Regression: a fresh inline entry via the tree helper stays a library
    /// reference (no `model`), per contracts §4.3.
    #[test]
    fn tree_add_material_from_library_stays_a_reference() {
        let mut state = fixture_state();
        let index = add_material_from_library(&mut state, "Al6061-T6");
        assert_eq!(index, 1);
        assert!(state.case.materials[index].properties.model.is_none());
        assert!(state.case.materials[index].groups.is_empty(), "empty = all");
        assert_eq!(state.tree_selection, TreeItem::Material(index));
    }
}
