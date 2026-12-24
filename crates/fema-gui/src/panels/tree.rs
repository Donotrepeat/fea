//! Model tree panel — task M4-10.
//!
//! The tree lists the case document as `egui` `CollapsingHeader` sections:
//! geometry, groups, materials, boundary conditions, loads, mesh, analysis
//! and results (contracts §16 `TreeItem`). Every entry row and section header
//! is selectable; clicking sets [`AppState::tree_selection`], which the
//! property panels (M4-11..M4-15) read to decide which editor to show.
//!
//! Add (`+`) and delete (`✕`) buttons mutate [`AppState::case`] directly;
//! every mutation sets [`AppState::dirty`], bumps
//! [`AppState::scene_version`] where it drives scene highlighting, and
//! refreshes the live validation report (M4-24) so dangling references
//! surface immediately.
//!
//! No undo in v1: deletions are immediate and can only be reverted by closing
//! the document without saving.
//!
//! Documented limitations:
//! - The **Delete key** deletes the selected tree item whenever the tree
//!   panel is visible, egui itself does not want the keyboard (no text field
//!   has focus) and the item is deletable — not only when the tree "has
//!   focus" (egui has no per-panel focus concept).
//! - The tree stays **dumb**: no edit validation happens here, but every
//!   mutation refreshes the case validation report (M4-24) so invalid
//!   mutations (e.g. deleting a group still referenced by a BC) are flagged
//!   live by the Validation panel, not only before save.
//! - Groups are added **from the viewport face selection** (M4-05); the
//!   button is disabled with a tooltip while `state.selection.faces` is
//!   empty. The full groups editor (rename, add-from-selection form, volume
//!   groups) is the property panel host in [`crate::panels::properties`],
//!   opened by selecting a group row or the Groups section header (the
//!   header selects [`TreeItem::None`], which defaults to the Groups panel).

use egui::Ui;

use fema_core::case::{BcSpec, LoadSpec, MaterialAssignment};
use fema_core::groups::GroupDef;
use fema_core::ids::EntityTag;
use fema_core::material::MaterialRecord;

use crate::panels::materials::refresh_validation;
use crate::state::{AppState, TreeItem};

// ---------------------------------------------------------------------------
// Pure helpers (no egui; covered by unit tests)
// ---------------------------------------------------------------------------

/// Counts shown next to the tree section headers.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct SectionCounts {
    /// Number of named groups in the case.
    pub groups: usize,
    /// Number of `[[material]]` assignments in the case.
    pub materials: usize,
    /// Number of `[[bc]]` entries in the case.
    pub bcs: usize,
    /// Number of `[[load]]` entries in the case.
    pub loads: usize,
}

/// Counts the per-section entries of the case document.
#[must_use]
pub fn section_counts(state: &AppState) -> SectionCounts {
    SectionCounts {
        groups: state.case.groups.len(),
        materials: state.case.materials.len(),
        bcs: state.case.bcs.len(),
        loads: state.case.loads.len(),
    }
}

/// All selectable items in tree display order: geometry, groups, materials,
/// BCs, loads, mesh, analysis, results.
#[must_use]
pub fn tree_items(state: &AppState) -> Vec<TreeItem> {
    let mut items = vec![TreeItem::Geometry];
    items.extend(
        state
            .case
            .groups
            .keys()
            .map(|name| TreeItem::Group(name.clone())),
    );
    items.extend((0..state.case.materials.len()).map(TreeItem::Material));
    items.extend((0..state.case.bcs.len()).map(TreeItem::Bc));
    items.extend((0..state.case.loads.len()).map(TreeItem::Load));
    items.extend([TreeItem::Mesh, TreeItem::Analysis, TreeItem::Results]);
    items
}

/// The row label of a tree item, or `None` when the item does not exist in
/// the current case (e.g. a stale index).
#[must_use]
pub fn item_label(state: &AppState, item: &TreeItem) -> Option<String> {
    match item {
        TreeItem::None => None,
        TreeItem::Geometry => Some(state.case.geometry.file.display().to_string()),
        TreeItem::Group(name) => {
            let def = state.case.groups.get(name)?;
            Some(format!("{name} ({})", group_summary(def)))
        }
        TreeItem::Material(index) => state
            .case
            .materials
            .get(*index)
            .map(|assignment| assignment.name.clone()),
        TreeItem::Bc(index) => state.case.bcs.get(*index).map(bc_label),
        TreeItem::Load(index) => state.case.loads.get(*index).map(load_label),
        TreeItem::Mesh => Some(mesh_label(state)),
        TreeItem::Analysis => Some(state.case.case.analysis.as_str().to_owned()),
        TreeItem::Results => Some(if state.results.is_some() {
            "results loaded".to_owned()
        } else {
            "no results loaded".to_owned()
        }),
    }
}

/// `true` when a new group can be created from the current viewport
/// selection (the pure part of the disabled-button decision).
#[must_use]
pub fn group_add_enabled(state: &AppState) -> bool {
    !state.selection.faces.is_empty()
}

/// Creates a new named group from the faces currently selected in the
/// viewport. `None` (no mutation) when the selection is empty; otherwise the
/// case gains a group with those face tags, `dirty` is set, `scene_version`
/// is bumped and the new group becomes the tree selection.
#[must_use]
pub fn add_group_from_selection(state: &mut AppState) -> Option<String> {
    let faces: Vec<EntityTag> = state.selection.faces.iter().copied().collect();
    if faces.is_empty() {
        return None;
    }
    let name = unique_group_name(state, "group");
    state.case.groups.insert(
        name.clone(),
        GroupDef {
            faces,
            ..GroupDef::default()
        },
    );
    state.dirty = true;
    state.touch_scene();
    state.tree_selection = TreeItem::Group(name.clone());
    refresh_validation(state);
    Some(name)
}

/// Appends a `[[material]]` assignment referencing the named material of the
/// library (`properties.model` stays empty, so `Case::validate` resolves the
/// properties from the library — contracts §4.3). The empty `groups` list
/// means "all volumes". Returns the index of the new assignment, which
/// becomes the tree selection.
pub fn add_material_from_library(state: &mut AppState, name: &str) -> usize {
    state.case.materials.push(MaterialAssignment {
        name: name.to_owned(),
        groups: Vec::new(),
        orientation: None,
        properties: MaterialRecord::default(),
    });
    let index = state.case.materials.len() - 1;
    state.dirty = true;
    state.tree_selection = TreeItem::Material(index);
    refresh_validation(state);
    index
}

/// Appends a default-template boundary condition (`Fixed` on the first face
/// group, see [`template_group`]) and returns its index, which becomes the
/// tree selection.
pub fn add_bc(state: &mut AppState) -> usize {
    let group = template_group(state);
    state.case.bcs.push(BcSpec::Fixed { group });
    let index = state.case.bcs.len() - 1;
    state.dirty = true;
    state.tree_selection = TreeItem::Bc(index);
    refresh_validation(state);
    index
}

/// Appends a default-template load (`Force` = zero on the first face group,
/// see [`template_group`]) and returns its index, which becomes the tree
/// selection.
pub fn add_load(state: &mut AppState) -> usize {
    let group = template_group(state);
    state.case.loads.push(LoadSpec::Force {
        group,
        vector: [0.0, 0.0, 0.0],
    });
    let index = state.case.loads.len() - 1;
    state.dirty = true;
    state.tree_selection = TreeItem::Load(index);
    refresh_validation(state);
    index
}

/// Deletes the case entry a tree item points to. Non-deletable items
/// (nothing selected, geometry, mesh, analysis, results) and stale indices
/// leave the case untouched.
///
/// Deleting a group does **not** cascade into BC/load/material references
/// (the tree stays dumb), but the mutation refreshes the live validation
/// report (M4-24) so the dangling references are flagged immediately.
/// `dirty` is set on every actual removal; group removal also bumps
/// `scene_version`. After an indexed removal the selections of following
/// entries shift down (see [`selection_after_removal`]).
pub fn remove_item(state: &mut AppState, item: &TreeItem) {
    let removed = match item {
        TreeItem::None
        | TreeItem::Geometry
        | TreeItem::Mesh
        | TreeItem::Analysis
        | TreeItem::Results => false,
        TreeItem::Group(name) => match state.case.groups.remove(name) {
            Some(_) => {
                state.touch_scene(); // groups drive scene highlighting
                true
            }
            None => false,
        },
        TreeItem::Material(index) => {
            if *index < state.case.materials.len() {
                state.case.materials.remove(*index);
                true
            } else {
                false
            }
        }
        TreeItem::Bc(index) => {
            if *index < state.case.bcs.len() {
                state.case.bcs.remove(*index);
                true
            } else {
                false
            }
        }
        TreeItem::Load(index) => {
            if *index < state.case.loads.len() {
                state.case.loads.remove(*index);
                true
            } else {
                false
            }
        }
    };
    if removed {
        state.dirty = true;
        state.tree_selection = selection_after_removal(&state.tree_selection, item);
        refresh_validation(state);
    }
}

/// Selection fix-up after a removal (pure): a selection equal to the removed
/// item becomes [`TreeItem::None`]; indexed selections after the removed
/// index shift down one so they keep pointing at the same entry.
#[must_use]
fn selection_after_removal(selected: &TreeItem, removed: &TreeItem) -> TreeItem {
    if selected == removed {
        return TreeItem::None;
    }
    match (selected, removed) {
        (TreeItem::Material(index), TreeItem::Material(removed_index)) if index > removed_index => {
            TreeItem::Material(index - 1)
        }
        (TreeItem::Bc(index), TreeItem::Bc(removed_index)) if index > removed_index => {
            TreeItem::Bc(index - 1)
        }
        (TreeItem::Load(index), TreeItem::Load(removed_index)) if index > removed_index => {
            TreeItem::Load(index - 1)
        }
        (selected, _) => selected.clone(),
    }
}

/// The first unused `group1`, `group2`, … name in the case.
#[must_use]
fn unique_group_name(state: &AppState, prefix: &str) -> String {
    for index in 1.. {
        let name = format!("{prefix}{index}");
        if !state.case.groups.contains_key(&name) {
            return name;
        }
    }
    unreachable!("an unused group name always exists")
}

/// The group a new BC/load template references: the first face group (BCs
/// and surface loads act on faces), falling back to the first group of any
/// kind. `TODO` when the case has no groups at all — the template stays
/// minimal and the placeholder is flagged by case validation (M4-24).
#[must_use]
fn template_group(state: &AppState) -> String {
    let mut first_face: Option<&String> = None;
    let mut first_any: Option<&String> = None;
    for (name, def) in &state.case.groups {
        if first_face.is_none() && !def.faces.is_empty() {
            first_face = Some(name);
        }
        if first_any.is_none() {
            first_any = Some(name);
        }
    }
    first_face
        .or(first_any)
        .cloned()
        .unwrap_or_else(|| "TODO".to_owned())
}

/// Short entity summary of a group (face count first, like the tree shows).
#[must_use]
fn group_summary(def: &GroupDef) -> String {
    if !def.faces.is_empty() {
        format!("{} faces", def.faces.len())
    } else if !def.volumes.is_empty() {
        format!("{} volumes", def.volumes.len())
    } else if !def.edges.is_empty() {
        format!("{} edges", def.edges.len())
    } else if !def.vertices.is_empty() {
        format!("{} vertices", def.vertices.len())
    } else {
        "empty".to_owned()
    }
}

/// Label of one `[[bc]]` row: type plus group (`"fixed: bottom"`); group-less
/// BCs show just the type.
#[must_use]
fn bc_label(bc: &BcSpec) -> String {
    match bc.group() {
        Some(group) => format!("{}: {group}", bc.type_name()),
        None => bc.type_name().to_owned(),
    }
}

/// Label of one `[[load]]` row: type plus group (`"force: top"`); group-less
/// loads (gravity) show just the type.
#[must_use]
fn load_label(load: &LoadSpec) -> String {
    match load.group() {
        Some(group) => format!("{}: {group}", load.type_name()),
        None => load.type_name().to_owned(),
    }
}

/// Mesh row label: element statistics or `"not meshed"`.
#[must_use]
fn mesh_label(state: &AppState) -> String {
    match &state.mesh {
        Some(mesh) => format!("{} nodes · {} elements", mesh.n_nodes(), mesh.n_tets()),
        None => "not meshed".to_owned(),
    }
}

// ---------------------------------------------------------------------------
// egui rendering
// ---------------------------------------------------------------------------

/// Renders the model tree (left-hand navigation of the case document).
pub fn show(ui: &mut Ui, state: &mut AppState) {
    handle_delete_key(ui, state);
    ui.set_max_width(ui.available_width());

    ui.heading("Model tree");
    ui.add_space(4.0);

    geometry_section(ui, state);
    groups_section(ui, state);
    materials_section(ui, state);
    bcs_section(ui, state);
    loads_section(ui, state);
    mesh_section(ui, state);
    analysis_section(ui, state);
    results_section(ui, state);
}

/// Deletes the selected tree item when Delete is pressed. Fires whenever the
/// tree panel is visible and egui itself does not want the keyboard (no text
/// field is being edited); see the module docs for the limitation.
fn handle_delete_key(ui: &mut Ui, state: &mut AppState) {
    let delete_pressed = ui.ctx().input(|input| input.key_pressed(egui::Key::Delete));
    let keyboard_free = !ui.ctx().egui_wants_keyboard_input();
    if delete_pressed && keyboard_free {
        let selected = state.tree_selection.clone();
        remove_item(state, &selected);
    }
}

/// Section header text, bold when the section contains the selection.
fn header_text(title: &str, selected: bool) -> egui::RichText {
    let text = egui::RichText::new(title);
    if selected { text.strong() } else { text }
}

/// Whether the selection points anywhere inside a section.
fn selection_in_section(state: &AppState, matches: impl Fn(&TreeItem) -> bool) -> bool {
    matches(&state.tree_selection)
}

/// A single selectable row: a width-filling truncated label plus an optional
/// delete button aligned to the right edge.
///
/// The delete button is allocated first in a right-to-left layout and the
/// label fills the remaining width, so rows can never request more width than
/// the panel provides (a justified row grew the panel every frame).
fn selectable_row(ui: &mut Ui, state: &mut AppState, item: &TreeItem, deletable: bool) {
    let selected = &state.tree_selection == item;
    let label = item_label(state, item).unwrap_or_else(|| "<missing>".to_owned());
    let mut clicked = false;
    let mut remove = false;
    ui.horizontal(|ui| {
        if deletable {
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                let delete = ui.small_button("✕").on_hover_text(
                    "Delete this entry (no undo in v1; validation happens before save)",
                );
                if delete.clicked() {
                    remove = true;
                }
                ui.with_layout(egui::Layout::left_to_right(egui::Align::Center), |ui| {
                    let width = ui.available_width();
                    let response = ui
                        .add_sized(
                            [width, ui.spacing().interact_size.y],
                            egui::Button::selectable(selected, &label).truncate(),
                        )
                        .on_hover_text(&label);
                    if response.clicked() {
                        clicked = true;
                    }
                });
            });
        } else {
            let width = ui.available_width();
            let response = ui
                .add_sized(
                    [width, ui.spacing().interact_size.y],
                    egui::Button::selectable(selected, &label).truncate(),
                )
                .on_hover_text(&label);
            if response.clicked() {
                clicked = true;
            }
        }
    });
    if remove {
        remove_item(state, item);
    } else if clicked {
        if let TreeItem::Group(name) = item {
            // M4-11: selecting a group highlights its faces (documented
            // v1 behaviour: the group's faces replace selection.faces).
            crate::panels::groups::select_group(state, name);
        } else {
            state.tree_selection = item.clone();
        }
        state.show_validation = false;
    }
}

/// The `[geometry]` section: the geometry file.
fn geometry_section(ui: &mut Ui, state: &mut AppState) {
    let selected = state.tree_selection == TreeItem::Geometry;
    let response = egui::CollapsingHeader::new(header_text("Geometry", selected))
        .id_salt("fema_tree_geometry")
        .default_open(true)
        .show(ui, |ui| {
            selectable_row(ui, state, &TreeItem::Geometry, false);
            ui.label(
                egui::RichText::new("Select faces in the viewport to build groups.")
                    .weak()
                    .small(),
            );
        });
    if response.header_response.clicked() {
        state.tree_selection = TreeItem::Geometry;
        state.show_validation = false;
    }
}

/// The `[groups]` section: named groups with entity counts, an add button
/// (disabled without a viewport face selection) and per-row deletes.
fn groups_section(ui: &mut Ui, state: &mut AppState) {
    let counts = section_counts(state);
    let selected = selection_in_section(state, |item| matches!(item, TreeItem::Group(_)));
    let response = egui::CollapsingHeader::new(header_text(
        &format!("Groups ({})", counts.groups),
        selected,
    ))
    .id_salt("fema_tree_groups")
    .default_open(true)
    .show(ui, |ui| {
        add_group_button(ui, state);
        let names: Vec<String> = state.case.groups.keys().cloned().collect();
        if names.is_empty() {
            ui.label(egui::RichText::new("No groups yet.").weak().small());
        }
        for name in names {
            selectable_row(ui, state, &TreeItem::Group(name), true);
        }
    });
    if response.header_response.clicked() {
        // The property host maps TreeItem::None to the Named groups panel, so
        // clicking the Groups header opens the group editor without replacing
        // the viewport selection or forcing a particular group highlight.
        state.tree_selection = TreeItem::None;
        state.show_validation = false;
    }
}

/// The `+ add group` button: enabled only with a viewport face selection.
fn add_group_button(ui: &mut Ui, state: &mut AppState) {
    let enabled = group_add_enabled(state);
    let response = if enabled {
        ui.add_enabled(true, egui::Button::new("＋ add group"))
            .on_hover_text("Create a group from the faces selected in the viewport.")
    } else {
        ui.add_enabled(false, egui::Button::new("＋ add group"))
            .on_disabled_hover_text(
                "Select faces in the viewport first (click a face), then add a group \
             from the selection.",
            )
    };
    if response.clicked() {
        let _ = add_group_from_selection(state); // None when the selection emptied meanwhile
        state.show_validation = false;
    }
}

/// The `[[material]]` section: assignments by name, add-from-library menu
/// and per-row deletes.
fn materials_section(ui: &mut Ui, state: &mut AppState) {
    let counts = section_counts(state);
    let selected = selection_in_section(state, |item| matches!(item, TreeItem::Material(_)));
    egui::CollapsingHeader::new(header_text(
        &format!("Materials ({})", counts.materials),
        selected,
    ))
    .id_salt("fema_tree_materials")
    .default_open(true)
    .show(ui, |ui| {
        let names = state.library.names();
        ui.menu_button("＋ add from library", |ui| {
            if names.is_empty() {
                ui.label("The material library is empty.");
            }
            for name in names {
                if ui.button(&name).clicked() {
                    add_material_from_library(state, &name);
                    state.show_validation = false;
                    ui.close();
                }
            }
        })
        .response
        .on_hover_text("Append a [[material]] entry referencing a library material.");
        for index in 0..state.case.materials.len() {
            selectable_row(ui, state, &TreeItem::Material(index), true);
        }
        if state.case.materials.is_empty() {
            ui.label(egui::RichText::new("No materials yet.").weak().small());
        }
    });
}

/// The `[[bc]]` section: entries as `type: group`, add-template button and
/// per-row deletes.
fn bcs_section(ui: &mut Ui, state: &mut AppState) {
    let counts = section_counts(state);
    let selected = selection_in_section(state, |item| matches!(item, TreeItem::Bc(_)));
    egui::CollapsingHeader::new(header_text(&format!("BCs ({})", counts.bcs), selected))
        .id_salt("fema_tree_bcs")
        .default_open(true)
        .show(ui, |ui| {
            let response = ui.button("＋ add fixed").on_hover_text(
                "Append a `Fixed` boundary condition on the first face group \
                 (edit the details in the property panel).",
            );
            if response.clicked() {
                add_bc(state);
                state.show_validation = false;
            }
            for index in 0..state.case.bcs.len() {
                selectable_row(ui, state, &TreeItem::Bc(index), true);
            }
            if state.case.bcs.is_empty() {
                ui.label(
                    egui::RichText::new("No boundary conditions yet.")
                        .weak()
                        .small(),
                );
            }
        });
}

/// The `[[load]]` section: entries as `type: group`, add-template button and
/// per-row deletes.
fn loads_section(ui: &mut Ui, state: &mut AppState) {
    let counts = section_counts(state);
    let selected = selection_in_section(state, |item| matches!(item, TreeItem::Load(_)));
    egui::CollapsingHeader::new(header_text(&format!("Loads ({})", counts.loads), selected))
        .id_salt("fema_tree_loads")
        .default_open(true)
        .show(ui, |ui| {
            let response = ui.button("＋ add force").on_hover_text(
                "Append a `Force` load (zero, on the first face group; edit the \
                 details in the property panel).",
            );
            if response.clicked() {
                add_load(state);
                state.show_validation = false;
            }
            for index in 0..state.case.loads.len() {
                selectable_row(ui, state, &TreeItem::Load(index), true);
            }
            if state.case.loads.is_empty() {
                ui.label(egui::RichText::new("No loads yet.").weak().small());
            }
        });
}

/// The `[mesh]` section: element statistics or "not meshed".
fn mesh_section(ui: &mut Ui, state: &mut AppState) {
    let selected = state.tree_selection == TreeItem::Mesh;
    let response = egui::CollapsingHeader::new(header_text("Mesh", selected))
        .id_salt("fema_tree_mesh")
        .default_open(true)
        .show(ui, |ui| {
            selectable_row(ui, state, &TreeItem::Mesh, false);
        });
    if response.header_response.clicked() {
        state.tree_selection = TreeItem::Mesh;
        state.show_validation = false;
    }
}

/// The `[case]`/analysis section: the analysis kind.
fn analysis_section(ui: &mut Ui, state: &mut AppState) {
    let selected = state.tree_selection == TreeItem::Analysis;
    let response = egui::CollapsingHeader::new(header_text("Analysis", selected))
        .id_salt("fema_tree_analysis")
        .default_open(true)
        .show(ui, |ui| {
            selectable_row(ui, state, &TreeItem::Analysis, false);
        });
    if response.header_response.clicked() {
        state.tree_selection = TreeItem::Analysis;
        state.show_validation = false;
    }
}

/// The results section: loaded or not, plus the compact results sub-panel
/// (M4-17): load button + step/field selectors.
fn results_section(ui: &mut Ui, state: &mut AppState) {
    let selected = state.tree_selection == TreeItem::Results;
    let response = egui::CollapsingHeader::new(header_text("Results", selected))
        .id_salt("fema_tree_results")
        .default_open(true)
        .show(ui, |ui| {
            selectable_row(ui, state, &TreeItem::Results, false);
            crate::results_view::show_tree_section(ui, state);
        });
    if response.header_response.clicked() {
        state.tree_selection = TreeItem::Results;
        state.show_validation = false;
    }
}

// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use std::collections::BTreeSet;

    use super::*;
    use crate::state::blank_case;

    /// A fixture state with two groups, one material, one BC and one load.
    fn fixture_state() -> AppState {
        let mut state = AppState::for_tests();
        state.case = blank_case();
        state.case.groups.insert(
            "top".to_owned(),
            GroupDef {
                faces: vec![3, 7],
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

    fn faces<const N: usize>(tags: [EntityTag; N]) -> BTreeSet<EntityTag> {
        tags.into_iter().collect()
    }

    #[test]
    fn tree_items_lists_all_sections_in_display_order() {
        let state = fixture_state();
        let items = tree_items(&state);
        assert_eq!(
            items,
            vec![
                TreeItem::Geometry,
                TreeItem::Group("body".to_owned()),
                TreeItem::Group("top".to_owned()),
                TreeItem::Material(0),
                TreeItem::Bc(0),
                TreeItem::Load(0),
                TreeItem::Mesh,
                TreeItem::Analysis,
                TreeItem::Results,
            ]
        );
        // BTreeMap iteration order: `body` sorts before `top`.
        let counts = section_counts(&state);
        assert_eq!(
            counts,
            SectionCounts {
                groups: 2,
                materials: 1,
                bcs: 1,
                loads: 1
            }
        );
    }

    #[test]
    fn item_labels_show_counts_types_and_status() {
        let mut state = fixture_state();
        assert_eq!(
            item_label(&state, &TreeItem::Group("top".to_owned())),
            Some("top (2 faces)".to_owned())
        );
        assert_eq!(
            item_label(&state, &TreeItem::Group("body".to_owned())),
            Some("body (1 volumes)".to_owned())
        );
        assert_eq!(
            item_label(&state, &TreeItem::Material(0)),
            Some("Steel".to_owned())
        );
        assert_eq!(
            item_label(&state, &TreeItem::Bc(0)),
            Some("fixed: top".to_owned())
        );
        assert_eq!(
            item_label(&state, &TreeItem::Load(0)),
            Some("force: top".to_owned())
        );
        assert_eq!(
            item_label(&state, &TreeItem::Mesh),
            Some("not meshed".to_owned())
        );
        assert_eq!(
            item_label(&state, &TreeItem::Analysis),
            Some("structural.static".to_owned())
        );
        assert_eq!(
            item_label(&state, &TreeItem::Results),
            Some("no results loaded".to_owned())
        );
        assert_eq!(item_label(&state, &TreeItem::None), None);
        assert_eq!(
            item_label(&state, &TreeItem::Material(9)),
            None,
            "stale index"
        );

        // Mesh statistics once a mesh exists (a tiny fixture suffices).
        let mesh = fema_core::Mesh {
            nodes: vec![
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                [0.0, 0.0, 1.0],
            ],
            tets: vec![[0, 1, 2, 3, 4, 4, 4, 4, 4, 4]],
            ..fema_core::Mesh::default()
        };
        state.mesh = Some(std::sync::Arc::new(mesh));
        assert_eq!(
            item_label(&state, &TreeItem::Mesh),
            Some("4 nodes · 1 elements".to_owned())
        );
    }

    #[test]
    fn group_add_disabled_without_selection() {
        let mut state = fixture_state();
        assert!(!group_add_enabled(&state));
        let before = (state.case.groups.len(), state.dirty, state.scene_version);
        assert_eq!(add_group_from_selection(&mut state), None);
        assert_eq!(
            (state.case.groups.len(), state.dirty, state.scene_version),
            before,
            "empty selection must not mutate anything"
        );
    }

    #[test]
    fn group_add_from_selection_inserts_dirties_and_selects() {
        let mut state = fixture_state();
        state.selection.faces = faces([3, 9, 1]);
        let version_before = state.scene_version;

        let name = add_group_from_selection(&mut state).expect("faces selected");
        assert_eq!(name, "group1", "first generated name");
        let def = state.case.groups.get("group1").expect("group inserted");
        assert_eq!(def.faces, vec![1, 3, 9], "tags sorted ascending");
        assert!(state.dirty, "mutation sets the dirty flag");
        assert_eq!(
            state.scene_version,
            version_before + 1,
            "group add bumps scene_version"
        );
        assert_eq!(state.tree_selection, TreeItem::Group("group1".to_owned()));

        // The next add picks the next free name.
        state.selection.faces = faces([2]);
        let name = add_group_from_selection(&mut state).expect("faces selected");
        assert_eq!(name, "group2");
    }

    #[test]
    fn group_add_respects_existing_names() {
        let mut state = fixture_state();
        state.case.groups.insert(
            "group1".to_owned(),
            GroupDef {
                faces: vec![5],
                ..GroupDef::default()
            },
        );
        state.selection.faces = faces([1]);
        assert_eq!(
            add_group_from_selection(&mut state),
            Some("group2".to_owned())
        );
    }

    #[test]
    fn material_add_appends_library_reference_and_selects() {
        let mut state = fixture_state();
        state.dirty = false;
        let index = add_material_from_library(&mut state, "Al6061-T6");
        assert_eq!(index, 1, "appended after the fixture assignment");
        let assignment = &state.case.materials[index];
        assert_eq!(assignment.name, "Al6061-T6");
        assert!(assignment.groups.is_empty(), "empty groups = all volumes");
        assert!(
            assignment.properties.model.is_none(),
            "library reference: no inline model"
        );
        assert!(state.dirty);
        assert_eq!(state.tree_selection, TreeItem::Material(index));
    }

    #[test]
    fn bc_and_load_templates_reference_the_first_face_group() {
        let mut state = fixture_state();
        state.dirty = false;

        let bc_index = add_bc(&mut state);
        assert_eq!(bc_index, 1);
        assert_eq!(
            state.case.bcs[bc_index],
            BcSpec::Fixed {
                group: "top".to_owned() // the first *face* group
            }
        );
        assert!(state.dirty);
        assert_eq!(state.tree_selection, TreeItem::Bc(bc_index));

        let load_index = add_load(&mut state);
        assert_eq!(
            state.case.loads[load_index],
            LoadSpec::Force {
                group: "top".to_owned(),
                vector: [0.0, 0.0, 0.0]
            }
        );
        assert_eq!(state.tree_selection, TreeItem::Load(load_index));
    }

    #[test]
    fn templates_fall_back_to_any_group_then_todo() {
        // No face groups: the first group of any kind is used.
        let mut state = fixture_state();
        state.case.groups.clear();
        state.case.groups.insert(
            "vols".to_owned(),
            GroupDef {
                volumes: vec![1],
                ..GroupDef::default()
            },
        );
        assert_eq!(template_group(&state), "vols");

        // No groups at all: the documented TODO placeholder.
        state.case.groups.clear();
        assert_eq!(template_group(&state), "TODO");
    }

    #[test]
    fn remove_group_bumps_scene_and_clears_selection() {
        let mut state = fixture_state();
        state.dirty = false;
        state.tree_selection = TreeItem::Group("top".to_owned());
        let version_before = state.scene_version;

        remove_item(&mut state, &TreeItem::Group("top".to_owned()));
        assert!(!state.case.groups.contains_key("top"));
        assert!(state.dirty);
        assert_eq!(state.scene_version, version_before + 1);
        assert_eq!(
            state.tree_selection,
            TreeItem::None,
            "removed item deselected"
        );

        // BCs and loads keep referencing the removed group (dumb tree;
        // validation M4-24 flags the dangling references).
        assert_eq!(state.case.bcs[0].group(), Some("top"));
    }

    #[test]
    fn remove_indexed_items_shifts_following_selection() {
        let mut state = fixture_state();
        state.case.bcs.push(BcSpec::Fixed {
            group: "body".to_owned(),
        });
        state.dirty = false;

        remove_item(&mut state, &TreeItem::Bc(0));
        assert_eq!(state.case.bcs.len(), 1);
        assert_eq!(
            state.case.bcs[0].group(),
            Some("body"),
            "the second entry slid into place"
        );
        assert_eq!(
            state.tree_selection,
            TreeItem::None,
            "removed item deselected"
        );

        // Selecting the (now) last BC and removing the first shifts it down.
        state.tree_selection = TreeItem::Bc(1); // "top", the second entry
        state.case.bcs.push(BcSpec::Fixed {
            group: "top".to_owned(),
        });
        remove_item(&mut state, &TreeItem::Bc(0)); // "body", before the selection
        assert_eq!(state.tree_selection, TreeItem::Bc(0), "index shifted down");
        assert_eq!(state.case.bcs[0].group(), Some("top"));
    }

    /// Live validation (M4-24): tree add/remove mutations refresh the
    /// validation report — deleting a group referenced by a BC flags the
    /// dangling reference immediately, not only before save.
    #[test]
    fn tree_mutations_refresh_the_live_validation_report() {
        let mut state = fixture_state();
        assert!(
            state.validation.is_none(),
            "fixture starts without a validation report"
        );

        // Template adds refresh too (the TODO/first-group references could
        // newly dangle if that group is later renamed or removed).
        add_bc(&mut state);
        assert!(state.validation.is_some(), "add_bc refreshes validation");

        // Deleting the group referenced by bc[0] leaves a dangling reference
        // that the refreshed report must flag right away.
        remove_item(&mut state, &TreeItem::Group("top".to_owned()));
        let report = state.validation.as_ref().expect("report refreshed");
        assert!(
            report
                .diagnostics
                .iter()
                .any(|d| d.path.starts_with("bc[0]")),
            "the dangling BC reference must be flagged:\n{report}"
        );

        // Non-mutations (stale items) do not refresh: the report is kept.
        let before = state.validation.clone();
        remove_item(&mut state, &TreeItem::Bc(9));
        assert_eq!(state.validation, before, "a no-op removal keeps the report");
    }

    #[test]
    fn remove_ignores_non_deletable_and_stale_items() {
        let mut state = fixture_state();
        state.dirty = false;
        let before = state.case.clone();
        let version_before = state.scene_version;

        for item in [
            TreeItem::None,
            TreeItem::Geometry,
            TreeItem::Mesh,
            TreeItem::Analysis,
            TreeItem::Results,
            TreeItem::Group("missing".to_owned()),
            TreeItem::Material(9),
            TreeItem::Bc(9),
            TreeItem::Load(9),
        ] {
            remove_item(&mut state, &item);
        }
        assert_eq!(state.case, before, "nothing was removed");
        assert!(!state.dirty, "no mutation, no dirty flag");
        assert_eq!(state.scene_version, version_before);
    }

    #[test]
    fn selection_after_removal_keeps_other_items() {
        assert_eq!(
            selection_after_removal(&TreeItem::Material(2), &TreeItem::Material(0)),
            TreeItem::Material(1)
        );
        assert_eq!(
            selection_after_removal(&TreeItem::Material(0), &TreeItem::Material(2)),
            TreeItem::Material(0),
            "selection before the removed index is untouched"
        );
        assert_eq!(
            selection_after_removal(&TreeItem::Load(1), &TreeItem::Bc(0)),
            TreeItem::Load(1),
            "different lists do not interfere"
        );
        assert_eq!(
            selection_after_removal(
                &TreeItem::Group("g".to_owned()),
                &TreeItem::Group("g".to_owned())
            ),
            TreeItem::None
        );
    }
}
