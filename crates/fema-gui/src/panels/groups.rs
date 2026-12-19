//! Named groups panel — task M4-11.
//!
//! Creates, renames and deletes named groups in `state.case.groups` and shows
//! their membership in the viewport. Face groups are created from the
//! viewport face selection (`state.selection.faces`); volume ("body") groups
//! can be added from the geometry's volume ids when the model has more than
//! one volume. The implicit group `all` is not stored in `[groups]`.
//!
//! # Group selection / highlight policy
//!
//! Selecting a group in the model tree (or in this panel) sets
//! [`Selection::faces`] to the group's face list so the viewport highlights
//! it. This is a v1 convenience: the group highlight *replaces* the user's
//! working face selection (the next viewport click replaces it again). The
//! behaviour is implemented by [`select_group`] and documented here because
//! contracts §16 has no separate display-only highlight set.
//!
//! Every mutation sets [`AppState::dirty`] and bumps
//! [`AppState::scene_version`] because groups drive scene colours/highlight,
//! and refreshes the live validation report (M4-24) — groups are referenced
//! by BC/load/material entries, so add/rename/delete can dangle references.
//! Empty or duplicate names (case-insensitive, including the reserved `all`)
//! are rejected by the pure helpers with an error message and leave the state
//! unchanged; the panel shows that message inline.

use egui::Ui;

use fema_core::groups::GroupDef;
use fema_core::ids::EntityTag;

use crate::panels::materials::refresh_validation;
use crate::state::{AppState, TreeItem};

/// Kind of entities a group row primarily contains.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GroupKind {
    /// A face group (`faces = [...]`).
    Faces,
    /// A volume/body group (`volumes = [...]`).
    Volumes,
    /// An edge group (kept for completeness; editing is out of scope).
    Edges,
    /// A vertex group (kept for completeness; editing is out of scope).
    Vertices,
    /// A group mixing faces and volumes.
    Mixed,
    /// A group with no entities.
    Empty,
}

impl GroupKind {
    /// Short human-readable type label shown in the group list.
    #[must_use]
    pub fn label(self) -> &'static str {
        match self {
            Self::Faces => "faces",
            Self::Volumes => "volumes",
            Self::Edges => "edges",
            Self::Vertices => "vertices",
            Self::Mixed => "mixed",
            Self::Empty => "empty",
        }
    }
}

/// One row of the named-groups list.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct GroupRow {
    /// Group name (the key in `[groups]`).
    pub name: String,
    /// Primary entity kind.
    pub kind: GroupKind,
    /// Number of entities of the primary kind.
    pub count: usize,
    /// Number of selected face tags.
    pub faces: usize,
    /// Number of selected volume tags.
    pub volumes: usize,
}

impl GroupRow {
    /// Display label, e.g. `top — faces (2)`.
    #[must_use]
    pub fn label(&self) -> String {
        format!("{} — {} ({})", self.name, self.kind.label(), self.count)
    }
}

/// Lists all explicit groups of the case in name order (`BTreeMap` order).
#[must_use]
pub fn group_rows(state: &AppState) -> Vec<GroupRow> {
    state
        .case
        .groups
        .iter()
        .map(|(name, def)| group_row(name, def))
        .collect()
}

/// Builds one list row from a group definition.
#[must_use]
fn group_row(name: &str, def: &GroupDef) -> GroupRow {
    let faces = def.faces.len();
    let volumes = def.volumes.len();
    let (kind, count) = if faces > 0 && volumes > 0 {
        (GroupKind::Mixed, faces + volumes)
    } else if faces > 0 {
        (GroupKind::Faces, faces)
    } else if volumes > 0 {
        (GroupKind::Volumes, volumes)
    } else if !def.edges.is_empty() {
        (GroupKind::Edges, def.edges.len())
    } else if !def.vertices.is_empty() {
        (GroupKind::Vertices, def.vertices.len())
    } else {
        (GroupKind::Empty, 0)
    };
    GroupRow {
        name: name.to_owned(),
        kind,
        count,
        faces,
        volumes,
    }
}

/// Validates a new group name and returns it trimmed. Rejects empty names,
/// the reserved implicit name `all`, and duplicates (case-insensitive).
/// `ignore` names the existing key being renamed (so a case-only rename does
/// not collide with itself).
///
/// # Errors
/// Returns an inline-displayable message; no state is changed.
pub fn validate_group_name(
    state: &AppState,
    name: &str,
    ignore: Option<&str>,
) -> Result<String, String> {
    let trimmed = name.trim();
    if trimmed.is_empty() {
        return Err("Group name must not be empty.".to_owned());
    }
    if trimmed.eq_ignore_ascii_case("all") {
        return Err("Group name 'all' is reserved for the implicit all-volumes group.".to_owned());
    }
    let lower = trimmed.to_lowercase();
    for existing in state.case.groups.keys() {
        if ignore.is_some_and(|old| old == existing) {
            continue;
        }
        if existing.to_lowercase() == lower {
            return Err(format!(
                "A group named '{existing}' already exists (names are case-insensitive)."
            ));
        }
    }
    Ok(trimmed.to_owned())
}

/// Suggests the first unused `"<prefix>1"`, `"<prefix>2"`, … group name.
#[must_use]
pub fn next_group_name(state: &AppState, prefix: &str) -> String {
    let mut index = 1_usize;
    loop {
        let candidate = format!("{prefix}{index}");
        if !state
            .case
            .groups
            .keys()
            .any(|existing| existing.eq_ignore_ascii_case(&candidate))
        {
            return candidate;
        }
        index += 1;
    }
}

/// Suggests a unique group name for adding CAD volume `volume`:
/// `volume<N>` when free, otherwise the first unused `volume<N>_1`,
/// `volume<N>_2`, … The collision check is case-insensitive (matching
/// [`validate_group_name`], so an existing `Volume1` blocks `volume1`).
#[must_use]
pub fn volume_group_name(state: &AppState, volume: EntityTag) -> String {
    let base = format!("volume{volume}");
    let occupied = state
        .case
        .groups
        .keys()
        .any(|existing| existing.eq_ignore_ascii_case(&base));
    if occupied {
        next_group_name(state, &format!("{base}_"))
    } else {
        base
    }
}

/// Creates a face group named `name` from the current viewport face
/// selection.
///
/// # Errors
/// Empty selection, empty/duplicate/reserved name: the state is unchanged.
pub fn add_group_from_selection_named(state: &mut AppState, name: &str) -> Result<String, String> {
    if state.selection.faces.is_empty() {
        return Err("Select one or more faces in the viewport first.".to_owned());
    }
    let name = validate_group_name(state, name, None)?;
    let faces: Vec<EntityTag> = state.selection.faces.iter().copied().collect();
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
    // Live validation (M4-24): groups are referenced by BC/load/material
    // entries, so an added group can change the report.
    refresh_validation(state);
    Ok(name)
}

/// Creates a volume ("body") group named `name` selecting `volumes`.
///
/// # Errors
/// Empty volume list or invalid/duplicate name: the state is unchanged.
pub fn add_volume_group(
    state: &mut AppState,
    name: &str,
    volumes: &[EntityTag],
) -> Result<String, String> {
    if volumes.is_empty() {
        return Err("A body group needs at least one volume.".to_owned());
    }
    let name = validate_group_name(state, name, None)?;
    state.case.groups.insert(
        name.clone(),
        GroupDef {
            volumes: volumes.to_vec(),
            ..GroupDef::default()
        },
    );
    state.dirty = true;
    state.touch_scene();
    state.tree_selection = TreeItem::Group(name.clone());
    refresh_validation(state);
    Ok(name)
}

/// Renames group `old` to `new` (trimmed; case-insensitive duplicate check).
/// Keeps the group definition and updates the tree selection if it pointed
/// at the renamed group.
///
/// # Errors
/// Missing old group or invalid/duplicate new name: the state is unchanged.
pub fn rename_group(state: &mut AppState, old: &str, new: &str) -> Result<String, String> {
    if !state.case.groups.contains_key(old) {
        return Err(format!("Group '{old}' does not exist."));
    }
    let new_name = validate_group_name(state, new, Some(old))?;
    if new_name == old {
        return Ok(new_name);
    }
    let Some(def) = state.case.groups.remove(old) else {
        return Err(format!("Group '{old}' does not exist."));
    };
    state.case.groups.insert(new_name.clone(), def);
    state.dirty = true;
    state.touch_scene();
    if state.tree_selection == TreeItem::Group(old.to_owned()) {
        state.tree_selection = TreeItem::Group(new_name.clone());
    }
    // A rename dangles every BC/load/material reference to the old name;
    // refresh so the validation panel flags them immediately.
    refresh_validation(state);
    Ok(new_name)
}

/// Deletes group `name`. Returns `false` when it does not exist (no mutation).
pub fn delete_group(state: &mut AppState, name: &str) -> bool {
    if state.case.groups.remove(name).is_none() {
        return false;
    }
    state.dirty = true;
    state.touch_scene();
    if state.tree_selection == TreeItem::Group(name.to_owned()) {
        state.tree_selection = TreeItem::None;
    }
    // Deleting dangles the BC/load/material references to this group; the
    // refreshed report flags them immediately.
    refresh_validation(state);
    true
}

/// Selects group `name` in the tree and highlights its faces in the viewport
/// by replacing [`Selection::faces`] with the group's face list (documented
/// in the module docs). Returns `false` for an unknown group.
pub fn select_group(state: &mut AppState, name: &str) -> bool {
    let Some(def) = state.case.groups.get(name) else {
        return false;
    };
    let faces: std::collections::BTreeSet<EntityTag> = def.faces.iter().copied().collect();
    state.tree_selection = TreeItem::Group(name.to_owned());
    if state.selection.faces != faces {
        state.selection.faces = faces;
        state.touch_scene();
    }
    // The group editor keeps the validation report live like every other
    // mutator (selecting is cheap and keeps the panels consistent).
    refresh_validation(state);
    true
}

// ---------------------------------------------------------------------------
// egui rendering
// ---------------------------------------------------------------------------

/// Renders the Named groups panel (contracts §16 panel signature).
pub fn show(ui: &mut Ui, state: &mut AppState) {
    ui.heading("Named groups");
    ui.add_space(4.0);

    add_section(ui, state);
    ui.separator();

    let rows = group_rows(state);
    if rows.is_empty() {
        ui.label(egui::RichText::new("No named groups yet.").weak().small());
    }
    for row in rows {
        group_row_ui(ui, state, &row);
    }

    volume_section(ui, state);
}

/// egui temp-data key of the add-form / quick-add inline error slot.
fn add_error_id() -> egui::Id {
    egui::Id::unique("fema_groups_add_error")
}

/// egui temp-data key of the volume-group menu inline error slot.
fn volume_error_id() -> egui::Id {
    egui::Id::unique("fema_groups_volume_error")
}

/// Stores (or clears) one inline error message in egui temp data.
fn set_inline_error(ui: &Ui, id: egui::Id, error: Option<String>) {
    ui.ctx().data_mut(|d| d.insert_temp(id, error));
}

/// Quick-add action: creates `groupN` from the current face selection and
/// records any failure in the add-form inline error slot (never discards it).
fn quick_add_group(ui: &Ui, state: &mut AppState) {
    let name = next_group_name(state, "group");
    let result = add_group_from_selection_named(state, &name);
    set_inline_error(ui, add_error_id(), result.err());
}

/// Inline "Add from selection" form: name prompt with uniqueness check.
fn add_section(ui: &mut Ui, state: &mut AppState) {
    let open_id = egui::Id::unique("fema_groups_add_open");
    let name_id = egui::Id::unique("fema_groups_add_name");
    let error_id = add_error_id();
    let enabled = !state.selection.faces.is_empty();

    ui.horizontal_wrapped(|ui| {
        let response = ui.add_enabled(enabled, egui::Button::new("Add from selection"));
        let response = if enabled {
            response.on_hover_text(format!(
                "Create a face group from the {} selected face(s).",
                state.selection.faces.len()
            ))
        } else {
            response.on_disabled_hover_text("Select faces in the viewport first.")
        };
        if response.clicked() {
            let default = next_group_name(state, "group");
            ui.ctx().data_mut(|d| {
                d.insert_temp(open_id, true);
                d.insert_temp(name_id, default);
                d.insert_temp(error_id, Option::<String>::None);
            });
        }
        if ui
            .add_enabled(enabled, egui::Button::new("＋ add group"))
            .on_hover_text("Create a group with the next unused name (group1, group2, …).")
            .clicked()
        {
            quick_add_group(ui, state);
        }
    });

    let open = ui
        .ctx()
        .data_mut(|d| d.get_temp::<bool>(open_id).unwrap_or(false));
    if open && enabled {
        let mut name = ui
            .ctx()
            .data_mut(|d| d.get_temp::<String>(name_id).unwrap_or_default());
        ui.horizontal_wrapped(|ui| {
            ui.label("Name");
            ui.text_edit_singleline(&mut name);
            let create = ui.button("Create");
            let cancel = ui.button("Cancel");
            if create.clicked() {
                match add_group_from_selection_named(state, &name) {
                    Ok(_) => ui.ctx().data_mut(|d| {
                        d.insert_temp(open_id, false);
                        d.insert_temp(error_id, Option::<String>::None);
                    }),
                    Err(err) => ui.ctx().data_mut(|d| {
                        d.insert_temp(error_id, Some(err));
                    }),
                }
            } else if cancel.clicked() {
                ui.ctx().data_mut(|d| {
                    d.insert_temp(open_id, false);
                    d.insert_temp(error_id, Option::<String>::None);
                });
            }
            ui.ctx().data_mut(|d| d.insert_temp(name_id, name));
        });
    }
    let error = ui
        .ctx()
        .data_mut(|d| d.get_temp::<Option<String>>(error_id).flatten());
    if let Some(error) = error {
        ui.colored_label(egui::Color32::LIGHT_RED, error);
    }
}

/// One group row: click to highlight, inline rename, delete.
fn group_row_ui(ui: &mut Ui, state: &mut AppState, row: &GroupRow) {
    let editing_id = egui::Id::unique(("fema_group_editing", &row.name));
    let buffer_id = egui::Id::unique(("fema_group_rename_buffer", &row.name));
    let error_id = egui::Id::unique(("fema_group_row_error", &row.name));

    let editing = ui
        .ctx()
        .data_mut(|d| d.get_temp::<bool>(editing_id).unwrap_or(false));

    ui.horizontal_wrapped(|ui| {
        let selected = state.tree_selection == TreeItem::Group(row.name.clone());
        if !editing {
            if ui
                .selectable_label(selected, row.label())
                .on_hover_text("Click to highlight this group's faces in the viewport.")
                .clicked()
            {
                select_group(state, &row.name);
            }
            if ui.button("Rename").clicked() {
                ui.ctx().data_mut(|d| {
                    d.insert_temp(editing_id, true);
                    d.insert_temp(buffer_id, row.name.clone());
                    d.insert_temp(error_id, Option::<String>::None);
                });
            }
        } else {
            let mut buffer = ui.ctx().data_mut(|d| {
                d.get_temp::<String>(buffer_id)
                    .unwrap_or_else(|| row.name.clone())
            });
            ui.text_edit_singleline(&mut buffer);
            let save = ui.button("Save");
            let cancel = ui.button("Cancel");
            if save.clicked() {
                match rename_group(state, &row.name, &buffer) {
                    Ok(_) => ui.ctx().data_mut(|d| {
                        d.insert_temp(editing_id, false);
                        d.insert_temp(error_id, Option::<String>::None);
                    }),
                    Err(err) => ui.ctx().data_mut(|d| {
                        d.insert_temp(error_id, Some(err));
                    }),
                }
            } else if cancel.clicked() {
                ui.ctx().data_mut(|d| {
                    d.insert_temp(editing_id, false);
                    d.insert_temp(error_id, Option::<String>::None);
                });
            }
            ui.ctx().data_mut(|d| d.insert_temp(buffer_id, buffer));
        }
        if ui
            .small_button("✕")
            .on_hover_text("Delete this group (no undo in v1).")
            .clicked()
        {
            delete_group(state, &row.name);
        }
    });
    let error = ui
        .ctx()
        .data_mut(|d| d.get_temp::<Option<String>>(error_id).flatten());
    if let Some(error) = error {
        ui.colored_label(egui::Color32::LIGHT_RED, error);
    }
}

/// Adds a volume group for `volume` with a case-insensitively unique name and
/// records any failure in the volume menu's inline error slot.
fn add_volume_from_menu(ui: &Ui, state: &mut AppState, volume: EntityTag) {
    let name = volume_group_name(state, volume);
    let result = add_volume_group(state, &name, &[volume]);
    set_inline_error(ui, volume_error_id(), result.err());
}

/// "Add body group" menu, shown when the geometry exposes multiple volumes.
fn volume_section(ui: &mut Ui, state: &mut AppState) {
    let Some(geometry) = state.geometry.as_ref() else {
        return;
    };
    if geometry.volumes.len() <= 1 {
        return;
    }
    ui.add_space(4.0);
    ui.label(egui::RichText::new("Volume groups").strong());
    let volumes = geometry.volumes.clone();
    ui.menu_button("＋ add body group", |ui| {
        for volume in volumes {
            if ui.button(format!("volume {volume}")).clicked() {
                add_volume_from_menu(ui, state, volume);
                ui.close();
            }
        }
    })
    .response
    .on_hover_text("Create a body group selecting one CAD volume id.");
    let error = ui
        .ctx()
        .data_mut(|d| d.get_temp::<Option<String>>(volume_error_id()).flatten());
    if let Some(error) = error {
        ui.colored_label(egui::Color32::LIGHT_RED, error);
    }
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeSet;

    use fema_core::case::Case;
    use fema_core::groups::GroupDef;

    use super::*;
    use crate::state::{Selection, blank_case};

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
        state.dirty = false;
        state
    }

    #[test]
    fn rows_report_kind_and_counts() {
        let state = fixture_state();
        let rows = group_rows(&state);
        assert_eq!(rows.len(), 2);
        assert_eq!(
            rows[0],
            GroupRow {
                name: "body".to_owned(),
                kind: GroupKind::Volumes,
                count: 1,
                faces: 0,
                volumes: 1,
            }
        );
        assert_eq!(
            rows[1],
            GroupRow {
                name: "top".to_owned(),
                kind: GroupKind::Faces,
                count: 2,
                faces: 2,
                volumes: 0,
            }
        );
        assert_eq!(rows[1].label(), "top — faces (2)");
    }

    #[test]
    fn add_rename_delete_on_fixture_case() {
        let mut state = fixture_state();
        state.selection = Selection {
            faces: BTreeSet::from([1, 9, 4]),
            hovered_face: None,
        };
        let version = state.scene_version;
        let name = add_group_from_selection_named(&mut state, "  clamp  ").expect("add group");
        assert_eq!(name, "clamp", "name is trimmed");
        assert_eq!(
            state.case.groups["clamp"].faces,
            vec![1, 4, 9],
            "faces from selection, sorted"
        );
        assert!(state.dirty);
        assert_eq!(state.scene_version, version + 1);
        assert_eq!(state.tree_selection, TreeItem::Group("clamp".to_owned()));

        let renamed = rename_group(&mut state, "clamp", "fixture").expect("rename");
        assert_eq!(renamed, "fixture");
        assert!(!state.case.groups.contains_key("clamp"));
        assert_eq!(state.case.groups["fixture"].faces, vec![1, 4, 9]);
        assert_eq!(state.tree_selection, TreeItem::Group("fixture".to_owned()));

        let version = state.scene_version;
        assert!(delete_group(&mut state, "fixture"));
        assert!(!state.case.groups.contains_key("fixture"));
        assert_eq!(state.scene_version, version + 1);
        assert_eq!(state.tree_selection, TreeItem::None);
        assert!(!delete_group(&mut state, "fixture"), "second delete no-op");
    }

    #[test]
    fn duplicate_and_empty_names_are_rejected_without_state_change() {
        let mut state = fixture_state();
        state.selection.faces = BTreeSet::from([2]);
        let before = state.case.clone();

        for bad in ["", "   ", "top", "TOP", "Top", "all", "ALL"] {
            let err = add_group_from_selection_named(&mut state, bad)
                .expect_err("bad name must be rejected");
            assert!(!err.is_empty());
        }
        assert_eq!(state.case, before, "rejected adds leave the case untouched");

        // Rename duplicate (case-insensitive) and empty rejected too.
        assert!(rename_group(&mut state, "body", "TOP").is_err());
        assert!(rename_group(&mut state, "body", "  ").is_err());
        assert_eq!(state.case, before);

        // Rename onto itself (even case-only) is allowed.
        assert_eq!(
            rename_group(&mut state, "top", "top").expect("no-op"),
            "top"
        );
        assert_eq!(
            rename_group(&mut state, "top", "TOP").expect("case-only rename"),
            "TOP"
        );
        assert!(state.case.groups.contains_key("TOP"));
        assert!(!state.case.groups.contains_key("top"));
    }

    #[test]
    fn group_toml_round_trips_and_faces_survive_save_load() {
        let mut state = fixture_state();
        state.selection.faces = BTreeSet::from([2, 5]);
        add_group_from_selection_named(&mut state, "selected").expect("add");
        let text = state.case.to_toml_string().expect("serialize case");
        let parsed = Case::from_toml_str(&text).expect("parse case");
        assert_eq!(parsed.groups["selected"].faces, vec![2, 5]);
        assert_eq!(parsed.groups["top"].faces, vec![3, 7]);
        assert_eq!(parsed, state.case, "TOML round-trip preserves groups");

        // Through the real GUI save/CLI load path as well.
        let dir = tempfile::tempdir().expect("tempdir");
        let path = dir.path().join("groups.toml");
        crate::app::save_case_to(&mut state, &path).expect("save");
        let loaded = fema_core::LoadedCase::load(&path).expect("load");
        assert_eq!(loaded.case.groups["selected"].faces, vec![2, 5]);
    }

    #[test]
    fn tree_selection_highlights_the_groups_faces() {
        let mut state = fixture_state();
        let version = state.scene_version;
        assert!(select_group(&mut state, "top"));
        assert_eq!(state.tree_selection, TreeItem::Group("top".to_owned()));
        assert_eq!(state.selection.faces, BTreeSet::from([3, 7]));
        assert_eq!(state.scene_version, version + 1);
        assert!(!select_group(&mut state, "missing"));
        assert_eq!(state.selection.faces, BTreeSet::from([3, 7]));
    }

    #[test]
    fn volume_group_add_and_default_names() {
        let mut state = fixture_state();
        assert_eq!(next_group_name(&state, "group"), "group1");
        state.case.groups.insert(
            "group1".to_owned(),
            GroupDef {
                volumes: vec![2],
                ..GroupDef::default()
            },
        );
        assert_eq!(next_group_name(&state, "group"), "group2");
        let name = add_volume_group(&mut state, "body2", &[2, 3]).expect("volume group");
        assert_eq!(name, "body2");
        assert_eq!(state.case.groups["body2"].volumes, vec![2, 3]);
        assert!(add_volume_group(&mut state, "empty", &[]).is_err());
    }

    /// W10-5: the volume menu's name suggestion must be case-insensitively
    /// unique, matching `validate_group_name` (existing `Volume1` blocks
    /// `volume1`; the menu then picks `volume1_1`).
    #[test]
    fn volume_group_names_are_case_insensitively_unique() {
        let mut state = fixture_state();
        state.case.groups.clear();
        state.case.groups.insert(
            "Volume1".to_owned(),
            GroupDef {
                volumes: vec![1],
                ..GroupDef::default()
            },
        );
        assert!(add_volume_group(&mut state, "volume1", &[2]).is_err());
        assert_eq!(volume_group_name(&state, 1), "volume1_1");
        let suggested = volume_group_name(&state, 1);
        add_volume_group(&mut state, &suggested, &[1]).expect("suggested unique name is accepted");
        assert_eq!(state.case.groups["volume1_1"].volumes, vec![1]);
        assert_eq!(volume_group_name(&state, 1), "volume1_2");

        // A spaced spelling is still validated case-insensitively.
        state.case.groups.insert(
            "volume 1".to_owned(),
            GroupDef {
                volumes: vec![3],
                ..GroupDef::default()
            },
        );
        assert!(add_volume_group(&mut state, "Volume 1", &[4]).is_err());
    }

    /// W10-5: errors from the quick-add action are stored in the inline error
    /// slot (and cleared once the same action succeeds), not silently dropped.
    #[test]
    fn quick_add_records_and_clears_the_inline_error_slot() {
        let ctx = egui::Context::default();
        ctx.set_fonts(egui::FontDefinitions::empty());
        let mut state = fixture_state();
        state.selection.faces.clear();

        let output = ctx.run_ui(Default::default(), |ui| {
            quick_add_group(ui, &mut state);
        });
        output.drop_without_applying_deltas();
        let error = ctx.data_mut(|d| d.get_temp::<Option<String>>(add_error_id()).flatten());
        assert!(
            error
                .as_deref()
                .is_some_and(|message| message.contains("Select one or more faces")),
            "missing-selection error must be surfaced: {error:?}"
        );

        state.selection.faces = BTreeSet::from([7]);
        let output = ctx.run_ui(Default::default(), |ui| {
            quick_add_group(ui, &mut state);
        });
        output.drop_without_applying_deltas();
        let error = ctx.data_mut(|d| d.get_temp::<Option<String>>(add_error_id()).flatten());
        assert!(error.is_none(), "successful add clears the error slot");
        assert!(state.case.groups.contains_key("group1"));

        // The volume menu helper records its own error slot the same way.
        let mut volume_state = fixture_state();
        volume_state.case.groups.clear();
        volume_state.case.groups.insert(
            "Volume1".to_owned(),
            GroupDef {
                volumes: vec![1],
                ..GroupDef::default()
            },
        );
        let output = ctx.run_ui(Default::default(), |ui| {
            // Force an error through the validation path: pre-fill a colliding
            // name check by calling the slot directly, then add via the menu
            // helper with a valid volume (must clear the slot).
            set_inline_error(ui, volume_error_id(), Some("boom".to_owned()));
        });
        output.drop_without_applying_deltas();
        let output = ctx.run_ui(Default::default(), |ui| {
            add_volume_from_menu(ui, &mut volume_state, 1);
        });
        output.drop_without_applying_deltas();
        let error = ctx.data_mut(|d| d.get_temp::<Option<String>>(volume_error_id()).flatten());
        assert!(
            error.is_none(),
            "successful volume add clears the volume error slot"
        );
        assert!(volume_state.case.groups.contains_key("volume1_1"));
    }

    /// Live validation (M4-24): group add/rename/delete/select refresh the
    /// validation report — renaming a group referenced by a BC flags the
    /// dangling reference immediately.
    #[test]
    fn group_mutations_refresh_the_live_validation_report() {
        use fema_core::case::BcSpec;

        let mut state = fixture_state();
        state.case.bcs.push(BcSpec::Fixed {
            group: "top".to_owned(),
        });
        assert!(state.validation.is_none(), "no report before any mutation");

        // Select refreshes (cheap consistency with the other mutators).
        assert!(select_group(&mut state, "top"));
        assert!(
            state.validation.is_some(),
            "select_group refreshes validation"
        );

        // Add refreshes.
        state.validation = None;
        state.selection.faces = BTreeSet::from([5]);
        add_group_from_selection_named(&mut state, "clamp").expect("add group");
        assert!(state.validation.is_some(), "add refreshes validation");

        // Renaming the group referenced by bc[0] dangles that reference; the
        // refreshed report must flag it immediately.
        rename_group(&mut state, "top", "fixture").expect("rename");
        let report = state.validation.as_ref().expect("report refreshed");
        assert!(
            report.diagnostics.iter().any(|d| d.path.starts_with("bc[")),
            "the rename must refresh a report flagging dangling references:\n{report}"
        );

        // Delete refreshes; a no-op delete (unknown group) does not.
        let before = state.validation.clone();
        assert!(!delete_group(&mut state, "missing"));
        assert_eq!(state.validation, before, "a no-op delete keeps the report");
        assert!(delete_group(&mut state, "fixture"));
        assert!(
            state.validation.is_some(),
            "an actual delete refreshes the report too"
        );

        // Volume-group adds refresh too.
        state.validation = None;
        add_volume_group(&mut state, "body2", &[2]).expect("volume group");
        assert!(
            state.validation.is_some(),
            "volume add refreshes validation"
        );
    }
}
