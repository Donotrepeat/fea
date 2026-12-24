//! Validation panel — task M4-24.
//!
//! Before-save validation display: running [`Case::validate`] (M0-07) shows
//! the [`ValidationReport`] entries here — severity icon, path and message,
//! and every entry whose diagnostic path can be mapped to a model-tree item
//! ([`TreeItem`]) is clickable and jumps there (see [`jump_target`]).
//!
//! The panel also lists the dependency status (gmsh/OpenFOAM found or not,
//! contracts §7 `ToolPaths`) — the "Check" equivalent inside the GUI. It
//! mirrors `fema check` (M1-30) by reusing the core checks from
//! [`fema_pipeline::check`], which task M4-24 moved additively out of the
//! CLI binary so both front-ends share it.
//!
//! Save gating: saving runs [`run_validation`] first. Warnings proceed,
//! errors block the save and open a "Save anyway?" confirmation
//! ([`save_decision`], rendered by `app.rs`). "Save anyway" is allowed —
//! it is the user's file — but the blocked save is never silent.
//!
//! When the run is triggered (Validate button / before every save) the tool
//! version probes (`gmsh --version`, …) may spawn subprocesses, so the
//! probed dependency lines are cached in [`AppState::tool_status`]; between
//! runs the panel shows the cheap `ToolPaths::require` found/missing check.

use egui::Ui;

use fema_core::case::{Diagnostic, MeshTags, Severity, ValidationContext, ValidationReport};
use fema_core::progress::LogLevel;
use fema_core::tools::Tool;
use fema_pipeline::check::CheckLineKind;

use crate::state::{AppState, TreeItem};

// ---------------------------------------------------------------------------
// Pure helpers (no egui; covered by unit tests)
// ---------------------------------------------------------------------------

/// The save decision derived from a validation report: errors block the save
/// with a "Save anyway?" offer, warnings and a clean report proceed.
///
/// "Save anyway" is deliberately allowed (it is the user's file — the case
/// may be edited on another machine or completed later), but the block is
/// never silent: the confirmation names the error count and the panel shows
/// the report.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SaveDecision {
    /// Save proceeds.
    Allow,
    /// Save is blocked; a "Save anyway?" confirmation is offered.
    BlockWithOffer,
}

/// The pure save-gating decision: any error-severity diagnostic blocks.
#[must_use]
pub fn save_decision(report: &ValidationReport) -> SaveDecision {
    if report.has_errors() {
        SaveDecision::BlockWithOffer
    } else {
        SaveDecision::Allow
    }
}

/// Error and warning counts of a validation report.
#[must_use]
pub fn counts(report: &ValidationReport) -> (usize, usize) {
    let errors = report.errors().count();
    (errors, report.diagnostics.len() - errors)
}

/// Status-bar chip text for the last validation run.
#[must_use]
pub fn chip_text(report: Option<&ValidationReport>) -> String {
    match report {
        None => "not validated yet".to_owned(),
        Some(report) if report.diagnostics.is_empty() => "✓ valid".to_owned(),
        Some(report) => {
            let (errors, warnings) = counts(report);
            format!("{errors} errors, {warnings} warnings")
        }
    }
}

/// Runs [`Case::validate`] against the state's material library, case
/// directory and (when a mesh is loaded) mesh tags — the same context
/// `fema check` uses, derived from [`AppState`] instead of a file path.
///
/// No geometry file existence error when the document is untitled (no case
/// path yet), matching the context construction of `fema check`.
#[must_use]
pub fn run_validation(state: &AppState) -> ValidationReport {
    let case_dir = state
        .case_path
        .as_ref()
        .and_then(|path| path.parent())
        .map(std::path::Path::to_path_buf);
    let mesh_tags = state
        .mesh
        .as_ref()
        .map(|mesh| MeshTags {
            faces: mesh.face_tags(),
            volumes: mesh.volume_tags(),
            edges: mesh.curve_tags(),
            vertices: mesh.vertex_tags(),
        })
        .or_else(|| {
            state.geometry.as_ref().map(|geometry| MeshTags {
                faces: geometry.faces.iter().map(|face| face.id).collect(),
                volumes: geometry.volumes.clone(),
                edges: geometry.edges.iter().map(|edge| edge.id).collect(),
                vertices: geometry.vertices.iter().map(|(tag, _)| *tag).collect(),
            })
        });
    state.case.validate(&ValidationContext {
        library: &state.library,
        case_dir: case_dir.as_deref(),
        mesh_tags,
    })
}

/// Maps a validation diagnostic to the model-tree item it points at, so the
/// panel row can jump there on click.
///
/// **Signature note:** the task sketch said `jump_target(err: &CaseError)`,
/// but M0-07's validation produces [`Diagnostic`]s (severity + path +
/// message), not `CaseError`s (contracts §5) — the mapping is written for
/// the real diagnostic type.
///
/// Diagnostic paths are plain strings like `bc[2].group`, `material[0]`,
/// `mesh.size` or `groups.top.faces[0]` (see `fema-core::case::validate`);
/// they are parsed back by best-effort prefix matching:
///
/// | path prefix | tree item |
/// |---|---|
/// | `bc[i]…` / bare `bc` | `TreeItem::Bc(i)` (bare: first BC row) |
/// | `load[i]…` / bare `load` | `TreeItem::Load(i)` (bare: first load row) |
/// | `material[i]…` / bare `material` | `TreeItem::Material(i)` (bare: first) |
/// | `groups.<name>…` | `TreeItem::Group(<name>)` |
/// | `mesh…` (incl. `mesh.refine[…]`) | `TreeItem::Mesh` |
/// | `geometry…` | `TreeItem::Geometry` |
/// | `case…`, `cfd…`, `time…`, `solver…` | `TreeItem::Analysis` |
/// | anything else | `None` (row is not clickable) |
///
/// Bare section paths (`bc`, `load`, `material`) have no index — they jump
/// to index 0 as a best effort; if that entry does not exist the tree simply
/// does not highlight anything. Group names containing `.faces`/`.volumes`/
/// `.edges`/`.vertices` as a literal substring would be truncated (TOML
/// quoting makes that rare; documented as best-effort).
#[must_use]
pub fn jump_target(diagnostic: &Diagnostic) -> Option<TreeItem> {
    let path = diagnostic.path.as_str();

    if let Some(index) = indexed(path, "bc[") {
        return Some(TreeItem::Bc(index));
    }
    if let Some(index) = indexed(path, "load[") {
        return Some(TreeItem::Load(index));
    }
    if let Some(index) = indexed(path, "material[") {
        return Some(TreeItem::Material(index));
    }
    if path == "bc" {
        return Some(TreeItem::Bc(0));
    }
    if path == "load" {
        return Some(TreeItem::Load(0));
    }
    if path == "material" {
        return Some(TreeItem::Material(0));
    }
    if let Some(rest) = path.strip_prefix("groups.") {
        return Some(TreeItem::Group(group_name(rest)));
    }
    if path.starts_with("mesh") {
        return Some(TreeItem::Mesh);
    }
    if path.starts_with("geometry") {
        return Some(TreeItem::Geometry);
    }
    if ["case", "cfd", "time", "solver"]
        .iter()
        .any(|prefix| path.starts_with(prefix))
    {
        return Some(TreeItem::Analysis);
    }
    None
}

/// Parses the index of a path like `bc[2].group` after `prefix`
/// (`"bc["` → 2). `None` when the prefix or the digits do not match.
fn indexed(path: &str, prefix: &str) -> Option<usize> {
    let rest = path.strip_prefix(prefix)?;
    let end = rest.find(']')?;
    rest[..end].parse::<usize>().ok()
}

/// The group name part of a `groups.<name>[.<kind>[j]]` path.
fn group_name(rest: &str) -> String {
    for kind in [".faces", ".volumes", ".edges", ".vertices"] {
        if let Some(index) = rest.find(kind) {
            return rest[..index].to_owned();
        }
    }
    rest.to_owned()
}

// ---------------------------------------------------------------------------
// State mutation (no egui; shared with app.rs)
// ---------------------------------------------------------------------------

/// Runs the validation and (version-probed) dependency checks and stores
/// both in the state. Called by the panel's Validate button and by the save
/// flow in `app.rs` (before-save validation).
pub fn validate_now(state: &mut AppState) {
    let report = run_validation(state);
    let summary = chip_text(Some(&report));
    let (errors, _) = counts(&report);
    state.push_log(
        if errors > 0 {
            LogLevel::Warn
        } else {
            LogLevel::Info
        },
        "validation",
        summary,
    );
    state.validation = Some(report);
    let required = fema_pipeline::check::required_tools(&state.case);
    state.tool_status = fema_pipeline::check::tool_lines(&state.tools, &required);
}

// ---------------------------------------------------------------------------
// egui rendering
// ---------------------------------------------------------------------------

/// Renders the Validation panel: status chip + Validate button, the
/// diagnostic list (clickable, jumps to the tree item) and the dependency
/// status list.
pub fn show(ui: &mut Ui, state: &mut AppState) {
    ui.heading("Validation");
    ui.add_space(4.0);

    chip_row(ui, state);

    ui.add_space(4.0);
    if ui
        .button("Validate")
        .on_hover_text("Run the case validation (like `fema check`) and refresh this panel.")
        .clicked()
    {
        validate_now(state);
    }

    ui.add_space(8.0);
    diagnostics_section(ui, state);

    ui.add_space(8.0);
    dependencies_section(ui, state);
}

/// The status chip (also mirrored in the log panel header).
fn chip_row(ui: &mut Ui, state: &AppState) {
    let text = chip_text(state.validation.as_ref());
    let (errors, warnings) = state.validation.as_ref().map_or((0, 0), counts);
    let mut label = egui::RichText::new(text);
    if errors > 0 {
        label = label.color(egui::Color32::RED);
    } else if warnings > 0 {
        label = label.color(egui::Color32::YELLOW);
    } else if state.validation.is_some() {
        label = label.color(egui::Color32::GREEN);
    }
    ui.label(label);
}

/// The list of diagnostics of the last validation run.
fn diagnostics_section(ui: &mut Ui, state: &mut AppState) {
    ui.strong("Case");
    // Clone the report so rows can mutate the tree selection while iterating.
    let report = state.validation.clone();
    match report {
        None => {
            ui.label(
                egui::RichText::new("Not validated yet — press Validate or save.")
                    .weak()
                    .small(),
            );
        }
        Some(report) if report.diagnostics.is_empty() => {
            ui.label(egui::RichText::new("✓ no validation problems").color(egui::Color32::GREEN));
        }
        Some(report) => {
            egui::ScrollArea::vertical()
                .auto_shrink(false)
                .max_height(240.0)
                .show(ui, |ui| {
                    for diagnostic in &report.diagnostics {
                        diagnostic_row(ui, state, diagnostic);
                    }
                });
        }
    }
}

/// One diagnostic row: severity icon, path, message; clickable when the path
/// maps to a tree item.
fn diagnostic_row(ui: &mut Ui, state: &mut AppState, diagnostic: &Diagnostic) {
    let (icon, color) = match diagnostic.severity {
        Severity::Error => ("✗", egui::Color32::RED),
        Severity::Warning => ("⚠", egui::Color32::YELLOW),
    };
    ui.horizontal_wrapped(|ui| {
        ui.colored_label(color, icon);
        let text = format!("{}: {}", diagnostic.path, diagnostic.message);
        match jump_target(diagnostic) {
            Some(item) => {
                let response = ui.selectable_label(false, &text).on_hover_text(format!(
                    "Click to select this item in the model tree ({}).",
                    tree_item_name(&item)
                ));
                if response.clicked() {
                    state.tree_selection = item;
                    state.show_validation = false;
                }
            }
            None => {
                ui.label(&text);
            }
        }
    });
}

/// Human-readable name of a tree item for the jump tooltip.
fn tree_item_name(item: &TreeItem) -> String {
    match item {
        TreeItem::None => "nothing".to_owned(),
        TreeItem::Geometry => "geometry".to_owned(),
        TreeItem::Group(name) => format!("group '{name}'"),
        TreeItem::Material(index) => format!("material #{index}"),
        TreeItem::Bc(index) => format!("BC #{index}"),
        TreeItem::Load(index) => format!("load #{index}"),
        TreeItem::Mesh => "mesh".to_owned(),
        TreeItem::Analysis => "analysis".to_owned(),
        TreeItem::Results => "results".to_owned(),
    }
}

/// The dependency status list (gmsh/OpenFOAM found or not — the GUI
/// equivalent of `fema check`'s tool checklist).
///
/// After a Validate run the cached, version-probed lines from
/// `fema_pipeline::check::tool_lines` are shown; before the first run the
/// cheap `ToolPaths::require` check (no subprocesses) is used instead.
fn dependencies_section(ui: &mut Ui, state: &AppState) {
    ui.strong("Dependencies");
    if state.tool_status.is_empty() {
        let required = fema_pipeline::check::required_tools(&state.case);
        if required.is_empty() {
            ui.label(
                egui::RichText::new("No external tools required by this case.")
                    .weak()
                    .small(),
            );
        }
        for tool in required {
            let name = tool_display_name(tool);
            let text = match state.tools.require(tool) {
                Ok(path) => format!("✓ {name} found at {}", path.display()),
                Err(err) => format!("✗ {err}"),
            };
            let mut label = egui::RichText::new(text).small();
            if state.tools.require(tool).is_ok() {
                label = label.color(egui::Color32::GREEN);
            } else {
                label = label.color(egui::Color32::RED);
            }
            ui.label(label);
        }
        ui.label(
            egui::RichText::new("Press Validate to probe the tool versions.")
                .weak()
                .small(),
        );
    } else {
        for line in &state.tool_status {
            check_line_row(ui, line);
        }
    }
}

/// Renders one cached checklist line with the same ✓/✗/⚠ marks `fema check`
/// prints (without the CLI's `console` colours).
fn check_line_row(ui: &mut Ui, line: &fema_pipeline::check::CheckLine) {
    let mark = match line.kind {
        CheckLineKind::PassStrong | CheckLineKind::Pass => ("✓", egui::Color32::GREEN),
        CheckLineKind::FailStrong | CheckLineKind::Fail => ("✗", egui::Color32::RED),
        CheckLineKind::Warn => ("⚠", egui::Color32::YELLOW),
        CheckLineKind::DiagnosticError => ("error", egui::Color32::RED),
        CheckLineKind::DiagnosticWarning => ("warning", egui::Color32::YELLOW),
    };
    ui.horizontal_wrapped(|ui| {
        ui.colored_label(mark.1, mark.0);
        ui.label(&line.text);
    });
}

/// Display name of a tool for the quick (un-probed) dependency lines.
fn tool_display_name(tool: Tool) -> &'static str {
    match tool {
        Tool::Gmsh => "gmsh",
        Tool::OpenFoam => "OpenFOAM",
        Tool::CalculiX => "CalculiX",
        Tool::Elmer => "Elmer",
    }
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeMap;

    use fema_core::case::{AnalysisKind, BcSpec, Case, Diagnostic, LoadSpec, Severity};
    use fema_core::groups::GroupDef;
    use fema_testkit::cases::{assert_valid, face_group, steel, structural_case};

    use super::*;
    use crate::state::TreeItem as Item;

    fn diagnostic(path: &str, message: &str) -> Diagnostic {
        Diagnostic {
            severity: Severity::Error,
            path: path.to_owned(),
            message: message.to_owned(),
        }
    }

    fn warning(path: &str, message: &str) -> Diagnostic {
        Diagnostic {
            severity: Severity::Warning,
            path: path.to_owned(),
            message: message.to_owned(),
        }
    }

    fn report(diagnostics: Vec<Diagnostic>) -> ValidationReport {
        ValidationReport { diagnostics }
    }

    #[test]
    fn save_decision_blocks_only_on_errors() {
        assert_eq!(
            save_decision(&report(Vec::new())),
            SaveDecision::Allow,
            "clean case saves"
        );
        assert_eq!(
            save_decision(&report(vec![warning("load", "no loads")])),
            SaveDecision::Allow,
            "warnings-only saves"
        );
        assert_eq!(
            save_decision(&report(vec![diagnostic(
                "bc[0].group",
                "unknown group 'x'"
            )])),
            SaveDecision::BlockWithOffer,
            "errors block with an offer"
        );
        // A mixed report (warning + error) still blocks.
        assert_eq!(
            save_decision(&report(vec![
                diagnostic("load", "no loads"),
                diagnostic("bc[0].group", "unknown group 'x'")
            ])),
            SaveDecision::BlockWithOffer
        );
    }

    #[test]
    fn chip_text_covers_all_states() {
        assert_eq!(chip_text(None), "not validated yet");
        assert_eq!(chip_text(Some(&report(Vec::new()))), "✓ valid");
        assert_eq!(
            chip_text(Some(&report(vec![warning("load", "no loads")]))),
            "0 errors, 1 warnings"
        );
        assert_eq!(
            chip_text(Some(&report(vec![
                diagnostic("bc", "needs a BC"),
                warning("load", "no loads"),
                diagnostic("mesh.size", "must be > 0")
            ]))),
            "2 errors, 1 warnings"
        );
    }

    #[test]
    fn jump_target_maps_indexed_paths() {
        assert_eq!(
            jump_target(&diagnostic("bc[1].group", "unknown group 'x'")),
            Some(Item::Bc(1))
        );
        assert_eq!(
            jump_target(&diagnostic("bc[0].dofs", "empty")),
            Some(Item::Bc(0))
        );
        assert_eq!(
            jump_target(&diagnostic("load[2].vector", "zero")),
            Some(Item::Load(2))
        );
        assert_eq!(
            jump_target(&diagnostic("material[0]", "invalid")),
            Some(Item::Material(0))
        );
        // A deeper material group path still maps to the assignment.
        assert_eq!(
            jump_target(&diagnostic("material[1].groups[0]", "not a volume group")),
            Some(Item::Material(1))
        );
    }

    #[test]
    fn jump_target_maps_section_group_and_reserved_paths() {
        assert_eq!(
            jump_target(&diagnostic("groups.top.faces[0]", "unknown tag")),
            Some(Item::Group("top".to_owned()))
        );
        assert_eq!(
            jump_target(&diagnostic("groups.all", "reserved name")),
            Some(Item::Group("all".to_owned()))
        );
        assert_eq!(
            jump_target(&diagnostic("mesh.size", "must be > 0")),
            Some(Item::Mesh)
        );
        // Refine targets live under the mesh section (no dedicated item).
        assert_eq!(
            jump_target(&diagnostic("mesh.refine[0].group", "unknown group")),
            Some(Item::Mesh)
        );
        assert_eq!(
            jump_target(&diagnostic("geometry.file", "does not exist")),
            Some(Item::Geometry)
        );
        assert_eq!(
            jump_target(&diagnostic("case.name", "bad characters")),
            Some(Item::Analysis)
        );
        assert_eq!(
            jump_target(&diagnostic("cfd.mesh.background_size", "must be > 0")),
            Some(Item::Analysis)
        );
        assert_eq!(
            jump_target(&diagnostic("time.step", "must satisfy 0 < step <= end")),
            Some(Item::Analysis)
        );
        assert_eq!(
            jump_target(&diagnostic("solver.threads", "must be >= 1")),
            Some(Item::Analysis)
        );
    }

    #[test]
    fn jump_target_best_effort_for_bare_section_paths() {
        // Section-level diagnostics have no index; they jump to the first
        // row of the section (documented best effort).
        assert_eq!(
            jump_target(&diagnostic("bc", "not determined")),
            Some(Item::Bc(0))
        );
        assert_eq!(
            jump_target(&diagnostic("load", "no loads")),
            Some(Item::Load(0))
        );
        assert_eq!(
            jump_target(&diagnostic("material", "needs at least one")),
            Some(Item::Material(0))
        );
        // Unknown paths are not clickable.
        assert_eq!(jump_target(&diagnostic("weird.path", "???")), None);
        assert_eq!(jump_target(&diagnostic("bcx[0]", "???")), None);
        assert_eq!(jump_target(&diagnostic("bc[nope]", "???")), None);
    }

    /// A valid structural case (material on all volumes, one BC + one load).
    fn valid_case() -> Case {
        let groups = BTreeMap::from([
            ("clamp".to_owned(), face_group(&[1])),
            ("tip".to_owned(), face_group(&[2])),
        ]);
        structural_case(
            "validation_demo",
            groups,
            vec![steel(Vec::new())],
            vec![BcSpec::Fixed {
                group: "clamp".to_owned(),
            }],
            vec![LoadSpec::Force {
                group: "tip".to_owned(),
                vector: [0.0, 0.0, -100.0],
            }],
        )
    }

    #[test]
    fn run_validation_is_clean_for_a_valid_case() {
        let mut state = AppState::for_tests();
        state.case = valid_case();
        assert_valid(&state.case);

        let report = run_validation(&state);
        assert!(
            report.diagnostics.is_empty(),
            "unexpected diagnostics:\n{report}"
        );
    }

    #[test]
    fn run_validation_reports_unknown_groups_and_materials() {
        let mut state = AppState::for_tests();
        let mut case = valid_case();
        case.bcs[0] = BcSpec::Fixed {
            group: "clampp".to_owned(), // typo of `clamp`
        };
        // A library reference (no inline `model`) with an unknown name.
        case.materials[0].properties = fema_core::material::MaterialRecord::default();
        case.materials[0].name = "Unobtanium-999".to_owned();
        state.case = case;

        let report = run_validation(&state);
        assert!(report.has_errors());
        let paths: Vec<&str> = report.diagnostics.iter().map(|d| d.path.as_str()).collect();
        assert!(
            paths.contains(&"bc[0].group") && paths.contains(&"material[0].name"),
            "diagnostics:\n{report}"
        );
        let bc = report
            .diagnostics
            .iter()
            .find(|d| d.path == "bc[0].group")
            .expect("bc diagnostic");
        assert!(
            bc.message.contains("unknown group 'clampp'"),
            "message: {}",
            bc.message
        );
        // jump_target maps the reported paths back to the tree.
        assert_eq!(
            jump_target(&report.diagnostics[0]),
            Some(Item::Bc(0)),
            "first diagnostic is the bc group error"
        );
    }

    /// A minimal 1-tet mesh with one tagged boundary face (tag 1).
    fn tiny_mesh() -> fema_core::Mesh {
        fema_core::Mesh {
            nodes: vec![
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                [0.0, 0.0, 1.0],
            ],
            tets: vec![[0, 1, 2, 3, 4, 4, 4, 4, 4, 4]],
            tris: vec![[0, 1, 2, 3, 3, 3]],
            tri_face: vec![1],
            ..fema_core::Mesh::default()
        }
    }

    #[test]
    fn run_validation_uses_mesh_tags_when_a_mesh_is_loaded() {
        let mut state = AppState::for_tests();
        let mut case = valid_case();
        case.groups.insert(
            "junk".to_owned(),
            GroupDef {
                faces: vec![9], // tag 9 is not in the tiny mesh
                ..GroupDef::default()
            },
        );
        state.case = case;
        state.mesh = Some(std::sync::Arc::new(tiny_mesh()));

        let report = run_validation(&state);
        assert!(
            report
                .diagnostics
                .iter()
                .any(|d| d.path == "groups.junk.faces[0]"),
            "diagnostics:\n{report}"
        );

        // A group using the known tag stays clean.
        state.case.groups.insert(
            "good".to_owned(),
            GroupDef {
                faces: vec![1],
                ..GroupDef::default()
            },
        );
        let report = run_validation(&state);
        assert!(
            report
                .diagnostics
                .iter()
                .all(|d| d.path != "groups.good.faces[0]"),
            "diagnostics:\n{report}"
        );
    }

    #[test]
    fn run_validation_uses_geometry_tags_when_only_geometry_is_loaded() {
        let mut state = AppState::for_tests();
        let mut case = valid_case();
        case.groups.insert(
            "junk".to_owned(),
            GroupDef {
                faces: vec![9], // tag 9 is not in the geometry
                ..GroupDef::default()
            },
        );
        state.case = case;
        state.mesh = None;
        state.geometry = Some(std::sync::Arc::new(fema_geometry::GeometryModel {
            source: std::path::PathBuf::from("box.msh"),
            bbox: fema_core::Aabb {
                min: [0.0; 3],
                max: [1.0; 3],
            },
            faces: vec![
                fema_geometry::GeoFace {
                    id: 1,
                    area: 1.0,
                    positions: Vec::new(),
                    triangles: Vec::new(),
                    adjacent_volumes: vec![1],
                },
                fema_geometry::GeoFace {
                    id: 2,
                    area: 1.0,
                    positions: Vec::new(),
                    triangles: Vec::new(),
                    adjacent_volumes: vec![1],
                },
            ],
            volumes: vec![1],
            edges: Vec::new(),
            vertices: Vec::new(),
        }));

        let report = run_validation(&state);
        assert!(
            report
                .diagnostics
                .iter()
                .any(|d| d.path == "groups.junk.faces[0]"),
            "diagnostics:\n{report}"
        );
        assert!(
            report
                .diagnostics
                .iter()
                .all(|d| { d.path != "groups.clamp.faces[0]" && d.path != "groups.tip.faces[0]" }),
            "known geometry face tags stay clean:\n{report}"
        );
    }

    #[test]
    fn run_validation_checks_geometry_existence_via_the_case_path() {
        let dir = tempfile::tempdir().expect("tempdir");
        let mut state = AppState::for_tests();
        state.case = valid_case();

        // Untitled: no case path, no geometry existence check — clean report.
        let report = run_validation(&state);
        assert!(
            report.diagnostics.is_empty(),
            "unexpected diagnostics:\n{report}"
        );

        // With a case path whose directory lacks the geometry file.
        let path = dir.path().join("validation_demo.toml");
        std::fs::write(&path, state.case.to_toml_string().expect("serialize")).expect("write case");
        crate::app::open_case(&mut state, &path).expect("open");
        let report = run_validation(&state);
        assert!(
            report
                .diagnostics
                .iter()
                .any(|d| d.path == "geometry.file" && d.severity == Severity::Error),
            "diagnostics:\n{report}"
        );
    }

    #[test]
    fn counts_and_chip_agree() {
        let report = report(vec![
            diagnostic("bc", "not determined"),
            warning("load", "no loads"),
        ]);
        assert_eq!(counts(&report), (1, 1));
    }

    #[test]
    fn validate_now_populates_report_and_tool_status() {
        let mut state = AppState::for_tests();
        state.case = valid_case();
        state.case.geometry.file = std::path::PathBuf::from("box.msh");

        validate_now(&mut state);
        // The valid case is clean (box.msh needs no tool and no case_dir
        // exists yet, so no geometry existence check runs).
        let report = state.validation.as_ref().expect("report stored");
        assert!(
            report.diagnostics.is_empty(),
            "unexpected diagnostics:\n{report}"
        );
        // box.msh needs no tool: the cached dependency list stays empty and
        // the panel falls back to the quick found/missing section.
        assert!(state.tool_status.is_empty());
        assert!(
            state.log.iter().any(|line| line.source == "validation"),
            "validation run logs a summary line"
        );
    }

    #[test]
    fn analysis_kind_names_stay_stable_for_tree_labels() {
        // Guard for the tree-label contract the panel's jump tooltip relies on.
        assert_eq!(valid_case().case.analysis.as_str(), "structural.static");
        assert_eq!(
            AnalysisKind::StructuralStatic.physics(),
            fema_core::case::Physics::Structural
        );
    }
}
