//! Tree-selection-driven property panel host — wave-10 remediation W10-1.
//!
//! The model tree ([`crate::panels::tree`]) only selects a [`TreeItem`]; this
//! host maps that selection to the property editor that should be visible and
//! dispatches to the stateless panel free functions (contracts §16):
//!
//! | tree selection | property panel |
//! |---|---|
//! | [`TreeItem::Group`] / [`TreeItem::None`] | [`crate::panels::groups::show`] |
//! | [`TreeItem::Material`] | [`crate::panels::materials::show`] |
//! | [`TreeItem::Bc`] / [`TreeItem::Load`] | [`crate::panels::bcs_loads::show`] |
//! | [`TreeItem::Mesh`] | [`crate::panels::mesh::show`] |
//! | [`TreeItem::Analysis`] (non-CFD) | [`crate::panels::analysis::show`] |
//! | [`TreeItem::Analysis`] (CFD analysis) | [`crate::panels::analysis::show`] then [`crate::panels::cfd::show`] |
//! | [`TreeItem::Results`] | [`crate::panels::results::show`] |
//! | [`TreeItem::Geometry`] | geometry chooser, STL options, summary and import |
//!
//! **Layout choice.** [`show`] is mounted by `app.rs` in the bounded
//! right-hand inspector panel, with the model tree in the bounded left
//! sidebar and the 3D viewport occupying the central area. All three are
//! top-level sibling panels (no nested panels); widths are clamped so content
//! can never squeeze the viewport away.
//!
//! [`TreeItem::None`] deliberately defaults to the Named groups panel: groups
//! are the main workflow entry point and have no section-level
//! [`TreeItem`] variant of their own (only per-group rows), so the groups
//! editor (rename, add-from-selection, volume groups) must stay reachable
//! even before any group exists. Selecting the Groups section header in the
//! tree also sets [`TreeItem::None`] for the same reason.
//!
//! CFD analyses show the editable Analysis & solver panel (including the
//! `[cfd]` settings form) *and* the CFD setup/validation/run panel together:
//! the CFD panel's validation highlights, Run button and residual plot are
//! reachable from the Analysis tree item without hiding the `[cfd]` editors.

use std::path::{Path, PathBuf};

use egui::Ui;

use fema_core::case::Physics;
use fema_core::progress::LogLevel;
use fema_geometry::GeometryKind;

use crate::state::{AppState, DisplayMode, Selection, TreeItem};

/// The property editor a tree selection opens.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PanelKind {
    /// Named groups editor (rename, add-from-selection, volume groups).
    Groups,
    /// Materials list / entry editor.
    Materials,
    /// Boundary conditions & loads panel.
    BcLoads,
    /// Mesh settings and mesh/geometry job controls.
    Mesh,
    /// Analysis & solver settings.
    Analysis,
    /// CFD setup, validation, run and residual plot (also shows the Analysis
    /// & solver form above it so the `[cfd]` settings stay editable).
    Cfd,
    /// Results loading, selectors, contour controls and plots.
    Results,
    /// Read-only loaded geometry summary.
    Geometry,
}

/// Maps the current [`AppState::tree_selection`] (and analysis kind) to the
/// property panel that should be shown. Pure and headlessly testable.
///
/// `TreeItem::None` maps to [`PanelKind::Groups`] (the default property view);
/// a `TreeItem::Analysis` selection maps to [`PanelKind::Cfd`] when the
/// document's analysis is one of the CFD kinds, otherwise to
/// [`PanelKind::Analysis`].
#[must_use]
pub fn panel_for_selection(state: &AppState) -> Option<PanelKind> {
    match &state.tree_selection {
        TreeItem::None | TreeItem::Group(_) => Some(PanelKind::Groups),
        TreeItem::Material(_) => Some(PanelKind::Materials),
        TreeItem::Bc(_) | TreeItem::Load(_) => Some(PanelKind::BcLoads),
        TreeItem::Mesh => Some(PanelKind::Mesh),
        TreeItem::Analysis => Some(if state.case.case.analysis.physics() == Physics::Cfd {
            PanelKind::Cfd
        } else {
            PanelKind::Analysis
        }),
        TreeItem::Results => Some(PanelKind::Results),
        TreeItem::Geometry => Some(PanelKind::Geometry),
    }
}

/// Renders the property panel host for the current tree selection.
///
/// Panels are stateless free functions (contracts §16); this function only
/// dispatches. `TreeItem::Analysis` with a CFD analysis renders the Analysis
/// & solver panel followed by the CFD panel (see the module docs).
pub fn show(ui: &mut Ui, state: &mut AppState) {
    match panel_for_selection(state) {
        None => {}
        Some(PanelKind::Groups) => crate::panels::groups::show(ui, state),
        Some(PanelKind::Materials) => crate::panels::materials::show(ui, state),
        Some(PanelKind::BcLoads) => crate::panels::bcs_loads::show(ui, state),
        Some(PanelKind::Mesh) => crate::panels::mesh::show(ui, state),
        Some(PanelKind::Analysis) => crate::panels::analysis::show(ui, state),
        Some(PanelKind::Cfd) => {
            crate::panels::analysis::show(ui, state);
            ui.separator();
            crate::panels::cfd::show(ui, state);
        }
        Some(PanelKind::Results) => crate::panels::results::show(ui, state),
        Some(PanelKind::Geometry) => geometry_panel(ui, state),
    }
}

/// `true` when `path` has an `.stl` extension (case-insensitive).
#[must_use]
pub fn geometry_is_stl(path: &Path) -> bool {
    path.extension()
        .and_then(|extension| extension.to_str())
        .is_some_and(|extension| extension.eq_ignore_ascii_case("stl"))
}

/// Turns a geometry file stem into a valid `[case] name` component.
fn sanitize_case_name(stem: &str) -> String {
    let name: String = stem
        .chars()
        .map(|ch| {
            if ch.is_ascii_alphanumeric() || matches!(ch, '_' | '.' | '-') {
                ch
            } else {
                '_'
            }
        })
        .collect();
    if name.chars().any(|ch| ch.is_ascii_alphanumeric()) {
        name
    } else {
        "untitled".to_owned()
    }
}

/// Canonicalizes `path` when possible, otherwise makes it absolute lexically.
fn absolute_normalized(path: &Path) -> PathBuf {
    let absolute = if path.is_absolute() {
        path.to_path_buf()
    } else {
        std::env::current_dir().map_or_else(|_| path.to_path_buf(), |cwd| cwd.join(path))
    };
    std::fs::canonicalize(&absolute).unwrap_or(absolute)
}

/// Expresses `path` relative to `base_dir` when both are absolute. Paths that
/// cannot be related lexically (e.g. a different root) are returned unchanged.
#[must_use]
pub fn relativize_path(path: &Path, base_dir: &Path) -> PathBuf {
    if !path.is_absolute() {
        return path.to_path_buf();
    }
    let base = absolute_normalized(base_dir);
    let target = absolute_normalized(path);
    let base_components: Vec<_> = base.components().collect();
    let target_components: Vec<_> = target.components().collect();
    let common = base_components
        .iter()
        .zip(&target_components)
        .take_while(|(a, b)| a == b)
        .count();
    if common == 0 {
        return path.to_path_buf();
    }
    let mut relative = PathBuf::new();
    for _ in common..base_components.len() {
        relative.push("..");
    }
    for component in &target_components[common..] {
        relative.push(component.as_os_str());
    }
    if relative.as_os_str().is_empty() {
        PathBuf::from(".")
    } else {
        relative
    }
}

/// Stores a picked geometry path relative to the case directory when the case
/// has a path, otherwise as an absolute path.
fn stored_geometry_path(case_path: Option<&Path>, picked: &Path) -> PathBuf {
    if let Some(dir) = case_path.and_then(Path::parent) {
        relativize_path(picked, dir)
    } else if picked.is_absolute() {
        picked.to_path_buf()
    } else {
        std::env::current_dir().map_or_else(|_| picked.to_path_buf(), |cwd| cwd.join(picked))
    }
}

/// Drops derived state that no longer matches a newly chosen geometry file.
fn reset_geometry_derived(state: &mut AppState) {
    state.geometry = None;
    state.mesh = None;
    state.quality = None;
    state.results = None;
    state.selection = Selection::default();
    state.probe_visibility.clear();
    state.streamline_cache.clear();
    state.view.display = DisplayMode::Geometry;
    state.imported_geometry_spec = None;
    state.geometry_import_error = None;
    state.touch_scene();
}

/// Applies a geometry file chosen by the user: validates the extension,
/// updates `[geometry].file` (and clears STL-only options for non-STL files),
/// resets derived geometry/mesh/results state, marks the document dirty and
/// refreshes live validation.
///
/// # Errors
/// Returns a user-facing message for unsupported extensions or a missing file.
pub fn choose_geometry_file(state: &mut AppState, picked: &Path) -> Result<(), String> {
    if state.jobs.is_busy() {
        return Err(
            "A background job is running — wait or cancel it before choosing geometry.".to_owned(),
        );
    }
    GeometryKind::from_path(picked).map_err(|err| err.to_string())?;
    if !picked.is_file() {
        return Err(format!(
            "geometry file '{}' does not exist",
            picked.display()
        ));
    }
    let stored = stored_geometry_path(state.case_path.as_deref(), picked);
    let is_stl = geometry_is_stl(picked);
    state.case.geometry.file = stored;
    if !is_stl {
        state.case.geometry.stl_scale = None;
        state.case.geometry.stl_feature_angle = None;
    }
    if state.case_path.is_none()
        && state.case.case.name == "untitled"
        && let Some(stem) = picked.file_stem().and_then(|stem| stem.to_str())
    {
        state.case.case.name = sanitize_case_name(stem);
    }
    reset_geometry_derived(state);
    state.dirty = true;
    state.tree_selection = TreeItem::Geometry;
    state.show_validation = false;
    crate::panels::materials::refresh_validation(state);
    Ok(())
}

/// Opens the native file picker for a geometry file (`.step`/`.stp`/`.stl`/
/// `.msh`, both lower and upper case on case-sensitive Linux dialogs) and
/// applies the selection through [`choose_geometry_file`].
pub fn choose_geometry_dialog(state: &mut AppState) {
    let Some(path) = rfd::FileDialog::new()
        .add_filter(
            "Geometry (STEP, STL, MSH)",
            &["step", "stp", "stl", "msh", "STEP", "STP", "STL", "MSH"],
        )
        .pick_file()
    else {
        return;
    };
    if let Err(err) = choose_geometry_file(state, &path) {
        state.push_log(LogLevel::Warn, "geometry", err.clone());
        state.geometry_import_error = Some(err);
    }
}

/// `true` when the loaded model was imported with different options than the
/// current `[geometry]` spec (STL scale/feature angle edit after import).
#[must_use]
pub fn geometry_settings_outdated(state: &AppState) -> bool {
    state.geometry.is_some()
        && state
            .imported_geometry_spec
            .as_ref()
            .is_some_and(|spec| spec != &state.case.geometry)
}

/// Clears downstream derived data invalidated by an STL option edit without
/// discarding the currently loaded model (which stays visible, marked stale,
/// until the user re-imports).
fn geometry_settings_changed(state: &mut AppState) {
    state.dirty = true;
    let has_downstream = state.mesh.is_some()
        || state.quality.is_some()
        || state.results.is_some()
        || state.view.display != DisplayMode::Geometry;
    if state.geometry.is_some() && has_downstream {
        state.mesh = None;
        state.quality = None;
        state.results = None;
        state.probe_visibility.clear();
        state.streamline_cache.clear();
        state.view.display = DisplayMode::Geometry;
        state.touch_scene();
    }
    crate::panels::materials::refresh_validation(state);
}

/// Sets `[geometry] stl_scale` (`None` restores the 1.0 default). Returns
/// whether the value changed. Non-positive or non-finite values are rejected.
pub fn set_stl_scale(state: &mut AppState, scale: Option<f64>) -> bool {
    if let Some(value) = scale
        && (!value.is_finite() || value <= 0.0)
    {
        return false;
    }
    if state.case.geometry.stl_scale == scale {
        return false;
    }
    state.case.geometry.stl_scale = scale;
    geometry_settings_changed(state);
    true
}

/// Sets `[geometry] stl_feature_angle` (`None` restores the 40° default).
/// Returns whether the value changed. Values outside `1..=180` degrees or
/// non-finite values are rejected.
pub fn set_stl_feature_angle(state: &mut AppState, angle: Option<f64>) -> bool {
    if let Some(value) = angle
        && (!value.is_finite() || !(1.0..=180.0).contains(&value))
    {
        return false;
    }
    if state.case.geometry.stl_feature_angle == angle {
        return false;
    }
    state.case.geometry.stl_feature_angle = angle;
    geometry_settings_changed(state);
    true
}

/// Inline `geometry.*` diagnostics from the latest validation report.
#[must_use]
pub fn geometry_diagnostics(state: &AppState) -> Vec<fema_core::case::Diagnostic> {
    state.validation.as_ref().map_or_else(Vec::new, |report| {
        report
            .diagnostics
            .iter()
            .filter(|diagnostic| {
                diagnostic.path == "geometry" || diagnostic.path.starts_with("geometry.")
            })
            .cloned()
            .collect()
    })
}

/// Geometry property panel: choose/import controls, STL options, loaded-model
/// summary, inline geometry diagnostics and a shortcut to mesh settings.
fn geometry_panel(ui: &mut Ui, state: &mut AppState) {
    ui.heading("Geometry");
    ui.add_space(4.0);
    ui.label(format!("File: {}", state.case.geometry.file.display()));
    if ui
        .button("Choose geometry…")
        .on_hover_text("Pick a STEP (.step/.stp), STL or MSH geometry file.")
        .clicked()
    {
        choose_geometry_dialog(state);
    }

    if geometry_is_stl(&state.case.geometry.file) {
        ui.add_space(4.0);
        ui.strong("STL options");
        ui.label(
            egui::RichText::new(
                "Scale is applied when importing (mm STLs need 0.001; metres need 1.0).",
            )
            .weak()
            .small(),
        );

        let mut scale = state.case.geometry.stl_scale.unwrap_or(1.0);
        let mut scale_changed = false;
        ui.horizontal(|ui| {
            ui.label("Scale");
            scale_changed = ui
                .add(
                    egui::DragValue::new(&mut scale)
                        .speed(0.0001)
                        .range(1.0e-9..=1.0e9)
                        .prefix("× "),
                )
                .on_hover_text("STL unit scale factor (default 1.0).")
                .changed();
        });
        if scale_changed {
            set_stl_scale(state, Some(scale));
        }

        let mut preset = None;
        ui.horizontal_wrapped(|ui| {
            for (label, value, hover) in [
                (
                    "mm (0.001)",
                    Some(0.001),
                    "Millimetre STL: set scale to 0.001.",
                ),
                (
                    "cm (0.01)",
                    Some(0.01),
                    "Centimetre STL: set scale to 0.01.",
                ),
                (
                    "in (0.0254)",
                    Some(0.0254),
                    "Inch STL: set scale to 0.0254.",
                ),
                ("m (1.0)", None, "Metre STL: use the default scale 1.0."),
            ] {
                if ui.small_button(label).on_hover_text(hover).clicked() {
                    preset = Some(value);
                }
            }
        });
        if let Some(value) = preset {
            set_stl_scale(state, value);
        }

        let mut angle = state.case.geometry.stl_feature_angle.unwrap_or(40.0);
        let mut angle_changed = false;
        let mut reset_angle = false;
        ui.horizontal(|ui| {
            ui.label("Feature angle");
            angle_changed = ui
                .add(
                    egui::DragValue::new(&mut angle)
                        .speed(0.5)
                        .range(1.0..=180.0)
                        .suffix(" °"),
                )
                .on_hover_text("Feature edge detection angle in degrees (default 40).")
                .changed();
            reset_angle = ui
                .small_button("default")
                .on_hover_text("Restore the default 40° feature angle.")
                .clicked();
        });
        if angle_changed {
            set_stl_feature_angle(state, Some(angle));
        } else if reset_angle {
            set_stl_feature_angle(state, None);
        }

        if geometry_settings_outdated(state) {
            ui.colored_label(
                egui::Color32::YELLOW,
                "STL options changed since the last import — click Re-import geometry to apply.",
            );
        }
    }

    ui.add_space(4.0);
    let blocker = crate::panels::mesh::geometry_import_blocker(state);
    let import_label = if state.geometry.is_some() {
        "Re-import geometry"
    } else {
        "Import geometry"
    };
    let mut start_import = false;
    ui.add_enabled_ui(blocker.is_none(), |ui| {
        let response = ui.button(import_label);
        let response = if let Some(blocker) = &blocker {
            response.on_disabled_hover_text(blocker.clone())
        } else {
            response.on_hover_text("Import the geometry file as a background job.")
        };
        if response.clicked() {
            start_import = true;
        }
    });
    if start_import && let Err(err) = crate::panels::mesh::start_geometry_import_job(state) {
        state.push_log(LogLevel::Warn, "geometry", err);
    }
    if let Some(blocker) = &blocker {
        ui.label(egui::RichText::new(blocker).weak().small());
    }

    if let Some(error) = state.geometry_import_error.clone() {
        ui.add_space(4.0);
        ui.label(
            egui::RichText::new(format!("Import failed: {error}"))
                .color(egui::Color32::LIGHT_RED)
                .small(),
        );
        if ui.small_button("Dismiss").clicked() {
            state.geometry_import_error = None;
        }
    }

    ui.add_space(4.0);
    match state.geometry.as_ref() {
        Some(geometry) => {
            let size = geometry.bbox.size();
            ui.label(format!(
                "Loaded: {} faces, {} volumes, {} edges",
                geometry.faces.len(),
                geometry.volumes.len(),
                geometry.edges.len()
            ));
            ui.label(format!(
                "Bounding box: {:.4} × {:.4} × {:.4} m",
                size[0], size[1], size[2]
            ));
        }
        None => {
            ui.label(
                egui::RichText::new("No geometry loaded yet.")
                    .weak()
                    .small(),
            );
        }
    }

    let diagnostics = geometry_diagnostics(state);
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

    ui.add_space(4.0);
    if ui
        .button("Open mesh settings")
        .on_hover_text("Mesh generation and quality live in the Mesh panel.")
        .clicked()
    {
        state.tree_selection = TreeItem::Mesh;
        state.show_validation = false;
    }
}

#[cfg(test)]
mod tests {
    use fema_core::case::{AnalysisKind, BcSpec, LoadSpec, MaterialAssignment};
    use fema_core::material::MaterialRecord;

    use super::*;
    use crate::state::blank_case;

    /// A document containing one of every tree-selectable item.
    fn fixture_state() -> AppState {
        let mut state = AppState::for_tests();
        state.case = blank_case();
        state.case.groups.insert(
            "top".to_owned(),
            fema_core::groups::GroupDef {
                faces: vec![1],
                ..fema_core::groups::GroupDef::default()
            },
        );
        state.case.materials.push(MaterialAssignment {
            name: "Steel".to_owned(),
            groups: Vec::new(),
            orientation: None,
            properties: MaterialRecord::default(),
        });
        state.case.bcs.push(BcSpec::Fixed {
            group: "top".to_owned(),
        });
        state.case.loads.push(LoadSpec::Force {
            group: "top".to_owned(),
            vector: [0.0, 0.0, 0.0],
        });
        state
    }

    #[test]
    fn panel_for_selection_maps_every_tree_item() {
        let state = fixture_state();
        let cases = [
            (TreeItem::None, PanelKind::Groups),
            (TreeItem::Group("top".to_owned()), PanelKind::Groups),
            (TreeItem::Material(0), PanelKind::Materials),
            (TreeItem::Bc(0), PanelKind::BcLoads),
            (TreeItem::Load(0), PanelKind::BcLoads),
            (TreeItem::Mesh, PanelKind::Mesh),
            (TreeItem::Analysis, PanelKind::Analysis),
            (TreeItem::Results, PanelKind::Results),
            (TreeItem::Geometry, PanelKind::Geometry),
        ];
        for (selection, expected) in cases {
            let mut state = state.clone();
            state.tree_selection = selection.clone();
            assert_eq!(
                panel_for_selection(&state),
                Some(expected),
                "tree selection {selection:?} must open {expected:?}"
            );
        }

        // CFD analysis kinds open the CFD workflow panel (which also renders
        // the Analysis & solver settings form).
        for kind in [
            AnalysisKind::CfdIncompressibleSteady,
            AnalysisKind::CfdIncompressibleTransient,
            AnalysisKind::CfdCompressibleSteady,
            AnalysisKind::CfdCompressibleTransient,
        ] {
            let mut state = state.clone();
            state.case.case.analysis = kind;
            state.tree_selection = TreeItem::Analysis;
            assert_eq!(
                panel_for_selection(&state),
                Some(PanelKind::Cfd),
                "{kind:?} must open the CFD panel"
            );
        }
        // Non-CFD analysis kinds keep the plain Analysis & solver panel.
        for kind in [
            AnalysisKind::StructuralStatic,
            AnalysisKind::StructuralModal,
            AnalysisKind::ThermalSteady,
            AnalysisKind::ThermalTransient,
        ] {
            let mut state = state.clone();
            state.case.case.analysis = kind;
            state.tree_selection = TreeItem::Analysis;
            assert_eq!(panel_for_selection(&state), Some(PanelKind::Analysis));
        }
    }

    /// Collects all text shapes so the host test can prove it dispatched the
    /// expected panels (shared headless helper in `panels::common`).
    fn render_texts(state: &mut AppState) -> Vec<String> {
        crate::panels::common::render_texts(state, 1024.0, 768.0, show)
    }

    /// W10-1 reachability: dispatching each tree selection through the host
    /// renders the matching panel heading (no GPU or window required).
    #[test]
    fn host_dispatches_each_selection_to_its_panel() {
        let mut state = fixture_state();
        state.selection.faces.insert(1);

        let cases: Vec<(TreeItem, &str)> = vec![
            (TreeItem::None, "Named groups"),
            (TreeItem::Group("top".to_owned()), "Named groups"),
            (TreeItem::Material(0), "Materials"),
            (TreeItem::Bc(0), "Boundary conditions & loads"),
            (TreeItem::Mesh, "Mesh settings"),
            (TreeItem::Analysis, "Analysis & solver"),
            (TreeItem::Results, "Results"),
            (TreeItem::Geometry, "Geometry"),
        ];
        for (selection, heading) in cases {
            state.tree_selection = selection.clone();
            let texts = render_texts(&mut state);
            assert!(
                texts.iter().any(|text| text == heading),
                "selection {selection:?} should render heading {heading:?}; got {texts:?}"
            );
        }

        // CFD analyses render both the settings form and the CFD workflow
        // (validation / Run button / residual plot) through the same item.
        state.case.case.analysis = AnalysisKind::CfdIncompressibleSteady;
        state.tree_selection = TreeItem::Analysis;
        let texts = render_texts(&mut state);
        assert!(
            texts.iter().any(|text| text == "Analysis & solver"),
            "CFD selection keeps the Analysis settings form: {texts:?}"
        );
        assert!(
            texts.iter().any(|text| text == "CFD setup"),
            "CFD selection dispatches panels::cfd::show: {texts:?}"
        );
        assert!(
            texts.iter().any(|text| text == "Run CFD"),
            "CFD run action must be reachable: {texts:?}"
        );
    }

    fn dummy_geometry() -> fema_geometry::GeometryModel {
        fema_geometry::GeometryModel {
            source: PathBuf::from("/tmp/box.msh"),
            bbox: fema_core::Aabb {
                min: [0.0; 3],
                max: [1.0; 3],
            },
            faces: vec![fema_geometry::GeoFace {
                id: 1,
                area: 1.0,
                positions: Vec::new(),
                triangles: Vec::new(),
                adjacent_volumes: vec![1],
            }],
            volumes: vec![1],
            edges: Vec::new(),
            vertices: Vec::new(),
        }
    }

    fn dummy_quality() -> fema_post::MeshQualityReport {
        fema_post::MeshQualityReport {
            n_nodes: 10,
            n_tets: 2,
            n_boundary_tris: 4,
            min_quality: 0.5,
            avg_quality: 0.8,
            min_jacobian_ratio: 0.7,
            histogram: [0; 10],
            n_poor: 0,
            n_inverted: 0,
            worst_elements: Vec::new(),
            warnings: Vec::new(),
        }
    }

    #[test]
    fn choose_stl_sets_file_case_name_and_resets_derived_state() {
        let dir = tempfile::tempdir().expect("tempdir");
        let stl = dir.path().join("Bracket Part.STL");
        std::fs::write(&stl, "solid fixture\nendsolid fixture\n").expect("write stl fixture");
        let mut state = fixture_state();
        state.geometry = Some(std::sync::Arc::new(dummy_geometry()));
        state.mesh = Some(std::sync::Arc::new(fema_core::Mesh::default()));
        state.quality = Some(dummy_quality());
        state.selection.faces.insert(1);
        state.probe_visibility.insert("probe".to_owned());
        state.streamline_cache.insert(7, Vec::new());
        state.view.display = DisplayMode::Result;
        state.imported_geometry_spec = Some(state.case.geometry.clone());
        state.geometry_import_error = Some("old error".to_owned());
        state.dirty = false;
        let version = state.scene_version;

        choose_geometry_file(&mut state, &stl).expect("choose stl");

        assert_eq!(
            state.case.geometry.file, stl,
            "unsaved cases store an absolute path"
        );
        assert_eq!(state.case.case.name, "Bracket_Part");
        assert!(state.dirty);
        assert!(
            state.scene_version > version,
            "choosing bumps scene_version"
        );
        assert!(state.geometry.is_none());
        assert!(state.mesh.is_none());
        assert!(state.quality.is_none());
        assert!(state.selection.faces.is_empty());
        assert!(state.probe_visibility.is_empty());
        assert!(state.streamline_cache.is_empty());
        assert_eq!(state.view.display, DisplayMode::Geometry);
        assert!(state.imported_geometry_spec.is_none());
        assert!(state.geometry_import_error.is_none());
        assert_eq!(state.tree_selection, TreeItem::Geometry);
        assert!(state.validation.is_some(), "live validation refreshed");
    }

    #[test]
    fn choose_non_stl_clears_stl_options_and_relativizes_to_case_dir() {
        let dir = tempfile::tempdir().expect("tempdir");
        let sub = dir.path().join("cad");
        std::fs::create_dir_all(&sub).expect("create cad dir");
        let step = sub.join("bracket.step");
        std::fs::write(&step, "fixture").expect("write step fixture");
        let mut state = fixture_state();
        state.case.geometry.stl_scale = Some(0.001);
        state.case.geometry.stl_feature_angle = Some(30.0);
        state.case_path = Some(dir.path().join("bracket.toml"));
        state.case.case.name = "keep_me".to_owned();

        choose_geometry_file(&mut state, &step).expect("choose step");

        assert_eq!(
            state.case.geometry.file,
            PathBuf::from("cad/bracket.step"),
            "saved cases store paths relative to the case directory"
        );
        assert_eq!(state.case.geometry.stl_scale, None);
        assert_eq!(state.case.geometry.stl_feature_angle, None);
        assert_eq!(state.case.case.name, "keep_me");
    }

    #[test]
    fn choose_geometry_rejects_unsupported_and_missing_files() {
        let dir = tempfile::tempdir().expect("tempdir");
        let unsupported = dir.path().join("part.obj");
        std::fs::write(&unsupported, "fixture").expect("write obj fixture");
        let mut state = fixture_state();
        let before = state.case.clone();
        assert!(choose_geometry_file(&mut state, &unsupported).is_err());
        assert!(choose_geometry_file(&mut state, &dir.path().join("part.stl")).is_err());
        assert_eq!(
            state.case, before,
            "rejected choices leave the case untouched"
        );
        assert!(!state.dirty);
    }

    #[test]
    fn stl_option_setters_mark_stale_clear_downstream_and_validate() {
        let mut state = fixture_state();
        state.case.geometry.file = PathBuf::from("part.stl");
        state.geometry = Some(std::sync::Arc::new(dummy_geometry()));
        state.imported_geometry_spec = Some(state.case.geometry.clone());
        state.mesh = Some(std::sync::Arc::new(fema_core::Mesh::default()));
        state.view.display = DisplayMode::Mesh;
        state.dirty = false;
        assert!(!geometry_settings_outdated(&state));

        assert!(set_stl_scale(&mut state, Some(0.001)));
        assert!(state.dirty);
        assert!(geometry_settings_outdated(&state));
        assert!(state.mesh.is_none(), "downstream mesh dropped");
        assert!(state.geometry.is_some(), "loaded model stays visible");
        assert_eq!(state.view.display, DisplayMode::Geometry);

        assert!(!set_stl_scale(&mut state, Some(0.0)));
        assert!(!set_stl_scale(&mut state, Some(f64::NAN)));
        assert!(!set_stl_scale(&mut state, Some(f64::INFINITY)));
        assert_eq!(state.case.geometry.stl_scale, Some(0.001));

        assert!(set_stl_feature_angle(&mut state, Some(30.0)));
        assert!(!set_stl_feature_angle(&mut state, Some(0.0)));
        assert!(!set_stl_feature_angle(&mut state, Some(200.0)));
        assert!(!set_stl_feature_angle(&mut state, Some(f64::NAN)));
        assert_eq!(state.case.geometry.stl_feature_angle, Some(30.0));
        assert!(set_stl_feature_angle(&mut state, None));
        assert_eq!(state.case.geometry.stl_feature_angle, None);

        // STL options round-trip through the case TOML.
        assert!(set_stl_feature_angle(&mut state, Some(30.0)));
        let toml = state.case.to_toml_string().expect("serialize case");
        let parsed = fema_core::case::Case::from_toml_str(&toml).expect("parse case");
        assert_eq!(parsed.geometry.stl_scale, Some(0.001));
        assert_eq!(parsed.geometry.stl_feature_angle, Some(30.0));
    }

    #[test]
    fn geometry_diagnostics_filter_geometry_paths_only() {
        let mut state = fixture_state();
        state.case.geometry.file = PathBuf::from("missing.step");
        state.case_path = Some(PathBuf::from("/tmp/fema-missing/case.toml"));
        crate::panels::materials::refresh_validation(&mut state);
        let diagnostics = geometry_diagnostics(&state);
        assert!(
            diagnostics
                .iter()
                .any(|diagnostic| diagnostic.path == "geometry.file"),
            "geometry diagnostics: {diagnostics:?}"
        );
        assert!(
            diagnostics
                .iter()
                .all(|diagnostic| diagnostic.path.starts_with("geometry")),
            "only geometry paths are returned"
        );
    }
}
