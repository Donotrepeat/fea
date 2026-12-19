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
//! | [`TreeItem::Geometry`] | read-only geometry summary |
//!
//! **Layout choice.** [`show`] is mounted by `app.rs` as a resizable
//! right-hand property panel *inside the central area* (immediately left of
//! the 3D viewport), so the model tree remains the far-right navigation
//! sidebar while the selected item's editor stays visible next to the model.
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

use egui::Ui;

use fema_core::case::Physics;

use crate::state::{AppState, TreeItem};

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

/// Read-only geometry property panel: file, bounding box, face/volume counts
/// and a shortcut to the mesh settings/import panel.
fn geometry_panel(ui: &mut Ui, state: &mut AppState) {
    ui.heading("Geometry");
    ui.add_space(4.0);
    ui.label(format!("File: {}", state.case.geometry.file.display()));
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
            ui.label(format!("Source: {}", geometry.source.display()));
        }
        None => {
            ui.label(
                egui::RichText::new("No geometry loaded yet.")
                    .weak()
                    .small(),
            );
        }
    }
    ui.add_space(4.0);
    if ui
        .button("Open mesh settings")
        .on_hover_text("Geometry import and mesh generation live in the Mesh panel.")
        .clicked()
    {
        state.tree_selection = TreeItem::Mesh;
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
}
