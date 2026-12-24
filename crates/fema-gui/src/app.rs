//! GUI application shell — task M4-01.
//!
//! [`FemaApp`] implements [`eframe::App`]; all document logic lives in the
//! free functions [`open_case`] / [`save_case_to`] operating on
//! [`AppState`](crate::state::AppState), so the open/save round trip is
//! testable without a running GUI or renderer.

use std::collections::BTreeSet;
use std::path::{Path, PathBuf};
use std::sync::Arc;

use glam::Vec2;
use tracing::{debug, info, warn};

use fema_core::Mesh;
use fema_core::ids::EntityTag;
use fema_core::progress::LogLevel;
use fema_geometry::GeometryModel;
use fema_post::viz::{Colormap, SkinMesh};

use crate::render::SceneData;
use crate::state::{AppState, DisplayMode, Selection, persist_recent_files, push_recent};
use crate::viewcube::CameraAnim;

/// Smallest frame delta the view-cube animation accepts [s]; larger deltas
/// (paused window, debugger stop) must not jump the animation.
const MAX_ANIM_DT: f32 = 0.1;

/// Persistent ids and width bounds of the shell's side panels. Shared with the
/// headless layout regression tests so the bounds they enforce are the real
/// ones.
const TREE_PANEL_ID: &str = "fema_sidebar";
const TREE_DEFAULT_WIDTH: f32 = 280.0;
const TREE_MIN_WIDTH: f32 = 220.0;
const TREE_MAX_WIDTH: f32 = 340.0;
const INSPECTOR_PANEL_ID: &str = "fema_inspector_panel";
const INSPECTOR_DEFAULT_WIDTH: f32 = 340.0;
const INSPECTOR_MIN_WIDTH: f32 = 300.0;
const INSPECTOR_MAX_WIDTH: f32 = 440.0;

/// Effective tree maximum width for a window: narrows on small windows so the
/// viewport keeps at least half of the width.
fn tree_max_width(window_width: f32) -> f32 {
    (window_width * 0.22).clamp(TREE_MIN_WIDTH, TREE_MAX_WIDTH)
}

/// Effective inspector maximum width for a window (shares the viewport-first
/// budget with [`tree_max_width`]).
fn inspector_max_width(window_width: f32) -> f32 {
    (window_width * 0.27).clamp(INSPECTOR_MIN_WIDTH, INSPECTOR_MAX_WIDTH)
}

/// Zoom sensitivity per point of wheel scroll: the distance scales by
/// `exp(-scroll_y * this)` (scroll up moves the camera in). A typical wheel
/// notch scrolls ~50 points, i.e. roughly ×0.78 per notch.
const ZOOM_PER_SCROLL_POINT: f32 = 0.005;

/// Per-frame scene bookkeeping (task M4-04): the selected faces already
/// incorporated into the built scene, the `scene_version` it was built for
/// and the built scene itself. A **selection** change bumps `scene_version`
/// once (see [`update_scene`]), so the cached version alone decides whether
/// the scene must be rebuilt.
///
/// M4-05 refactor of the M4-04 hover policy: a *hover* change is no longer a
/// scene change — the hovered face is highlighted by the renderer's overlay
/// ([`crate::render::hover_overlay`]), so `SceneState::selection` only
/// tracks the selected faces and hover transitions cost a tiny overlay
/// upload instead of a scene rebuild.
///
/// W8-11: the mesh-identity part of the build ([`SceneBase`]: skin
/// extraction, smooth normals, edge lines) is cached in
/// [`SceneState::base`] keyed by the `Arc<Mesh>`/`Arc<GeometryModel>`
/// sources, so a selection transition recomputes only the colors + flat
/// expansion ([`finish_scene`]) instead of the full O(mesh) extraction.
#[derive(Default)]
struct SceneState {
    /// The selected faces baked into [`SceneState::built`] (hover excluded,
    /// see the M4-05 policy note).
    selection: BTreeSet<EntityTag>,
    built: Option<(u64, SceneData)>,
    /// Cached mesh-identity base + the sources it was built from
    /// (compared with `Arc::ptr_eq`). `None` = no cached base (no sources
    /// yet, or the empty-skin case that always rebuilds).
    base: Option<CachedSceneBase>,
    /// CPU face picker over [`SceneState::built`] (task M4-05), rebuilt only
    /// when the scene rebuilds (`scene_version` bump) — never on hover or
    /// selection-only changes without a version bump.
    picker: Option<crate::picking::FacePicker>,
    /// The section plane baked into [`SceneState::built`] (task M4-08): a
    /// change bumps `scene_version` once, like a selection change.
    section: Option<crate::state::SectionPlane>,
    /// Whether the built scene uses the element-quality colors (task M4-09):
    /// toggling `ViewSettings::show_quality` changes the colors and bumps
    /// `scene_version` once. (`show_edges` only gates the renderer's draw of
    /// the line data, so it needs no rebuild.)
    quality_lit: bool,
    /// Display mode baked into the built scene (M4-18): result mode builds
    /// from the loaded results skin and overlays contours.
    display: DisplayMode,
    /// Loaded-results skin `Arc` baked into [`SceneState::base`] (identity).
    result_skin: Option<Arc<SkinMesh>>,
    /// Contour inputs baked into the built scene colors (M4-18): a change
    /// with the same scene source takes the fast color-only path.
    contour: Option<ContourKey>,
    /// `(animation active, factor bits)` baked into the current scene
    /// (M4-19): when animation is active the factor changes every frame and
    /// drives the positions-only fast path (or a full rebuild when other
    /// things changed too); toggling animate off stops it.
    animation: Option<(bool, u64)>,
    /// Hash key of the colored line overlay last pushed to the viewport
    /// (M4-20/M4-22 glyphs/streamlines/original wireframe).
    overlay_key: Option<u64>,
    /// Whether the camera has been fitted to the current scene content: the
    /// first build that installs content from nothing frames the model
    /// ([`Camera::fit_with_aspect`]); later rebuilds (selection, contour,
    /// animation) keep the user's camera. Reset when the scene empties
    /// (e.g. another case is opened) so the next install reframes.
    fitted: bool,
}

/// Contour color inputs baked into the built scene (M4-18).
#[derive(Debug, Clone, PartialEq)]
struct ContourKey {
    /// Selected field name.
    field: Option<String>,
    /// Selected component sentinel/index.
    component: usize,
    /// Auto range flag.
    auto_range: bool,
    /// Manual lower bound (bits, so NaN compares equal).
    min_bits: u64,
    /// Manual upper bound (bits).
    max_bits: u64,
    /// Colormap.
    colormap: Colormap,
    /// Number of bands.
    bands: usize,
    /// Loaded result step index.
    step: usize,
}

/// A cached [`SceneBase`] together with the sources it was built from.
struct CachedSceneBase {
    mesh: Option<Arc<Mesh>>,
    geometry: Option<Arc<GeometryModel>>,
    result_skin: Option<Arc<SkinMesh>>,
    base: crate::scene::SceneBase,
}

impl CachedSceneBase {
    /// Whether this cache still matches the state's current sources
    /// (identity of the `Arc`s on all slots; a same-shape mesh created
    /// fresh counts as a change — conservative and cheap).
    fn matches(
        &self,
        mesh: Option<&Arc<Mesh>>,
        geometry: Option<&Arc<GeometryModel>>,
        result_skin: Option<&Arc<SkinMesh>>,
    ) -> bool {
        fn same<T>(a: Option<&Arc<T>>, b: Option<&Arc<T>>) -> bool {
            match (a, b) {
                (Some(a), Some(b)) => Arc::ptr_eq(a, b),
                (None, None) => true,
                _ => false,
            }
        }
        same(self.mesh.as_ref(), mesh)
            && same(self.geometry.as_ref(), geometry)
            && same(self.result_skin.as_ref(), result_skin)
    }
}

/// The results skin currently used as the scene source (M4-18): only in
/// [`DisplayMode::Result`] with loaded results.
fn active_result_skin(state: &AppState) -> Option<Arc<SkinMesh>> {
    if state.view.display == DisplayMode::Result {
        state
            .results
            .as_ref()
            .map(|results| Arc::clone(&results.skin))
    } else {
        None
    }
}

/// Snapshot of the contour color inputs of `state`.
fn contour_key(state: &AppState) -> ContourKey {
    let contour = &state.view.contour;
    ContourKey {
        field: contour.field.clone(),
        component: contour.component,
        auto_range: contour.auto_range,
        min_bits: contour.min.to_bits(),
        max_bits: contour.max.to_bits(),
        colormap: contour.colormap,
        bands: contour.bands,
        step: state.results.as_ref().map_or(0, |results| results.step),
    }
}

/// Bumps `scene_version` unless an external caller (e.g. `select_field` /
/// `select_step`) has already bumped it since the last build (or there is no
/// built scene yet — the first build uploads at the current version).
fn bump_if_current(state: &mut AppState, scene: &SceneState) {
    if scene
        .built
        .as_ref()
        .is_some_and(|(version, _)| *version == state.scene_version)
    {
        state.touch_scene();
    }
}

/// The eframe application: owns the shared [`AppState`] (contracts §16) and
/// the offscreen 3D viewport (task M4-03, `render::Viewport` facade).
///
/// `fema gui` (task M4-26) launches it through [`run_with`], optionally with
/// a case pre-opened via [`FemaApp::with_case`].
pub struct FemaApp {
    /// Shared document/state operated on by all panels.
    pub state: AppState,
    /// Offscreen wgpu 3D renderer (task M4-03). All wgpu code lives behind
    /// this facade; the viewport renders only when camera / scene version /
    /// view settings / panel size change.
    viewport: crate::render::Viewport,
    /// View-cube camera animation currently in flight (task M4-06).
    ///
    /// Additive to §16: transient per-session interaction state, kept next
    /// to (not inside) `ViewSettings` because it is not a persisted setting.
    /// The animation is advanced and applied in `ui()` before the viewport
    /// renders, and dropped once it reaches its target.
    viewcube_anim: Option<CameraAnim>,
    /// Last window title sent to the viewport (avoids re-sending every frame).
    last_title: String,
    /// Scene build cache (task M4-04, see [`SceneState`]).
    scene: SceneState,
}

impl FemaApp {
    /// Creates the application with a fresh, untitled document.
    #[must_use]
    pub fn new() -> Self {
        let mut state = AppState::new();
        info!(recent_files = state.recent_files.len(), "FEMA GUI starting");
        // Welcome hint (M4-26): an empty document should tell the user how
        // to get started; the log panel is the visible surface at startup.
        state.push_log(
            LogLevel::Info,
            "app",
            "Welcome to FEMA — press Ctrl+O to open a case file",
        );
        Self {
            state,
            viewport: crate::render::Viewport::new(),
            viewcube_anim: None,
            last_title: String::new(),
            scene: SceneState::default(),
        }
    }

    /// Creates the application and opens `path` as the initial document
    /// (`fema gui case.toml`, task M4-26).
    ///
    /// "Load errors → dialog, not crash": a case that fails to load (missing
    /// file, parse error) does not abort the startup — the document stays
    /// empty and the error becomes an error line in the log panel (no dialog
    /// can be shown before the first frame).
    ///
    /// This constructor is **side-effect-free**: it does not persist the
    /// recent-files list (tests use it headlessly and must not touch the
    /// user's `~/.config/fema/gui.toml`). Persistence happens in [`run_with`]
    /// for the successful startup case, in the save paths, and on exit
    /// ([`eframe::App::save`]).
    #[must_use]
    pub fn with_case(path: &Path) -> Self {
        let mut app = Self::new();
        match open_case(&mut app.state, path) {
            Ok(()) => {}
            Err(err) => {
                warn!(path = %path.display(), error = %err, "opening the startup case failed");
                app.state.push_log(LogLevel::Error, "case", err.to_string());
            }
        }
        app
    }

    /// Shows an *open case* file dialog, parses the chosen TOML file and
    /// installs it as the current document.
    pub fn open_case_dialog(&mut self) {
        let Some(path) = rfd::FileDialog::new()
            .add_filter("FEMA case", &["toml"])
            .pick_file()
        else {
            debug!("open dialog cancelled");
            return;
        };
        if let Err(err) = open_case(&mut self.state, &path) {
            warn!(path = %path.display(), error = %err, "opening case failed");
            self.state
                .push_log(LogLevel::Error, "case", err.to_string());
        } else {
            persist_recent_files(&self.state);
        }
    }

    /// Saves the current document to its path, showing a *save as* dialog
    /// first when the document has no path yet.
    ///
    /// Before-save validation (M4-24): the report is stored in
    /// `state.validation` and shown in the Validation panel. Warnings (and a
    /// clean report) proceed; **errors block the save** and open a "Save
    /// anyway?" confirmation instead — saving anyway is allowed (it is the
    /// user's file) but never silent.
    pub fn save_case_dialog(&mut self) {
        // Every save attempt retires a pending "Save anyway?" confirmation:
        // otherwise a fix-then-Ctrl+S sequence would leave the stale dialog
        // open (and its "Save anyway" button would re-save the document).
        self.state.save_confirm = None;

        let path = match self.state.case_path.clone() {
            Some(path) => path,
            None => match self.pick_save_path() {
                Some(path) => path,
                None => return, // dialog cancelled; document stays dirty
            },
        };
        self.save_case_with_validation(path);
    }

    /// Runs the *save as* dialog unconditionally and saves to the chosen path
    /// through the same before-save validation gate as [`Self::save_case_dialog`].
    pub fn save_case_as_dialog(&mut self) {
        self.state.save_confirm = None;
        let Some(path) = self.pick_save_path() else {
            return;
        };
        self.save_case_with_validation(path);
    }

    /// Validates the document and either saves to `path` or offers the
    /// "Save anyway?" confirmation when validation has errors.
    fn save_case_with_validation(&mut self, path: PathBuf) {
        let report = crate::panels::validation::run_validation(&self.state);
        let decision = crate::panels::validation::save_decision(&report);
        self.state.validation = Some(report);
        match decision {
            crate::panels::validation::SaveDecision::Allow => self.save_now(&path),
            crate::panels::validation::SaveDecision::BlockWithOffer => {
                let (errors, warnings) = self.state.validation.as_ref().map_or((0, 0), |r| {
                    (r.errors().count(), r.diagnostics.len() - r.errors().count())
                });
                warn!(
                    path = %path.display(),
                    errors, warnings,
                    "save blocked by validation errors; offering to save anyway"
                );
                self.state.push_log(
                    LogLevel::Warn,
                    "case",
                    format!(
                        "save blocked: {errors} validation error(s), {warnings} warning(s) \
                         (see the Validation panel)"
                    ),
                );
                self.state.save_confirm = Some(path);
            }
        }
    }

    /// Saves without validation — the "Save anyway" confirmation path and the
    /// post-validation `Allow` path.
    fn save_now(&mut self, path: &Path) {
        if let Err(err) = save_case_to(&mut self.state, path) {
            warn!(path = %path.display(), error = %err, "saving case failed");
            self.state
                .push_log(LogLevel::Error, "case", err.to_string());
        } else {
            persist_recent_files(&self.state);
        }
    }

    /// Runs the *save as* dialog; returns the chosen (non-existent or
    /// `.toml`-suffixed) path, or `None` when the dialog is cancelled.
    fn pick_save_path(&self) -> Option<PathBuf> {
        let name = format!("{}.toml", self.state.case.case.name);
        rfd::FileDialog::new()
            .add_filter("FEMA case", &["toml"])
            .set_file_name(&name)
            .save_file()
    }

    /// Handles a pending viewport export action (M4-25) requested by the
    /// Results panel. Called after the central panel has uploaded the current
    /// scene and rendered the frame; the capture path then performs its own
    /// fresh overlay-free render from the renderer's current scene buffers.
    fn handle_export_request(&mut self) {
        match self.state.export_request.take() {
            Some(crate::state::ExportAction::SaveImage) => self.export_image_dialog(),
            Some(crate::state::ExportAction::UseInReport) => self.export_image_to_report(),
            None => {}
        }
    }

    /// "Export image…": captures the viewport, asks for a save path with the
    /// native dialog and writes the PNG. Dialog cancellation is silent.
    fn export_image_dialog(&mut self) {
        let png = match capture_current_viewport(&self.state, &self.viewport) {
            Ok(png) => png,
            Err(err) => {
                self.log_export_error(err);
                return;
            }
        };
        let default_name = crate::export::default_png_file_name(&self.state.case.case.name);
        let Some(mut path) = rfd::FileDialog::new()
            .add_filter("PNG image", &["png"])
            .set_file_name(&default_name)
            .save_file()
        else {
            debug!("viewport export dialog cancelled");
            return;
        };
        if path.extension().is_none() {
            path.set_extension("png");
        }
        match std::fs::write(&path, &png) {
            Ok(()) => {
                info!(path = %path.display(), "viewport image exported");
                self.state.push_log(
                    LogLevel::Info,
                    "export",
                    format!("exported viewport image to {}", path.display()),
                );
            }
            Err(err) => {
                warn!(path = %path.display(), error = %err, "writing viewport image failed");
                self.state.push_log(
                    LogLevel::Error,
                    "export",
                    format!("writing viewport image {}: {err}", path.display()),
                );
            }
        }
    }

    /// "Use in report": captures the viewport on the UI thread (the capture
    /// renders through the shared offscreen renderer), then starts a
    /// background [`JobKind::Report`](crate::jobs::JobKind::Report) job that
    /// writes the PNG into the loaded results directory's `report/images/`
    /// and regenerates the report — the Typst rendering never freezes the UI
    /// (it streams progress into the log panel and completes with a log line
    /// naming the regenerated report).
    fn export_image_to_report(&mut self) {
        let Some(results_dir) = self
            .state
            .results
            .as_ref()
            .map(|results| results.dir.clone())
        else {
            self.state.push_log(
                LogLevel::Error,
                "export",
                "load analysis results before using the viewport image in the report",
            );
            return;
        };
        let png = match capture_current_viewport(&self.state, &self.viewport) {
            Ok(png) => png,
            Err(err) => {
                self.log_export_error(err);
                return;
            }
        };
        if let Err(err) = crate::jobs::start_report_image(png, &results_dir, &mut self.state) {
            // Refusals (empty image, busy job slot) are user-facing strings.
            self.state.push_log(LogLevel::Warn, "export", err);
        }
    }

    /// Logs a viewport export failure to tracing and the log panel.
    fn log_export_error(&mut self, err: anyhow::Error) {
        warn!(error = %err, "viewport export failed");
        self.state.push_log(
            LogLevel::Error,
            "export",
            format!("viewport export failed: {err:#}"),
        );
    }

    /// Opens a recent case file from the toolbar menu and persists the
    /// updated recent list on success.
    fn open_recent_case(&mut self, path: &Path) {
        if let Err(err) = open_case(&mut self.state, path) {
            warn!(path = %path.display(), error = %err, "opening recent case failed");
            self.state
                .push_log(LogLevel::Error, "case", err.to_string());
        } else {
            persist_recent_files(&self.state);
        }
    }

    /// Renders the top toolbar: open/save, case name, validation chip,
    /// display-mode controls and the section-plane toggle.
    fn toolbar_ui(&mut self, ui: &mut egui::Ui) {
        ui.horizontal_wrapped(|ui| {
            if ui
                .button("Open…")
                .on_hover_text("Open a case file (Ctrl+O).")
                .clicked()
            {
                self.open_case_dialog();
            }
            let recent = self.state.recent_files.clone();
            ui.add_enabled_ui(!recent.is_empty(), |ui| {
                ui.menu_button("Recent", |ui| {
                    for path in recent {
                        if ui.button(path.display().to_string()).clicked() {
                            self.open_recent_case(&path);
                            ui.close();
                        }
                    }
                })
                .response
                .on_hover_text("Open a recently used case file.");
            });
            if ui
                .button("Save")
                .on_hover_text("Save the case file (Ctrl+S).")
                .clicked()
            {
                self.save_case_dialog();
            }
            if ui
                .button("Save As…")
                .on_hover_text("Save the case file to a new path.")
                .clicked()
            {
                self.save_case_as_dialog();
            }

            ui.separator();
            ui.label("Case name");
            let mut name = self.state.case.case.name.clone();
            if ui
                .add(egui::TextEdit::singleline(&mut name).desired_width(120.0))
                .changed()
            {
                self.state.case.case.name = name;
                self.state.dirty = true;
                crate::panels::materials::refresh_validation(&mut self.state);
            }

            ui.separator();
            let chip = {
                let report = self.state.validation.as_ref();
                let text = crate::panels::validation::chip_text(report);
                let (errors, warnings) = report.map_or((0, 0), crate::panels::validation::counts);
                let color = if errors > 0 {
                    egui::Color32::RED
                } else if warnings > 0 {
                    egui::Color32::YELLOW
                } else if report.is_some() {
                    egui::Color32::GREEN
                } else {
                    ui.visuals().text_color()
                };
                egui::RichText::new(text).color(color)
            };
            if ui
                .selectable_label(self.state.show_validation, chip)
                .on_hover_text(
                    "Show validation diagnostics and dependency status in the inspector.",
                )
                .clicked()
            {
                self.state.show_validation = !self.state.show_validation;
            }

            ui.separator();
            ui.label("View");
            let display = self.state.view.display;
            let can_mesh = self.state.mesh.is_some() || self.state.geometry.is_some();
            let can_result = self.state.results.is_some();
            if ui
                .selectable_label(display == DisplayMode::Geometry, "Geometry")
                .clicked()
            {
                self.state.view.display = DisplayMode::Geometry;
            }
            if ui
                .add_enabled(
                    can_mesh,
                    egui::Button::selectable(display == DisplayMode::Mesh, "Mesh"),
                )
                .on_disabled_hover_text("Import geometry or mesh first.")
                .clicked()
            {
                self.state.view.display = DisplayMode::Mesh;
            }
            if ui
                .add_enabled(
                    can_result,
                    egui::Button::selectable(display == DisplayMode::Result, "Result"),
                )
                .on_disabled_hover_text("Load results first.")
                .clicked()
            {
                self.state.view.display = DisplayMode::Result;
            }
            ui.checkbox(&mut self.state.view.show_edges, "Edges");
            ui.checkbox(&mut self.state.view.show_quality, "Quality");

            ui.separator();
            if ui
                .selectable_label(self.state.section_open, "Section")
                .on_hover_text("Show section-plane controls in the inspector.")
                .clicked()
            {
                self.state.section_open = !self.state.section_open;
                if self.state.section_open {
                    self.state.show_validation = false;
                }
            }
            if ui
                .selectable_label(self.state.log_open, "Log")
                .on_hover_text("Show or hide the log history drawer.")
                .clicked()
            {
                self.state.log_open = !self.state.log_open;
            }
        });
    }
}

impl Default for FemaApp {
    fn default() -> Self {
        Self::new()
    }
}

impl eframe::App for FemaApp {
    /// Non-UI per-frame work: background job events, keyboard shortcuts and
    /// the window title.
    fn logic(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        // Background jobs (M4-16): let workers wake the UI on events, drain
        // the channel into the shared state (single writer) and repaint on
        // events — plus a periodic tick while a job is active for the spinner.
        self.state.jobs.attach_repaint(ctx);
        if crate::jobs::poll(&mut self.state) {
            ctx.request_repaint();
        }
        if self.state.jobs.is_busy() {
            ctx.request_repaint_after(std::time::Duration::from_millis(100));
        }

        // Keyboard shortcuts: Ctrl+O open, Ctrl+S save, Ctrl+C cancel a job.
        let mut open = false;
        let mut save = false;
        let mut cancel_job = false;
        ctx.input(|input| {
            if input.modifiers.ctrl {
                open |= input.key_pressed(egui::Key::O);
                save |= input.key_pressed(egui::Key::S);
                cancel_job |= input.key_pressed(egui::Key::C);
            }
        });
        if open {
            self.open_case_dialog();
        }
        if save {
            self.save_case_dialog();
        }
        if cancel_job {
            self.state.jobs.cancel();
        }

        // Window title with a dirty marker; only re-send when it changed.
        let title = self.state.window_title();
        if title != self.last_title {
            ctx.send_viewport_cmd(egui::ViewportCommand::Title(title.clone()));
            self.last_title = title;
        }
    }

    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        // View-cube camera animation (M4-06): advance it with the smoothed
        // frame time and apply the interpolated camera before anything
        // renders. The camera change per frame also re-renders the viewport.
        let ctx = ui.ctx().clone();
        if let Some(anim) = &mut self.viewcube_anim {
            anim.advance(ctx.input(|input| input.stable_dt.min(MAX_ANIM_DT)));
            self.state.view.camera = anim.current();
            if anim.is_done() {
                self.viewcube_anim = None; // camera is exactly at the target
            }
        }
        // While an animation is in flight egui must be asked for more frames:
        // without this it only repaints on interaction and a still mouse
        // freezes the camera mid-flight (the per-frame camera change then
        // re-renders the viewport through the RenderSignature path).
        if animation_needs_frames(self.viewcube_anim.as_ref()) {
            ctx.request_repaint();
        }
        // M4-19: mode-shape animation requests continuous frames while active
        // and stops as soon as the animate flag is toggled off.
        if crate::panels::results::deformation_animation_active(&self.state) {
            ctx.request_repaint();
        }

        // Top toolbar: open/save, case name, validation status, display and
        // section toggles. Kept outside the viewport so all panels stay
        // top-level siblings and never nest.
        let window_width = ui.available_width();
        egui::Panel::top("fema_toolbar").show(ui, |ui| self.toolbar_ui(ui));

        // Bottom strip/drawer: job progress, Cancel, toast and log history.
        // Collapsed by default (opens automatically on errors via push_log).
        let log_open = self.state.log_open;
        egui::Panel::bottom("fema_log_panel")
            .resizable(log_open)
            .default_size(if log_open { 180.0 } else { 36.0 })
            .size_range(if log_open { 120.0..=320.0 } else { 32.0..=44.0 })
            .show(ui, |ui| {
                ui.set_max_width(ui.available_width());
                crate::panels::log::show(ui, &mut self.state);
            });

        // Left sidebar: bounded, scrollable model tree.
        let selection_before = self.state.tree_selection.clone();
        egui::Panel::left(TREE_PANEL_ID)
            .resizable(true)
            .default_size(TREE_DEFAULT_WIDTH.min(tree_max_width(window_width)))
            .size_range(TREE_MIN_WIDTH..=tree_max_width(window_width))
            .show(ui, |ui| {
                ui.set_max_width(ui.available_width());
                crate::panels::tree::show(ui, &mut self.state);
            });
        if self.state.tree_selection != selection_before {
            self.state.show_validation = false;
        }

        // Right inspector: bounded panel hosting validation, optional section
        // controls and the tree-selection-driven property editor.
        egui::Panel::right(INSPECTOR_PANEL_ID)
            .resizable(true)
            .default_size(INSPECTOR_DEFAULT_WIDTH.min(inspector_max_width(window_width)))
            .size_range(INSPECTOR_MIN_WIDTH..=inspector_max_width(window_width))
            .show(ui, |ui| inspector_content(ui, &mut self.state));

        // Central viewport only (no nested panels): the offscreen wgpu render
        // (M4-03) shown as an egui image. The GPU work happens inside
        // `Viewport::render` only when something changed; egui just repaints
        // the texture otherwise.
        let state = &mut self.state;
        let viewport = &mut self.viewport;
        let anim = &mut self.viewcube_anim;
        let scene = &mut self.scene;
        egui::CentralPanel::default().show(ui, |ui| {
            show_viewport(ui, state, viewport, anim, scene);
        });

        // Viewport export actions (M4-25): handled after the central panel
        // (including the viewport) has uploaded this frame's scene. The export
        // path performs a fresh overlay-free capture render, so hover state
        // updated after `show_viewport`'s render and the on-screen overlays do
        // not leak into the PNG.
        if self.state.export_request.is_some() {
            self.handle_export_request();
            ui.ctx().request_repaint();
        }

        // "Save anyway?" confirmation (M4-24): shown while a save is blocked
        // by validation errors. The simple two-step variant of a modal — a
        // fixed window with two buttons driven by `state.save_confirm`.
        if let Some(path) = self.state.save_confirm.clone() {
            let (errors, warnings) = self.state.validation.as_ref().map_or((0, 0), |r| {
                (r.errors().count(), r.diagnostics.len() - r.errors().count())
            });
            egui::Window::new("Save anyway?")
                .collapsible(false)
                .resizable(false)
                .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
                .show(ui.ctx(), |ui| {
                    ui.label(format!(
                        "The case has {errors} validation error(s) and {warnings} warning(s)."
                    ));
                    ui.add_space(4.0);
                    ui.label(
                        "Saving anyway writes the file as-is (it is your file), but the \
                         analysis may not run. The details are in the Validation panel.",
                    );
                    ui.add_space(8.0);
                    ui.horizontal(|ui| {
                        if ui.button("Save anyway").clicked() {
                            self.state.save_confirm = None;
                            self.save_now(&path);
                        }
                        if ui.button("Cancel").clicked() {
                            self.state.save_confirm = None;
                        }
                    });
                });
        }
    }

    /// Persists the recent-files list when the application exits.
    fn save(&mut self, _storage: &mut dyn eframe::Storage) {
        persist_recent_files(&self.state);
    }
}

/// Draws the central 3D viewport: the offscreen wgpu image, or a placeholder
/// when the renderer is unavailable / the panel is degenerate (task M4-03),
/// plus the view-cube overlay (M4-06).
fn show_viewport(
    ui: &mut egui::Ui,
    state: &mut AppState,
    viewport: &mut crate::render::Viewport,
    anim: &mut Option<CameraAnim>,
    scene: &mut SceneState,
) {
    let ctx = ui.ctx().clone();
    let rect = ui.available_rect_before_wrap();
    let pixels_per_point = ctx.pixels_per_point();
    // Physical pixel size of the panel (surface-aware rendering).
    let size = [
        (rect.width() * pixels_per_point).round().max(0.0) as u32,
        (rect.height() * pixels_per_point).round().max(0.0) as u32,
    ];

    // Build / rebuild the scene when needed and offer it to the viewport
    // (task M4-04; `Viewport::upload` skips already-uploaded versions).
    let time = ctx.input(|input| input.time);
    // Viewport aspect (width / height) for camera fitting; degenerate sizes
    // fall back to square.
    let aspect = if size[0] > 0 && size[1] > 0 {
        size[0] as f32 / size[1] as f32
    } else {
        1.0
    };
    update_scene_at(state, viewport, scene, time, aspect);

    let texture = if size[0] > 0 && size[1] > 0 {
        viewport.render(&ctx, &state.view.camera, &state.view, size)
    } else {
        viewport.texture_id()
    };

    match texture {
        Some(id) => {
            // 1:1 display: the texture size in points is the physical size
            // divided by the pixels-per-point scale.
            let display_size = egui::Vec2::new(
                size[0] as f32 / pixels_per_point,
                size[1] as f32 / pixels_per_point,
            );
            // Click-and-drag-sensing image (M4-05 + camera navigation): the
            // response carries the viewport's hover/click state for face
            // picking and the drag state for orbit/pan; the view-cube
            // widgets drawn afterwards sit on top and win the hit-test over
            // it. A press that turns into a drag navigates the camera and no
            // longer registers as a click (egui cancels clicks that drag),
            // so selection and navigation stay disjoint.
            let response = ui.add(
                egui::Image::from_texture((id, display_size)).sense(egui::Sense::click_and_drag()),
            );
            let image_rect = response.rect;

            // View-cube overlay (M4-06) on top of the rendered image, anchored
            // to the viewport image (not the central panel) so it never paints
            // over the inspector. A clicked face returns the animation to
            // store.
            let has_content = scene
                .built
                .as_ref()
                .is_some_and(|(_, data)| !data.positions.is_empty());
            let camera = state.view.camera;
            if has_content
                && let Some(requested) = crate::viewcube::draw(ui, &camera, anim, image_rect)
            {
                *anim = Some(requested);
            }

            // Face picking (M4-05): hover + click/shift-click selection.
            // Called after the view cube so the view cube's widgets have
            // registered their responses for this frame's hit-test; the
            // image response's rect is exactly the displayed texture.
            viewport_interaction(
                &ctx,
                state,
                scene,
                &response,
                image_rect,
                size,
                pixels_per_point,
            );

            // Hover overlay refresh (M4-05): after the interaction so a new
            // hover state reaches the renderer on the next repaint.
            update_hover(state, viewport, scene);

            // Contour color legend overlay (M4-18): color bar + ticks,
            // clickable to toggle auto/manual range, with manual range
            // controls. Painted in a foreground egui area after the view
            // cube so it neither steals viewport drags nor hides the cube.
            crate::panels::results::legend_overlay(&ctx, state, image_rect);

            // Empty-document call to action, centered over the viewport image.
            if state.geometry.is_none() && state.mesh.is_none() && state.results.is_none() {
                empty_viewport_cta(&ctx, image_rect, state);
            }
        }
        None => {
            ui.centered_and_justified(|ui| {
                ui.vertical_centered(|ui| {
                    ui.heading("no 3D viewport");
                    ui.add_space(8.0);
                    ui.label(
                        "The 3D renderer is not available on this machine \
                         (no usable GPU/wgpu adapter was found).",
                    );
                });
            });
        }
    }
}

/// Inspector body: validation, optional section controls, or the selected
/// item's editor, scrolling vertically and constrained to the panel width.
fn inspector_content(ui: &mut egui::Ui, state: &mut AppState) {
    ui.set_max_width(ui.available_width());
    ui.style_mut().wrap_mode = Some(egui::TextWrapMode::Wrap);
    egui::ScrollArea::vertical()
        .auto_shrink(false)
        .show(ui, |ui| {
            ui.set_max_width(ui.available_width());
            if state.show_validation {
                crate::panels::validation::show(ui, state);
            } else {
                if state.section_open {
                    crate::section::show_controls(ui, state);
                    ui.separator();
                }
                crate::panels::properties::show(ui, state);
            }
        });
}

/// Overlay call to action shown on an empty document: lets the user pick a
/// geometry file without hunting through the inspector first.
fn empty_viewport_cta(ctx: &egui::Context, viewport_rect: egui::Rect, state: &mut AppState) {
    let mut choose = false;
    egui::Area::new(egui::Id::unique("fema_empty_viewport_cta"))
        .order(egui::Order::Foreground)
        .pivot(egui::Align2::CENTER_CENTER)
        .fixed_pos(viewport_rect.center())
        .movable(false)
        .show(ctx, |ui| {
            egui::Frame::popup(ui.style()).show(ui, |ui| {
                ui.set_max_width(320.0);
                ui.vertical_centered(|ui| {
                    ui.strong("No geometry loaded");
                    ui.label(
                        egui::RichText::new("Choose a STEP, STL or MSH file to get started.")
                            .small()
                            .weak(),
                    );
                    if ui
                        .button("Choose geometry…")
                        .on_hover_text("Pick a STEP (.step/.stp), STL or MSH geometry file.")
                        .clicked()
                    {
                        choose = true;
                    }
                });
            });
        });
    if choose {
        crate::panels::properties::choose_geometry_dialog(state);
    }
}

/// Builds / rebuilds the scene when needed and offers it to the viewport
/// (task M4-04 call site, refactored by task M4-05).
///
/// Rebuild policy: a **selection** change is a scene change — like the
/// step/field selections of M4-03, it bumps `scene_version` once
/// ([`AppState::touch_scene`]) so the renderer re-uploads. The scene is then
/// rebuilt exactly when `scene_version` changed since the last build
/// ([`SceneState::built`]) and handed to `Viewport::upload`, whose
/// `UploadTracker` skips already-uploaded versions. Selection comparisons
/// are cheap (`BTreeSet<EntityTag>` equality), so this runs every frame.
///
/// M4-05 (hover policy refactor of M4-04): a *hover* change is **not** a
/// scene change. The scene is always built hover-neutral (`hovered_face`
/// masked out) and the hovered face is highlighted by the renderer's
/// overlay (`Viewport::set_hover`, see [`update_hover`]) — a hover
/// transition costs a tiny overlay upload, no scene rebuild/re-upload.
///
/// The CPU [`FacePicker`] is rebuilt here too — only when the scene
/// rebuilds (version bump), matching the "BVH rebuilt on scene_version bump
/// only" requirement.
///
/// W8-11: the rebuild reuses [`SceneState::base`] when the mesh/geometry
/// sources are unchanged (identity via `Arc::ptr_eq`), so a selection
/// transition pays only for the color expansion, not the O(mesh) skin
/// extraction.
///
/// Camera framing: the first build that installs content into an empty scene
/// fits the camera to the built scene's bounds
/// ([`Camera::fit_with_aspect`](crate::camera::Camera::fit_with_aspect) with
/// the caller's viewport aspect); later rebuilds keep the user's camera, and
/// an emptied scene (e.g. another case opened) re-arms the fit.
#[cfg(test)]
fn update_scene(
    state: &mut AppState,
    viewport: &mut crate::render::Viewport,
    scene: &mut SceneState,
) {
    update_scene_at(state, viewport, scene, 0.0, 1.0);
}

/// Hash key of the colored line overlay inputs (M4-20/M4-22).
///
/// Includes the result-set/skin **identity** (Arc pointers, W10-4) in
/// addition to the results directory and step: re-running into the same
/// results directory installs fresh `Arc<ResultSet>`/`Arc<SkinMesh>`
/// instances, so the key changes even though `dir`/`step`/settings are
/// unchanged and [`crate::render::Viewport::set_overlay_lines`] re-uploads
/// the GPU overlay instead of reusing stale glyphs/streamlines.
fn overlay_key(state: &AppState) -> u64 {
    use std::hash::{Hash, Hasher};

    let mut hasher = std::collections::hash_map::DefaultHasher::new();
    match state.results.as_ref() {
        Some(results) => {
            results.step.hash(&mut hasher);
            results.dir.hash(&mut hasher);
            (Arc::as_ptr(&results.set) as usize).hash(&mut hasher);
            (Arc::as_ptr(&results.skin) as usize).hash(&mut hasher);
        }
        None => {
            0_usize.hash(&mut hasher);
        }
    }
    state.view.show_original.hash(&mut hasher);
    if let Some(vectors) = state.view.vectors.as_ref() {
        true.hash(&mut hasher);
        vectors.field.hash(&mut hasher);
        vectors.density.hash(&mut hasher);
        vectors.scale.to_bits().hash(&mut hasher);
        let mode = match vectors.color_mode {
            crate::state::VectorColorMode::Solid => 0_u8,
            crate::state::VectorColorMode::Magnitude => 1_u8,
        };
        mode.hash(&mut hasher);
        crate::panels::results::colormap_tag(vectors.colormap).hash(&mut hasher);
    } else {
        false.hash(&mut hasher);
    }
    if state.view.streamlines.is_some() {
        true.hash(&mut hasher);
        crate::streamlines_view::streamline_cache_key(state)
            .unwrap_or(0)
            .hash(&mut hasher);
    } else {
        false.hash(&mut hasher);
    }
    state.case.groups.iter().for_each(|(name, def)| {
        name.hash(&mut hasher);
        def.faces.hash(&mut hasher);
    });
    hasher.finish()
}

fn update_scene_at(
    state: &mut AppState,
    viewport: &mut crate::render::Viewport,
    scene: &mut SceneState,
    time: f64,
    aspect: f32,
) {
    let mut structural = false;
    if state.selection.faces != scene.selection {
        debug!(
            faces = state.selection.faces.len(),
            "selection changed; bumping the scene"
        );
        state.touch_scene();
        scene.selection = state.selection.faces.clone();
        structural = true;
    }
    // M4-08: a section-plane change is a scene change too (one bump).
    if state.view.section != scene.section {
        state.touch_scene();
        scene.section = state.view.section;
        structural = true;
    }
    // M4-09: toggling the quality view changes the scene colors.
    if state.view.show_quality != scene.quality_lit {
        state.touch_scene();
        scene.quality_lit = state.view.show_quality;
        structural = true;
    }
    // M4-18: result mode builds the scene from the loaded results skin
    // instead of the mesh/geometry source. A source/display switch is a
    // structural scene change (one bump unless a caller already bumped).
    let result_skin = active_result_skin(state);
    let same_result_skin = match (&scene.result_skin, &result_skin) {
        (Some(a), Some(b)) => Arc::ptr_eq(a, b),
        (None, None) => true,
        _ => false,
    };
    if scene.display != state.view.display || !same_result_skin {
        bump_if_current(state, scene);
        scene.display = state.view.display;
        scene.result_skin = result_skin.clone();
        structural = true;
    }

    let now_key = contour_key(state);
    let contour_changed = scene.contour.as_ref() != Some(&now_key);
    let result_display = state.view.display == DisplayMode::Result;

    // Cache check (W8-11), hoisted so the animation fast path below can
    // gate on it too: the cached base matches when the sources did not
    // change.
    let base_matches = scene.base.as_ref().is_some_and(|cached| {
        if result_skin.is_some() {
            cached.matches(None, None, result_skin.as_ref())
        } else {
            cached.matches(state.mesh.as_ref(), state.geometry.as_ref(), None)
        }
    });

    // M4-19: deformation/animation state. While animating, the phase factor
    // changes every frame and must update the deformed scene (fast path
    // below when nothing else changed, full rebuild otherwise); toggling
    // animate off changes back to the static factor and stops the loop.
    let animation_active = crate::panels::results::deformation_animation_active(state);
    let animation_factor = crate::panels::results::deform_factor_for_state(state, time);
    let animation_state = (animation_active, animation_factor.to_bits());
    let animation_changed = match scene.animation {
        None => {
            scene.animation = Some(animation_state);
            false
        }
        Some(previous) => previous != animation_state,
    };
    if animation_changed {
        scene.animation = Some(animation_state);
        // M4-19 positions-only fast path: while ONLY the animation phase
        // changed (same sources and view settings, no contour edit, no
        // enabled section plane, built scene current), the full rebuild is
        // unnecessary — `apply_deformation_to_scene` overwrites the built
        // scene's positions/normals/line positions with the new phase's
        // deformed positions (byte-identical to what a full rebuild would
        // produce, same function), and the renderer rewrites its existing
        // geometry/line buffers in place: no flat expansion, no GPU buffer
        // re-creation, no full scene upload. The picker BVH is deliberately
        // NOT rebuilt (that is the expensive part); picking/hover against
        // the last full rebuild's BVH during the animation is acceptable.
        // Toggling the animation off fails the `animation_active` gate, so
        // the stop always takes the full rebuild path once (fresh BVH,
        // fresh upload) and nothing stale persists.
        if animation_active
            && !structural
            && !contour_changed
            && result_display
            && state
                .view
                .section
                .as_ref()
                .is_none_or(|section| !section.enabled)
            && let Some(deformed) = crate::panels::results::deformed_skin_positions(state, time)
            && let Some(cached) = scene.base.as_ref()
            && base_matches
            && let Some((version, data)) = scene.built.as_mut()
            && *version == state.scene_version
        {
            // The built scene is current (gate above), so this bump mirrors
            // `bump_if_current` exactly-once semantics.
            state.touch_scene();
            crate::scene::apply_deformation_to_scene(data, &cached.base.skin, &deformed);
            *version = state.scene_version;
            if viewport.update_positions_for_version(state.scene_version, data) {
                return;
            }
            // No matching uploaded buffers (e.g. nothing uploaded yet): fall
            // through to the full rebuild at the version just bumped.
        } else {
            bump_if_current(state, scene);
        }
    }

    // M4-18 fast color path: only contour colors changed while the scene
    // source is unchanged (range/colormap/component edits, or field/step
    // selections that bumped scene_version above): recompute vertex colors
    // and rewrite only the renderer's color buffer — no rebuild, no full
    // scene upload. Section-clipped scenes need the clipping re-run, so they
    // take the rebuild path below. A simultaneous animation phase change
    // also needs new positions, so that combination takes the rebuild path.
    if !structural
        && !animation_changed
        && contour_changed
        && result_display
        && state
            .view
            .section
            .as_ref()
            .is_none_or(|section| !section.enabled)
        && let Some(vertex_colors) = crate::panels::results::active_contour_colors(state)
        && let Some(cached) = scene.base.as_ref()
    {
        let colors = crate::scene::contour_scene_colors(
            &cached.base.skin,
            &vertex_colors,
            &state.selection.faces,
        );
        let capture_colors = (!state.selection.faces.is_empty()).then(|| {
            crate::scene::contour_scene_colors(&cached.base.skin, &vertex_colors, &BTreeSet::new())
        });
        if let Some((version, data)) = scene.built.as_mut()
            && colors.len() == data.colors.len()
            && viewport.update_colors_for_version_with_capture(
                state.scene_version,
                &colors,
                capture_colors.as_deref(),
            )
        {
            data.colors.clone_from_slice(&colors);
            data.capture_colors = capture_colors;
            *version = state.scene_version;
            scene.contour = Some(now_key.clone());
            return;
        }
    }

    let built_current = scene
        .built
        .as_ref()
        .is_some_and(|(version, _)| *version == state.scene_version);
    let contour_rebuild = contour_changed && result_display;
    // A contour rebuild without an existing version bump must still reach
    // the renderer through the normal upload path.
    if contour_rebuild && built_current && !structural {
        state.touch_scene();
    }
    let needs_rebuild = structural || !built_current || contour_rebuild || animation_changed;
    if needs_rebuild {
        // Camera-fit bookkeeping: whether the previously built scene had no
        // content (none built yet, or the empty scene).
        let previously_empty = scene
            .built
            .as_ref()
            .is_none_or(|(_, data)| data.positions.is_empty());
        // Cache check (W8-11): keep the base when the sources did not change
        // (computed above, before the animation fast path).
        if !base_matches {
            let base = match &result_skin {
                Some(skin) => crate::scene::scene_base_from_skin((**skin).clone()),
                None => crate::scene::scene_base(state.mesh.as_deref(), state.geometry.as_deref()),
            };
            scene.base = base.map(|base| CachedSceneBase {
                mesh: if result_skin.is_some() {
                    None
                } else {
                    state.mesh.clone()
                },
                geometry: if result_skin.is_some() {
                    None
                } else {
                    state.geometry.clone()
                },
                result_skin: result_skin.clone(),
                base,
            });
        }
        // Hover-neutral selection: the hovered face is rendered by the
        // overlay, never baked into the scene colors (M4-05 policy).
        let selection = Selection {
            faces: state.selection.faces.clone(),
            hovered_face: None,
        };
        // M5-19: unstructured CFD result skins carry `tri_face = patch index
        // + 1`; use the patch names as synthetic groups so every boundary
        // patch gets its own palette color (case groups reference CAD face
        // tags, not patch indices).
        let patch_groups = if result_display {
            match state.results.as_ref().map(|results| &results.set.mesh) {
                Some(fema_post::results::ResultMesh::Unstructured { patches, .. }) => {
                    Some(crate::scene::unstructured_patch_groups(patches))
                }
                _ => None,
            }
        } else {
            None
        };
        let groups = patch_groups.as_ref().unwrap_or(&state.case.groups);
        let mut data = match scene.base.as_ref() {
            Some(cached) => {
                crate::scene::finish_scene_with_view(&cached.base, &selection, groups, &state.view)
            }
            None => SceneData::empty(),
        };
        // M4-18: contour colors from the selected result field/step replace
        // the group/quality face colors on the result skin. Selected faces
        // keep the selection highlight via `contour_scene_colors`.
        if result_display
            && let Some(vertex_colors) = crate::panels::results::active_contour_colors(state)
            && let Some(cached) = scene.base.as_ref()
        {
            let colors = crate::scene::contour_scene_colors(
                &cached.base.skin,
                &vertex_colors,
                &state.selection.faces,
            );
            if colors.len() == data.colors.len() {
                data.colors = colors;
                data.capture_colors = (!state.selection.faces.is_empty()).then(|| {
                    crate::scene::contour_scene_colors(
                        &cached.base.skin,
                        &vertex_colors,
                        &BTreeSet::new(),
                    )
                });
            }
        }
        // M4-19: exaggerated deformed shape / mode animation transforms the
        // flat scene vertices (and wireframe) from the active nodal
        // displacement field sampled at skin vertices.
        if result_display
            && let Some(deformed) = crate::panels::results::deformed_skin_positions(state, time)
            && let Some(cached) = scene.base.as_ref()
        {
            crate::scene::apply_deformation_to_scene(&mut data, &cached.base.skin, &deformed);
        }
        // M4-08: clip the scene against the active section plane (no-op for
        // a disabled / absent plane); the picker below is built from the
        // clipped scene, so culled faces cannot be picked.
        let bounds = data.bounds;
        let now_empty = data.positions.is_empty();
        crate::section::apply_section(&mut data, &state.view.section, &bounds);
        // BVH rebuilt on scene_version bump only (task M4-05).
        scene.picker = Some(crate::picking::FacePicker::new(&data));
        // Frame the model once when content appears from nothing (mesh,
        // geometry or results skin installed by a finished job): the camera
        // must adapt to the model size instead of sitting at the hard-coded
        // default distance. Later rebuilds (selection/contour/animation)
        // keep the user's camera; an emptied scene re-arms the fit.
        if now_empty {
            scene.fitted = false;
        } else if previously_empty && !scene.fitted {
            state.view.camera.fit_with_aspect(&bounds, aspect);
            scene.fitted = true;
        }
        scene.built = Some((state.scene_version, data));
        scene.contour = Some(now_key);
    } else if contour_changed {
        scene.contour = Some(now_key);
    }
    if let Some((_, data)) = scene.built.as_ref() {
        viewport.upload(state.scene_version, data);
    }

    // M4-20/M4-22/M4-19: colored line overlay (vector glyphs, streamlines,
    // optional original undeformed wireframe). Rebuilt only when its input
    // key changes; the viewport skips unchanged uploads too.
    let overlay_key = overlay_key(state);
    if scene.overlay_key != Some(overlay_key) || needs_rebuild {
        let mut parts = Vec::new();
        if let Some(glyphs) = crate::glyphs::active_vector_glyphs(state) {
            parts.push(glyphs);
        }
        if let Some(glyphs) = crate::streamlines_view::active_streamline_glyphs(state) {
            parts.push(glyphs);
        }
        if state.view.show_original
            && result_display
            && crate::panels::results::deformed_skin_positions(state, time).is_some()
            && let Some(cached) = scene.base.as_ref()
        {
            let (line_vertices, indices) = &cached.base.lines;
            if !indices.is_empty() {
                parts.push(crate::glyphs::GlyphData {
                    line_vertices: line_vertices.clone(),
                    indices: indices.clone(),
                    colors: vec![[130, 150, 180]; line_vertices.len()],
                });
            }
        }
        let merged = if parts.is_empty() {
            None
        } else {
            let merged = crate::glyphs::merge_glyph_data(&parts);
            (!merged.is_empty()).then_some(merged)
        };
        viewport.set_overlay_lines(overlay_key, merged.as_ref());
        scene.overlay_key = Some(overlay_key);
    }
}

/// Updates the hover overlay after the pointer interaction: derives the
/// hovered face target from [`AppState::selection`] and the built scene and
/// hands it to `Viewport::set_hover` (task M4-05).
///
/// Policy: a hovered face is highlighted only when it exists in the built
/// scene and is **not selected** (selected faces keep their selection
/// color, matching the pre-M4-05 `build_scene` behavior where selection
/// overrode hover).
fn update_hover(state: &AppState, viewport: &mut crate::render::Viewport, scene: &SceneState) {
    let data = scene.built.as_ref().map(|(_, data)| data);
    let face = hover_target(state, data);
    let overlay =
        face.and_then(|face| data.and_then(|data| crate::render::hover_overlay(data, face)));
    viewport.set_hover(state.scene_version, overlay);
}

/// The face the hover overlay should highlight: the hovered face when it
/// exists in the built scene and is not selected; `None` otherwise (clears
/// the overlay). Pure helper, unit-tested headlessly.
#[must_use]
fn hover_target(state: &AppState, data: Option<&SceneData>) -> Option<EntityTag> {
    let face = state.selection.hovered_face?;
    if state.selection.faces.contains(&face) {
        return None; // selection color wins over hover (M4-04 behaviour kept)
    }
    if data.is_some_and(|data| data.face_ranges.contains_key(&face)) {
        Some(face)
    } else {
        None
    }
}

/// Viewport pointer interaction (task M4-05 + camera navigation): hover →
/// `hovered_face` (without touching `scene_version`) and click /
/// shift-click → `selection.faces` via [`crate::picking::apply_click`];
/// primary-button drag → [`Camera::orbit`] (turntable), middle/secondary
/// drag → [`Camera::pan`], wheel scroll → [`Camera::zoom`], double-click →
/// explicit "frame model" fit.
///
/// Navigation conventions (the "grab the model" feel that matches the view
/// cube's animation): dragging right spins the model right (the camera
/// orbits left), dragging down tips the model's top towards the viewer (the
/// camera rises), and scrolling up zooms in. A press that turns into a drag
/// is no longer a click (egui cancels dragged clicks), so selection and
/// navigation stay disjoint.
///
/// `response` is the viewport image's widget response (the view-cube
/// overlay widgets are created after it, so they win the hover/click
/// hit-test over the viewport). `rect`/`size` are the rendered image's
/// rectangle in points and its physical-pixel size; `pixels_per_point`
/// converts the pointer position into the physical-pixel screen space
/// `Camera::ray_through` and the renderer work in.
fn viewport_interaction(
    ctx: &egui::Context,
    state: &mut AppState,
    scene: &SceneState,
    response: &egui::Response,
    rect: egui::Rect,
    size: [u32; 2],
    pixels_per_point: f32,
) {
    // A drag that started on the image keeps the camera navigating even
    // while the pointer passes over an overlay (egui keeps the drag owned by
    // the image, but `hovered()` follows the pointer).
    let dragging = response.dragged_by(egui::PointerButton::Primary)
        || response.dragged_by(egui::PointerButton::Middle)
        || response.dragged_by(egui::PointerButton::Secondary);
    if !response.hovered() && !dragging {
        // Pointer left the viewport (or is over the view cube): clear.
        if state.selection.hovered_face.is_some() {
            state.selection.hovered_face = None;
        }
        return;
    }

    // Camera navigation (M4-02 wiring): deltas are converted from points to
    // the renderer's physical-pixel space, and the camera change re-renders
    // the viewport through the existing RenderSignature path.
    let viewport_px = Vec2::new(size[0] as f32, size[1] as f32);
    let orbit_drag = if response.dragged_by(egui::PointerButton::Primary) {
        to_physical_px(response.drag_delta(), pixels_per_point)
    } else {
        Vec2::ZERO
    };
    let pan_drag = if response.dragged_by(egui::PointerButton::Middle)
        || response.dragged_by(egui::PointerButton::Secondary)
    {
        to_physical_px(response.drag_delta(), pixels_per_point)
    } else {
        Vec2::ZERO
    };
    // Wheel zoom only while actually hovering the viewport; overlays (view
    // cube, legend) own their pointer when hovered.
    let scroll_y = if response.hovered() {
        ctx.input(|input| input.smooth_scroll_delta.y)
    } else {
        0.0
    };
    apply_camera_input(
        &mut state.view.camera,
        orbit_drag,
        pan_drag,
        scroll_y,
        viewport_px,
    );

    // Explicit "frame model" affordance: double-click refits the camera to
    // the built scene (a drag never double-clicks, so this cannot fight the
    // orbit; a double-click on empty space just refits).
    if response.double_clicked()
        && let Some((_, data)) = scene.built.as_ref()
        && !data.positions.is_empty()
    {
        let aspect = if size[1] > 0 {
            size[0] as f32 / size[1] as f32
        } else {
            1.0
        };
        state.view.camera.fit_with_aspect(&data.bounds, aspect);
    }

    // Face picking (M4-05) needs a hover position and a built picker.
    let Some(pointer) = response.hover_pos() else {
        return;
    };
    let Some(picker) = scene.picker.as_ref() else {
        return;
    };
    // Screen point in physical pixels (the renderer's coordinate space).
    let offset = pointer - rect.min;
    let screen = Vec2::new(offset.x * pixels_per_point, offset.y * pixels_per_point);
    // M4-08: pick against the active section plane (the built scene and
    // picker are both clipped to an enabled plane; disabled/absent = no clip).
    let clip = state
        .view
        .section
        .as_ref()
        .and_then(crate::picking::ClipPlane::from_section);
    let hit = picker.pick_at_screen(screen, viewport_px, &state.view.camera, clip);
    let face = hit.map(|(face, _, _)| face);

    // Hover updates must not bump scene_version (M4-05 policy): the overlay
    // handles the highlight.
    if state.selection.hovered_face != face {
        state.selection.hovered_face = face;
    }
    if response.clicked() {
        let shift = ctx.input(|input| input.modifiers.shift);
        crate::picking::apply_click(&mut state.selection, face, shift);
        // Ctrl-drag box-select is out of scope in v1 (task note).
    }
}

/// Converts an egui points-space drag delta into the camera's physical-pixel
/// space (`Camera::pan` scales by the viewport size in physical pixels).
fn to_physical_px(delta: egui::Vec2, pixels_per_point: f32) -> Vec2 {
    Vec2::new(delta.x * pixels_per_point, delta.y * pixels_per_point)
}

/// Applies one frame of viewport navigation input to `camera`: a
/// primary-button drag orbits the turntable (the model follows the cursor:
/// drag right spins it right, drag down tips its top towards the viewer),
/// a middle/secondary-button drag pans, and wheel scroll zooms
/// exponentially (scroll up moves the camera in). Pure input→camera
/// mapping, unit-tested headlessly.
fn apply_camera_input(
    camera: &mut crate::camera::Camera,
    orbit_drag: Vec2,
    pan_drag: Vec2,
    scroll_y: f32,
    viewport_px: Vec2,
) {
    if orbit_drag != Vec2::ZERO {
        // Negated x: dragging right must orbit the camera left so the model
        // appears to follow the cursor (see the function docs).
        camera.orbit(-orbit_drag.x, orbit_drag.y);
    }
    if pan_drag != Vec2::ZERO {
        camera.pan(pan_drag.x, pan_drag.y, viewport_px);
    }
    if scroll_y != 0.0 && scroll_y.is_finite() {
        camera.zoom(-scroll_y * ZOOM_PER_SCROLL_POINT);
    }
}

/// Opens the case file at `path`, installs it as the current document and
/// updates the recent-files list.
///
/// Per-case derived data (geometry, mesh, results, validation, selection) is
/// cleared; the dirty flag is cleared on success.
///
/// # Errors
/// [`anyhow::Error`] naming the file when reading or parsing fails.
pub fn open_case(state: &mut AppState, path: &Path) -> anyhow::Result<()> {
    let loaded = fema_core::LoadedCase::load(path)
        .map_err(|err| anyhow::anyhow!("opening case file {path:?} failed: {err}"))?;
    state.case = loaded.case;
    state.case_path = Some(path.to_owned());
    state.dirty = false;
    state.clear_derived();
    push_recent(&mut state.recent_files, path);
    info!(path = %path.display(), "case opened");
    state.push_log(LogLevel::Info, "case", format!("opened {}", path.display()));
    Ok(())
}

/// Captures the current viewport as a fresh overlay-free PNG for the export
/// actions (M4-25), applying the optional watermark toggle with the case name
/// and current UTC date.
fn capture_current_viewport(
    state: &AppState,
    viewport: &crate::render::Viewport,
) -> anyhow::Result<Vec<u8>> {
    let renderer = viewport.renderer().ok_or_else(|| {
        anyhow::anyhow!(
            "the 3D viewport is not available (no GPU renderer was created), so there is \
             no image to export"
        )
    })?;
    let watermark = state.export_watermark.then(|| {
        format!(
            "{}  {}",
            state.case.case.name,
            chrono::Utc::now().format("%Y-%m-%d")
        )
    });
    crate::export::capture_viewport_with_watermark(renderer, watermark.as_deref())
}

/// Saves the current document to `path` (atomically via [`Case::save`]),
/// clears the dirty flag and updates the recent-files list.
///
/// # Errors
/// [`anyhow::Error`] when serialization or writing fails.
pub fn save_case_to(state: &mut AppState, path: &Path) -> anyhow::Result<()> {
    // Keep the geometry path portable: an absolute path picked before the
    // first save becomes relative to the case file's directory when possible.
    let mut case = state.case.clone();
    if let Some(dir) = path.parent() {
        case.geometry.file = crate::panels::properties::relativize_path(&case.geometry.file, dir);
    }
    case.save(path)
        .map_err(|err| anyhow::anyhow!("saving case file {path:?} failed: {err}"))?;
    state.case = case;
    state.case_path = Some(path.to_owned());
    state.dirty = false;
    push_recent(&mut state.recent_files, path);
    info!(path = %path.display(), "case saved");
    state.push_log(LogLevel::Info, "case", format!("saved {}", path.display()));
    Ok(())
}

/// Whether the view-cube animation still needs frames: `true` while an
/// animation is in flight and not yet at its target. Pure gate for the
/// `ctx.request_repaint()` call in [`FemaApp::ui`] (unit-tested headlessly).
#[must_use]
fn animation_needs_frames(anim: Option<&CameraAnim>) -> bool {
    anim.is_some_and(|anim| !anim.is_done())
}

/// Shared window options of [`run`] / [`run_with`].
fn native_options() -> eframe::NativeOptions {
    eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default().with_inner_size([1400.0, 900.0]),
        ..eframe::NativeOptions::default()
    }
}

/// Launches the FEMA GUI window (used by the `fema-gui` binary).
///
/// # Errors
/// [`anyhow::Error`] when the native window cannot be created or run.
pub fn run() -> anyhow::Result<()> {
    run_with(None)
}

/// Launches the FEMA GUI window, optionally opening `case` at startup
/// (used by `fema gui [case.toml]`, task M4-26; see also
/// [`FemaApp::with_case`] for the load-error behaviour).
///
/// # Errors
/// [`anyhow::Error`] when the native window cannot be created or run —
/// typically no display on a headless server (the CLI maps this to a clean
/// message suggesting `fema run`).
pub fn run_with(case: Option<&Path>) -> anyhow::Result<()> {
    let options = native_options();
    eframe::run_native(
        "FEMA",
        options,
        Box::new(move |_cc| {
            let app = match case {
                Some(path) => {
                    let app = FemaApp::with_case(path);
                    // A successful startup open persists the recent list here
                    // (not inside `with_case`, which must stay side-effect-
                    // free so tests never touch the user's real gui.toml).
                    // A failed open must not leave an entry behind.
                    if app.state.case_path.is_some() {
                        persist_recent_files(&app.state);
                    }
                    app
                }
                None => FemaApp::new(),
            };
            Ok(Box::new(app))
        }),
    )
    .map_err(|err| anyhow::anyhow!("FEMA GUI failed: {err}"))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::state::{TreeItem, blank_case};

    /// Writes a valid case TOML into a tempdir and returns its path.
    fn write_fixture_case(dir: &std::path::Path, name: &str) -> PathBuf {
        let mut case = blank_case();
        case.case.name = name.to_owned();
        let text = case.to_toml_string().expect("fixture case must serialize");
        let path = dir.join(format!("{name}.toml"));
        std::fs::write(&path, text).expect("write fixture case");
        path
    }

    #[test]
    fn open_and_save_round_trip_in_tempdir() {
        let dir = tempfile::tempdir().expect("tempdir");
        let path = write_fixture_case(dir.path(), "bracket");

        let mut state = AppState::for_tests();
        state.dirty = true;
        open_case(&mut state, &path).expect("fixture case must open");

        assert_eq!(state.case.case.name, "bracket");
        assert_eq!(state.case_path.as_deref(), Some(path.as_path()));
        assert!(!state.dirty, "opening a file clears the dirty flag");
        assert_eq!(
            state.recent_files.first().expect("recent").as_path(),
            path.as_path()
        );
        let version_after_open = state.scene_version;
        assert!(version_after_open > 0, "opening bumps scene_version");

        // Mutate and save; then reload from disk and compare.
        state.case.case.description = Some("a bracket".to_owned());
        state.dirty = true;
        save_case_to(&mut state, &path).expect("saving must succeed");
        assert!(!state.dirty, "saving clears the dirty flag");

        let reloaded = fema_core::LoadedCase::load(&path).expect("reloading saved case");
        assert_eq!(reloaded.case, state.case);
        assert_eq!(reloaded.case.case.description.as_deref(), Some("a bracket"));
    }

    #[test]
    fn open_case_error_mentions_the_file() {
        let dir = tempfile::tempdir().expect("tempdir");
        let path = dir.path().join("broken.toml");
        std::fs::write(&path, "this is not [valid toml").expect("write broken fixture");

        let mut state = AppState::for_tests();
        let err = open_case(&mut state, &path).expect_err("broken file must fail");
        assert!(err.to_string().contains("broken.toml"), "message: {err}");
        // The document is untouched: still the blank untitled case.
        assert_eq!(state.case, blank_case());
        assert!(state.case_path.is_none());
        assert!(
            state.recent_files.is_empty(),
            "failed opens do not enter the recent list"
        );
    }

    #[test]
    fn open_case_replaces_derived_data_and_recent_order() {
        let dir = tempfile::tempdir().expect("tempdir");
        let first = write_fixture_case(dir.path(), "first");
        let second = write_fixture_case(dir.path(), "second");

        let mut state = AppState::for_tests();
        open_case(&mut state, &first).expect("first open");
        // Pretend a previous session left derived data behind.
        state.dirty = true;
        state.scene_version = 10;
        open_case(&mut state, &second).expect("second open");
        assert_eq!(state.case.case.name, "second");
        assert!(!state.dirty);
        assert_eq!(
            state.recent_files,
            vec![second.clone(), first.clone()],
            "most recent first, both kept"
        );
    }

    #[test]
    fn save_case_to_reports_io_errors() {
        let mut state = AppState::for_tests();
        // A directory cannot be written as a file.
        let dir = tempfile::tempdir().expect("tempdir");
        let err = save_case_to(&mut state, dir.path()).expect_err("saving to a dir must fail");
        assert!(
            err.to_string().contains("saving case file"),
            "message: {err}"
        );
        assert!(!state.dirty && state.case_path.is_none(), "state unchanged");
    }

    /// Task M4-26: `FemaApp::with_case` with a broken case file must NOT
    /// crash: the document stays empty and the error becomes a log line
    /// ("load errors → dialog, not crash"). State-only test, no display.
    #[test]
    fn with_case_broken_file_starts_empty_with_a_log_line() {
        let dir = tempfile::tempdir().expect("tempdir");
        let path = dir.path().join("broken.toml");
        std::fs::write(&path, "this is not [valid toml").expect("write broken fixture");

        let app = FemaApp::with_case(&path);
        assert_eq!(app.state.case, blank_case(), "document stays empty");
        assert!(app.state.case_path.is_none(), "no path is installed");
        assert!(
            !app.state
                .recent_files
                .iter()
                .any(|p| p.ends_with("broken.toml")),
            "failed opens do not enter the recent list"
        );
        let last = app.state.log.back().expect("the error must be logged");
        assert_eq!(last.level, LogLevel::Error);
        assert_eq!(last.source, "case");
        assert!(
            last.text.contains("broken.toml"),
            "the message must name the file: {}",
            last.text
        );
    }

    /// Task M4-26: a valid startup case is opened like a regular `open`.
    #[test]
    fn with_case_valid_file_opens_the_document() {
        let dir = tempfile::tempdir().expect("tempdir");
        let mut case = blank_case();
        case.case.name = "bracket".to_owned();
        let path = dir.path().join("bracket.toml");
        std::fs::write(&path, case.to_toml_string().expect("fixture case"))
            .expect("write fixture case");

        let app = FemaApp::with_case(&path);
        assert_eq!(app.state.case.case.name, "bracket");
        assert_eq!(app.state.case_path.as_deref(), Some(path.as_path()));
        assert!(
            app.state.recent_files.first().is_some_and(|p| p == &path),
            "the startup case enters the recent list"
        );
    }

    /// Task M4-26: an empty startup (`fema gui` without arguments) shows a
    /// welcome hint in the log panel.
    #[test]
    fn fresh_app_logs_a_welcome_hint() {
        let app = FemaApp::new();
        let welcome = app
            .state
            .log
            .iter()
            .find(|line| line.source == "app" && line.level == LogLevel::Info);
        assert!(
            welcome.is_some_and(|line| line.text.contains("Ctrl+O")),
            "the welcome hint must tell the user how to open a case"
        );
    }

    /// S2 regression: a pending "Save anyway?" confirmation is retired by
    /// **any** save attempt — a fix-then-Ctrl+S sequence (validation errors
    /// resolved) must not leave the stale dialog open, whose "Save anyway"
    /// button would re-save the document.
    #[test]
    fn save_attempt_retires_a_stale_save_confirm() {
        use std::collections::BTreeMap;

        use fema_testkit::cases::{steel, structural_case};

        let dir = tempfile::tempdir().expect("tempdir");
        // With a case path set, validation checks the geometry file's
        // existence relative to the case directory.
        std::fs::write(dir.path().join("geometry.step"), "").expect("write geometry fixture");
        // A structurally valid case (one inline material, no BCs/loads).
        let case = structural_case(
            "bracket",
            BTreeMap::new(),
            vec![steel(Vec::new())],
            Vec::new(),
            Vec::new(),
        );
        let path = dir.path().join("bracket.toml");
        std::fs::write(&path, case.to_toml_string().expect("fixture case"))
            .expect("write fixture case");
        // Hermetic persistence: the save writes the recent list to the
        // tempdir, never to the user's real ~/.config/fema/gui.toml.
        let gui_config = dir.path().join("fema").join("gui.toml");

        let mut app = FemaApp::with_case(&path);
        app.state.gui_config_override = Some(gui_config.clone());
        // A previously blocked save left the confirmation open.
        app.state.save_confirm = Some(path.clone());

        app.save_case_dialog();
        assert!(
            app.state.save_confirm.is_none(),
            "the save attempt retires the stale confirmation"
        );
        assert!(!app.state.dirty, "the valid fixture case was saved");
        assert!(
            std::fs::read_to_string(&gui_config)
                .expect("hermetic gui.toml written")
                .contains("bracket"),
            "the successful save persisted the recent list to the override path"
        );
    }

    /// S2: a save blocked by validation errors must still open the
    /// confirmation — the clearing at the top of [`FemaApp::save_case_dialog`]
    /// must not break the "Save anyway?" flow.
    #[test]
    fn blocked_save_reopens_the_save_confirm() {
        use std::collections::BTreeMap;

        use fema_core::case::BcSpec;
        use fema_testkit::cases::{steel, structural_case};

        let dir = tempfile::tempdir().expect("tempdir");
        std::fs::write(dir.path().join("geometry.step"), "").expect("write geometry fixture");
        let case = structural_case(
            "bracket",
            BTreeMap::new(),
            vec![steel(Vec::new())],
            Vec::new(),
            Vec::new(),
        );
        let path = dir.path().join("bracket.toml");
        std::fs::write(&path, case.to_toml_string().expect("fixture case"))
            .expect("write fixture case");

        let mut app = FemaApp::with_case(&path);
        // A validation error: a BC naming a group that does not exist.
        app.state.case.bcs.push(BcSpec::Fixed {
            group: "nope".to_owned(),
        });

        app.save_case_dialog();
        assert_eq!(
            app.state.save_confirm.as_deref(),
            Some(path.as_path()),
            "a blocked save offers 'Save anyway?'"
        );
    }

    /// M4-04 (refactored by M4-05): the scene is rebuilt + uploaded only
    /// when `scene_version` changes or the selection changes (which bumps
    /// `scene_version` once); unchanged frames reuse the cached scene and
    /// skip the upload. A **hover** change is no longer a scene change —
    /// it must not bump `scene_version` nor re-upload; the hovered face is
    /// highlighted by the renderer's overlay instead. The CPU `FacePicker`
    /// is rebuilt only on scene rebuilds. Pure CPU: `Viewport::upload`
    /// without a renderer only queues the scene.
    #[test]
    fn update_scene_rebuilds_on_version_and_selection_changes_only() {
        use fema_testkit::box_mesh::{self, BoxMeshSpec};

        let mesh = std::sync::Arc::new(box_mesh::box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 1.0, 1.0],
            divisions: [1, 1, 1],
        }));
        let mut state = AppState {
            mesh: Some(mesh),
            ..AppState::for_tests()
        };
        state.scene_version = 5;
        state.touch_scene();

        let mut viewport = crate::render::Viewport::new();
        let mut scene = SceneState::default();

        update_scene(&mut state, &mut viewport, &mut scene);
        assert_eq!(viewport.uploads(), 1, "first build uploads");
        assert!(scene.built.is_some());
        assert!(!scene.built.as_ref().expect("built").1.indices.is_empty());
        let picker = scene.picker.as_ref().expect("picker built with the scene");
        assert!(!picker.is_empty());

        // Same version + selection: no rebuild (cached), no upload.
        let cached = scene.built.clone();
        update_scene(&mut state, &mut viewport, &mut scene);
        assert_eq!(viewport.uploads(), 1, "unchanged frame skips the upload");
        assert_eq!(scene.built, cached, "the cached scene is reused");

        // Selection change: one bump, one rebuild, one upload.
        state.selection.faces.insert(1);
        update_scene(&mut state, &mut viewport, &mut scene);
        assert_eq!(state.scene_version, 7, "selection change bumps once");
        assert_eq!(viewport.uploads(), 2);
        assert_ne!(scene.built, cached);

        // Same selection again: no further bump or upload.
        update_scene(&mut state, &mut viewport, &mut scene);
        assert_eq!(state.scene_version, 7);
        assert_eq!(viewport.uploads(), 2);

        // M4-05 policy: a hover change is NOT a scene change — no bump, no
        // upload, and the baked scene colors stay hover-neutral.
        state.selection.hovered_face = Some(2);
        update_scene(&mut state, &mut viewport, &mut scene);
        assert_eq!(
            state.scene_version, 7,
            "a hover change must not bump scene_version"
        );
        assert_eq!(viewport.uploads(), 2, "a hover change must not re-upload");
        let built = &scene.built.as_ref().expect("built").1;
        let hover_neutral = crate::scene::finish_scene(
            &scene.base.as_ref().expect("base cached").base,
            &Selection {
                faces: state.selection.faces.clone(),
                hovered_face: Some(2),
            },
            &state.case.groups,
        );
        assert_eq!(
            built.colors, hover_neutral.colors,
            "the baked scene must stay hover-neutral (the overlay handles hover)"
        );
    }

    /// M4-18: contour rendering builds from the results skin; range and
    /// field changes take the fast color-only path (no full scene upload).
    #[test]
    fn contour_changes_use_the_fast_color_path() {
        use fema_core::case::AnalysisKind;
        use fema_post::results::{Field, Location, ResultMesh, ResultSet, ResultStep};
        use fema_post::summary::{StaticSummary, Summary};
        use fema_post::viz::extract_skin;
        use fema_testkit::box_mesh::{self, BoxMeshSpec};

        let mesh = Arc::new(box_mesh::box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 1.0, 1.0],
            divisions: [1, 1, 1],
        }));
        let von_mises: Vec<f64> = mesh.nodes.iter().map(|p| 100.0 * p[0]).collect();
        let safety: Vec<f64> = mesh.nodes.iter().map(|p| 2.0 + p[1]).collect();
        let skin = Arc::new(extract_skin(&mesh));
        let result_set = ResultSet {
            analysis: AnalysisKind::StructuralStatic,
            mesh: ResultMesh::Tet10(Arc::clone(&mesh)),
            steps: vec![ResultStep {
                id: "static".to_owned(),
                label: "static".to_owned(),
                time: None,
                frequency_hz: None,
                fields: vec![
                    Field::scalar(fema_post::names::VON_MISES, Location::Node, von_mises),
                    Field::scalar(fema_post::names::SAFETY_FACTOR, Location::Node, safety),
                ],
            }],
            summary: Summary::StructuralStatic(StaticSummary::default()),
        };
        let mut state = AppState {
            mesh: Some(Arc::clone(&mesh)),
            results: Some(crate::state::LoadedResults {
                dir: PathBuf::from("/unused"),
                set: Arc::new(result_set),
                skin: Arc::clone(&skin),
                step: 0,
            }),
            ..AppState::for_tests()
        };
        state.view.display = DisplayMode::Result;
        state.view.contour.field = Some(fema_post::names::VON_MISES.to_owned());
        state.view.contour.auto_range = true;
        state.scene_version = 1;
        state.touch_scene();

        let mut viewport = crate::render::Viewport::new();
        let mut scene = SceneState::default();
        update_scene(&mut state, &mut viewport, &mut scene);
        assert_eq!(viewport.uploads(), 1, "initial result scene upload");
        assert_eq!(viewport.color_updates(), 0);
        let built = scene.built.as_ref().expect("built scene").1.clone();
        let vertex_colors =
            crate::panels::results::active_contour_colors(&state).expect("active contour");
        let expected =
            crate::scene::contour_scene_colors(&skin, &vertex_colors, &state.selection.faces);
        assert_eq!(built.colors, expected);
        assert!(built.colors.iter().any(|&c| c[0] > 0.0));

        // Range change: color-only fast path (no scene upload/version bump).
        let colors_before = built.colors.clone();
        state.view.contour.auto_range = false;
        state.view.contour.min = 0.0;
        state.view.contour.max = 50.0;
        let version_before = state.scene_version;
        update_scene(&mut state, &mut viewport, &mut scene);
        assert_eq!(
            viewport.uploads(),
            1,
            "no full scene upload for color update"
        );
        assert_eq!(viewport.color_updates(), 1);
        assert_eq!(state.scene_version, version_before);
        let built = scene.built.as_ref().expect("built scene").1.clone();
        let vertex_colors =
            crate::panels::results::active_contour_colors(&state).expect("active contour");
        let expected =
            crate::scene::contour_scene_colors(&skin, &vertex_colors, &state.selection.faces);
        assert_eq!(built.colors, expected);
        assert_ne!(
            built.colors, colors_before,
            "range change recolors the scene"
        );

        // Field selection bumps scene_version via M4-17, but still takes the
        // fast color path because the geometry source is unchanged.
        crate::results_view::select_field(&mut state, fema_post::names::SAFETY_FACTOR);
        update_scene(&mut state, &mut viewport, &mut scene);
        assert_eq!(
            viewport.uploads(),
            1,
            "field change does not re-upload geometry"
        );
        assert_eq!(viewport.color_updates(), 2);
        let built = scene.built.as_ref().expect("built scene");
        assert_eq!(
            built.0, state.scene_version,
            "fast path records the externally bumped version"
        );
        // The following frame calls viewport.upload with the bumped version;
        // the tracker recorded it during the color update, so geometry is
        // still not re-uploaded.
        update_scene(&mut state, &mut viewport, &mut scene);
        assert_eq!(viewport.uploads(), 1, "next frame skips the full upload");
        assert_eq!(viewport.color_updates(), 2);
    }

    /// M4-05: the hover target policy — a hovered face is highlighted only
    /// when it exists in the built scene and is not selected; anything else
    /// clears the overlay.
    #[test]
    fn hover_target_skips_selected_and_unknown_faces() {
        use fema_testkit::box_mesh::{self, BoxMeshSpec};

        let mesh = std::sync::Arc::new(box_mesh::box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 1.0, 1.0],
            divisions: [1, 1, 1],
        }));
        let mut state = AppState {
            mesh: Some(mesh),
            ..AppState::for_tests()
        };
        let mut scene = SceneState::default();
        let mut viewport = crate::render::Viewport::new();
        state.scene_version = 1;
        state.touch_scene();
        update_scene(&mut state, &mut viewport, &mut scene);
        let data = scene.built.as_ref().map(|(_, data)| data);
        assert!(data.is_some_and(|d| !d.face_ranges.is_empty()));

        // A face present in the scene (any range key).
        let known = *data
            .and_then(|d| d.face_ranges.keys().next())
            .expect("the box skin has faces");

        state.selection.hovered_face = Some(known);
        assert_eq!(hover_target(&state, data), Some(known), "plain hover");

        // Hovered *and* selected: the selection color must win, so no overlay.
        state.selection.faces.insert(known);
        assert_eq!(hover_target(&state, data), None, "selected face: no hover");

        // A face the scene does not know (not part of the skin).
        state.selection.faces.clear();
        state.selection.hovered_face = Some(u32::MAX);
        assert_eq!(hover_target(&state, data), None, "unknown face: no hover");

        // No hover at all.
        state.selection.hovered_face = None;
        assert_eq!(hover_target(&state, data), None);

        // Without a built scene nothing can be highlighted.
        state.selection.hovered_face = Some(known);
        assert_eq!(hover_target(&state, None), None);
    }

    /// M4-05: `update_hover` pushes the overlay into the viewport keyed by
    /// `(scene_version, face)`; unchanged hover state is idempotent and a
    /// scene rebuild re-derives the overlay even for the same face id.
    #[test]
    fn update_hover_is_idempotent_and_refreshes_after_a_rebuild() {
        use fema_testkit::box_mesh::{self, BoxMeshSpec};

        let mesh = std::sync::Arc::new(box_mesh::box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 1.0, 1.0],
            divisions: [1, 1, 1],
        }));
        let mut state = AppState {
            mesh: Some(mesh),
            ..AppState::for_tests()
        };
        let mut scene = SceneState::default();
        let mut viewport = crate::render::Viewport::new();
        state.scene_version = 1;
        state.touch_scene();
        update_scene(&mut state, &mut viewport, &mut scene);

        let known = *scene
            .built
            .as_ref()
            .and_then(|(_, d)| d.face_ranges.keys().next())
            .expect("the box skin has faces");
        state.selection.hovered_face = Some(known);
        update_hover(&state, &mut viewport, &scene);
        assert_eq!(viewport.hover_face(), Some(known));

        // Same hover again: the tracked state is unchanged.
        update_hover(&state, &mut viewport, &scene);
        assert_eq!(viewport.hover_face(), Some(known));

        // Clearing the hover clears the overlay.
        state.selection.hovered_face = None;
        update_hover(&state, &mut viewport, &scene);
        assert_eq!(viewport.hover_face(), None);

        // The same face after a scene rebuild (new version) re-uploads the
        // overlay (its geometry may have changed with the scene).
        state.scene_version = 2;
        state.touch_scene();
        update_scene(&mut state, &mut viewport, &mut scene);
        state.selection.hovered_face = Some(known);
        update_hover(&state, &mut viewport, &scene);
        assert_eq!(viewport.hover_face(), Some(known));
    }

    /// W8-11: the mesh-identity base (skin + normals + edge lines) is cached
    /// across scene rebuilds — selection/hover changes reuse it, replacing
    /// the mesh with a different `Arc` recomputes it.
    #[test]
    fn update_scene_caches_the_base_by_mesh_identity() {
        use fema_testkit::box_mesh::{self, BoxMeshSpec};

        let spec = BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 1.0, 1.0],
            divisions: [1, 1, 1],
        };
        let mesh = Arc::new(box_mesh::box_mesh(&spec));
        let mut state = AppState {
            mesh: Some(Arc::clone(&mesh)),
            ..AppState::for_tests()
        };
        state.scene_version = 5;
        state.touch_scene();

        let mut viewport = crate::render::Viewport::new();
        let mut scene = SceneState::default();

        update_scene(&mut state, &mut viewport, &mut scene);
        assert!(scene.base.is_some(), "the first build fills the base cache");

        // Selection change: the rebuild keeps the cached base.
        state.selection.faces.insert(1);
        update_scene(&mut state, &mut viewport, &mut scene);
        assert!(
            scene
                .base
                .as_ref()
                .is_some_and(|cached| cached.matches(Some(&mesh), None, None)),
            "the cached base still matches the same mesh Arc"
        );

        // A fresh Arc with identical shape is a *different* mesh: the cache
        // is keyed by identity, so it is recomputed.
        let replacement = Arc::new(box_mesh::box_mesh(&spec));
        state.mesh = Some(Arc::clone(&replacement));
        state.touch_scene();
        update_scene(&mut state, &mut viewport, &mut scene);
        assert!(
            !scene
                .base
                .as_ref()
                .is_some_and(|cached| cached.matches(Some(&mesh), None, None)),
            "the old mesh identity no longer matches"
        );
        assert!(
            scene.base.as_ref().is_some_and(|cached| cached.matches(
                Some(&replacement),
                None,
                None
            )),
            "the cache is keyed to the new mesh Arc"
        );
    }

    /// M4-04: without a mesh/geometry the scene stays the empty scene
    /// (M4-03's background-only viewport behaviour).
    #[test]
    fn update_scene_without_sources_uploads_the_empty_scene() {
        let mut state = AppState {
            ..AppState::for_tests()
        };
        state.touch_scene();
        let mut viewport = crate::render::Viewport::new();
        let mut scene = SceneState::default();

        update_scene(&mut state, &mut viewport, &mut scene);
        assert_eq!(viewport.uploads(), 1);
        assert_eq!(
            scene.built.as_ref().expect("built").1,
            crate::render::SceneData::empty()
        );
    }

    /// S3: the repaint gate must be active exactly while an animation is in
    /// flight (egui only repaints on interaction, so without it a still mouse
    /// freezes the camera mid-flight).
    #[test]
    fn repaint_is_requested_only_while_an_animating() {
        let anim = crate::viewcube::CameraAnim::new(
            crate::camera::Camera::default(),
            crate::camera::Camera::default(),
        );
        assert!(
            animation_needs_frames(Some(&anim)),
            "a fresh animation still needs frames"
        );
        assert!(
            !animation_needs_frames(None),
            "without an animation no repaint is requested"
        );
        let mut done = anim;
        done.advance(crate::viewcube::ANIM_DURATION);
        assert!(
            !animation_needs_frames(Some(&done)),
            "a finished animation stops requesting frames"
        );
    }

    /// S4 regression: [`FemaApp::with_case`] must be side-effect-free — a
    /// valid startup case enters the in-memory recent list but must NOT be
    /// persisted to the user's real `~/.config/fema/gui.toml` (persistence
    /// happens in [`run_with`], the save paths and on exit).
    #[test]
    fn with_case_does_not_persist_the_recent_list() {
        let dir = tempfile::tempdir().expect("tempdir");
        let path = write_fixture_case(dir.path(), "bracket");

        // Read-only snapshot of the user's real config (if it exists): the
        // test must leave it byte-for-byte unchanged.
        let real = crate::state::gui_config_path();
        let before = real
            .as_deref()
            .and_then(|p| std::fs::read_to_string(p).ok());

        let app = FemaApp::with_case(&path);
        let after = real
            .as_deref()
            .and_then(|p| std::fs::read_to_string(p).ok());

        assert_eq!(before, after, "with_case must not write the GUI config");
        assert_eq!(
            app.state.case_path.as_deref(),
            Some(path.as_path()),
            "the case was opened in memory"
        );
    }

    /// W10-4: the overlay key includes result-set/skin identity, so reloading
    /// results into the same directory (fresh `Arc`s) invalidates the cached
    /// glyph/streamline GPU overlay key.
    #[test]
    fn overlay_key_changes_when_results_identity_changes() {
        use fema_core::case::AnalysisKind;
        use fema_post::results::{ResultMesh, ResultSet};
        use fema_post::summary::{StaticSummary, Summary};
        use fema_post::viz::extract_skin;
        use fema_testkit::box_mesh::{self, BoxMeshSpec};

        let mesh = Arc::new(box_mesh::box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 1.0, 1.0],
            divisions: [1, 1, 1],
        }));
        let skin = extract_skin(&mesh);
        let make_results = || crate::state::LoadedResults {
            dir: PathBuf::from("/same.results"),
            set: Arc::new(ResultSet {
                analysis: AnalysisKind::StructuralStatic,
                mesh: ResultMesh::Tet10(Arc::clone(&mesh)),
                steps: Vec::new(),
                summary: Summary::StructuralStatic(StaticSummary::default()),
            }),
            skin: Arc::new(skin.clone()),
            step: 0,
        };
        let mut state = AppState::for_tests();
        state.results = Some(make_results());
        let first = overlay_key(&state);
        assert_eq!(first, overlay_key(&state), "stable for an unchanged state");

        // Re-running into the same results directory installs fresh Arcs with
        // the same dir/step/settings; the overlay key must still change.
        state.results = Some(make_results());
        let second = overlay_key(&state);
        assert_ne!(
            first, second,
            "fresh result/skin identity must invalidate the overlay key"
        );

        if let Some(results) = state.results.as_mut() {
            results.dir = PathBuf::from("/other.results");
        }
        assert_ne!(overlay_key(&state), second);
    }

    /// Modal-results state for the M4-19 animation tests: a 1×1×1 box mesh
    /// with one mode-shape step (uniform +x displacement of 0.1).
    fn modal_animation_state() -> AppState {
        use fema_core::case::AnalysisKind;
        use fema_post::results::{Field, Location, ResultMesh, ResultSet, ResultStep};
        use fema_post::summary::{StaticSummary, Summary};
        use fema_post::viz::extract_skin;
        use fema_testkit::box_mesh::{self, BoxMeshSpec};

        let mesh = Arc::new(box_mesh::box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 1.0, 1.0],
            divisions: [1, 1, 1],
        }));
        let skin = Arc::new(extract_skin(&mesh));
        let field = Field::vector(
            fema_post::names::MODE_SHAPE,
            Location::Node,
            &vec![[0.1, 0.0, 0.0]; mesh.n_nodes()],
        );
        let result_set = ResultSet {
            analysis: AnalysisKind::StructuralModal,
            mesh: ResultMesh::Tet10(Arc::clone(&mesh)),
            steps: vec![ResultStep {
                id: "mode_001".to_owned(),
                label: "Mode 1".to_owned(),
                time: None,
                frequency_hz: Some(10.0),
                fields: vec![field],
            }],
            summary: Summary::StructuralStatic(StaticSummary::default()),
        };
        AppState {
            mesh: Some(mesh),
            results: Some(crate::state::LoadedResults {
                dir: PathBuf::from("/unused-modal"),
                set: Arc::new(result_set),
                skin,
                step: 0,
            }),
            ..AppState::for_tests()
        }
    }

    /// Arms the mode animation on `state` (result display, scale 1, 1 Hz).
    fn arm_mode_animation(state: &mut AppState) {
        state.view.display = DisplayMode::Result;
        state.view.deform_scale = 1.0;
        state.view.animate = true;
        state.view.animate_hz = 1.0;
        state.scene_version = 1;
        state.touch_scene();
    }

    /// M4-19: while mode animation is active only the deformed vertex
    /// positions are rewritten in place each frame (one version bump, no
    /// full upload, no picker rebuild); toggling `animate` off returns to
    /// the static deformed shape via one full rebuild, after which time
    /// changes no longer bump `scene_version` (the repaint loop stops).
    #[test]
    fn mode_animation_updates_positions_in_place_and_stops_when_toggled_off() {
        let mut state = modal_animation_state();
        arm_mode_animation(&mut state);

        let mut viewport = crate::render::Viewport::new();
        let mut scene = SceneState::default();
        update_scene_at(&mut state, &mut viewport, &mut scene, 0.0, 1.0);
        let version_start = state.scene_version;
        let uploads_start = viewport.uploads();
        let updates_start = viewport.position_updates();
        assert!(crate::panels::results::deformation_animation_active(&state));

        // Quarter period later the sine phase changes: one bump + one
        // in-place position rewrite — no full upload, no BVH rebuild.
        update_scene_at(&mut state, &mut viewport, &mut scene, 0.25, 1.0);
        assert_eq!(state.scene_version, version_start + 1);
        assert_eq!(
            viewport.uploads(),
            uploads_start,
            "the fast path must not re-upload the scene"
        );
        assert_eq!(viewport.position_updates(), updates_start + 1);

        // Toggle animate off: one full rebuild to the static shape (fresh
        // picker, fresh upload), then stable.
        state.view.animate = false;
        update_scene_at(&mut state, &mut viewport, &mut scene, 0.5, 1.0);
        assert!(!crate::panels::results::deformation_animation_active(
            &state
        ));
        let version_static = state.scene_version;
        let uploads_static = viewport.uploads();
        assert_eq!(
            uploads_static,
            uploads_start + 1,
            "stopping the animation must fall back to one full rebuild"
        );
        assert_eq!(
            viewport.position_updates(),
            updates_start + 1,
            "the stop rebuild must not go through the fast path"
        );
        update_scene_at(&mut state, &mut viewport, &mut scene, 0.75, 1.0);
        assert_eq!(
            state.scene_version, version_static,
            "no animation repaint/bump after toggling off"
        );
        assert_eq!(viewport.uploads(), uploads_static);
    }

    /// M4-19: the positions-only fast path must leave the built scene
    /// byte-identical to a full rebuild at the same phase — the expansion
    /// and deformation run the same code, only the upload differs.
    #[test]
    fn animation_fast_path_matches_full_rebuild() {
        let time = 0.25; // sin(TAU·t) = 1: full amplitude.

        // Slow path: nothing is built yet, so the single call takes the
        // full rebuild at `time`.
        let mut slow_state = modal_animation_state();
        arm_mode_animation(&mut slow_state);
        let mut slow_viewport = crate::render::Viewport::new();
        let mut slow_scene = SceneState::default();
        update_scene_at(
            &mut slow_state,
            &mut slow_viewport,
            &mut slow_scene,
            time,
            1.0,
        );
        let (_, slow) = slow_scene.built.as_ref().expect("slow scene built");

        // Fast path: full rebuild at t = 0, then one in-place frame to the
        // same phase.
        let mut fast_state = modal_animation_state();
        arm_mode_animation(&mut fast_state);
        let mut fast_viewport = crate::render::Viewport::new();
        let mut fast_scene = SceneState::default();
        update_scene_at(
            &mut fast_state,
            &mut fast_viewport,
            &mut fast_scene,
            0.0,
            1.0,
        );
        let uploads_before = fast_viewport.uploads();
        let undeformed = fast_scene
            .built
            .as_ref()
            .expect("fast scene built")
            .1
            .positions
            .clone();
        update_scene_at(
            &mut fast_state,
            &mut fast_viewport,
            &mut fast_scene,
            time,
            1.0,
        );
        let (_, fast) = fast_scene.built.as_ref().expect("fast scene built");
        assert_eq!(
            fast_viewport.uploads(),
            uploads_before,
            "the fast frame must not re-upload the scene"
        );
        assert_eq!(fast_viewport.position_updates(), 1);

        // Byte-identical geometry (positions moved: the phase went from
        // factor 0 to 1, so this really compares deformed data).
        assert_eq!(slow.positions, fast.positions);
        assert_eq!(slow.normals, fast.normals);
        assert_eq!(slow.line_positions, fast.line_positions);
        assert_eq!(slow.indices, fast.indices);
        assert_eq!(slow.colors, fast.colors);
        assert_eq!(slow.bounds, fast.bounds);
        // And the phase really deformed the fast scene (not a no-op copy):
        // every vertex moved +0.1 in x like the slow scene's field.
        assert_ne!(fast.positions, undeformed);
        assert!(
            fast.positions
                .iter()
                .zip(&undeformed)
                .all(|(moved, base)| moved[0] > base[0])
        );
    }

    /// M4-19: a view-settings change mid-animation (here a selection, which
    /// is structural) falls back to the full rebuild path — one upload and
    /// a fresh picker — and the next animation frame resumes the fast path.
    #[test]
    fn animation_falls_back_to_full_rebuild_on_view_change() {
        let mut state = modal_animation_state();
        arm_mode_animation(&mut state);
        let mut viewport = crate::render::Viewport::new();
        let mut scene = SceneState::default();
        update_scene_at(&mut state, &mut viewport, &mut scene, 0.0, 1.0);
        update_scene_at(&mut state, &mut viewport, &mut scene, 0.25, 1.0);
        let uploads_before = viewport.uploads();
        let updates_before = viewport.position_updates();

        // Selection change mid-animation: structural, so the full rebuild
        // runs (fresh upload + fresh picker), never the fast path.
        state.selection.faces.insert(1);
        update_scene_at(&mut state, &mut viewport, &mut scene, 0.3, 1.0);
        assert_eq!(
            viewport.uploads(),
            uploads_before + 1,
            "a selection change mid-animation must fully rebuild"
        );
        assert_eq!(
            viewport.position_updates(),
            updates_before,
            "the rebuild must not go through the fast path"
        );
        assert!(
            scene
                .picker
                .as_ref()
                .is_some_and(|picker| !picker.is_empty()),
            "the picker is rebuilt with the scene"
        );

        // The animation continues: the next frame is fast again.
        update_scene_at(&mut state, &mut viewport, &mut scene, 0.35, 1.0);
        assert_eq!(
            viewport.uploads(),
            uploads_before + 1,
            "animation resumes the positions-only fast path"
        );
        assert_eq!(viewport.position_updates(), updates_before + 1);
    }

    /// M4-02 wiring: one frame of viewport navigation input maps to the
    /// documented "grab the model" conventions — drag right spins the model
    /// right (camera azimuth decreases), drag down tips its top towards the
    /// viewer (elevation increases), middle-drag pans the target, and scroll
    /// up zooms in.
    #[test]
    fn camera_input_orbits_pans_and_zooms_with_grab_conventions() {
        use approx::assert_relative_eq;

        let viewport_px = Vec2::new(800.0, 600.0);
        let mut camera = crate::camera::Camera::default();
        let start = camera;

        // Primary drag right+down: azimuth decreases, elevation increases.
        apply_camera_input(
            &mut camera,
            Vec2::new(20.0, 10.0),
            Vec2::ZERO,
            0.0,
            viewport_px,
        );
        assert!(
            camera.azimuth < start.azimuth,
            "dragging right must orbit the camera left so the model follows \
             the cursor: {} -> {}",
            start.azimuth,
            camera.azimuth
        );
        assert!(
            camera.elevation > start.elevation,
            "dragging down must raise the camera: {} -> {}",
            start.elevation,
            camera.elevation
        );

        // Middle/secondary drag pans the target and keeps the orientation.
        let before_pan = camera;
        apply_camera_input(
            &mut camera,
            Vec2::ZERO,
            Vec2::new(30.0, -12.0),
            0.0,
            viewport_px,
        );
        assert!(camera.target != before_pan.target, "pan moved the target");
        assert_eq!(camera.azimuth, before_pan.azimuth);
        assert_eq!(camera.elevation, before_pan.elevation);

        // Wheel scroll up (positive smooth-scroll y) zooms in (distance
        // shrinks); scrolling back out restores the distance.
        let before_zoom = camera;
        apply_camera_input(&mut camera, Vec2::ZERO, Vec2::ZERO, 50.0, viewport_px);
        assert!(
            camera.distance < before_zoom.distance,
            "scroll up must zoom in: {} -> {}",
            before_zoom.distance,
            camera.distance
        );
        apply_camera_input(&mut camera, Vec2::ZERO, Vec2::ZERO, -50.0, viewport_px);
        assert_relative_eq!(camera.distance, before_zoom.distance, epsilon = 1.0e-5);

        // No input leaves the camera untouched (including non-finite scroll).
        let idle = camera;
        apply_camera_input(&mut camera, Vec2::ZERO, Vec2::ZERO, 0.0, viewport_px);
        apply_camera_input(&mut camera, Vec2::ZERO, Vec2::ZERO, f32::NAN, viewport_px);
        assert_eq!(camera, idle);
    }

    /// The first build that installs scene content from nothing frames the
    /// model (camera fitted to the bounds with the viewport aspect); later
    /// rebuilds keep the user's camera, and an emptied scene re-arms the fit.
    #[test]
    fn first_scene_install_fits_the_camera_once() {
        use fema_testkit::box_mesh::{self, BoxMeshSpec};

        let mut state = AppState::for_tests();
        let mut viewport = crate::render::Viewport::new();
        let mut scene = SceneState::default();
        let default_camera = state.view.camera;

        // No sources: the empty scene never fits (default camera kept).
        state.touch_scene();
        update_scene(&mut state, &mut viewport, &mut scene);
        assert_eq!(
            state.view.camera, default_camera,
            "an empty scene must not move the camera"
        );

        // Install a mesh (as a finished job would): the next build frames it.
        let mesh = Arc::new(box_mesh::box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 1.0, 1.0],
            divisions: [1, 1, 1],
        }));
        state.mesh = Some(mesh);
        state.touch_scene();
        update_scene(&mut state, &mut viewport, &mut scene);
        let mut expected = crate::camera::Camera::default();
        expected.fit_with_aspect(&scene.built.as_ref().expect("built").1.bounds, 1.0);
        assert_eq!(
            state.view.camera, expected,
            "the first content install fits the camera to the model bounds"
        );
        assert_ne!(state.view.camera, default_camera);

        // The user orbits away; a selection-change rebuild must NOT refit.
        state.view.camera.orbit(25.0, -10.0);
        let user_camera = state.view.camera;
        state.selection.faces.insert(1);
        update_scene(&mut state, &mut viewport, &mut scene);
        assert_eq!(
            state.view.camera, user_camera,
            "rebuilds with existing content keep the user's camera"
        );

        // Another document (clear_derived) empties the scene and re-arms the
        // fit for the next content install.
        state.clear_derived();
        update_scene(&mut state, &mut viewport, &mut scene);
        state.mesh = Some(Arc::new(box_mesh::box_mesh(&BoxMeshSpec {
            min: [2.0, 2.0, 2.0],
            max: [5.0, 5.0, 5.0],
            divisions: [1, 1, 1],
        })));
        state.touch_scene();
        update_scene(&mut state, &mut viewport, &mut scene);
        // The fit re-centers/targets the (still orbited) camera; the user's
        // azimuth/elevation survive the refit.
        let mut expected = user_camera;
        expected.fit_with_aspect(&scene.built.as_ref().expect("rebuilt").1.bounds, 1.0);
        assert_eq!(
            state.view.camera, expected,
            "the fit re-arms after the scene emptied"
        );
    }

    #[test]
    fn save_case_to_relativizes_absolute_geometry_path() {
        let dir = tempfile::tempdir().expect("tempdir");
        let geometry = dir.path().join("part.msh");
        std::fs::write(&geometry, "fixture").expect("write geometry fixture");
        let mut state = AppState::for_tests();
        state.case.geometry.file = geometry;
        let case_path = dir.path().join("bracket.toml");

        save_case_to(&mut state, &case_path).expect("save");

        assert_eq!(
            state.case.geometry.file,
            PathBuf::from("part.msh"),
            "saved state stores the geometry path relative to the case"
        );
        let loaded = fema_core::LoadedCase::load(&case_path).expect("reload saved case");
        assert_eq!(loaded.case.geometry.file, PathBuf::from("part.msh"));
    }

    fn layout_fixture(selection: TreeItem, kind: fema_core::case::AnalysisKind) -> AppState {
        use fema_core::case::{BcSpec, LoadSpec, MaterialAssignment};
        use fema_core::groups::GroupDef;
        use fema_core::material::MaterialRecord;

        let mut state = AppState::for_tests();
        state.case = blank_case();
        state.case.case.analysis = kind;
        state.case.groups.insert(
            "long_group_name_that_would_expand_a_tree_row".to_owned(),
            GroupDef {
                faces: vec![1, 2, 3],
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
            name: "Very Long Material Name For Layout Testing".to_owned(),
            groups: vec!["body".to_owned()],
            orientation: None,
            properties: MaterialRecord::default(),
        });
        state.case.bcs.push(BcSpec::Fixed {
            group: "long_group_name_that_would_expand_a_tree_row".to_owned(),
        });
        state.case.loads.push(LoadSpec::Force {
            group: "long_group_name_that_would_expand_a_tree_row".to_owned(),
            vector: [0.0, 0.0, -1.0],
        });
        state.view.section = Some(crate::state::SectionPlane {
            origin: [0.5, 0.5, 0.5],
            normal: [0.0, 0.0, 1.0],
            enabled: true,
        });
        state.section_open = true;
        state.tree_selection = selection;
        state
    }

    #[test]
    fn shell_layout_stays_bounded_across_selections_sizes_and_analysis_kinds() {
        use fema_core::case::AnalysisKind;

        let selections = [
            TreeItem::None,
            TreeItem::Group("long_group_name_that_would_expand_a_tree_row".to_owned()),
            TreeItem::Material(0),
            TreeItem::Bc(0),
            TreeItem::Load(0),
            TreeItem::Mesh,
            TreeItem::Analysis,
            TreeItem::Results,
            TreeItem::Geometry,
        ];
        let kinds = [
            AnalysisKind::StructuralStatic,
            AnalysisKind::StructuralModal,
            AnalysisKind::ThermalTransient,
            AnalysisKind::CfdIncompressibleTransient,
        ];
        for (width, height) in [(1280.0_f32, 800.0_f32), (1600.0, 1000.0)] {
            let screen = egui::Rect::from_min_size(egui::pos2(0.0, 0.0), egui::vec2(width, height));
            for kind in kinds {
                for selection in &selections {
                    let mut state = layout_fixture(selection.clone(), kind);
                    let ctx = egui::Context::default();
                    let mut previous: Option<(f32, f32, f32)> = None;
                    for frame in 0..8 {
                        let input = egui::RawInput {
                            screen_rect: Some(screen),
                            ..Default::default()
                        };
                        let mut tree_rect = egui::Rect::NOTHING;
                        let mut inspector_rect = egui::Rect::NOTHING;
                        let mut central_rect = egui::Rect::NOTHING;
                        let output = ctx.run_ui(input, |ui| {
                            egui::Panel::top("fema_toolbar").show(ui, |ui| {
                                ui.label("Toolbar");
                            });
                            let log_open = state.log_open;
                            egui::Panel::bottom("fema_log_panel")
                                .resizable(log_open)
                                .default_size(if log_open { 180.0 } else { 36.0 })
                                .size_range(if log_open { 120.0..=320.0 } else { 32.0..=44.0 })
                                .show(ui, |ui| {
                                    ui.set_max_width(ui.available_width());
                                    crate::panels::log::show(ui, &mut state);
                                });
                            let r = egui::Panel::left(TREE_PANEL_ID)
                                .resizable(true)
                                .default_size(TREE_DEFAULT_WIDTH.min(tree_max_width(width)))
                                .size_range(TREE_MIN_WIDTH..=tree_max_width(width))
                                .show(ui, |ui| {
                                    ui.set_max_width(ui.available_width());
                                    crate::panels::tree::show(ui, &mut state);
                                });
                            tree_rect = r.response.rect;
                            let r = egui::Panel::right(INSPECTOR_PANEL_ID)
                                .resizable(true)
                                .default_size(
                                    INSPECTOR_DEFAULT_WIDTH.min(inspector_max_width(width)),
                                )
                                .size_range(INSPECTOR_MIN_WIDTH..=inspector_max_width(width))
                                .show(ui, |ui| inspector_content(ui, &mut state));
                            inspector_rect = r.response.rect;
                            egui::CentralPanel::default().show(ui, |ui| {
                                central_rect = ui.available_rect_before_wrap();
                                let _ = ui.allocate_rect(central_rect, egui::Sense::hover());
                            });
                        });
                        output.drop_without_applying_deltas();
                        assert!(
                            tree_rect.width() <= TREE_MAX_WIDTH + 0.5
                                && tree_rect.width() >= TREE_MIN_WIDTH - 0.5,
                            "tree width {} out of bounds for {selection:?} {kind:?} {width}px",
                            tree_rect.width()
                        );
                        assert!(
                            inspector_rect.width() <= INSPECTOR_MAX_WIDTH + 0.5
                                && inspector_rect.width() >= INSPECTOR_MIN_WIDTH - 0.5,
                            "inspector width {} out of bounds for {selection:?} {kind:?} {width}px",
                            inspector_rect.width()
                        );
                        assert!(
                            central_rect.width() >= width * 0.5 - 0.5,
                            "viewport width {} below 50% of {width}px for {selection:?} {kind:?} (tree {}, inspector {})",
                            central_rect.width(),
                            tree_rect.width(),
                            inspector_rect.width()
                        );
                        assert!(
                            central_rect.left() >= tree_rect.right() - 0.5
                                && central_rect.right() <= inspector_rect.left() + 0.5,
                            "viewport overlaps panels: central={central_rect:?} tree={tree_rect:?} inspector={inspector_rect:?}"
                        );
                        let current = (
                            tree_rect.width(),
                            inspector_rect.width(),
                            central_rect.width(),
                        );
                        if frame >= 2
                            && let Some(prev) = previous
                        {
                            assert!(
                                (current.0 - prev.0).abs() <= 0.5
                                    && (current.1 - prev.1).abs() <= 0.5
                                    && (current.2 - prev.2).abs() <= 0.5,
                                "layout ratcheted on frame {frame} for {selection:?} {kind:?}: {prev:?} -> {current:?}"
                            );
                        }
                        previous = Some(current);
                    }
                }
            }
        }
    }

    #[test]
    fn open_combo_popup_does_not_grow_panels() {
        use egui::{Event, PointerButton};
        use fema_core::case::AnalysisKind;

        let ctx = egui::Context::default();
        let screen = egui::Rect::from_min_size(egui::pos2(0.0, 0.0), egui::vec2(1280.0, 800.0));
        let mut state = layout_fixture(TreeItem::Analysis, AnalysisKind::ThermalTransient);
        state.section_open = false;
        let mut combo_rect = egui::Rect::NOTHING;
        let mut selected = 0_usize;
        let mut saw_popup = false;
        for frame in 0..10 {
            let events = match frame {
                2 => vec![
                    Event::PointerMoved(combo_rect.center()),
                    Event::PointerButton {
                        pos: combo_rect.center(),
                        button: PointerButton::Primary,
                        pressed: true,
                        modifiers: egui::Modifiers::default(),
                    },
                ],
                3 => vec![Event::PointerButton {
                    pos: combo_rect.center(),
                    button: PointerButton::Primary,
                    pressed: false,
                    modifiers: egui::Modifiers::default(),
                }],
                _ => Vec::new(),
            };
            let input = egui::RawInput {
                screen_rect: Some(screen),
                events,
                ..Default::default()
            };
            let mut tree_rect = egui::Rect::NOTHING;
            let mut inspector_rect = egui::Rect::NOTHING;
            let mut central_rect = egui::Rect::NOTHING;
            let output = ctx.run_ui(input, |ui| {
                let window_width = 1280.0_f32;
                let r = egui::Panel::left(TREE_PANEL_ID)
                    .resizable(true)
                    .default_size(TREE_DEFAULT_WIDTH.min(tree_max_width(window_width)))
                    .size_range(TREE_MIN_WIDTH..=tree_max_width(window_width))
                    .show(ui, |ui| {
                        ui.set_max_width(ui.available_width());
                        crate::panels::tree::show(ui, &mut state);
                    });
                tree_rect = r.response.rect;
                let r = egui::Panel::right(INSPECTOR_PANEL_ID)
                    .resizable(true)
                    .default_size(INSPECTOR_DEFAULT_WIDTH.min(inspector_max_width(window_width)))
                    .size_range(INSPECTOR_MIN_WIDTH..=inspector_max_width(window_width))
                    .show(ui, |ui| {
                        ui.set_max_width(ui.available_width());
                        let combo = egui::ComboBox::from_id_salt("layout_test_combo")
                            .selected_text(format!("selection {selected}"))
                            .show_ui(ui, |ui| {
                                for i in 0..5 {
                                    let label = format!("a long option label number {i}");
                                    if ui.selectable_label(i == selected, label).clicked() {
                                        selected = i;
                                    }
                                }
                            });
                        combo_rect = combo.response.rect;
                    });
                inspector_rect = r.response.rect;
                egui::CentralPanel::default().show(ui, |ui| {
                    central_rect = ui.available_rect_before_wrap();
                    let _ = ui.allocate_rect(central_rect, egui::Sense::hover());
                });
            });
            if frame >= 4 {
                let mut texts = Vec::new();
                for clipped in &output.shapes {
                    crate::panels::common::collect_texts(&clipped.shape, &mut texts);
                }
                if texts
                    .iter()
                    .any(|text| text == "a long option label number 1")
                {
                    saw_popup = true;
                }
            }
            output.drop_without_applying_deltas();
            assert!(tree_rect.width() <= TREE_MAX_WIDTH + 0.5);
            assert!(inspector_rect.width() <= INSPECTOR_MAX_WIDTH + 0.5);
            assert!(central_rect.width() >= 640.0 - 0.5);
        }
        assert!(saw_popup, "combo popup was opened during the test");
    }
}
