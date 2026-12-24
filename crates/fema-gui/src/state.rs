//! GUI shared state — task M4-01.
//!
//! [`AppState`] follows contracts §16: one shared document/state struct that
//! every panel operates on (`pub fn show(ui: &mut egui::Ui, state: &mut
//! AppState)`); panels never own data.
//!
//! `quality` (contracts §16) holds the latest mesh-quality report
//! (`fema_post::summary::MeshQualityReport`); it is `None` on a fresh state
//! and populated by the background job frame loop when a Mesh/Solve/Report
//! job finishes (`jobs::apply_done`), then cleared by `clear_derived`.

use std::collections::{BTreeMap, BTreeSet, HashMap, VecDeque};
use std::path::{Path, PathBuf};
use std::sync::Arc;

use serde::{Deserialize, Serialize};
use tracing::warn;

use fema_core::Mesh;
use fema_core::case::{
    AnalysisKind, Case, CaseMeta, GeometrySpec, OutputSpec, SolverSpec, ValidationReport,
};
use fema_core::ids::{EntityTag, Vec3};
use fema_core::material::{MaterialError, MaterialLibrary};
use fema_core::progress::LogLevel;
use fema_core::tools::ToolPaths;
use fema_geometry::GeometryModel;
use fema_post::MeshQualityReport;
use fema_post::results::ResultSet;
use fema_post::streamlines::Streamline;
use fema_post::viz::{Colormap, SkinMesh};

use crate::camera::Camera;
pub use crate::export::ExportAction;
use crate::jobs::JobState;

/// Maximum number of entries kept in the recent-files list.
pub const MAX_RECENT_FILES: usize = 10;

/// Maximum number of lines kept in [`AppState::log`] (older lines are dropped).
pub const MAX_LOG_LINES: usize = 5000;

/// GUI configuration file (`~/.config/fema/gui.toml`).
///
/// Contracts §7 defines `~/.config/fema/config.toml` for tool paths
/// ([`fema_core::config::FemaConfig`]); the GUI-specific settings live in a
/// sibling file `gui.toml`, which is a plain serde-toml document handled here
/// (there is no fema-core support for it yet). Currently it stores only the
/// recent-files list.
const GUI_CONFIG_FILE: &str = "gui.toml";

/// Builds the startup material library: the user file
/// (`<config>/fema/materials.toml`) overlaid on the built-ins. A **broken**
/// user file must degrade to [`MaterialLibrary::builtin`] — never to an
/// empty library (the materials panel would be unusable) — and yields the
/// load error so the caller mirrors the warning into the log panel. `dirs`
/// parameterizes the config root (headless tests pass a tempdir).
fn material_library(dirs: Option<&Path>) -> (Arc<MaterialLibrary>, Option<MaterialError>) {
    match MaterialLibrary::load_user(dirs) {
        Ok(library) => (Arc::new(library), None),
        Err(err) => (MaterialLibrary::builtin(), Some(err)),
    }
}

/// Shared application state (contracts §16). All panels operate on this.
#[derive(Debug, Clone)]
pub struct AppState {
    /// The case document (always valid serde-wise).
    pub case: Case,
    /// Path of the currently open case file; `None` for a fresh untitled
    /// document.
    pub case_path: Option<PathBuf>,
    /// `true` when the document has unsaved modifications.
    pub dirty: bool,
    /// Loaded CAD geometry (filled by the geometry/meshing tasks).
    pub geometry: Option<Arc<GeometryModel>>,
    /// Loaded FEM mesh (filled by the meshing task).
    pub mesh: Option<Arc<Mesh>>,
    /// Latest mesh-quality report (contracts §16; `None` on a fresh state,
    /// populated by [`crate::jobs::apply_done`] when a Mesh/Solve/Report job
    /// finishes, cleared by [`AppState::clear_derived`]).
    pub quality: Option<MeshQualityReport>,
    /// Faces currently selected / hovered in the viewport (M4-05).
    pub selection: Selection,
    /// Which item the model tree panel has selected (M4-10).
    pub tree_selection: TreeItem,
    /// Viewport display settings (camera, display mode, section plane, …).
    pub view: ViewSettings,
    /// Loaded analysis results (M4-17).
    pub results: Option<LoadedResults>,
    /// Background job state (M4-16).
    pub jobs: JobState,
    /// Bounded log-panel history (most recent last), as a ring buffer so
    /// [`AppState::push_log`] appends in O(1) — the solver streams one line
    /// per iteration through it.
    pub log: VecDeque<LogLine>,
    /// Whether the log panel auto-scrolls to the newest line (M4-16,
    /// additive to §16).
    pub log_auto_scroll: bool,
    /// Latest case validation report (M4-24).
    pub validation: Option<ValidationReport>,
    /// Cached dependency-status lines (gmsh/OpenFOAM found or not,
    /// version-probed) of the last "Validate" run (M4-24, additive to §16).
    ///
    /// Empty until the first run; between runs the validation panel falls
    /// back to the cheap `ToolPaths::require` found/missing check.
    pub tool_status: Vec<fema_pipeline::check::CheckLine>,
    /// Pending "Save anyway?" confirmation path (M4-24, additive to §16).
    ///
    /// `Some(path)` = a save to `path` was blocked by validation errors and
    /// the confirmation dialog is open; confirming saves to `path` even
    /// though errors remain (it is the user's file). Cleared by either
    /// dialog button and when a different document is opened.
    pub save_confirm: Option<PathBuf>,
    /// Names of the probes currently shown in the probe time-history plot
    /// (M4-23, additive to §16).
    ///
    /// Cleared and re-seeded with **all** probe names on every successful
    /// [`load_results`](crate::results_view::load_results) (thermal
    /// summaries seed all names; non-thermal summaries leave it empty) —
    /// stale toggles from a previous results directory never survive a
    /// load. The probe plot's checkboxes toggle names in and out; cleared
    /// with the rest of the derived data.
    pub probe_visibility: BTreeSet<String>,
    /// Material library (built-ins overlaid with the user file).
    pub library: Arc<MaterialLibrary>,
    /// Detected external tool paths (contracts §7).
    pub tools: ToolPaths,
    /// Bumped whenever geometry/mesh/results change so the renderer re-uploads
    /// its GPU resources (M4-03).
    pub scene_version: u64,
    /// Cache of computed streamlines keyed by a hash of the streamline
    /// settings, result identity and result step (additive to contracts §16,
    /// task M4-22).
    ///
    /// Streamline integration is recomputed only when the key changes; the
    /// render path reads from this cache instead of integrating per frame.
    /// Cleared on result reloads, step/field selection changes, streamline
    /// settings changes and [`AppState::clear_derived`] (contract §16, W10-4).
    pub streamline_cache: HashMap<u64, Vec<Streamline>>,
    /// Recently opened case files, newest first.
    ///
    /// Additive extension to §16 (task M4-01), persisted in
    /// `~/.config/fema/gui.toml`.
    pub recent_files: Vec<PathBuf>,
    /// Override of the GUI config path used by
    /// [`persist_recent_files`](crate::state::persist_recent_files)
    /// (additive to §16). `None` = the real user config
    /// (`~/.config/fema/gui.toml`).
    ///
    /// Headless tests set this to a tempdir path so save/open paths can be
    /// exercised without touching the user's real config file.
    pub gui_config_override: Option<PathBuf>,
    /// Whether exported viewport PNGs get a case-name + UTC-date watermark at
    /// the bottom-left (M4-25, additive to contracts §16; default `false`).
    pub export_watermark: bool,
    /// Pending viewport export action requested by the Results panel
    /// (M4-25, additive to contracts §16). The app shell handles and clears it
    /// after the current frame has rendered, because the Results panel has no
    /// access to the renderer. `None` when no export is pending.
    pub export_request: Option<ExportAction>,
    /// Whether the bottom log drawer is expanded (UI-only, additive).
    pub log_open: bool,
    /// Whether the right inspector is showing validation instead of the
    /// selected tree item's editor (UI-only, additive).
    pub show_validation: bool,
    /// Whether the section-plane controls are shown in the right inspector
    /// (UI-only, additive).
    pub section_open: bool,
    /// Geometry spec captured by the most recent successful import
    /// (additive). Compared with `case.geometry` to flag stale imports after
    /// STL option edits; `None` before the first import.
    pub imported_geometry_spec: Option<GeometrySpec>,
    /// Last geometry-import error, kept visible in the Geometry panel until
    /// the next import attempt or file choice (additive).
    pub geometry_import_error: Option<String>,
}

impl AppState {
    /// Resolves `[geometry].file` against the case file's directory, falling
    /// back to the current working directory for unsaved documents.
    #[must_use]
    pub fn resolve_geometry_path(&self) -> PathBuf {
        let file = &self.case.geometry.file;
        if file.is_absolute() {
            file.clone()
        } else if let Some(dir) = self.case_path.as_deref().and_then(Path::parent) {
            dir.join(file)
        } else {
            std::env::current_dir().map_or_else(|_| file.clone(), |cwd| cwd.join(file))
        }
    }
}

/// Face selection state (contracts §16).
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Selection {
    /// Entity tags of the selected faces (empty = nothing selected).
    pub faces: BTreeSet<EntityTag>,
    /// Face currently under the mouse cursor, if any (M4-05).
    pub hovered_face: Option<EntityTag>,
}

/// Model tree selection (contracts §16, M4-10).
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub enum TreeItem {
    /// Nothing selected.
    #[default]
    None,
    /// The `[geometry]` item.
    Geometry,
    /// A named group under `[groups]`.
    Group(String),
    /// A `[[material]]` assignment by index.
    Material(usize),
    /// A `[[bc]]` entry by index.
    Bc(usize),
    /// A `[[load]]` entry by index.
    Load(usize),
    /// The `[mesh]` item.
    Mesh,
    /// The `[case]`/analysis item.
    Analysis,
    /// The results item.
    Results,
}

/// Viewport display settings (contracts §16).
///
/// The sub-types are minimal stubs here; the tasks that own them extend them
/// additively (M4-08 section planes, M4-18 contours, M4-19 deformation,
/// M4-20 vectors, M4-22 streamlines).
#[derive(Debug, Clone, PartialEq)]
pub struct ViewSettings {
    /// Turntable camera (M4-02).
    pub camera: Camera,
    /// Show mesh edges.
    pub show_edges: bool,
    /// Colour faces by element quality (M4-09).
    pub show_quality: bool,
    /// Optional section plane (M4-08).
    pub section: Option<SectionPlane>,
    /// What to display in the viewport.
    pub display: DisplayMode,
    /// Contour-plot settings (M4-18).
    pub contour: ContourSettings,
    /// Deformation scale factor; 0 = undeformed (M4-19).
    pub deform_scale: f64,
    /// Animate modal shapes (M4-19).
    pub animate: bool,
    /// Display frequency of the mode animation [Hz] (M4-19, additive to
    /// contracts §16; independent of the physical eigenfrequency, 0.5–5 Hz).
    pub animate_hz: f64,
    /// Overlay the undeformed wireframe while showing a deformed shape
    /// (M4-19, additive to contracts §16).
    pub show_original: bool,
    /// Vector glyph plot settings; `None` = off (M4-20).
    pub vectors: Option<VectorSettings>,
    /// Streamline settings; `None` = off (M4-22).
    pub streamlines: Option<StreamlineSettings>,
}

impl Default for ViewSettings {
    fn default() -> Self {
        Self {
            camera: Camera::default(),
            show_edges: true,
            show_quality: false,
            section: None,
            display: DisplayMode::Geometry,
            contour: ContourSettings::default(),
            deform_scale: 1.0,
            animate: false,
            animate_hz: 1.0,
            show_original: false,
            vectors: None,
            streamlines: None,
        }
    }
}

/// One section plane (contracts §16 comment: origin, normal, enabled; M4-08).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SectionPlane {
    /// A point on the plane, in model units.
    pub origin: Vec3,
    /// Plane normal; faces are clipped on its negative side.
    pub normal: Vec3,
    /// Whether the plane is active.
    pub enabled: bool,
}

/// What the viewport displays (contracts §16).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum DisplayMode {
    /// CAD geometry faces.
    #[default]
    Geometry,
    /// The FEM mesh (M4-09).
    Mesh,
    /// Result field contours (M4-17/M4-18).
    Result,
}

/// Contour-plot settings (contracts §16; extended by M4-18).
#[derive(Debug, Clone, PartialEq)]
pub struct ContourSettings {
    /// Result field name; `None` = none selected yet (M4-17).
    pub field: Option<String>,
    /// Component index for vector fields.
    pub component: usize,
    /// Derive the range from the data instead of using `min`/`max`.
    pub auto_range: bool,
    /// Lower contour bound (when `auto_range` is off).
    pub min: f64,
    /// Upper contour bound (when `auto_range` is off).
    pub max: f64,
    /// Colour map.
    pub colormap: Colormap,
    /// Number of discrete colour bands on the legend.
    pub bands: usize,
}

impl Default for ContourSettings {
    fn default() -> Self {
        Self {
            field: None,
            component: 0,
            auto_range: true,
            min: 0.0,
            max: 1.0,
            colormap: Colormap::Viridis,
            bands: 16,
        }
    }
}

/// How vector glyph arrows are colored (task M4-20).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum VectorColorMode {
    /// A single solid accent color.
    #[default]
    Solid,
    /// Colormap over the vector magnitude.
    Magnitude,
}

/// Vector glyph plot settings (contracts §16; filled in by M4-20).
#[derive(Debug, Clone, PartialEq)]
pub struct VectorSettings {
    /// Result field to draw; `None` = the first 3-component nodal field.
    pub field: Option<String>,
    /// Target number of arrows (0 is treated as 1; capped at 2000 arrows).
    pub density: usize,
    /// Display length multiplier (relative to the skin diagonal; see
    /// `glyphs::GLYPH_LENGTH_FRACTION`).
    pub scale: f64,
    /// Solid accent or magnitude colormap coloring.
    pub color_mode: VectorColorMode,
    /// Colormap used when `color_mode == Magnitude`.
    pub colormap: Colormap,
}

impl Default for VectorSettings {
    fn default() -> Self {
        Self {
            field: None,
            density: 400,
            scale: 1.0,
            color_mode: VectorColorMode::Solid,
            colormap: Colormap::Viridis,
        }
    }
}

/// How streamline seed points are generated (task M4-22).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum StreamlineSeedMode {
    /// User-typed seed points ([`StreamlineSettings::seed_points`]).
    #[default]
    Points,
    /// Points sampled uniformly on the skin triangles of a face group.
    FaceGroup,
    /// A regular grid on a user plane.
    Plane,
}

/// Which scalar colors the streamlines (task M4-22).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum StreamlineColorBy {
    /// Velocity magnitude of the integrated field.
    #[default]
    VelocityMagnitude,
    /// Pressure field sampled along the streamline (when available).
    Pressure,
}

/// Streamline plot settings (contracts §16; filled in by M4-22).
#[derive(Debug, Clone, PartialEq)]
pub struct StreamlineSettings {
    /// Velocity vector field used for integration; `None` = the first
    /// 3-component nodal field of the current step.
    pub field: Option<String>,
    /// Optional pressure field used when `color_by == Pressure`.
    pub scalar_field: Option<String>,
    /// Scalar used for coloring.
    pub color_by: StreamlineColorBy,
    /// Seed-point generation mode.
    pub seed_mode: StreamlineSeedMode,
    /// Seed points for [`StreamlineSeedMode::Points`].
    pub seed_points: Vec<Vec3>,
    /// Face group name (UI convenience; resolved into `seed_faces`).
    pub seed_group: Option<String>,
    /// Face tags sampled in [`StreamlineSeedMode::FaceGroup`] mode.
    pub seed_faces: Vec<EntityTag>,
    /// A point on the seed plane [m].
    pub plane_origin: Vec3,
    /// Seed plane normal (any non-zero length).
    pub plane_normal: Vec3,
    /// Grid spacing on the seed plane [m]; `<= 0` = automatic.
    pub plane_spacing: f64,
    /// Maximum number of streamlines/seeds.
    pub max_count: usize,
    /// Maximum RK2 steps per direction (passed to M4-21).
    pub max_steps: usize,
    /// Step length relative to the local element size (M4-21).
    pub step_rel: f64,
    /// Integrate both upstream and downstream from each seed.
    pub both_directions: bool,
    /// RNG seed for deterministic face-group sampling.
    pub seed: u64,
    /// Colormap used for the scalar coloring.
    pub colormap: Colormap,
    /// Number of discrete color bands (0/1 = continuous).
    pub bands: usize,
    /// Auto range based on the scalar values (otherwise `min`/`max`).
    pub auto_range: bool,
    /// Manual color-scale lower bound.
    pub min: f64,
    /// Manual color-scale upper bound.
    pub max: f64,
}

impl Default for StreamlineSettings {
    fn default() -> Self {
        Self {
            field: None,
            scalar_field: None,
            color_by: StreamlineColorBy::VelocityMagnitude,
            seed_mode: StreamlineSeedMode::Points,
            seed_points: Vec::new(),
            seed_group: None,
            seed_faces: Vec::new(),
            plane_origin: [0.0; 3],
            plane_normal: [0.0, 0.0, 1.0],
            plane_spacing: 0.0,
            max_count: 50,
            max_steps: 500,
            step_rel: 0.3,
            both_directions: false,
            seed: 0x9E37_79B9_7F4A_7C15,
            colormap: Colormap::Viridis,
            bands: 0,
            auto_range: true,
            min: 0.0,
            max: 1.0,
        }
    }
}

/// Loaded analysis results (contracts §16; populated by M4-17).
#[derive(Debug, Clone)]
pub struct LoadedResults {
    /// Results directory (`<name>.results/`).
    pub dir: PathBuf,
    /// The loaded result set.
    pub set: Arc<ResultSet>,
    /// Extracted boundary skin used for contour rendering.
    pub skin: Arc<SkinMesh>,
    /// Index into [`ResultSet::steps`] currently displayed.
    pub step: usize,
}

/// One line of the log panel (contracts §16).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LogLine {
    /// Severity of the line.
    pub level: LogLevel,
    /// Where the line came from (e.g. "case", "gmsh", "simpleFoam").
    pub source: String,
    /// The message itself.
    pub text: String,
}

impl AppState {
    /// A fresh, untitled document with the environment defaults (material
    /// library, tool paths, recent files) detected up front.
    #[must_use]
    pub fn new() -> Self {
        let (library, library_warning) = material_library(dirs::config_dir().as_deref());
        Self::with_material_library(
            library,
            library_warning,
            ToolPaths::detect(),
            load_recent_files(),
        )
    }

    /// **Test-only constructor**: a fresh, untitled document built entirely
    /// from deterministic in-memory defaults — the built-in material
    /// library, an empty recent-files list and `ToolPaths::default()` (no
    /// tools detected).
    ///
    /// Unlike [`AppState::new`], this never reads the user's real
    /// `~/.config/fema/{gui,materials,config}.toml` and never probes `PATH`,
    /// so headless tests are hermetic and their outcomes cannot depend on
    /// the developer's environment (e.g. a user `materials.toml` redefining
    /// `Al6061-T6`). Production code must use [`AppState::new`].
    #[must_use]
    pub fn for_tests() -> Self {
        Self::with_material_library(
            MaterialLibrary::builtin(),
            None,
            ToolPaths::default(),
            Vec::new(),
        )
    }

    /// Finishes the fresh untitled state with the given material library,
    /// mirroring a library-load warning into the log panel (the log panel is
    /// the visible surface at startup). Private seam so the fallback
    /// behaviour is testable headlessly; `tools` and `recent_files` are
    /// injected so the test-only [`AppState::for_tests`] can stay hermetic.
    fn with_material_library(
        library: Arc<MaterialLibrary>,
        library_warning: Option<MaterialError>,
        tools: ToolPaths,
        recent_files: Vec<PathBuf>,
    ) -> Self {
        let mut this = Self {
            case: blank_case(),
            case_path: None,
            dirty: false,
            geometry: None,
            mesh: None,
            quality: None,
            selection: Selection::default(),
            tree_selection: TreeItem::None,
            view: ViewSettings::default(),
            results: None,
            jobs: JobState::default(),
            log: VecDeque::new(),
            log_auto_scroll: true,
            validation: None,
            tool_status: Vec::new(),
            save_confirm: None,
            probe_visibility: BTreeSet::new(),
            library,
            tools,
            scene_version: 0,
            streamline_cache: HashMap::new(),
            recent_files,
            gui_config_override: None,
            export_watermark: false,
            export_request: None,
            log_open: false,
            show_validation: false,
            section_open: false,
            imported_geometry_spec: None,
            geometry_import_error: None,
        };
        if let Some(err) = library_warning {
            warn!(
                error = %err,
                "failed to load the user material file; using built-in materials only"
            );
            this.push_log(
                LogLevel::Warn,
                "materials",
                format!(
                    "failed to load the user material file ({err}); \
                     using the built-in materials only"
                ),
            );
        }
        this
    }

    /// Window title: `"*<case-name> — FEMA"`; the `*` marks unsaved changes.
    #[must_use]
    pub fn window_title(&self) -> String {
        let star = if self.dirty { "*" } else { "" };
        format!("{star}{} — FEMA", self.case.case.name)
    }

    /// Appends one line to the log-panel history, dropping the oldest lines
    /// beyond [`MAX_LOG_LINES`]. Both ends are O(1): the history is a
    /// [`VecDeque`] ring buffer because a running solver pushes one line per
    /// iteration ([`crate::jobs::JobEvent::Residuals`]).
    pub fn push_log(
        &mut self,
        level: LogLevel,
        source: impl Into<String>,
        text: impl Into<String>,
    ) {
        while self.log.len() >= MAX_LOG_LINES {
            self.log.pop_front();
        }
        self.log.push_back(LogLine {
            level,
            source: source.into(),
            text: text.into(),
        });
        if level == LogLevel::Error {
            self.log_open = true;
        }
    }

    /// Bumps [`AppState::scene_version`]; call whenever geometry, mesh or
    /// results change so the renderer re-uploads its GPU resources.
    pub fn touch_scene(&mut self) {
        self.scene_version += 1;
    }

    /// Drops all per-case derived data (geometry, mesh, quality, results,
    /// validation, selection) — used when a different case file is opened.
    pub fn clear_derived(&mut self) {
        self.geometry = None;
        self.mesh = None;
        self.quality = None;
        self.results = None;
        self.validation = None;
        self.tool_status = Vec::new();
        // A pending "Save anyway?" from the previous document must never
        // confirm-save the newly opened document to the old path.
        self.save_confirm = None;
        self.selection = Selection::default();
        self.tree_selection = TreeItem::None;
        self.show_validation = false;
        self.imported_geometry_spec = None;
        self.geometry_import_error = None;
        self.probe_visibility = BTreeSet::new();
        self.jobs.residuals.clear();
        self.streamline_cache.clear();
        self.touch_scene();
    }
}

impl Default for AppState {
    fn default() -> Self {
        Self::new()
    }
}

/// A minimal, valid in-memory case for a fresh untitled document.
#[must_use]
pub fn blank_case() -> Case {
    Case {
        case: CaseMeta {
            name: "untitled".to_owned(),
            analysis: AnalysisKind::StructuralStatic,
            description: None,
        },
        geometry: GeometrySpec {
            file: PathBuf::from("untitled.step"),
            stl_scale: None,
            stl_feature_angle: None,
        },
        mesh: None,
        groups: BTreeMap::new(),
        materials: Vec::new(),
        bcs: Vec::new(),
        loads: Vec::new(),
        modal: None,
        time: None,
        probes: Vec::new(),
        cfd: None,
        solver: SolverSpec::default(),
        output: OutputSpec::default(),
    }
}

/// On-disk shape of `~/.config/fema/gui.toml` (currently only the recent-files
/// list; extended additively by later tasks).
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct GuiConfig {
    /// Recently opened case files, newest first.
    #[serde(default)]
    recent_files: Vec<String>,
}

/// Path of the GUI config file: `$XDG_CONFIG_HOME/fema/gui.toml`, falling back
/// to `~/.config/fema/gui.toml`. `None` when no config directory exists (the
/// recent list is then simply not persisted).
#[must_use]
pub fn gui_config_path() -> Option<PathBuf> {
    dirs::config_dir().map(|dir| dir.join("fema").join(GUI_CONFIG_FILE))
}

/// Reads the recent-files list from `path`. A missing file yields an empty
/// list; a present but unreadable/unparseable file is reported via `tracing`
/// and yields an empty list (the GUI must always start).
#[must_use]
pub fn load_recent_files_from(path: &Path) -> Vec<PathBuf> {
    match std::fs::read_to_string(path) {
        Ok(text) => match toml::from_str::<GuiConfig>(&text) {
            Ok(config) => config.recent_files.into_iter().map(PathBuf::from).collect(),
            Err(err) => {
                warn!(path = %path.display(), error = %err, "invalid GUI config file; ignoring it");
                Vec::new()
            }
        },
        Err(err) if err.kind() == std::io::ErrorKind::NotFound => Vec::new(),
        Err(err) => {
            warn!(path = %path.display(), error = %err, "cannot read GUI config file; ignoring it");
            Vec::new()
        }
    }
}

/// Writes the recent-files list to `path`, creating the parent directory if
/// needed. Failures are reported via `tracing` (best-effort persistence).
pub fn save_recent_files_to(path: &Path, recent: &[PathBuf]) {
    let config = GuiConfig {
        recent_files: recent.iter().map(|p| p.display().to_string()).collect(),
    };
    let write = || -> std::io::Result<()> {
        if let Some(parent) = path.parent() {
            std::fs::create_dir_all(parent)?;
        }
        let text = toml::to_string_pretty(&config)
            .map_err(|err| std::io::Error::new(std::io::ErrorKind::InvalidData, err))?;
        std::fs::write(path, text)
    };
    if let Err(err) = write() {
        warn!(path = %path.display(), error = %err, "cannot write GUI config file");
    }
}

/// Loads the recent-files list from [`gui_config_path`].
#[must_use]
pub fn load_recent_files() -> Vec<PathBuf> {
    match gui_config_path() {
        Some(path) => load_recent_files_from(&path),
        None => Vec::new(),
    }
}

/// Persists the recent-files list to [`gui_config_path`] (best effort).
pub fn save_recent_files(recent: &[PathBuf]) {
    if let Some(path) = gui_config_path() {
        save_recent_files_to(&path, recent);
    }
}

/// Persists [`AppState::recent_files`] through the app's persistence paths:
/// to [`AppState::gui_config_override`] when set (headless tests point this
/// at a tempdir so they never touch the user's real config), otherwise to
/// [`gui_config_path`] (best effort).
pub fn persist_recent_files(state: &AppState) {
    match &state.gui_config_override {
        Some(path) => save_recent_files_to(path, &state.recent_files),
        None => save_recent_files(&state.recent_files),
    }
}

/// Inserts `path` at the front of the recent list, removing duplicates and
/// capping the list at [`MAX_RECENT_FILES`] entries.
///
/// `path` is canonicalized first so that different spellings of the same file
/// (relative paths, `..` segments, symlinks) dedupe to a single entry and are
/// persisted as one absolute path. Canonicalization is the single point of
/// entry here — both call sites in `app.rs` (`open_case`, `save_case_to`) go
/// through this function. When the file cannot be canonicalized (e.g. it was
/// moved or deleted), the raw path is stored as-is (warn + fallback, like the
/// corruption handling in [`load_recent_files_from`]).
pub fn push_recent(recent: &mut Vec<PathBuf>, path: &Path) {
    let path = std::fs::canonicalize(path).unwrap_or_else(|err| {
        warn!(
            path = %path.display(),
            error = %err,
            "cannot canonicalize recent-file path; storing it as-is"
        );
        path.to_owned()
    });
    recent.retain(|p| p != &path);
    recent.insert(0, path);
    recent.truncate(MAX_RECENT_FILES);
}

#[cfg(test)]
mod tests {
    use super::*;

    fn make_recent(paths: &[&str]) -> Vec<PathBuf> {
        paths.iter().map(PathBuf::from).collect()
    }

    #[test]
    fn blank_case_round_trips_through_toml() {
        let case = blank_case();
        let text = case.to_toml_string().expect("blank case must serialize");
        let parsed = Case::from_toml_str(&text).expect("blank case TOML must parse");
        assert_eq!(case, parsed);
        assert_eq!(parsed.case.name, "untitled");
        assert_eq!(parsed.case.analysis, AnalysisKind::StructuralStatic);
    }

    #[test]
    fn window_title_marks_dirty_documents() {
        let mut state = AppState {
            case: blank_case(),
            ..AppState::for_tests()
        };
        assert_eq!(state.window_title(), "untitled — FEMA");
        state.dirty = true;
        assert_eq!(state.window_title(), "*untitled — FEMA");
    }

    #[test]
    fn push_log_is_bounded_and_ordered() {
        let mut state = AppState {
            case: blank_case(),
            ..AppState::for_tests()
        };
        for i in 0..(MAX_LOG_LINES + 20) {
            state.push_log(LogLevel::Info, "test", format!("line {i}"));
        }
        assert_eq!(state.log.len(), MAX_LOG_LINES);
        assert_eq!(
            state.log.back().expect("non-empty").text,
            format!("line {}", MAX_LOG_LINES + 19)
        );
        assert_eq!(state.log.front().expect("non-empty").text, "line 20");
    }

    #[test]
    fn clear_derived_resets_derived_data_and_bumps_scene() {
        let mut state = AppState {
            case: blank_case(),
            ..AppState::for_tests()
        };
        state.selection.faces.insert(1);
        state.scene_version = 5;
        state.quality = Some(MeshQualityReport {
            n_nodes: 1,
            n_tets: 1,
            n_boundary_tris: 1,
            min_quality: 0.5,
            avg_quality: 0.5,
            min_jacobian_ratio: 1.0,
            histogram: [0, 0, 0, 0, 0, 0, 0, 0, 0, 1],
            n_poor: 0,
            n_inverted: 0,
            worst_elements: Vec::new(),
            warnings: Vec::new(),
        });
        state.clear_derived();
        assert_eq!(state.selection, Selection::default());
        assert_eq!(state.tree_selection, TreeItem::None);
        assert_eq!(state.scene_version, 6);
        assert!(state.geometry.is_none());
        assert!(state.quality.is_none());
    }

    #[test]
    fn push_recent_dedupes_fronts_and_caps() {
        let mut recent = make_recent(&["/a/case.toml", "/b/case.toml"]);
        push_recent(&mut recent, Path::new("/c/case.toml"));
        assert_eq!(
            recent,
            make_recent(&["/c/case.toml", "/a/case.toml", "/b/case.toml"])
        );
        push_recent(&mut recent, Path::new("/a/case.toml"));
        assert_eq!(
            recent,
            make_recent(&["/a/case.toml", "/c/case.toml", "/b/case.toml"])
        );
        for i in 0..(MAX_RECENT_FILES + 5) {
            push_recent(&mut recent, Path::new(&format!("/r{i}/case.toml")));
        }
        assert_eq!(recent.len(), MAX_RECENT_FILES);
        assert_eq!(
            recent[0],
            PathBuf::from(format!("/r{}/case.toml", MAX_RECENT_FILES + 4))
        );
    }

    #[test]
    fn push_recent_canonicalizes_duplicate_spellings() {
        let dir = tempfile::tempdir().expect("tempdir");
        let file = dir.path().join("case.toml");
        std::fs::write(&file, "").expect("write fixture");
        // The same file reached through a `.` segment must dedupe to one entry.
        let roundabout = dir.path().join(".").join("case.toml");
        let mut recent = Vec::new();
        push_recent(&mut recent, &roundabout);
        push_recent(&mut recent, &file);
        let expected = file.canonicalize().expect("canonical path");
        assert_eq!(recent, vec![expected]);
    }

    #[test]
    fn recent_files_round_trip_in_tempdir() {
        let dir = tempfile::tempdir().expect("tempdir");
        let path = dir.path().join("fema").join("gui.toml");
        assert!(
            load_recent_files_from(&path).is_empty(),
            "missing file = empty list"
        );
        save_recent_files_to(&path, &make_recent(&["/a/case.toml", "/b/case.toml"]));
        assert_eq!(
            load_recent_files_from(&path),
            make_recent(&["/a/case.toml", "/b/case.toml"])
        );
        // The file must live where the task says: <config>/fema/gui.toml.
        assert_eq!(
            path.file_name()
                .map(std::ffi::OsStr::to_string_lossy)
                .as_deref(),
            Some("gui.toml")
        );
    }

    #[test]
    fn broken_recent_files_fall_back_to_empty() {
        let dir = tempfile::tempdir().expect("tempdir");
        let path = dir.path().join("gui.toml");
        std::fs::write(&path, "not = [valid toml").expect("write fixture");
        assert!(load_recent_files_from(&path).is_empty());
    }

    /// S1 regression: a broken user material file must degrade to the
    /// **built-in** library (never an empty one) and mirror the warning into
    /// the log panel.
    #[test]
    fn broken_user_material_file_falls_back_to_builtins_with_a_log_line() {
        let dir = tempfile::tempdir().expect("tempdir");
        let fema_dir = dir.path().join("fema");
        std::fs::create_dir_all(&fema_dir).expect("create config dir");
        std::fs::write(fema_dir.join("materials.toml"), "not = [valid toml")
            .expect("write broken materials fixture");

        let (library, warning) = material_library(Some(dir.path()));
        assert!(warning.is_some(), "the load failure must be reported");
        assert!(
            library.get("Al6061-T6").is_some(),
            "the fallback is the built-in library, not an empty one"
        );

        let state =
            AppState::with_material_library(library, warning, ToolPaths::default(), Vec::new());
        let log_line = state
            .log
            .iter()
            .find(|line| line.source == "materials")
            .expect("the warning must be mirrored into the log panel");
        assert_eq!(log_line.level, LogLevel::Warn);
        assert!(
            log_line.text.contains("materials.toml"),
            "the message must name the file: {}",
            log_line.text
        );
        assert!(
            log_line.text.contains("built-in"),
            "the message must say what was fallen back to: {}",
            log_line.text
        );
    }

    /// A healthy user material file overlays the built-ins without warning.
    #[test]
    fn valid_user_material_file_loads_without_warning() {
        let dir = tempfile::tempdir().expect("tempdir");
        let fema_dir = dir.path().join("fema");
        std::fs::create_dir_all(&fema_dir).expect("create config dir");
        std::fs::write(
            fema_dir.join("materials.toml"),
            "[[material]]\nname = \"UserAlloy\"\nmodel = \"isotropic\"\n\
             youngs_modulus = 70.0e9\npoisson_ratio = 0.33\ndensity = 2700.0\n",
        )
        .expect("write materials fixture");

        let (library, warning) = material_library(Some(dir.path()));
        assert!(warning.is_none(), "no warning for a healthy file");
        assert!(
            library.get("UserAlloy").is_some(),
            "the user material must be present"
        );
    }

    /// The test-only constructor is hermetic: built-in library, empty
    /// recents, no detected tools, no reads of `~/.config/fema`.
    #[test]
    fn for_tests_is_hermetic() {
        let state = AppState::for_tests();
        assert!(state.library.get("Al6061-T6").is_some(), "built-ins only");
        assert!(state.recent_files.is_empty(), "no user gui.toml read");
        assert_eq!(state.tools, ToolPaths::default(), "no PATH probing");
        assert_eq!(state.case, blank_case());
        assert!(!state.dirty);
    }
}
