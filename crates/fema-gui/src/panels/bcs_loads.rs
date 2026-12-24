//! Boundary condition & load panels — task M4-13.
//!
//! One panel edits the union of the case's `[[bc]]` and `[[load]]` entries in
//! place (`state.case.bcs` / `state.case.loads` — the serde schema types of
//! contracts §5). The analysis kind (`case.case.analysis`) selects the
//! physics:
//!
//! - **structural** → `fixed`/`pinned` supports and `force`/`pressure`/
//!   `gravity`/`remote` loads;
//! - **thermal** → `temperature`/`heat_flux`/`convection`/`radiation` BCs and
//!   `volume_heat`/`surface_heat` heat sources;
//! - **CFD** → the CFD patch BCs (`velocity_inlet`, `mass_flow_inlet`,
//!   `pressure_outlet`, `wall`, `slip`, `symmetry`, `far_field`); CFD has no
//!   loads.
//!
//! Type dropdowns only offer the types of the current analysis physics.
//! Entries of another physics are kept (never silently deleted when the
//! analysis kind changes): they are listed/edited greyed with an inline note
//! and flagged by [`Case::validate`](fema_core::case::Case::validate), and the
//! type dropdown lets the user convert them to an applicable type.
//!
//! A boundary condition or surface load needs a face group; `volume_heat`
//! needs a volume group (`volumes` non-empty, or the implicit `all` group).
//! Group dropdowns and type switches are entity-aware: they list/choose only
//! groups matching the entry's required entity kind, inline warnings flag a
//! stored group of the wrong kind, and **Add from selection** (which creates
//! a face group from `state.selection.faces`) is hidden for volume-targeted
//! entries. Volume groups are created in the Groups panel.
//!
//! The **Add from selection** actions (global add buttons and the per-entry
//! group editor) create a face group from `state.selection.faces` — reusing
//! an existing group whose face set already equals the selection — and
//! prefill the entry's `group` (or the new entry's group) with its name.
//!
//! Every mutation sets [`AppState::dirty`] and re-runs live validation via
//! [`refresh_validation`] (the M4-12 pattern); the entry editor shows the
//! diagnostics whose path is `bc[i]…` / `load[i]…` inline
//! ([`bc_entry_diagnostics`] / [`load_entry_diagnostics`]) and the list view
//! shows the section-level diagnostics (`bc` / `load`). BC/load edits do not
//! affect the scene in v1 (3D arrows are out of scope), so `scene_version` is
//! not bumped by them; creating a face group through the selection actions
//! delegates to the Groups panel helper, which bumps `scene_version`.

use egui::Ui;

use fema_core::case::{
    AnalysisKind, BcSpec, Coupling, Diagnostic, Dof, LoadSpec, Physics, Severity, ValidationReport,
};
use fema_core::groups::GroupDef;
use fema_core::ids::{EntityTag, Vec3};

use crate::panels::common::{self, combo, diagnostic_line, drag, drag_vec3, inline_error};
use crate::panels::groups::{add_group_from_selection_named, next_group_name};
use crate::panels::materials::refresh_validation;
use crate::panels::tree::remove_item as tree_remove_item;
use crate::state::{AppState, TreeItem};

// ---------------------------------------------------------------------------
// Documented editing defaults (used by add/type-change templates and ＋)
// ---------------------------------------------------------------------------

/// Default prescribed/ambient temperature [K] (20 °C).
const DEFAULT_TEMPERATURE: f64 = 293.15;

/// Default convection coefficient [W/(m²·K)].
const DEFAULT_CONVECTION_H: f64 = 10.0;

/// Default heat flux [W/m²] (zero).
const DEFAULT_HEAT_FLUX: f64 = 0.0;

/// Default emissivity when explicitly set (the schema default `None` means
/// "use the material emissivity").
const DEFAULT_EMISSIVITY: f64 = 0.5;

/// Default gravity acceleration vector [m/s²] (standard gravity along −z).
const DEFAULT_GRAVITY: Vec3 = [0.0, 0.0, -9.81];

/// Default flow velocity / force / moment vectors (zero).
const DEFAULT_VECTOR: Vec3 = [0.0, 0.0, 0.0];

/// Default mass flow rate [kg/s].
const DEFAULT_MASS_FLOW: f64 = 0.0;

/// Default pressure value [Pa] (gauge for CFD outlets/far-field).
const DEFAULT_PRESSURE: f64 = 0.0;

/// Default turbulence intensity fraction when added.
const DEFAULT_TURBULENCE_INTENSITY: f64 = 0.05;

/// Default turbulence length scale [m] when added.
const DEFAULT_LENGTH_SCALE: f64 = 0.1;

/// Placeholder group for required-group templates when the case has no
/// groups yet (mirrors the tree panel's template and is flagged by
/// validation).
const MISSING_GROUP_PLACEHOLDER: &str = "TODO";

/// DragValue speeds for the numeric fields.
const SPEED_TEMPERATURE: f64 = 1.0;
const SPEED_FLUX: f64 = 10.0;
const SPEED_CONVECTION: f64 = 1.0;
const SPEED_EMISSIVITY: f64 = 0.01;
const SPEED_VECTOR: f64 = 0.1;
const SPEED_POINT: f64 = 0.01;
const SPEED_FORCE: f64 = 1.0;
const SPEED_PRESSURE: f64 = 1000.0;
const SPEED_MASS_FLOW: f64 = 0.1;
const SPEED_POWER_DENSITY: f64 = 1000.0;
const SPEED_POWER: f64 = 1.0;
const SPEED_TURBULENCE: f64 = 0.01;
const SPEED_LENGTH: f64 = 0.01;

// ---------------------------------------------------------------------------
// Type descriptors and pure helpers (no egui; covered by unit tests)
// ---------------------------------------------------------------------------

/// Entity kind a group selector/entry requires.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum GroupEntityKind {
    /// Face groups: `[groups]` entries with a non-empty `faces` list.
    Faces,
    /// Volume groups: `[groups]` entries with a non-empty `volumes` list.
    Volumes,
}

impl GroupEntityKind {
    /// `true` when `def` selects at least one entity of this kind. Mixed
    /// groups (both faces and volumes) satisfy both requirements, matching
    /// `Case::validate` (`def.volumes.is_empty()` / `def.faces.is_empty()`
    /// checks) and the groups panel classification.
    fn matches(self, def: &GroupDef) -> bool {
        match self {
            Self::Faces => !def.faces.is_empty(),
            Self::Volumes => !def.volumes.is_empty(),
        }
    }

    /// Human-readable plural entity name used in inline warnings.
    const fn plural(self) -> &'static str {
        match self {
            Self::Faces => "faces",
            Self::Volumes => "volumes",
        }
    }

    /// Human-readable singular entity name used in inline warnings.
    const fn singular(self) -> &'static str {
        match self {
            Self::Faces => "face",
            Self::Volumes => "volume",
        }
    }
}

/// One selectable `[[bc]]` schema variant (contracts §5 `BcSpec`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum BcType {
    /// Fully fixed support (structural).
    Fixed,
    /// Partial support fixing the listed translation DOFs (structural).
    Pinned,
    /// Prescribed temperature (thermal).
    Temperature,
    /// Prescribed heat flux (thermal).
    HeatFlux,
    /// Convective heat transfer (thermal).
    Convection,
    /// Radiative heat transfer (thermal).
    Radiation,
    /// Velocity inlet patch (CFD).
    VelocityInlet,
    /// Mass-flow inlet patch (CFD).
    MassFlowInlet,
    /// Static-pressure outlet patch (CFD).
    PressureOutlet,
    /// No-slip wall with optional temperature (CFD).
    Wall,
    /// Free-slip wall (CFD).
    Slip,
    /// Symmetry plane (CFD).
    Symmetry,
    /// Far-field boundary (CFD).
    FarField,
}

impl BcType {
    /// Every `BcSpec` variant in schema order.
    pub const ALL: [Self; 13] = [
        Self::Fixed,
        Self::Pinned,
        Self::Temperature,
        Self::HeatFlux,
        Self::Convection,
        Self::Radiation,
        Self::VelocityInlet,
        Self::MassFlowInlet,
        Self::PressureOutlet,
        Self::Wall,
        Self::Slip,
        Self::Symmetry,
        Self::FarField,
    ];

    /// The BC types offered for `physics` (the filtered type dropdown).
    #[must_use]
    pub fn for_physics(physics: Physics) -> Vec<Self> {
        Self::ALL
            .into_iter()
            .filter(|bc_type| bc_type.physics() == physics)
            .collect()
    }

    /// The physics solver that consumes this BC type.
    #[must_use]
    pub const fn physics(self) -> Physics {
        match self {
            Self::Fixed | Self::Pinned => Physics::Structural,
            Self::Temperature | Self::HeatFlux | Self::Convection | Self::Radiation => {
                Physics::Thermal
            }
            Self::VelocityInlet
            | Self::MassFlowInlet
            | Self::PressureOutlet
            | Self::Wall
            | Self::Slip
            | Self::Symmetry
            | Self::FarField => Physics::Cfd,
        }
    }

    /// The serde tag of the variant (`BcSpec::type_name`).
    #[must_use]
    pub const fn type_name(self) -> &'static str {
        match self {
            Self::Fixed => "fixed",
            Self::Pinned => "pinned",
            Self::Temperature => "temperature",
            Self::HeatFlux => "heat_flux",
            Self::Convection => "convection",
            Self::Radiation => "radiation",
            Self::VelocityInlet => "velocity_inlet",
            Self::MassFlowInlet => "mass_flow_inlet",
            Self::PressureOutlet => "pressure_outlet",
            Self::Wall => "wall",
            Self::Slip => "slip",
            Self::Symmetry => "symmetry",
            Self::FarField => "far_field",
        }
    }

    /// `true` when the variant's `group` field is optional (external-flow
    /// default patch) rather than a required `String`.
    #[must_use]
    pub const fn optional_group(self) -> bool {
        matches!(
            self,
            Self::VelocityInlet | Self::PressureOutlet | Self::FarField
        )
    }

    /// The type of an existing spec.
    #[must_use]
    pub const fn from_spec(spec: &BcSpec) -> Self {
        match spec {
            BcSpec::Fixed { .. } => Self::Fixed,
            BcSpec::Pinned { .. } => Self::Pinned,
            BcSpec::Temperature { .. } => Self::Temperature,
            BcSpec::HeatFlux { .. } => Self::HeatFlux,
            BcSpec::Convection { .. } => Self::Convection,
            BcSpec::Radiation { .. } => Self::Radiation,
            BcSpec::VelocityInlet { .. } => Self::VelocityInlet,
            BcSpec::MassFlowInlet { .. } => Self::MassFlowInlet,
            BcSpec::PressureOutlet { .. } => Self::PressureOutlet,
            BcSpec::Wall { .. } => Self::Wall,
            BcSpec::Slip { .. } => Self::Slip,
            BcSpec::Symmetry { .. } => Self::Symmetry,
            BcSpec::FarField { .. } => Self::FarField,
        }
    }

    /// A documented default template for this type. Required-group variants
    /// fall back to [`MISSING_GROUP_PLACEHOLDER`] when `group` is `None`;
    /// optional-group variants store `None`.
    #[must_use]
    pub fn default_spec(self, group: Option<&str>) -> BcSpec {
        let required_group =
            |group: Option<&str>| group.unwrap_or(MISSING_GROUP_PLACEHOLDER).to_owned();
        let optional_group = |group: Option<&str>| group.map(str::to_owned);
        match self {
            Self::Fixed => BcSpec::Fixed {
                group: required_group(group),
            },
            Self::Pinned => BcSpec::Pinned {
                group: required_group(group),
                dofs: vec![Dof::Z],
            },
            Self::Temperature => BcSpec::Temperature {
                group: required_group(group),
                value: DEFAULT_TEMPERATURE,
            },
            Self::HeatFlux => BcSpec::HeatFlux {
                group: required_group(group),
                flux: DEFAULT_HEAT_FLUX,
            },
            Self::Convection => BcSpec::Convection {
                group: required_group(group),
                h: DEFAULT_CONVECTION_H,
                ambient: DEFAULT_TEMPERATURE,
            },
            Self::Radiation => BcSpec::Radiation {
                group: required_group(group),
                emissivity: None,
                ambient: DEFAULT_TEMPERATURE,
            },
            Self::VelocityInlet => BcSpec::VelocityInlet {
                group: optional_group(group),
                velocity: DEFAULT_VECTOR,
                temperature: None,
                turbulence_intensity: None,
                length_scale: None,
            },
            Self::MassFlowInlet => BcSpec::MassFlowInlet {
                group: required_group(group),
                mass_flow: DEFAULT_MASS_FLOW,
                temperature: None,
                turbulence_intensity: None,
                length_scale: None,
            },
            Self::PressureOutlet => BcSpec::PressureOutlet {
                group: optional_group(group),
                pressure: DEFAULT_PRESSURE,
            },
            Self::Wall => BcSpec::Wall {
                group: required_group(group),
                temperature: None,
            },
            Self::Slip => BcSpec::Slip {
                group: required_group(group),
            },
            Self::Symmetry => BcSpec::Symmetry {
                group: required_group(group),
            },
            Self::FarField => BcSpec::FarField {
                group: optional_group(group),
                velocity: DEFAULT_VECTOR,
                pressure: DEFAULT_PRESSURE,
                temperature: DEFAULT_TEMPERATURE,
            },
        }
    }
}

/// One selectable `[[load]]` schema variant (contracts §5 `LoadSpec`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum LoadType {
    /// Total force on a face group (structural).
    Force,
    /// Surface pressure on a face group (structural).
    Pressure,
    /// Body-force acceleration on all material-assigned volumes (structural).
    Gravity,
    /// Remote-point coupling on a face group (structural).
    Remote,
    /// Volumetric heat source on a volume group (thermal).
    VolumeHeat,
    /// Surface heat source on a face group (thermal).
    SurfaceHeat,
}

impl LoadType {
    /// Every `LoadSpec` variant in schema order.
    pub const ALL: [Self; 6] = [
        Self::Force,
        Self::Pressure,
        Self::Gravity,
        Self::Remote,
        Self::VolumeHeat,
        Self::SurfaceHeat,
    ];

    /// The load types offered for `physics` (empty for CFD).
    #[must_use]
    pub fn for_physics(physics: Physics) -> Vec<Self> {
        Self::ALL
            .into_iter()
            .filter(|load_type| load_type.physics() == physics)
            .collect()
    }

    /// The physics solver that consumes this load type.
    #[must_use]
    pub const fn physics(self) -> Physics {
        match self {
            Self::Force | Self::Pressure | Self::Gravity | Self::Remote => Physics::Structural,
            Self::VolumeHeat | Self::SurfaceHeat => Physics::Thermal,
        }
    }

    /// The serde tag of the variant (`LoadSpec::type_name`).
    #[must_use]
    pub const fn type_name(self) -> &'static str {
        match self {
            Self::Force => "force",
            Self::Pressure => "pressure",
            Self::Gravity => "gravity",
            Self::Remote => "remote",
            Self::VolumeHeat => "volume_heat",
            Self::SurfaceHeat => "surface_heat",
        }
    }

    /// `true` when the load references a group (`Gravity` applies to all
    /// material-assigned volumes and has no `group` key).
    #[must_use]
    pub const fn uses_group(self) -> bool {
        self.group_entity().is_some()
    }

    /// The entity kind a group target must contain (`None` for `Gravity`,
    /// which has no group; `VolumeHeat` needs a volume group, every other
    /// load a face group).
    const fn group_entity(self) -> Option<GroupEntityKind> {
        match self {
            Self::Gravity => None,
            Self::VolumeHeat => Some(GroupEntityKind::Volumes),
            Self::Force | Self::Pressure | Self::Remote | Self::SurfaceHeat => {
                Some(GroupEntityKind::Faces)
            }
        }
    }

    /// The type of an existing spec.
    #[must_use]
    pub const fn from_spec(spec: &LoadSpec) -> Self {
        match spec {
            LoadSpec::Force { .. } => Self::Force,
            LoadSpec::Pressure { .. } => Self::Pressure,
            LoadSpec::Gravity { .. } => Self::Gravity,
            LoadSpec::Remote { .. } => Self::Remote,
            LoadSpec::VolumeHeat { .. } => Self::VolumeHeat,
            LoadSpec::SurfaceHeat { .. } => Self::SurfaceHeat,
        }
    }

    /// A documented default template for this type. `Gravity` ignores the
    /// group; required-group variants fall back to
    /// [`MISSING_GROUP_PLACEHOLDER`] when `group` is `None`.
    #[must_use]
    pub fn default_spec(self, group: Option<&str>) -> LoadSpec {
        let required_group = || group.unwrap_or(MISSING_GROUP_PLACEHOLDER).to_owned();
        match self {
            Self::Force => LoadSpec::Force {
                group: required_group(),
                vector: DEFAULT_VECTOR,
            },
            Self::Pressure => LoadSpec::Pressure {
                group: required_group(),
                value: DEFAULT_PRESSURE,
            },
            Self::Gravity => LoadSpec::Gravity {
                vector: DEFAULT_GRAVITY,
            },
            Self::Remote => LoadSpec::Remote {
                group: required_group(),
                point: DEFAULT_VECTOR,
                force: DEFAULT_VECTOR,
                moment: DEFAULT_VECTOR,
                coupling: Coupling::Distributing,
            },
            Self::VolumeHeat => LoadSpec::VolumeHeat {
                group: required_group(),
                power_density: 0.0,
            },
            Self::SurfaceHeat => LoadSpec::SurfaceHeat {
                group: required_group(),
                power: 0.0,
            },
        }
    }
}

/// The BC types applicable to `physics`.
#[must_use]
pub fn bc_types_for(physics: Physics) -> Vec<BcType> {
    BcType::for_physics(physics)
}

/// The load types applicable to `physics` (empty for CFD).
#[must_use]
pub fn load_types_for(physics: Physics) -> Vec<LoadType> {
    LoadType::for_physics(physics)
}

/// The default BC type added by the global "BC from selection" button.
#[must_use]
pub const fn default_bc_type(physics: Physics) -> BcType {
    match physics {
        Physics::Structural => BcType::Fixed,
        Physics::Thermal => BcType::Temperature,
        Physics::Cfd => BcType::VelocityInlet,
    }
}

/// The default load type added by the global "load from selection" button
/// (`None` for CFD, which has no loads).
#[must_use]
pub const fn default_load_type(physics: Physics) -> Option<LoadType> {
    match physics {
        Physics::Structural => Some(LoadType::Force),
        Physics::Thermal => Some(LoadType::SurfaceHeat),
        Physics::Cfd => None,
    }
}

/// The group names offered by the group dropdown: the explicit `[groups]`
/// keys in name order (`BTreeMap` order). The implicit `all` volume group is
/// not listed (it is never a face group); a stored group name outside this
/// list is still displayed with a ⚠ marker by the UI.
#[must_use]
pub fn group_names(state: &AppState) -> Vec<String> {
    state.case.groups.keys().cloned().collect()
}

/// `true` when `name` is a group selecting at least one entity of `kind`.
/// Mirrors the materials panel (`is_volume_group`) and case validation:
/// face groups have a non-empty `faces` list, volume groups a non-empty
/// `volumes` list, so mixed groups satisfy both. The implicit `all` group
/// selects all volumes.
fn group_matches_entity(state: &AppState, name: &str, kind: GroupEntityKind) -> bool {
    match kind {
        GroupEntityKind::Faces => state
            .case
            .groups
            .get(name)
            .is_some_and(|def| kind.matches(def)),
        GroupEntityKind::Volumes => {
            name == "all"
                || state
                    .case
                    .groups
                    .get(name)
                    .is_some_and(|def| kind.matches(def))
        }
    }
}

/// Explicit group names satisfying `kind`, in name order (the filtered group
/// dropdown options).
fn group_names_for(state: &AppState, kind: GroupEntityKind) -> Vec<String> {
    state
        .case
        .groups
        .iter()
        .filter(|(_, def)| kind.matches(def))
        .map(|(name, _)| name.clone())
        .collect()
}

/// First explicit group satisfying `kind` in name order.
fn preferred_group_for_entity(state: &AppState, kind: GroupEntityKind) -> Option<String> {
    state
        .case
        .groups
        .iter()
        .find(|(_, def)| kind.matches(def))
        .map(|(name, _)| name.clone())
}

/// Inline warning when `group` does not satisfy `kind` for a `type_name`
/// entry (or is the missing-group placeholder).
fn group_entity_warning(
    state: &AppState,
    group: &str,
    kind: GroupEntityKind,
    type_name: &str,
) -> Option<String> {
    if group == MISSING_GROUP_PLACEHOLDER {
        return Some(format!(
            "No {} group is selected; {type_name} requires a {} group. \
             Define one in the Groups panel.",
            kind.singular(),
            kind.singular()
        ));
    }
    if group_matches_entity(state, group, kind) {
        return None;
    }
    Some(match state.case.groups.get(group) {
        Some(_) => format!(
            "Group '{group}' has no {}; {type_name} requires a {} group.",
            kind.plural(),
            kind.singular()
        ),
        None => format!(
            "Group '{group}' is not a {} group; {type_name} requires a {} group.",
            kind.singular(),
            kind.singular()
        ),
    })
}

/// `true` when `bc` applies to `kind` (same physics).
#[must_use]
pub fn bc_is_applicable(bc: &BcSpec, kind: AnalysisKind) -> bool {
    bc.physics() == kind.physics()
}

/// `true` when `load` applies to `kind` (same physics).
#[must_use]
pub fn load_is_applicable(load: &LoadSpec, kind: AnalysisKind) -> bool {
    load.physics() == kind.physics()
}

/// Row label of a BC: `"type: group"` (group-less BCs show the type only).
#[must_use]
pub fn bc_label(bc: &BcSpec) -> String {
    match bc.group() {
        Some(group) => format!("{}: {group}", bc.type_name()),
        None => bc.type_name().to_owned(),
    }
}

/// Row label of a load: `"type: group"` (gravity shows the type only).
#[must_use]
pub fn load_label(load: &LoadSpec) -> String {
    match load.group() {
        Some(group) => format!("{}: {group}", load.type_name()),
        None => load.type_name().to_owned(),
    }
}

/// The group a new template references when no selection-specific group is
/// requested: the first face group in name order, falling back to the first
/// explicit group of any kind. `None` when the case has no groups.
#[must_use]
pub fn preferred_group(state: &AppState) -> Option<String> {
    let first_face = state
        .case
        .groups
        .iter()
        .find(|(_, def)| !def.faces.is_empty())
        .map(|(name, _)| name.clone());
    first_face.or_else(|| state.case.groups.keys().next().cloned())
}

/// Preferred existing group for a new load: `VolumeHeat` picks the first
/// volume group (and no group — template placeholder — when none exists),
/// other group-using loads pick the first face group; `Gravity` has no
/// group.
fn preferred_group_for_load(state: &AppState, load_type: LoadType) -> Option<String> {
    match load_type.group_entity() {
        None => None,
        Some(GroupEntityKind::Faces) => preferred_group(state),
        Some(GroupEntityKind::Volumes) => {
            preferred_group_for_entity(state, GroupEntityKind::Volumes)
        }
    }
}

/// Returns the name of a group whose face set equals the current viewport
/// face selection, creating a new `groupN` face group from the selection when
/// none matches.
///
/// Creates only **face** groups (`Selection::faces`); volume-targeted entries
/// (e.g. `volume_heat`) use volume groups created in the Groups panel.
/// Creating a group refreshes live validation so direct callers cannot leave
/// [`AppState::validation`] stale.
///
/// # Errors
/// Returns an inline-displayable message without mutating the state when no
/// faces are selected.
pub fn group_from_selection(state: &mut AppState) -> Result<String, String> {
    if state.selection.faces.is_empty() {
        return Err("Select one or more faces in the viewport first.".to_owned());
    }
    let selected: std::collections::BTreeSet<EntityTag> =
        state.selection.faces.iter().copied().collect();
    if let Some((name, _)) = state.case.groups.iter().find(|(_, def)| {
        let faces: std::collections::BTreeSet<EntityTag> = def.faces.iter().copied().collect();
        !faces.is_empty() && faces == selected
    }) {
        return Ok(name.clone());
    }
    let name = next_group_name(state, "group");
    let name = add_group_from_selection_named(state, &name)?;
    refresh_validation(state);
    Ok(name)
}

/// Appends a BC of `bc_type` using the preferred existing group (or `None`
/// for optional-group CFD variants when no groups exist). The new entry
/// becomes the tree selection; returns its index.
pub fn add_bc(state: &mut AppState, bc_type: BcType) -> usize {
    let group = preferred_group(state);
    state.case.bcs.push(bc_type.default_spec(group.as_deref()));
    let index = state.case.bcs.len() - 1;
    state.dirty = true;
    state.tree_selection = TreeItem::Bc(index);
    refresh_validation(state);
    index
}

/// Appends a BC of `bc_type` on a face group created from (or matching) the
/// current viewport face selection. The new entry becomes the tree selection.
///
/// # Errors
/// Returns an inline-displayable message without adding an entry when the
/// face selection is empty.
pub fn add_bc_from_selection(state: &mut AppState, bc_type: BcType) -> Result<usize, String> {
    let group = group_from_selection(state)?;
    state.case.bcs.push(bc_type.default_spec(Some(&group)));
    let index = state.case.bcs.len() - 1;
    state.dirty = true;
    state.tree_selection = TreeItem::Bc(index);
    refresh_validation(state);
    Ok(index)
}

/// Appends a load of `load_type` using the preferred existing group (gravity
/// ignores it). The new entry becomes the tree selection; returns its index.
pub fn add_load(state: &mut AppState, load_type: LoadType) -> usize {
    let group = preferred_group_for_load(state, load_type);
    state
        .case
        .loads
        .push(load_type.default_spec(group.as_deref()));
    let index = state.case.loads.len() - 1;
    state.dirty = true;
    state.tree_selection = TreeItem::Load(index);
    refresh_validation(state);
    index
}

/// Appends a load of `load_type` on a face group created from (or matching)
/// the current viewport face selection (`Gravity` needs no group and skips
/// the selection requirement). `VolumeHeat` is rejected: it targets a volume
/// group and cannot be built from a face selection (use [`add_load`] to pick
/// the first existing volume group, or create one in the Groups panel). The
/// new entry becomes the tree selection.
///
/// # Errors
/// Returns an inline-displayable message without adding an entry when a
/// face-group load has an empty face selection or when `load_type` targets a
/// volume group.
pub fn add_load_from_selection(state: &mut AppState, load_type: LoadType) -> Result<usize, String> {
    let group = match load_type.group_entity() {
        None => None,
        Some(GroupEntityKind::Faces) => Some(group_from_selection(state)?),
        Some(GroupEntityKind::Volumes) => {
            return Err(format!(
                "{} targets a volume group, not a face group; create a volume/body \
                 group in the Groups panel and choose it in the load's Group dropdown.",
                load_type.type_name()
            ));
        }
    };
    state
        .case
        .loads
        .push(load_type.default_spec(group.as_deref()));
    let index = state.case.loads.len() - 1;
    state.dirty = true;
    state.tree_selection = TreeItem::Load(index);
    refresh_validation(state);
    Ok(index)
}

/// Changes the type of BC `index`, preserving the group where possible and
/// using a default template for the new type. Returns `false` for a stale
/// index or when the type is already `bc_type`.
pub fn set_bc_type(state: &mut AppState, index: usize, bc_type: BcType) -> bool {
    let Some(current) = state.case.bcs.get(index) else {
        return false;
    };
    if BcType::from_spec(current) == bc_type {
        return false;
    }
    let group = current.group().map(str::to_owned);
    let fallback = if group.is_none() && !bc_type.optional_group() {
        preferred_group(state)
    } else {
        group
    };
    state.case.bcs[index] = bc_type.default_spec(fallback.as_deref());
    state.dirty = true;
    refresh_validation(state);
    true
}

/// Changes the type of load `index`, preserving the group where possible and
/// using a default template for the new type. Entity-aware: switching to
/// `VolumeHeat` keeps the current group only when it is a volume group,
/// otherwise selects the first volume group (leaving an invalid group in
/// place when none exists so the editor shows an inline warning); switching
/// to a face-targeted load selects the first face group when needed.
/// Returns `false` for a stale index or when the type is already `load_type`.
pub fn set_load_type(state: &mut AppState, index: usize, load_type: LoadType) -> bool {
    let Some(current) = state.case.loads.get(index) else {
        return false;
    };
    if LoadType::from_spec(current) == load_type {
        return false;
    }
    let current_group = current.group().map(str::to_owned);
    let group = match load_type.group_entity() {
        None => None,
        Some(kind) => match current_group {
            Some(group) if group_matches_entity(state, &group, kind) => Some(group),
            other => preferred_group_for_entity(state, kind).or(other),
        },
    };
    state.case.loads[index] = load_type.default_spec(group.as_deref());
    state.dirty = true;
    refresh_validation(state);
    true
}

/// Sets the group of BC `index`. `None` clears an optional CFD group or sets
/// a required group to the empty string (flagged by validation). Returns
/// whether the value changed.
pub fn set_bc_group(state: &mut AppState, index: usize, group: Option<&str>) -> bool {
    let Some(bc) = state.case.bcs.get_mut(index) else {
        return false;
    };
    let changed = match bc {
        BcSpec::Fixed { group: current }
        | BcSpec::Pinned { group: current, .. }
        | BcSpec::Temperature { group: current, .. }
        | BcSpec::HeatFlux { group: current, .. }
        | BcSpec::Convection { group: current, .. }
        | BcSpec::Radiation { group: current, .. }
        | BcSpec::MassFlowInlet { group: current, .. }
        | BcSpec::Wall { group: current, .. }
        | BcSpec::Slip { group: current }
        | BcSpec::Symmetry { group: current } => {
            let next = group.unwrap_or_default().to_owned();
            if *current == next {
                false
            } else {
                *current = next;
                true
            }
        }
        BcSpec::VelocityInlet { group: current, .. }
        | BcSpec::PressureOutlet { group: current, .. }
        | BcSpec::FarField { group: current, .. } => {
            let next = group.map(str::to_owned);
            if *current == next {
                false
            } else {
                *current = next;
                true
            }
        }
    };
    if changed {
        state.dirty = true;
        refresh_validation(state);
    }
    changed
}

/// Sets the group of load `index` (no-op for `Gravity`, which has no group).
/// Returns whether the value changed.
pub fn set_load_group(state: &mut AppState, index: usize, group: Option<&str>) -> bool {
    let Some(load) = state.case.loads.get_mut(index) else {
        return false;
    };
    let changed = match load {
        LoadSpec::Force { group: current, .. }
        | LoadSpec::Pressure { group: current, .. }
        | LoadSpec::Remote { group: current, .. }
        | LoadSpec::VolumeHeat { group: current, .. }
        | LoadSpec::SurfaceHeat { group: current, .. } => {
            let next = group.unwrap_or_default().to_owned();
            if *current == next {
                false
            } else {
                *current = next;
                true
            }
        }
        LoadSpec::Gravity { .. } => false,
    };
    if changed {
        state.dirty = true;
        refresh_validation(state);
    }
    changed
}

/// Prefills BC `index`'s group from the current viewport face selection,
/// creating a face group when no existing group matches the selection.
/// Keeps the tree selection on the BC entry and returns the group name.
///
/// # Errors
/// Inline-displayable message (state unchanged) for a stale index or an
/// empty face selection.
pub fn set_bc_group_from_selection(state: &mut AppState, index: usize) -> Result<String, String> {
    if index >= state.case.bcs.len() {
        return Err(format!("Boundary condition #{index} does not exist."));
    }
    let group = group_from_selection(state)?;
    set_bc_group(state, index, Some(&group));
    state.tree_selection = TreeItem::Bc(index);
    Ok(group)
}

/// Prefills load `index`'s group from the current viewport face selection,
/// creating a face group when no existing group matches the selection.
/// Keeps the tree selection on the load entry and returns the group name.
///
/// # Errors
/// Inline-displayable message (state unchanged) for a stale index, a
/// `Gravity` load (no group), a `VolumeHeat` load (volume-targeted loads need
/// a volume group created in the Groups panel, not a face selection) or an
/// empty face selection.
pub fn set_load_group_from_selection(state: &mut AppState, index: usize) -> Result<String, String> {
    let Some(load) = state.case.loads.get(index) else {
        return Err(format!("Load #{index} does not exist."));
    };
    match LoadType::from_spec(load).group_entity() {
        None => {
            return Err(
                "Gravity applies to all material-assigned volumes and has no group.".to_owned(),
            );
        }
        Some(GroupEntityKind::Volumes) => {
            return Err(format!(
                "{} targets a volume group and cannot be set from a face selection; \
                 choose a volume group in the Group dropdown (create one in the Groups panel).",
                LoadType::from_spec(load).type_name()
            ));
        }
        Some(GroupEntityKind::Faces) => {}
    }
    let group = group_from_selection(state)?;
    set_load_group(state, index, Some(&group));
    state.tree_selection = TreeItem::Load(index);
    Ok(group)
}

/// Replaces the fixed-DOF list of a `Pinned` BC, deduplicated into canonical
/// `x, y, z` order. Returns `false` for a stale/other-type entry or an
/// unchanged list.
pub fn set_pinned_dofs(state: &mut AppState, index: usize, dofs: &[Dof]) -> bool {
    let canonical: Vec<Dof> = [Dof::X, Dof::Y, Dof::Z]
        .into_iter()
        .filter(|dof| dofs.contains(dof))
        .collect();
    let Some(BcSpec::Pinned { dofs: current, .. }) = state.case.bcs.get_mut(index) else {
        return false;
    };
    if *current == canonical {
        return false;
    }
    *current = canonical;
    state.dirty = true;
    refresh_validation(state);
    true
}

/// Fixes or frees one translation DOF of a `Pinned` BC. Returns `false` for a
/// stale/other-type entry or no change.
pub fn set_pinned_dof(state: &mut AppState, index: usize, dof: Dof, active: bool) -> bool {
    let Some(BcSpec::Pinned { dofs, .. }) = state.case.bcs.get(index) else {
        return false;
    };
    let mut next = dofs.clone();
    if active {
        if !next.contains(&dof) {
            next.push(dof);
        }
    } else {
        next.retain(|d| *d != dof);
    }
    set_pinned_dofs(state, index, &next)
}

/// Moves BC `index` one position up (`delta = -1`) or down (`delta = +1`),
/// keeping indexed tree selections pointing at the same entry. Returns
/// `false` at the ends, for a stale index or for other deltas.
pub fn move_bc(state: &mut AppState, index: usize, delta: isize) -> bool {
    let len = state.case.bcs.len();
    let Some(target) = neighbour_index(index, delta, len) else {
        return false;
    };
    state.case.bcs.swap(index, target);
    swap_selection(
        &mut state.tree_selection,
        TreeItem::Bc(index),
        TreeItem::Bc(target),
    );
    state.dirty = true;
    refresh_validation(state);
    true
}

/// Moves load `index` one position up (`delta = -1`) or down (`delta = +1`),
/// keeping indexed tree selections pointing at the same entry.
pub fn move_load(state: &mut AppState, index: usize, delta: isize) -> bool {
    let len = state.case.loads.len();
    let Some(target) = neighbour_index(index, delta, len) else {
        return false;
    };
    state.case.loads.swap(index, target);
    swap_selection(
        &mut state.tree_selection,
        TreeItem::Load(index),
        TreeItem::Load(target),
    );
    state.dirty = true;
    refresh_validation(state);
    true
}

/// Deletes BC `index` (fixing up the tree selection) and refreshes
/// validation. Returns `false` for a stale index.
pub fn remove_bc(state: &mut AppState, index: usize) -> bool {
    if index >= state.case.bcs.len() {
        return false;
    }
    tree_remove_item(state, &TreeItem::Bc(index));
    refresh_validation(state);
    true
}

/// Deletes load `index` (fixing up the tree selection) and refreshes
/// validation. Returns `false` for a stale index.
pub fn remove_load(state: &mut AppState, index: usize) -> bool {
    if index >= state.case.loads.len() {
        return false;
    }
    tree_remove_item(state, &TreeItem::Load(index));
    refresh_validation(state);
    true
}

/// `index + delta` when it is a valid neighbour index in `0..len`.
fn neighbour_index(index: usize, delta: isize, len: usize) -> Option<usize> {
    if index >= len || !matches!(delta, -1 | 1) {
        return None;
    }
    let target = if delta < 0 {
        index.checked_sub(1)?
    } else {
        let next = index + 1;
        if next >= len {
            return None;
        }
        next
    };
    Some(target)
}

/// Swaps `from` and `to` in the indexed tree selection.
fn swap_selection(selection: &mut TreeItem, from: TreeItem, to: TreeItem) {
    if *selection == from {
        *selection = to;
    } else if *selection == to {
        *selection = from;
    }
}

/// The diagnostics of a validation report that belong to `[[bc]]` entry
/// `index` (`bc[i]` or `bc[i].…` paths) — shown inline under the entry.
#[must_use]
pub fn bc_entry_diagnostics(report: &ValidationReport, index: usize) -> Vec<&Diagnostic> {
    common::entry_diagnostics(report, "bc", index)
}

/// The diagnostics of a validation report that belong to `[[load]]` entry
/// `index` (`load[i]` or `load[i].…` paths) — shown inline under the entry.
#[must_use]
pub fn load_entry_diagnostics(report: &ValidationReport, index: usize) -> Vec<&Diagnostic> {
    common::entry_diagnostics(report, "load", index)
}

/// Section-level `[[bc]]` diagnostics (bare `bc` / `bc.*` paths with no
/// entry index, e.g. "temperature field is not determined").
#[must_use]
pub fn bc_section_diagnostics(report: &ValidationReport) -> Vec<&Diagnostic> {
    common::section_diagnostics(report, "bc")
}

/// Section-level `[[load]]` diagnostics (bare `load` / `load.*` paths with no
/// entry index, e.g. "structural.static analysis has no loads").
#[must_use]
pub fn load_section_diagnostics(report: &ValidationReport) -> Vec<&Diagnostic> {
    common::section_diagnostics(report, "load")
}

/// Human-readable physics name for inline notes.
fn physics_name(physics: Physics) -> &'static str {
    match physics {
        Physics::Structural => "structural",
        Physics::Thermal => "thermal",
        Physics::Cfd => "CFD",
    }
}

// ---------------------------------------------------------------------------
// egui rendering
// ---------------------------------------------------------------------------

/// Which kind of entry the tree selection points at.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum SelectedEntry {
    /// A `[[bc]]` entry by index.
    Bc(usize),
    /// A `[[load]]` entry by index.
    Load(usize),
}

/// Renders the Boundary conditions & loads panel (contracts §16 panel
/// signature): the selected entry's editor when the model tree selects a
/// `TreeItem::Bc`/`TreeItem::Load`, otherwise the combined BC/load list with
/// the add menus and section diagnostics.
pub fn show(ui: &mut Ui, state: &mut AppState) {
    ui.heading("Boundary conditions & loads");
    ui.add_space(4.0);

    if state.validation.is_none() {
        refresh_validation(state);
    }

    let analysis = state.case.case.analysis;
    ui.label(format!(
        "Analysis: {} — {} physics",
        analysis.as_str(),
        physics_name(analysis.physics())
    ));
    ui.label(
        egui::RichText::new(
            "Type menus offer the types of the current analysis physics; entries of \
             another physics are kept but greyed and flagged by validation.",
        )
        .weak()
        .small(),
    );
    ui.add_space(4.0);

    // The combined list (with the filtered add menus) is always visible; a
    // tree-selected entry opens its editor below it. This keeps every BC/load
    // type reachable from this panel even though the tree has no section-level
    // BC/load item of its own.
    list_view(ui, state);

    let selected = match state.tree_selection {
        TreeItem::Bc(index) if index < state.case.bcs.len() => Some(SelectedEntry::Bc(index)),
        TreeItem::Load(index) if index < state.case.loads.len() => Some(SelectedEntry::Load(index)),
        _ => None,
    };
    if let Some(selected) = selected {
        ui.add_space(6.0);
        ui.separator();
        ui.add_space(4.0);
        match selected {
            SelectedEntry::Bc(index) => bc_entry_editor(ui, state, index),
            SelectedEntry::Load(index) => load_entry_editor(ui, state, index),
        }
    }
}

/// The combined list view: BC section + load section, filtered add menus,
/// "from selection" buttons, greyed wrong-physics rows, section diagnostics.
fn list_view(ui: &mut Ui, state: &mut AppState) {
    let analysis = state.case.case.analysis;
    let physics = analysis.physics();
    let selection_count = state.selection.faces.len();

    // --- Boundary conditions ---
    ui.strong(format!("Boundary conditions ({})", state.case.bcs.len()));
    let mut add_bc_type: Option<BcType> = None;
    let mut add_bc_from_selection_clicked = false;
    ui.horizontal_wrapped(|ui| {
        let options = bc_types_for(physics);
        egui::ComboBox::from_id_salt("fema_bcs_add_type")
            .selected_text("＋ add BC")
            .show_ui(ui, |ui| {
                for bc_type in options {
                    if ui.button(bc_type.type_name()).clicked() {
                        add_bc_type = Some(bc_type);
                    }
                }
            })
            .response
            .on_hover_text(format!(
                "Append a [[bc]] entry of a {} type.",
                physics_name(physics)
            ));
        let enabled = selection_count > 0;
        let response = if enabled {
            ui.add_enabled(true, egui::Button::new("＋ BC from selection"))
                .on_hover_text(format!(
                    "Create/select a face group from the {selection_count} selected face(s) \
                     and add a {} BC on it.",
                    default_bc_type(physics).type_name()
                ))
        } else {
            ui.add_enabled(false, egui::Button::new("＋ BC from selection"))
                .on_disabled_hover_text("Select faces in the viewport first.")
        };
        if response.clicked() {
            add_bc_from_selection_clicked = true;
        }
    });
    if let Some(bc_type) = add_bc_type {
        add_bc(state, bc_type);
    }
    if add_bc_from_selection_clicked
        && let Err(err) = add_bc_from_selection(state, default_bc_type(physics))
    {
        inline_error(ui, &err);
    }

    let report = state.validation.as_ref();
    let bc_rows: Vec<(String, bool, usize, usize)> = state
        .case
        .bcs
        .iter()
        .enumerate()
        .map(|(index, bc)| {
            let (errors, warnings) = report.map_or((0, 0), |report| {
                count_severities(&bc_entry_diagnostics(report, index))
            });
            (
                bc_label(bc),
                bc_is_applicable(bc, analysis),
                errors,
                warnings,
            )
        })
        .collect();
    let bc_section: Vec<(Severity, String)> = report.map_or_else(Vec::new, |report| {
        bc_section_diagnostics(report)
            .iter()
            .map(|diagnostic| (diagnostic.severity, diagnostic.message.clone()))
            .collect()
    });
    if bc_rows.is_empty() {
        ui.label(
            egui::RichText::new("No boundary conditions yet.")
                .weak()
                .small(),
        );
    }
    for (index, (label, applicable, errors, warnings)) in bc_rows.into_iter().enumerate() {
        let action = list_row(
            ui,
            ListRow {
                selected: state.tree_selection == TreeItem::Bc(index),
                label: format!("bc[{index}] {label}"),
                applicable,
                errors,
                warnings,
                can_up: index > 0,
                can_down: index + 1 < state.case.bcs.len(),
                edit_hover: "Click to edit this boundary condition.",
                noun: "BC",
                delete_hover: "Delete this boundary condition (no undo in v1).",
            },
        );
        match action {
            RowAction::None => {}
            RowAction::Select => {
                state.tree_selection = TreeItem::Bc(index);
            }
            RowAction::Move(delta) => {
                move_bc(state, index, delta);
                break;
            }
            RowAction::Delete => {
                remove_bc(state, index);
                break;
            }
        }
    }
    for (severity, message) in &bc_section {
        diagnostic_line(ui, *severity, message);
    }

    ui.add_space(6.0);
    ui.separator();
    ui.add_space(4.0);

    // --- Loads ---
    ui.strong(format!("Loads ({})", state.case.loads.len()));
    let mut add_load_type: Option<LoadType> = None;
    let mut add_load_from_selection_clicked = false;
    if physics == Physics::Cfd {
        ui.label(
            egui::RichText::new("CFD analyses have no [[load]] entries.")
                .weak()
                .small(),
        );
    } else {
        ui.horizontal_wrapped(|ui| {
            let options = load_types_for(physics);
            egui::ComboBox::from_id_salt("fema_loads_add_type")
                .selected_text("＋ add load")
                .show_ui(ui, |ui| {
                    for load_type in options {
                        if ui.button(load_type.type_name()).clicked() {
                            add_load_type = Some(load_type);
                        }
                    }
                })
                .response
                .on_hover_text(format!(
                    "Append a [[load]] entry of a {} type.",
                    physics_name(physics)
                ));
            let enabled = selection_count > 0;
            let default = default_load_type(physics);
            let response = if enabled {
                ui.add_enabled(true, egui::Button::new("＋ load from selection"))
                    .on_hover_text(format!(
                        "Create/select a face group from the {selection_count} selected \
                         face(s) and add a {} load on it.",
                        default.map_or("load", LoadType::type_name)
                    ))
            } else {
                ui.add_enabled(false, egui::Button::new("＋ load from selection"))
                    .on_disabled_hover_text("Select faces in the viewport first.")
            };
            if response.clicked() {
                add_load_from_selection_clicked = true;
            }
        });
    }
    if let Some(load_type) = add_load_type {
        add_load(state, load_type);
    }
    if add_load_from_selection_clicked
        && let Some(load_type) = default_load_type(physics)
        && let Err(err) = add_load_from_selection(state, load_type)
    {
        inline_error(ui, &err);
    }

    let report = state.validation.as_ref();
    let load_rows: Vec<(String, bool, usize, usize)> = state
        .case
        .loads
        .iter()
        .enumerate()
        .map(|(index, load)| {
            let (errors, warnings) = report.map_or((0, 0), |report| {
                count_severities(&load_entry_diagnostics(report, index))
            });
            (
                load_label(load),
                load_is_applicable(load, analysis),
                errors,
                warnings,
            )
        })
        .collect();
    let load_section: Vec<(Severity, String)> = report.map_or_else(Vec::new, |report| {
        load_section_diagnostics(report)
            .iter()
            .map(|diagnostic| (diagnostic.severity, diagnostic.message.clone()))
            .collect()
    });
    if load_rows.is_empty() {
        ui.label(egui::RichText::new("No loads yet.").weak().small());
    }
    for (index, (label, applicable, errors, warnings)) in load_rows.into_iter().enumerate() {
        let action = list_row(
            ui,
            ListRow {
                selected: state.tree_selection == TreeItem::Load(index),
                label: format!("load[{index}] {label}"),
                applicable,
                errors,
                warnings,
                can_up: index > 0,
                can_down: index + 1 < state.case.loads.len(),
                edit_hover: "Click to edit this load.",
                noun: "load",
                delete_hover: "Delete this load (no undo in v1).",
            },
        );
        match action {
            RowAction::None => {}
            RowAction::Select => {
                state.tree_selection = TreeItem::Load(index);
            }
            RowAction::Move(delta) => {
                move_load(state, index, delta);
                break;
            }
            RowAction::Delete => {
                remove_load(state, index);
                break;
            }
        }
    }
    for (severity, message) in &load_section {
        diagnostic_line(ui, *severity, message);
    }
}

/// What a list row button requested this frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum RowAction {
    None,
    Select,
    Move(isize),
    Delete,
}

/// One BC/load list row (shared by both sections): selectable label,
/// validation badges, wrong-physics marker, move/delete buttons.
struct ListRow<'a> {
    selected: bool,
    label: String,
    applicable: bool,
    errors: usize,
    warnings: usize,
    can_up: bool,
    can_down: bool,
    edit_hover: &'a str,
    noun: &'a str,
    delete_hover: &'a str,
}

/// Renders one shared BC/load list row and reports the requested action.
fn list_row(ui: &mut Ui, row: ListRow<'_>) -> RowAction {
    let mut action = RowAction::None;
    ui.scope(|ui| {
        if !row.applicable {
            let weak = ui.visuals().weak_text_color();
            ui.visuals_mut().override_text_color = Some(weak);
        }
        ui.horizontal_wrapped(|ui| {
            let label_width = (ui.available_width() - 160.0).max(80.0);
            let label = ui
                .add_sized(
                    [label_width, ui.spacing().interact_size.y],
                    egui::Button::selectable(row.selected, &row.label).truncate(),
                )
                .on_hover_text(row.edit_hover);
            if label.clicked() {
                action = RowAction::Select;
            }
            diagnostic_badges(ui, row.errors, row.warnings);
            if !row.applicable {
                ui.label(egui::RichText::new("wrong physics").weak().small());
            }
            if ui
                .add_enabled_ui(row.can_up, |ui| ui.small_button("▲"))
                .inner
                .on_hover_text(format!("Move this {} up.", row.noun))
                .clicked()
            {
                action = RowAction::Move(-1);
            }
            if ui
                .add_enabled_ui(row.can_down, |ui| ui.small_button("▼"))
                .inner
                .on_hover_text(format!("Move this {} down.", row.noun))
                .clicked()
            {
                action = RowAction::Move(1);
            }
            if ui
                .small_button("✕")
                .on_hover_text(row.delete_hover)
                .clicked()
            {
                action = RowAction::Delete;
            }
        });
    });
    action
}

/// Small validation indicators on a list row (`✗2 ⚠1`).
fn diagnostic_badges(ui: &mut Ui, errors: usize, warnings: usize) {
    if errors > 0 {
        ui.colored_label(egui::Color32::RED, format!("✗{errors}"));
    }
    if warnings > 0 {
        ui.colored_label(egui::Color32::YELLOW, format!("⚠{warnings}"));
    }
}

/// Counts errors and warnings in a diagnostic slice.
fn count_severities(diagnostics: &[&Diagnostic]) -> (usize, usize) {
    let errors = diagnostics
        .iter()
        .filter(|diagnostic| diagnostic.severity == Severity::Error)
        .count();
    (errors, diagnostics.len() - errors)
}

/// A group dropdown change requested by the shared group controls.
#[derive(Debug, Clone, PartialEq, Eq)]
enum GroupAction {
    /// Set the group to this value (`None` = optional CFD default patch).
    Set(Option<String>),
    /// Create/reuse a group from the current viewport face selection.
    FromSelection,
}

/// The shared group row: dropdown of existing groups filtered by the
/// required entity kind (plus an optional "(default patch)" choice) and, for
/// face-targeted entries, an **Add from selection** button. Volume-targeted
/// entries hide that button because volume groups cannot be created from a
/// face selection.
fn group_controls(
    ui: &mut Ui,
    id_salt: impl std::hash::Hash + std::fmt::Debug,
    options: &[String],
    current: Option<&str>,
    optional: bool,
    entity: GroupEntityKind,
    selection_count: usize,
) -> Option<GroupAction> {
    let mut action = None;
    ui.horizontal_wrapped(|ui| {
        ui.label("Group").on_hover_text(match (optional, entity) {
            (true, _) => "Face group this BC applies to; \"(default patch)\" = external-flow \
             default group name.",
            (false, GroupEntityKind::Faces) => "Face group this entry applies to.",
            (false, GroupEntityKind::Volumes) => "Volume group this entry applies to.",
        });
        let selected_text = match current {
            None if optional => "(default patch)".to_owned(),
            None | Some("") => "(no group)".to_owned(),
            Some(name) if !options.iter().any(|option| option == name) => {
                format!("⚠ {name}")
            }
            Some(name) => name.to_owned(),
        };
        egui::ComboBox::from_id_salt(id_salt)
            .width(180.0)
            .truncate()
            .selected_text(selected_text)
            .show_ui(ui, |ui| {
                if optional
                    && ui
                        .selectable_label(current.is_none(), "(default patch)")
                        .clicked()
                {
                    action = Some(GroupAction::Set(None));
                }
                for name in options {
                    let selected = current == Some(name.as_str());
                    if ui.selectable_label(selected, name).clicked() {
                        action = Some(GroupAction::Set(Some(name.clone())));
                    }
                }
                if options.is_empty() && !optional {
                    let message = match entity {
                        GroupEntityKind::Faces => {
                            "No face groups defined yet — add one from a selection."
                        }
                        GroupEntityKind::Volumes => {
                            "No volume groups defined yet — add a body/volume group in the Groups panel."
                        }
                    };
                    ui.label(egui::RichText::new(message).weak().small());
                }
            });
        if entity == GroupEntityKind::Faces {
            let enabled = selection_count > 0;
            let response = if enabled {
                ui.add_enabled(true, egui::Button::new("Add from selection"))
                    .on_hover_text(format!(
                        "Use the {selection_count} face(s) selected in the viewport \
                         (creates a face group when none matches)."
                    ))
            } else {
                ui.add_enabled(false, egui::Button::new("Add from selection"))
                    .on_disabled_hover_text("Select faces in the viewport first.")
            };
            if response.clicked() {
                action = Some(GroupAction::FromSelection);
            }
        }
    });
    action
}

/// The selected `[[bc]]` entry editor.
fn bc_entry_editor(ui: &mut Ui, state: &mut AppState, index: usize) {
    let analysis = state.case.case.analysis;
    let Some(initial) = state.case.bcs.get(index).cloned() else {
        return;
    };
    let applicable = bc_is_applicable(&initial, analysis);
    let current_type = BcType::from_spec(&initial);

    ui.strong(format!("Boundary condition #{index}"));
    if !applicable {
        let alternatives: Vec<&str> = bc_types_for(analysis.physics())
            .into_iter()
            .map(BcType::type_name)
            .collect();
        wrong_physics_note(
            ui,
            initial.physics(),
            analysis,
            "boundary condition",
            &alternatives,
        );
    }

    let mut group_error: Option<String> = None;
    let mut group_warning: Option<String> = None;
    let mut picked_type: Option<BcType> = None;
    let selection_count = state.selection.faces.len();

    let weak = ui.visuals().weak_text_color();
    ui.scope(|ui| {
        if !applicable {
            ui.visuals_mut().override_text_color = Some(weak);
        }

        // --- filtered type dropdown (plus the current type as a no-op row
        //     when it belongs to another physics) ---
        ui.horizontal_wrapped(|ui| {
            ui.label("Type").on_hover_text(format!(
                "Boundary condition type; only {} types are offered for {}.",
                physics_name(analysis.physics()),
                analysis.as_str()
            ));
            egui::ComboBox::from_id_salt(("fema_bc_type", index))
                .selected_text(current_type.type_name())
                .show_ui(ui, |ui| {
                    for bc_type in bc_types_for(analysis.physics()) {
                        if ui
                            .selectable_label(bc_type == current_type, bc_type.type_name())
                            .clicked()
                        {
                            picked_type = Some(bc_type);
                        }
                    }
                });
        });
        if let Some(bc_type) = picked_type {
            set_bc_type(state, index, bc_type);
        }

        // Re-read after a possible type switch so the group/fields reflect the
        // current variant.
        let Some(current) = state.case.bcs.get(index).cloned() else {
            return;
        };
        let bc_type = BcType::from_spec(&current);
        let current_group = current.group().map(str::to_owned);
        let options = group_names_for(state, GroupEntityKind::Faces);
        if let Some(action) = group_controls(
            ui,
            ("fema_bc_group", index),
            &options,
            current_group.as_deref(),
            bc_type.optional_group(),
            GroupEntityKind::Faces,
            selection_count,
        ) {
            match action {
                GroupAction::Set(group) => {
                    set_bc_group(state, index, group.as_deref());
                }
                GroupAction::FromSelection => {
                    if let Err(err) = set_bc_group_from_selection(state, index) {
                        group_error = Some(err);
                    }
                }
            }
        }
        if let Some(group) = state.case.bcs.get(index).and_then(BcSpec::group)
            && let Some(warning) =
                group_entity_warning(state, group, GroupEntityKind::Faces, bc_type.type_name())
        {
            group_warning = Some(warning);
        }

        bc_fields_editor(ui, state, index);
    });

    if let Some(warning) = group_warning {
        warning_line(ui, &warning);
    }
    if let Some(err) = group_error {
        inline_error(ui, &err);
    }

    if let Some(report) = state.validation.as_ref() {
        show_entry_diagnostics(ui, &bc_entry_diagnostics(report, index));
    }

    ui.add_space(4.0);
    if ui
        .button("✕ delete boundary condition")
        .on_hover_text("Remove this [[bc]] entry (no undo in v1).")
        .clicked()
    {
        remove_bc(state, index);
    }
}

/// The selected `[[load]]` entry editor.
fn load_entry_editor(ui: &mut Ui, state: &mut AppState, index: usize) {
    let analysis = state.case.case.analysis;
    let Some(initial) = state.case.loads.get(index).cloned() else {
        return;
    };
    let applicable = load_is_applicable(&initial, analysis);
    let current_type = LoadType::from_spec(&initial);

    ui.strong(format!("Load #{index}"));
    if !applicable {
        let alternatives: Vec<&str> = load_types_for(analysis.physics())
            .into_iter()
            .map(LoadType::type_name)
            .collect();
        wrong_physics_note(ui, initial.physics(), analysis, "load", &alternatives);
    }

    let mut group_error: Option<String> = None;
    let mut group_warning: Option<String> = None;
    let mut picked_type: Option<LoadType> = None;
    let selection_count = state.selection.faces.len();

    let weak = ui.visuals().weak_text_color();
    ui.scope(|ui| {
        if !applicable {
            ui.visuals_mut().override_text_color = Some(weak);
        }

        ui.horizontal_wrapped(|ui| {
            let options = load_types_for(analysis.physics());
            if options.is_empty() {
                ui.label("Type").on_hover_text(
                    "CFD analyses have no [[load]] entries; switch the analysis or \
                     delete this load.",
                );
                ui.label(current_type.type_name());
            } else {
                ui.label("Type").on_hover_text(format!(
                    "Load type; only {} types are offered for {}.",
                    physics_name(analysis.physics()),
                    analysis.as_str()
                ));
                egui::ComboBox::from_id_salt(("fema_load_type", index))
                    .selected_text(current_type.type_name())
                    .show_ui(ui, |ui| {
                        for load_type in options {
                            if ui
                                .selectable_label(load_type == current_type, load_type.type_name())
                                .clicked()
                            {
                                picked_type = Some(load_type);
                            }
                        }
                    });
            }
        });
        if let Some(load_type) = picked_type {
            set_load_type(state, index, load_type);
        }

        let Some(current) = state.case.loads.get(index).cloned() else {
            return;
        };
        let load_type = LoadType::from_spec(&current);
        if let Some(entity) = load_type.group_entity() {
            let current_group = current.group().map(str::to_owned);
            let options = group_names_for(state, entity);
            if let Some(action) = group_controls(
                ui,
                ("fema_load_group", index),
                &options,
                current_group.as_deref(),
                false,
                entity,
                selection_count,
            ) {
                match action {
                    GroupAction::Set(group) => {
                        set_load_group(state, index, group.as_deref());
                    }
                    GroupAction::FromSelection => {
                        if let Err(err) = set_load_group_from_selection(state, index) {
                            group_error = Some(err);
                        }
                    }
                }
            }
            if let Some(group) = state.case.loads.get(index).and_then(LoadSpec::group)
                && let Some(warning) =
                    group_entity_warning(state, group, entity, load_type.type_name())
            {
                group_warning = Some(warning);
            }
        } else {
            ui.label(
                egui::RichText::new("No group: gravity applies to all material-assigned volumes.")
                    .weak()
                    .small(),
            );
        }

        load_fields_editor(ui, state, index);
    });

    if let Some(warning) = group_warning {
        warning_line(ui, &warning);
    }
    if let Some(err) = group_error {
        inline_error(ui, &err);
    }

    if let Some(report) = state.validation.as_ref() {
        show_entry_diagnostics(ui, &load_entry_diagnostics(report, index));
    }

    ui.add_space(4.0);
    if ui
        .button("✕ delete load")
        .on_hover_text("Remove this [[load]] entry (no undo in v1).")
        .clicked()
    {
        remove_load(state, index);
    }
}

/// Inline warning banner for an entry whose physics differs from the current
/// analysis kind. `alternatives` lists the type names the current analysis
/// offers (empty for CFD loads): when empty the note tells the user to delete
/// the entry instead of pointing at an impossible type dropdown.
fn wrong_physics_note(
    ui: &mut Ui,
    entry_physics: Physics,
    analysis: AnalysisKind,
    what: &str,
    alternatives: &[&str],
) {
    ui.horizontal_wrapped(|ui| {
        ui.colored_label(egui::Color32::YELLOW, "⚠");
        if alternatives.is_empty() {
            let table = if what == "load" { "load" } else { "bc" };
            ui.label(format!(
                "This {} {} entry does not apply to '{}' ({} analysis); case validation \
                 flags it. Delete this {}: {} analyses have no [[{table}]] entries.",
                physics_name(entry_physics),
                what,
                analysis.as_str(),
                physics_name(analysis.physics()),
                what,
                physics_name(analysis.physics()),
            ));
        } else {
            ui.label(format!(
                "This {} {} entry does not apply to '{}' ({} analysis); case validation \
                 flags it. Pick a {} type below or delete it.",
                physics_name(entry_physics),
                what,
                analysis.as_str(),
                physics_name(analysis.physics()),
                physics_name(analysis.physics()),
            ));
        }
    });
}

/// One inline yellow warning line (e.g. a group that lacks the entity kind
/// required by the entry).
fn warning_line(ui: &mut Ui, message: &str) {
    ui.horizontal_wrapped(|ui| {
        ui.colored_label(egui::Color32::YELLOW, "⚠");
        ui.colored_label(egui::Color32::YELLOW, message);
    });
}

/// Renders an entry's inline validation diagnostics (shared by the BC and
/// load editors).
fn show_entry_diagnostics(ui: &mut Ui, diagnostics: &[&Diagnostic]) {
    if diagnostics.is_empty() {
        return;
    }
    ui.add_space(4.0);
    for diagnostic in diagnostics {
        diagnostic_line(ui, diagnostic.severity, &diagnostic.message);
    }
}

/// The type-specific BC fields (everything except the group selector).
/// Direct edits mark the state dirty and refresh validation once.
fn bc_fields_editor(ui: &mut Ui, state: &mut AppState, index: usize) {
    let Some(spec) = state.case.bcs.get(index).cloned() else {
        return;
    };
    let mut dirty = false;
    match spec {
        BcSpec::Fixed { .. } | BcSpec::Slip { .. } | BcSpec::Symmetry { .. } => {}
        BcSpec::Pinned { .. } => {
            let dofs = match state.case.bcs.get(index) {
                Some(BcSpec::Pinned { dofs, .. }) => dofs.clone(),
                _ => Vec::new(),
            };
            ui.horizontal_wrapped(|ui| {
                ui.label("Fixed DOFs")
                    .on_hover_text("Translation components fixed by this partial support.");
                for (dof, label) in [(Dof::X, "x"), (Dof::Y, "y"), (Dof::Z, "z")] {
                    let mut active = dofs.contains(&dof);
                    if ui.checkbox(&mut active, label).changed() {
                        set_pinned_dof(state, index, dof, active);
                    }
                }
            });
        }
        BcSpec::Temperature { .. } => {
            if let Some(BcSpec::Temperature { value, .. }) = state.case.bcs.get_mut(index) {
                ui.horizontal(|ui| {
                    ui.label("value")
                        .on_hover_text("Prescribed temperature [K].");
                    dirty |= drag(ui, value, SPEED_TEMPERATURE, "K");
                });
            }
        }
        BcSpec::HeatFlux { .. } => {
            if let Some(BcSpec::HeatFlux { flux, .. }) = state.case.bcs.get_mut(index) {
                ui.horizontal(|ui| {
                    ui.label("flux")
                        .on_hover_text("Heat flux [W/m²], positive INTO the body.");
                    dirty |= drag(ui, flux, SPEED_FLUX, "W/m²");
                });
            }
        }
        BcSpec::Convection { .. } => {
            if let Some(BcSpec::Convection { h, ambient, .. }) = state.case.bcs.get_mut(index) {
                ui.horizontal(|ui| {
                    ui.label("h")
                        .on_hover_text("Convection coefficient [W/(m²·K)] (> 0).");
                    dirty |= drag(ui, h, SPEED_CONVECTION, "W/(m²·K)");
                });
                ui.horizontal(|ui| {
                    ui.label("ambient")
                        .on_hover_text("Ambient coolant temperature [K]; q = h (T − ambient).");
                    dirty |= drag(ui, ambient, SPEED_TEMPERATURE, "K");
                });
            }
        }
        BcSpec::Radiation { .. } => {
            if let Some(BcSpec::Radiation {
                emissivity,
                ambient,
                ..
            }) = state.case.bcs.get_mut(index)
            {
                ui.horizontal(|ui| {
                    ui.label("emissivity")
                        .on_hover_text("Emissivity in [0, 1]; empty = the material's emissivity.");
                    dirty |= common::optional_drag(
                        ui,
                        emissivity,
                        DEFAULT_EMISSIVITY,
                        SPEED_EMISSIVITY,
                        "",
                        "Clear this optional setting (the documented default applies).",
                        "optional value",
                    );
                });
                ui.horizontal(|ui| {
                    ui.label("ambient")
                        .on_hover_text("Surrounding enclosure temperature [K].");
                    dirty |= drag(ui, ambient, SPEED_TEMPERATURE, "K");
                });
            }
        }
        BcSpec::VelocityInlet { .. } => {
            if let Some(BcSpec::VelocityInlet {
                velocity,
                temperature,
                turbulence_intensity,
                length_scale,
                ..
            }) = state.case.bcs.get_mut(index)
            {
                vector_row(
                    ui,
                    velocity,
                    "velocity",
                    "Inflow velocity [m/s].",
                    "m/s",
                    &mut dirty,
                );
                optional_row(
                    ui,
                    temperature,
                    "temperature",
                    "Inflow temperature [K] (compressible only).",
                    DEFAULT_TEMPERATURE,
                    SPEED_TEMPERATURE,
                    "K",
                    &mut dirty,
                );
                turbulence_rows(ui, turbulence_intensity, length_scale, &mut dirty);
            }
        }
        BcSpec::MassFlowInlet { .. } => {
            if let Some(BcSpec::MassFlowInlet {
                mass_flow,
                temperature,
                turbulence_intensity,
                length_scale,
                ..
            }) = state.case.bcs.get_mut(index)
            {
                ui.horizontal(|ui| {
                    ui.label("mass_flow")
                        .on_hover_text("Inflow mass flow rate [kg/s].");
                    dirty |= drag(ui, mass_flow, SPEED_MASS_FLOW, "kg/s");
                });
                optional_row(
                    ui,
                    temperature,
                    "temperature",
                    "Inflow temperature [K] (compressible only).",
                    DEFAULT_TEMPERATURE,
                    SPEED_TEMPERATURE,
                    "K",
                    &mut dirty,
                );
                turbulence_rows(ui, turbulence_intensity, length_scale, &mut dirty);
            }
        }
        BcSpec::PressureOutlet { .. } => {
            if let Some(BcSpec::PressureOutlet { pressure, .. }) = state.case.bcs.get_mut(index) {
                ui.horizontal(|ui| {
                    ui.label("pressure")
                        .on_hover_text("Static pressure [Pa, gauge].");
                    dirty |= drag(ui, pressure, SPEED_PRESSURE, "Pa");
                });
            }
        }
        BcSpec::Wall { .. } => {
            if let Some(BcSpec::Wall { temperature, .. }) = state.case.bcs.get_mut(index) {
                optional_row(
                    ui,
                    temperature,
                    "temperature",
                    "Optional fixed wall temperature [K] (thermal CFD).",
                    DEFAULT_TEMPERATURE,
                    SPEED_TEMPERATURE,
                    "K",
                    &mut dirty,
                );
            }
        }
        BcSpec::FarField { .. } => {
            if let Some(BcSpec::FarField {
                velocity,
                pressure,
                temperature,
                ..
            }) = state.case.bcs.get_mut(index)
            {
                vector_row(
                    ui,
                    velocity,
                    "velocity",
                    "Free-stream velocity [m/s].",
                    "m/s",
                    &mut dirty,
                );
                ui.horizontal(|ui| {
                    ui.label("pressure")
                        .on_hover_text("Free-stream static pressure [Pa, gauge].");
                    dirty |= drag(ui, pressure, SPEED_PRESSURE, "Pa");
                });
                ui.horizontal(|ui| {
                    ui.label("temperature")
                        .on_hover_text("Free-stream temperature [K].");
                    dirty |= drag(ui, temperature, SPEED_TEMPERATURE, "K");
                });
            }
        }
    }
    if dirty {
        state.dirty = true;
        refresh_validation(state);
    }
}

/// The type-specific load fields (everything except the group selector).
fn load_fields_editor(ui: &mut Ui, state: &mut AppState, index: usize) {
    let Some(spec) = state.case.loads.get(index).cloned() else {
        return;
    };
    let mut dirty = false;
    match spec {
        LoadSpec::Force { .. } => {
            if let Some(LoadSpec::Force { vector, .. }) = state.case.loads.get_mut(index) {
                vector_row(
                    ui,
                    vector,
                    "vector",
                    "Total force vector [N], distributed uniformly by area.",
                    "N",
                    &mut dirty,
                );
            }
        }
        LoadSpec::Pressure { .. } => {
            if let Some(LoadSpec::Pressure { value, .. }) = state.case.loads.get_mut(index) {
                ui.horizontal(|ui| {
                    ui.label("value").on_hover_text(
                        "Pressure [Pa], positive pushes INTO the surface (along −n).",
                    );
                    dirty |= drag(ui, value, SPEED_PRESSURE, "Pa");
                });
            }
        }
        LoadSpec::Gravity { .. } => {
            if let Some(LoadSpec::Gravity { vector }) = state.case.loads.get_mut(index) {
                vector_row(
                    ui,
                    vector,
                    "vector",
                    "Acceleration vector [m/s²]; body force density = ρ·vector.",
                    "m/s²",
                    &mut dirty,
                );
            }
        }
        LoadSpec::Remote { .. } => {
            if let Some(LoadSpec::Remote {
                point,
                force,
                moment,
                coupling,
                ..
            }) = state.case.loads.get_mut(index)
            {
                ui.horizontal(|ui| {
                    ui.label("point")
                        .on_hover_text("Remote point location [m].");
                    dirty |= drag_vec3(ui, point, SPEED_POINT, "m");
                });
                ui.horizontal(|ui| {
                    ui.label("force")
                        .on_hover_text("Force applied at the remote point [N].");
                    dirty |= drag_vec3(ui, force, SPEED_FORCE, "N");
                });
                ui.horizontal(|ui| {
                    ui.label("moment")
                        .on_hover_text("Moment applied at the remote point [N·m].");
                    dirty |= drag_vec3(ui, moment, SPEED_FORCE, "N·m");
                });
                ui.horizontal(|ui| {
                    ui.label("coupling").on_hover_text(
                        "How the coupled nodes follow the remote point: distributing \
                         (RBE3-like) or rigid (RBE2).",
                    );
                    if let Some(picked) = combo(
                        ui,
                        ("fema_load_coupling", index),
                        *coupling,
                        &[
                            (Coupling::Distributing, "distributing"),
                            (Coupling::Rigid, "rigid"),
                        ],
                    ) {
                        *coupling = picked;
                        dirty = true;
                    }
                });
            }
        }
        LoadSpec::VolumeHeat { .. } => {
            if let Some(LoadSpec::VolumeHeat { power_density, .. }) =
                state.case.loads.get_mut(index)
            {
                ui.horizontal(|ui| {
                    ui.label("power_density")
                        .on_hover_text("Volumetric heat source [W/m³].");
                    dirty |= drag(ui, power_density, SPEED_POWER_DENSITY, "W/m³");
                });
            }
        }
        LoadSpec::SurfaceHeat { .. } => {
            if let Some(LoadSpec::SurfaceHeat { power, .. }) = state.case.loads.get_mut(index) {
                ui.horizontal(|ui| {
                    ui.label("power").on_hover_text(
                        "Total power [W] injected into the body (positive = into the body).",
                    );
                    dirty |= drag(ui, power, SPEED_POWER, "W");
                });
            }
        }
    }
    if dirty {
        state.dirty = true;
        refresh_validation(state);
    }
}

/// A vector row with label, tooltip and three x/y/z DragValues carrying the
/// visible SI unit suffix on every component.
fn vector_row(
    ui: &mut Ui,
    vector: &mut Vec3,
    label: &str,
    hover: &str,
    unit: &str,
    dirty: &mut bool,
) {
    ui.horizontal_wrapped(|ui| {
        ui.label(label).on_hover_text(hover);
        *dirty |= drag_vec3(ui, vector, SPEED_VECTOR, unit);
    });
}

/// An optional numeric row (`＋`/`✕` + DragValue) bound to an `Option<f64>`.
#[allow(clippy::too_many_arguments)] // label, tooltip, default, speed, unit + state
fn optional_row(
    ui: &mut Ui,
    value: &mut Option<f64>,
    label: &str,
    hover: &str,
    default: f64,
    speed: f64,
    unit: &str,
    dirty: &mut bool,
) {
    ui.horizontal(|ui| {
        ui.label(label).on_hover_text(hover);
        *dirty |= common::optional_drag(
            ui,
            value,
            default,
            speed,
            unit,
            "Clear this optional setting (the documented default applies).",
            "optional value",
        );
    });
}

/// The optional turbulence intensity / length-scale rows shared by the
/// velocity and mass-flow inlets.
fn turbulence_rows(
    ui: &mut Ui,
    turbulence_intensity: &mut Option<f64>,
    length_scale: &mut Option<f64>,
    dirty: &mut bool,
) {
    optional_row(
        ui,
        turbulence_intensity,
        "turbulence_intensity",
        "Turbulence intensity as a fraction (0.05 = 5 %).",
        DEFAULT_TURBULENCE_INTENSITY,
        SPEED_TURBULENCE,
        "",
        dirty,
    );
    optional_row(
        ui,
        length_scale,
        "length_scale",
        "Turbulence length scale [m].",
        DEFAULT_LENGTH_SCALE,
        SPEED_LENGTH,
        "m",
        dirty,
    );
}

// Shared egui building blocks (diagnostic_line, inline_error, combo, drag,
// drag_vec3 and optional_drag) live in `crate::panels::common`.

#[cfg(test)]
mod tests {
    use fema_core::case::Case;
    use fema_core::groups::GroupDef;

    use super::*;
    use crate::state::blank_case;

    /// All eight analysis kinds in dropdown order.
    const ALL_KINDS: [AnalysisKind; 8] = [
        AnalysisKind::StructuralStatic,
        AnalysisKind::StructuralModal,
        AnalysisKind::ThermalSteady,
        AnalysisKind::ThermalTransient,
        AnalysisKind::CfdIncompressibleSteady,
        AnalysisKind::CfdIncompressibleTransient,
        AnalysisKind::CfdCompressibleSteady,
        AnalysisKind::CfdCompressibleTransient,
    ];

    /// Fixture with face groups `clamp` (tags 1, 2), `tip` (tag 3) and the
    /// volume group `body` (tag 1), on analysis kind `kind`.
    fn fixture_state(kind: AnalysisKind) -> AppState {
        let mut state = AppState::for_tests();
        state.case = blank_case();
        state.case.case.name = "bcs_loads_fixture".to_owned();
        state.case.case.analysis = kind;
        state.case.groups.insert(
            "clamp".to_owned(),
            GroupDef {
                faces: vec![1, 2],
                ..GroupDef::default()
            },
        );
        state.case.groups.insert(
            "tip".to_owned(),
            GroupDef {
                faces: vec![3],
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

    /// Adds every BC and load type applicable to the state's analysis kind.
    fn add_all_applicable(state: &mut AppState) {
        let physics = state.case.case.analysis.physics();
        for bc_type in bc_types_for(physics) {
            add_bc(state, bc_type);
        }
        for load_type in load_types_for(physics) {
            add_load(state, load_type);
        }
    }

    /// Serialized fixture TOML after adding every applicable type.
    fn snapshot_toml(kind: AnalysisKind) -> String {
        let mut state = fixture_state(kind);
        add_all_applicable(&mut state);
        let toml = state.case.to_toml_string().expect("case must serialize");
        let reparsed = Case::from_toml_str(&toml).expect("TOML must re-parse");
        assert_eq!(reparsed, state.case, "TOML round-trip for {kind:?}");
        toml
    }

    #[test]
    fn type_menus_are_filtered_by_analysis_physics() {
        assert_eq!(
            bc_types_for(Physics::Structural),
            vec![BcType::Fixed, BcType::Pinned]
        );
        assert_eq!(
            bc_types_for(Physics::Thermal),
            vec![
                BcType::Temperature,
                BcType::HeatFlux,
                BcType::Convection,
                BcType::Radiation,
            ]
        );
        assert_eq!(
            bc_types_for(Physics::Cfd),
            vec![
                BcType::VelocityInlet,
                BcType::MassFlowInlet,
                BcType::PressureOutlet,
                BcType::Wall,
                BcType::Slip,
                BcType::Symmetry,
                BcType::FarField,
            ]
        );
        assert_eq!(
            load_types_for(Physics::Structural),
            vec![
                LoadType::Force,
                LoadType::Pressure,
                LoadType::Gravity,
                LoadType::Remote
            ]
        );
        assert_eq!(
            load_types_for(Physics::Thermal),
            vec![LoadType::VolumeHeat, LoadType::SurfaceHeat]
        );
        assert!(load_types_for(Physics::Cfd).is_empty());

        // Every variant belongs to exactly one physics and is offered only
        // for that physics.
        for bc_type in BcType::ALL {
            let matching = [Physics::Structural, Physics::Thermal, Physics::Cfd]
                .into_iter()
                .filter(|physics| bc_types_for(*physics).contains(&bc_type))
                .count();
            assert_eq!(matching, 1, "{bc_type:?} must belong to one physics");
        }
        for load_type in LoadType::ALL {
            let matching = [Physics::Structural, Physics::Thermal, Physics::Cfd]
                .into_iter()
                .filter(|physics| load_types_for(*physics).contains(&load_type))
                .count();
            assert_eq!(matching, 1, "{load_type:?} must belong to one physics");
        }
        assert_eq!(default_bc_type(Physics::Structural), BcType::Fixed);
        assert_eq!(default_bc_type(Physics::Thermal), BcType::Temperature);
        assert_eq!(default_bc_type(Physics::Cfd), BcType::VelocityInlet);
        assert_eq!(
            default_load_type(Physics::Structural),
            Some(LoadType::Force)
        );
        assert_eq!(
            default_load_type(Physics::Thermal),
            Some(LoadType::SurfaceHeat)
        );
        assert_eq!(default_load_type(Physics::Cfd), None);
    }

    #[test]
    fn every_analysis_kind_adds_all_its_applicable_types() {
        for kind in ALL_KINDS {
            let mut state = fixture_state(kind);
            let physics = kind.physics();
            let bc_types = bc_types_for(physics);
            let load_types = load_types_for(physics);

            for (offset, bc_type) in bc_types.iter().enumerate() {
                let index = add_bc(&mut state, *bc_type);
                assert_eq!(index, offset);
                let bc = &state.case.bcs[index];
                assert_eq!(BcType::from_spec(bc), *bc_type);
                assert!(bc_is_applicable(bc, kind), "{bc_type:?} for {kind:?}");
                assert_eq!(bc.physics(), physics);
                assert_eq!(state.tree_selection, TreeItem::Bc(index));
            }
            for (offset, load_type) in load_types.iter().enumerate() {
                let index = add_load(&mut state, *load_type);
                assert_eq!(index, offset);
                let load = &state.case.loads[index];
                assert_eq!(LoadType::from_spec(load), *load_type);
                assert!(load_is_applicable(load, kind), "{load_type:?} for {kind:?}");
                assert_eq!(load.physics(), physics);
                assert_eq!(state.tree_selection, TreeItem::Load(index));
            }
            assert_eq!(state.case.bcs.len(), bc_types.len());
            assert_eq!(state.case.loads.len(), load_types.len());
            assert!(state.dirty, "adding entries marks the document dirty");

            // Defaults reference the first face group (`clamp`); gravity has
            // no group; optional CFD groups keep a prefilled group when one
            // exists.
            for bc in &state.case.bcs {
                assert_eq!(bc.group(), Some("clamp"), "{bc:?}");
            }
            for load in &state.case.loads {
                match load {
                    LoadSpec::Gravity { .. } => assert_eq!(load.group(), None),
                    LoadSpec::VolumeHeat { .. } => {
                        assert_eq!(
                            load.group(),
                            Some("body"),
                            "volume heat targets a volume group"
                        )
                    }
                    _ => assert_eq!(load.group(), Some("clamp"), "{load:?}"),
                }
            }
        }
    }

    #[test]
    fn toml_snapshots_for_each_analysis_kind() {
        insta::assert_snapshot!(
            "structural_static",
            snapshot_toml(AnalysisKind::StructuralStatic)
        );
        insta::assert_snapshot!(
            "structural_modal",
            snapshot_toml(AnalysisKind::StructuralModal)
        );
        insta::assert_snapshot!("thermal_steady", snapshot_toml(AnalysisKind::ThermalSteady));
        insta::assert_snapshot!(
            "thermal_transient",
            snapshot_toml(AnalysisKind::ThermalTransient)
        );
        insta::assert_snapshot!(
            "cfd_incompressible_steady",
            snapshot_toml(AnalysisKind::CfdIncompressibleSteady)
        );
        insta::assert_snapshot!(
            "cfd_incompressible_transient",
            snapshot_toml(AnalysisKind::CfdIncompressibleTransient)
        );
        insta::assert_snapshot!(
            "cfd_compressible_steady",
            snapshot_toml(AnalysisKind::CfdCompressibleSteady)
        );
        insta::assert_snapshot!(
            "cfd_compressible_transient",
            snapshot_toml(AnalysisKind::CfdCompressibleTransient)
        );
    }

    #[test]
    fn default_templates_cover_every_schema_field() {
        let pinned = BcType::Pinned.default_spec(Some("clamp"));
        assert_eq!(
            pinned,
            BcSpec::Pinned {
                group: "clamp".to_owned(),
                dofs: vec![Dof::Z],
            }
        );
        assert_eq!(
            BcType::Radiation.default_spec(Some("clamp")),
            BcSpec::Radiation {
                group: "clamp".to_owned(),
                emissivity: None,
                ambient: DEFAULT_TEMPERATURE,
            }
        );
        assert_eq!(
            BcType::VelocityInlet.default_spec(None),
            BcSpec::VelocityInlet {
                group: None,
                velocity: [0.0, 0.0, 0.0],
                temperature: None,
                turbulence_intensity: None,
                length_scale: None,
            }
        );
        assert_eq!(
            BcType::FarField.default_spec(Some("clamp")),
            BcSpec::FarField {
                group: Some("clamp".to_owned()),
                velocity: [0.0, 0.0, 0.0],
                pressure: 0.0,
                temperature: DEFAULT_TEMPERATURE,
            }
        );

        for bc_type in BcType::ALL {
            let spec = bc_type.default_spec(Some("clamp"));
            assert_eq!(BcType::from_spec(&spec), bc_type);
            assert_eq!(spec.type_name(), bc_type.type_name());
            assert_eq!(spec.physics(), bc_type.physics());
            let has_optional_group = matches!(
                spec,
                BcSpec::VelocityInlet { .. }
                    | BcSpec::PressureOutlet { .. }
                    | BcSpec::FarField { .. }
            );
            assert_eq!(bc_type.optional_group(), has_optional_group);
        }
        for load_type in LoadType::ALL {
            let spec = load_type.default_spec(Some("clamp"));
            assert_eq!(LoadType::from_spec(&spec), load_type);
            assert_eq!(spec.type_name(), load_type.type_name());
            assert_eq!(spec.physics(), load_type.physics());
            assert_eq!(spec.group(), load_type.uses_group().then_some("clamp"));
        }
        assert_eq!(
            LoadType::Remote.default_spec(Some("clamp")),
            LoadSpec::Remote {
                group: "clamp".to_owned(),
                point: [0.0, 0.0, 0.0],
                force: [0.0, 0.0, 0.0],
                moment: [0.0, 0.0, 0.0],
                coupling: Coupling::Distributing,
            }
        );
        assert_eq!(
            LoadType::Gravity.default_spec(None),
            LoadSpec::Gravity {
                vector: DEFAULT_GRAVITY,
            }
        );
    }

    #[test]
    fn group_dropdown_lists_existing_groups_in_name_order() {
        let state = fixture_state(AnalysisKind::StructuralStatic);
        assert_eq!(group_names(&state), vec!["body", "clamp", "tip"]);

        let mut state = fixture_state(AnalysisKind::StructuralStatic);
        state.case.groups.insert(
            "alpha".to_owned(),
            GroupDef {
                faces: vec![9],
                ..GroupDef::default()
            },
        );
        assert_eq!(group_names(&state), vec!["alpha", "body", "clamp", "tip"]);
        assert_eq!(preferred_group(&state).as_deref(), Some("alpha"));
    }

    #[test]
    fn add_from_selection_prefills_a_group_from_selected_faces() {
        let mut state = fixture_state(AnalysisKind::StructuralStatic);
        state.selection.faces = std::collections::BTreeSet::from([7, 4, 9]);
        state.scene_version = 0;

        let index = add_bc_from_selection(&mut state, BcType::Fixed).expect("faces selected");
        assert_eq!(index, 0);
        assert_eq!(
            state.case.bcs[0],
            BcSpec::Fixed {
                group: "group1".to_owned(),
            },
            "a new face group is created and prefilled as the BC group"
        );
        assert_eq!(state.case.groups["group1"].faces, vec![4, 7, 9]);
        assert_eq!(state.tree_selection, TreeItem::Bc(0));
        assert_eq!(
            state.scene_version, 1,
            "creating a group bumps scene_version"
        );
        assert!(state.dirty);

        // The same selection reuses the matching group instead of creating a
        // second group; a different selection creates the next name.
        state.selection.faces = std::collections::BTreeSet::from([4, 7, 9]);
        let load_index =
            add_load_from_selection(&mut state, LoadType::Force).expect("faces selected");
        assert_eq!(
            state.case.loads[load_index],
            LoadSpec::Force {
                group: "group1".to_owned(),
                vector: [0.0, 0.0, 0.0],
            }
        );
        assert!(!state.case.groups.contains_key("group2"));
        assert_eq!(state.tree_selection, TreeItem::Load(load_index));

        // A selection equal to an existing group (`tip` = face 3) reuses it.
        state.selection.faces = std::collections::BTreeSet::from([3]);
        let index = add_bc_from_selection(&mut state, BcType::Pinned).expect("faces selected");
        assert_eq!(state.case.bcs[index].group(), Some("tip"));

        // A fresh selection creates group2.
        state.selection.faces = std::collections::BTreeSet::from([11]);
        let index = add_bc_from_selection(&mut state, BcType::Fixed).expect("faces selected");
        assert_eq!(state.case.bcs[index].group(), Some("group2"));
        assert_eq!(state.case.groups["group2"].faces, vec![11]);

        // Gravity needs no group and works even without a selection.
        state.selection.faces.clear();
        let gravity =
            add_load_from_selection(&mut state, LoadType::Gravity).expect("gravity needs no group");
        assert_eq!(
            state.case.loads[gravity],
            LoadSpec::Gravity {
                vector: DEFAULT_GRAVITY,
            }
        );
    }

    #[test]
    fn add_from_selection_requires_a_face_selection() {
        let mut state = fixture_state(AnalysisKind::StructuralStatic);
        let before = state.case.clone();
        let err = add_bc_from_selection(&mut state, BcType::Fixed)
            .expect_err("empty selection must fail");
        assert!(err.contains("Select one or more faces"), "{err}");
        let err = add_load_from_selection(&mut state, LoadType::Force)
            .expect_err("empty selection must fail");
        assert!(err.contains("Select one or more faces"), "{err}");
        assert_eq!(state.case, before, "failed add leaves the case untouched");
        assert!(!state.dirty);
    }

    #[test]
    fn entry_group_can_be_prefilled_from_selection() {
        let mut state = fixture_state(AnalysisKind::StructuralStatic);
        let bc_index = add_bc(&mut state, BcType::Fixed); // clamp
        let load_index = add_load(&mut state, LoadType::Remote); // clamp
        let group_b_index = add_load(&mut state, LoadType::Gravity);
        assert_eq!(state.case.bcs[bc_index].group(), Some("clamp"));

        state.selection.faces = std::collections::BTreeSet::from([5, 6]);
        let group = set_bc_group_from_selection(&mut state, bc_index).expect("faces selected");
        assert_eq!(group, "group1");
        assert_eq!(state.case.bcs[bc_index].group(), Some("group1"));
        assert_eq!(state.tree_selection, TreeItem::Bc(bc_index));

        state.selection.faces = std::collections::BTreeSet::from([3]);
        let group = set_load_group_from_selection(&mut state, load_index).expect("faces selected");
        assert_eq!(group, "tip", "existing matching group is reused");
        assert_eq!(state.case.loads[load_index].group(), Some("tip"));
        assert_eq!(state.tree_selection, TreeItem::Load(load_index));

        assert!(set_load_group_from_selection(&mut state, group_b_index).is_err());
        assert!(set_bc_group_from_selection(&mut state, 99).is_err());
        state.selection.faces.clear();
        assert!(set_bc_group_from_selection(&mut state, bc_index).is_err());
        assert_eq!(state.case.bcs[bc_index].group(), Some("group1"));
    }

    #[test]
    fn type_switch_preserves_group_and_pinned_dofs_are_canonical() {
        let mut state = fixture_state(AnalysisKind::StructuralStatic);
        let bc_index = add_bc(&mut state, BcType::Fixed);
        assert_eq!(state.case.bcs[bc_index].group(), Some("clamp"));

        assert!(set_bc_type(&mut state, bc_index, BcType::Pinned));
        assert_eq!(
            state.case.bcs[bc_index],
            BcSpec::Pinned {
                group: "clamp".to_owned(),
                dofs: vec![Dof::Z],
            }
        );
        assert!(!set_bc_type(&mut state, bc_index, BcType::Pinned), "no-op");

        assert!(set_pinned_dof(&mut state, bc_index, Dof::X, true));
        assert!(set_pinned_dof(&mut state, bc_index, Dof::Y, true));
        assert_eq!(
            state.case.bcs[bc_index],
            BcSpec::Pinned {
                group: "clamp".to_owned(),
                dofs: vec![Dof::X, Dof::Y, Dof::Z],
            },
            "dofs are kept in canonical x/y/z order"
        );
        assert!(set_pinned_dof(&mut state, bc_index, Dof::Y, false));
        assert_eq!(
            state.case.bcs[bc_index],
            BcSpec::Pinned {
                group: "clamp".to_owned(),
                dofs: vec![Dof::X, Dof::Z],
            }
        );
        // Switching to another type and back resets to the template but keeps
        // the group.
        assert!(set_bc_type(&mut state, bc_index, BcType::Fixed));
        assert_eq!(state.case.bcs[bc_index].group(), Some("clamp"));

        let load_index = add_load(&mut state, LoadType::Force);
        assert!(set_load_type(&mut state, load_index, LoadType::Pressure));
        assert_eq!(
            state.case.loads[load_index],
            LoadSpec::Pressure {
                group: "clamp".to_owned(),
                value: 0.0,
            }
        );
        assert!(set_load_type(&mut state, load_index, LoadType::Gravity));
        assert_eq!(
            state.case.loads[load_index],
            LoadSpec::Gravity {
                vector: DEFAULT_GRAVITY,
            }
        );
        assert!(set_load_type(&mut state, load_index, LoadType::Force));
        assert_eq!(state.case.loads[load_index].group(), Some("clamp"));
    }

    #[test]
    fn group_editing_handles_required_optional_and_stale_groups() {
        let mut state = fixture_state(AnalysisKind::CfdIncompressibleSteady);
        let inlet = add_bc(&mut state, BcType::VelocityInlet);
        assert_eq!(state.case.bcs[inlet].group(), Some("clamp"));

        assert!(set_bc_group(&mut state, inlet, None));
        assert_eq!(state.case.bcs[inlet].group(), None);
        assert!(!set_bc_group(&mut state, inlet, None));
        assert!(set_bc_group(&mut state, inlet, Some("tip")));
        assert_eq!(state.case.bcs[inlet].group(), Some("tip"));

        let outlet = add_bc(&mut state, BcType::PressureOutlet);
        assert!(set_bc_group(&mut state, outlet, Some("missing")));
        assert_eq!(state.case.bcs[outlet].group(), Some("missing"));
        assert!(!set_bc_group(&mut state, 99, Some("tip")));

        let force = add_load(&mut state, LoadType::Force);
        assert!(set_load_group(&mut state, force, Some("tip")));
        assert_eq!(state.case.loads[force].group(), Some("tip"));
        assert!(!set_load_group(&mut state, force, Some("tip")));
        let gravity = add_load(&mut state, LoadType::Gravity);
        assert!(!set_load_group(&mut state, gravity, Some("tip")));
        assert!(!set_load_group(&mut state, 99, Some("tip")));
    }

    #[test]
    fn move_and_remove_keep_tree_selection_on_the_same_entry() {
        let mut state = fixture_state(AnalysisKind::StructuralStatic);
        let a = add_bc(&mut state, BcType::Fixed);
        let b = add_bc(&mut state, BcType::Fixed);
        let c = add_bc(&mut state, BcType::Fixed);
        set_bc_group(&mut state, a, Some("clamp"));
        set_bc_group(&mut state, b, Some("tip"));
        set_bc_group(&mut state, c, Some("clamp"));

        state.tree_selection = TreeItem::Bc(b);
        assert!(move_bc(&mut state, b, -1));
        assert_eq!(
            state.case.bcs.iter().map(BcSpec::group).collect::<Vec<_>>(),
            vec![Some("tip"), Some("clamp"), Some("clamp")]
        );
        assert_eq!(
            state.tree_selection,
            TreeItem::Bc(b - 1),
            "selection follows the moved entry"
        );
        assert!(!move_bc(&mut state, 0, -1), "cannot move above the first");
        assert!(!move_bc(&mut state, 2, 1), "cannot move below the last");
        assert!(!move_bc(&mut state, 0, 2), "only single-step moves");

        let load_a = add_load(&mut state, LoadType::Force);
        add_load(&mut state, LoadType::Pressure);
        state.tree_selection = TreeItem::Load(load_a);
        assert!(move_load(&mut state, load_a, 1));
        assert_eq!(
            state
                .case
                .loads
                .iter()
                .map(LoadSpec::type_name)
                .collect::<Vec<_>>(),
            vec!["pressure", "force"]
        );
        assert_eq!(
            state.tree_selection,
            TreeItem::Load(load_a + 1),
            "selection follows the moved load"
        );

        state.tree_selection = TreeItem::Bc(1);
        assert!(remove_bc(&mut state, 0));
        assert_eq!(state.case.bcs.len(), 2);
        assert_eq!(
            state.tree_selection,
            TreeItem::Bc(0),
            "later BC indices shift down after removal"
        );
        // Load selections are indexed in their own list and do not shift when
        // a BC is removed.
        state.tree_selection = TreeItem::Load(load_a);
        assert!(remove_bc(&mut state, 0));
        assert_eq!(state.tree_selection, TreeItem::Load(load_a));
        // Removing the selected BC resets the selection to None.
        state.tree_selection = TreeItem::Bc(0);
        assert!(remove_bc(&mut state, 0));
        assert_eq!(state.tree_selection, TreeItem::None);
        assert!(!remove_bc(&mut state, 99));
        assert!(!remove_load(&mut state, 99));
    }

    #[test]
    fn wrong_physics_entries_are_flagged_and_greyed() {
        let mut state = fixture_state(AnalysisKind::StructuralStatic);
        let fixed = add_bc(&mut state, BcType::Fixed);
        let _force = add_load(&mut state, LoadType::Force);
        // Add a thermal BC and a thermal load on a structural analysis kind.
        let thermal_bc = add_bc(&mut state, BcType::Temperature);
        let thermal_load = add_load(&mut state, LoadType::VolumeHeat);
        assert_eq!(thermal_bc, 1);
        assert_eq!(thermal_load, 1);

        let analysis = state.case.case.analysis;
        assert!(bc_is_applicable(&state.case.bcs[fixed], analysis));
        assert!(!bc_is_applicable(&state.case.bcs[thermal_bc], analysis));
        assert!(!load_is_applicable(
            &state.case.loads[thermal_load],
            analysis
        ));

        refresh_validation(&mut state);
        let report = state.validation.as_ref().expect("validation report");
        assert!(
            report.diagnostics.iter().any(|diagnostic| {
                diagnostic.path == format!("bc[{thermal_bc}]")
                    && diagnostic.message.contains("thermal boundary condition")
            }),
            "wrong-physics BC must be flagged:\n{report}"
        );
        assert!(
            report.diagnostics.iter().any(|diagnostic| {
                diagnostic.path == format!("load[{thermal_load}]")
                    && diagnostic.message.contains("thermal load")
            }),
            "wrong-physics load must be flagged:\n{report}"
        );

        // The edited entry renders a warning paragraphs and stays selectable.
        state.tree_selection = TreeItem::Bc(thermal_bc);
        let texts = render_texts(&mut state);
        assert!(
            texts.iter().any(|text| text.contains("does not apply to")),
            "wrong-physics entry must show an inline note: {texts:?}"
        );
    }

    #[test]
    fn validation_diagnostics_are_filtered_to_the_entry() {
        let mut state = fixture_state(AnalysisKind::StructuralStatic);
        add_bc(&mut state, BcType::Fixed);
        add_bc(&mut state, BcType::Pinned);
        add_load(&mut state, LoadType::Force);
        set_bc_group(&mut state, 0, Some("missing_bc_group"));
        set_bc_group(&mut state, 1, Some("clamp"));
        set_load_group(&mut state, 0, Some("missing_load_group"));
        refresh_validation(&mut state);
        let report = state.validation.as_ref().expect("validation report");

        let bc0 = bc_entry_diagnostics(report, 0);
        assert!(
            bc0.iter()
                .any(|diagnostic| diagnostic.path == "bc[0].group"),
            "bc[0] diagnostics: {bc0:?}"
        );
        assert!(
            bc0.iter()
                .all(|diagnostic| diagnostic.path.starts_with("bc[0]")),
            "entry filter must only return bc[0] paths: {bc0:?}"
        );
        assert!(
            bc_entry_diagnostics(report, 1)
                .iter()
                .all(|diagnostic| !diagnostic.path.starts_with("bc[0]")),
            "bc[1] filter must not include bc[0]"
        );
        let load0 = load_entry_diagnostics(report, 0);
        assert_eq!(load0.len(), 1);
        assert_eq!(load0[0].path, "load[0].group");
        assert!(
            load0
                .iter()
                .all(|diagnostic| diagnostic.path.starts_with("load[0]")),
            "load filter must only return load[0] paths: {load0:?}"
        );

        // Section-level diagnostics carry no index.
        assert!(bc_section_diagnostics(report).is_empty());
        assert!(load_section_diagnostics(report).is_empty());

        let mut thermal = fixture_state(AnalysisKind::ThermalSteady);
        refresh_validation(&mut thermal);
        let report = thermal.validation.as_ref().expect("validation report");
        assert!(
            bc_section_diagnostics(report)
                .iter()
                .any(|diagnostic| diagnostic.path == "bc"
                    && diagnostic.message.contains("not determined")),
            "thermal section diagnostic: {report}"
        );

        let mut structural = fixture_state(AnalysisKind::StructuralStatic);
        refresh_validation(&mut structural);
        let report = structural.validation.as_ref().expect("validation report");
        assert!(
            load_section_diagnostics(report)
                .iter()
                .any(|diagnostic| diagnostic.path == "load"),
            "structural no-load warning: {report}"
        );
    }

    #[test]
    fn panel_renders_heading_list_and_selected_entry() {
        let mut state = fixture_state(AnalysisKind::StructuralStatic);
        let bc_index = add_bc(&mut state, BcType::Fixed);
        let load_index = add_load(&mut state, LoadType::Remote);
        state.tree_selection = TreeItem::None;

        let texts = render_texts(&mut state);
        assert!(
            texts
                .iter()
                .any(|text| text == "Boundary conditions & loads"),
            "heading: {texts:?}"
        );
        assert!(
            texts
                .iter()
                .any(|text| text.contains("Boundary conditions (1)")),
            "BC list header: {texts:?}"
        );
        assert!(
            texts.iter().any(|text| text.contains("Loads (1)")),
            "load list header: {texts:?}"
        );

        state.tree_selection = TreeItem::Bc(bc_index);
        let texts = render_texts(&mut state);
        assert!(
            texts
                .iter()
                .any(|text| text.contains("Boundary condition #0")),
            "selected BC editor: {texts:?}"
        );
        assert!(
            texts
                .iter()
                .any(|text| text.contains("Boundary conditions (1)")),
            "the combined list stays visible next to the entry editor: {texts:?}"
        );

        state.tree_selection = TreeItem::Load(load_index);
        let texts = render_texts(&mut state);
        assert!(
            texts.iter().any(|text| text.contains("Load #0")),
            "selected load editor: {texts:?}"
        );
    }

    #[test]
    fn volume_heat_group_targeting_is_entity_aware() {
        let mut state = fixture_state(AnalysisKind::ThermalSteady);
        assert_eq!(
            group_names_for(&state, GroupEntityKind::Faces),
            vec!["clamp", "tip"]
        );
        assert_eq!(
            group_names_for(&state, GroupEntityKind::Volumes),
            vec!["body"]
        );
        assert_eq!(
            preferred_group_for_load(&state, LoadType::VolumeHeat).as_deref(),
            Some("body")
        );
        assert_eq!(
            preferred_group_for_load(&state, LoadType::SurfaceHeat).as_deref(),
            Some("clamp")
        );
        assert_eq!(preferred_group_for_load(&state, LoadType::Gravity), None);

        // A mixed group satisfies both entity kinds; an edge-only group
        // satisfies neither; the implicit `all` group is a volume group.
        state.case.groups.insert(
            "mixed".to_owned(),
            GroupDef {
                faces: vec![4],
                volumes: vec![2],
                ..GroupDef::default()
            },
        );
        state.case.groups.insert(
            "edges".to_owned(),
            GroupDef {
                edges: vec![1],
                ..GroupDef::default()
            },
        );
        assert_eq!(
            group_names_for(&state, GroupEntityKind::Faces),
            vec!["clamp", "mixed", "tip"]
        );
        assert_eq!(
            group_names_for(&state, GroupEntityKind::Volumes),
            vec!["body", "mixed"]
        );
        assert!(group_matches_entity(
            &state,
            "mixed",
            GroupEntityKind::Faces
        ));
        assert!(group_matches_entity(
            &state,
            "mixed",
            GroupEntityKind::Volumes
        ));
        assert!(!group_matches_entity(
            &state,
            "edges",
            GroupEntityKind::Faces
        ));
        assert!(!group_matches_entity(
            &state,
            "edges",
            GroupEntityKind::Volumes
        ));
        assert!(group_matches_entity(
            &state,
            "all",
            GroupEntityKind::Volumes
        ));
        assert!(!group_matches_entity(&state, "all", GroupEntityKind::Faces));

        // Inline warnings for wrong entity kind / placeholder / unknown.
        let volume_warning =
            group_entity_warning(&state, "clamp", GroupEntityKind::Volumes, "volume_heat")
                .expect("face group is not a volume group");
        assert!(
            volume_warning.contains("has no volumes"),
            "{volume_warning}"
        );
        assert!(
            group_entity_warning(&state, "body", GroupEntityKind::Volumes, "volume_heat").is_none()
        );
        assert!(
            group_entity_warning(&state, "mixed", GroupEntityKind::Volumes, "volume_heat")
                .is_none()
        );
        assert!(
            group_entity_warning(&state, "body", GroupEntityKind::Faces, "force")
                .expect("volume group is not a face group")
                .contains("has no faces")
        );
        assert!(
            group_entity_warning(
                &state,
                MISSING_GROUP_PLACEHOLDER,
                GroupEntityKind::Volumes,
                "volume_heat"
            )
            .expect("placeholder warning")
            .contains("No volume group"),
        );

        // Without any volume group, a new VolumeHeat entry keeps the
        // missing-group placeholder instead of falling back to a face group.
        let mut face_only = fixture_state(AnalysisKind::ThermalSteady);
        face_only.case.groups.remove("body");
        assert_eq!(
            preferred_group_for_load(&face_only, LoadType::VolumeHeat),
            None
        );
        let index = add_load(&mut face_only, LoadType::VolumeHeat);
        assert_eq!(
            face_only.case.loads[index].group(),
            Some(MISSING_GROUP_PLACEHOLDER)
        );
    }

    #[test]
    fn type_switch_to_volume_heat_selects_a_volume_group_and_warns_if_none() {
        let mut state = fixture_state(AnalysisKind::StructuralStatic);
        let index = add_load(&mut state, LoadType::Force);
        assert_eq!(state.case.loads[index].group(), Some("clamp"));

        assert!(set_load_type(&mut state, index, LoadType::VolumeHeat));
        assert_eq!(state.case.loads[index].group(), Some("body"));
        assert!(set_load_type(&mut state, index, LoadType::SurfaceHeat));
        assert_eq!(state.case.loads[index].group(), Some("clamp"));
        assert!(set_load_type(&mut state, index, LoadType::VolumeHeat));
        assert_eq!(state.case.loads[index].group(), Some("body"));

        // With no volume group the invalid face group is kept (rather than
        // silently assigning a face group as if it were a volume group) and
        // the editor shows an inline warning.
        let mut face_only = fixture_state(AnalysisKind::StructuralStatic);
        face_only.case.groups.remove("body");
        let index = add_load(&mut face_only, LoadType::Force);
        assert!(set_load_type(&mut face_only, index, LoadType::VolumeHeat));
        assert_eq!(face_only.case.loads[index].group(), Some("clamp"));
        assert!(
            group_entity_warning(&face_only, "clamp", GroupEntityKind::Volumes, "volume_heat")
                .is_some()
        );

        face_only.tree_selection = TreeItem::Load(index);
        let texts = render_texts(&mut face_only);
        assert!(
            texts
                .iter()
                .any(|text| text.contains("requires a volume group")),
            "volume_heat on a face group must show an inline warning: {texts:?}"
        );
        assert!(
            !texts.iter().any(|text| text == "Add from selection"),
            "volume-targeted entries hide Add from selection: {texts:?}"
        );

        // A face-targeted entry still offers Add from selection.
        let face_load = add_load(&mut face_only, LoadType::Force);
        face_only.tree_selection = TreeItem::Load(face_load);
        let texts = render_texts(&mut face_only);
        assert!(
            texts.iter().any(|text| text == "Add from selection"),
            "face-targeted entries keep Add from selection: {texts:?}"
        );
    }

    #[test]
    fn volume_heat_rejects_face_selection_prefill() {
        let mut state = fixture_state(AnalysisKind::ThermalSteady);
        state.selection.faces = std::collections::BTreeSet::from([7]);
        state.scene_version = 0;
        let before = state.case.clone();

        let err = add_load_from_selection(&mut state, LoadType::VolumeHeat)
            .expect_err("volume heat cannot be created from a face selection");
        assert!(err.contains("volume group"), "{err}");
        assert_eq!(state.case, before, "rejected add leaves the case untouched");
        assert!(!state.case.groups.contains_key("group1"));
        assert_eq!(state.scene_version, 0);

        let index = add_load(&mut state, LoadType::VolumeHeat);
        assert_eq!(state.case.loads[index].group(), Some("body"));
        let err = set_load_group_from_selection(&mut state, index)
            .expect_err("volume heat cannot be prefilled from faces");
        assert!(err.contains("volume group"), "{err}");
        assert_eq!(state.case.loads[index].group(), Some("body"));
        assert!(!state.case.groups.contains_key("group1"));
        assert_eq!(state.scene_version, 0);
    }

    #[test]
    fn wrong_physics_cfd_load_note_tells_user_to_delete() {
        let mut state = fixture_state(AnalysisKind::StructuralStatic);
        add_load(&mut state, LoadType::Force);
        state.case.case.analysis = AnalysisKind::CfdIncompressibleSteady;
        refresh_validation(&mut state);
        state.tree_selection = TreeItem::Load(0);
        let texts = render_texts(&mut state);
        assert!(
            texts
                .iter()
                .any(|text| text
                    .contains("Delete this load: CFD analyses have no [[load]] entries.")),
            "CFD loads must not offer a nonexistent type switch: {texts:?}"
        );
        assert!(
            !texts
                .iter()
                .any(|text| text.contains("Pick a CFD type below")),
            "CFD load note must not point at a hidden dropdown: {texts:?}"
        );

        // Analyses with load types keep the type-switch hint.
        let mut state = fixture_state(AnalysisKind::ThermalSteady);
        add_load(&mut state, LoadType::VolumeHeat);
        state.case.case.analysis = AnalysisKind::StructuralStatic;
        refresh_validation(&mut state);
        state.tree_selection = TreeItem::Load(0);
        let texts = render_texts(&mut state);
        assert!(
            texts
                .iter()
                .any(|text| text.contains("Pick a structural type below or delete it.")),
            "wrong-physics loads with alternatives keep the type-switch hint: {texts:?}"
        );
    }

    #[test]
    fn vector_editors_show_visible_unit_suffixes() {
        // Force [N] and Gravity [m/s²].
        let mut state = fixture_state(AnalysisKind::StructuralStatic);
        let force = add_load(&mut state, LoadType::Force);
        let gravity = add_load(&mut state, LoadType::Gravity);
        let remote = add_load(&mut state, LoadType::Remote);
        state.tree_selection = TreeItem::Load(force);
        let texts = render_texts(&mut state);
        assert!(
            texts.iter().any(|text| text.contains(" N")),
            "force vector DragValues must show the N suffix: {texts:?}"
        );
        state.tree_selection = TreeItem::Load(gravity);
        let texts = render_texts(&mut state);
        assert!(
            texts.iter().any(|text| text.contains("m/s²")),
            "gravity vector DragValues must show the m/s² suffix: {texts:?}"
        );
        state.tree_selection = TreeItem::Load(remote);
        let texts = render_texts(&mut state);
        assert!(
            texts.iter().any(|text| text.contains("N·m")),
            "remote moment DragValues keep the N·m suffix: {texts:?}"
        );
        assert!(
            texts.iter().any(|text| text.contains(" m")),
            "remote point DragValues keep the m suffix: {texts:?}"
        );

        // Scalar rows keep their units too.
        let mut thermal = fixture_state(AnalysisKind::ThermalSteady);
        let temperature = add_bc(&mut thermal, BcType::Temperature);
        thermal.tree_selection = TreeItem::Bc(temperature);
        let texts = render_texts(&mut thermal);
        assert!(
            texts.iter().any(|text| text.contains(" K")),
            "scalar temperature DragValue must show the K suffix: {texts:?}"
        );

        // CFD velocity inlets/far-field [m/s].
        let mut state = fixture_state(AnalysisKind::CfdIncompressibleSteady);
        let inlet = add_bc(&mut state, BcType::VelocityInlet);
        state.tree_selection = TreeItem::Bc(inlet);
        let texts = render_texts(&mut state);
        assert!(
            texts.iter().any(|text| text.contains("m/s")),
            "velocity inlet DragValues must show the m/s suffix: {texts:?}"
        );
        let far_field = add_bc(&mut state, BcType::FarField);
        state.tree_selection = TreeItem::Bc(far_field);
        let texts = render_texts(&mut state);
        assert!(
            texts.iter().any(|text| text.contains("m/s")),
            "far-field velocity DragValues must show the m/s suffix: {texts:?}"
        );
    }

    #[test]
    fn group_from_selection_refreshes_validation() {
        let mut state = fixture_state(AnalysisKind::ThermalSteady);
        // Seed a stale report (empty) so we can observe the refresh.
        state.validation = Some(ValidationReport::default());
        state.selection.faces = std::collections::BTreeSet::from([7]);
        state.scene_version = 0;

        let name = group_from_selection(&mut state).expect("faces selected");
        assert_eq!(name, "group1");
        assert_eq!(state.case.groups["group1"].faces, vec![7]);
        assert!(state.dirty);
        assert_eq!(state.scene_version, 1);
        let report = state
            .validation
            .as_ref()
            .expect("group_from_selection must refresh validation");
        assert!(
            report
                .diagnostics
                .iter()
                .any(|diagnostic| diagnostic.path == "bc"
                    && diagnostic.message.contains("not determined")),
            "validation must have been re-run after creating the group: {report}"
        );
    }

    /// Renders the panel with the shared headless helper (same frame size as
    /// the original panel tests).
    fn render_texts(state: &mut AppState) -> Vec<String> {
        common::render_texts(state, 1200.0, 1000.0, show)
    }
}
