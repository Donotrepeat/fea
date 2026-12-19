//! Report data model — task M2-14 (contracts §14).
//!
//! [`build_report_data`] turns a results directory (contracts §12.4) plus the
//! originating [`Case`] into presentation-ready [`ReportData`]: header
//! fields, materials table, boundary-condition / load rows, key results with
//! pass/fail status, per-kind tables and an overall verdict.
//!
//! # Data flow
//!
//! All numbers come from `summary.json` (`fema_post::Summary`) and the stored
//! mesh quality report — physics is **never** recomputed here. The case file
//! only supplies presentation data: case name, analysis kind, geometry file,
//! material assignments (resolved against the material library for the
//! source/E/ν/ρ/yield/k columns) and human-readable BC/load labels. Group
//! labels gain an entity count (e.g. `mount_holes (2 faces)`) by resolving
//! the case groups against the stored Tet10 mesh; a missing or unreadable
//! mesh only drops the count, never the label.
//!
//! # Verdict
//!
//! Only static structural analyses get a verdict (modal/thermal/CFD are
//! [`None`]): the pass/fail decision stored in
//! [`fema_post::StaticSummary::pass`] is reused verbatim; if an older summary
//! lacks it but knows the minimum safety factor, it is compared against the
//! required safety factor ([`StaticSummary::required_safety_factor`], falling
//! back to `[output] min_safety_factor` from the case — contracts §5 has no
//! separate `required_safety_factor` key). Sub-unit formatting lives in
//! private helpers ([`format_length`], [`format_pa`], …) using sensible SI
//! units (mm for small displacements, MPa/GPa for stresses and moduli) with
//! up to 4 significant digits, matching the acceptance example
//! `1.234e-5 m → "0.01234 mm"`.

use std::collections::BTreeMap;
use std::path::Path;

use fema_core::case::{AnalysisKind, BcSpec, Case, LoadSpec, MaterialAssignment};
use fema_core::groups::resolve_groups;
use fema_core::ids::Vec3;
use fema_core::material::{Conductivity, Elastic, Material, MaterialLibrary, MaterialSource};
use fema_post::summary::{StaticSummary, Summary};
use fema_post::{MeshQualityReport, MeshStats, ResultsDir};
use serde::{Deserialize, Serialize};
use tracing::warn;

use crate::error::ReportError;
use crate::raster::ReportImage;

/// A complete, presentation-ready report payload (contracts §14).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ReportData {
    /// Report title, e.g. `"bracket — Structural static"`.
    pub title: String,
    /// Case name from `[case] name`.
    pub case_name: String,
    /// Analysis kind as written in the case file, e.g.
    /// `"structural.static"`.
    pub analysis: String,
    /// Human-readable analysis label, e.g. `"Structural static"`.
    pub analysis_label: String,
    /// Report generation time, RFC 3339.
    pub generated_utc: String,
    /// `fema` version that produced the results (from `manifest.json`,
    /// falling back to this crate's version).
    pub fema_version: String,
    /// Geometry file from `[geometry] file` (as written in the case).
    pub geometry_file: String,
    /// Mesh size statistics from the summary; `None` if the summary is
    /// missing them.
    pub mesh: Option<MeshStats>,
    /// Stored mesh quality report (`mesh/quality.json`), if present.
    pub quality: Option<MeshQualityReport>,
    /// One row per `[[material]]` assignment.
    pub materials: Vec<MaterialRow>,
    /// Boundary conditions as human-labeled key/value rows.
    pub bcs: Vec<KeyValueRow>,
    /// Loads as human-labeled key/value rows.
    pub loads: Vec<KeyValueRow>,
    /// Key results of the analysis kind, with pass/fail status where a
    /// verdict applies.
    pub key_results: Vec<KeyResult>,
    /// Per-kind detail tables (reactions, modes, heat flows, y+, …).
    pub tables: Vec<ReportTable>,
    /// Rendered result images (filled by the pipeline, empty when built
    /// standalone).
    pub images: Vec<ReportImage>,
    /// Overall pass/fail for the strength check; `None` when the analysis
    /// kind has no verdict (modal, thermal, CFD) or the safety factor is
    /// unknown.
    pub verdict: Option<Verdict>,
}

/// One `[[material]]` assignment formatted for the materials table
/// (contracts §14): name, source, groups and the key properties as formatted
/// strings; less common properties land in [`MaterialRow::properties`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MaterialRow {
    /// Material name.
    pub name: String,
    /// Where the definition came from: `"built-in"`, `"user file"`,
    /// `"inline"` (or `"unknown"` when the name is not in the library and
    /// the case does not define it inline).
    pub source: String,
    /// Group names the assignment covers, comma-joined; `"all"` when the
    /// case leaves `groups` empty.
    pub groups: String,
    /// Young's modulus, formatted (e.g. `"210 GPa"`); `"orthotropic"` for
    /// orthotropic materials (details in [`MaterialRow::properties`]);
    /// `"—"` when unknown.
    pub youngs_modulus: String,
    /// Poisson's ratio, formatted (e.g. `"0.3"`); `"—"` when unknown.
    pub poisson_ratio: String,
    /// Density, formatted (e.g. `"7850 kg/m³"`); `"—"` when unknown.
    pub density: String,
    /// Yield strength, formatted (e.g. `"250 MPa"`); `"—"` when unknown.
    pub yield_strength: String,
    /// Thermal conductivity, formatted (e.g. `"167 W/(m·K)"` or
    /// `"[k1, k2, k3] W/(m·K)"`); `"—"` when unknown.
    pub conductivity: String,
    /// Additional properties (description, ultimate strength, specific
    /// heat, emissivity, orthotropic moduli).
    pub properties: Vec<KeyValueRow>,
}

/// A generic `key → value` presentation row (contracts §14), used for
/// BC/load labels, extra material properties and header details.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct KeyValueRow {
    /// Row label, e.g. `"Fixed support"`.
    pub key: String,
    /// Row value, e.g. `"mount_holes (2 faces)"`.
    pub value: String,
}

/// One highlighted result with optional pass/fail status (contracts §14).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct KeyResult {
    /// Human label, e.g. `"Max displacement"`.
    pub label: String,
    /// Value formatted with its unit, e.g. `"0.01234 mm"`.
    pub value: String,
    /// Pass/fail status, `Some` only where a verdict applies.
    pub status: Option<Verdict>,
}

/// A titled table of formatted strings (contracts §14): reactions per
/// group, natural frequencies, heat flows, y+ statistics, …
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ReportTable {
    /// Table title, e.g. `"Reaction forces and moments"`.
    pub title: String,
    /// Column headers, one per column.
    pub columns: Vec<String>,
    /// Table rows, each with exactly [`ReportTable::columns`] entries.
    pub rows: Vec<Vec<String>>,
}

/// Overall pass/fail of a check (contracts §14).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Verdict {
    /// The check passed.
    Pass,
    /// The check failed.
    Fail,
}

impl Verdict {
    /// The verdict as a lowercase string (`"pass"` / `"fail"`).
    #[must_use]
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Pass => "pass",
            Self::Fail => "fail",
        }
    }
}

impl std::fmt::Display for Verdict {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.as_str())
    }
}

/// Builds the presentation-ready report payload for a results directory and
/// its case (contracts §14), using the default material library
/// ([`MaterialLibrary::load_default`]: built-ins overlaid with the XDG user
/// file).
///
/// # Errors
/// [`ReportError::Store`] if the manifest or summary cannot be read;
/// [`ReportError::Json`] if `mesh/quality.json` exists but cannot be parsed.
pub fn build_report_data(results: &ResultsDir, case: &Case) -> Result<ReportData, ReportError> {
    build_report_data_with_config(results, case, None)
}

/// Config-aware variant of [`build_report_data`] (additive, wave 13 W13-2).
///
/// `config_dir` is the config root (the CLI's global `--config DIR`):
/// `Some(dir)` resolves material names against the built-ins overlaid with
/// `<dir>/fema/materials.toml` ([`MaterialLibrary::load_user`]); `None` keeps
/// the default XDG location ([`MaterialLibrary::load_default`]), matching
/// the pipeline's run-stage library semantics.
///
/// # Errors
/// Same as [`build_report_data`].
pub fn build_report_data_with_config(
    results: &ResultsDir,
    case: &Case,
    config_dir: Option<&Path>,
) -> Result<ReportData, ReportError> {
    let manifest = results.read_manifest()?;
    let summary = results.read_summary()?;
    let quality = read_quality(results)?;
    let group_counts = group_entity_counts(results, case);
    let library = report_library(config_dir);

    let analysis = case.case.analysis;
    let analysis_label = analysis_label(analysis);
    let (key_results, tables, verdict) = summarize(&summary, case);

    Ok(ReportData {
        title: format!("{} — {analysis_label}", case.case.name),
        case_name: case.case.name.clone(),
        analysis: analysis.as_str().to_owned(),
        analysis_label: analysis_label.to_owned(),
        generated_utc: chrono::Utc::now().to_rfc3339(),
        fema_version: manifest.fema_version.clone(),
        geometry_file: case.geometry.file.display().to_string(),
        mesh: Some(summary_mesh(&summary)),
        quality,
        materials: material_rows(case, &library),
        bcs: bc_rows(case, &group_counts),
        loads: load_rows(case),
        key_results,
        tables,
        images: Vec::new(),
        verdict,
    })
}

/// Reads `mesh/quality.json`; `None` when the file does not exist.
fn read_quality(results: &ResultsDir) -> Result<Option<MeshQualityReport>, ReportError> {
    let path = results.path("mesh/quality.json");
    if !path.exists() {
        return Ok(None);
    }
    let text = std::fs::read_to_string(&path).map_err(|source| ReportError::io(&path, source))?;
    let quality = serde_json::from_str(&text).map_err(|e| ReportError::Json {
        path: path.display().to_string(),
        message: e.to_string(),
    })?;
    Ok(Some(quality))
}

/// Resolves the case groups against the stored Tet10 mesh to count the
/// boundary triangles / volume elements of each group (used for labels like
/// `mount_holes (2 faces)`). An unstructured (CFD) mesh or a resolution
/// failure yields an empty map — labels then show the bare group name.
fn group_entity_counts(results: &ResultsDir, case: &Case) -> BTreeMap<String, (usize, usize)> {
    let mut counts = BTreeMap::new();
    let Ok(mesh) = results.read_mesh() else {
        return counts;
    };
    match resolve_groups(&mesh, &case.groups) {
        Ok(groups) => {
            for (name, group) in &groups.groups {
                counts.insert(name.clone(), (group.tris.len(), group.tets.len()));
            }
        }
        Err(err) => warn!("cannot resolve case groups for report labels: {err}"),
    }
    counts
}

/// The material library used to resolve `[[material]]` names: built-ins
/// overlaid with the user file. `Some(config_dir)` reads
/// `<config_dir>/fema/materials.toml`; `None` reads the default XDG location.
/// A broken user file degrades to the built-ins (with a warning) instead of
/// failing the whole report — and never to an empty library (that would
/// mislabel every material as unknown).
fn report_library(config_dir: Option<&Path>) -> MaterialLibrary {
    let loaded = match config_dir {
        Some(dir) => MaterialLibrary::load_user(Some(dir)),
        None => MaterialLibrary::load_default(),
    };
    match loaded {
        Ok(library) => library,
        Err(err) => {
            warn!(
                "cannot load the material library for the report ({err}); falling back to the built-in materials"
            );
            MaterialLibrary::builtin_owned()
        }
    }
}

/// Builds one [`MaterialRow`] per `[[material]]` assignment.
fn material_rows(case: &Case, library: &MaterialLibrary) -> Vec<MaterialRow> {
    case.materials
        .iter()
        .map(|assignment| material_row(assignment, library))
        .collect()
}

/// Builds the [`MaterialRow`] of one assignment: inline definitions are
/// validated through [`Material::from_record`], library names are looked up
/// (case-insensitive), and anything unresolved falls back to the raw case
/// record (mostly `"—"` cells) with a warning.
fn material_row(assignment: &MaterialAssignment, library: &MaterialLibrary) -> MaterialRow {
    let inline = assignment.properties.model.is_some();
    let resolved = if inline {
        match Material::from_record(&assignment.name, &assignment.properties) {
            Ok(material) => Some(material),
            Err(err) => {
                warn!(
                    "invalid inline material '{}' ({}); the report row shows the raw case values",
                    assignment.name, err
                );
                None
            }
        }
    } else {
        let found = library.get(&assignment.name).cloned();
        if found.is_none() {
            warn!(
                "material '{}' not found in the material library; the report row shows the raw case values",
                assignment.name
            );
        }
        found
    };
    let material = resolved.unwrap_or_else(|| Material {
        name: assignment.name.clone(),
        description: assignment.properties.description.clone(),
        density: assignment.properties.density,
        elastic: None,
        yield_strength: assignment.properties.yield_strength,
        ultimate_strength: assignment.properties.ultimate_strength,
        conductivity: assignment.properties.conductivity.clone(),
        specific_heat: assignment.properties.specific_heat,
        emissivity: assignment.properties.emissivity,
    });

    let source = if inline {
        "inline".to_owned()
    } else {
        match library.source(&assignment.name) {
            Some(MaterialSource::BuiltIn) => "built-in",
            Some(MaterialSource::User) => "user file",
            Some(MaterialSource::Inline) => "inline",
            None => "unknown",
        }
        .to_owned()
    };
    let groups = if assignment.groups.is_empty() {
        "all".to_owned()
    } else {
        assignment.groups.join(", ")
    };

    let mut properties = Vec::new();
    if let Some(description) = material.description {
        properties.push(KeyValueRow {
            key: "Description".to_owned(),
            value: description,
        });
    }
    let (youngs_modulus, poisson_ratio) = match &material.elastic {
        Some(Elastic::Isotropic {
            youngs_modulus,
            poisson_ratio,
        }) => (
            format_modulus(*youngs_modulus),
            format_number(*poisson_ratio),
        ),
        Some(Elastic::Orthotropic {
            e1,
            e2,
            e3,
            g12,
            g23,
            g13,
            nu12,
            nu23,
            nu13,
        }) => {
            for (key, value) in [
                ("E1", format_modulus(*e1)),
                ("E2", format_modulus(*e2)),
                ("E3", format_modulus(*e3)),
                ("G12", format_modulus(*g12)),
                ("G23", format_modulus(*g23)),
                ("G13", format_modulus(*g13)),
                ("nu12", format_number(*nu12)),
                ("nu23", format_number(*nu23)),
                ("nu13", format_number(*nu13)),
            ] {
                properties.push(KeyValueRow {
                    key: key.to_owned(),
                    value,
                });
            }
            ("orthotropic".to_owned(), "—".to_owned())
        }
        None => ("—".to_owned(), "—".to_owned()),
    };
    if let Some(ultimate) = material.ultimate_strength {
        properties.push(KeyValueRow {
            key: "Ultimate strength".to_owned(),
            value: format_pa(ultimate),
        });
    }
    if let Some(cp) = material.specific_heat {
        properties.push(KeyValueRow {
            key: "Specific heat".to_owned(),
            value: format_scaled(cp, 1.0, "J/(kg·K)"),
        });
    }
    if let Some(eps) = material.emissivity {
        properties.push(KeyValueRow {
            key: "Emissivity".to_owned(),
            value: format_number(eps),
        });
    }

    MaterialRow {
        name: material.name,
        source,
        groups,
        youngs_modulus,
        poisson_ratio,
        density: material
            .density
            .map(|d| format_scaled(d, 1.0, "kg/m³"))
            .unwrap_or_else(|| "—".to_owned()),
        yield_strength: material
            .yield_strength
            .map(format_pa)
            .unwrap_or_else(|| "—".to_owned()),
        conductivity: match &material.conductivity {
            Some(Conductivity::Isotropic(k)) => format_scaled(*k, 1.0, "W/(m·K)"),
            Some(Conductivity::Orthotropic(k)) => format!(
                "[{}, {}, {}] W/(m·K)",
                format_number(k[0]),
                format_number(k[1]),
                format_number(k[2])
            ),
            None => "—".to_owned(),
        },
        properties,
    }
}

/// Builds the BC label rows: `key` is the human BC type (e.g. `"Fixed
/// support"`), `value` the group (with its entity count) plus parameters.
fn bc_rows(case: &Case, counts: &BTreeMap<String, (usize, usize)>) -> Vec<KeyValueRow> {
    case.bcs
        .iter()
        .map(|bc| {
            let (key, value) = match bc {
                BcSpec::Fixed { group } => ("Fixed support", group_display(counts, group)),
                BcSpec::Pinned { group, dofs } => {
                    let list = dofs
                        .iter()
                        .map(|d| match d {
                            fema_core::case::Dof::X => "x",
                            fema_core::case::Dof::Y => "y",
                            fema_core::case::Dof::Z => "z",
                        })
                        .collect::<Vec<_>>()
                        .join(", ");
                    (
                        "Pinned support",
                        format!("{}, dofs: {list}", group_display(counts, group)),
                    )
                }
                BcSpec::Temperature { group, value } => (
                    "Temperature",
                    format!(
                        "{}, T = {}",
                        group_display(counts, group),
                        format_temperature(*value)
                    ),
                ),
                BcSpec::HeatFlux { group, flux } => (
                    "Heat flux",
                    format!(
                        "{}, q = {}",
                        group_display(counts, group),
                        format_scaled(*flux, 1.0, "W/m²")
                    ),
                ),
                BcSpec::Convection { group, h, ambient } => (
                    "Convection",
                    format!(
                        "{}, h = {} W/(m²·K), T∞ = {}",
                        group_display(counts, group),
                        format_number(*h),
                        format_temperature(*ambient)
                    ),
                ),
                BcSpec::Radiation {
                    group,
                    emissivity,
                    ambient,
                } => (
                    "Radiation",
                    format!(
                        "{}, ε = {}, T∞ = {}",
                        group_display(counts, group),
                        match emissivity {
                            Some(eps) => format_number(*eps),
                            None => "material".to_owned(),
                        },
                        format_temperature(*ambient)
                    ),
                ),
                BcSpec::VelocityInlet {
                    group, velocity, ..
                } => (
                    "Velocity inlet",
                    format!(
                        "{}, U = {} m/s",
                        optional_group(counts, group.as_deref()),
                        format_vector(*velocity)
                    ),
                ),
                BcSpec::MassFlowInlet {
                    group, mass_flow, ..
                } => (
                    "Mass flow inlet",
                    format!(
                        "{}, ṁ = {} kg/s",
                        group_display(counts, group),
                        format_number(*mass_flow)
                    ),
                ),
                BcSpec::PressureOutlet { group, pressure } => (
                    "Pressure outlet",
                    format!(
                        "{}, p = {} (gauge)",
                        optional_group(counts, group.as_deref()),
                        format_pa(*pressure)
                    ),
                ),
                BcSpec::Wall { group, temperature } => (
                    "Wall",
                    match temperature {
                        Some(t) => format!(
                            "{}, T = {}",
                            group_display(counts, group),
                            format_temperature(*t)
                        ),
                        None => group_display(counts, group),
                    },
                ),
                BcSpec::Slip { group } => ("Slip wall", group_display(counts, group)),
                BcSpec::Symmetry { group } => ("Symmetry", group_display(counts, group)),
                BcSpec::FarField {
                    group,
                    velocity,
                    pressure,
                    temperature,
                } => (
                    "Far field",
                    format!(
                        "{}, U = {} m/s, p = {}, T = {}",
                        optional_group(counts, group.as_deref()),
                        format_vector(*velocity),
                        format_pa(*pressure),
                        format_temperature(*temperature)
                    ),
                ),
            };
            KeyValueRow {
                key: key.to_owned(),
                value,
            }
        })
        .collect()
}

/// Builds the load label rows: `key` is the human load type (e.g.
/// `"Force"`), `value` the group plus the load vector/parameters. Load rows
/// use the bare group name (the task's report examples show entity counts
/// only on BC labels).
fn load_rows(case: &Case) -> Vec<KeyValueRow> {
    case.loads
        .iter()
        .map(|load| {
            let (key, value) = match load {
                LoadSpec::Force { group, vector } => {
                    ("Force", format!("{}: {} N", group, format_vector(*vector)))
                }
                LoadSpec::Pressure { group, value } => (
                    "Pressure",
                    format!("{group}: {}", format_scaled(*value, 1.0, "Pa")),
                ),
                LoadSpec::Gravity { vector } => {
                    ("Gravity", format!("{} m/s²", format_vector(*vector)))
                }
                LoadSpec::Remote {
                    group,
                    point,
                    force,
                    moment,
                    coupling,
                } => (
                    "Remote force",
                    format!(
                        "{group} @ {} m: F = {} N, M = {} N·m ({})",
                        format_vector(*point),
                        format_vector(*force),
                        format_vector(*moment),
                        match coupling {
                            fema_core::case::Coupling::Distributing => "distributing",
                            fema_core::case::Coupling::Rigid => "rigid",
                        }
                    ),
                ),
                LoadSpec::VolumeHeat {
                    group,
                    power_density,
                } => (
                    "Volume heat",
                    format!("{group}: {}", format_scaled(*power_density, 1.0, "W/m³")),
                ),
                LoadSpec::SurfaceHeat { group, power } => (
                    "Surface heat",
                    format!("{group}: {}", format_scaled(*power, 1.0, "W")),
                ),
            };
            KeyValueRow {
                key: key.to_owned(),
                value,
            }
        })
        .collect()
}

/// Group name with its entity count, e.g. `"mount_holes (2 faces)"` or
/// `"body (12 volumes)"` when the group holds no boundary triangles.
fn group_display(counts: &BTreeMap<String, (usize, usize)>, name: &str) -> String {
    match counts.get(name) {
        Some((tris, _)) if *tris > 0 => format!("{name} ({tris} faces)"),
        Some((_, tets)) if *tets > 0 => format!("{name} ({tets} volumes)"),
        _ => name.to_owned(),
    }
}

/// Group display for BCs whose group is optional (external-flow patches);
/// a missing group renders as `"external boundary"`.
fn optional_group(counts: &BTreeMap<String, (usize, usize)>, group: Option<&str>) -> String {
    match group {
        Some(name) => group_display(counts, name),
        None => "external boundary".to_owned(),
    }
}

/// Derives key results, tables and the verdict from the summary (never
/// recomputing physics; see the module documentation for the verdict rules).
fn summarize(
    summary: &Summary,
    case: &Case,
) -> (Vec<KeyResult>, Vec<ReportTable>, Option<Verdict>) {
    match summary {
        Summary::StructuralStatic(s) => static_section(s, case),
        Summary::StructuralModal(s) => modal_section(s),
        Summary::Thermal(s) => thermal_section(s),
        Summary::Cfd(s) => cfd_section(s),
    }
}

/// Static key results (max displacement, max von Mises, min / required
/// safety factor), the reaction / remote-point tables and the verdict.
fn static_section(
    s: &StaticSummary,
    case: &Case,
) -> (Vec<KeyResult>, Vec<ReportTable>, Option<Verdict>) {
    let mut key_results = vec![
        KeyResult {
            label: "Max displacement".to_owned(),
            value: format_length(s.max_displacement.value),
            status: None,
        },
        KeyResult {
            label: "Max von Mises stress".to_owned(),
            value: format_pa(s.max_von_mises.value),
            status: None,
        },
    ];

    // The required threshold: the summary's value when the packaging task
    // set it, otherwise `[output] min_safety_factor` from the case.
    let required = if s.required_safety_factor > 0.0 {
        s.required_safety_factor
    } else {
        case.output.min_safety_factor
    };
    let verdict = s.pass.map(verdict_of).or_else(|| {
        s.min_safety_factor
            .as_ref()
            .map(|sf| verdict_of(sf.value >= required))
    });
    if let Some(sf) = &s.min_safety_factor {
        key_results.push(KeyResult {
            label: "Min safety factor".to_owned(),
            value: format_number(sf.value),
            status: verdict,
        });
        key_results.push(KeyResult {
            label: "Required safety factor".to_owned(),
            value: format_number(required),
            status: None,
        });
    }

    let mut tables = Vec::new();
    if !s.reactions.is_empty() {
        tables.push(ReportTable {
            title: "Reaction forces and moments".to_owned(),
            columns: vec![
                "group".to_owned(),
                "Fx [N]".to_owned(),
                "Fy [N]".to_owned(),
                "Fz [N]".to_owned(),
                "Mx [N·m]".to_owned(),
                "My [N·m]".to_owned(),
                "Mz [N·m]".to_owned(),
            ],
            rows: s
                .reactions
                .iter()
                .map(|r| {
                    vec![
                        r.group.clone(),
                        format_number(r.force[0]),
                        format_number(r.force[1]),
                        format_number(r.force[2]),
                        format_number(r.moment[0]),
                        format_number(r.moment[1]),
                        format_number(r.moment[2]),
                    ]
                })
                .collect(),
        });
    }
    if !s.remote_points.is_empty() {
        tables.push(ReportTable {
            title: "Remote points".to_owned(),
            columns: vec![
                "load".to_owned(),
                "point [m]".to_owned(),
                "displacement [m]".to_owned(),
                "rotation [rad]".to_owned(),
            ],
            rows: s
                .remote_points
                .iter()
                .map(|r| {
                    vec![
                        (r.load_index + 1).to_string(),
                        format_vector(r.point),
                        format_vector(r.displacement),
                        format_vector(r.rotation),
                    ]
                })
                .collect(),
        });
    }
    (key_results, tables, verdict)
}

/// Modal key result (first natural frequency) and the frequencies /
/// participation table.
fn modal_section(
    s: &fema_post::ModalSummary,
) -> (Vec<KeyResult>, Vec<ReportTable>, Option<Verdict>) {
    let mut key_results = Vec::new();
    if let Some(first) = s.modes.first() {
        key_results.push(KeyResult {
            label: "First natural frequency".to_owned(),
            value: format_scaled(first.frequency_hz, 1.0, "Hz"),
            status: None,
        });
    }
    let mut tables = Vec::new();
    if !s.modes.is_empty() {
        tables.push(ReportTable {
            title: "Natural frequencies".to_owned(),
            columns: vec![
                "n".to_owned(),
                "f [Hz]".to_owned(),
                "rigid".to_owned(),
                "cum. eff. mass % (x / y / z)".to_owned(),
            ],
            rows: s
                .modes
                .iter()
                .map(|mode| {
                    let p = &mode.participation.cumulative;
                    vec![
                        mode.index.to_string(),
                        format_number(mode.frequency_hz),
                        if mode.rigid {
                            "yes".to_owned()
                        } else {
                            String::new()
                        },
                        format!("{} / {} / {}", percent(p[0]), percent(p[1]), percent(p[2])),
                    ]
                })
                .collect(),
        });
    }
    (key_results, tables, None)
}

/// Thermal key results (max / min temperature, net boundary energy balance),
/// the heat-flow table and—when probe histories are present (transient
/// runs)—the probe table.
///
/// The probe table has one row per [`fema_post::ProbeHistory`] showing its
/// final sample (last time and temperature), matching the terminal summary's
/// final-value probes while keeping the report compact for long runs.
fn thermal_section(
    s: &fema_post::ThermalSummary,
) -> (Vec<KeyResult>, Vec<ReportTable>, Option<Verdict>) {
    let mut key_results = vec![
        KeyResult {
            label: "Max temperature".to_owned(),
            value: format_temperature(s.max_temperature.value),
            status: None,
        },
        KeyResult {
            label: "Min temperature".to_owned(),
            value: format_temperature(s.min_temperature.value),
            status: None,
        },
    ];
    if let Some(balance) = s.energy_balance_w {
        key_results.push(KeyResult {
            label: "Energy balance".to_owned(),
            value: format_scaled(balance, 1.0, "W"),
            status: None,
        });
    }
    let mut tables = Vec::new();
    if !s.heat_flows.is_empty() {
        tables.push(ReportTable {
            title: "Boundary heat flows (+ = leaving the body)".to_owned(),
            columns: vec!["group".to_owned(), "type".to_owned(), "Q [W]".to_owned()],
            rows: s
                .heat_flows
                .iter()
                .map(|f| {
                    vec![
                        f.group.clone(),
                        f.bc_type.clone(),
                        format_scaled(f.watts, 1.0, "W"),
                    ]
                })
                .collect(),
        });
    }
    if !s.probes.is_empty() {
        tables.push(ReportTable {
            title: "Probe temperatures".to_owned(),
            columns: vec![
                "probe".to_owned(),
                "point [m]".to_owned(),
                "time [s]".to_owned(),
                "temperature [K]".to_owned(),
            ],
            rows: s
                .probes
                .iter()
                .map(|probe| {
                    let (time, temperature) = match (probe.times.last(), probe.values.last()) {
                        (Some(&time), Some(&value)) => {
                            (format_number(time), format_temperature(value))
                        }
                        _ => ("—".to_owned(), "—".to_owned()),
                    };
                    vec![
                        probe.name.clone(),
                        format_vector(probe.point),
                        time,
                        temperature,
                    ]
                })
                .collect(),
        });
    }
    (key_results, tables, None)
}

/// CFD key results (drag / lift coefficient, total force, pressure drop,
/// convergence status, iteration count) and the y+, aerodynamic-force and
/// residual-summary tables.
///
/// The residual-summary table lists the last iteration's residual per
/// monitored field from [`fema_post::CfdSummary::residual_history`]; when
/// the history is empty no table is emitted.
fn cfd_section(s: &fema_post::CfdSummary) -> (Vec<KeyResult>, Vec<ReportTable>, Option<Verdict>) {
    let mut key_results = Vec::new();
    if let Some(cd) = s.drag_coefficient {
        key_results.push(KeyResult {
            label: "Drag coefficient".to_owned(),
            value: format_number(cd),
            status: None,
        });
    }
    if let Some(cl) = s.lift_coefficient {
        key_results.push(KeyResult {
            label: "Lift coefficient".to_owned(),
            value: format_number(cl),
            status: None,
        });
    }
    if let Some(force) = &s.force {
        key_results.push(KeyResult {
            label: "Total force".to_owned(),
            value: format!("{} N", format_vector(force.total)),
            status: None,
        });
    }
    if let Some(dp) = s.pressure_drop {
        key_results.push(KeyResult {
            label: "Pressure drop".to_owned(),
            value: format_pa(dp),
            status: None,
        });
    }
    key_results.push(KeyResult {
        label: "Converged".to_owned(),
        value: if s.converged { "yes" } else { "no" }.to_owned(),
        status: None,
    });
    key_results.push(KeyResult {
        label: "Iterations".to_owned(),
        value: s.iterations.to_string(),
        status: None,
    });

    let mut tables = Vec::new();
    if !s.y_plus.is_empty() {
        tables.push(ReportTable {
            title: "Wall y+ statistics".to_owned(),
            columns: vec![
                "patch".to_owned(),
                "min".to_owned(),
                "max".to_owned(),
                "average".to_owned(),
            ],
            rows: s
                .y_plus
                .iter()
                .map(|y| {
                    vec![
                        y.patch.clone(),
                        format_number(y.min),
                        format_number(y.max),
                        format_number(y.average),
                    ]
                })
                .collect(),
        });
    }
    if let Some(force) = &s.force {
        let row = |name: &str, v: Vec3| {
            vec![
                name.to_owned(),
                format_number(v[0]),
                format_number(v[1]),
                format_number(v[2]),
            ]
        };
        tables.push(ReportTable {
            title: "Aerodynamic force".to_owned(),
            columns: vec![
                "component".to_owned(),
                "Fx [N]".to_owned(),
                "Fy [N]".to_owned(),
                "Fz [N]".to_owned(),
            ],
            rows: vec![
                row("total", force.total),
                row("pressure", force.pressure),
                row("viscous", force.viscous),
                row("moment [N·m]", force.moment),
            ],
        });
    }
    if let Some((_, residuals)) = s.residual_history.last()
        && !residuals.is_empty()
    {
        tables.push(ReportTable {
            title: "Residual summary".to_owned(),
            columns: vec!["field".to_owned(), "last residual".to_owned()],
            rows: residuals
                .iter()
                .map(|(field, value)| vec![field.clone(), format_number(*value)])
                .collect(),
        });
    }
    (key_results, tables, None)
}

/// Maps a boolean check outcome to a [`Verdict`].
fn verdict_of(pass: bool) -> Verdict {
    if pass { Verdict::Pass } else { Verdict::Fail }
}

/// Mesh statistics carried by any summary variant.
fn summary_mesh(summary: &Summary) -> MeshStats {
    match summary {
        Summary::StructuralStatic(s) => s.mesh.clone(),
        Summary::StructuralModal(s) => s.mesh.clone(),
        Summary::Thermal(s) => s.mesh.clone(),
        Summary::Cfd(s) => s.mesh.clone(),
    }
}

/// Human-readable analysis label (title case, no dots).
fn analysis_label(kind: AnalysisKind) -> &'static str {
    match kind {
        AnalysisKind::StructuralStatic => "Structural static",
        AnalysisKind::StructuralModal => "Structural modal",
        AnalysisKind::ThermalSteady => "Thermal steady state",
        AnalysisKind::ThermalTransient => "Thermal transient",
        AnalysisKind::CfdIncompressibleSteady => "CFD incompressible steady",
        AnalysisKind::CfdIncompressibleTransient => "CFD incompressible transient",
        AnalysisKind::CfdCompressibleSteady => "CFD compressible steady",
        AnalysisKind::CfdCompressibleTransient => "CFD compressible transient",
    }
}

// ---------------------------------------------------------------------------
// Formatting helpers
// ---------------------------------------------------------------------------

/// Significant digits used by all numeric formatting. The task's acceptance
/// example (`1.234e-5 m → "0.01234 mm"`) needs four.
const SIG_DIGITS: f64 = 4.0;

/// Formats `v / factor` in `unit` with up to [`SIG_DIGITS`] significant
/// digits, trailing zeros trimmed; `"—"` for non-finite values.
fn format_scaled(v: f64, factor: f64, unit: &str) -> String {
    if !v.is_finite() {
        return "—".to_owned();
    }
    let x = v / factor;
    if x == 0.0 {
        return format!("0 {unit}");
    }
    let exp = x.abs().log10().floor();
    let decimals = (SIG_DIGITS - 1.0 - exp).clamp(0.0, 15.0) as usize;
    let text = trim_zeros(&format!("{x:.decimals$}"));
    format!("{} {unit}", typographic_minus(text))
}

/// Picks the largest prefix unit whose factor fits below `|v|` and formats
/// through [`format_scaled`] — e.g. `210e9 Pa → "210 GPa"`.
fn format_ladder(v: f64, units: &[(f64, &str)]) -> String {
    if !v.is_finite() {
        return "—".to_owned();
    }
    let magnitude = v.abs();
    let (factor, unit) = units
        .iter()
        .rev()
        .find(|&&(f, _)| magnitude >= f)
        .copied()
        .unwrap_or(units[0]);
    format_scaled(v, factor, unit)
}

/// Length in mm / m / km (mm is the smallest unit — small displacements are
/// reported in mm, per the report conventions): `1.234e-5 m → "0.01234 mm"`.
fn format_length(m: f64) -> String {
    format_ladder(m, &[(1e-3, "mm"), (1.0, "m"), (1e3, "km")])
}

/// Pressure or stress in Pa / kPa / MPa / GPa: `80e6 → "80 MPa"`.
fn format_pa(pa: f64) -> String {
    format_ladder(pa, &[(1.0, "Pa"), (1e3, "kPa"), (1e6, "MPa"), (1e9, "GPa")])
}

/// Elastic modulus in Pa / kPa / MPa / GPa: `210e9 → "210 GPa"`.
fn format_modulus(pa: f64) -> String {
    format_pa(pa)
}

/// Temperature in kelvin: `293.15 → "293.2 K"`.
fn format_temperature(k: f64) -> String {
    format_scaled(k, 1.0, "K")
}

/// A bare number with up to [`SIG_DIGITS`] significant digits (no unit);
/// scientific notation below 1e-4 and above 1e7, e.g. `1.234e-5 →
/// "1.234e-5"`.
fn format_number(v: f64) -> String {
    if !v.is_finite() {
        return "—".to_owned();
    }
    if v == 0.0 {
        return "0".to_owned();
    }
    let magnitude = v.abs();
    if !(1e-4..1e7).contains(&magnitude) {
        return typographic_minus(trim_zeros(&format!("{v:.3e}")));
    }
    let exp = magnitude.log10().floor();
    let decimals = (SIG_DIGITS - 1.0 - exp).clamp(0.0, 7.0) as usize;
    typographic_minus(trim_zeros(&format!("{v:.decimals$}")))
}

/// A fraction as a percentage: `0.987 → "98.7"`.
fn percent(fraction: f64) -> String {
    format_number(fraction * 100.0)
}

/// Formats a vector as `(x, y, z)` with typographic minus signs. Units are
/// appended by the callers (e.g. `format!("{} N", format_vector(v))`).
fn format_vector(v: Vec3) -> String {
    format!(
        "({}, {}, {})",
        format_number(v[0]),
        format_number(v[1]),
        format_number(v[2])
    )
}

/// Replaces ASCII `-` with the typographic minus `−` for display strings.
fn typographic_minus(s: String) -> String {
    s.replace('-', "\u{2212}")
}

/// Removes trailing zeros and a trailing decimal point (`"210.0" → "210"`,
/// `"2.000e7" → "2e7"`).
fn trim_zeros(s: &str) -> String {
    if let Some((mantissa, exponent)) = s.split_once('e') {
        format!("{}e{exponent}", trim_mantissa(mantissa))
    } else {
        trim_mantissa(s)
    }
}

/// Trims trailing zeros / decimal point from a plain decimal mantissa.
fn trim_mantissa(s: &str) -> String {
    if s.contains('.') {
        s.trim_end_matches('0').trim_end_matches('.').to_owned()
    } else {
        s.to_owned()
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use fema_core::mesh::Mesh;
    use fema_post::results::{ResultMesh, ResultSet};
    use fema_post::store::ResultsDir;
    use fema_post::summary::{
        Extremum, GroupReaction, MeshStats, ModeInfo, ModeParticipation, SolveStats,
    };
    use fema_testkit::box_mesh::{BoxMeshSpec, box_mesh, face};

    use super::*;

    /// Parses a case TOML string (panics on a bad fixture — fixtures are
    /// in-repo constants, not user data).
    fn parse_case(toml_text: &str) -> Case {
        Case::from_toml_str(toml_text).expect("valid fixture case")
    }

    const STATIC_CASE: &str = r#"
[case]
name = "bracket"
analysis = "structural.static"

[geometry]
file = "bracket.step"

[groups]
mount_holes = { faces = [1] }
top_face = { faces = [6] }

[[material]]
name = "steel"
model = "isotropic"
density = 7850.0
youngs_modulus = 210.0e9
poisson_ratio = 0.3
yield_strength = 250.0e6

[[bc]]
type = "fixed"
group = "mount_holes"

[[load]]
type = "force"
group = "top_face"
vector = [0.0, 0.0, -500.0]

[output]
min_safety_factor = 1.5
"#;

    const MODAL_CASE: &str = r#"
[case]
name = "beam"
analysis = "structural.modal"

[geometry]
file = "beam.step"
"#;

    /// A static summary with a high safety factor (pass).
    fn passing_summary() -> fema_post::StaticSummary {
        fema_post::StaticSummary {
            max_displacement: Extremum {
                value: 1.234e-5,
                location: [0.5, 0.5, 1.0],
                entity: 7,
            },
            max_von_mises: Extremum {
                value: 80.0e6,
                location: [0.0, 0.0, 1.0],
                entity: 2,
            },
            max_von_mises_gauss: 90.0e6,
            min_safety_factor: Some(Extremum {
                value: 3.125,
                location: [0.0, 0.0, 1.0],
                entity: 2,
            }),
            required_safety_factor: 1.5,
            pass: Some(true),
            reactions: vec![GroupReaction {
                group: "mount_holes".to_owned(),
                force: [0.0, 0.0, 500.0],
                moment: [0.0; 3],
                about: [0.5, 0.5, 0.0],
            }],
            remote_points: Vec::new(),
            total_mass: Some(1.2),
            mesh: MeshStats {
                n_nodes: 100,
                n_elements: 300,
                min_quality: Some(0.4),
                avg_quality: Some(0.8),
            },
            solve: SolveStats::default(),
        }
    }

    /// Writes a results directory with a unit-box Tet10 mesh, `summary` and
    /// a hand-written quality report.
    fn fixture(dir: &std::path::Path, summary: Summary) -> ResultsDir {
        let results = ResultsDir::create(dir).expect("create results dir");
        let mesh: Mesh = box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 1.0, 1.0],
            divisions: [1, 1, 1],
        });
        results.write_mesh(&mesh).expect("write mesh");
        let rs = ResultSet {
            analysis: fema_core::case::AnalysisKind::StructuralStatic,
            mesh: ResultMesh::Tet10(Arc::new(mesh)),
            steps: Vec::new(),
            summary,
        };
        results
            .write_result_set(&rs, "bracket")
            .expect("write result set");
        let quality = MeshQualityReport {
            n_nodes: 100,
            n_tets: 300,
            n_boundary_tris: 12,
            min_quality: 0.4,
            avg_quality: 0.8,
            min_jacobian_ratio: 0.9,
            histogram: [0; 10],
            n_poor: 0,
            n_inverted: 0,
            worst_elements: Vec::new(),
            warnings: Vec::new(),
        };
        std::fs::write(
            results.path("mesh/quality.json"),
            serde_json::to_string(&quality).expect("serialize quality"),
        )
        .expect("write quality.json");
        results
    }

    fn key_result<'a>(data: &'a ReportData, label: &str) -> &'a KeyResult {
        data.key_results
            .iter()
            .find(|k| k.label == label)
            .unwrap_or_else(|| panic!("key result '{label}' missing"))
    }

    fn table<'a>(data: &'a ReportData, title: &str) -> &'a ReportTable {
        data.tables
            .iter()
            .find(|t| t.title == title)
            .unwrap_or_else(|| panic!("table '{title}' missing"))
    }

    #[test]
    fn static_pass_report_is_complete() {
        let case = parse_case(STATIC_CASE);
        let dir = tempfile::tempdir().expect("tempdir");
        let results = fixture(dir.path(), Summary::StructuralStatic(passing_summary()));

        let data = build_report_data(&results, &case).expect("build report data");

        // Header.
        assert_eq!(data.case_name, "bracket");
        assert_eq!(data.analysis, "structural.static");
        assert_eq!(data.analysis_label, "Structural static");
        assert_eq!(data.title, "bracket — Structural static");
        assert_eq!(data.geometry_file, "bracket.step");
        assert_eq!(data.fema_version, env!("CARGO_PKG_VERSION"));
        assert_eq!(
            data.mesh,
            Some(MeshStats {
                n_nodes: 100,
                n_elements: 300,
                min_quality: Some(0.4),
                avg_quality: Some(0.8),
            })
        );
        let quality = data.quality.as_ref().expect("quality section");
        assert_eq!(quality.n_tets, 300);
        assert_eq!(quality.n_poor, 0);

        // Materials.
        assert_eq!(data.materials.len(), 1);
        let steel = &data.materials[0];
        assert_eq!(steel.name, "steel");
        assert_eq!(steel.source, "inline");
        assert_eq!(steel.groups, "all");
        assert_eq!(steel.youngs_modulus, "210 GPa");
        assert_eq!(steel.poisson_ratio, "0.3");
        assert_eq!(steel.density, "7850 kg/m³");
        assert_eq!(steel.yield_strength, "250 MPa");

        // BC / load labels with group entity counts (each box face is
        // exactly 2 Tri6 boundary triangles at 1 division per axis).
        assert_eq!(data.bcs.len(), 1);
        assert_eq!(data.bcs[0].key, "Fixed support");
        assert_eq!(data.bcs[0].value, "mount_holes (2 faces)");
        assert_eq!(data.loads.len(), 1);
        assert_eq!(data.loads[0].key, "Force");
        assert_eq!(data.loads[0].value, "top_face: (0, 0, \u{2212}500) N");

        // Key results and verdict.
        assert_eq!(key_result(&data, "Max displacement").value, "0.01234 mm");
        assert_eq!(key_result(&data, "Max von Mises stress").value, "80 MPa");
        let sf = key_result(&data, "Min safety factor");
        assert_eq!(sf.value, "3.125");
        assert_eq!(sf.status, Some(Verdict::Pass));
        assert_eq!(key_result(&data, "Required safety factor").value, "1.5");
        assert_eq!(data.verdict, Some(Verdict::Pass));

        // Reactions table.
        let reactions = table(&data, "Reaction forces and moments");
        assert_eq!(reactions.columns.len(), 7);
        assert_eq!(reactions.rows.len(), 1);
        assert_eq!(reactions.rows[0][0], "mount_holes");
        assert_eq!(reactions.rows[0][3], "500");
        assert!(data.images.is_empty(), "images come from the pipeline");
    }

    #[test]
    fn static_low_safety_factor_fails() {
        let case = parse_case(STATIC_CASE);
        let mut summary = passing_summary();
        summary.min_safety_factor = Some(Extremum {
            value: 1.2,
            location: [0.0, 0.0, 1.0],
            entity: 2,
        });
        summary.pass = Some(false);
        let dir = tempfile::tempdir().expect("tempdir");
        let results = fixture(dir.path(), Summary::StructuralStatic(summary));

        let data = build_report_data(&results, &case).expect("build report data");
        assert_eq!(data.verdict, Some(Verdict::Fail));
        assert_eq!(
            key_result(&data, "Min safety factor").status,
            Some(Verdict::Fail)
        );
    }

    #[test]
    fn static_no_yield_gives_no_verdict() {
        let case = parse_case(STATIC_CASE);
        let mut summary = passing_summary();
        summary.min_safety_factor = None;
        summary.pass = None;
        let dir = tempfile::tempdir().expect("tempdir");
        let results = fixture(dir.path(), Summary::StructuralStatic(summary));

        let data = build_report_data(&results, &case).expect("build report data");
        assert_eq!(data.verdict, None);
        assert!(
            !data
                .key_results
                .iter()
                .any(|k| k.label == "Min safety factor"),
            "no safety-factor key result without a known yield strength"
        );
    }

    #[test]
    fn static_derives_verdict_from_case_threshold_when_summary_lacks_pass() {
        let case = parse_case(STATIC_CASE);
        let mut summary = passing_summary();
        summary.pass = None;
        summary.required_safety_factor = 0.0; // hand-written summary default
        let dir = tempfile::tempdir().expect("tempdir");
        let results = fixture(dir.path(), Summary::StructuralStatic(summary));

        let data = build_report_data(&results, &case).expect("build report data");
        // 3.125 >= 1.5 ([output] min_safety_factor) → pass, derived
        // additively without recomputing any physics.
        assert_eq!(data.verdict, Some(Verdict::Pass));
        assert_eq!(key_result(&data, "Required safety factor").value, "1.5");
    }

    #[test]
    fn modal_report_has_frequency_table_and_no_verdict() {
        let case = parse_case(MODAL_CASE);
        let summary = fema_post::ModalSummary {
            modes: vec![
                ModeInfo {
                    index: 1,
                    frequency_hz: 0.001,
                    rigid: true,
                    participation: ModeParticipation::default(),
                },
                ModeInfo {
                    index: 2,
                    frequency_hz: 417.8,
                    rigid: false,
                    participation: ModeParticipation {
                        factor: [0.0; 3],
                        effective_mass: [0.5, 0.0, 0.0],
                        fraction: [0.5, 0.0, 0.0],
                        cumulative: [0.5, 0.0, 0.0],
                    },
                },
            ],
            total_mass: 2.0,
            mesh: MeshStats::default(),
            solve: SolveStats::default(),
        };
        let dir = tempfile::tempdir().expect("tempdir");
        let results = fixture(dir.path(), Summary::StructuralModal(summary));

        let data = build_report_data(&results, &case).expect("build report data");
        assert_eq!(data.analysis_label, "Structural modal");
        assert_eq!(data.verdict, None);
        assert_eq!(
            key_result(&data, "First natural frequency").value,
            "0.001 Hz"
        );
        let modes = table(&data, "Natural frequencies");
        assert_eq!(modes.rows.len(), 2);
        assert_eq!(modes.rows[1][1], "417.8");
        assert_eq!(modes.rows[0][2], "yes");
        assert_eq!(modes.rows[0][3], "0 / 0 / 0");
        assert_eq!(modes.rows[1][3], "50 / 0 / 0");
    }

    #[test]
    fn thermal_report_lists_temperature_and_heat_flows() {
        let case = parse_case(
            r#"
[case]
name = "heatsink"
analysis = "thermal.steady"

[geometry]
file = "heatsink.step"
"#,
        );
        let summary = fema_post::ThermalSummary {
            transient: false,
            max_temperature: Extremum {
                value: 353.2,
                location: [0.0; 3],
                entity: 0,
            },
            min_temperature: Extremum {
                value: 293.0,
                location: [1.0, 0.0, 0.0],
                entity: 1,
            },
            heat_flows: vec![fema_post::GroupHeatFlow {
                group: "fins".to_owned(),
                bc_type: "convection".to_owned(),
                watts: -12.5,
            }],
            energy_balance_w: Some(-12.5),
            probes: Vec::new(),
            newton_iterations: None,
            mesh: MeshStats::default(),
            solve: SolveStats::default(),
        };
        let dir = tempfile::tempdir().expect("tempdir");
        let results = fixture(dir.path(), Summary::Thermal(summary));

        let data = build_report_data(&results, &case).expect("build report data");
        assert_eq!(data.verdict, None);
        assert_eq!(key_result(&data, "Max temperature").value, "353.2 K");
        assert_eq!(key_result(&data, "Min temperature").value, "293 K");
        assert_eq!(key_result(&data, "Energy balance").value, "\u{2212}12.5 W");
        let flows = table(&data, "Boundary heat flows (+ = leaving the body)");
        assert_eq!(flows.rows[0][0], "fins");
        assert_eq!(flows.rows[0][2], "\u{2212}12.5 W");
    }

    #[test]
    fn thermal_transient_report_lists_probe_final_values() {
        let case = parse_case(
            r#"
[case]
name = "cooling-block"
analysis = "thermal.transient"

[geometry]
file = "block.step"
"#,
        );
        let summary = fema_post::ThermalSummary {
            transient: true,
            max_temperature: Extremum {
                value: 400.0,
                location: [0.0; 3],
                entity: 0,
            },
            min_temperature: Extremum {
                value: 320.0,
                location: [1.0, 1.0, 1.0],
                entity: 7,
            },
            heat_flows: vec![fema_post::GroupHeatFlow {
                group: "walls".to_owned(),
                bc_type: "convection".to_owned(),
                watts: 25.0,
            }],
            energy_balance_w: Some(25.0),
            probes: vec![
                fema_post::ProbeHistory {
                    name: "center".to_owned(),
                    point: [0.5, 0.5, 0.5],
                    times: vec![0.0, 10.0],
                    values: vec![400.0, 330.0],
                },
                fema_post::ProbeHistory {
                    name: "empty".to_owned(),
                    point: [0.0, 0.0, 0.0],
                    times: Vec::new(),
                    values: Vec::new(),
                },
            ],
            newton_iterations: None,
            mesh: MeshStats::default(),
            solve: SolveStats::default(),
        };
        let dir = tempfile::tempdir().expect("tempdir");
        let results = fixture(dir.path(), Summary::Thermal(summary));

        let data = build_report_data(&results, &case).expect("build report data");
        assert_eq!(data.analysis_label, "Thermal transient");
        assert_eq!(key_result(&data, "Max temperature").value, "400 K");
        assert_eq!(key_result(&data, "Min temperature").value, "320 K");

        let flows = table(&data, "Boundary heat flows (+ = leaving the body)");
        assert_eq!(flows.rows.len(), 1);
        assert_eq!(flows.rows[0][0], "walls");
        assert_eq!(flows.rows[0][2], "25 W");

        let probes = table(&data, "Probe temperatures");
        assert_eq!(
            probes.columns,
            vec!["probe", "point [m]", "time [s]", "temperature [K]"]
        );
        assert_eq!(probes.rows.len(), 2);
        assert_eq!(
            probes.rows[0],
            vec!["center", "(0.5, 0.5, 0.5)", "10", "330 K"]
        );
        assert_eq!(probes.rows[1], vec!["empty", "(0, 0, 0)", "—", "—"]);
    }

    #[test]
    fn cfd_report_lists_coefficients_pressure_drop_yplus_and_force() {
        let case = parse_case(
            r#"
[case]
name = "sphere"
analysis = "cfd.incompressible.steady"

[geometry]
file = "sphere.step"
"#,
        );
        let summary = fema_post::CfdSummary {
            solver: "simpleFoam".to_owned(),
            iterations: 500,
            converged: true,
            force: Some(fema_post::ForceResult {
                total: [1.5, 0.0, 0.2],
                pressure: [1.2, 0.0, 0.2],
                viscous: [0.3, 0.0, 0.0],
                moment: [0.0; 3],
                about: [0.5, 0.5, 0.5],
            }),
            drag_coefficient: Some(0.47),
            lift_coefficient: Some(0.06),
            pressure_drop: Some(-120.0e3),
            y_plus: vec![fema_post::YPlusStats {
                patch: "walls".to_owned(),
                min: 0.5,
                max: 30.0,
                average: 5.2,
            }],
            residual_history: vec![
                (1, vec![("Ux".to_owned(), 1.0e-1), ("p".to_owned(), 1.0e-2)]),
                (
                    500,
                    vec![("Ux".to_owned(), 1.0e-6), ("p".to_owned(), 2.5e-5)],
                ),
            ],
            force_history: Vec::new(),
            check_mesh: None,
            mesh: MeshStats::default(),
        };
        let dir = tempfile::tempdir().expect("tempdir");
        let results = fixture(dir.path(), Summary::Cfd(summary));

        let data = build_report_data(&results, &case).expect("build report data");
        assert_eq!(data.verdict, None);
        assert_eq!(key_result(&data, "Drag coefficient").value, "0.47");
        assert_eq!(key_result(&data, "Lift coefficient").value, "0.06");
        assert_eq!(key_result(&data, "Total force").value, "(1.5, 0, 0.2) N");
        assert_eq!(key_result(&data, "Pressure drop").value, "\u{2212}120 kPa");
        assert_eq!(key_result(&data, "Converged").value, "yes");
        assert_eq!(key_result(&data, "Iterations").value, "500");
        let yplus = table(&data, "Wall y+ statistics");
        assert_eq!(yplus.rows[0][0], "walls");
        assert_eq!(yplus.rows[0][3], "5.2");
        let force = table(&data, "Aerodynamic force");
        assert_eq!(force.rows[0][0], "total");
        assert_eq!(force.rows[0][1], "1.5");
        assert_eq!(force.rows[2][0], "viscous");
        let residuals = table(&data, "Residual summary");
        assert_eq!(residuals.columns, vec!["field", "last residual"]);
        assert_eq!(residuals.rows.len(), 2, "last iteration only");
        assert_eq!(residuals.rows[0], vec!["Ux", "1e\u{2212}6"]);
        assert_eq!(residuals.rows[1], vec!["p", "2.5e\u{2212}5"]);
    }

    #[test]
    fn report_data_round_trips_through_serde() {
        let case = parse_case(STATIC_CASE);
        let dir = tempfile::tempdir().expect("tempdir");
        let results = fixture(dir.path(), Summary::StructuralStatic(passing_summary()));
        let data = build_report_data(&results, &case).expect("build report data");

        let json = serde_json::to_string(&data).expect("serialize");
        let back: ReportData = serde_json::from_str(&json).expect("deserialize");
        assert_eq!(back, data, "serde round-trip must be lossless");
    }

    #[test]
    fn config_dir_supplies_user_materials_to_report_rows() {
        let case = parse_case(
            r#"
[case]
name = "x"
analysis = "structural.static"

[geometry]
file = "x.step"

[[material]]
name = "custom-alloy"
groups = ["body"]
"#,
        );
        let dir = tempfile::tempdir().expect("tempdir");
        let results = fixture(dir.path(), Summary::StructuralStatic(passing_summary()));

        // Without the config dir (empty config root: built-ins only) the
        // library name is unknown and falls back to the raw case values.
        let empty_config = tempfile::tempdir().expect("tempdir");
        let data = build_report_data_with_config(&results, &case, Some(empty_config.path()))
            .expect("build report data");
        assert_eq!(data.materials[0].name, "custom-alloy");
        assert_eq!(data.materials[0].source, "unknown");
        assert_eq!(data.materials[0].youngs_modulus, "—");

        // With <config>/fema/materials.toml defining the material, the row
        // carries the user material's source and properties.
        let config = tempfile::tempdir().expect("tempdir");
        let fema_dir = config.path().join("fema");
        std::fs::create_dir_all(&fema_dir).expect("create fema config dir");
        std::fs::write(
            fema_dir.join("materials.toml"),
            r#"
[[material]]
name = "custom-alloy"
model = "isotropic"
youngs_modulus = 123.0e9
poisson_ratio = 0.31
density = 4321.0
yield_strength = 345.0e6
"#,
        )
        .expect("write user materials");

        let data = build_report_data_with_config(&results, &case, Some(config.path()))
            .expect("build report data with config");
        let row = &data.materials[0];
        assert_eq!(row.name, "custom-alloy");
        assert_eq!(row.source, "user file");
        assert_eq!(row.youngs_modulus, "123 GPa");
        assert_eq!(row.poisson_ratio, "0.31");
        assert_eq!(row.density, "4321 kg/m³");
        assert_eq!(row.yield_strength, "345 MPa");
    }

    #[test]
    fn unknown_library_material_falls_back_to_case_values() {
        let case = parse_case(
            r#"
[case]
name = "x"
analysis = "structural.static"

[geometry]
file = "x.step"

[[material]]
name = "unobtanium"
groups = ["shell"]
"#,
        );
        let dir = tempfile::tempdir().expect("tempdir");
        let results = fixture(dir.path(), Summary::StructuralStatic(passing_summary()));
        let data = build_report_data(&results, &case).expect("build report data");

        assert_eq!(data.materials.len(), 1);
        let row = &data.materials[0];
        assert_eq!(row.name, "unobtanium");
        assert_eq!(row.groups, "shell");
        assert_eq!(row.source, "unknown");
        assert_eq!(row.youngs_modulus, "—");
        assert_eq!(row.density, "—");
    }

    #[test]
    fn verdict_and_analysis_labels_display() {
        assert_eq!(Verdict::Pass.as_str(), "pass");
        assert_eq!(Verdict::Fail.to_string(), "fail");
        assert_eq!(
            analysis_label(AnalysisKind::CfdCompressibleTransient),
            "CFD compressible transient"
        );
    }

    #[test]
    fn length_formatting_matches_the_acceptance_examples() {
        assert_eq!(format_length(1.234e-5), "0.01234 mm");
        assert_eq!(format_length(0.0), "0 mm");
        assert_eq!(format_length(1.0), "1 m");
        assert_eq!(format_length(2.5), "2.5 m");
        assert_eq!(format_length(1500.0), "1.5 km");
        assert_eq!(format_length(f64::NAN), "—");
    }

    #[test]
    fn stress_and_modulus_formatting() {
        assert_eq!(format_modulus(210.0e9), "210 GPa");
        assert_eq!(format_modulus(68.9e9), "68.9 GPa");
        assert_eq!(format_pa(80.0e6), "80 MPa");
        assert_eq!(format_pa(250.0e6), "250 MPa");
        assert_eq!(format_pa(0.5e6), "500 kPa");
        assert_eq!(format_pa(-120.0e3), "\u{2212}120 kPa");
        assert_eq!(format_pa(12.5), "12.5 Pa");
    }

    #[test]
    fn generic_number_formatting() {
        assert_eq!(format_number(0.3), "0.3");
        assert_eq!(format_number(3.125), "3.125");
        assert_eq!(format_number(-500.0), "\u{2212}500");
        assert_eq!(format_number(1.234e-5), "1.234e\u{2212}5");
        assert_eq!(format_number(2.0e7), "2e7");
        assert_eq!(format_number(0.0), "0");
        assert_eq!(percent(0.987), "98.7");
        assert_eq!(percent(0.5), "50");
    }

    #[test]
    fn vector_formatting() {
        assert_eq!(
            format!("{} N", format_vector([0.0, 0.0, -500.0])),
            "(0, 0, \u{2212}500) N"
        );
        assert_eq!(format_vector([1.0, 2.5, 0.0]), "(1, 2.5, 0)");
        assert_eq!(format_temperature(293.5), "293.5 K");
        assert_eq!(format_scaled(167.0, 1.0, "W/(m·K)"), "167 W/(m·K)");
    }

    #[test]
    fn group_labels_show_face_and_volume_counts() {
        let mut counts = BTreeMap::new();
        counts.insert("mount_holes".to_owned(), (2usize, 0usize));
        counts.insert("body".to_owned(), (0usize, 12usize));
        counts.insert("empty".to_owned(), (0usize, 0usize));
        assert_eq!(
            group_display(&counts, "mount_holes"),
            "mount_holes (2 faces)"
        );
        assert_eq!(group_display(&counts, "body"), "body (12 volumes)");
        assert_eq!(group_display(&counts, "empty"), "empty");
        assert_eq!(group_display(&counts, "missing"), "missing");
    }

    #[test]
    fn box_face_tag_constants_are_used_consistently() {
        // The fixture groups reference the box's z-max / x-min faces; the
        // count assertion in `static_pass_report_is_complete` depends on the
        // mesher emitting exactly 2 boundary triangles per face of a
        // 1-division box. Guard that invariant here so the fixture cannot
        // silently rot.
        let mesh = box_mesh(&BoxMeshSpec {
            min: [0.0; 3],
            max: [1.0; 3],
            divisions: [1, 1, 1],
        });
        let n_xmin = mesh
            .tris
            .iter()
            .zip(&mesh.tri_face)
            .filter(|&(_, &t)| t == face::XMIN)
            .count();
        assert_eq!(n_xmin, 2, "2 boundary triangles on a 1-division box face");
    }
}
