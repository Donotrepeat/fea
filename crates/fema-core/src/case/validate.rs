//! Case semantic validation — task M0-07 (contracts §5, §17).
//!
//! [`Case::validate`] checks a parsed case against a [`ValidationContext`] and
//! returns *all* findings as path-addressed [`Diagnostic`]s — it never fails
//! fast. Paths point into the case file, e.g. `"bc[2].group"`,
//! `"load[0].vector"`, `"material[1].name"`, `"mesh.refine[0].group"` or
//! `"groups.top_face.faces"`. Unknown group names get a "did you mean"
//! suggestion (Jaro–Winkler ≥ 0.8) when a close match exists.
//!
//! The checks run in a fixed order, so diagnostics are deterministic:
//!
//! 1. `[case]` (name characters)
//! 2. `[geometry]` (extension, existence, `stl_scale`)
//! 3. `[mesh]` (requiredness, sizes, order, refine targets)
//! 4. `[groups]` (reserved `all`, empty groups, tag existence vs `mesh_tags`)
//! 5. group references (BCs, loads, refines, material assignments)
//! 6. physics applicability of each BC/load
//! 7. structural-specific rules
//! 8. thermal-specific rules
//! 9. `[[material]]` resolution (library / inline) and volume groups
//! 10. CFD-specific rules
//! 11. `[solver]` bounds

use std::collections::BTreeSet;
use std::fmt;
use std::path::Path;

use strsim::jaro_winkler;

use crate::groups::GroupDef;
use crate::ids::{EntityTag, Vec3};
use crate::material::MaterialLibrary;

use super::cfd::FlowType;
use super::schema::{AnalysisKind, BcSpec, Case, Dof, LoadSpec, Physics, TimeSpec};

/// Context a case is validated against (contracts §5).
pub struct ValidationContext<'a> {
    /// Material library used to check `[[material]]` name references.
    pub library: &'a MaterialLibrary,
    /// Case file directory, to check the geometry file's existence.
    pub case_dir: Option<&'a Path>,
    /// Known face/volume/edge/vertex tags, if a geometry/mesh is loaded.
    pub mesh_tags: Option<MeshTags>,
}

/// Entity tags known from a loaded geometry/mesh (contracts §5).
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct MeshTags {
    /// Known face entity tags.
    pub faces: Vec<EntityTag>,
    /// Known volume entity tags.
    pub volumes: Vec<EntityTag>,
    /// Known edge entity tags.
    pub edges: Vec<EntityTag>,
    /// Known vertex entity tags.
    pub vertices: Vec<EntityTag>,
}

/// One validation finding, with a location path like `"bc[2].group"`
/// (contracts §5).
#[derive(Debug, Clone, PartialEq, serde::Serialize)]
pub struct Diagnostic {
    /// How severe the finding is.
    pub severity: Severity,
    /// Location inside the case, e.g. `"bc[2].group"`.
    pub path: String,
    /// Human-readable description of the problem.
    pub message: String,
}

/// How severe a [`Diagnostic`] is (contracts §5).
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize)]
pub enum Severity {
    /// The case cannot run.
    Error,
    /// Suspicious but runnable.
    Warning,
}

/// Result of [`Case::validate`]: all findings (contracts §5).
#[derive(Debug, Clone, PartialEq, Default)]
pub struct ValidationReport {
    /// Findings, in check order.
    pub diagnostics: Vec<Diagnostic>,
}

impl ValidationReport {
    /// `true` if any diagnostic is an [`Severity::Error`].
    #[must_use]
    pub fn has_errors(&self) -> bool {
        self.diagnostics
            .iter()
            .any(|d| d.severity == Severity::Error)
    }

    /// Iterator over the error-severity diagnostics.
    pub fn errors(&self) -> impl Iterator<Item = &Diagnostic> {
        self.diagnostics
            .iter()
            .filter(|d| d.severity == Severity::Error)
    }
}

impl fmt::Display for ValidationReport {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        for d in &self.diagnostics {
            let severity = match d.severity {
                Severity::Error => "error",
                Severity::Warning => "warning",
            };
            writeln!(f, "{severity}: {}: {}", d.path, d.message)?;
        }
        Ok(())
    }
}

/// The implicit group every volume belongs to (contracts §3).
const ALL_GROUP: &str = "all";

/// Minimum Jaro–Winkler similarity for a "did you mean" group suggestion.
const SUGGESTION_THRESHOLD: f64 = 0.8;

impl Case {
    /// Validates the case semantically (contracts §5) and returns *all*
    /// findings, in the fixed check order documented on [`crate::case::validate`].
    #[must_use]
    pub fn validate(&self, ctx: &ValidationContext<'_>) -> ValidationReport {
        let mut v = Validator {
            case: self,
            ctx,
            report: ValidationReport::default(),
        };
        v.run();
        v.report
    }
}

/// Accumulates diagnostics for one validation run.
struct Validator<'a, 'b> {
    case: &'a Case,
    ctx: &'b ValidationContext<'a>,
    report: ValidationReport,
}

impl Validator<'_, '_> {
    fn run(&mut self) {
        self.validate_case_meta();
        self.validate_geometry();
        self.validate_mesh();
        self.validate_groups();
        self.validate_group_references();
        self.validate_physics();
        self.validate_structural();
        self.validate_thermal();
        self.validate_materials();
        self.validate_cfd();
        self.validate_solver();
    }

    fn error(&mut self, path: impl Into<String>, message: impl Into<String>) {
        self.report.diagnostics.push(Diagnostic {
            severity: Severity::Error,
            path: path.into(),
            message: message.into(),
        });
    }

    fn warning(&mut self, path: impl Into<String>, message: impl Into<String>) {
        self.report.diagnostics.push(Diagnostic {
            severity: Severity::Warning,
            path: path.into(),
            message: message.into(),
        });
    }

    /// The analysis kind being validated.
    fn analysis(&self) -> AnalysisKind {
        self.case.case.analysis
    }

    /// Best "did you mean" candidate for a group name (Jaro–Winkler ≥ 0.8).
    fn suggest_group(&self, name: &str) -> Option<String> {
        let lowered = name.to_ascii_lowercase();
        let mut best: Option<(f64, &String)> = None;
        for key in self.case.groups.keys() {
            let score = jaro_winkler(&lowered, &key.to_ascii_lowercase());
            if score >= SUGGESTION_THRESHOLD
                && best.is_none_or(|(best_score, _)| score > best_score)
            {
                best = Some((score, key));
            }
        }
        best.map(|(_, key)| key.clone())
    }

    /// Reports an unknown group reference, with a suggestion if one is close.
    fn unknown_group(&mut self, path: &str, name: &str) {
        let message = match self.suggest_group(name) {
            Some(s) => format!("unknown group '{name}' (did you mean '{s}'?)"),
            None => format!("unknown group '{name}'"),
        };
        self.error(path, message);
    }

    fn is_known_group(&self, name: &str) -> bool {
        self.case.groups.contains_key(name) || name == ALL_GROUP
    }

    fn group(&self, name: &str) -> Option<&GroupDef> {
        self.case.groups.get(name)
    }

    // --- 1. [case] ---

    fn validate_case_meta(&mut self) {
        let name = &self.case.case.name;
        if name.is_empty()
            || !name
                .chars()
                .all(|c| c.is_ascii_alphanumeric() || matches!(c, '_' | '.' | '-'))
        {
            self.error(
                "case.name",
                format!(
                    "case name '{name}' must match ^[A-Za-z0-9_.-]+$ (used for <name>.results/)"
                ),
            );
        }
    }

    // --- 2. [geometry] ---

    fn validate_geometry(&mut self) {
        let file = &self.case.geometry.file;
        let extension = file
            .extension()
            .and_then(|e| e.to_str())
            .map_or_else(String::new, |e| e.to_ascii_lowercase());
        let is_stl = extension == "stl";
        if !matches!(extension.as_str(), "step" | "stp" | "stl" | "msh") {
            self.error(
                "geometry.file",
                format!(
                    "unsupported geometry file '{}': expected one of .step/.stp/.stl/.msh",
                    file.display()
                ),
            );
        }

        if let Some(dir) = self.ctx.case_dir {
            let path = if file.is_absolute() {
                file.clone()
            } else {
                dir.join(file)
            };
            if !path.exists() {
                self.error(
                    "geometry.file",
                    format!("geometry file '{}' does not exist", path.display()),
                );
            }
        }

        if let Some(scale) = self.case.geometry.stl_scale {
            if !is_positive(scale) {
                self.error(
                    "geometry.stl_scale",
                    format!("stl_scale = {scale} must be > 0"),
                );
            }
            if !is_stl {
                self.warning(
                    "geometry.stl_scale",
                    "stl_scale only applies to STL geometry files; it is ignored here",
                );
            }
        }
    }

    // --- 3. [mesh] ---

    fn validate_mesh(&mut self) {
        let analysis = self.analysis();
        let needs_mesh = matches!(
            analysis,
            AnalysisKind::StructuralStatic
                | AnalysisKind::StructuralModal
                | AnalysisKind::ThermalSteady
                | AnalysisKind::ThermalTransient
        );
        let Some(mesh) = &self.case.mesh else {
            if needs_mesh {
                self.error(
                    "mesh",
                    format!("analysis '{}' requires a [mesh] table", analysis.as_str()),
                );
            }
            return;
        };

        if !is_positive(mesh.size) {
            self.error(
                "mesh.size",
                format!("mesh size = {} must be > 0", mesh.size),
            );
        }
        if mesh.order != 2 {
            self.error(
                "mesh.order",
                format!(
                    "only order = 2 (Tet10) is supported (got order = {})",
                    mesh.order
                ),
            );
        }
        if let Some(min_size) = mesh.min_size
            && !finite_lt(min_size, mesh.size)
        {
            self.error(
                "mesh.min_size",
                format!("min_size = {min_size} must be < size = {}", mesh.size),
            );
        }
        for (i, refine) in mesh.refine.iter().enumerate() {
            if let Some(def) = self.group(&refine.group)
                && def.faces.is_empty()
            {
                self.error(
                    format!("mesh.refine[{i}].group"),
                    format!("refine group '{}' has no faces", refine.group),
                );
            }
            if !is_positive(refine.size) {
                self.error(
                    format!("mesh.refine[{i}].size"),
                    format!("refine size = {} must be > 0", refine.size),
                );
            }
        }
    }

    // --- 4. [groups] ---

    fn validate_groups(&mut self) {
        for (name, def) in &self.case.groups {
            if name == ALL_GROUP {
                self.error(
                    format!("groups.{ALL_GROUP}"),
                    "'all' is a reserved group name (it implicitly means all volumes; \
                     defining it yourself is an error)",
                );
            }
            if def.is_empty() {
                self.error(format!("groups.{name}"), format!("group '{name}' is empty"));
            }
        }

        if let Some(tags) = &self.ctx.mesh_tags {
            for (name, def) in &self.case.groups {
                self.check_tags(name, "faces", &def.faces, &tags.faces);
                self.check_tags(name, "volumes", &def.volumes, &tags.volumes);
                self.check_tags(name, "edges", &def.edges, &tags.edges);
                self.check_tags(name, "vertices", &def.vertices, &tags.vertices);
            }
        }
    }

    /// Reports `groups.<name>.<kind>[j]` for every tag missing from `known`.
    fn check_tags(&mut self, group: &str, kind: &str, tags: &[EntityTag], known: &[EntityTag]) {
        for (j, tag) in tags.iter().enumerate() {
            if !known.contains(tag) {
                self.error(
                    format!("groups.{group}.{kind}[{j}]"),
                    format!("tag {tag} is not a known {kind} entity of the geometry/mesh"),
                );
            }
        }
    }

    // --- 5. group references ---

    fn validate_group_references(&mut self) {
        for (i, bc) in self.case.bcs.iter().enumerate() {
            if let Some(group) = bc.group()
                && !self.is_known_group(group)
            {
                self.unknown_group(&format!("bc[{i}].group"), group);
            }
        }
        for (i, load) in self.case.loads.iter().enumerate() {
            if let Some(group) = load.group()
                && !self.is_known_group(group)
            {
                self.unknown_group(&format!("load[{i}].group"), group);
            }
        }
        if let Some(mesh) = &self.case.mesh {
            for (i, refine) in mesh.refine.iter().enumerate() {
                if !self.is_known_group(&refine.group) {
                    self.unknown_group(&format!("mesh.refine[{i}].group"), &refine.group);
                }
            }
        }
        for (i, material) in self.case.materials.iter().enumerate() {
            for (j, group) in material.groups.iter().enumerate() {
                if !self.is_known_group(group) {
                    self.unknown_group(&format!("material[{i}].groups[{j}]"), group);
                }
            }
        }
    }

    // --- 6. physics applicability ---

    fn validate_physics(&mut self) {
        let analysis = self.analysis();
        let case_physics = analysis.physics();
        for (i, bc) in self.case.bcs.iter().enumerate() {
            let bc_physics = bc.physics();
            if bc_physics != case_physics {
                self.error(
                    format!("bc[{i}]"),
                    format!(
                        "'{}' is a {} boundary condition but analysis is {}",
                        bc.type_name(),
                        physics_name(bc_physics),
                        analysis.as_str()
                    ),
                );
            }
        }
        for (i, load) in self.case.loads.iter().enumerate() {
            let load_physics = load.physics();
            if load_physics != case_physics {
                self.error(
                    format!("load[{i}]"),
                    format!(
                        "'{}' is a {} load but analysis is {}",
                        load.type_name(),
                        physics_name(load_physics),
                        analysis.as_str()
                    ),
                );
            }
        }
    }

    // --- 7. structural ---

    fn validate_structural(&mut self) {
        if self.analysis().physics() != Physics::Structural {
            return;
        }
        if self.case.materials.is_empty() {
            self.error(
                "material",
                format!(
                    "a {} analysis needs at least one [[material]]",
                    self.analysis().as_str()
                ),
            );
        }

        if self.analysis() == AnalysisKind::StructuralModal
            && let Some(modal) = &self.case.modal
        {
            if modal.modes == 0 {
                self.error("modal.modes", "modes = 0 must be >= 1");
            }
            if let Some(shift_hz) = modal.shift_hz
                && !is_positive(shift_hz)
            {
                self.error(
                    "modal.shift_hz",
                    format!("shift_hz = {shift_hz} must be > 0"),
                );
            }
        }

        match self.analysis() {
            AnalysisKind::StructuralStatic if self.case.loads.is_empty() => {
                self.warning(
                    "load",
                    "structural.static analysis has no loads; the solution will be \
                     zero (add a [[load]] if this is unintended)",
                );
            }
            AnalysisKind::StructuralModal => {
                for (i, load) in self.case.loads.iter().enumerate() {
                    self.warning(
                        format!("load[{i}]"),
                        format!(
                            "'{}' is ignored in a modal analysis (loads do not affect \
                             eigenmodes)",
                            load.type_name()
                        ),
                    );
                }
            }
            _ => {}
        }

        for (i, bc) in self.case.bcs.iter().enumerate() {
            if let BcSpec::Pinned { dofs, .. } = bc {
                if dofs.is_empty() {
                    self.error(
                        format!("bc[{i}].dofs"),
                        "pinned BC fixes no dofs; list at least one of x/y/z",
                    );
                }
                let mut seen: Vec<char> = Vec::new();
                for dof in dofs {
                    let c = match dof {
                        Dof::X => 'x',
                        Dof::Y => 'y',
                        Dof::Z => 'z',
                    };
                    if seen.contains(&c) {
                        self.error(
                            format!("bc[{i}].dofs"),
                            format!("dofs contains '{c}' more than once"),
                        );
                    }
                    seen.push(c);
                }
            }
        }

        for (i, load) in self.case.loads.iter().enumerate() {
            if let LoadSpec::Remote { force, moment, .. } = load
                && is_zero(*force)
                && is_zero(*moment)
            {
                self.warning(
                    format!("load[{i}].force"),
                    "remote coupling has zero force and zero moment; it couples the \
                     group but applies no load",
                );
            }
        }
    }

    // --- 8. thermal ---

    fn validate_thermal(&mut self) {
        if self.analysis().physics() != Physics::Thermal {
            return;
        }
        match self.analysis() {
            AnalysisKind::ThermalTransient => self.validate_thermal_time(),
            AnalysisKind::ThermalSteady => {
                let determined = self.case.bcs.iter().any(|bc| {
                    matches!(
                        bc,
                        BcSpec::Temperature { .. }
                            | BcSpec::Convection { .. }
                            | BcSpec::Radiation { .. }
                    )
                });
                if !determined {
                    self.error(
                        "bc",
                        "temperature field is not determined: add a temperature, \
                         convection or radiation boundary condition",
                    );
                }
            }
            _ => {}
        }

        for (i, bc) in self.case.bcs.iter().enumerate() {
            match bc {
                BcSpec::Convection { h, .. } if !is_positive(*h) => {
                    self.error(format!("bc[{i}].h"), format!("h = {h} must be > 0"));
                }
                BcSpec::Radiation {
                    emissivity: Some(e),
                    ..
                } if !(0.0..=1.0).contains(e) => {
                    self.error(
                        format!("bc[{i}].emissivity"),
                        format!("emissivity = {e} must lie in [0, 1]"),
                    );
                }
                _ => {}
            }
        }

        self.validate_thermal_bc_overlap();
    }

    /// A boundary face may carry only one thermal BC (contracts §5/§11 and
    /// task M3-09: "A group with BOTH a fixed-T and a convection BC on the
    /// same face is a user error"): overlapping face groups are reported at
    /// the later `bc[i].group` with the earlier entry named. Groups that
    /// resolve to volumes/edges/vertices only (no `faces`) are skipped here;
    /// mesh-level overlaps are caught by the thermal first-applicable rule.
    fn validate_thermal_bc_overlap(&mut self) {
        // (case BC index, group name, face tags selected by that group).
        let mut previous: Vec<(usize, String, BTreeSet<EntityTag>)> = Vec::new();
        for (i, bc) in self.case.bcs.iter().enumerate() {
            let group = match bc {
                BcSpec::Temperature { group, .. }
                | BcSpec::HeatFlux { group, .. }
                | BcSpec::Convection { group, .. }
                | BcSpec::Radiation { group, .. } => group.clone(),
                _ => continue,
            };
            if !self.is_known_group(&group) || group == ALL_GROUP {
                continue;
            }
            let Some(def) = self.group(&group) else {
                continue;
            };
            if def.faces.is_empty() {
                continue;
            }
            let faces: BTreeSet<EntityTag> = def.faces.iter().copied().collect();

            let mut overlaps: Vec<String> = Vec::new();
            for (j, prev_group, prev_faces) in &previous {
                let shared: Vec<EntityTag> = faces
                    .iter()
                    .copied()
                    .filter(|tag| prev_faces.contains(tag))
                    .collect();
                if !shared.is_empty() {
                    let tags = shared
                        .iter()
                        .map(|tag| tag.to_string())
                        .collect::<Vec<_>>()
                        .join(", ");
                    overlaps.push(format!(
                        "bc[{j}].group '{prev_group}' on face tag(s) {tags}"
                    ));
                }
            }
            if !overlaps.is_empty() {
                self.error(
                    format!("bc[{i}].group"),
                    format!(
                        "thermal BC group '{group}' overlaps {}; each face may \
                         carry at most one temperature, heat_flux, convection or \
                         radiation BC (the first applicable BC in case order wins)",
                        overlaps.join("; ")
                    ),
                );
            }
            previous.push((i, group, faces));
        }
    }

    /// `[time]` rules for `thermal.transient`.
    fn validate_thermal_time(&mut self) {
        let Some(time) = &self.case.time else {
            self.error(
                "time",
                "thermal.transient requires a [time] table (initial_temperature, \
                 end, step)",
            );
            return;
        };
        validate_time(self, time, /*needs_initial_temperature*/ true);
    }

    // --- 9. materials ---

    fn validate_materials(&mut self) {
        for (i, assignment) in self.case.materials.iter().enumerate() {
            if assignment.properties.model.is_some() {
                if let Err(err) =
                    crate::material::Material::from_record(&assignment.name, &assignment.properties)
                {
                    self.error(format!("material[{i}]"), err.to_string());
                }
            } else if self.ctx.library.get(&assignment.name).is_none() {
                let message = match self.ctx.library.suggest(&assignment.name) {
                    Some(s) => format!(
                        "unknown material '{}' (did you mean '{s}'?)",
                        assignment.name
                    ),
                    None => format!("unknown material '{}'", assignment.name),
                };
                self.error(format!("material[{i}].name"), message);
            }

            for (j, group) in assignment.groups.iter().enumerate() {
                if group == ALL_GROUP {
                    continue;
                }
                if let Some(def) = self.group(group)
                    && def.volumes.is_empty()
                {
                    self.error(
                        format!("material[{i}].groups[{j}]"),
                        format!(
                            "material group '{group}' must be a volume group (it selects \
                             no volumes)"
                        ),
                    );
                }
            }
        }
    }

    // --- 10. CFD ---

    fn validate_cfd(&mut self) {
        let analysis = self.analysis();
        let Some(cfd) = &self.case.cfd else {
            if analysis.physics() == Physics::Cfd {
                self.error(
                    "cfd",
                    format!("analysis '{}' requires a [cfd] table", analysis.as_str()),
                );
            }
            return;
        };
        if analysis.physics() != Physics::Cfd {
            self.warning(
                "cfd",
                format!(
                    "[cfd] table is only used by cfd analyses (analysis is '{}')",
                    analysis.as_str()
                ),
            );
            return;
        }

        let compressible = matches!(
            analysis,
            AnalysisKind::CfdCompressibleSteady | AnalysisKind::CfdCompressibleTransient
        );
        let transient = analysis.is_transient();

        match cfd.flow {
            FlowType::External => match &cfd.domain {
                Some(domain) => {
                    for (key, value) in [
                        ("upstream", domain.upstream),
                        ("downstream", domain.downstream),
                        ("lateral", domain.lateral),
                    ] {
                        if !is_positive(value) {
                            self.error(
                                format!("cfd.domain.{key}"),
                                format!("{key} = {value} must be > 0"),
                            );
                        }
                    }
                }
                None => self.error(
                    "cfd.domain",
                    "external flow requires [cfd.domain] with upstream/downstream/lateral \
                     padding",
                ),
            },
            FlowType::Internal if cfd.location_in_mesh.is_none() => {
                self.error(
                    "cfd.location_in_mesh",
                    "internal flow requires location_in_mesh (a point inside the cavity)",
                );
            }
            FlowType::Internal => {}
        }

        if !is_positive(cfd.mesh.background_size) {
            self.error(
                "cfd.mesh.background_size",
                format!("background_size = {} must be > 0", cfd.mesh.background_size),
            );
        }
        let [min_level, max_level] = cfd.mesh.surface_level;
        if min_level > max_level {
            self.error(
                "cfd.mesh.surface_level",
                format!("surface_level[0] = {min_level} must be <= surface_level[1] = {max_level}"),
            );
        }
        if !finite_le(1.0, cfd.mesh.expansion_ratio) {
            self.error(
                "cfd.mesh.expansion_ratio",
                format!(
                    "expansion_ratio = {} must be >= 1",
                    cfd.mesh.expansion_ratio
                ),
            );
        }

        // Inlet/outlet census over the CFD BCs.
        let mut inlets: Vec<usize> = Vec::new();
        let mut outlets: Vec<usize> = Vec::new();
        for (i, bc) in self.case.bcs.iter().enumerate() {
            match bc {
                BcSpec::VelocityInlet { .. } | BcSpec::MassFlowInlet { .. } => inlets.push(i),
                BcSpec::FarField { .. } => {
                    inlets.push(i);
                    outlets.push(i);
                }
                BcSpec::PressureOutlet { .. } => outlets.push(i),
                _ => {}
            }
            // Type restrictions.
            match bc {
                BcSpec::MassFlowInlet { .. } | BcSpec::FarField { .. } if !compressible => {
                    self.error(
                        format!("bc[{i}].type"),
                        format!(
                            "'{}' is only supported for compressible analyses (analysis \
                             is '{}')",
                            bc.type_name(),
                            analysis.as_str()
                        ),
                    );
                }
                _ => {}
            }
            // Internal flow: every inlet/outlet patch must name its face group.
            if cfd.flow == FlowType::Internal && bc.group().is_none() {
                match bc {
                    BcSpec::VelocityInlet { .. }
                    | BcSpec::PressureOutlet { .. }
                    | BcSpec::FarField { .. } => {
                        self.error(
                            format!("bc[{i}].group"),
                            format!(
                                "internal flow requires a group on '{}' BCs (external \
                                 flow may omit it)",
                                bc.type_name()
                            ),
                        );
                    }
                    _ => {}
                }
            }
            // External flow (decision D11): the free-stream direction must be
            // axis-aligned so the domain padding directions are well-defined.
            if cfd.flow == FlowType::External {
                let velocity = match bc {
                    BcSpec::VelocityInlet { velocity, .. } | BcSpec::FarField { velocity, .. } => {
                        *velocity
                    }
                    _ => continue,
                };
                if !is_parallel_to_principal_axis(velocity) {
                    self.error(
                        format!("bc[{i}].velocity"),
                        format!(
                            "external-flow inlet velocity {:?} must be parallel to a \
                             principal axis (x, y or z)",
                            velocity
                        ),
                    );
                }
            }
            // Compressible: the inflow state needs a temperature.
            if compressible {
                match bc {
                    BcSpec::VelocityInlet {
                        temperature: None, ..
                    }
                    | BcSpec::MassFlowInlet {
                        temperature: None, ..
                    } => {
                        self.error(
                            format!("bc[{i}].temperature"),
                            format!(
                                "compressible flow requires a temperature on the '{}' inlet",
                                bc.type_name()
                            ),
                        );
                    }
                    _ => {}
                }
            }
        }
        if inlets.len() != 1 {
            self.error(
                "bc",
                format!(
                    "exactly one inlet BC is required (velocity_inlet, mass_flow_inlet \
                     or far_field); found {}",
                    inlets.len()
                ),
            );
        }
        if outlets.is_empty() {
            self.error(
                "bc",
                "at least one outlet BC is required (pressure_outlet or far_field)",
            );
        }

        if !matches!(cfd.fluid.as_str(), "air" | "water" | "custom") {
            self.error(
                "cfd.fluid",
                format!(
                    "fluid = '{}' must be one of \"air\", \"water\" or \"custom\"",
                    cfd.fluid
                ),
            );
        }
        if cfd.fluid == "custom" && cfd.fluid_properties.is_none() {
            self.error(
                "cfd.fluid_properties",
                "fluid = \"custom\" requires [cfd.fluid_properties]",
            );
        }

        if transient {
            match &self.case.time {
                None => self.error("time", "transient CFD requires a [time] table (end, step)"),
                // Same shared rules as thermal (minus the initial temperature,
                // which CFD does not use): end > 0, 0 < step <= end, output
                // times in (0, end].
                Some(time) => validate_time(self, time, false),
            }
        }
    }

    // --- 11. [solver] ---

    fn validate_solver(&mut self) {
        if let Some(processes) = self.case.solver.processes
            && processes < 1
        {
            self.error(
                "solver.processes",
                format!("processes = {processes} must be >= 1"),
            );
        }
        if let Some(threads) = self.case.solver.threads
            && threads < 1
        {
            self.error(
                "solver.threads",
                format!("threads = {threads} must be >= 1"),
            );
        }
        if let Some(max_memory_mb) = self.case.solver.max_memory_mb
            && max_memory_mb < 16
        {
            self.error(
                "solver.max_memory_mb",
                format!("max_memory_mb = {max_memory_mb} must be >= 16 (MiB)"),
            );
        }
        if let Some(tolerance) = self.case.solver.pcg_tolerance
            && (!tolerance.is_finite() || tolerance <= 0.0)
        {
            self.error(
                "solver.pcg_tolerance",
                format!("pcg_tolerance = {tolerance} must be finite and > 0"),
            );
        }
        if let Some(max_iterations) = self.case.solver.pcg_max_iterations
            && max_iterations < 1
        {
            self.error(
                "solver.pcg_max_iterations",
                format!("pcg_max_iterations = {max_iterations} must be >= 1"),
            );
        }
    }
}

/// Shared `[time]` rules: `end > 0`, `0 < step <= end`, output times in
/// `(0, end]`; `initial_temperature` is required for `thermal.transient`.
fn validate_time(v: &mut Validator<'_, '_>, time: &TimeSpec, needs_initial_temperature: bool) {
    if needs_initial_temperature && time.initial_temperature.is_none() {
        v.error(
            "time.initial_temperature",
            "thermal.transient requires initial_temperature in [time]",
        );
    }
    if !is_positive(time.end) {
        v.error("time.end", format!("end = {} must be > 0", time.end));
    }
    if !(is_positive(time.step) && finite_le(time.step, time.end)) {
        v.error(
            "time.step",
            format!(
                "step = {} must satisfy 0 < step <= end = {}",
                time.step, time.end
            ),
        );
    }
    for (i, t) in time.output_times.iter().enumerate() {
        if !(is_positive(*t) && finite_le(*t, time.end)) {
            v.error(
                format!("time.output_times[{i}]"),
                format!("output time {t} must lie in (0, end] = (0, {}]", time.end),
            );
        }
    }
    if let Some(interval) = time.write_interval
        && !is_positive(interval)
    {
        v.error(
            "time.write_interval",
            format!("write_interval = {interval} must be > 0"),
        );
    }
    if let Some(courant) = time.max_courant
        && !is_positive(courant)
    {
        v.error(
            "time.max_courant",
            format!("max_courant = {courant} must be > 0"),
        );
    }
}

/// `true` when every component is exactly zero.
fn is_zero(v: Vec3) -> bool {
    v.iter().all(|&c| c == 0.0)
}

/// `v > 0.0`, with NaN and infinity counted as invalid (they are never
/// meaningful physical quantities, so they must be reported, not passed).
fn is_positive(v: f64) -> bool {
    v.is_finite() && v > 0.0
}

/// `a <= b` with NaN and infinity counted as invalid.
fn finite_le(a: f64, b: f64) -> bool {
    a.is_finite() && b.is_finite() && a <= b
}

/// `a < b` with NaN and infinity counted as invalid.
fn finite_lt(a: f64, b: f64) -> bool {
    a.is_finite() && b.is_finite() && a < b
}

/// `true` when the direction is parallel to the x, y or z axis within 1e-6
/// (decision D11: external-flow inlets must be axis-aligned).
fn is_parallel_to_principal_axis(v: Vec3) -> bool {
    let Some(dir) = crate::math::normalize(v) else {
        // A zero velocity has no direction; leave it to resolution.
        return true;
    };
    dir.iter().filter(|c| c.abs() > 1.0e-6).count() <= 1
}

/// Display name of a physics domain, as used inside diagnostic messages.
fn physics_name(physics: Physics) -> &'static str {
    match physics {
        Physics::Structural => "structural",
        Physics::Thermal => "thermal",
        Physics::Cfd => "cfd",
    }
}
