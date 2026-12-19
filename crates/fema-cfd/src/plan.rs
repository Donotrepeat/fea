//! CFD case planning — contracts §13.
//!
//! `plan_case` (contracts §13, task M5-14) derives a [`CfdPlan`] from a loaded
//! case plus its geometry; the plan types below are the §13 contract types.
//!
//! BOOTSTRAP NOTE (task M5-04): the §13 plan types are defined here (their
//! natural home, per contracts §13) so that M5-04's dictionary generators can
//! consume them before M5-14 lands. M5-14 adds `plan_case` on top; extend the
//! types additively and keep every existing name/field intact.

use std::collections::{BTreeMap, BTreeSet, HashMap};

use fema_core::case::{AnalysisKind, BcSpec, FlowType, LoadedCase, ReferenceSpec, TurbulenceModel};
use fema_core::groups::GroupDef;
use fema_core::math::{cross, dot, normalize, scale, sub};
use fema_core::{Aabb, EntityTag, Vec3, norm};
use fema_geometry::model::GeometryModel;

use crate::error::CfdError;
use crate::properties::{FluidProperties, resolve_fluid};

/// Everything derived from the case before any OpenFOAM file is written
/// (contracts §13). Built by `plan_case` (task M5-14).
///
/// The background domain and cell counts are already computed here (external
/// flow: the padded box around the part AABB, cells from the background size
/// via `crate::block_mesh::cells_for`); the dictionary generators consume the
/// plan verbatim.
#[derive(Debug, Clone, PartialEq)]
pub struct CfdPlan {
    /// OpenFOAM solver application (`simpleFoam` | `pimpleFoam` |
    /// `rhoSimpleFoam` | `rhoPimpleFoam`).
    pub solver: &'static str,
    /// Compressible (rho* solver family) vs incompressible.
    pub compressible: bool,
    /// Transient (PIMPLE) vs steady (SIMPLE).
    pub transient: bool,
    /// Unit flow direction, axis-aligned (±x/±y/±z) for external flow
    /// (decision D11); points from upstream to downstream. Unused by internal
    /// flow.
    pub flow_direction: Vec3,
    /// Background box: padded domain (external) or part-enclosing box
    /// (internal).
    pub domain: Aabb,
    /// Background cell counts per direction (contracts §13).
    pub cells: [u32; 3],
    /// Final patch list (contracts §13 patch naming). A [`PatchKind::Background`]
    /// entry marks an *internal* flow case.
    pub patches: Vec<PatchPlan>,
    /// Resolved fluid properties (`fema_cfd::FluidProperties`, M5-07).
    pub fluid: FluidProperties,
    /// Turbulence model from `[cfd] turbulence` (additive §13 extension,
    /// task M5-07: the `constant/turbulenceProperties` dictionary is
    /// generated from it).
    pub turbulence: TurbulenceModel,
    /// Point guaranteed inside the fluid region [m] (snappy `locationInMesh`).
    pub location_in_mesh: Vec3,
    /// Resolved force-coefficient reference quantities.
    pub reference: ResolvedReference,
    /// MPI rank count (1 = serial).
    pub processes: u32,
}

impl CfdPlan {
    /// Whether the plan is an *internal* (closed cavity) flow case: internal
    /// cases carry the removable [`PatchKind::Background`] patch on the
    /// blockMesh box (contracts §13).
    #[must_use]
    pub fn is_internal(&self) -> bool {
        self.patches
            .iter()
            .any(|patch| patch.kind == PatchKind::Background)
    }
}

/// One final boundary patch of the CFD case (contracts §13).
///
/// Patch faces living on the part surface are produced by snappyHexMesh; the
/// blockMesh box patches (`inlet`/`outlet`/`sides` external, `background`
/// internal) are the ones M5-04 writes.
#[derive(Debug, Clone, PartialEq)]
pub struct PatchPlan {
    /// Patch name: a referenced face-group name, a fixed background patch
    /// name (`inlet`, `outlet`, `sides`, `background`, `walls`), or `part`.
    pub name: String,
    /// Patch kind.
    pub kind: PatchKind,
    /// Part-surface face entity tags belonging to the patch (empty for
    /// blockMesh box patches).
    pub faces: Vec<EntityTag>,
    /// The BC that requested the patch, if any.
    pub bc: Option<BcSpec>,
}

/// Boundary patch kind (contracts §13).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PatchKind {
    /// Velocity/mass-flow inlet.
    Inlet,
    /// Pressure outlet.
    Outlet,
    /// No-slip wall.
    Wall,
    /// Slip wall.
    Slip,
    /// Symmetry plane (the blockMesh `sides` patch).
    Symmetry,
    /// Far-field boundary.
    FarField,
    /// The removable blockMesh box patch of an internal case.
    Background,
}

/// Force-coefficient reference quantities, resolved from `[cfd.reference]`
/// and the geometry (contracts §13). All directions are unit vectors.
#[derive(Debug, Clone, PartialEq)]
pub struct ResolvedReference {
    /// Reference area [m²] (default: projected part bbox area normal to the
    /// flow).
    pub area: f64,
    /// Reference length [m] (default: bbox extent along the flow).
    pub length: f64,
    /// Reference velocity [m/s] (default: inlet velocity magnitude).
    pub velocity: f64,
    /// Moment reference point [m] (default: bbox center).
    pub center: Vec3,
    /// Drag direction (unit; = flow direction).
    pub drag_dir: Vec3,
    /// Lift direction (unit; +z, or +y when the flow is parallel to z).
    pub lift_dir: Vec3,
    /// Pitch axis (unit; lift × drag handedness).
    pub pitch_axis: Vec3,
    /// Reference density [kg/m³].
    pub rho: f64,
    /// Reference absolute pressure [Pa] (compressible).
    pub p_ref: f64,
}

/// Default absolute operating pressure [Pa] for compressible runs
/// (`[cfd.reference].pressure`, contracts §13).
pub const DEFAULT_P_REFERENCE_PRESSURE: f64 = 101_325.0;

/// Derives the complete [`CfdPlan`] from a parsed case and its geometry
/// (contracts §13).
///
/// The plan is the single source of truth for every dictionary generator:
///
/// * `solver`/`compressible`/`transient` follow `[case].analysis`;
/// * the external background box pads the geometry bounding box along the
///   axis-aligned flow direction (decision D11: `upstream` on the inflow
///   side, `downstream` on the outflow side, `lateral` on the four lateral
///   sides); internal flow encloses the part in a box padded by one
///   `background_size` cell so snappy always has at least one cell layer
///   between the STL and the removable `background` box face;
/// * `cells` come from [`crate::block_mesh::cells_for`];
/// * `patches` follow the contracts §13 naming: box patches (`inlet`,
///   `outlet`, `sides` external; `background` internal), one patch per face
///   group referenced by a CFD BC (in BC order), and the leftover faces fold
///   into `part` (external) or `walls` (internal) — omitted when empty so
///   the field files never reference a patch snappy would not create;
/// * `location_in_mesh` is the user point for internal flow and a point in
///   the middle of the downstream padding for external flow (out of the part
///   bounding box, M5-05); internal flow rejects points outside the closed
///   part shell (or on its surface) by ray-casting the geometry triangles;
/// * compressible cases validate that the single inlet BC carries a finite
///   positive temperature [K] (`bc[i].temperature`) before any file is
///   generated;
/// * `reference` resolves the force-coefficient quantities from
///   `[cfd.reference]` with the documented geometry/inlet defaults. The
///   absolute pressure `p_ref` is `[cfd.reference].pressure` or
///   [`DEFAULT_P_REFERENCE_PRESSURE`] (the task's `[cfd] pressure_ref` is
///   the existing `ReferenceSpec::pressure` field of the schema, contracts
///   §5);
/// * `processes` is `[solver].processes` (default 1).
///
/// Every case-file inconsistency is reported as [`CfdError::InvalidCase`]
/// with the case-file path and the offending entry path (`bc[i].group`,
/// `bc[i].temperature`, `cfd.location_in_mesh`, `cfd.domain.upstream`, …).
/// Overlapping referenced groups report [`CfdError::AmbiguousPatch`].
///
/// # Internal location check
///
/// Internal flow treats the part boundary as a closed shell with the fluid
/// inside it (decision D11). `cfd.location_in_mesh` must be strictly inside
/// that shell: parity of Möller–Trumbore ray-triangle intersections is cast
/// along three fixed oblique rays over every triangulated [`GeometryModel`]
/// face. A point within `1e-9 × bbox diagonal` of a surface triangle is
/// reported as on the surface (rejected); a ray grazing a triangle edge or
/// vertex is retried with the next direction, and if every ray is ambiguous
/// the point is rejected as unverifiable. The test assumes a watertight,
/// non-self-intersecting surface shell (as enforced for STL import); open or
/// duplicated surfaces can yield an inconclusive/outside classification,
/// never a false acceptance.
///
/// # Errors
///
/// See above; also the errors of [`resolve_fluid`] (`UnknownFluid` /
/// invalid custom fluid properties).
pub fn plan_case(loaded: &LoadedCase, geometry: &GeometryModel) -> Result<CfdPlan, CfdError> {
    let case = &loaded.case;
    let (solver, compressible, transient) = match case.case.analysis {
        AnalysisKind::CfdIncompressibleSteady => ("simpleFoam", false, false),
        AnalysisKind::CfdIncompressibleTransient => ("pimpleFoam", false, true),
        AnalysisKind::CfdCompressibleSteady => ("rhoSimpleFoam", true, false),
        AnalysisKind::CfdCompressibleTransient => ("rhoPimpleFoam", true, true),
        other => {
            return Err(invalid_case(
                loaded,
                format!(
                    "analysis '{}' is not a CFD analysis (expected cfd.incompressible or \
                     cfd.compressible, steady or transient)",
                    other.as_str()
                ),
            ));
        }
    };
    let Some(cfd) = case.cfd.as_ref() else {
        return Err(invalid_case(
            loaded,
            format!(
                "analysis '{}' requires a [cfd] table",
                case.case.analysis.as_str()
            ),
        ));
    };
    validate_bbox(loaded, &geometry.bbox)?;
    let background_size = cfd.mesh.background_size;
    if !(background_size.is_finite() && background_size > 0.0) {
        return Err(invalid_case(
            loaded,
            format!("cfd.mesh.background_size = {background_size} must be finite and > 0"),
        ));
    }
    let fluid = resolve_fluid(case)?;
    if !(fluid.rho.is_finite() && fluid.rho > 0.0) {
        return Err(invalid_case(
            loaded,
            format!(
                "resolved fluid density {} must be finite and > 0",
                fluid.rho
            ),
        ));
    }

    // Inlet / outlet census over the CFD BCs (same rule as M0-07).
    let mut inlets: Vec<usize> = Vec::new();
    let mut outlets: Vec<usize> = Vec::new();
    for (index, bc) in case.bcs.iter().enumerate() {
        match bc {
            BcSpec::VelocityInlet { .. } | BcSpec::MassFlowInlet { .. } => inlets.push(index),
            BcSpec::FarField { .. } => {
                inlets.push(index);
                outlets.push(index);
            }
            BcSpec::PressureOutlet { .. } => outlets.push(index),
            _ => {}
        }
    }
    if inlets.len() != 1 {
        return Err(invalid_case(
            loaded,
            format!(
                "bc: exactly one inlet BC is required (velocity_inlet, mass_flow_inlet or \
                 far_field); found {}",
                inlets.len()
            ),
        ));
    }
    if outlets.is_empty() {
        return Err(invalid_case(
            loaded,
            "bc: at least one outlet BC is required (pressure_outlet or far_field)",
        ));
    }
    let inlet_index = inlets[0];
    let inlet_bc = &case.bcs[inlet_index];
    if compressible {
        validate_inlet_temperature(loaded, inlet_bc, inlet_index)?;
    }

    let flow_direction = match cfd.flow {
        FlowType::External => external_flow_direction(loaded, inlet_bc, inlet_index)?,
        FlowType::Internal => [0.0, 0.0, 0.0],
    };
    let reference_direction = match cfd.flow {
        FlowType::External => flow_direction,
        FlowType::Internal => internal_reference_direction(loaded, inlet_bc, inlet_index)?,
    };

    let domain = match cfd.flow {
        FlowType::External => {
            let Some(domain_spec) = cfd.domain.as_ref() else {
                return Err(invalid_case(
                    loaded,
                    "cfd.domain: external flow requires [cfd.domain] with \
                     upstream/downstream/lateral padding",
                ));
            };
            padded_domain(loaded, &geometry.bbox, flow_direction, domain_spec)?
        }
        FlowType::Internal => {
            let mut domain = geometry.bbox;
            for axis in 0..3 {
                domain.min[axis] -= background_size;
                domain.max[axis] += background_size;
            }
            domain
        }
    };
    let cells = crate::block_mesh::cells_for(&domain, background_size);
    if cells.contains(&0) {
        return Err(invalid_case(
            loaded,
            format!(
                "cfd.mesh.background_size = {background_size} yields zero background cells \
                 over the domain {:?}..{:?}",
                domain.min, domain.max
            ),
        ));
    }

    let patches = build_patches(loaded, geometry, cfd.flow)?;

    let location_in_mesh = match cfd.flow {
        FlowType::External => {
            let box_center = bbox_center(&geometry.bbox);
            let extent = projected_bbox_extent(&geometry.bbox, flow_direction);
            let downstream = cfd.domain.as_ref().map_or(0.0, |d| d.downstream);
            let shift = extent / 2.0 + downstream / 2.0;
            [
                box_center[0] + flow_direction[0] * shift,
                box_center[1] + flow_direction[1] * shift,
                box_center[2] + flow_direction[2] * shift,
            ]
        }
        FlowType::Internal => {
            let location = cfd.location_in_mesh.ok_or_else(|| {
                invalid_case(
                    loaded,
                    "cfd.location_in_mesh: internal flow requires a point inside the cavity",
                )
            })?;
            if !location.iter().all(|component| component.is_finite()) {
                return Err(invalid_case(
                    loaded,
                    format!("cfd.location_in_mesh = {location:?} must be finite"),
                ));
            }
            for axis in 0..3 {
                if location[axis] < domain.min[axis] || location[axis] > domain.max[axis] {
                    return Err(invalid_case(
                        loaded,
                        format!(
                            "cfd.location_in_mesh = {location:?} lies outside the background \
                             domain {:?}..{:?}",
                            domain.min, domain.max
                        ),
                    ));
                }
            }
            match point_in_closed_surface(geometry, location) {
                PointInShell::Inside => {}
                PointInShell::Outside => {
                    return Err(invalid_case(
                        loaded,
                        format!(
                            "cfd.location_in_mesh = {location:?} lies outside the closed part \
                             cavity; internal flow requires a point strictly inside the geometry \
                             surface shell"
                        ),
                    ));
                }
                PointInShell::OnSurface => {
                    return Err(invalid_case(
                        loaded,
                        format!(
                            "cfd.location_in_mesh = {location:?} lies on the part surface; \
                             internal flow requires a point strictly inside the closed cavity"
                        ),
                    ));
                }
                PointInShell::Indeterminate => {
                    return Err(invalid_case(
                        loaded,
                        format!(
                            "cfd.location_in_mesh = {location:?}: could not verify the point is \
                             inside the closed part cavity (the geometry surface is not a usable \
                             closed shell, or every parity ray grazed an edge or vertex); use a \
                             watertight closed surface and pick a point clearly inside the cavity"
                        ),
                    ));
                }
            }
            location
        }
    };

    let reference = resolve_reference(
        loaded,
        geometry,
        cfd.reference.as_ref(),
        &fluid,
        reference_direction,
        inlet_bc,
        inlet_index,
    )?;

    let processes = case.solver.processes.unwrap_or(1);
    if processes == 0 {
        return Err(invalid_case(loaded, "solver.processes = 0 must be >= 1"));
    }

    Ok(CfdPlan {
        solver,
        compressible,
        transient,
        flow_direction,
        domain,
        cells,
        patches,
        fluid,
        turbulence: cfd.turbulence,
        location_in_mesh,
        reference,
        processes,
    })
}

/// Checks the plan invariants shared by the dictionary generators
/// (contracts §13 patch naming): solver/flags agreement, unique patch names,
/// the fixed box patches and their kinds, surface patches carrying faces and
/// compatible BCs, positive reference quantities and a valid location point.
///
/// This is the consistency helper for "patch types across blockMesh / snappy /
/// 0 files agree": [`crate::write_case`] calls it before generating anything,
/// so an inconsistent plan cannot leave a partial case behind.
///
/// # Errors
///
/// [`CfdError::InvalidPlan`] naming the first inconsistency found.
pub fn validate_patch_consistency(plan: &CfdPlan) -> Result<(), CfdError> {
    let expected_solver = match (plan.transient, plan.compressible) {
        (false, false) => "simpleFoam",
        (true, false) => "pimpleFoam",
        (false, true) => "rhoSimpleFoam",
        (true, true) => "rhoPimpleFoam",
    };
    if plan.solver != expected_solver {
        return Err(CfdError::InvalidPlan(format!(
            "solver '{}' contradicts transient = {}, compressible = {} (expected \
             '{expected_solver}')",
            plan.solver, plan.transient, plan.compressible
        )));
    }
    if plan.processes == 0 {
        return Err(CfdError::InvalidPlan(
            "processes = 0 must be >= 1".to_owned(),
        ));
    }
    for axis in 0..3 {
        if !(plan.domain.min[axis].is_finite() && plan.domain.max[axis].is_finite()) {
            return Err(CfdError::InvalidPlan(format!(
                "domain corner on axis {axis} is not finite ({:?}..{:?})",
                plan.domain.min, plan.domain.max
            )));
        }
        if plan.domain.min[axis] > plan.domain.max[axis] {
            return Err(CfdError::InvalidPlan(format!(
                "domain.min[{axis}] ({}) > domain.max[{axis}] ({})",
                plan.domain.min[axis], plan.domain.max[axis]
            )));
        }
        if plan.cells[axis] == 0 {
            return Err(CfdError::InvalidPlan(format!(
                "cells[{axis}] is zero: the background box needs at least one cell per \
                 direction"
            )));
        }
    }
    if !plan
        .location_in_mesh
        .iter()
        .all(|component| component.is_finite())
    {
        return Err(CfdError::InvalidPlan(format!(
            "location_in_mesh {:?} must be finite",
            plan.location_in_mesh
        )));
    }

    let internal = plan.is_internal();
    let mut names: HashMap<&str, usize> = HashMap::new();
    for (index, patch) in plan.patches.iter().enumerate() {
        if patch.name.is_empty() {
            return Err(CfdError::InvalidPlan(format!(
                "patch[{index}] has an empty name"
            )));
        }
        if let Some(previous) = names.insert(patch.name.as_str(), index) {
            return Err(CfdError::InvalidPlan(format!(
                "duplicate patch name '{}' at patches[{previous}] and patches[{index}]",
                patch.name
            )));
        }
    }

    let backgrounds: Vec<&PatchPlan> = plan
        .patches
        .iter()
        .filter(|patch| patch.kind == PatchKind::Background)
        .collect();

    if internal {
        if backgrounds.len() != 1 || backgrounds[0].name != "background" {
            return Err(CfdError::InvalidPlan(
                "an internal plan needs exactly one Background patch named 'background'".to_owned(),
            ));
        }
        let background = backgrounds[0];
        if !background.faces.is_empty() || background.bc.is_some() {
            return Err(CfdError::InvalidPlan(
                "the 'background' patch must have no faces and no BC".to_owned(),
            ));
        }
        for patch in &plan.patches {
            if patch.kind == PatchKind::Background {
                continue;
            }
            validate_surface_patch(patch)?;
        }
    } else {
        if !backgrounds.is_empty() {
            return Err(CfdError::InvalidPlan(
                "an external plan must not carry a Background patch".to_owned(),
            ));
        }
        validate_external_box_patch(plan, "inlet", PatchKind::Inlet)?;
        validate_external_box_patch(plan, "outlet", PatchKind::Outlet)?;
        validate_external_box_patch(plan, "sides", PatchKind::Symmetry)?;
        let direction = plan.flow_direction;
        if !direction.iter().all(|component| component.is_finite()) {
            return Err(CfdError::InvalidPlan(format!(
                "flow_direction {direction:?} contains a non-finite component"
            )));
        }
        let (axis, &largest) = direction
            .iter()
            .enumerate()
            .max_by(|(_, a), (_, b)| a.abs().total_cmp(&b.abs()))
            .unwrap_or((0, &0.0));
        if largest == 0.0 {
            return Err(CfdError::InvalidPlan(
                "flow_direction is the zero vector: external flow must point along ±x, ±y \
                 or ±z"
                    .to_owned(),
            ));
        }
        for (candidate, &component) in direction.iter().enumerate() {
            if candidate != axis && component.abs() > 1.0e-6 * largest.abs() {
                return Err(CfdError::InvalidPlan(format!(
                    "flow_direction {direction:?} is not axis-aligned (decision D11)"
                )));
            }
        }
        if (largest.abs() - 1.0).abs() > 1.0e-6 {
            return Err(CfdError::InvalidPlan(format!(
                "flow_direction {direction:?} must be a unit vector"
            )));
        }
        for patch in &plan.patches {
            if matches!(patch.name.as_str(), "inlet" | "outlet" | "sides") {
                continue;
            }
            validate_surface_patch(patch)?;
        }
    }

    let reference = &plan.reference;
    for (name, value) in [
        ("reference.area", reference.area),
        ("reference.length", reference.length),
        ("reference.velocity", reference.velocity),
        ("reference.rho", reference.rho),
        ("reference.p_ref", reference.p_ref),
        ("fluid.rho", plan.fluid.rho),
    ] {
        if !(value.is_finite() && value > 0.0) {
            return Err(CfdError::InvalidPlan(format!(
                "{name} = {value} must be finite and positive"
            )));
        }
    }
    for (name, vector) in [
        ("reference.center", reference.center),
        ("reference.drag_dir", reference.drag_dir),
        ("reference.lift_dir", reference.lift_dir),
        ("reference.pitch_axis", reference.pitch_axis),
    ] {
        if !vector.iter().all(|component| component.is_finite()) {
            return Err(CfdError::InvalidPlan(format!(
                "{name} {vector:?} must be finite"
            )));
        }
    }
    Ok(())
}

/// Validates one non-box (surface) patch of a plan: it must own faces and
/// carry a BC compatible with its kind (the leftover `part`/`walls` wall
/// patch carries no BC).
fn validate_surface_patch(patch: &PatchPlan) -> Result<(), CfdError> {
    if patch.kind == PatchKind::Background {
        return Err(CfdError::InvalidPlan(format!(
            "surface patch '{}' cannot be a Background patch",
            patch.name
        )));
    }
    if patch.faces.is_empty() {
        return Err(CfdError::InvalidPlan(format!(
            "surface patch '{}' has no faces: referenced face groups and the leftover \
             part/walls patch must own surface faces",
            patch.name
        )));
    }
    match (&patch.kind, &patch.bc) {
        (PatchKind::Wall, None | Some(BcSpec::Wall { .. })) => Ok(()),
        (PatchKind::Slip, Some(BcSpec::Slip { .. })) => Ok(()),
        (PatchKind::Symmetry, Some(BcSpec::Symmetry { .. } | BcSpec::FarField { .. })) => Ok(()),
        (
            PatchKind::Inlet,
            Some(
                BcSpec::VelocityInlet { .. }
                | BcSpec::MassFlowInlet { .. }
                | BcSpec::FarField { .. },
            ),
        ) => Ok(()),
        (PatchKind::Outlet, Some(BcSpec::PressureOutlet { .. } | BcSpec::FarField { .. })) => {
            Ok(())
        }
        (PatchKind::FarField, Some(BcSpec::FarField { .. } | BcSpec::VelocityInlet { .. })) => {
            Ok(())
        }
        _ => Err(CfdError::InvalidPlan(format!(
            "surface patch '{}' has kind {:?} which does not accept its BC {:?}",
            patch.name,
            patch.kind,
            patch.bc.as_ref().map(BcSpec::type_name)
        ))),
    }
}

/// Validates one fixed external blockMesh box patch (`inlet` / `outlet` /
/// `sides`): present with the expected kind, no surface faces (it is the box
/// face), and a BC compatible with that kind (or none when the user put the
/// inlet/outlet BC on a part face group).
fn validate_external_box_patch(
    plan: &CfdPlan,
    name: &str,
    kind: PatchKind,
) -> Result<(), CfdError> {
    let Some(patch) = plan.patches.iter().find(|patch| patch.name == name) else {
        return Err(CfdError::InvalidPlan(format!(
            "an external plan needs the fixed box patch '{name}'"
        )));
    };
    if patch.kind != kind {
        return Err(CfdError::InvalidPlan(format!(
            "box patch '{name}' must have kind {kind:?}, found {:?}",
            patch.kind
        )));
    }
    if !patch.faces.is_empty() {
        return Err(CfdError::InvalidPlan(format!(
            "box patch '{name}' is written by blockMesh and must have no part faces"
        )));
    }
    let compatible = matches!(
        (&kind, &patch.bc),
        (
            PatchKind::Inlet,
            None | Some(BcSpec::VelocityInlet { .. } | BcSpec::FarField { .. })
        ) | (
            PatchKind::Outlet,
            None | Some(BcSpec::PressureOutlet { .. } | BcSpec::FarField { .. })
        ) | (PatchKind::Symmetry, None | Some(BcSpec::FarField { .. }))
    );
    if !compatible {
        return Err(CfdError::InvalidPlan(format!(
            "box patch '{name}' ({kind:?}) carries an incompatible BC {:?}",
            patch.bc.as_ref().map(BcSpec::type_name)
        )));
    }
    Ok(())
}

// ---------------------------------------------------------------------------
// plan_case helpers
// ---------------------------------------------------------------------------

/// Builds an `InvalidCase` error carrying the case-file path (contracts §17
/// convention: errors name the offending file/entry).
fn invalid_case(loaded: &LoadedCase, message: impl AsRef<str>) -> CfdError {
    CfdError::InvalidCase(format!("{}: {}", loaded.path.display(), message.as_ref()))
}

/// Validates the unique inlet BC carries the positive temperature [K]
/// required by the compressible field set (`rhoSimpleFoam`/`rhoPimpleFoam`),
/// naming the case path and `bc[i].temperature` entry.
fn validate_inlet_temperature(
    loaded: &LoadedCase,
    inlet_bc: &BcSpec,
    index: usize,
) -> Result<(), CfdError> {
    let path = format!("bc[{index}].temperature");
    match inlet_bc {
        BcSpec::VelocityInlet { temperature, .. } | BcSpec::MassFlowInlet { temperature, .. } => {
            let Some(value) = temperature else {
                return Err(invalid_case(
                    loaded,
                    format!(
                        "{path}: compressible flow requires an inlet temperature [K] on the \
                         single inlet BC; set {path} on the '{}' BC",
                        inlet_bc.type_name()
                    ),
                ));
            };
            if !(value.is_finite() && *value > 0.0) {
                return Err(invalid_case(
                    loaded,
                    format!("{path} = {value} must be finite and > 0 [K]"),
                ));
            }
            Ok(())
        }
        BcSpec::FarField { temperature, .. } => {
            if !(temperature.is_finite() && *temperature > 0.0) {
                return Err(invalid_case(
                    loaded,
                    format!("{path} = {temperature} must be finite and > 0 [K]"),
                ));
            }
            Ok(())
        }
        // `plan_case` selects the inlet from these three variants only.
        _ => Ok(()),
    }
}

/// Where a point lies relative to the closed part boundary shell used by
/// internal flow (decision D11: the fluid is inside the shell).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum PointInShell {
    /// Strictly inside the closed surface (odd parity on an unambiguous ray).
    Inside,
    /// Outside the closed surface (even parity, or outside the bounding box).
    Outside,
    /// On a surface triangle (or within the on-surface tolerance of one).
    OnSurface,
    /// The shell is missing/degenerate or every test ray grazed an edge or
    /// vertex, so parity could not be determined reliably.
    Indeterminate,
}

/// Barycentric edge/vertex grazing tolerance for the parity point-in-shell
/// ray cast.
const PARITY_BARY_TOLERANCE: f64 = 1.0e-9;
/// Fraction of the geometry bounding-box diagonal used for the bounding-box
/// margin and the on-surface distance tolerance.
const PARITY_DISTANCE_TOLERANCE: f64 = 1.0e-9;

/// Fixed oblique, non-axis-aligned ray directions for the parity cast;
/// components are arbitrary irrational-like values so the rays avoid the
/// edges and vertices of axis-aligned boxes (e.g. a cube centre ray along
/// `(1, 1, 1)` would hit a cube vertex).
const PARITY_RAY_DIRECTIONS: [[f64; 3]; 3] = [
    [0.8313, 0.4617, 0.3121],
    [-0.3712, 0.8421, 0.3907],
    [0.2379, -0.4781, 0.8463],
];

/// Classifies `point` against the closed part boundary shell by odd/even
/// ray-triangle parity (Möller–Trumbore) over every triangulated
/// [`GeometryModel`] face.
///
/// The fluid is assumed to be inside the closed shell (decision D11: internal
/// flow needs a closed cavity). Three fixed oblique rays are cast; a ray that
/// grazes a triangle edge/vertex (barycentric within
/// [`PARITY_BARY_TOLERANCE`]) is discarded and the next direction tried. An
/// intersection within `PARITY_DISTANCE_TOLERANCE × bbox diagonal` of
/// `point` reports [`PointInShell::OnSurface`], and points outside the
/// bounding box by that margin are immediately outside.
///
/// Limitation: open, duplicated or self-intersecting surfaces can perturb
/// parity (they are classified outside or indeterminate, never accepted);
/// all three rays grazing edges/vertices yields indeterminate rather than a
/// guess, and callers reject both.
fn point_in_closed_surface(geometry: &GeometryModel, point: Vec3) -> PointInShell {
    if !point.iter().all(|component| component.is_finite()) {
        return PointInShell::Indeterminate;
    }
    let diagonal = geometry.bbox.diagonal();
    if !(diagonal.is_finite() && diagonal > 0.0) {
        return PointInShell::Indeterminate;
    }
    let distance_tolerance = diagonal * PARITY_DISTANCE_TOLERANCE;
    for (axis, &component) in point.iter().enumerate() {
        if component < geometry.bbox.min[axis] - distance_tolerance
            || component > geometry.bbox.max[axis] + distance_tolerance
        {
            return PointInShell::Outside;
        }
    }

    let mut saw_surface_hit = false;
    for raw_direction in PARITY_RAY_DIRECTIONS {
        let Some(direction) = normalize(raw_direction) else {
            continue;
        };
        let mut crossings = 0usize;
        let mut ambiguous = false;
        for face in &geometry.faces {
            for triangle in &face.triangles {
                let (Some(&v0), Some(&v1), Some(&v2)) = (
                    face.positions.get(triangle[0] as usize),
                    face.positions.get(triangle[1] as usize),
                    face.positions.get(triangle[2] as usize),
                ) else {
                    continue;
                };
                let Some(hit) = ray_triangle_intersection(point, direction, v0, v1, v2) else {
                    continue;
                };
                let on_triangle = hit.u >= -PARITY_BARY_TOLERANCE
                    && hit.u <= 1.0 + PARITY_BARY_TOLERANCE
                    && hit.v >= -PARITY_BARY_TOLERANCE
                    && hit.v <= 1.0 + PARITY_BARY_TOLERANCE
                    && hit.u + hit.v >= -PARITY_BARY_TOLERANCE
                    && hit.u + hit.v <= 1.0 + PARITY_BARY_TOLERANCE;
                if !on_triangle || hit.t < -distance_tolerance {
                    continue;
                }
                if hit.t <= distance_tolerance {
                    saw_surface_hit = true;
                    ambiguous = true;
                    continue;
                }
                if hit.u <= PARITY_BARY_TOLERANCE
                    || hit.v <= PARITY_BARY_TOLERANCE
                    || hit.u + hit.v >= 1.0 - PARITY_BARY_TOLERANCE
                {
                    ambiguous = true;
                    continue;
                }
                crossings += 1;
            }
        }
        if !ambiguous {
            return if crossings % 2 == 1 {
                PointInShell::Inside
            } else {
                PointInShell::Outside
            };
        }
    }
    if saw_surface_hit {
        PointInShell::OnSurface
    } else {
        PointInShell::Indeterminate
    }
}

/// One Möller–Trumbore ray-triangle intersection, in ray parameter `t` and
/// triangle barycentrics `(u, v)` (third barycentric is `1 - u - v`); `dir`
/// must be a unit vector.
struct RayTriangleHit {
    t: f64,
    u: f64,
    v: f64,
}

/// Intersects the ray `origin + t·dir` with the triangle `(v0, v1, v2)`
/// using the Möller–Trumbore algorithm; returns `None` when the ray is
/// parallel to the triangle plane (or the triangle is degenerate) or the
/// intersection is non-finite.
fn ray_triangle_intersection(
    origin: Vec3,
    dir: Vec3,
    v0: Vec3,
    v1: Vec3,
    v2: Vec3,
) -> Option<RayTriangleHit> {
    let edge1 = sub(v1, v0);
    let edge2 = sub(v2, v0);
    let normal_length = norm(cross(edge1, edge2));
    if !(normal_length.is_finite() && normal_length > 0.0) {
        return None;
    }
    let pvec = cross(dir, edge2);
    let det = dot(edge1, pvec);
    if !det.is_finite() || det.abs() <= 1.0e-12 * normal_length {
        return None;
    }
    let inv_det = 1.0 / det;
    let tvec = sub(origin, v0);
    let u = dot(tvec, pvec) * inv_det;
    let qvec = cross(tvec, edge1);
    let v = dot(dir, qvec) * inv_det;
    let t = dot(edge2, qvec) * inv_det;
    if !(u.is_finite() && v.is_finite() && t.is_finite()) {
        return None;
    }
    Some(RayTriangleHit { t, u, v })
}

/// Validates the geometry bounding box the plan derives its defaults from.
fn validate_bbox(loaded: &LoadedCase, bbox: &Aabb) -> Result<(), CfdError> {
    for axis in 0..3 {
        if !(bbox.min[axis].is_finite() && bbox.max[axis].is_finite()) {
            return Err(invalid_case(
                loaded,
                format!(
                    "geometry bounding box on axis {axis} is not finite ({:?}..{:?})",
                    bbox.min, bbox.max
                ),
            ));
        }
        if bbox.min[axis] > bbox.max[axis] {
            return Err(invalid_case(
                loaded,
                format!(
                    "geometry bounding box is inverted on axis {axis}: min {} > max {}",
                    bbox.min[axis], bbox.max[axis]
                ),
            ));
        }
    }
    Ok(())
}

/// Returns whether `bc` is one of the CFD boundary-condition variants.
fn is_cfd_bc(bc: &BcSpec) -> bool {
    matches!(
        bc,
        BcSpec::VelocityInlet { .. }
            | BcSpec::MassFlowInlet { .. }
            | BcSpec::PressureOutlet { .. }
            | BcSpec::Wall { .. }
            | BcSpec::Slip { .. }
            | BcSpec::Symmetry { .. }
            | BcSpec::FarField { .. }
    )
}

/// Maps a CFD BC variant to its surface patch kind.
fn patch_kind_for_bc(
    loaded: &LoadedCase,
    index: usize,
    bc: &BcSpec,
) -> Result<PatchKind, CfdError> {
    match bc {
        BcSpec::VelocityInlet { .. } | BcSpec::MassFlowInlet { .. } => Ok(PatchKind::Inlet),
        BcSpec::PressureOutlet { .. } => Ok(PatchKind::Outlet),
        BcSpec::Wall { .. } => Ok(PatchKind::Wall),
        BcSpec::Slip { .. } => Ok(PatchKind::Slip),
        BcSpec::Symmetry { .. } => Ok(PatchKind::Symmetry),
        BcSpec::FarField { .. } => Ok(PatchKind::FarField),
        other => Err(invalid_case(
            loaded,
            format!(
                "bc[{index}]: '{}' is not a CFD boundary condition",
                other.type_name()
            ),
        )),
    }
}

/// Builds the final patch list of the plan (contracts §13 patch naming).
fn build_patches(
    loaded: &LoadedCase,
    geometry: &GeometryModel,
    flow: FlowType,
) -> Result<Vec<PatchPlan>, CfdError> {
    let case = &loaded.case;
    let internal = flow == FlowType::Internal;
    let geometry_ids: BTreeSet<EntityTag> = geometry.faces.iter().map(|face| face.id).collect();

    let mut inlet_slot: Option<(BcSpec, usize)> = None;
    let mut outlet_slot: Option<(BcSpec, usize)> = None;
    let mut sides_slot: Option<(BcSpec, usize)> = None;
    let mut referenced: Vec<String> = Vec::new();
    let mut owners: BTreeMap<EntityTag, String> = BTreeMap::new();
    let mut group_patches: Vec<PatchPlan> = Vec::new();

    for (index, bc) in case.bcs.iter().enumerate() {
        if !is_cfd_bc(bc) {
            continue;
        }
        match bc.group() {
            Some(group) => {
                if internal {
                    if matches!(group, "background" | "walls") {
                        return Err(invalid_case(
                            loaded,
                            format!(
                                "bc[{index}].group: group '{group}' collides with a reserved \
                                 internal patch name"
                            ),
                        ));
                    }
                } else if matches!(group, "inlet" | "outlet" | "sides" | "part" | "walls") {
                    // `walls` is reserved too: snappy's leftover-face logic
                    // maps the ungrouped external surface by name, and a
                    // user group named `walls` would silently merge the
                    // ungrouped faces into it (wrong refinement, patch
                    // mismatch against `0/`).
                    return Err(invalid_case(
                        loaded,
                        format!(
                            "bc[{index}].group: group '{group}' collides with a reserved \
                             external patch name"
                        ),
                    ));
                }
                if referenced.iter().any(|existing| existing == group) {
                    return Err(invalid_case(
                        loaded,
                        format!(
                            "bc[{index}].group: group '{group}' is referenced by more than \
                             one CFD BC"
                        ),
                    ));
                }
                let Some(def) = case.groups.get(group) else {
                    return Err(invalid_case(
                        loaded,
                        format!("bc[{index}].group: unknown group '{group}'"),
                    ));
                };
                if def.faces.is_empty() {
                    return Err(invalid_case(
                        loaded,
                        format!("bc[{index}].group: group '{group}' selects no faces"),
                    ));
                }
                for &tag in &def.faces {
                    if !geometry_ids.contains(&tag) {
                        return Err(invalid_case(
                            loaded,
                            format!(
                                "bc[{index}].group: group '{group}' references face {tag} \
                                 which is not in the geometry"
                            ),
                        ));
                    }
                }
                let faces = faces_of_group(def, geometry);
                if faces.is_empty() {
                    return Err(invalid_case(
                        loaded,
                        format!("bc[{index}].group: group '{group}' selects no geometry faces"),
                    ));
                }
                for &tag in &faces {
                    if let Some(first) = owners.get(&tag)
                        && first != group
                    {
                        return Err(CfdError::AmbiguousPatch {
                            face: tag,
                            first: first.clone(),
                            second: group.to_owned(),
                        });
                    }
                }
                for &tag in &faces {
                    owners.insert(tag, group.to_owned());
                }
                referenced.push(group.to_owned());
                let kind = patch_kind_for_bc(loaded, index, bc)?;
                group_patches.push(PatchPlan {
                    name: group.to_owned(),
                    kind,
                    faces,
                    bc: Some(bc.clone()),
                });
            }
            None => {
                if internal {
                    return Err(invalid_case(
                        loaded,
                        format!(
                            "bc[{index}].group: internal flow requires a group on '{}' BCs \
                             (external flow may omit it)",
                            bc.type_name()
                        ),
                    ));
                }
                match bc {
                    BcSpec::VelocityInlet { .. } => {
                        assign_box_slot(loaded, &mut inlet_slot, "inlet", bc, index)?
                    }
                    BcSpec::PressureOutlet { .. } => {
                        assign_box_slot(loaded, &mut outlet_slot, "outlet", bc, index)?
                    }
                    BcSpec::FarField { .. } => {
                        assign_box_slot(loaded, &mut inlet_slot, "inlet", bc, index)?;
                        assign_box_slot(loaded, &mut outlet_slot, "outlet", bc, index)?;
                        assign_box_slot(loaded, &mut sides_slot, "sides", bc, index)?;
                    }
                    other => {
                        return Err(invalid_case(
                            loaded,
                            format!(
                                "bc[{index}].group: BC '{}' requires a group",
                                other.type_name()
                            ),
                        ));
                    }
                }
            }
        }
    }

    let mut patches = Vec::new();
    if internal {
        patches.push(PatchPlan {
            name: "background".to_owned(),
            kind: PatchKind::Background,
            faces: Vec::new(),
            bc: None,
        });
    } else {
        patches.push(PatchPlan {
            name: "inlet".to_owned(),
            kind: PatchKind::Inlet,
            faces: Vec::new(),
            bc: inlet_slot.map(|(bc, _)| bc),
        });
        patches.push(PatchPlan {
            name: "outlet".to_owned(),
            kind: PatchKind::Outlet,
            faces: Vec::new(),
            bc: outlet_slot.map(|(bc, _)| bc),
        });
        patches.push(PatchPlan {
            name: "sides".to_owned(),
            kind: PatchKind::Symmetry,
            faces: Vec::new(),
            bc: sides_slot.map(|(bc, _)| bc),
        });
    }
    patches.extend(group_patches);

    let leftover: Vec<EntityTag> = geometry
        .faces
        .iter()
        .filter(|face| !owners.contains_key(&face.id))
        .map(|face| face.id)
        .collect();
    if !leftover.is_empty() {
        patches.push(PatchPlan {
            name: if internal { "walls" } else { "part" }.to_owned(),
            kind: PatchKind::Wall,
            faces: leftover,
            bc: None,
        });
    }
    Ok(patches)
}

/// The geometry face tags selected by `def`, in geometry face order.
fn faces_of_group(def: &GroupDef, geometry: &GeometryModel) -> Vec<EntityTag> {
    let selected: BTreeSet<EntityTag> = def.faces.iter().copied().collect();
    geometry
        .faces
        .iter()
        .filter(|face| selected.contains(&face.id))
        .map(|face| face.id)
        .collect()
}

/// Assigns a group-less external BC to one of the blockMesh box patches,
/// rejecting two BCs fighting over the same box patch.
fn assign_box_slot(
    loaded: &LoadedCase,
    slot: &mut Option<(BcSpec, usize)>,
    patch_name: &str,
    bc: &BcSpec,
    index: usize,
) -> Result<(), CfdError> {
    if let Some((existing, existing_index)) = slot {
        return Err(invalid_case(
            loaded,
            format!(
                "bc[{index}]: BC '{}' targets box patch '{patch_name}' which is already \
                 driven by bc[{existing_index}] (BC '{}')",
                bc.type_name(),
                existing.type_name()
            ),
        ));
    }
    *slot = Some((bc.clone(), index));
    Ok(())
}

/// Normalises the external inlet velocity into an axis-aligned unit vector
/// (decision D11); tiny non-dominant components (≤ 1e-6 of the dominant one)
/// are snapped to zero.
fn external_flow_direction(
    loaded: &LoadedCase,
    inlet_bc: &BcSpec,
    index: usize,
) -> Result<Vec3, CfdError> {
    let velocity = match inlet_bc {
        BcSpec::VelocityInlet { velocity, .. } | BcSpec::FarField { velocity, .. } => *velocity,
        BcSpec::MassFlowInlet { .. } => {
            return Err(invalid_case(
                loaded,
                format!(
                    "bc[{index}].velocity: external flow needs a velocity_inlet or far_field \
                     inlet to fix the flow direction; mass_flow_inlet has no direction"
                ),
            ));
        }
        other => {
            return Err(invalid_case(
                loaded,
                format!(
                    "bc[{index}]: '{}' cannot fix the external flow direction",
                    other.type_name()
                ),
            ));
        }
    };
    let path = format!("bc[{index}].velocity");
    if !velocity.iter().all(|component| component.is_finite()) {
        return Err(invalid_case(
            loaded,
            format!("{path}: velocity {velocity:?} contains a non-finite component"),
        ));
    }
    let (axis, &largest) = velocity
        .iter()
        .enumerate()
        .max_by(|(_, a), (_, b)| a.abs().total_cmp(&b.abs()))
        .unwrap_or((0, &0.0));
    if largest == 0.0 {
        return Err(invalid_case(
            loaded,
            format!(
                "{path}: velocity {velocity:?} is zero; external flow must point along ±x, \
                 ±y or ±z (decision D11)"
            ),
        ));
    }
    for (candidate, &component) in velocity.iter().enumerate() {
        if candidate != axis && component.abs() > 1.0e-6 * largest.abs() {
            return Err(invalid_case(
                loaded,
                format!(
                    "{path}: velocity {velocity:?} is not parallel to a principal axis \
                     (x, y or z); external flow must point along ±x, ±y or ±z (decision D11)"
                ),
            ));
        }
    }
    let mut direction = [0.0; 3];
    direction[axis] = if largest >= 0.0 { 1.0 } else { -1.0 };
    Ok(direction)
}

/// The reference/drag direction of an internal-flow plan: the inlet velocity
/// unit vector when the inlet BC has one, else the canonical `+x` fallback
/// (an internal `mass_flow_inlet` carries no direction of its own).
fn internal_reference_direction(
    loaded: &LoadedCase,
    inlet_bc: &BcSpec,
    index: usize,
) -> Result<Vec3, CfdError> {
    match inlet_bc {
        BcSpec::VelocityInlet { velocity, .. } | BcSpec::FarField { velocity, .. } => {
            if !velocity.iter().all(|component| component.is_finite()) {
                return Err(invalid_case(
                    loaded,
                    format!(
                        "bc[{index}].velocity: velocity {velocity:?} contains a non-finite \
                         component"
                    ),
                ));
            }
            normalize(*velocity).ok_or_else(|| {
                invalid_case(
                    loaded,
                    format!(
                        "bc[{index}].velocity: velocity {velocity:?} is zero; cannot derive \
                         the reference direction"
                    ),
                )
            })
        }
        _ => Ok([1.0, 0.0, 0.0]),
    }
}

/// External background box: the part bounding box padded along the flow axis
/// (`upstream` on the inflow side, `downstream` on the outflow side) and by
/// `lateral` on the four lateral sides.
fn padded_domain(
    loaded: &LoadedCase,
    bbox: &Aabb,
    flow_direction: Vec3,
    spec: &fema_core::case::DomainSpec,
) -> Result<Aabb, CfdError> {
    for (key, value) in [
        ("upstream", spec.upstream),
        ("downstream", spec.downstream),
        ("lateral", spec.lateral),
    ] {
        if !(value.is_finite() && value > 0.0) {
            return Err(invalid_case(
                loaded,
                format!("cfd.domain.{key} = {value} must be finite and > 0"),
            ));
        }
    }
    let Some((axis, sign)) = axis_and_sign(flow_direction) else {
        return Err(invalid_case(
            loaded,
            "cfd.domain: flow_direction has no axis-aligned component",
        ));
    };
    let mut domain = *bbox;
    for i in 0..3 {
        if i == axis {
            if sign > 0 {
                domain.min[i] -= spec.upstream;
                domain.max[i] += spec.downstream;
            } else {
                domain.min[i] -= spec.downstream;
                domain.max[i] += spec.upstream;
            }
        } else {
            domain.min[i] -= spec.lateral;
            domain.max[i] += spec.lateral;
        }
    }
    Ok(domain)
}

/// The dominant axis (0 = x, 1 = y, 2 = z) and sign (+1 / -1) of an
/// axis-aligned direction.
fn axis_and_sign(direction: Vec3) -> Option<(usize, i64)> {
    let (axis, &value) = direction
        .iter()
        .enumerate()
        .max_by(|(_, a), (_, b)| a.abs().total_cmp(&b.abs()))?;
    if !(value.is_finite() && value != 0.0) {
        return None;
    }
    Some((axis, if value > 0.0 { 1 } else { -1 }))
}

/// Bounding-box centre.
fn bbox_center(bbox: &Aabb) -> Vec3 {
    [
        (bbox.min[0] + bbox.max[0]) / 2.0,
        (bbox.min[1] + bbox.max[1]) / 2.0,
        (bbox.min[2] + bbox.max[2]) / 2.0,
    ]
}

/// Area of the bounding-box projection onto the plane normal to `direction`
/// (exact for axis-aligned directions: the product of the two extents normal
/// to the flow; general formula for an arbitrary unit vector).
fn projected_bbox_area(bbox: &Aabb, direction: Vec3) -> f64 {
    let extent = bbox.size();
    direction[0].abs() * extent[1] * extent[2]
        + direction[1].abs() * extent[0] * extent[2]
        + direction[2].abs() * extent[0] * extent[1]
}

/// Width of the bounding box along `direction`: for an axis-aligned direction
/// the bbox extent along the flow axis; general formula for a unit vector.
fn projected_bbox_extent(bbox: &Aabb, direction: Vec3) -> f64 {
    let extent = bbox.size();
    extent[0] * direction[0].abs() + extent[1] * direction[1].abs() + extent[2] * direction[2].abs()
}

/// Resolves the force-coefficient reference quantities (contracts §13).
fn resolve_reference(
    loaded: &LoadedCase,
    geometry: &GeometryModel,
    spec: Option<&ReferenceSpec>,
    fluid: &FluidProperties,
    direction: Vec3,
    inlet_bc: &BcSpec,
    inlet_index: usize,
) -> Result<ResolvedReference, CfdError> {
    let center = match spec.and_then(|spec| spec.center) {
        Some(center) => {
            if !center.iter().all(|component| component.is_finite()) {
                return Err(invalid_case(
                    loaded,
                    format!("cfd.reference.center = {center:?} must be finite"),
                ));
            }
            center
        }
        None => bbox_center(&geometry.bbox),
    };
    let drag_dir = direction;
    let lift_dir = match spec.and_then(|spec| spec.lift_direction) {
        Some(lift) => {
            if !lift.iter().all(|component| component.is_finite()) {
                return Err(invalid_case(
                    loaded,
                    format!("cfd.reference.lift_direction = {lift:?} must be finite"),
                ));
            }
            normalize(lift).ok_or_else(|| {
                invalid_case(
                    loaded,
                    "cfd.reference.lift_direction = [0, 0, 0] must be non-zero",
                )
            })?
        }
        None => {
            // Default +z, or +y when the flow is parallel to z (contracts
            // §13); projected orthogonal to the drag direction so a generic
            // internal-flow direction still yields an orthonormal frame.
            let candidate = if drag_dir[2].abs() > 0.999_999 {
                [0.0, 1.0, 0.0]
            } else {
                [0.0, 0.0, 1.0]
            };
            let orthogonal = sub(candidate, scale(drag_dir, dot(candidate, drag_dir)));
            normalize(orthogonal).ok_or_else(|| {
                invalid_case(
                    loaded,
                    "cannot derive a default lift direction orthogonal to the flow; set \
                     cfd.reference.lift_direction",
                )
            })?
        }
    };
    let pitch_axis = normalize(cross(lift_dir, drag_dir)).ok_or_else(|| {
        invalid_case(
            loaded,
            "cfd.reference.lift_direction is parallel to the flow direction; lift must be \
             perpendicular to the drag/flow direction",
        )
    })?;

    let area = match spec.and_then(|spec| spec.area) {
        Some(area) => positive_reference(loaded, "cfd.reference.area", area)?,
        None => {
            let derived = projected_bbox_area(&geometry.bbox, drag_dir);
            if !(derived.is_finite() && derived > 0.0) {
                return Err(invalid_case(
                    loaded,
                    format!(
                        "cannot derive the reference area from the bounding box (extent \
                         {:?}) normal to the flow direction {drag_dir:?}; set \
                         cfd.reference.area",
                        geometry.bbox.size()
                    ),
                ));
            }
            derived
        }
    };
    let length = match spec.and_then(|spec| spec.length) {
        Some(length) => positive_reference(loaded, "cfd.reference.length", length)?,
        None => {
            let derived = projected_bbox_extent(&geometry.bbox, drag_dir);
            if !(derived.is_finite() && derived > 0.0) {
                return Err(invalid_case(
                    loaded,
                    format!(
                        "cannot derive the reference length from the bounding box (extent \
                         {:?}) along the flow direction {drag_dir:?}; set \
                         cfd.reference.length",
                        geometry.bbox.size()
                    ),
                ));
            }
            derived
        }
    };
    let velocity = match spec.and_then(|spec| spec.velocity) {
        Some(velocity) => positive_reference(loaded, "cfd.reference.velocity", velocity)?,
        None => inlet_velocity_magnitude(loaded, geometry, inlet_bc, inlet_index, fluid.rho)?,
    };
    let p_ref = match spec.and_then(|spec| spec.pressure) {
        Some(pressure) => positive_reference(loaded, "cfd.reference.pressure", pressure)?,
        None => DEFAULT_P_REFERENCE_PRESSURE,
    };
    Ok(ResolvedReference {
        area,
        length,
        velocity,
        center,
        drag_dir,
        lift_dir,
        pitch_axis,
        rho: fluid.rho,
        p_ref,
    })
}

/// Validates an explicit positive reference quantity from `[cfd.reference]`.
fn positive_reference(loaded: &LoadedCase, path: &str, value: f64) -> Result<f64, CfdError> {
    if value.is_finite() && value > 0.0 {
        Ok(value)
    } else {
        Err(invalid_case(
            loaded,
            format!("{path} = {value} must be finite and > 0"),
        ))
    }
}

/// Derives the reference velocity [m/s] from the inlet BC: the inlet velocity
/// magnitude, or for an internal `mass_flow_inlet` from `m_dot / (rho · A)`
/// over the inlet group's faces.
fn inlet_velocity_magnitude(
    loaded: &LoadedCase,
    geometry: &GeometryModel,
    inlet_bc: &BcSpec,
    index: usize,
    rho: f64,
) -> Result<f64, CfdError> {
    match inlet_bc {
        BcSpec::VelocityInlet { velocity, .. } | BcSpec::FarField { velocity, .. } => {
            let speed = norm(*velocity);
            if !(speed.is_finite() && speed > 0.0) {
                return Err(invalid_case(
                    loaded,
                    format!(
                        "cannot derive the reference velocity from bc[{index}].velocity \
                         {velocity:?}; set cfd.reference.velocity"
                    ),
                ));
            }
            Ok(speed)
        }
        BcSpec::MassFlowInlet {
            group, mass_flow, ..
        } => {
            if !(mass_flow.is_finite() && *mass_flow > 0.0) {
                return Err(invalid_case(
                    loaded,
                    format!("bc[{index}].mass_flow = {mass_flow} must be finite and > 0"),
                ));
            }
            let Some(def) = loaded.case.groups.get(group) else {
                return Err(invalid_case(
                    loaded,
                    format!("bc[{index}].group: unknown group '{group}'"),
                ));
            };
            let selected: BTreeSet<EntityTag> = def.faces.iter().copied().collect();
            let area: f64 = geometry
                .faces
                .iter()
                .filter(|face| selected.contains(&face.id))
                .map(|face| face.area)
                .sum();
            if !(area.is_finite() && area > 0.0) {
                return Err(invalid_case(
                    loaded,
                    format!(
                        "cannot derive the reference velocity from bc[{index}].mass_flow: \
                         group '{group}' has no surface area in the geometry; set \
                         cfd.reference.velocity"
                    ),
                ));
            }
            let velocity = mass_flow / (rho * area);
            if !(velocity.is_finite() && velocity > 0.0) {
                return Err(invalid_case(
                    loaded,
                    format!(
                        "derived reference velocity {velocity} from bc[{index}].mass_flow is \
                         not finite and positive"
                    ),
                ));
            }
            Ok(velocity)
        }
        other => Err(invalid_case(
            loaded,
            format!(
                "bc[{index}]: cannot derive the reference velocity from a '{}' BC; set \
                 cfd.reference.velocity",
                other.type_name()
            ),
        )),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use fema_core::case::Case;
    use fema_geometry::model::GeoFace;
    use std::path::PathBuf;

    /// Unit-cube geometry: six faces with ids 1..=6 and area 1 (the same
    /// fixture shape as `run.rs`).
    fn cube_geometry() -> GeometryModel {
        let corners: [Vec3; 8] = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 1.0],
            [1.0, 1.0, 1.0],
            [0.0, 1.0, 1.0],
        ];
        let quads: [(u32, [usize; 4]); 6] = [
            (1, [0, 3, 2, 1]),
            (2, [4, 5, 6, 7]),
            (3, [0, 1, 5, 4]),
            (4, [2, 3, 7, 6]),
            (5, [0, 4, 7, 3]),
            (6, [1, 2, 6, 5]),
        ];
        let faces = quads
            .into_iter()
            .map(|(id, ids)| GeoFace {
                id,
                area: 1.0,
                positions: ids.iter().map(|&index| corners[index]).collect(),
                triangles: vec![[0, 1, 2], [0, 2, 3]],
                adjacent_volumes: vec![1],
            })
            .collect();
        GeometryModel {
            source: PathBuf::from("geometry.stl"),
            bbox: Aabb {
                min: [0.0, 0.0, 0.0],
                max: [1.0, 1.0, 1.0],
            },
            faces,
            volumes: vec![1],
            edges: Vec::new(),
            vertices: Vec::new(),
        }
    }

    fn loaded(toml: &str) -> LoadedCase {
        LoadedCase {
            case: Case::from_toml_str(toml).expect("the test case TOML must parse"),
            path: PathBuf::from("cases/test.toml"),
            dir: PathBuf::from("cases"),
        }
    }

    const EXTERNAL_TOML: &str = r#"
[case]
name = "plan_test"
analysis = "cfd.incompressible.steady"

[geometry]
file = "part.step"

[groups]
body = { faces = [1, 2] }
spoiler = { faces = [3] }

[cfd]
type = "external"
fluid = "air"
turbulence = "kOmegaSST"

[cfd.domain]
upstream = 1.0
downstream = 2.0
lateral = 1.0

[cfd.mesh]
background_size = 0.1
surface_level = [2, 3]

[[bc]]
type = "velocity_inlet"
velocity = [10.0, 0.0, 0.0]

[[bc]]
type = "pressure_outlet"
pressure = 0.0

[[bc]]
type = "wall"
group = "body"

[[bc]]
type = "symmetry"
group = "spoiler"
"#;

    const INTERNAL_TOML: &str = r#"
[case]
name = "internal_test"
analysis = "cfd.incompressible.steady"

[geometry]
file = "part.step"

[groups]
inlet_face = { faces = [1, 2] }
outlet_face = { faces = [3] }

[cfd]
type = "internal"
fluid = "air"
turbulence = "kEpsilon"
location_in_mesh = [0.5, 0.5, 0.5]

[cfd.mesh]
background_size = 0.25
surface_level = [1, 2]

[[bc]]
type = "velocity_inlet"
group = "inlet_face"
velocity = [2.0, 0.0, 0.0]

[[bc]]
type = "pressure_outlet"
group = "outlet_face"
pressure = 0.0
"#;

    fn patch<'a>(plan: &'a CfdPlan, name: &str) -> &'a PatchPlan {
        plan.patches
            .iter()
            .find(|patch| patch.name == name)
            .unwrap_or_else(|| panic!("patch '{name}' is missing"))
    }

    // --- external plan -------------------------------------------------------

    #[test]
    fn external_plan_derives_domain_patches_reference_and_location() {
        let loaded = loaded(EXTERNAL_TOML);
        let plan = plan_case(&loaded, &cube_geometry()).expect("external plan");
        assert_eq!(plan.solver, "simpleFoam");
        assert!(!plan.compressible && !plan.transient);
        assert_eq!(plan.flow_direction, [1.0, 0.0, 0.0]);
        assert_eq!(
            plan.domain,
            Aabb {
                min: [-1.0, -1.0, -1.0],
                max: [3.0, 2.0, 2.0],
            }
        );
        assert_eq!(plan.cells, [40, 30, 30]);
        assert_eq!(
            plan.patches
                .iter()
                .map(|patch| (patch.name.as_str(), patch.kind, patch.faces.clone()))
                .collect::<Vec<_>>(),
            vec![
                ("inlet", PatchKind::Inlet, vec![]),
                ("outlet", PatchKind::Outlet, vec![]),
                ("sides", PatchKind::Symmetry, vec![]),
                ("body", PatchKind::Wall, vec![1, 2]),
                ("spoiler", PatchKind::Symmetry, vec![3]),
                ("part", PatchKind::Wall, vec![4, 5, 6]),
            ]
        );
        assert!(matches!(
            patch(&plan, "inlet").bc,
            Some(BcSpec::VelocityInlet { .. })
        ));
        assert!(matches!(
            patch(&plan, "outlet").bc,
            Some(BcSpec::PressureOutlet { .. })
        ));
        assert!(patch(&plan, "sides").bc.is_none());
        assert!(matches!(patch(&plan, "body").bc, Some(BcSpec::Wall { .. })));
        assert!(matches!(
            patch(&plan, "spoiler").bc,
            Some(BcSpec::Symmetry { .. })
        ));
        assert!(patch(&plan, "part").bc.is_none());
        assert_eq!(plan.turbulence, TurbulenceModel::KOmegaSst);
        assert_eq!(plan.fluid.name, "air");
        assert!((plan.fluid.rho - 1.2).abs() < 1e-12);
        let reference = &plan.reference;
        assert!(
            (reference.area - 1.0).abs() < 1e-12,
            "projected bbox area y*z"
        );
        assert!((reference.length - 1.0).abs() < 1e-12);
        assert!((reference.velocity - 10.0).abs() < 1e-12);
        assert_eq!(reference.center, [0.5, 0.5, 0.5]);
        assert_eq!(reference.drag_dir, [1.0, 0.0, 0.0]);
        assert_eq!(reference.lift_dir, [0.0, 0.0, 1.0]);
        assert_eq!(reference.pitch_axis, [0.0, 1.0, 0.0]);
        assert!((reference.rho - 1.2).abs() < 1e-12);
        assert!((reference.p_ref - 101_325.0).abs() < 1e-9);
        assert_eq!(plan.location_in_mesh, [2.0, 0.5, 0.5]);
        assert_eq!(plan.processes, 1);
        validate_patch_consistency(&plan).expect("plan is consistent");
    }

    #[test]
    fn explicit_reference_and_processes_override_the_defaults() {
        let toml = EXTERNAL_TOML.replacen(
            "[[bc]]",
            "[cfd.reference]\narea = 2.0\nlength = 3.0\nvelocity = 4.0\ncenter = [0.1, 0.2, 0.3]\nlift_direction = [0.0, 1.0, 0.0]\npressure = 90000.0\n\n[solver]\nprocesses = 4\n\n[[bc]]",
            1,
        );
        let plan = plan_case(&loaded(&toml), &cube_geometry()).expect("plan");
        assert_eq!(plan.reference.area, 2.0);
        assert_eq!(plan.reference.length, 3.0);
        assert_eq!(plan.reference.velocity, 4.0);
        assert_eq!(plan.reference.center, [0.1, 0.2, 0.3]);
        assert_eq!(plan.reference.lift_dir, [0.0, 1.0, 0.0]);
        // lift × drag = y × x = −z (contracts §13 handedness).
        assert_eq!(plan.reference.pitch_axis, [0.0, 0.0, -1.0]);
        assert_eq!(plan.reference.p_ref, 90_000.0);
        assert_eq!(plan.processes, 4);
        validate_patch_consistency(&plan).expect("consistent");
    }

    #[test]
    fn negative_y_flow_pads_upstream_on_the_max_side() {
        let toml = EXTERNAL_TOML.replace("[10.0, 0.0, 0.0]", "[0.0, -5.0, 0.0]");
        let plan = plan_case(&loaded(&toml), &cube_geometry()).expect("plan");
        assert_eq!(plan.flow_direction, [0.0, -1.0, 0.0]);
        assert_eq!(
            plan.domain,
            Aabb {
                min: [-1.0, -2.0, -1.0],
                max: [2.0, 2.0, 2.0],
            }
        );
        assert_eq!(plan.cells, [30, 40, 30]);
        // Mid-way into the downstream padding (−y side), outside the part.
        assert_eq!(plan.location_in_mesh, [0.5, -1.0, 0.5]);
        // lift stays +z (flow is not parallel to z), drag is −y.
        assert_eq!(plan.reference.drag_dir, [0.0, -1.0, 0.0]);
        assert_eq!(plan.reference.lift_dir, [0.0, 0.0, 1.0]);
        // lift × drag = z × (−y) = +x.
        assert_eq!(plan.reference.pitch_axis, [1.0, 0.0, 0.0]);
        assert!((plan.reference.velocity - 5.0).abs() < 1e-12);
    }

    #[test]
    fn flow_parallel_to_z_defaults_lift_to_plus_y() {
        let toml = EXTERNAL_TOML.replace("[10.0, 0.0, 0.0]", "[0.0, 0.0, 3.0]");
        let plan = plan_case(&loaded(&toml), &cube_geometry()).expect("plan");
        assert_eq!(plan.flow_direction, [0.0, 0.0, 1.0]);
        assert_eq!(plan.reference.lift_dir, [0.0, 1.0, 0.0]);
        assert_eq!(plan.reference.pitch_axis, [1.0, 0.0, 0.0]);
    }

    #[test]
    fn non_axis_aligned_external_flow_is_rejected_with_case_path() {
        let toml = EXTERNAL_TOML.replace("[10.0, 0.0, 0.0]", "[1.0, 1.0, 0.0]");
        let error = plan_case(&loaded(&toml), &cube_geometry()).expect_err("diagonal flow");
        let message = error.to_string();
        assert!(message.contains("cases/test.toml"), "{message}");
        assert!(message.contains("bc[0].velocity"), "{message}");
        assert!(
            message.contains("not parallel to a principal axis"),
            "{message}"
        );
    }

    #[test]
    fn far_field_only_external_maps_to_inlet_outlet_and_sides() {
        let toml = EXTERNAL_TOML.replace(
            "analysis = \"cfd.incompressible.steady\"",
            "analysis = \"cfd.compressible.steady\"",
        );
        let start = toml.find("[[bc]]").expect("bc section");
        let far_field = r#"[groups]
body = { faces = [1, 2] }
spoiler = { faces = [3] }

[cfd]
type = "external"
fluid = "air"
turbulence = "kOmegaSST"

[cfd.domain]
upstream = 1.0
downstream = 2.0
lateral = 1.0

[cfd.mesh]
background_size = 0.1
surface_level = [2, 3]

[[bc]]
type = "far_field"
velocity = [10.0, 0.0, 0.0]
pressure = 1000.0
temperature = 300.0
"#;
        let prefix = &toml[..toml.find("[groups]").expect("groups")];
        let full = format!("{prefix}{far_field}");
        let plan = plan_case(&loaded(&full), &cube_geometry()).expect("far-field plan");
        assert_eq!(plan.solver, "rhoSimpleFoam");
        assert!(plan.compressible);
        assert!(matches!(
            patch(&plan, "inlet").bc,
            Some(BcSpec::FarField { .. })
        ));
        assert!(matches!(
            patch(&plan, "outlet").bc,
            Some(BcSpec::FarField { .. })
        ));
        assert!(matches!(
            patch(&plan, "sides").bc,
            Some(BcSpec::FarField { .. })
        ));
        assert_eq!(patch(&plan, "part").faces, vec![1, 2, 3, 4, 5, 6]);
        // BC pressure is gauge; p_ref stays the default operating pressure.
        assert!((plan.reference.p_ref - 101_325.0).abs() < 1e-9);
        let _ = start;
        validate_patch_consistency(&plan).expect("consistent");
    }

    // --- internal plan -------------------------------------------------------

    #[test]
    fn internal_plan_uses_user_location_and_enclosing_box() {
        let plan = plan_case(&loaded(INTERNAL_TOML), &cube_geometry()).expect("internal plan");
        assert_eq!(plan.flow_direction, [0.0, 0.0, 0.0]);
        // Bounding box padded by one background_size cell (0.25 m) per side.
        assert_eq!(
            plan.domain,
            Aabb {
                min: [-0.25, -0.25, -0.25],
                max: [1.25, 1.25, 1.25],
            }
        );
        assert_eq!(plan.cells, [6, 6, 6]);
        assert_eq!(
            plan.patches
                .iter()
                .map(|patch| (patch.name.as_str(), patch.kind, patch.faces.clone()))
                .collect::<Vec<_>>(),
            vec![
                ("background", PatchKind::Background, vec![]),
                ("inlet_face", PatchKind::Inlet, vec![1, 2]),
                ("outlet_face", PatchKind::Outlet, vec![3]),
                ("walls", PatchKind::Wall, vec![4, 5, 6]),
            ]
        );
        assert_eq!(plan.location_in_mesh, [0.5, 0.5, 0.5]);
        assert_eq!(plan.reference.drag_dir, [1.0, 0.0, 0.0]);
        assert!((plan.reference.velocity - 2.0).abs() < 1e-12);
        assert_eq!(plan.turbulence, TurbulenceModel::KEpsilon);
        validate_patch_consistency(&plan).expect("consistent");
    }

    #[test]
    fn internal_missing_location_is_rejected() {
        let toml = INTERNAL_TOML.replace("location_in_mesh = [0.5, 0.5, 0.5]\n", "");
        let error = plan_case(&loaded(&toml), &cube_geometry()).expect_err("missing location");
        let message = error.to_string();
        assert!(message.contains("cfd.location_in_mesh"), "{message}");
        assert!(message.contains("cases/test.toml"), "{message}");
    }

    #[test]
    fn internal_location_must_lie_inside_the_closed_part_cavity() {
        // Unit-cube shell, centre accepted (inside the cavity).
        let plan = plan_case(&loaded(INTERNAL_TOML), &cube_geometry()).expect("inside cavity");
        assert_eq!(plan.location_in_mesh, [0.5, 0.5, 0.5]);

        // Outside the part (x = 1.1 > 1) but inside the padded background box.
        let outside = INTERNAL_TOML.replace(
            "location_in_mesh = [0.5, 0.5, 0.5]",
            "location_in_mesh = [1.1, 0.5, 0.5]",
        );
        let error = plan_case(&loaded(&outside), &cube_geometry()).expect_err("outside cavity");
        let message = error.to_string();
        assert!(message.contains("cases/test.toml"), "{message}");
        assert!(message.contains("cfd.location_in_mesh"), "{message}");
        assert!(
            message.contains("outside the closed part cavity"),
            "{message}"
        );

        // On a face of the part shell (x = 0) is not strictly inside.
        let surface = INTERNAL_TOML.replace(
            "location_in_mesh = [0.5, 0.5, 0.5]",
            "location_in_mesh = [0.0, 0.5, 0.5]",
        );
        let error = plan_case(&loaded(&surface), &cube_geometry()).expect_err("on surface");
        let message = error.to_string();
        assert!(message.contains("cases/test.toml"), "{message}");
        assert!(message.contains("cfd.location_in_mesh"), "{message}");
        assert!(message.contains("lies on the part surface"), "{message}");
    }

    #[test]
    fn compressible_missing_inlet_temperature_names_path_and_entry() {
        let toml = EXTERNAL_TOML.replace(
            "analysis = \"cfd.incompressible.steady\"",
            "analysis = \"cfd.compressible.steady\"",
        );
        let error = plan_case(&loaded(&toml), &cube_geometry()).expect_err("missing temperature");
        let message = error.to_string();
        assert!(message.contains("cases/test.toml"), "{message}");
        assert!(message.contains("bc[0].temperature"), "{message}");
        assert!(message.contains("temperature [K]"), "{message}");
    }

    #[test]
    fn compressible_non_positive_inlet_temperature_is_rejected_with_path() {
        let toml = EXTERNAL_TOML
            .replace(
                "analysis = \"cfd.incompressible.steady\"",
                "analysis = \"cfd.compressible.steady\"",
            )
            .replace(
                "velocity = [10.0, 0.0, 0.0]",
                "velocity = [10.0, 0.0, 0.0]\ntemperature = 0.0",
            );
        let error = plan_case(&loaded(&toml), &cube_geometry()).expect_err("zero temperature");
        let message = error.to_string();
        assert!(message.contains("cases/test.toml"), "{message}");
        assert!(message.contains("bc[0].temperature"), "{message}");
        assert!(message.contains("must be finite and > 0 [K]"), "{message}");
    }

    #[test]
    fn internal_mass_flow_inlet_derives_reference_velocity_from_group_area() {
        let toml = INTERNAL_TOML
            .replace(
                "analysis = \"cfd.incompressible.steady\"",
                "analysis = \"cfd.compressible.steady\"",
            )
            .replace(
                r#"[[bc]]
type = "velocity_inlet"
group = "inlet_face"
velocity = [2.0, 0.0, 0.0]"#,
                r#"[[bc]]
type = "mass_flow_inlet"
group = "inlet_face"
mass_flow = 2.4
temperature = 300.0"#,
            );
        let plan = plan_case(&loaded(&toml), &cube_geometry()).expect("mass-flow plan");
        assert_eq!(plan.solver, "rhoSimpleFoam");
        // m_dot = 2.4 kg/s over faces 1+2 (area 2 m²), rho = 1.2 ⇒ U = 1 m/s.
        assert!((plan.reference.velocity - 1.0).abs() < 1e-12);
        // No direction on a mass-flow inlet: canonical +x reference frame.
        assert_eq!(plan.reference.drag_dir, [1.0, 0.0, 0.0]);
        validate_patch_consistency(&plan).expect("consistent");
    }

    // --- analysis kinds ------------------------------------------------------

    #[test]
    fn compressible_analyses_select_rho_solvers() {
        let steady = EXTERNAL_TOML
            .replace(
                "analysis = \"cfd.incompressible.steady\"",
                "analysis = \"cfd.compressible.steady\"",
            )
            .replace(
                "velocity = [10.0, 0.0, 0.0]",
                "velocity = [10.0, 0.0, 0.0]\ntemperature = 293.15",
            );
        let plan = plan_case(&loaded(&steady), &cube_geometry()).expect("compressible steady");
        assert_eq!(
            (plan.solver, plan.compressible, plan.transient),
            ("rhoSimpleFoam", true, false)
        );

        let transient = steady.replace(
            "analysis = \"cfd.compressible.steady\"",
            "analysis = \"cfd.compressible.transient\"",
        ) + "\n[time]\nend = 0.1\nstep = 0.01\n";
        let plan =
            plan_case(&loaded(&transient), &cube_geometry()).expect("compressible transient");
        assert_eq!(
            (plan.solver, plan.compressible, plan.transient),
            ("rhoPimpleFoam", true, true)
        );

        let incompressible_transient = EXTERNAL_TOML.replace(
            "analysis = \"cfd.incompressible.steady\"",
            "analysis = \"cfd.incompressible.transient\"",
        ) + "\n[time]\nend = 0.1\nstep = 0.01\n";
        let plan =
            plan_case(&loaded(&incompressible_transient), &cube_geometry()).expect("transient");
        assert_eq!(
            (plan.solver, plan.compressible, plan.transient),
            ("pimpleFoam", false, true)
        );
    }

    #[test]
    fn non_cfd_analysis_is_rejected_with_case_path() {
        let toml = EXTERNAL_TOML.replace(
            "analysis = \"cfd.incompressible.steady\"",
            "analysis = \"structural.static\"",
        );
        let error = plan_case(&loaded(&toml), &cube_geometry()).expect_err("not CFD");
        let message = error.to_string();
        assert!(message.contains("cases/test.toml"), "{message}");
        assert!(message.contains("not a CFD analysis"), "{message}");
    }

    // --- group / BC validation ----------------------------------------------

    #[test]
    fn unknown_group_is_rejected_with_entry_path() {
        let toml = EXTERNAL_TOML.replace("group = \"body\"", "group = \"ghost\"");
        let error = plan_case(&loaded(&toml), &cube_geometry()).expect_err("unknown group");
        let message = error.to_string();
        assert!(message.contains("cases/test.toml"), "{message}");
        assert!(message.contains("bc[2].group"), "{message}");
        assert!(message.contains("unknown group 'ghost'"), "{message}");
    }

    #[test]
    fn duplicate_group_reference_is_rejected() {
        let toml = EXTERNAL_TOML.replace("group = \"spoiler\"", "group = \"body\"");
        let error = plan_case(&loaded(&toml), &cube_geometry()).expect_err("duplicate group");
        let message = error.to_string();
        assert!(message.contains("bc[3].group"), "{message}");
        assert!(message.contains("more than one CFD BC"), "{message}");
    }

    #[test]
    fn overlapping_referenced_groups_are_ambiguous() {
        let toml = EXTERNAL_TOML.replace("spoiler = { faces = [3] }", "spoiler = { faces = [2] }");
        let error = plan_case(&loaded(&toml), &cube_geometry()).expect_err("overlap");
        assert!(
            matches!(
                error,
                CfdError::AmbiguousPatch {
                    face: 2,
                    ref first,
                    ref second,
                } if first == "body" && second == "spoiler"
            ),
            "unexpected error: {error}"
        );
    }

    #[test]
    fn reserved_group_name_is_rejected() {
        let toml = EXTERNAL_TOML
            .replace("spoiler = { faces = [3] }", "inlet = { faces = [3] }")
            .replace("group = \"spoiler\"", "group = \"inlet\"");
        let error = plan_case(&loaded(&toml), &cube_geometry()).expect_err("reserved");
        let message = error.to_string();
        assert!(message.contains("bc[3].group"), "{message}");
        assert!(
            message.contains("reserved external patch name"),
            "{message}"
        );
    }

    #[test]
    fn reserved_group_name_walls_is_rejected_for_external_flow() {
        // `walls` collides with snappy's leftover-face mapping by name — a
        // user group with that name would silently absorb the ungrouped
        // external surface.
        let toml = EXTERNAL_TOML
            .replace("spoiler = { faces = [3] }", "walls = { faces = [3] }")
            .replace("group = \"spoiler\"", "group = \"walls\"");
        let error = plan_case(&loaded(&toml), &cube_geometry()).expect_err("reserved");
        let message = error.to_string();
        assert!(message.contains("bc[3].group"), "{message}");
        assert!(
            message.contains("reserved external patch name"),
            "{message}"
        );
    }

    #[test]
    fn two_bcs_targeting_one_box_patch_conflict() {
        let toml = format!(
            "{}\n[[bc]]\ntype = \"far_field\"\nvelocity = [10.0, 0.0, 0.0]\npressure = 0.0\ntemperature = 300.0\n",
            EXTERNAL_TOML.trim_end()
        );
        let error = plan_case(&loaded(&toml), &cube_geometry()).expect_err("two inlets");
        let message = error.to_string();
        assert!(message.contains("exactly one inlet BC"), "{message}");
    }

    #[test]
    fn group_missing_from_geometry_faces_is_rejected() {
        let toml = EXTERNAL_TOML.replace("body = { faces = [1, 2] }", "body = { faces = [1, 99] }");
        let error = plan_case(&loaded(&toml), &cube_geometry()).expect_err("missing face tag");
        let message = error.to_string();
        assert!(message.contains("bc[2].group"), "{message}");
        assert!(message.contains("face 99"), "{message}");
        assert!(message.contains("not in the geometry"), "{message}");
    }

    // --- consistency helper --------------------------------------------------

    #[test]
    fn patch_consistency_rejects_inconsistent_plans() {
        let plan = plan_case(&loaded(EXTERNAL_TOML), &cube_geometry()).expect("plan");
        assert!(validate_patch_consistency(&plan).is_ok());

        let mut duplicate = plan.clone();
        duplicate.patches.last_mut().expect("part").name = "body".to_owned();
        assert!(matches!(
            validate_patch_consistency(&duplicate),
            Err(CfdError::InvalidPlan(message)) if message.contains("duplicate patch name")
        ));

        let mut renamed = plan.clone();
        renamed.patches[0].name = "inflow".to_owned();
        assert!(matches!(
            validate_patch_consistency(&renamed),
            Err(CfdError::InvalidPlan(message)) if message.contains("inlet")
        ));

        let mut wrong_kind = plan.clone();
        wrong_kind.patches[0].kind = PatchKind::Wall;
        assert!(validate_patch_consistency(&wrong_kind).is_err());

        let mut empty_surface = plan.clone();
        empty_surface
            .patches
            .iter_mut()
            .find(|patch| patch.name == "body")
            .expect("body")
            .faces
            .clear();
        assert!(matches!(
            validate_patch_consistency(&empty_surface),
            Err(CfdError::InvalidPlan(message)) if message.contains("no faces")
        ));

        let mut wrong_bc = plan.clone();
        wrong_bc
            .patches
            .iter_mut()
            .find(|patch| patch.name == "body")
            .expect("body")
            .bc = Some(BcSpec::Slip {
            group: "body".to_owned(),
        });
        assert!(validate_patch_consistency(&wrong_bc).is_err());

        let mut wrong_solver = plan.clone();
        wrong_solver.solver = "pimpleFoam";
        assert!(validate_patch_consistency(&wrong_solver).is_err());

        let mut zero_area = plan.clone();
        zero_area.reference.area = 0.0;
        assert!(validate_patch_consistency(&zero_area).is_err());

        let mut zero_processes = plan.clone();
        zero_processes.processes = 0;
        assert!(validate_patch_consistency(&zero_processes).is_err());
    }

    #[test]
    fn internal_consistency_requires_the_background_patch() {
        let plan = plan_case(&loaded(INTERNAL_TOML), &cube_geometry()).expect("internal plan");
        assert!(validate_patch_consistency(&plan).is_ok());
        // Dropping the Background patch turns the plan into an external one,
        // which lacks the fixed external box patches.
        let mut missing = plan.clone();
        missing
            .patches
            .retain(|patch| patch.kind != PatchKind::Background);
        let error = validate_patch_consistency(&missing).expect_err("missing background");
        assert!(error.to_string().contains("inlet"), "{error}");
        // Two Background patches break the internal-plan invariant.
        let mut two = plan.clone();
        two.patches.push(PatchPlan {
            name: "extra_background".to_owned(),
            kind: PatchKind::Background,
            faces: Vec::new(),
            bc: None,
        });
        let error = validate_patch_consistency(&two).expect_err("two backgrounds");
        assert!(
            error.to_string().contains("Background"),
            "unexpected error: {error}"
        );
    }
}
