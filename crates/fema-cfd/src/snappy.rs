//! snappyHexMesh and surfaceFeatureExtract dictionary generation (spec §4.3,
//! §8.6) — task M5-05.
//!
//! Generates the `system/snappyHexMeshDict` (castellated mesh + snapping +
//! layers) and `system/surfaceFeatureExtractDict` for the fema CFD pipeline
//! from a [`CfdPlan`] plus the `[cfd.mesh]` section of the case.
//!
//! # Input surface
//!
//! The input is the single multi-solid STL that M5-03 exports:
//! `geometry.stl`, with one ASCII STL solid per referenced face group and one
//! solid `part` for the remaining (ungrouped) part faces. snappyHexMesh
//! treats each solid as a named surface region; the dictionary entries below
//! are keyed by those region names.
//!
//! # Region ↔ patch naming (contracts §13)
//!
//! External flow: part faces become one patch per referenced face group plus
//! `part` for the rest — the STL region names already match the patch names,
//! but snappy would still compose patch names as `<surface>_<region>` for a
//! multi-region surface, so every region gets an explicit `name` entry.
//! Internal flow: the ungrouped region `part` becomes patch `walls`, so its
//! region entry carries `name walls`. Patches whose BC needs a non-wall patch
//! type (inlet/outlet/far-field groups of an internal case) get an explicit
//! `patchInfo { type patch; }`; walls keep snappy's default type (`wall`).
//! OpenFOAM forbids constraint types (`symmetry`, `slip`, …) in `patchInfo`.
//!
//! # Defaults
//!
//! All numeric defaults are taken from the OpenFOAM ESI/OpenCFD **v2312
//! `tutorials/incompressible/simpleFoam/motorBike`** case (and its
//! `snappyHexMeshDict` template), documented per entry below. Deviations:
//!
//! * `refinementSurfaces` levels and the `layers`/`refinementRegions` entries
//!   come from the case (`cfd.mesh`), not the tutorial.
//! * `mergeTolerance` is scaled from the background cell size (the tutorial
//!   constant `1e-6` assumes ~0.5 m cells); see [`merge_tolerance`].
//! * The snap `tolerance` (2.0) is *relative* to the local cell size in
//!   snappy, so it is inherently tied to the background size and is kept at
//!   the tutorial value rather than derived again.
//! * Layer sizing: absolute `firstLayerThickness` from the case when given
//!   (relative mode off), otherwise relative sizing with
//!   `finalLayerThickness 0.5` (relative to the local cell size). Layers are
//!   allowed to fail on some faces (permissive snap/layer controls); the
//!   achieved coverage is summarized from the snappy/checkMesh logs
//!   (tasks M5-06/M5-11), not enforced here.
//!
//! Serial execution only (decision D11): the cell-count limits are the
//! tutorial values and no processor balancing entries are written.

use std::path::{Path, PathBuf};

use fema_core::case::Case;

use crate::error::CfdError;
use crate::foam_dict::{FoamDict, FoamValue, foam_file_checked};
use crate::plan::{CfdPlan, PatchKind};

/// The multi-solid STL exported by M5-03: one solid per referenced face
/// group plus `part` for the ungrouped faces.
const STL_NAME: &str = "geometry.stl";
/// STL region name of the ungrouped part faces (M5-03).
const PART_REGION: &str = "part";
/// Final patch name of the ungrouped part faces for *internal* flow
/// (contracts §13); external flow names it [`PART_REGION`].
const WALLS_PATCH: &str = "walls";
/// Feature-edge extraction angle [deg]: edges whose adjacent face normals
/// deviate by more than `180° − includedAngle = 30°` are kept (motorBike
/// tutorial value).
const INCLUDED_ANGLE: f64 = 150.0;

/// The `[cfd.mesh]` settings the snappy dictionaries consume, with neutral
/// defaults when the case has no `[cfd]` section (warned about; the writers
/// report it as a [`CfdError`]).
struct MeshSettings<'a> {
    /// Surface refinement `(min, max)` levels (`cfd.mesh.surface_level`).
    surface_level: [u32; 2],
    /// Feature-edge refinement level (`cfd.mesh.feature_level`, default =
    /// `surface_level[1]`).
    feature_level: u32,
    /// Boundary-layer count, 0 = none (`cfd.mesh.layers`).
    layers: u32,
    /// Layer thickness expansion ratio (`cfd.mesh.expansion_ratio`).
    expansion_ratio: f64,
    /// Absolute first-layer thickness [m] (`cfd.mesh.first_layer_thickness`);
    /// `None` ⇒ relative sizing mode.
    first_layer_thickness: Option<f64>,
    /// Box refinement regions (`[[cfd.mesh.region]]`).
    regions: &'a [fema_core::case::cfd::RefinementRegion],
}

/// Reads the `[cfd.mesh]` settings from `case`, warning and falling back to
/// neutral defaults when the section is missing (a CFD case should always
/// have it; `write_snappy_dict` reports the missing section as an error).
fn mesh_settings(case: &Case) -> MeshSettings<'_> {
    let Some(cfd) = &case.cfd else {
        tracing::warn!("case has no [cfd] section; using neutral snappy settings");
        return MeshSettings {
            surface_level: [0, 0],
            feature_level: 0,
            layers: 0,
            expansion_ratio: 1.2,
            first_layer_thickness: None,
            regions: &[],
        };
    };
    let mesh = &cfd.mesh;
    let surface_level = mesh.surface_level;
    MeshSettings {
        feature_level: mesh.feature_level.unwrap_or(surface_level[1]),
        layers: mesh.layers,
        expansion_ratio: mesh.expansion_ratio,
        first_layer_thickness: mesh.first_layer_thickness,
        regions: &mesh.regions,
        surface_level,
    }
}

/// One snappy refinement surface derived from a part-surface [`PatchPlan`]
/// (a patch whose `faces` list is non-empty).
struct SurfaceRegion {
    /// STL region (solid) name in `geometry.stl` (M5-03).
    region: String,
    /// Final patch name snappy assigns to the region (contracts §13).
    patch: String,
    /// Patch kind (selects the `patchInfo` type).
    kind: PatchKind,
    /// `(min, max)` refinement level for the region.
    level: [u32; 2],
}

/// Maps the plan's part-surface patches onto the STL regions:
///
/// * the leftover ungrouped patch (`part` external, `walls` internal) is the
///   STL region `part` at the *minimum* surface level,
/// * every other patch is a referenced face group: STL region = patch name,
///   at the full `(min, max)` surface level (`cfd.mesh.surface_level`).
fn surface_regions(plan: &CfdPlan, settings: &MeshSettings<'_>) -> Vec<SurfaceRegion> {
    plan.patches
        .iter()
        .filter(|patch| !patch.faces.is_empty())
        .map(|patch| {
            let leftover = patch.name == PART_REGION || patch.name == WALLS_PATCH;
            SurfaceRegion {
                region: if patch.name == WALLS_PATCH {
                    PART_REGION.to_owned()
                } else {
                    patch.name.clone()
                },
                patch: patch.name.clone(),
                kind: patch.kind,
                level: if leftover {
                    [settings.surface_level[0]; 2]
                } else {
                    settings.surface_level
                },
            }
        })
        .collect()
}

/// Builds the `geometry` sub-dictionary: the multi-region STL with explicit
/// region→patch names (see the module docs) and one `searchableBox` per
/// `[[cfd.mesh.region]]` refinement box.
#[must_use]
fn geometry_dict(plan: &CfdPlan, settings: &MeshSettings<'_>) -> FoamDict {
    let mut geometry = FoamDict::new();

    let mut stl = FoamDict::new();
    stl.set("type", "triSurfaceMesh");
    stl.set("file", FoamValue::Str(STL_NAME.to_owned()));
    let mut regions = FoamDict::new();
    for surface in surface_regions(plan, settings) {
        regions.sub(&surface.region).set("name", surface.patch);
    }
    stl.set("regions", regions);
    geometry.set(STL_NAME, stl);

    for (index, region) in settings.regions.iter().enumerate() {
        let mut box_dict = FoamDict::new();
        box_dict
            .set("type", "searchableBox")
            .set("min", region.min)
            .set("max", region.max);
        geometry.set(&refine_box_name(index), box_dict);
    }
    geometry
}

/// Refinement-box dictionary name of the `[[cfd.mesh.region]]` entry
/// `index` (0-based): `refineBox1`, `refineBox2`, …
fn refine_box_name(index: usize) -> String {
    format!("refineBox{}", index + 1)
}

/// The `features` list entry for the extracted feature edges: one
/// `(file level)` pair pointing at the `surfaceFeatureExtract` output of
/// [`STL_NAME`] (written next to the STL as `<stem>.eMesh`).
#[must_use]
fn features_value(stl_name: &str, feature_level: u32) -> FoamValue {
    FoamValue::List(vec![FoamValue::List(vec![
        FoamValue::from(feature_file_name(stl_name)),
        FoamValue::Int(i64::from(feature_level)),
    ])])
}

/// The `surfaceFeatureExtract` output file name for `stl_name`:
/// `geometry.stl` → `geometry.eMesh` (the stem, without directories).
fn feature_file_name(stl_name: &str) -> String {
    let stem = Path::new(stl_name)
        .file_stem()
        .and_then(|stem| stem.to_str())
        .filter(|stem| !stem.is_empty())
        .unwrap_or(stl_name);
    format!("{stem}.eMesh")
}

/// Builds the `castellatedMeshControls` sub-dictionary.
///
/// Levels: the surface-wide level is the floor `(min, min)` (it applies to
/// any STL region without an explicit entry); every planned region gets an
/// explicit level — referenced groups at the full `(min, max)` surface
/// level, the leftover `part` region at `(min, min)`.
#[must_use]
fn castellation_dict(plan: &CfdPlan, settings: &MeshSettings<'_>) -> FoamDict {
    let mut controls = FoamDict::new();
    controls
        .set("maxLocalCells", 100_000_i64)
        .set("maxGlobalCells", 2_000_000_i64)
        .set("minRefinementCells", 0_i64)
        .set("maxLoadUnbalance", 0.10)
        .set("nCellsBetweenLevels", 3_i64)
        .set("features", features_value(STL_NAME, settings.feature_level));

    // refinementSurfaces: the whole STL at the floor level, regions explicit.
    let mut surfaces = FoamDict::new();
    let mut stl = FoamDict::new();
    stl.set(
        "level",
        FoamValue::List(vec![
            FoamValue::Int(i64::from(settings.surface_level[0])),
            FoamValue::Int(i64::from(settings.surface_level[0])),
        ]),
    );
    let mut regions = FoamDict::new();
    for surface in surface_regions(plan, settings) {
        let mut entry = FoamDict::new();
        entry.set(
            "level",
            FoamValue::List(vec![
                FoamValue::Int(i64::from(surface.level[0])),
                FoamValue::Int(i64::from(surface.level[1])),
            ]),
        );
        // Constraint types are not allowed in patchInfo; walls are snappy's
        // default, so only the flow-through patches need an explicit type.
        if matches!(
            surface.kind,
            PatchKind::Inlet | PatchKind::Outlet | PatchKind::FarField
        ) {
            entry.sub("patchInfo").set("type", "patch");
        }
        regions.set(&surface.region, entry);
    }
    stl.set("regions", regions);
    surfaces.set(STL_NAME, stl);
    controls.set("refinementSurfaces", surfaces);

    // refinementRegions: one inside-mode entry per refinement box. `1e15`
    // (= far beyond any domain diagonal) makes the level apply to every
    // cell inside the box (motorBike tutorial idiom).
    let mut refinement_regions = FoamDict::new();
    for (index, region) in settings.regions.iter().enumerate() {
        let mut entry = FoamDict::new();
        entry.set("mode", "inside");
        entry.set(
            "levels",
            FoamValue::List(vec![FoamValue::List(vec![
                // Verbatim `1e15` (motorBike idiom): far beyond any domain
                // diagonal, so the level applies to every cell inside.
                FoamValue::Raw("1e15".to_owned()),
                FoamValue::Int(i64::from(region.level)),
            ])]),
        );
        refinement_regions.set(&refine_box_name(index), entry);
    }
    controls.set("refinementRegions", refinement_regions);

    controls
        .set("resolveFeatureAngle", 30.0)
        .set("locationInMesh", plan.location_in_mesh)
        .set("allowFreeStandingZoneFaces", false);
    controls
}

/// Builds the `snapControls` sub-dictionary (motorBike tutorial defaults;
/// `tolerance` is relative to the local cell size, i.e. already tied to the
/// background size).
#[must_use]
fn snap_controls() -> FoamDict {
    let mut controls = FoamDict::new();
    controls
        .set("nSmoothPatch", 3_i64)
        .set("tolerance", 2.0)
        .set("nSolveIter", 30_i64)
        .set("nRelaxIter", 5_i64)
        .set("nFeatureSnapIter", 15_i64)
        .set("implicitFeatureSnap", false)
        .set("explicitFeatureSnap", true)
        .set("multiRegionFeatureSnap", false);
    controls
}

/// Builds the `addLayersControls` sub-dictionary: one layer entry per
/// part-surface patch (so each referenced group and `part`/`walls` asks for
/// `cfd.mesh.layers` surface layers), in relative sizing mode
/// (`finalLayerThickness 0.5`) unless the case gives an absolute
/// `firstLayerThickness`. The controls are permissive (motorBike defaults)
/// so that layers may fail on some faces instead of aborting the mesh.
#[must_use]
fn layers_controls(plan: &CfdPlan, settings: &MeshSettings<'_>) -> FoamDict {
    let mut controls = FoamDict::new();
    match settings.first_layer_thickness {
        Some(first) => {
            controls.set("relativeSizes", false);
            controls.set("firstLayerThickness", first);
            controls.set("expansionRatio", settings.expansion_ratio);
            // Same 0.25 ratio to the first layer as the tutorial's relative
            // `minThickness 0.25` to the final layer.
            controls.set("minThickness", first * 0.25);
        }
        None => {
            controls.set("relativeSizes", true);
            controls.set("finalLayerThickness", 0.5);
            controls.set("expansionRatio", settings.expansion_ratio);
            controls.set("minThickness", 0.25);
        }
    }

    let mut layers = FoamDict::new();
    for surface in surface_regions(plan, settings) {
        layers
            .sub(&surface.patch)
            .set("nSurfaceLayers", i64::from(settings.layers));
    }
    controls.set("layers", layers);

    controls
        .set("nGrow", 0_i64)
        .set("featureAngle", 60.0)
        .set("slipFeatureAngle", 30.0)
        .set("nRelaxIter", 5_i64)
        .set("nSmoothSurfaceNormals", 1_i64)
        .set("nSmoothNormals", 3_i64)
        .set("nSmoothThickness", 10_i64)
        .set("maxFaceThicknessRatio", 0.5)
        .set("maxThicknessToMedialRatio", 0.3)
        .set("minMedianAxisAngle", 90.0)
        .set("nBufferCellsNoExtrude", 0_i64)
        .set("nLayerIter", 50_i64);
    controls
}

/// Builds the `meshQualityControls` sub-dictionary, inlined from the
/// motorBike tutorial (task M5-04 decided against a separate
/// `meshQualityDict` include for v1).
#[must_use]
fn mesh_quality_controls() -> FoamDict {
    let mut controls = FoamDict::new();
    controls
        .set("maxNonOrtho", 65.0)
        .set("maxBoundarySkewness", 20.0)
        .set("maxInternalSkewness", 4.0)
        .set("maxConcave", 80.0)
        .set("minVol", 1.0e-13)
        .set("minTetQuality", 1.0e-15)
        .set("minArea", -1.0)
        .set("minTwist", 0.02)
        .set("minDeterminant", 0.001)
        .set("minFaceWeight", 0.05)
        .set("minVolRatio", 0.01)
        .set("minTriangleTwist", -1.0)
        .set("nSmoothScale", 4_i64)
        .set("errorDecay", 0.95)
        .set("nSolveIter", 100_i64)
        .set("nRelaxIter", 5_i64);
    controls
}

/// The smallest background cell size [m] of the plan's box (min over axes
/// of extent / cell count), or `None` when the plan is invalid (zero cell
/// counts / non-finite domain) — `write_snappy_dict` validates those.
#[must_use]
fn background_cell_size(plan: &CfdPlan) -> Option<f64> {
    let extent = plan.domain.size();
    (0..3)
        .filter_map(|axis| {
            if plan.cells[axis] == 0 {
                return None;
            }
            let size = extent[axis] / f64::from(plan.cells[axis]);
            (size.is_finite() && size > 0.0).then_some(size)
        })
        .min_by(f64::total_cmp)
}

/// Scales the tutorial `mergeTolerance` (1e-6, absolute metres) with the
/// background cell size so that very small or very large cases keep the
/// same *relative* merge tolerance: `size × 1e-6`, clamped to
/// `[1e-9, 1e-3]` m. Falls back to the tutorial constant for an invalid
/// plan (which the writer rejects anyway).
#[must_use]
fn merge_tolerance(plan: &CfdPlan) -> f64 {
    background_cell_size(plan).map_or(1.0e-6, |size| (size * 1.0e-6).clamp(1.0e-9, 1.0e-3))
}

/// Builds the `snappyHexMeshDict` body dictionary for `plan` and `case`.
///
/// The plan is assumed valid (see [`validate`], applied by
/// [`write_snappy_dict`]); a case without a `[cfd]` section yields neutral
/// settings (no layers, no refinement) with a warning.
#[must_use]
pub fn snappy_dict(plan: &CfdPlan, case: &Case) -> FoamDict {
    let settings = mesh_settings(case);

    let mut dict = FoamDict::new();
    dict.set("castellatedMesh", true)
        .set("snap", true)
        .set("addLayers", settings.layers > 0)
        .set("geometry", geometry_dict(plan, &settings))
        .set(
            "castellatedMeshControls",
            castellation_dict(plan, &settings),
        )
        .set("snapControls", snap_controls());
    if settings.layers > 0 {
        dict.set("addLayersControls", layers_controls(plan, &settings));
    }
    dict.set("meshQualityControls", mesh_quality_controls())
        .set("debug", 0_i64)
        .set("mergeTolerance", merge_tolerance(plan));
    dict
}

/// Writes `system/snappyHexMeshDict` under `dir` via
/// [`foam_file_checked`](crate::foam_dict::foam_file_checked) (the generated
/// dictionary is validated before it reaches disk).
///
/// # Errors
/// [`CfdError::InvalidCase`] when the `[cfd.mesh]` case section is missing
/// or inconsistent (reversed `surface_level`, non-positive layer settings,
/// an inverted refinement box) or [`CfdError::InvalidPlan`] when
/// `plan.location_in_mesh` is not finite; [`CfdError::FoamDict`] when the
/// rendered dictionary fails validation (e.g. a group name that is not a
/// valid OpenFOAM word); [`CfdError::Io`] when the file cannot be written.
pub fn write_snappy_dict(plan: &CfdPlan, case: &Case, dir: &Path) -> Result<(), CfdError> {
    validate(plan, case)?;
    write_dict_file(dir, "snappyHexMeshDict", &snappy_dict(plan, case))
}

/// Builds the `surfaceFeatureExtractDict` body dictionary for `stl_name`.
///
/// Extracts the feature edges of the whole surface with an included angle
/// of [`INCLUDED_ANGLE`] (150°, i.e. edges where adjacent faces deviate by
/// more than 30° — the motorBike tutorial value) and writes the feature set
/// next to the surface as `<stem>.eMesh` (consumed by the snappy `features`
/// list, see [`features_value`]).
#[must_use]
pub fn feature_extract_dict(stl_name: &str) -> FoamDict {
    let mut dict = FoamDict::new();
    dict.set(
        "surfaces",
        FoamValue::List(vec![FoamValue::Str(stl_name.to_owned())]),
    )
    .set("extractionMethod", "extractFromSurface");
    dict.sub("extractFromSurfaceCoeffs")
        .set("includedAngle", INCLUDED_ANGLE);
    dict.set("writeObj", false);
    dict
}

/// Writes `system/surfaceFeatureExtractDict` under `dir` via
/// [`foam_file_checked`](crate::foam_dict::foam_file_checked).
///
/// # Errors
/// [`CfdError::FoamDict`] when the rendered dictionary fails validation;
/// [`CfdError::Io`] when the file cannot be written.
pub fn write_feature_extract_dict(stl_name: &str, dir: &Path) -> Result<(), CfdError> {
    write_dict_file(
        dir,
        "surfaceFeatureExtractDict",
        &feature_extract_dict(stl_name),
    )
}

/// Writes one generated dictionary as `system/<object_name>` under `dir`.
///
/// # Errors
/// [`CfdError::FoamDict`] when rendering/validation fails;
/// [`CfdError::Io`] when the file cannot be written.
fn write_dict_file(dir: &Path, object_name: &str, body: &FoamDict) -> Result<(), CfdError> {
    let path: PathBuf = dir.join("system").join(object_name);
    let content =
        foam_file_checked("dictionary", object_name, Some("system"), body).map_err(|source| {
            CfdError::FoamDict {
                path: path.display().to_string(),
                source,
            }
        })?;
    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent).map_err(|source| CfdError::Io {
            path: parent.display().to_string(),
            source,
        })?;
    }
    std::fs::write(&path, content).map_err(|source| CfdError::Io {
        path: path.display().to_string(),
        source,
    })?;
    tracing::debug!("wrote {}", path.display());
    Ok(())
}

/// Validates the parts of `plan` and `case` the snappy dictionaries depend
/// on. Every error names the offending case-file entry (`cfd.mesh.…`) or
/// plan field.
///
/// # Errors
/// [`CfdError::InvalidCase`] for a missing/inconsistent `[cfd.mesh]`
/// section, [`CfdError::InvalidPlan`] for a non-finite `location_in_mesh`.
fn validate(plan: &CfdPlan, case: &Case) -> Result<(), CfdError> {
    let Some(cfd) = &case.cfd else {
        return Err(CfdError::InvalidCase(
            "[cfd] section is missing: snappyHexMesh needs cfd.mesh.surface_level \
             and the layer settings"
                .to_owned(),
        ));
    };
    let mesh = &cfd.mesh;

    if mesh.surface_level[1] < mesh.surface_level[0] {
        return Err(CfdError::InvalidCase(format!(
            "cfd.mesh.surface_level: max level {} is below min level {}",
            mesh.surface_level[1], mesh.surface_level[0]
        )));
    }

    if !mesh.expansion_ratio.is_finite() || mesh.expansion_ratio <= 0.0 {
        return Err(CfdError::InvalidCase(format!(
            "cfd.mesh.expansion_ratio ({}) must be a finite number > 0",
            mesh.expansion_ratio
        )));
    }

    if let Some(first) = mesh.first_layer_thickness
        && (!first.is_finite() || first <= 0.0)
    {
        return Err(CfdError::InvalidCase(format!(
            "cfd.mesh.first_layer_thickness ({first}) must be a finite number > 0"
        )));
    }

    for (index, region) in mesh.regions.iter().enumerate() {
        for (end, corner) in [("min", region.min), ("max", region.max)] {
            for (axis, component) in corner.iter().enumerate() {
                if !component.is_finite() {
                    return Err(CfdError::InvalidCase(format!(
                        "cfd.mesh.region[{index}].{end}[{axis}] is not finite ({component})"
                    )));
                }
            }
        }
        for axis in 0..3 {
            if region.min[axis] > region.max[axis] {
                return Err(CfdError::InvalidCase(format!(
                    "cfd.mesh.region[{index}]: min[{axis}] ({}) is greater than \
                     max[{axis}] ({})",
                    region.min[axis], region.max[axis]
                )));
            }
        }
    }

    for (axis, component) in plan.location_in_mesh.iter().enumerate() {
        if !component.is_finite() {
            return Err(CfdError::InvalidPlan(format!(
                "location_in_mesh[{axis}] is not finite ({component})"
            )));
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    use crate::plan::{PatchKind, PatchPlan, ResolvedReference};
    use crate::properties::FluidProperties;

    /// Air-like resolved fluid for the fixture plans (same as block_mesh's).
    fn air() -> FluidProperties {
        FluidProperties {
            name: "air".to_owned(),
            rho: 1.2,
            nu: 1.5e-5,
            mu: 1.8e-5,
            cp: 1005.0,
            gamma: 1.4,
            r_specific: 287.0,
            pr: 0.71,
        }
    }

    /// Neutral resolved reference quantities for the fixture plans.
    fn reference() -> ResolvedReference {
        ResolvedReference {
            area: 1.0,
            length: 1.0,
            velocity: 10.0,
            center: [0.5, 0.5, 0.5],
            drag_dir: [1.0, 0.0, 0.0],
            lift_dir: [0.0, 0.0, 1.0],
            pitch_axis: [0.0, 1.0, 0.0],
            rho: 1.2,
            p_ref: 101_325.0,
        }
    }

    /// External plan for a unit-cube part (AABB [0,1]³, flow +x): domain
    /// [−1,3]×[−0.5,1.5]×[−0.5,1.5], cells (8, 4, 4). Two referenced face
    /// groups (`body`, `spoiler`) plus the leftover `part` patch.
    fn external_plan() -> CfdPlan {
        CfdPlan {
            solver: "simpleFoam",
            compressible: false,
            transient: false,
            flow_direction: [1.0, 0.0, 0.0],
            domain: fema_core::Aabb {
                min: [-1.0, -0.5, -0.5],
                max: [3.0, 1.5, 1.5],
            },
            cells: [8, 4, 4],
            patches: vec![
                PatchPlan {
                    name: "inlet".to_owned(),
                    kind: PatchKind::Inlet,
                    faces: Vec::new(),
                    bc: None,
                },
                PatchPlan {
                    name: "outlet".to_owned(),
                    kind: PatchKind::Outlet,
                    faces: Vec::new(),
                    bc: None,
                },
                PatchPlan {
                    name: "sides".to_owned(),
                    kind: PatchKind::Symmetry,
                    faces: Vec::new(),
                    bc: None,
                },
                PatchPlan {
                    name: "body".to_owned(),
                    kind: PatchKind::Wall,
                    faces: vec![1, 2],
                    bc: None,
                },
                PatchPlan {
                    name: "spoiler".to_owned(),
                    kind: PatchKind::Wall,
                    faces: vec![3],
                    bc: None,
                },
                PatchPlan {
                    name: "part".to_owned(),
                    kind: PatchKind::Wall,
                    faces: vec![7],
                    bc: None,
                },
            ],
            fluid: air(),
            turbulence: fema_core::case::TurbulenceModel::KOmegaSst,
            location_in_mesh: [2.5, 1.25, 1.25],
            reference: reference(),
            processes: 1,
        }
    }

    /// Internal plan: the part-enclosing box with the removable
    /// `background` patch, a referenced inlet-face group (`inlet_face`,
    /// type `patch` needed) and the leftover `walls` patch.
    fn internal_plan() -> CfdPlan {
        CfdPlan {
            flow_direction: [0.0, 0.0, 0.0],
            domain: fema_core::Aabb {
                min: [0.0, 0.0, 0.0],
                max: [2.0, 1.0, 1.0],
            },
            cells: [4, 2, 2],
            patches: vec![
                PatchPlan {
                    name: "background".to_owned(),
                    kind: PatchKind::Background,
                    faces: Vec::new(),
                    bc: None,
                },
                PatchPlan {
                    name: "inlet_face".to_owned(),
                    kind: PatchKind::Inlet,
                    faces: vec![6],
                    bc: None,
                },
                PatchPlan {
                    name: "walls".to_owned(),
                    kind: PatchKind::Wall,
                    faces: vec![5],
                    bc: None,
                },
            ],
            location_in_mesh: [1.0, 0.5, 0.5],
            ..external_plan()
        }
    }

    /// External fixture case: surface levels (1 2), 3 layers, one
    /// refinement box, default relative layer sizing.
    fn external_case() -> fema_core::case::Case {
        fema_core::case::Case::from_toml_str(
            r#"
[case]
name = "fixture"
analysis = "cfd.incompressible.steady"

[geometry]
file = "geometry.stl"

[cfd]
type = "external"

[cfd.mesh]
background_size = 0.5
surface_level = [1, 2]
layers = 3
expansion_ratio = 1.2

[[cfd.mesh.region]]
min = [0.2, 0.2, 0.2]
max = [0.8, 0.8, 0.8]
level = 3
"#,
        )
        .expect("external fixture case must parse")
    }

    /// Internal fixture case: user `location_in_mesh`, no refinement box,
    /// absolute first-layer thickness.
    fn internal_case() -> fema_core::case::Case {
        fema_core::case::Case::from_toml_str(
            r#"
[case]
name = "fixture"
analysis = "cfd.incompressible.steady"

[geometry]
file = "geometry.stl"

[cfd]
type = "internal"
location_in_mesh = [1.0, 0.5, 0.5]

[cfd.mesh]
background_size = 0.5
surface_level = [1, 1]
layers = 2
expansion_ratio = 1.2
first_layer_thickness = 0.01
"#,
        )
        .expect("internal fixture case must parse")
    }

    /// Extracts a nested sub-dictionary by a chain of keys (test helper).
    fn dict_at<'a>(dict: &'a FoamDict, keys: &[&str]) -> &'a FoamDict {
        let mut current = dict;
        for key in keys {
            let (_, value) = current
                .entries
                .iter()
                .find(|(name, _)| name == key)
                .unwrap_or_else(|| panic!("key '{key}' missing"));
            match value {
                FoamValue::Dict(dict) => current = dict,
                other => panic!("'{key}' is not a dictionary: {other:?}"),
            }
        }
        current
    }

    /// The `(min, max)` level pair stored under `key` (test helper).
    fn level_of(dict: &FoamDict, key: &str) -> [i64; 2] {
        let (_, value) = dict
            .entries
            .iter()
            .find(|(name, _)| name == key)
            .unwrap_or_else(|| panic!("key '{key}' missing"));
        let FoamValue::List(values) = value else {
            panic!("'{key}' must be a list");
        };
        let pair: Vec<i64> = values
            .iter()
            .map(|value| match value {
                FoamValue::Int(level) => *level,
                other => panic!("level must be an integer, got {other:?}"),
            })
            .collect();
        [pair[0], pair[1]]
    }

    #[test]
    fn groups_get_min_max_and_part_gets_min_level() {
        let plan = external_plan();
        let case = external_case();
        let dict = snappy_dict(&plan, &case);
        let regions = dict_at(
            &dict,
            &[
                "castellatedMeshControls",
                "refinementSurfaces",
                "geometry.stl",
                "regions",
            ],
        );

        assert_eq!(
            level_of(dict_at(regions, &["body"]), "level"),
            [1, 2],
            "referenced group"
        );
        assert_eq!(
            level_of(dict_at(regions, &["spoiler"]), "level"),
            [1, 2],
            "referenced group"
        );
        assert_eq!(
            level_of(dict_at(regions, &["part"]), "level"),
            [1, 1],
            "leftover region"
        );
    }

    #[test]
    fn regions_are_renamed_to_patch_names() {
        let plan = external_plan();
        let case = external_case();
        let dict = snappy_dict(&plan, &case);
        let regions = dict_at(&dict, &["geometry", "geometry.stl", "regions"]);

        let name_of = |region: &str| match &regions
            .entries
            .iter()
            .find(|(name, _)| name == region)
            .expect("region entry")
            .1
        {
            FoamValue::Dict(entry) => match &entry
                .entries
                .iter()
                .find(|(name, _)| name == "name")
                .expect("name entry")
                .1
            {
                FoamValue::Word(name) => name.clone(),
                other => panic!("name must be a word, got {other:?}"),
            },
            other => panic!("region must be a dictionary, got {other:?}"),
        };
        assert_eq!(name_of("body"), "body");
        assert_eq!(name_of("spoiler"), "spoiler");
        assert_eq!(name_of("part"), "part");
    }

    #[test]
    fn internal_part_region_becomes_the_walls_patch() {
        let plan = internal_plan();
        let case = internal_case();
        let dict = snappy_dict(&plan, &case);

        let geometry_regions = dict_at(&dict, &["geometry", "geometry.stl", "regions"]);
        assert!(
            geometry_regions
                .entries
                .iter()
                .any(|(name, _)| name == "part"),
            "the STL region is `part`"
        );
        assert!(
            !geometry_regions
                .entries
                .iter()
                .any(|(name, _)| name == "walls"),
            "there is no `walls` region in the STL"
        );

        let surfaces = dict_at(
            &dict,
            &[
                "castellatedMeshControls",
                "refinementSurfaces",
                "geometry.stl",
                "regions",
            ],
        );
        assert_eq!(level_of(dict_at(surfaces, &["part"]), "level"), [1, 1]);

        // Layers are requested per *patch* name (`walls`), not region name.
        let layers = dict_at(&dict, &["addLayersControls", "layers"]);
        assert!(layers.entries.iter().any(|(name, _)| name == "walls"));
        assert!(layers.entries.iter().any(|(name, _)| name == "inlet_face"));
    }

    #[test]
    fn internal_inlet_group_gets_a_patch_type() {
        let plan = internal_plan();
        let case = internal_case();
        let dict = snappy_dict(&plan, &case);
        let regions = dict_at(
            &dict,
            &[
                "castellatedMeshControls",
                "refinementSurfaces",
                "geometry.stl",
                "regions",
            ],
        );

        let (_, value) = regions
            .entries
            .iter()
            .find(|(name, _)| name == "inlet_face")
            .expect("inlet_face region entry");
        let FoamValue::Dict(entry) = value else {
            panic!("region must be a dictionary");
        };
        let (_, patch_info) = entry
            .entries
            .iter()
            .find(|(name, _)| name == "patchInfo")
            .expect("flow-through patch needs patchInfo");
        let FoamValue::Dict(patch_info) = patch_info else {
            panic!("patchInfo must be a dictionary");
        };
        assert!(
            matches!(
                &patch_info.entries[..],
                [(key, FoamValue::Word(word))] if key == "type" && word == "patch"
            ),
            "patchInfo must be exactly {{ type patch; }}, got {patch_info:?}"
        );

        // Wall-kind regions carry no patchInfo (snappy defaults to wall).
        assert!(
            !dict_at(&snappy_dict(&external_plan(), &external_case()), &["castellatedMeshControls", "refinementSurfaces", "geometry.stl", "regions"])
                .entries
                .iter()
                .any(|(name, value)| name == "body" && matches!(value, FoamValue::Dict(entry) if entry.entries.iter().any(|(key, _)| key == "patchInfo"))),
            "walls keep snappy's default patch type"
        );
    }

    #[test]
    fn refinement_regions_use_inside_mode_boxes() {
        let plan = external_plan();
        let case = external_case();
        let dict = snappy_dict(&plan, &case);

        let geometry = dict_at(&dict, &["geometry"]);
        let (_, value) = geometry
            .entries
            .iter()
            .find(|(name, _)| name == "refineBox1")
            .expect("refineBox1 geometry entry");
        let FoamValue::Dict(box_dict) = value else {
            panic!("refineBox1 must be a dictionary");
        };
        assert!(
            box_dict.entries.iter().any(|(key, value)| key == "type"
                && matches!(value, FoamValue::Word(word) if word == "searchableBox")),
            "searchableBox type expected"
        );
        assert!(
            box_dict.entries.iter().any(|(key, value)| key == "min"
                && matches!(value, FoamValue::Vector(v) if *v == [0.2, 0.2, 0.2])),
            "box min expected"
        );

        let regions = dict_at(&dict, &["castellatedMeshControls", "refinementRegions"]);
        let (_, value) = regions
            .entries
            .iter()
            .find(|(name, _)| name == "refineBox1")
            .expect("refineBox1 refinementRegion");
        let FoamValue::Dict(entry) = value else {
            panic!("refineBox1 must be a dictionary");
        };
        assert!(
            entry.entries.iter().any(|(key, value)| key == "mode"
                && matches!(value, FoamValue::Word(word) if word == "inside")),
            "inside mode expected"
        );
        // levels ((1.0e+15 3)) — the always-inside idiom.
        let (_, levels) = entry
            .entries
            .iter()
            .find(|(name, _)| name == "levels")
            .expect("levels entry");
        assert_eq!(
            format!("{levels:?}"),
            "List([List([Raw(\"1e15\"), Int(3)])])",
            "far-inside distance + box level 3"
        );
    }

    #[test]
    fn features_point_at_the_extracted_edge_mesh() {
        let plan = external_plan();
        let case = external_case();
        let dict = snappy_dict(&plan, &case);
        let (_, value) = dict_at(&dict, &["castellatedMeshControls"])
            .entries
            .iter()
            .find(|(name, _)| name == "features")
            .expect("features entry");
        assert_eq!(
            format!("{value:?}"),
            r#"List([List([Word("geometry.eMesh"), Int(2)])])"#,
            "feature level defaults to surface_level[1]"
        );
    }

    #[test]
    fn feature_level_override_is_respected() {
        let case = fema_core::case::Case::from_toml_str(
            r#"
[case]
name = "fixture"
analysis = "cfd.incompressible.steady"

[geometry]
file = "geometry.stl"

[cfd]
type = "external"

[cfd.mesh]
background_size = 0.5
surface_level = [1, 2]
feature_level = 3
"#,
        )
        .expect("case must parse");
        let dict = snappy_dict(&external_plan(), &case);
        let (_, value) = dict_at(&dict, &["castellatedMeshControls"])
            .entries
            .iter()
            .find(|(name, _)| name == "features")
            .expect("features entry");
        assert!(
            format!("{value:?}").contains("Int(3)"),
            "override level 3: {value:?}"
        );
    }

    #[test]
    fn location_in_mesh_comes_from_the_plan() {
        let dict = snappy_dict(&external_plan(), &external_case());
        let (_, value) = dict_at(&dict, &["castellatedMeshControls"])
            .entries
            .iter()
            .find(|(name, _)| name == "locationInMesh")
            .expect("locationInMesh entry");
        assert!(matches!(value, FoamValue::Vector(point) if *point == [2.5, 1.25, 1.25]));
    }

    #[test]
    fn layers_are_requested_per_part_patch() {
        let dict = snappy_dict(&external_plan(), &external_case());
        let layers = dict_at(&dict, &["addLayersControls", "layers"]);
        let layer_count = |patch: &str| match &layers
            .entries
            .iter()
            .find(|(name, _)| name == patch)
            .expect("patch layer entry")
            .1
        {
            FoamValue::Dict(entry) => match &entry
                .entries
                .iter()
                .find(|(name, _)| name == "nSurfaceLayers")
                .expect("nSurfaceLayers")
                .1
            {
                FoamValue::Int(count) => *count,
                other => panic!("nSurfaceLayers must be an integer, got {other:?}"),
            },
            other => panic!("layer entry must be a dictionary, got {other:?}"),
        };
        assert_eq!(layer_count("body"), 3);
        assert_eq!(layer_count("spoiler"), 3);
        assert_eq!(layer_count("part"), 3);
        // Box patches get no layer entries.
        assert!(!layers.entries.iter().any(|(name, _)| name == "inlet"));
        assert!(!layers.entries.iter().any(|(name, _)| name == "sides"));
    }

    #[test]
    fn default_layer_sizing_is_relative_final_thickness() {
        let dict = snappy_dict(&external_plan(), &external_case());
        let controls = dict_at(&dict, &["addLayersControls"]);
        let flag = |key: &str| match &controls
            .entries
            .iter()
            .find(|(name, _)| name == key)
            .expect(key)
            .1
        {
            FoamValue::Bool(value) => f64::from(*value),
            FoamValue::Num(value) => *value,
            other => panic!("'{key}' must be a number, got {other:?}"),
        };
        assert!(
            (flag("relativeSizes") - 1.0).abs() < f64::EPSILON,
            "relative mode"
        );
        assert!((flag("finalLayerThickness") - 0.5).abs() < f64::EPSILON);
        assert!(
            controls
                .entries
                .iter()
                .all(|(name, _)| name != "firstLayerThickness"),
            "no absolute first-layer entry in relative mode"
        );
        assert!((flag("minThickness") - 0.25).abs() < f64::EPSILON);
    }

    #[test]
    fn first_layer_thickness_switches_to_absolute_mode() {
        let dict = snappy_dict(&internal_plan(), &internal_case());
        let controls = dict_at(&dict, &["addLayersControls"]);
        let number = |key: &str| match &controls
            .entries
            .iter()
            .find(|(name, _)| name == key)
            .expect(key)
            .1
        {
            FoamValue::Num(value) => *value,
            FoamValue::Bool(value) => f64::from(*value),
            other => panic!("'{key}' must be a number, got {other:?}"),
        };
        assert!(
            (number("relativeSizes") - 0.0).abs() < f64::EPSILON,
            "absolute mode"
        );
        assert!(
            (number("firstLayerThickness") - 0.01).abs() < 1.0e-15,
            "case value"
        );
        assert!(
            (number("minThickness") - 0.0025).abs() < 1.0e-15,
            "minThickness = 0.25 × first layer"
        );
        assert!(
            controls
                .entries
                .iter()
                .all(|(name, _)| name != "finalLayerThickness"),
            "no relative final-layer entry in absolute mode"
        );
    }

    #[test]
    fn zero_layers_disables_layer_addition() {
        let case = fema_core::case::Case::from_toml_str(
            r#"
[case]
name = "fixture"
analysis = "cfd.incompressible.steady"

[geometry]
file = "geometry.stl"

[cfd]
type = "external"

[cfd.mesh]
background_size = 0.5
surface_level = [1, 2]
layers = 0
"#,
        )
        .expect("case must parse");
        let dict = snappy_dict(&external_plan(), &case);
        assert!(
            matches!(
                dict.entries.iter().find(|(name, _)| name == "addLayers"),
                Some((_, FoamValue::Bool(false)))
            ),
            "addLayers false"
        );
        assert!(
            dict.entries
                .iter()
                .all(|(name, _)| name != "addLayersControls"),
            "no layer controls without layers"
        );
    }

    #[test]
    fn merge_tolerance_is_derived_from_the_background_size() {
        // External fixture: extents 4/2/2 m, cells 8/4/4 ⇒ 0.5 m cells ⇒
        // 0.5 × 1e-6 = 5e-7 m.
        let dict = snappy_dict(&external_plan(), &external_case());
        let (_, value) = dict
            .entries
            .iter()
            .find(|(name, _)| name == "mergeTolerance")
            .expect("mergeTolerance");
        assert!(matches!(value, FoamValue::Num(t) if (*t - 5.0e-7).abs() < 1.0e-18));
    }

    #[test]
    fn debug_switch_is_zero() {
        let dict = snappy_dict(&external_plan(), &external_case());
        assert!(matches!(
            dict.entries.iter().find(|(name, _)| name == "debug"),
            Some((_, FoamValue::Int(0)))
        ));
    }

    #[test]
    fn external_snappy_dict_snapshot() {
        let dict = snappy_dict(&external_plan(), &external_case());
        let file = foam_file_checked("dictionary", "snappyHexMeshDict", Some("system"), &dict)
            .expect("external fixture dict must be valid");
        insta::assert_snapshot!(file);
    }

    #[test]
    fn internal_snappy_dict_snapshot() {
        let dict = snappy_dict(&internal_plan(), &internal_case());
        let file = foam_file_checked("dictionary", "snappyHexMeshDict", Some("system"), &dict)
            .expect("internal fixture dict must be valid");
        insta::assert_snapshot!(file);
    }

    #[test]
    fn feature_extract_dict_snapshot() {
        let dict = feature_extract_dict("geometry.stl");
        let file = foam_file_checked(
            "dictionary",
            "surfaceFeatureExtractDict",
            Some("system"),
            &dict,
        )
        .expect("feature extract dict must be valid");
        insta::assert_snapshot!(file);
    }

    #[test]
    fn feature_file_name_strips_extension_and_directory() {
        assert_eq!(feature_file_name("geometry.stl"), "geometry.eMesh");
        assert_eq!(feature_file_name("some/dir/geometry.stl"), "geometry.eMesh");
        assert_eq!(feature_file_name("geometry"), "geometry.eMesh");
    }

    #[test]
    fn writers_write_system_dicts() {
        let dir = tempfile::tempdir().expect("tempdir");
        write_snappy_dict(&external_plan(), &external_case(), dir.path()).expect("snappy dict");
        write_feature_extract_dict("geometry.stl", dir.path()).expect("feature dict");

        let snappy =
            std::fs::read_to_string(dir.path().join("system/snappyHexMeshDict")).expect("file");
        assert!(snappy.contains("object      snappyHexMeshDict;"));
        assert!(snappy.contains("castellatedMeshControls"));
        insta::assert_snapshot!(snappy);

        let feature = std::fs::read_to_string(dir.path().join("system/surfaceFeatureExtractDict"))
            .expect("file");
        assert!(feature.contains("object      surfaceFeatureExtractDict;"));
        assert!(feature.contains(r#"surfaces ("geometry.stl");"#));
    }

    #[test]
    fn write_snappy_dict_rejects_inconsistent_input() {
        let dir = tempfile::tempdir().expect("tempdir");

        // Missing [cfd] section.
        let bare = fema_core::case::Case::from_toml_str(
            r#"
[case]
name = "fixture"
analysis = "cfd.incompressible.steady"

[geometry]
file = "geometry.stl"
"#,
        )
        .expect("case must parse");
        let error =
            write_snappy_dict(&external_plan(), &bare, dir.path()).expect_err("must be rejected");
        assert!(
            matches!(&error, CfdError::InvalidCase(message) if message.contains("[cfd] section is missing")),
            "unexpected error: {error}"
        );

        // Reversed surface levels.
        let reversed = fema_core::case::Case::from_toml_str(
            r#"
[case]
name = "fixture"
analysis = "cfd.incompressible.steady"

[geometry]
file = "geometry.stl"

[cfd]
type = "external"

[cfd.mesh]
background_size = 0.5
surface_level = [2, 1]
"#,
        )
        .expect("case must parse");
        let error = write_snappy_dict(&external_plan(), &reversed, dir.path())
            .expect_err("must be rejected");
        assert!(
            matches!(&error, CfdError::InvalidCase(message) if message.contains("cfd.mesh.surface_level")),
            "unexpected error: {error}"
        );

        // Non-positive expansion ratio.
        let bad_expansion = fema_core::case::Case::from_toml_str(
            r#"
[case]
name = "fixture"
analysis = "cfd.incompressible.steady"

[geometry]
file = "geometry.stl"

[cfd]
type = "external"

[cfd.mesh]
background_size = 0.5
surface_level = [1, 2]
layers = 3
expansion_ratio = -1.0
"#,
        )
        .expect("case must parse");
        let error = write_snappy_dict(&external_plan(), &bad_expansion, dir.path())
            .expect_err("must be rejected");
        assert!(
            matches!(&error, CfdError::InvalidCase(message) if message.contains("cfd.mesh.expansion_ratio")),
            "unexpected error: {error}"
        );

        // Inverted refinement box.
        let inverted_box = fema_core::case::Case::from_toml_str(
            r#"
[case]
name = "fixture"
analysis = "cfd.incompressible.steady"

[geometry]
file = "geometry.stl"

[cfd]
type = "external"

[cfd.mesh]
background_size = 0.5
surface_level = [1, 2]

[[cfd.mesh.region]]
min = [0.8, 0.0, 0.0]
max = [0.2, 0.5, 0.5]
level = 2
"#,
        )
        .expect("case must parse");
        let error = write_snappy_dict(&external_plan(), &inverted_box, dir.path())
            .expect_err("must be rejected");
        assert!(
            matches!(&error, CfdError::InvalidCase(message) if message.contains("cfd.mesh.region[0]: min[0]")),
            "unexpected error: {error}"
        );

        // Non-finite locationInMesh in the plan.
        let mut bad_plan = external_plan();
        bad_plan.location_in_mesh = [2.5, f64::NAN, 1.25];
        let error = write_snappy_dict(&bad_plan, &external_case(), dir.path())
            .expect_err("must be rejected");
        assert!(
            matches!(&error, CfdError::InvalidPlan(message) if message.contains("location_in_mesh[1]")),
            "unexpected error: {error}"
        );

        // A group name that cannot be an OpenFOAM dictionary key.
        let mut bad_group = external_plan();
        bad_group.patches[3].name = "semi;colon".to_owned();
        let error = write_snappy_dict(&bad_group, &external_case(), dir.path())
            .expect_err("must be rejected");
        assert!(
            matches!(&error, CfdError::FoamDict { path, source: _ } if path.ends_with("snappyHexMeshDict")),
            "unexpected error: {error}"
        );

        assert!(
            !dir.path().join("system").exists(),
            "nothing written on error"
        );
    }

    /// Builds a watertight unit-cube ASCII STL (single solid `part`, as
    /// M5-03 would export for a part with no referenced groups) with
    /// outward-wound triangles and computed normals.
    fn unit_cube_stl() -> String {
        let vertices: [[f64; 3]; 8] = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 1.0],
            [1.0, 1.0, 1.0],
            [0.0, 1.0, 1.0],
        ];
        let triangles: [[usize; 3]; 12] = [
            [0, 2, 1],
            [0, 3, 2], // z-min
            [4, 5, 6],
            [4, 6, 7], // z-max
            [0, 1, 5],
            [0, 5, 4], // y-min
            [3, 7, 6],
            [3, 6, 2], // y-max
            [0, 4, 7],
            [0, 7, 3], // x-min
            [1, 2, 6],
            [1, 6, 5], // x-max
        ];
        let mut stl = String::from("solid part\n");
        for triangle in triangles {
            let a = vertices[triangle[0]];
            let b = vertices[triangle[1]];
            let c = vertices[triangle[2]];
            let u = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
            let w = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
            let n = [
                u[1] * w[2] - u[2] * w[1],
                u[2] * w[0] - u[0] * w[2],
                u[0] * w[1] - u[1] * w[0],
            ];
            let length = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
            let n = [n[0] / length, n[1] / length, n[2] / length];
            stl.push_str(&format!(
                "  facet normal {} {} {}\n    outer loop\n",
                n[0], n[1], n[2]
            ));
            for vertex in triangle {
                let v = vertices[vertex];
                stl.push_str(&format!("      vertex {} {} {}\n", v[0], v[1], v[2]));
            }
            stl.push_str("    endloop\n  endfacet\n");
        }
        stl.push_str("endsolid part\n");
        stl
    }

    /// Simple line-based patch-name reader for a
    /// `constant/polyMesh/boundary` file: a patch name is a bare word line
    /// directly followed by `{` (all other lines end with `;`).
    fn patch_names(boundary: &str) -> Vec<String> {
        let mut names = Vec::new();
        let mut previous = String::new();
        for line in boundary.lines() {
            let trimmed = line.trim();
            if trimmed == "{" && !previous.is_empty() && previous != "(" && !previous.ends_with(';')
            {
                names.push(previous.clone());
            }
            if !trimmed.is_empty() {
                previous = trimmed.to_owned();
            }
        }
        names
    }

    /// The first integer after `cells:` in a checkMesh log.
    fn cell_count(check_mesh_log: &str) -> Option<u64> {
        for line in check_mesh_log.lines() {
            if let Some(rest) = line.split("cells:").nth(1) {
                let token = rest.split_whitespace().next().unwrap_or_default();
                return token.parse().ok();
            }
        }
        None
    }

    /// Real-OpenFOAM check (task M5-05 acceptance): `blockMesh` +
    /// `surfaceFeatureExtract` + `snappyHexMesh` (serial, decision D11) run
    /// on the generated dictionaries for a unit-cube part; the resulting
    /// patch list matches the [`PatchPlan`] names and refinement happened
    /// (more cells than the background mesh). Only run with
    /// `--features test-openfoam`.
    #[test]
    #[cfg_attr(
        not(feature = "test-openfoam"),
        ignore = "requires openfoam: enable feature test-openfoam"
    )]
    fn full_snappy_mesh_run_on_unit_cube_part() {
        use fema_core::ToolPaths;

        let _ = fema_testkit::require_tool(fema_core::Tool::OpenFoam);
        let env = crate::env::discover(&ToolPaths::detect())
            .expect("OpenFOAM must be discoverable after require_tool succeeded");
        let ctx = fema_core::RunContext::new_silent();

        // Unit-cube part, background 0.5 m ⇒ domain [−0.5,1.5]³ with
        // 4×4×4 = 64 background cells; locationInMesh downstream of the
        // part (flow +x, decision D11); one refinement box over the part.
        let mut plan = external_plan();
        plan.domain = fema_core::Aabb {
            min: [-0.5, -0.5, -0.5],
            max: [1.5, 1.5, 1.5],
        };
        plan.cells = [4, 4, 4];
        plan.location_in_mesh = [1.25, 1.25, 1.25];
        plan.patches = vec![
            PatchPlan {
                name: "inlet".to_owned(),
                kind: PatchKind::Inlet,
                faces: Vec::new(),
                bc: None,
            },
            PatchPlan {
                name: "outlet".to_owned(),
                kind: PatchKind::Outlet,
                faces: Vec::new(),
                bc: None,
            },
            PatchPlan {
                name: "sides".to_owned(),
                kind: PatchKind::Symmetry,
                faces: Vec::new(),
                bc: None,
            },
            PatchPlan {
                name: "part".to_owned(),
                kind: PatchKind::Wall,
                faces: vec![1],
                bc: None,
            },
        ];

        let case = fema_core::case::Case::from_toml_str(
            r#"
[case]
name = "unit-cube"
analysis = "cfd.incompressible.steady"

[geometry]
file = "geometry.stl"

[cfd]
type = "external"

[cfd.mesh]
background_size = 0.5
surface_level = [1, 1]
layers = 2
expansion_ratio = 1.2

[[cfd.mesh.region]]
min = [0.25, 0.25, 0.25]
max = [0.75, 0.75, 0.75]
level = 2
"#,
        )
        .expect("gated-test case must parse");

        let dir = tempfile::tempdir().expect("tempdir");
        let root = dir.path();
        // ESI/OpenCFD reads surface geometry from `constant/geometry`.
        std::fs::create_dir_all(root.join("constant/geometry")).expect("geometry dir");
        std::fs::write(root.join("constant/geometry/geometry.stl"), unit_cube_stl())
            .expect("STL fixture");

        crate::block_mesh::write_block_mesh(&plan, root).expect("blockMeshDict");
        write_feature_extract_dict("geometry.stl", root).expect("surfaceFeatureExtractDict");
        write_snappy_dict(&plan, &case, root).expect("snappyHexMeshDict");

        let out = crate::env::run_cmd(&env, root, "blockMesh", &ctx)
            .expect("blockMesh must run on the generated dict");
        assert_eq!(out.status_code, Some(0), "blockMesh must exit cleanly");

        let out = crate::env::run_cmd(&env, root, "surfaceFeatureExtract", &ctx)
            .expect("surfaceFeatureExtract must run");
        assert_eq!(
            out.status_code,
            Some(0),
            "surfaceFeatureExtract must exit cleanly"
        );
        assert!(
            root.join("constant/geometry/geometry.eMesh").exists(),
            "feature edges must be extracted to constant/geometry/geometry.eMesh"
        );

        let out = crate::env::run_cmd(&env, root, "snappyHexMesh -overwrite", &ctx)
            .expect("snappyHexMesh must run (serial, decision D11)");
        assert_eq!(out.status_code, Some(0), "snappyHexMesh must exit cleanly");

        // The final patch list must match the planned patch names.
        let boundary = std::fs::read_to_string(root.join("constant/polyMesh/boundary"))
            .expect("boundary file");
        let patches = patch_names(&boundary);
        let planned: Vec<&str> = plan
            .patches
            .iter()
            .map(|patch| patch.name.as_str())
            .collect();
        assert_eq!(
            patches, planned,
            "final patch list must match the PatchPlan"
        );

        // Refinement must have happened: more cells than the 64 background.
        let out = crate::env::run_cmd(&env, root, "checkMesh", &ctx)
            .expect("checkMesh must run after snappy");
        assert_eq!(out.status_code, Some(0), "checkMesh must exit cleanly");
        let log = out
            .stdout_tail
            .iter()
            .chain(&out.stderr_tail)
            .cloned()
            .collect::<Vec<_>>()
            .join("\n");
        let cells = cell_count(&log).expect("checkMesh must report the cell count");
        assert!(
            cells > 64,
            "refinement happened: {cells} cells must exceed the 64 background cells"
        );
    }
}
