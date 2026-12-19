//! CFD results import — task M5-16 (contracts §13 `import_results`).
//!
//! Turns the finished run's `foamToVTK -legacy` output (task M5-13 reader)
//! and `postProcessing` function-object `.dat` files (task M5-12 parsers)
//! into a [`ResultSet`] with a [`CfdSummary`]:
//!
//! * **Volume mesh** — the `UNSTRUCTURED_GRID` file (`<case>.vtk` or
//!   `internal.vtk`, detected by content: volume cells have VTK cell ids
//!   ≥ 10) becomes `ResultMesh::Unstructured::internal`. Its fields are
//!   filtered to the contracts §12.2 CFD row (`U`, `p`, `T`, `k`, `epsilon`,
//!   `omega`, `nut`, `yPlus`, `wallShearStress` — e.g. foamToVTK's
//!   `vtkValidPointMask` bookkeeping fields are dropped).
//! * **Pressure units** — for incompressible flow OpenFOAM stores the
//!   kinematic pressure p/ρ; every stored `p` field is multiplied by
//!   `plan.reference.rho` so that `p` is always in Pa (contracts §12.2).
//!   Compressible runs already store static pressure in Pa — no conversion
//!   (documented; `plan.compressible` decides).
//! * **Patch files** — per-patch `POLYDATA` files (`<patch>.vtk`) are kept
//!   only for patches referenced in `plan.patches` (part walls + inlet /
//!   outlet) to bound memory; their fields (`p`, `U`, `yPlus`,
//!   `wallShearStress`) ride on the [`SurfacePatch`] so the GUI can show
//!   wall contours via `skin_from_unstructured(patches)`.
//! * **Pressure drop** — for *internal* flow ([`CfdPlan::is_internal`]):
//!   the area-weighted static-pressure average over the inlet patch minus
//!   the outlet patch (per-face linear p: face average of the face's point
//!   values, weighted by the polygon area; kinematic values already
//!   converted to Pa). **External flow v1 always sets `pressure_drop = None`**
//!   even though external cases have box `inlet`/`outlet` patches — the
//!   report shows the force coefficients instead (the Δp of a far-field
//!   box is not a physically meaningful quantity; documented deviation).
//! * **Forces** — the final row of `forces.dat` (legacy layout, carries the
//!   full force *and* moment) → `summary.force`. If only the v2312 split
//!   output exists, `force.dat` supplies total/pressure/viscous and the
//!   `total` vector of `moment.dat` (same column layout, moment values —
//!   see the M5-12 module docs) fills `ForceResult::moment`; the
//!   pressure/viscous moment split is not representable in the contracts
//!   `ForceResult`. `force_history` collects the total force over time.
//! * **Coefficients** — final row of `coefficients.dat` → `Cd`/`Cl`.
//! * **y+** — `yPlus.dat` final rows → `summary.y_plus` per wall patch.
//!   The patch `yPlus` field on the patch mesh is the wall contour source.
//! * **Missing inputs are not errors**: a missing patch file, `forces.dat`,
//!   `coefficients.dat` or `yPlus.dat` yields `None`/empty summary fields
//!   (acceptance criterion). Only a missing volume mesh is a hard error —
//!   without it there is no result at all.
//! * **Steps** — a single step `id = "final"`: label `"Final"` for steady
//!   runs, `"t = <final_time> s"` with `time` set for transient runs (v1
//!   imports the last written time only — the M5-15 note).
//!
//! When several candidates for one file exist (e.g. `postProcessing` keeps
//! output from multiple start times), the most recently modified file wins
//! (ties broken by path for determinism).

use std::collections::{BTreeMap, BTreeSet};
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::{SystemTime, UNIX_EPOCH};

use fema_core::Vec3;
use fema_core::case::AnalysisKind;
use fema_core::math::{cross, norm, sub};
use fema_post::results::{Field, Location};
use fema_post::summary::{CfdSummary, ForceResult, MeshStats, Summary};
use fema_post::vtk_legacy::{LegacyVtk, read_legacy_vtk};
use fema_post::{ResultMesh, ResultSet, ResultStep, SurfacePatch};
use tracing::{debug, info, warn};

use crate::error::CfdError;
use crate::plan::{CfdPlan, PatchKind};
use crate::post_dat::{parse_coeffs, parse_forces, parse_yplus};
use crate::run::CfdRunInfo;

/// Smallest VTK id of a volume cell (10 tet, 12 hex, 13 wedge, 14 pyramid);
/// surface cells are ≤ 9 (task M5-13 dataset-kind detection).
const VTK_FIRST_VOLUME_CELL: u8 = 10;

/// The contracts §12.2 CFD field-name row: only these names are imported
/// from the VTK files.
const CFD_FIELDS: [&str; 9] = [
    "U",
    "p",
    "T",
    "k",
    "epsilon",
    "omega",
    "nut",
    "yPlus",
    "wallShearStress",
];

/// Name of the pressure field as written by OpenFOAM.
const PRESSURE_FIELD: &str = "p";

/// Legacy combined `forces` function-object output (force *and* moment).
const FORCES_DAT: &str = "forces.dat";
/// v2312 split force output (force only, zero moment on its own).
const FORCE_DAT: &str = "force.dat";
/// v2312 split moment output (moment values under the `force.dat` column
/// layout — the `total` vector is the total moment).
const MOMENT_DAT: &str = "moment.dat";
/// `forceCoeffs` function-object output (ESI/OpenCFD naming).
const COEFFICIENTS_DAT: &str = "coefficients.dat";
/// Alternative `forceCoeffs` output name written by some OpenFOAM versions
/// (OpenFOAM's `forceCoeffs` object has used the singular spelling).
const COEFFICIENT_DAT_ALIAS: &str = "coefficient.dat";
/// `yPlus` function-object output.
const YPLUS_DAT: &str = "yPlus.dat";

// ---------------------------------------------------------------------------
// Entry point
// ---------------------------------------------------------------------------

/// Imports the results of a finished CFD run into a [`ResultSet`]
/// (contracts §13 `import_results`).
///
/// `dir` is the OpenFOAM run directory M5-15 executed the case in: the
/// function walks it recursively for the `foamToVTK` legacy VTK output and
/// the `postProcessing` function-object `.dat` files. `info` carries the
/// run metadata (checkMesh summary, iteration count, convergence,
/// residual history) that is not derivable from files.
///
/// # Errors
///
/// [`CfdError::MissingVolumeVtk`] when no volume VTK file is found;
/// [`CfdError::VtkRead`] when a candidate VTK file cannot be parsed;
/// [`CfdError::Io`] when the run directory cannot be traversed or a
/// `.dat`/VTK file cannot be read; [`CfdError::DatNoHeader`] /
/// [`CfdError::DatParse`] for malformed present `.dat` files. Missing
/// `.dat` files and missing *patch* VTK files are **not** errors — they
/// leave the corresponding summary fields `None`/empty.
pub fn import_results(
    plan: &CfdPlan,
    dir: &Path,
    info: &CfdRunInfo,
) -> Result<ResultSet, CfdError> {
    let mut files = Vec::new();
    collect_files(dir, &mut files)?;
    let vtk_files: Vec<&PathBuf> = files
        .iter()
        .filter(|path| {
            path.extension()
                .is_some_and(|ext| ext.eq_ignore_ascii_case("vtk"))
        })
        .collect();
    debug!(dir = %dir.display(), vtk = vtk_files.len(), files = files.len(), "scanning run directory");

    // Parse every VTK candidate once and classify by content (M5-13: volume
    // cells have VTK ids >= 10). Only patches referenced by the plan are
    // retained — other patch files are parsed, classified and dropped.
    let plan_patch_names: BTreeSet<&str> = plan
        .patches
        .iter()
        .map(|patch| patch.name.as_str())
        .collect();
    let mut volume: Option<((SystemTime, PathBuf), LegacyVtk)> = None;
    let mut patch_vtks: BTreeMap<String, ((SystemTime, PathBuf), LegacyVtk)> = BTreeMap::new();
    for path in &vtk_files {
        let vtk = read_legacy_vtk(path).map_err(|source| CfdError::VtkRead {
            path: path.display().to_string(),
            source,
        })?;
        let key = selection_key(path);
        if vtk
            .cells
            .cell_types
            .iter()
            .any(|&cell_type| cell_type >= VTK_FIRST_VOLUME_CELL)
        {
            if volume.as_ref().is_none_or(|(best, _)| key > *best) {
                volume = Some((key, vtk));
            }
        } else if let Some(name) = patch_name(path, &plan_patch_names) {
            if !plan_patch_names.contains(name.as_str()) {
                debug!(patch = %name, file = %path.display(), "patch file not referenced by the plan; ignored");
                continue;
            }
            if patch_vtks.get(&name).is_none_or(|(best, _)| key > *best) {
                patch_vtks.insert(name, (key, vtk));
            }
        }
    }

    let Some((_, volume)) = volume else {
        return Err(CfdError::MissingVolumeVtk {
            dir: dir.display().to_string(),
        });
    };
    let patch_vtks: BTreeMap<String, LegacyVtk> = patch_vtks
        .into_iter()
        .map(|(name, (_, vtk))| (name, vtk))
        .collect();
    info!(
        points = volume.points.len(),
        cells = volume.cells.n_cells(),
        patches = patch_vtks.len(),
        "imported CFD volume mesh"
    );

    // Incompressible OpenFOAM p is kinematic (p/rho) — convert to Pa once.
    // Compressible runs already store static pressure in Pa.
    let convert_pressure = !plan.compressible;
    let rho = plan.reference.rho;

    let patches = build_patches(plan, &patch_vtks, convert_pressure, rho);
    let pressure_drop = compute_pressure_drop(plan, &patches);
    let (force, force_history) = import_forces(&files)?;
    let (drag_coefficient, lift_coefficient) = import_coefficients(&files)?;
    let y_plus = import_yplus(&files)?;
    info!(
        pressure_drop = ?pressure_drop,
        force = force.is_some(),
        drag_coefficient = ?drag_coefficient,
        "imported CFD key results"
    );

    let step = ResultStep {
        id: "final".to_owned(),
        label: step_label(plan, info),
        time: step_time(plan, info),
        frequency_hz: None,
        fields: cfd_fields(&volume.point_fields, convert_pressure, rho)
            .into_iter()
            .chain(cfd_fields(&volume.cell_fields, convert_pressure, rho))
            .collect(),
    };

    let summary = Summary::Cfd(CfdSummary {
        solver: plan.solver.to_owned(),
        iterations: info.iterations,
        converged: info.converged,
        force,
        drag_coefficient,
        lift_coefficient,
        pressure_drop,
        y_plus,
        residual_history: info.residual_history.clone(),
        force_history,
        check_mesh: Some(info.check_mesh.clone()),
        mesh: MeshStats {
            n_nodes: volume.points.len(),
            n_elements: volume.cells.n_cells(),
            min_quality: None,
            avg_quality: None,
        },
    });

    Ok(ResultSet {
        analysis: analysis_kind(plan),
        mesh: ResultMesh::Unstructured {
            internal: Arc::new(volume.cells),
            patches,
        },
        steps: vec![step],
        summary,
    })
}

// ---------------------------------------------------------------------------
// File discovery
// ---------------------------------------------------------------------------

/// Recursively collects regular files under `dir` (directories sorted for
/// deterministic traversal; symlinks are not followed).
fn collect_files(dir: &Path, out: &mut Vec<PathBuf>) -> Result<(), CfdError> {
    let entries = fs::read_dir(dir).map_err(|source| CfdError::Io {
        path: dir.display().to_string(),
        source,
    })?;
    let mut paths: Vec<PathBuf> = Vec::new();
    for entry in entries {
        let entry = entry.map_err(|source| CfdError::Io {
            path: dir.display().to_string(),
            source,
        })?;
        paths.push(entry.path());
    }
    paths.sort();
    for path in paths {
        let Ok(meta) = fs::symlink_metadata(&path) else {
            continue;
        };
        if meta.is_dir() {
            collect_files(&path, out)?;
        } else if meta.is_file() {
            out.push(path);
        }
    }
    Ok(())
}

/// Selection key for duplicate candidates: most recently modified file wins,
/// ties broken by path for determinism.
fn selection_key(path: &Path) -> (SystemTime, PathBuf) {
    let mtime = fs::metadata(path)
        .and_then(|meta| meta.modified())
        .unwrap_or(UNIX_EPOCH);
    (mtime, path.to_path_buf())
}

/// The patch name of a patch VTK file, resolved against the plan's patch
/// names.
///
/// Real `foamToVTK -legacy` writes each patch as
/// `VTK/<patch>/<patch>_<time>.vtk` (the volume as `VTK/<case>_<time>.vtk`),
/// so the file stem alone is `<patch>_<time>`, never the patch name. The
/// parent directory is authoritative when it names a planned patch; the
/// bare stem and the stem with a trailing `_<time>` suffix stripped cover
/// flat and hand-edited layouts. A stem that matches no planned patch is
/// returned as-is so the caller can drop it with a useful `debug!` message.
fn patch_name(path: &Path, plan_patch_names: &BTreeSet<&str>) -> Option<String> {
    let stem = path
        .file_stem()
        .and_then(std::ffi::OsStr::to_str)
        .filter(|stem| !stem.is_empty())?;
    // Authoritative form: VTK/<patch>/<patch>_<time>.vtk.
    if let Some(parent) = path
        .parent()
        .and_then(Path::file_name)
        .and_then(std::ffi::OsStr::to_str)
        && !parent.is_empty()
        && plan_patch_names.contains(parent)
        && (stem == parent || stem.starts_with(&format!("{parent}_")))
    {
        return Some(parent.to_owned());
    }
    // Flat layout: the stem is the patch name.
    if plan_patch_names.contains(stem) {
        return Some(stem.to_owned());
    }
    // Stem with a trailing `_<time>` suffix stripped.
    if let Some((head, tail)) = stem.rsplit_once('_')
        && !head.is_empty()
        && tail.parse::<f64>().is_ok()
        && plan_patch_names.contains(head)
    {
        return Some(head.to_owned());
    }
    Some(stem.to_owned())
}

/// Finds the newest file with exactly `name` under the run directory.
fn find_dat(files: &[PathBuf], name: &str) -> Option<PathBuf> {
    files
        .iter()
        .filter(|path| path.file_name().is_some_and(|file| file == name))
        .max_by_key(|path| selection_key(path))
        .cloned()
}

/// Reads a `.dat` file as text.
fn read_text(path: &Path) -> Result<String, CfdError> {
    fs::read_to_string(path).map_err(|source| CfdError::Io {
        path: path.display().to_string(),
        source,
    })
}

// ---------------------------------------------------------------------------
// Fields
// ---------------------------------------------------------------------------

/// Filters fields to the contracts §12.2 CFD row and converts the pressure
/// field to Pa for incompressible flow (`p × rho`).
fn cfd_fields(fields: &[Field], convert_pressure: bool, rho: f64) -> Vec<Field> {
    fields
        .iter()
        .filter(|field| CFD_FIELDS.contains(&field.name.as_str()))
        .map(|field| {
            if convert_pressure && field.name == PRESSURE_FIELD {
                Field {
                    name: field.name.clone(),
                    location: field.location,
                    components: field.components,
                    data: field.data.iter().map(|value| value * rho).collect(),
                }
            } else {
                field.clone()
            }
        })
        .collect()
}

// ---------------------------------------------------------------------------
// Patches & pressure drop
// ---------------------------------------------------------------------------

/// Builds the [`SurfacePatch`] list in `plan.patches` order; plan patches
/// without a VTK file are skipped (not an error).
fn build_patches(
    plan: &CfdPlan,
    patch_vtks: &BTreeMap<String, LegacyVtk>,
    convert_pressure: bool,
    rho: f64,
) -> Vec<SurfacePatch> {
    let mut patches = Vec::new();
    for patch_plan in &plan.patches {
        let Some(vtk) = patch_vtks.get(&patch_plan.name) else {
            debug!(patch = %patch_plan.name, "no VTK file for planned patch; skipped");
            continue;
        };
        patches.push(SurfacePatch {
            name: patch_plan.name.clone(),
            mesh: vtk.cells.clone(),
            point_fields: cfd_fields(&vtk.point_fields, convert_pressure, rho),
            cell_fields: cfd_fields(&vtk.cell_fields, convert_pressure, rho),
        });
    }
    patches
}

/// Area-weighted static-pressure average [Pa] over one patch, or `None`
/// when the patch has no usable scalar `p` field (missing, wrong entity
/// count, non-scalar, or a degenerate/zero area).
fn patch_pressure_average(patch: &SurfacePatch) -> Option<f64> {
    let field = patch
        .point_fields
        .iter()
        .find(|field| field.name == PRESSURE_FIELD)
        .or_else(|| {
            patch
                .cell_fields
                .iter()
                .find(|field| field.name == PRESSURE_FIELD)
        })?;
    if field.components != 1 {
        warn!(patch = %patch.name, "p field is not a scalar; skipping pressure average");
        return None;
    }
    let per_point = field.location != Location::Cell;
    let expected = if per_point {
        patch.mesh.points.len()
    } else {
        patch.mesh.n_cells()
    };
    if field.n_entities() != expected {
        warn!(
            patch = %patch.name,
            expected,
            got = field.n_entities(),
            "p field entity count does not match the patch mesh; skipping pressure average"
        );
        return None;
    }

    let mut weighted = 0.0;
    let mut total_area = 0.0;
    for cell in 0..patch.mesh.n_cells() {
        let start = patch.mesh.offsets.get(cell).copied()?;
        let end = patch.mesh.offsets.get(cell + 1).copied()?;
        let conn = patch.mesh.connectivity.get(start as usize..end as usize)?;
        let Some(value) = face_pressure_value(field, per_point, cell, conn) else {
            continue;
        };
        let area = polygon_area(&patch.mesh.points, conn);
        if !value.is_finite() || !area.is_finite() {
            continue;
        }
        weighted += area * value;
        total_area += area;
    }
    if total_area > 0.0 {
        Some(weighted / total_area)
    } else {
        warn!(patch = %patch.name, "patch area is zero; skipping pressure average");
        None
    }
}

/// The face-average pressure of one cell: the mean of the cell's point
/// values for point fields, the cell's own value for cell fields.
fn face_pressure_value(field: &Field, per_point: bool, cell: usize, conn: &[u32]) -> Option<f64> {
    if per_point {
        let mut sum = 0.0;
        let mut count = 0usize;
        for &index in conn {
            if let Some(value) = field.data.get(index as usize) {
                sum += value;
                count += 1;
            }
        }
        if count == 0 {
            None
        } else {
            Some(sum / count as f64)
        }
    } else {
        field.data.get(cell).copied()
    }
}

/// Unsigned polygon area of one cell (fan triangulation over the cell's
/// points, `½ Σ |cross|`). Out-of-range connectivity entries contribute
/// zero (the M5-13 parser already rejects inconsistent files).
fn polygon_area(points: &[Vec3], conn: &[u32]) -> f64 {
    if conn.len() < 3 {
        return 0.0;
    }
    let Some(origin) = points.get(conn[0] as usize) else {
        return 0.0;
    };
    let mut area = 0.0;
    for pair in conn[1..].windows(2) {
        let (Some(a), Some(b)) = (
            points.get(pair[0] as usize).map(|p| sub(*p, *origin)),
            points.get(pair[1] as usize).map(|p| sub(*p, *origin)),
        ) else {
            return 0.0;
        };
        area += norm(cross(a, b)) * 0.5;
    }
    area
}

/// Area-weighted static-pressure drop [Pa]: inlet patch average − outlet
/// patch average, for internal flow only.
///
/// External flow always yields `None` (see the module docs): the report
/// shows the force coefficients instead. `None` is also returned when an
/// inlet/outlet patch (or its `p` field) is missing — a warning is logged
/// so the omission is visible.
fn compute_pressure_drop(plan: &CfdPlan, patches: &[SurfacePatch]) -> Option<f64> {
    if !plan.is_internal() {
        debug!("external flow: pressure_drop not computed (set to None by design)");
        return None;
    }
    let inlet = plan
        .patches
        .iter()
        .find(|patch| patch.kind == PatchKind::Inlet)?;
    let outlet = plan
        .patches
        .iter()
        .find(|patch| patch.kind == PatchKind::Outlet)?;
    let inlet_patch = match patches.iter().find(|patch| patch.name == inlet.name) {
        Some(patch) => patch,
        None => {
            warn!(patch = %inlet.name, "inlet patch VTK file missing; pressure_drop set to None");
            return None;
        }
    };
    let outlet_patch = match patches.iter().find(|patch| patch.name == outlet.name) {
        Some(patch) => patch,
        None => {
            warn!(patch = %outlet.name, "outlet patch VTK file missing; pressure_drop set to None");
            return None;
        }
    };
    let Some(p_inlet) = patch_pressure_average(inlet_patch) else {
        warn!(patch = %inlet.name, "inlet patch has no usable p field; pressure_drop set to None");
        return None;
    };
    let Some(p_outlet) = patch_pressure_average(outlet_patch) else {
        warn!(patch = %outlet.name, "outlet patch has no usable p field; pressure_drop set to None");
        return None;
    };
    Some(p_inlet - p_outlet)
}

// ---------------------------------------------------------------------------
// .dat imports
// ---------------------------------------------------------------------------

/// The imported force data: the final [`ForceResult`] (or `None` when no
/// forces file exists) plus the total-force history.
type ForceImport = (Option<ForceResult>, Vec<(f64, Vec3)>);

/// Imports the force series: legacy `forces.dat` preferred (it carries the
/// moment), v2312 `force.dat` + `moment.dat` as the fallback.
fn import_forces(files: &[PathBuf]) -> Result<ForceImport, CfdError> {
    if let Some(path) = find_dat(files, FORCES_DAT) {
        let series = parse_forces(&read_text(&path)?)?;
        return Ok(finish_force_series(&series));
    }
    if let Some(path) = find_dat(files, FORCE_DAT) {
        let series = parse_forces(&read_text(&path)?)?;
        let mut merged = finish_force_series(&series);
        // The split `force.dat` leaves the moment at zero (M5-12 note);
        // `moment.dat` carries the same column layout with moment values,
        // so its `total` vector is the total moment.
        if let Some(moment_path) = find_dat(files, MOMENT_DAT) {
            let moments = parse_forces(&read_text(&moment_path)?)?;
            if let (Some(force), Some((_, moment))) = (merged.0.as_mut(), moments.last()) {
                force.moment = moment.total;
            }
        }
        return Ok(merged);
    }
    warn!("no forces.dat / force.dat found; summary force set to None");
    Ok((None, Vec::new()))
}

/// The final [`ForceResult`] of a parsed force series plus the total-force
/// history.
fn finish_force_series(series: &[(f64, ForceResult)]) -> (Option<ForceResult>, Vec<(f64, Vec3)>) {
    let history = series
        .iter()
        .map(|(time, force)| (*time, force.total))
        .collect();
    (series.last().map(|(_, force)| force.clone()), history)
}

/// Imports the final `Cd`/`Cl` from `coefficients.dat` (accepting the
/// singular `coefficient.dat` spelling when the plural file is absent).
fn import_coefficients(files: &[PathBuf]) -> Result<(Option<f64>, Option<f64>), CfdError> {
    let Some(path) =
        find_dat(files, COEFFICIENTS_DAT).or_else(|| find_dat(files, COEFFICIENT_DAT_ALIAS))
    else {
        debug!("no coefficients.dat/coefficient.dat found; drag/lift coefficients set to None");
        return Ok((None, None));
    };
    let series = parse_coeffs(&read_text(&path)?)?;
    Ok(series
        .last()
        .map_or((None, None), |(_, cd, cl)| (Some(*cd), Some(*cl))))
}

/// Imports the final per-patch `y+` statistics from `yPlus.dat`.
fn import_yplus(files: &[PathBuf]) -> Result<Vec<fema_post::YPlusStats>, CfdError> {
    let Some(path) = find_dat(files, YPLUS_DAT) else {
        debug!("no yPlus.dat found; y_plus left empty");
        return Ok(Vec::new());
    };
    parse_yplus(&read_text(&path)?)
}

// ---------------------------------------------------------------------------
// Step & analysis metadata
// ---------------------------------------------------------------------------

/// The single imported step's label: `"Final"` for steady runs, `"t = … s"`
/// for transient runs with a parseable final time.
fn step_label(plan: &CfdPlan, info: &CfdRunInfo) -> String {
    match step_time(plan, info) {
        Some(time) => format!("t = {time} s"),
        None => "Final".to_owned(),
    }
}

/// The step time: the parsed `final_time` for transient runs (v1 imports
/// the last written time only — the M5-15 note), `None` for steady runs.
fn step_time(plan: &CfdPlan, info: &CfdRunInfo) -> Option<f64> {
    if !plan.transient {
        return None;
    }
    let time = info.final_time.trim().parse::<f64>().ok();
    if time.is_none() {
        warn!(final_time = %info.final_time, "transient run: final_time is not a number; step time left unset");
    }
    time
}

/// The analysis kind implied by the plan's compressible/transient flags
/// (the plan carries them instead of the enum, so it is derived here).
fn analysis_kind(plan: &CfdPlan) -> AnalysisKind {
    match (plan.compressible, plan.transient) {
        (false, false) => AnalysisKind::CfdIncompressibleSteady,
        (false, true) => AnalysisKind::CfdIncompressibleTransient,
        (true, false) => AnalysisKind::CfdCompressibleSteady,
        (true, true) => AnalysisKind::CfdCompressibleTransient,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;

    /// Two triangles of unequal area (0.5 and 2.0) with different point
    /// values: the area-weighted average beats the plain face mean.
    fn skewed_patch(p: &[f64]) -> SurfacePatch {
        SurfacePatch {
            name: "walls".to_owned(),
            mesh: fema_post::UnstructuredMesh {
                // Quad fan: triangle (0,1,2) area 0.5, triangle (0,2,3)
                // area 2.0 → total 2.5.
                points: vec![
                    [0.0, 0.0, 0.0],
                    [1.0, 0.0, 0.0],
                    [1.0, 1.0, 0.0],
                    [0.0, 4.0, 0.0],
                ],
                connectivity: vec![0, 1, 2, 0, 2, 3],
                offsets: vec![0, 3, 6],
                cell_types: vec![5, 5],
            },
            point_fields: vec![Field::scalar(PRESSURE_FIELD, Location::Point, p.to_vec())],
            cell_fields: Vec::new(),
        }
    }

    /// The average weights each face average by its area: face averages
    /// 200 (area 0.5) and 400/3 (area 2.0) → (100 + 266.67)/2.5 ≈ 146.67,
    /// while the plain mean of the face averages would be ≈ 166.67.
    #[test]
    fn pressure_average_is_area_weighted() {
        let patch = skewed_patch(&[0.0, 200.0, 400.0, 0.0]);
        let avg = patch_pressure_average(&patch).expect("average");
        let face_avg_1 = (0.0 + 200.0 + 400.0) / 3.0; // 200 on area 0.5
        let face_avg_2 = (0.0 + 400.0 + 0.0) / 3.0; // 400/3 on area 2.0
        let expected = (face_avg_1 * 0.5 + face_avg_2 * 2.0) / 2.5;
        assert_relative_eq!(avg, expected, epsilon = 1e-12);
        let plain_mean = (face_avg_1 + face_avg_2) / 2.0;
        assert!(
            (avg - plain_mean).abs() > 1.0,
            "area weighting must differ from the plain face mean"
        );
    }

    /// A cell-field p (per-cell values) is averaged without point mixing.
    #[test]
    fn pressure_average_supports_cell_fields() {
        let mut patch = skewed_patch(&[]);
        patch.point_fields.clear();
        patch.cell_fields = vec![Field::scalar(
            PRESSURE_FIELD,
            Location::Cell,
            vec![10.0, 50.0],
        )];
        let avg = patch_pressure_average(&patch).expect("average");
        let expected = (10.0 * 0.5 + 50.0 * 2.0) / 2.5;
        assert_relative_eq!(avg, expected, epsilon = 1e-12);
    }

    /// A patch without a (usable) `p` field yields `None`, not an error.
    #[test]
    fn pressure_average_is_none_without_usable_p() {
        let mut patch = skewed_patch(&[1.0, 2.0, 3.0, 4.0]);

        patch.point_fields.clear();
        assert_eq!(patch_pressure_average(&patch), None, "no p field");

        // Wrong entity count.
        patch.point_fields = vec![Field::scalar(PRESSURE_FIELD, Location::Point, vec![1.0])];
        assert_eq!(
            patch_pressure_average(&patch),
            None,
            "entity count mismatch"
        );

        // Non-scalar p.
        patch.point_fields = vec![Field::vector(
            PRESSURE_FIELD,
            Location::Point,
            &[[1.0, 0.0, 0.0]; 4],
        )];
        assert_eq!(patch_pressure_average(&patch), None, "non-scalar p");
    }
}
