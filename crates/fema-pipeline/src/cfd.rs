//! Pipeline CFD stage — task M5-18 (contracts §13, §12.4, §15).
//!
//! [`run_cfd`] drives `analysis = "cfd.*"` cases from a validated
//! [`LoadedCase`] to stored results and back to the report stage:
//!
//! 1. **Geometry import** (M1-23): [`fema_geometry::load_geometry`] builds the
//!    surface [`GeometryModel`] with work directory `<results>/mesh/`
//!    (`.msh` input is read directly; `.step`/`.stl` run the gmsh surface
//!    preview there). Load failures are attributed to [`Stage::Geometry`].
//!    CFD never needs a Tet10 volume mesh. The model is saved as
//!    `<results>/mesh/geometry.json` (contracts §12.4 optional artifact)
//!    *after* `plan_case` accepts the case.
//! 2. **Plan + write** under [`Stage::CfdSetup`]: `plan_case` validates the
//!    BC completeness and patch naming (contracts §13) *before* the
//!    `geometry.json` artifact, the `<results>/openfoam/` case directory or
//!    any OpenFOAM case file is written (geometry import may already have
//!    written surface-preview work files under `<results>/mesh/`), then
//!    `write_case` assembles the OpenFOAM case under `<results>/openfoam/`
//!    (including the surface STL and a `case.toml` provenance copy).
//! 3. **Mesh-only** ([`StopAfter::Mesh`]): `run_case_mesh` runs `blockMesh` →
//!    `surfaceFeatureExtract` → `snappyHexMesh -overwrite` → `checkMesh` and
//!    stops; no solver log is produced, the summary is `None`, the quality
//!    report stays `None` (no Tet10 mesh) and the typed `checkMesh` summary
//!    is returned in `CfdRunOutcome::check_mesh`.
//! 4. **Solve** ([`StopAfter::Solve`] / [`StopAfter::All`]): `run_case` runs
//!    the mesh steps, the solver (serial or decompose/mpirun/reconstruct)
//!    and `foamToVTK -case '<results>/openfoam/' -ascii -latestTime -legacy`.
//! 5. **Full run** ([`StopAfter::All`]): `import_results` (M5-16) reads the
//!    VTK + `.dat` files into a [`ResultSet`] with `ResultMesh::Unstructured`
//!    and a `CfdSummary`; the unstructured mesh is stored with
//!    [`ResultsDir::write_unstructured`], the result set (fields +
//!    `summary.json` + manifest) with [`ResultsDir::write_result_set`], and
//!    the VTK files are copied into `<results>/vtk/cfd/` (recorded in
//!    `manifest.vtk_files` when `[output] vtk` is true). The returned summary
//!    then drives the pipeline report stage (key results + residual/y+
//!    tables in `fema-report`).
//!
//! # Paths and conventions
//!
//! * OpenFOAM case directory: `<results>/openfoam/` (contracts §12.4).
//! * Per-tool logs: `run_case`/`run_case_mesh` write
//!   `<case-dir>/logs/openfoam/<tool>.log`; after every OpenFOAM phase —
//!   success *or* failure — the pipeline moves them to the contracts §12.4
//!   location `<results>/logs/openfoam/<tool>.log` (leaving the case
//!   directory clean). On failure a [`CfdError::RunStep`] log path is
//!   rewritten to the relocated contract path before the error is returned.
//! * VTK export (`foamToVTK`): every command of `run_case` executes with its
//!   working directory set to `<results>/openfoam/` (the case directory) and
//!   the export explicitly passes `-case '<results>/openfoam/'` and
//!   `-legacy`: `foamToVTK -case '<dir>' -ascii -latestTime -legacy`.
//!   `-legacy` is required because ESI v2312 defaults to XML VTK while
//!   `import_results` reads legacy `.vtk` files. It writes its legacy ASCII
//!   output under the default OpenFOAM output directory `<case>/VTK/` (i.e.
//!   `<results>/openfoam/VTK/`, containing the volume `.vtk` plus one
//!   `<patch>.vtk` per patch). `import_results` scans the case directory
//!   recursively (it finds both `<case>/VTK/` and `postProcessing/`). After
//!   import, [`copy_vtk_files`] collects every `.vtk` file under
//!   `<results>/openfoam/` and copies them into `<results>/vtk/cfd/`
//!   (flattened by file name, deduplicated deterministically), which is the
//!   location recorded in `manifest.vtk_files`.
//! * Validation-style `CfdError`s (`InvalidCase`, `InvalidPlan`,
//!   `UnknownFluid`, `AmbiguousPatch`, `SolidNameCollision`, `LeakySurface`,
//!   `UnusableSurface`) map to [`PipelineError::Validation`] so the CLI maps
//!   them to exit code 2. Their [`Diagnostic::path`] carries the actual
//!   case-file entry extracted from the error (`bc[i].group`, `cfd.*`,
//!   `geometry.file`, `cfd.fluid`, …), never a generic `"cfd"`/`"geometry"`
//!   literal; `CfdError::Tool` maps to [`PipelineError::Tool`] (exit 3) and
//!   cancellation to [`PipelineError::Cancelled`] (exit 130).

use std::collections::BTreeSet;
use std::path::{Path, PathBuf};

use anyhow::anyhow;

use fema_cfd::{CfdError, CfdPlan, import_results, plan_case, run_case, run_case_mesh, write_case};
use fema_core::case::{Diagnostic, LoadedCase, Severity, ValidationReport};
use fema_core::progress::{LogLevel, RunContext, Stage};
use fema_geometry::load_geometry;
use fema_post::{CheckMeshSummary, ResultMesh, ResultSet, ResultsDir, Summary};

use crate::error::PipelineError;
use crate::options::StopAfter;

/// Outcome of the CFD pipeline arm (task M5-18): the summary of a full run
/// (if any) and the typed `checkMesh` summary produced by the mesh phase.
pub(crate) struct CfdRunOutcome {
    /// `Some(Summary::Cfd(..))` only for a full [`StopAfter::All`] run.
    pub summary: Option<Summary>,
    /// Typed `checkMesh` summary from `run_case_mesh` / `CfdRunInfo`; `None`
    /// only if the mesh phase did not complete.
    pub check_mesh: Option<CheckMeshSummary>,
}

/// Runs the complete CFD pipeline arm (task M5-18).
///
/// Returns `summary = None` for [`StopAfter::Mesh`] and [`StopAfter::Solve`]
/// (no summary is produced), and `Some(Summary::Cfd(..))` for a full
/// [`StopAfter::All`] run after storing the results. `check_mesh` carries the
/// typed `checkMesh` summary for the mesh-only and full/solve runs. The
/// caller (`stages::run_loaded`) then invokes the report stage when formats
/// are requested.
///
/// # Errors
/// [`PipelineError::Validation`] for plan/case/patch/geometry validation
/// failures; [`PipelineError::Tool`] when OpenFOAM is missing;
/// [`PipelineError::Cancelled`] on cancellation; [`PipelineError::Stage`]
/// naming the failing CFD stage otherwise.
pub(crate) fn run_cfd(
    case: &LoadedCase,
    results: &ResultsDir,
    stop_after: StopAfter,
    ctx: &RunContext,
) -> Result<CfdRunOutcome, PipelineError> {
    ctx.check()?;
    let openfoam_dir = results.path("openfoam");
    let mesh_dir = results.path("mesh");

    // --- Geometry import (M1-23): a surface for STL export; no volume mesh.
    // `load_geometry` reports its own Stage::Geometry event; failures are
    // attributed to Stage::Geometry as well.
    let geometry = load_geometry(&case.case.geometry, &case.dir, &mesh_dir, ctx)
        .map_err(|err| PipelineError::stage(Stage::Geometry, err))?;
    ctx.check()?;

    // --- Plan (validates BC completeness/naming with case-file paths before
    // saving geometry.json or writing any OpenFOAM case file) and write the
    // OpenFOAM case into <results>/openfoam/.
    let plan = ctx.stage_with_summary(Stage::CfdSetup, || {
        let result = (|| -> Result<CfdPlan, PipelineError> {
            let plan = plan_case(case, &geometry)
                .map_err(|err| map_cfd_error(case, Stage::CfdSetup, err))?;
            let geometry_json = mesh_dir.join("geometry.json");
            geometry.save_json(&geometry_json).map_err(|err| {
                PipelineError::stage(
                    Stage::CfdSetup,
                    anyhow!("writing {}: {err}", geometry_json.display()),
                )
            })?;
            std::fs::create_dir_all(&openfoam_dir).map_err(|err| {
                PipelineError::stage(
                    Stage::CfdSetup,
                    anyhow!("creating {}: {err}", openfoam_dir.display()),
                )
            })?;
            write_case(&plan, &case.case, &geometry, &openfoam_dir)
                .map_err(|err| map_cfd_error(case, Stage::CfdSetup, err))?;
            Ok(plan)
        })();
        let summary = match &result {
            Ok(plan) => Some(format!(
                "{}: {}×{}×{} background cells, {} patches",
                plan.solver,
                plan.cells[0],
                plan.cells[1],
                plan.cells[2],
                plan.patches.len()
            )),
            Err(err) => Some(format!("failed: {err}")),
        };
        (result, summary)
    })?;

    // --- Mesh-only stop (`fema mesh`): blockMesh + snappy + checkMesh only.
    if stop_after == StopAfter::Mesh {
        ctx.check()?;
        let run = run_case_mesh(&plan, &openfoam_dir, ctx);
        let check_mesh = finish_openfoam_phase(case, results, &openfoam_dir, Stage::CfdMesh, run)?;
        ctx.log(
            LogLevel::Info,
            "fema",
            format!(
                "case '{}': CFD mesh ready ({} cells, {} faces, checkMesh {})",
                case.case.case.name,
                check_mesh.cells,
                check_mesh.faces,
                if check_mesh.ok { "OK" } else { "failed" }
            ),
        );
        return Ok(CfdRunOutcome {
            summary: None,
            check_mesh: Some(check_mesh),
        });
    }

    // --- Solve (plus the bundled v1 last-time VTK export).
    ctx.check()?;
    let run = run_case(&plan, &openfoam_dir, ctx);
    let info = finish_openfoam_phase(case, results, &openfoam_dir, Stage::CfdSolve, run)?;
    let check_mesh = Some(info.check_mesh.clone());

    // StopAfter::Solve: solved (and exported by M5-15's run_case) but no
    // result import, no storage, no summary — mirrors the FEM Solve stop.
    if stop_after == StopAfter::Solve {
        return Ok(CfdRunOutcome {
            summary: None,
            check_mesh,
        });
    }

    // --- Import the finished run's VTK + postProcessing .dat files.
    ctx.check()?;
    let result_set = ctx
        .stage(Stage::PostProcess, || {
            import_results(&plan, &openfoam_dir, &info)
        })
        .map_err(|err| map_cfd_error(case, Stage::PostProcess, err))?;

    // --- Store mesh + result set (summary.json, fields, manifest), copy
    // the VTK output under vtk/cfd/ and record it in the manifest.
    ctx.check()?;
    ctx.stage(Stage::WriteResults, || {
        write_results(case, results, &openfoam_dir, &result_set)
    })?;

    Ok(CfdRunOutcome {
        summary: Some(result_set.summary.clone()),
        check_mesh,
    })
}

/// Completes one OpenFOAM phase (`run_case_mesh` / `run_case`): always
/// relocates the per-tool logs to `<results>/logs/openfoam/` (whether the
/// phase succeeded or failed), rewrites a failing [`CfdError::RunStep`] log
/// path to the relocated contract path, and maps the result.
fn finish_openfoam_phase<T>(
    case: &LoadedCase,
    results: &ResultsDir,
    openfoam_dir: &Path,
    stage: Stage,
    result: Result<T, CfdError>,
) -> Result<T, PipelineError> {
    let relocation = relocate_openfoam_logs(results, openfoam_dir);
    let mapped = match result {
        Ok(value) => Ok(value),
        Err(err) => Err(map_cfd_error(
            case,
            stage,
            rewrite_relocated_run_step(err, results, openfoam_dir),
        )),
    };
    match (mapped, relocation) {
        (Ok(value), Ok(())) => Ok(value),
        (Err(err), Ok(())) => Err(err),
        (Err(err), Err(relocation_err)) => {
            tracing::warn!(
                error = %relocation_err,
                "relocating OpenFOAM logs failed after the OpenFOAM phase failed"
            );
            Err(err)
        }
        (Ok(_), Err(relocation_err)) => Err(relocation_err),
    }
}

/// Rewrites a [`CfdError::RunStep`]'s `log_path` from the temporary
/// `<openfoam>/logs/openfoam/<tool>.log` location to the contracts §12.4
/// `<results>/logs/openfoam/<tool>.log` path when the log was relocated.
fn rewrite_relocated_run_step(
    error: CfdError,
    results: &ResultsDir,
    openfoam_dir: &Path,
) -> CfdError {
    match error {
        CfdError::RunStep {
            step,
            log_path,
            message,
        } => {
            let source_prefix = openfoam_dir.join("logs").join("openfoam");
            let path = Path::new(&log_path);
            let target = path
                .strip_prefix(&source_prefix)
                .ok()
                .map(|relative| results.path("logs").join("openfoam").join(relative))
                .or_else(|| {
                    path.file_name()
                        .map(|name| results.path("logs").join("openfoam").join(name))
                });
            let log_path = match target {
                Some(target) if target.is_file() => target.display().to_string(),
                _ => log_path,
            };
            CfdError::RunStep {
                step,
                log_path,
                message,
            }
        }
        other => other,
    }
}

/// Writes the CFD results under [`Stage::WriteResults`]: unstructured mesh
/// (M0-15 `write_unstructured`), fields + `summary.json` + manifest
/// (`write_result_set`), the `vtk/cfd/` copy and its manifest entry.
fn write_results(
    case: &LoadedCase,
    results: &ResultsDir,
    openfoam_dir: &Path,
    result_set: &ResultSet,
) -> Result<(), PipelineError> {
    let ResultMesh::Unstructured { internal, patches } = &result_set.mesh else {
        return Err(PipelineError::stage(
            Stage::WriteResults,
            anyhow!("CFD import produced a non-unstructured result mesh"),
        ));
    };
    results
        .write_unstructured(internal, patches)
        .map_err(|err| PipelineError::stage(Stage::WriteResults, err))?;
    results
        .write_result_set(result_set, &case.case.case.name)
        .map_err(|err| PipelineError::stage(Stage::WriteResults, err))?;
    let vtk_files = if case.case.output.vtk {
        copy_vtk_files(openfoam_dir, &results.path("vtk/cfd"))?
    } else {
        Vec::new()
    };
    results
        .update_manifest(|manifest| manifest.vtk_files = vtk_files)
        .map_err(|err| PipelineError::stage(Stage::WriteResults, err))?;
    Ok(())
}

/// Moves `<openfoam>/logs/openfoam/*.log` to `<results>/logs/openfoam/`
/// (contracts §12.4 layout) after every OpenFOAM phase, success or failure.
fn relocate_openfoam_logs(results: &ResultsDir, openfoam_dir: &Path) -> Result<(), PipelineError> {
    let source = openfoam_dir.join("logs").join("openfoam");
    if !source.is_dir() {
        return Ok(());
    }
    let target = results.path("logs").join("openfoam");
    std::fs::create_dir_all(&target).map_err(|err| {
        PipelineError::stage(
            Stage::CfdExport,
            anyhow!("creating {}: {err}", target.display()),
        )
    })?;
    let entries = std::fs::read_dir(&source).map_err(|err| {
        PipelineError::stage(
            Stage::CfdExport,
            anyhow!("reading {}: {err}", source.display()),
        )
    })?;
    let mut paths: Vec<PathBuf> = Vec::new();
    for entry in entries {
        let entry = entry.map_err(|err| {
            PipelineError::stage(
                Stage::CfdExport,
                anyhow!("reading {}: {err}", source.display()),
            )
        })?;
        paths.push(entry.path());
    }
    paths.sort();
    for from in paths {
        let metadata = std::fs::metadata(&from).map_err(|err| {
            PipelineError::stage(
                Stage::CfdExport,
                anyhow!("reading {}: {err}", from.display()),
            )
        })?;
        if !metadata.is_file() {
            continue;
        }
        let Some(name) = from.file_name() else {
            continue;
        };
        let to = target.join(name);
        std::fs::rename(&from, &to)
            .or_else(|_| -> std::io::Result<()> {
                std::fs::copy(&from, &to)?;
                std::fs::remove_file(&from)?;
                Ok(())
            })
            .map_err(|err| {
                PipelineError::stage(
                    Stage::CfdExport,
                    anyhow!("moving log {} to {}: {err}", from.display(), to.display()),
                )
            })?;
    }
    // Best-effort cleanup of the now-empty temporary log directories.
    let _ = std::fs::remove_dir(&source);
    let _ = std::fs::remove_dir(openfoam_dir.join("logs"));
    Ok(())
}

/// Copies every `.vtk` file under `openfoam_dir` (normally
/// `<openfoam>/VTK/`) into `vtk_cfd_dir`, returning the results-relative
/// paths (`vtk/cfd/<file>`) for `manifest.vtk_files`.
fn copy_vtk_files(openfoam_dir: &Path, vtk_cfd_dir: &Path) -> Result<Vec<String>, PipelineError> {
    let mut sources = Vec::new();
    collect_vtk_files(openfoam_dir, &mut sources)?;
    sources.sort();
    if sources.is_empty() {
        return Ok(Vec::new());
    }
    std::fs::create_dir_all(vtk_cfd_dir).map_err(|err| {
        PipelineError::stage(
            Stage::WriteResults,
            anyhow!("creating {}: {err}", vtk_cfd_dir.display()),
        )
    })?;
    let mut used = BTreeSet::new();
    let mut files = Vec::with_capacity(sources.len());
    for source in sources {
        let name = unique_vtk_name(openfoam_dir, &source, &mut used);
        let target = vtk_cfd_dir.join(&name);
        std::fs::copy(&source, &target).map_err(|err| {
            PipelineError::stage(
                Stage::WriteResults,
                anyhow!(
                    "copying {} to {}: {err}",
                    source.display(),
                    target.display()
                ),
            )
        })?;
        files.push(format!("vtk/cfd/{name}"));
    }
    files.sort();
    Ok(files)
}

/// Recursively collects regular `.vtk` files under `dir` (directories
/// sorted for deterministic ordering; symlinks are not followed).
fn collect_vtk_files(dir: &Path, out: &mut Vec<PathBuf>) -> Result<(), PipelineError> {
    let entries = std::fs::read_dir(dir).map_err(|err| {
        PipelineError::stage(
            Stage::WriteResults,
            anyhow!("reading {}: {err}", dir.display()),
        )
    })?;
    let mut paths = Vec::new();
    for entry in entries {
        let entry = entry.map_err(|err| {
            PipelineError::stage(
                Stage::WriteResults,
                anyhow!("reading {}: {err}", dir.display()),
            )
        })?;
        paths.push(entry.path());
    }
    paths.sort();
    for path in paths {
        let metadata = std::fs::symlink_metadata(&path).map_err(|err| {
            PipelineError::stage(
                Stage::WriteResults,
                anyhow!("reading {}: {err}", path.display()),
            )
        })?;
        if metadata.is_dir() {
            collect_vtk_files(&path, out)?;
        } else if metadata.is_file()
            && path
                .extension()
                .is_some_and(|ext| ext.eq_ignore_ascii_case("vtk"))
        {
            out.push(path);
        }
    }
    Ok(())
}

/// Deterministic flattened target file name for one VTK source file.
fn unique_vtk_name(openfoam_dir: &Path, source: &Path, used: &mut BTreeSet<String>) -> String {
    let file_name = source
        .file_name()
        .map(|name| name.to_string_lossy().into_owned())
        .unwrap_or_else(|| "output.vtk".to_owned());
    if used.insert(file_name.clone()) {
        return file_name;
    }
    let relative = source.strip_prefix(openfoam_dir).unwrap_or(source);
    let mut candidate = relative
        .components()
        .map(|component| component.as_os_str().to_string_lossy().into_owned())
        .collect::<Vec<_>>()
        .join("_");
    if candidate.is_empty() {
        candidate = file_name;
    }
    if used.insert(candidate.clone()) {
        return candidate;
    }
    let stem = source
        .file_stem()
        .map(|stem| stem.to_string_lossy().into_owned())
        .unwrap_or_else(|| "output".to_owned());
    let mut counter = 2u32;
    loop {
        let next = format!("{stem}_{counter}.vtk");
        if used.insert(next.clone()) {
            return next;
        }
        counter = counter.saturating_add(1);
    }
}

/// Maps a [`CfdError`] to a [`PipelineError`], keeping user/validation
/// errors as [`PipelineError::Validation`] (CLI exit 2), tool errors as
/// [`PipelineError::Tool`] (exit 3) and cancellation as
/// [`PipelineError::Cancelled`] (exit 130). Validation diagnostics carry the
/// actual case-file entry path derived from `error` and `case` (contracts
/// §17), never a bare `"cfd"`/`"geometry"` literal.
fn map_cfd_error(case: &LoadedCase, stage: Stage, error: CfdError) -> PipelineError {
    match &error {
        CfdError::InvalidCase(raw) => {
            let prefix = format!("{}: ", case.path.display());
            let stripped = raw.strip_prefix(&prefix).unwrap_or(raw);
            if let Some((entry, detail)) = split_case_entry(stripped) {
                let message = if raw.starts_with(&prefix) {
                    detail.to_owned()
                } else {
                    format!("{}: {detail}", case.path.display())
                };
                return cfd_validation_error(entry, message);
            }
            return cfd_validation_error(&case.path.display().to_string(), raw.clone());
        }
        CfdError::InvalidPlan(_) => {
            return cfd_validation_error(&case.path.display().to_string(), error.to_string());
        }
        CfdError::UnknownFluid { .. } => {
            return cfd_validation_error("cfd.fluid", error.to_string());
        }
        CfdError::AmbiguousPatch { first, .. } => {
            return cfd_validation_error(&format!("groups.{first}"), error.to_string());
        }
        CfdError::SolidNameCollision { groups, name } => {
            let path = groups
                .first()
                .map(|group| format!("groups.{group}"))
                .unwrap_or_else(|| format!("groups.{name}"));
            return cfd_validation_error(&path, error.to_string());
        }
        CfdError::LeakySurface { .. } | CfdError::UnusableSurface(_) => {
            let geometry_path = case.geometry_path();
            return cfd_validation_error(
                "geometry.file",
                format!("{}: {error}", geometry_path.display()),
            );
        }
        _ => {}
    }
    match error {
        CfdError::Tool(error) => PipelineError::Tool(error),
        CfdError::Cancelled(cancelled) => PipelineError::Cancelled(cancelled),
        other => PipelineError::stage(stage, other),
    }
}

/// Splits a `fema-cfd` case error message into `(case-entry path, detail)`:
/// `"bc[0].group: unknown group 'x'"` → `("bc[0].group", "unknown group 'x'")`,
/// `"cfd.mesh.background_size = 0 must be > 0"` →
/// `("cfd.mesh.background_size", "0 must be > 0")`. Returns `None` when the
/// message does not start with a recognizable entry path.
fn split_case_entry(message: &str) -> Option<(&str, &str)> {
    let colon = message.find(": ");
    let equals = message.find(" = ");
    let (end, detail_start) = match (colon, equals) {
        (Some(c), Some(e)) if e < c => (e, e + 3),
        (Some(c), _) => (c, c + 2),
        (None, Some(e)) => (e, e + 3),
        (None, None) => return None,
    };
    let entry = &message[..end];
    if entry.is_empty()
        || !entry
            .chars()
            .all(|ch| ch.is_ascii_alphanumeric() || matches!(ch, '_' | '.' | '[' | ']'))
    {
        return None;
    }
    Some((entry, &message[detail_start..]))
}

/// Wraps a validation-style CFD message as a [`PipelineError::Validation`]
/// diagnostic naming `path` (displaying the message verbatim, which already
/// carries the case-file path / entry path from `fema-cfd`).
fn cfd_validation_error(path: &str, message: String) -> PipelineError {
    PipelineError::Validation(ValidationReport {
        diagnostics: vec![Diagnostic {
            severity: Severity::Error,
            path: path.to_owned(),
            message,
        }],
    })
}

#[cfg(test)]
mod tests {
    use fema_core::case::Case;

    use super::*;

    fn loaded_case(path: &str) -> LoadedCase {
        let case = Case::from_toml_str(
            r#"
[case]
name = "demo"
analysis = "cfd.incompressible.steady"

[geometry]
file = "part.stl"

[cfd]
type = "external"
fluid = "air"

[cfd.domain]
upstream = 1.0
downstream = 1.0
lateral = 1.0

[cfd.mesh]
background_size = 0.1
surface_level = [1, 1]
"#,
        )
        .expect("minimal CFD case parses");
        LoadedCase {
            case,
            path: PathBuf::from(path),
            dir: PathBuf::from("cases"),
        }
    }

    fn diagnostic_of(err: PipelineError) -> Diagnostic {
        let PipelineError::Validation(report) = err else {
            panic!("expected Validation, got {err:?}");
        };
        report
            .diagnostics
            .into_iter()
            .next()
            .expect("one diagnostic")
    }

    #[test]
    fn invalid_cfd_case_maps_to_validation_error_with_entry_path() {
        let case = loaded_case("cases/a.toml");
        let err = map_cfd_error(
            &case,
            Stage::CfdSetup,
            CfdError::InvalidCase(
                "cases/a.toml: bc[0].group: unknown group 'inlet_typo'".to_owned(),
            ),
        );
        let diagnostic = diagnostic_of(err);
        assert_eq!(diagnostic.severity, Severity::Error);
        assert_eq!(diagnostic.path, "bc[0].group");
        assert!(
            diagnostic.message.contains("inlet_typo"),
            "{:?}",
            diagnostic.message
        );
        assert!(
            !diagnostic.message.contains("cases/a.toml: bc[0].group:"),
            "entry path/duplicate prefix must not be repeated in the message: {:?}",
            diagnostic.message
        );

        let err = map_cfd_error(
            &case,
            Stage::CfdSetup,
            CfdError::InvalidCase("cfd.mesh.background_size = 0 must be > 0".to_owned()),
        );
        let diagnostic = diagnostic_of(err);
        assert_eq!(diagnostic.path, "cfd.mesh.background_size");
        assert!(diagnostic.message.contains("must be > 0"));
        assert!(
            diagnostic.message.contains("cases/a.toml"),
            "message from write_case must gain the case path: {:?}",
            diagnostic.message
        );
    }

    #[test]
    fn geometry_validation_diagnostics_use_geometry_file_path() {
        let case = loaded_case("cases/a.toml");
        let err = map_cfd_error(
            &case,
            Stage::CfdSetup,
            CfdError::LeakySurface {
                open_edges: 1,
                nonmanifold_edges: 0,
                inconsistent_edges: 0,
                example: String::new(),
            },
        );
        let diagnostic = diagnostic_of(err);
        assert_eq!(diagnostic.path, "geometry.file");
        assert!(
            diagnostic.message.contains("part.stl"),
            "geometry error must name the geometry file: {:?}",
            diagnostic.message
        );
        let err = map_cfd_error(
            &case,
            Stage::CfdSetup,
            CfdError::UnusableSurface("empty surface".to_owned()),
        );
        let diagnostic = diagnostic_of(err);
        assert_eq!(diagnostic.path, "geometry.file");
        assert!(diagnostic.message.contains("empty surface"));
    }

    #[test]
    fn fluid_and_patch_validation_diagnostics_use_case_entries() {
        let case = loaded_case("cases/a.toml");
        let diagnostic = diagnostic_of(map_cfd_error(
            &case,
            Stage::CfdSetup,
            CfdError::UnknownFluid {
                name: "ari".to_owned(),
                suggestion: Some("air".to_owned()),
            },
        ));
        assert_eq!(diagnostic.path, "cfd.fluid");
        assert!(diagnostic.message.contains("ari"));

        let diagnostic = diagnostic_of(map_cfd_error(
            &case,
            Stage::CfdSetup,
            CfdError::AmbiguousPatch {
                face: 4,
                first: "wall_a".to_owned(),
                second: "wall_b".to_owned(),
            },
        ));
        assert_eq!(diagnostic.path, "groups.wall_a");
        assert!(diagnostic.message.contains("wall_b"));
    }

    #[test]
    fn tool_and_cancel_errors_keep_their_pipeline_variants() {
        let case = loaded_case("cases/a.toml");
        let tool = fema_core::ToolError::NotFound {
            tool: "OpenFOAM",
            key: "openfoam_bashrc",
            env: "FEMA_OPENFOAM_BASHRC",
        };
        let err = map_cfd_error(&case, Stage::CfdSolve, CfdError::Tool(tool));
        assert!(matches!(err, PipelineError::Tool(_)), "{err:?}");
        let err = map_cfd_error(
            &case,
            Stage::CfdSolve,
            CfdError::Cancelled(fema_core::Cancelled),
        );
        assert!(matches!(err, PipelineError::Cancelled(_)), "{err:?}");
    }

    #[test]
    fn rewrite_relocated_run_step_points_at_contract_log_path() {
        let dir = tempfile::tempdir().expect("tempdir");
        let results = ResultsDir::create(&dir.path().join("case.results")).expect("results dir");
        let openfoam_dir = results.path("openfoam");
        let old_path = openfoam_dir
            .join("logs")
            .join("openfoam")
            .join("snappyHexMesh.log");
        std::fs::create_dir_all(old_path.parent().expect("parent")).expect("log dir");
        std::fs::write(&old_path, "failed\n").expect("write old log");
        relocate_openfoam_logs(&results, &openfoam_dir).expect("relocate");
        let rewritten = rewrite_relocated_run_step(
            CfdError::RunStep {
                step: "snappyHexMesh".to_owned(),
                log_path: old_path.display().to_string(),
                message: "boom".to_owned(),
            },
            &results,
            &openfoam_dir,
        );
        let CfdError::RunStep { log_path, .. } = rewritten else {
            panic!("expected RunStep");
        };
        let expected = results
            .path("logs")
            .join("openfoam")
            .join("snappyHexMesh.log");
        assert_eq!(log_path, expected.display().to_string());
        assert!(expected.is_file());
    }

    #[test]
    fn unique_vtk_names_flatten_and_deduplicate() {
        let root = Path::new("/case");
        let mut used = BTreeSet::new();
        assert_eq!(
            unique_vtk_name(root, Path::new("/case/VTK/box.vtk"), &mut used),
            "box.vtk"
        );
        assert_eq!(
            unique_vtk_name(root, Path::new("/case/VTK/0/box.vtk"), &mut used),
            "VTK_0_box.vtk"
        );
    }
}
