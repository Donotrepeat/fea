//! Gmsh import scripts and runner — task M1-21 (contracts §8.2, decision D1).
//!
//! Gmsh runs as a subprocess. The *same* `.geo` import snippet (from
//! [`import_snippet`]) is used for the geometry preview (2D surface mesh) and
//! for the FEM meshing (3D, M1-25), so the CAD face tags in both runs match
//! and the case file can reference them as groups.
//!
//! The runner ([`run_gmsh`]) streams gmsh output through
//! `fema_core::process::run_streaming` (live `Log` events, cancellation, log
//! file) and classifies every line: gmsh prefixes its messages with
//! `Info    : `, `Warning : ` or `Error   : `. **Any line starting with
//! `Error` fails the run even when the exit code is 0** — gmsh notoriously
//! exits 0 after failed imports.

use std::collections::VecDeque;
use std::path::{Path, PathBuf};

use fema_core::Tool;
use fema_core::case::GeometrySpec;
use fema_core::process::{ProcessSpec, run_streaming};
use fema_core::progress::RunContext;
use tracing::{debug, info, warn};

use crate::error::GeometryError;
use crate::model::GeometryKind;
use crate::stl::{load_checked_stl, write_binary_stl};

/// Number of lines kept for the `log_tail` of [`GeometryError::Gmsh`].
const LOG_TAIL_LINES: usize = 30;

// ------------------------------------------------------------- snippets ---

/// Quotes a path as a gmsh string literal, escaping backslashes and quotes.
fn geo_string(path: &Path) -> String {
    let text = path.to_string_lossy();
    let escaped = text.replace('\\', "\\\\").replace('"', "\\\"");
    format!("\"{escaped}\"")
}

/// Formats an angle so `40.0` prints as `40` and `37.5` as `37.5`.
fn format_angle(deg: f64) -> String {
    let deg = if deg.is_finite() { deg } else { 0.0 };
    if deg.fract() == 0.0 {
        format!("{}", deg as i64)
    } else {
        format!("{deg}")
    }
}

/// Builds the shared `.geo` import snippet for `file` (contracts §8.2: "the
/// exact .geo import snippet shared by geometry preview and FEM meshing —
/// tags must match!").
///
/// * [`GeometryKind::Step`] — OpenCASCADE kernel; `Geometry.OCCTargetUnit =
///   "M"` converts the STEP's own unit to metres (OCC defaults to
///   millimetres); multiple volumes are imprinted with `BooleanFragments` so
///   shared faces become one tagged surface each.
/// * [`GeometryKind::Stl`] — `file` is the *checked and pre-scaled* STL
///   produced by [`prepare_geometry_file`] (`<work_dir>/scaled.stl`).
///   `feature_angle_deg` (case key `[geometry] stl_feature_angle`, default
///   40) is the feature edge angle of `ClassifySurfaces`.
/// * [`GeometryKind::Msh`] — a pre-meshed file (decision D8) is simply
///   merged; its entity tags already exist and gmsh does not need to run at
///   all. The snippet exists so a `.geo` can be generated uniformly.
///
/// `file` must be absolute (gmsh resolves `Merge` relative to the *script*,
/// not the caller's cwd); [`prepare_geometry_file`] and the M1-23 model
/// builder return absolute paths.
#[must_use]
pub fn import_snippet(kind: GeometryKind, file: &Path, feature_angle_deg: f64) -> String {
    let quoted = geo_string(file);
    match kind {
        GeometryKind::Step => {
            format!(
                "SetFactory(\"OpenCASCADE\");\n\
                 Geometry.OCCTargetUnit = \"M\";\n\
                 Merge {quoted};\n\
                 v() = Volume{{:}};\n\
                 If (#v() > 1)\n\
                 \x20 BooleanFragments{{ Volume{{:}}; Delete; }}{{}}\n\
                 EndIf\n"
            )
        }
        GeometryKind::Stl => {
            format!(
                "Merge {quoted};\n\
                 ClassifySurfaces{{{} * Pi / 180, 1, 1, Pi}};\n\
                 CreateGeometry;\n\
                 Surface Loop(1) = Surface{{:}};\n\
                 Volume(1) = {{1}};\n",
                format_angle(feature_angle_deg)
            )
        }
        GeometryKind::Msh => {
            format!("Merge {quoted};\n")
        }
    }
}

/// Builds the surface-preview script: `snippet` plus linear-order 2D meshing
/// settings with a maximum element size of *bounding-box diagonal / 40*
/// (roughly 40 elements across the part).
///
/// When `fallback_diag` is `Some(diagonal)` the size is computed in Rust and
/// written as a literal — use this for [`GeometryKind::Stl`] models, where
/// `BoundingBox Volume{:}` may not be supported for the discrete volume in
/// the installed gmsh (compute `diagonal` from the STL bbox of M1-22). When
/// `None`, the diagonal is computed inside the script from the imported
/// volumes.
#[must_use]
pub fn surface_preview_script(snippet: &str, fallback_diag: Option<f64>) -> String {
    let mut script = String::from(snippet);
    script.push_str("Mesh.MeshSizeFromCurvature = 20;\n");
    script.push_str("Mesh.ElementOrder = 1;\n");
    match fallback_diag {
        Some(diag) => {
            let size = if diag.is_finite() && diag > 0.0 {
                diag
            } else {
                1.0
            } / 40.0;
            script.push_str(&format!("Mesh.MeshSizeMax = {size};\n"));
        }
        None => {
            script.push_str("bb() = BoundingBox Volume{:};\n");
            script.push_str("diag = Sqrt((bb(3)-bb(0))^2+(bb(4)-bb(1))^2+(bb(5)-bb(2))^2);\n");
            script.push_str("Mesh.MeshSizeMax = diag/40;\n");
        }
    }
    script
}

// --------------------------------------------------------------- runner ---

/// Result of a successful [`run_gmsh`] invocation.
#[derive(Debug, Clone, PartialEq)]
pub struct GmshRun {
    /// All `Warning : ` lines gmsh printed (already trimmed of the prefix).
    pub warnings: Vec<String>,
    /// The log file every stdout+stderr line was appended to.
    pub log_path: PathBuf,
}

/// One classified output line of gmsh (see [`classify_gmsh_line`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum GmshLine {
    /// An `Info    : ` line (or unclassified output).
    Info,
    /// A `Warning : ` line.
    Warning,
    /// An `Error   : ` line — always a failure, even with exit code 0.
    Error,
}

/// Classifies one gmsh output line by its severity prefix.
///
/// Gmsh prints `Info    : …`, `Warning : …`, `Error   : …` (the padding may
/// vary); leading whitespace is tolerated. Anything else counts as `Info`.
#[must_use]
pub(crate) fn classify_gmsh_line(line: &str) -> GmshLine {
    let line = line.trim_start();
    if line.starts_with("Error") {
        GmshLine::Error
    } else if line.starts_with("Warning") {
        GmshLine::Warning
    } else {
        GmshLine::Info
    }
}

/// True for a line that indicates gmsh could not find any volume to mesh
/// ("No volume", as printed for an empty import).
fn reports_no_volume(line: &str) -> bool {
    line.to_ascii_lowercase().contains("no volume")
}

/// Number of threads passed to gmsh via `-nt`: the process-wide available
/// parallelism.
///
/// [`std::thread::available_parallelism`] is used instead of
/// `rayon::current_num_threads()`: calling the latter from a non-rayon thread
/// would lazily initialise rayon's *global* thread pool inside this library,
/// which the conventions forbid ("never create global thread pools inside
/// libraries"). When the parallelism is unknown (an OS error), a single
/// thread is requested — gmsh is always correct with `-nt 1`.
#[must_use]
pub fn default_thread_count() -> usize {
    std::thread::available_parallelism().map_or(1, std::num::NonZeroUsize::get)
}

/// Builds the gmsh argv for `script`, `out` and the meshing dimension.
///
/// Base command (contracts, M1-21): `gmsh <script.geo> -2 -format msh41
/// -save_all -o <out.msh> -nopopup -nt <threads>`. `extra_args` are appended
/// *last*: gmsh processes options in order, so M1-25 can override the
/// dimension with a trailing `-3` and add e.g. `[mesh] size` settings.
fn gmsh_args(script: &Path, extra_args: &[String], out: &Path) -> Vec<String> {
    let mut args = vec![
        script.to_string_lossy().into_owned(),
        "-2".to_owned(),
        "-format".to_owned(),
        "msh41".to_owned(),
        "-save_all".to_owned(),
        "-o".to_owned(),
        out.to_string_lossy().into_owned(),
        "-nopopup".to_owned(),
        "-nt".to_owned(),
        default_thread_count().to_string(),
    ];
    args.extend(extra_args.iter().cloned());
    args
}

/// Runs gmsh on `script` (a `.geo` built from [`import_snippet`] /
/// [`surface_preview_script`]) and writes a MSH 4.1 mesh to `out`.
///
/// Every stdout+stderr line is appended to `log` and streamed to `ctx` as
/// `ProgressEvent::Log` with source label `gmsh`. Failure detection:
///
/// * a non-zero exit or a dead process → [`GeometryError::Process`]
///   (from [`run_streaming`]),
/// * **any line starting with `Error` → [`GeometryError::Gmsh`], even when
///   the exit code is 0**,
/// * a "no volume" report → a friendly [`GeometryError::Gmsh`] ("the
///   geometry contains no closed volume; STL must be watertight, STEP must
///   contain a solid"),
/// * a missing output file after a "successful" run → [`GeometryError::Gmsh`].
///
/// On success returns the warnings and the log path.
///
/// # Errors
/// See above; also [`GeometryError::Tool`] when no gmsh is installed or
/// configured (`ctx.tools`).
pub fn run_gmsh(
    script: &Path,
    extra_args: &[String],
    out: &Path,
    log: &Path,
    ctx: &RunContext,
) -> Result<GmshRun, GeometryError> {
    let program = ctx.tools.require(Tool::Gmsh)?.to_path_buf();
    let spec = ProcessSpec {
        program,
        args: gmsh_args(script, extra_args, out),
        cwd: None,
        env: Vec::new(),
        log_file: Some(log.to_path_buf()),
        source_label: "gmsh".to_owned(),
    };

    let mut warnings: Vec<String> = Vec::new();
    let mut errors: Vec<String> = Vec::new();
    let mut no_volume = false;
    let mut tail: VecDeque<String> = VecDeque::with_capacity(LOG_TAIL_LINES);

    run_streaming(&spec, ctx, &mut |_kind, line| {
        match classify_gmsh_line(line) {
            GmshLine::Error => errors.push(line.trim().to_owned()),
            GmshLine::Warning => warnings.push(line.trim().to_owned()),
            GmshLine::Info => {}
        }
        if reports_no_volume(line) {
            no_volume = true;
        }
        if tail.len() == LOG_TAIL_LINES {
            tail.pop_front();
        }
        tail.push_back(line.to_owned());
    })?;

    let log_tail = tail.into_iter().collect::<Vec<_>>().join("\n");

    // Any `Error :` line fails the run even if the exit code was 0 (gmsh
    // exits 0 after failed imports).
    if !errors.is_empty() {
        let message = if no_volume {
            NO_CLOSED_VOLUME_MESSAGE.to_owned()
        } else {
            errors.join("\n")
        };
        return Err(GeometryError::Gmsh { message, log_tail });
    }
    if no_volume {
        return Err(GeometryError::Gmsh {
            message: NO_CLOSED_VOLUME_MESSAGE.to_owned(),
            log_tail,
        });
    }
    // A successful run must have produced the mesh file.
    if !out.exists() {
        return Err(GeometryError::Gmsh {
            message: format!(
                "gmsh exited successfully but did not write {}",
                out.display()
            ),
            log_tail,
        });
    }

    info!(
        out = %out.display(),
        warnings = warnings.len(),
        "gmsh surface mesh written"
    );
    for line in &warnings {
        warn!(source = "gmsh", "{line}");
    }
    Ok(GmshRun {
        warnings,
        log_path: log.to_path_buf(),
    })
}

/// Friendly failure message for a "no volume" report (M1-21 implementation
/// note); the hint wording is mandated by the task.
const NO_CLOSED_VOLUME_MESSAGE: &str =
    "the geometry contains no closed volume; STL must be watertight, STEP must contain a solid";

// ----------------------------------------------------- file preparation ---

/// Resolves `spec.file` against `case_dir` (absolute paths win) and checks
/// that it exists.
fn resolve_input(spec_file: &Path, case_dir: &Path) -> Result<PathBuf, GeometryError> {
    let path = if spec_file.is_absolute() {
        spec_file.to_path_buf()
    } else {
        case_dir.join(spec_file)
    };
    if !path.is_file() {
        return Err(GeometryError::FileNotFound(path));
    }
    Ok(path)
}

/// Absolute, symlink-free form of `path`, falling back to `path` itself when
/// canonicalization fails (e.g. the parent is missing).
fn absolute(path: &Path) -> PathBuf {
    if path.is_absolute() {
        std::fs::canonicalize(path).unwrap_or_else(|_| path.to_path_buf())
    } else {
        match std::env::current_dir() {
            Ok(cwd) => std::fs::canonicalize(cwd.join(path)).unwrap_or_else(|_| cwd.join(path)),
            Err(_) => path.to_path_buf(),
        }
    }
}

/// Prepares the geometry input for the gmsh run and returns its
/// [`GeometryKind`] plus the absolute file the `.geo` snippet must embed.
///
/// * [`GeometryKind::Step`] / [`GeometryKind::Msh`] — the file is used
///   as-is (resolved against `case_dir`).
/// * [`GeometryKind::Stl`] — the STL is *checked* (watertight, manifold,
///   consistently oriented — [`GeometryError::StlNotWatertight`] otherwise)
///   and *pre-scaled* by `[geometry] stl_scale` (default 1.0), and a binary
///   copy is written to `<work_dir>/scaled.stl` so the snippet can embed it
///   and every gmsh run sees exactly the same geometry.
///
/// `work_dir` is created when it does not exist.
///
/// # Errors
/// [`GeometryError::UnsupportedFormat`] for unknown extensions,
/// [`GeometryError::FileNotFound`], [`GeometryError::StlNotWatertight`],
/// [`GeometryError::StlParse`] / [`GeometryError::Io`] for unreadable STLs.
pub fn prepare_geometry_file(
    spec: &GeometrySpec,
    case_dir: &Path,
    work_dir: &Path,
) -> Result<(GeometryKind, PathBuf), GeometryError> {
    let kind = GeometryKind::from_path(&spec.file)?;
    let input = resolve_input(&spec.file, case_dir)?;

    match kind {
        GeometryKind::Step | GeometryKind::Msh => {
            debug!(path = %input.display(), "geometry input used as-is");
            Ok((kind, absolute(&input)))
        }
        GeometryKind::Stl => {
            std::fs::create_dir_all(work_dir)?;
            let scale = spec.stl_scale.unwrap_or(1.0);
            let (vertices, tris, report) = load_checked_stl(&input, scale)?;
            let scaled = work_dir.join("scaled.stl");
            write_binary_stl(&scaled, &vertices, &tris)?;
            info!(
                path = %scaled.display(),
                triangles = report.n_triangles,
                vertices = report.n_vertices,
                scale,
                "STL checked and pre-scaled"
            );
            Ok((kind, absolute(&scaled)))
        }
    }
}

// ---------------------------------------------------------------- tests ---

#[cfg(test)]
mod tests {
    use super::*;

    /// Unit test of the log classifier on sample lines (acceptance criteria).
    #[test]
    fn classifies_gmsh_output_lines() {
        // Canonical gmsh prefixes.
        assert_eq!(
            classify_gmsh_line("Info    : Reading 'x.step'"),
            GmshLine::Info
        );
        assert_eq!(
            classify_gmsh_line("Warning : OpenCASCADE model is very heavy"),
            GmshLine::Warning
        );
        assert_eq!(
            classify_gmsh_line("Error   : Could not open file 'x.step'"),
            GmshLine::Error
        );
        // The severity keyword must be at line start (whitespace tolerated).
        assert_eq!(classify_gmsh_line("  Error: broken"), GmshLine::Error);
        assert_eq!(
            classify_gmsh_line("Error : no colon padding"),
            GmshLine::Error
        );
        // ... but not in the middle of an Info line.
        assert_eq!(
            classify_gmsh_line("Info    : 0 Error   : lines were found"),
            GmshLine::Info
        );
        assert_eq!(classify_gmsh_line(""), GmshLine::Info);
        assert_eq!(classify_gmsh_line("Writing 'out.msh'"), GmshLine::Info);
    }

    #[test]
    fn detects_no_volume_reports() {
        assert!(reports_no_volume("Warning : No volume found in the model"));
        assert!(reports_no_volume("Error   : no volume to mesh"));
        assert!(!reports_no_volume("Info    : Meshing volume 1 of 3"));
    }

    #[test]
    fn no_volume_message_matches_the_task_wording() {
        assert!(NO_CLOSED_VOLUME_MESSAGE.contains("no closed volume"));
        assert!(NO_CLOSED_VOLUME_MESSAGE.contains("STL must be watertight"));
        assert!(NO_CLOSED_VOLUME_MESSAGE.contains("STEP must contain a solid"));
    }

    #[test]
    fn geo_string_escapes_quotes_and_backslashes() {
        assert_eq!(
            geo_string(Path::new("/abs/part.step")),
            "\"/abs/part.step\""
        );
        assert_eq!(
            geo_string(Path::new("/weird \"dir\"/part.step")),
            "\"/weird \\\"dir\\\"/part.step\""
        );
        assert_eq!(
            geo_string(Path::new("C:\\Users\\x\\part.step")),
            "\"C:\\\\Users\\\\x\\\\part.step\""
        );
    }

    #[test]
    fn angle_format_is_compact() {
        assert_eq!(format_angle(40.0), "40");
        assert_eq!(format_angle(40.5), "40.5");
        assert_eq!(format_angle(30.0), "30");
        // Non-finite angles collapse to 0 rather than producing "inf * Pi".
        assert_eq!(format_angle(f64::NAN), "0");
    }

    #[test]
    fn gmsh_args_match_the_contracted_command() {
        let args = gmsh_args(
            Path::new("/work/preview.geo"),
            &[],
            Path::new("/work/out.msh"),
        );
        assert_eq!(
            args,
            vec![
                "/work/preview.geo".to_owned(),
                "-2".to_owned(),
                "-format".to_owned(),
                "msh41".to_owned(),
                "-save_all".to_owned(),
                "-o".to_owned(),
                "/work/out.msh".to_owned(),
                "-nopopup".to_owned(),
                "-nt".to_owned(),
                default_thread_count().to_string(),
            ]
        );
        // Extra args are appended last so `-3` can override `-2` (M1-25).
        let with_extra = gmsh_args(
            Path::new("/work/mesh.geo"),
            &[
                "-3".to_owned(),
                "-setnumber".to_owned(),
                "Mesh.MeshSizeMax=0.005".to_owned(),
            ],
            Path::new("/work/out.msh"),
        );
        assert_eq!(
            &with_extra[with_extra.len() - 3..],
            &[
                "-3".to_owned(),
                "-setnumber".to_owned(),
                "Mesh.MeshSizeMax=0.005".to_owned(),
            ]
        );
        assert!(with_extra.contains(&"-2".to_owned()));
    }

    #[test]
    fn fallback_diag_zero_degrades_to_a_sane_default() {
        // A degenerate bbox (diag == 0) would make MeshSizeMax = 0 and mesh
        // forever; degrade to size 1/40 instead of emitting 0.
        let script = surface_preview_script("Merge \"x.msh\";\n", Some(0.0));
        assert!(script.contains("Mesh.MeshSizeMax = 0.025;"), "{script}");
    }
}
