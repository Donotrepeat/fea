//! `fema check` core — case + dependency checks shared by the CLI and the GUI
//! (task M1-30, moved additively out of `fema-cli` by task M4-24).
//!
//! The original implementation lived in `fema-cli/src/commands/check.rs`.
//! `fema-gui` cannot depend on `fema-cli` (a binary crate), and the GUI's
//! validation panel (M4-24) needs the same dependency checks, so the core
//! logic lives here now and the CLI command renders its output. This is a
//! refactor of internals only: `fema check`'s printed lines, exit codes and
//! error chains are byte-for-byte what they were (the CLI applies the
//! `console` styling, this module only produces the plain text).
//!
//! Checks performed, in checklist order:
//!
//! 1. the case file parses (`LoadedCase::load`),
//! 2. semantic validation (`Case::validate` against the real material
//!    library and the case directory — no geometry is loaded, so `mesh_tags`
//!    stays `None`),
//! 3. the geometry file exists,
//! 4. the external tools the case actually needs are installed (gmsh only
//!    for STEP/STL geometry — a pre-meshed `.msh` needs no tool; OpenFOAM
//!    for CFD analyses).

use std::path::Path;

use fema_core::case::{
    Case, CaseError, LoadedCase, Physics, Severity, ValidationContext, ValidationReport,
};
use fema_core::material::{MaterialError, MaterialLibrary};
use fema_core::tools::{Tool, ToolPaths};

/// One line of the `fema check` checklist (or of the GUI's dependency
/// status list): a fixed mark plus plain text, no styling.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CheckLine {
    /// Which mark/style the line is rendered with.
    pub kind: CheckLineKind,
    /// The text after the mark (diagnostic lines already carry their
    /// `"path: message"` prefix).
    pub text: String,
}

/// Rendering hint of a [`CheckLine`]: the symbol and emphasis the CLI uses
/// (`console` styling) and the icon the GUI panel shows.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CheckLineKind {
    /// `✓` rendered green and bold (only the leading "case file parsed" line).
    PassStrong,
    /// `✓` rendered green.
    Pass,
    /// `✗` rendered red.
    Fail,
    /// `✗` rendered red and bold (the validation summary when errors exist).
    FailStrong,
    /// `⚠` rendered yellow (the validation summary when only warnings exist).
    Warn,
    /// Indented error diagnostic: `    error: <text>`, `error` red and bold.
    DiagnosticError,
    /// Indented warning diagnostic: `    warning: <text>`, `warning` yellow.
    DiagnosticWarning,
}

/// Suggested exit code of a completed check (contracts §15). The CLI maps
/// these to its own constants; cancelled/other failures never appear here —
/// aborts surface as [`CheckOutcome::result`]'s error instead.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CheckExit {
    /// No problems found.
    Ok,
    /// The case has validation errors (exit 2).
    Validation,
    /// A required external tool is missing (exit 3).
    MissingTool,
}

/// A failure that aborts the check itself: the case file could not be
/// read/parsed, or the material library could not be loaded. Validation
/// *findings* are not aborts — they decide the exit code instead.
#[derive(Debug, thiserror::Error)]
pub enum CheckAbort {
    /// The case file could not be read or parsed.
    #[error(transparent)]
    Case(#[from] CaseError),
    /// The material library (built-ins plus `<config root>/fema/materials.toml`,
    /// where the config root is the XDG config dir or the CLI's `--config DIR`)
    /// could not be loaded.
    #[error(transparent)]
    Library(#[from] MaterialError),
}

/// The full result of [`check_case`].
#[derive(Debug)]
pub struct CheckOutcome {
    /// Checklist lines in print order. When the check aborted, these are the
    /// lines printed before the abort (at minimum the ✗ "case file parsed"
    /// line).
    pub lines: Vec<CheckLine>,
    /// `Ok(exit)` for a completed check; `Err(abort)` when the check itself
    /// failed (the caller then maps the abort error to its own exit code).
    pub result: Result<CheckExit, CheckAbort>,
}

/// Runs the full `fema check` flow for the case file at `path` and returns
/// the checklist plus the suggested exit status, without printing anything.
///
/// `tools` are the detected tool paths (`ToolPaths::detect()` in the CLI,
/// `AppState::tools` in the GUI); a required tool's version is probed with a
/// subprocess, so call this on demand, not per frame.
///
/// The material library is the default one ([`MaterialLibrary::load_default`]:
/// the built-ins plus `~/.config/fema/materials.toml`); see
/// [`check_case_with`] for the config-root override.
pub fn check_case(path: &Path, tools: &ToolPaths) -> CheckOutcome {
    check_case_with(path, tools, None)
}

/// [`check_case`] with an explicit config root: `Some(dir)` loads the user
/// material file from `<dir>/fema/materials.toml` instead of the default XDG
/// location (the CLI's global `--config DIR` flag supplies `dir`, so the
/// checked materials match what `fema --config DIR materials list` shows).
/// `None` behaves exactly like [`check_case`].
///
/// Note that only the *material* file moves: `tools` are detected by the
/// caller, so the CLI decides independently where `<dir>/fema/config.toml`
/// tool overrides come from.
pub fn check_case_with(path: &Path, tools: &ToolPaths, config_dir: Option<&Path>) -> CheckOutcome {
    let loaded = match LoadedCase::load(path) {
        Ok(loaded) => loaded,
        Err(err) => {
            return CheckOutcome {
                lines: vec![CheckLine {
                    kind: CheckLineKind::FailStrong,
                    text: "case file parsed".to_owned(),
                }],
                result: Err(err.into()),
            };
        }
    };
    let mut lines = vec![CheckLine {
        kind: CheckLineKind::PassStrong,
        text: format!(
            "case file parsed ({}: {})",
            loaded.case.case.name,
            loaded.case.case.analysis.as_str()
        ),
    }];

    // `Some(dir)` (the CLI `--config DIR` flag) reads the user material file
    // from `<dir>/fema/materials.toml`; `None` keeps the default XDG
    // location (`MaterialLibrary::load_user(None)` would skip the user file
    // entirely, which is *not* the default behavior).
    let library = match config_dir {
        Some(dir) => MaterialLibrary::load_user(Some(dir)),
        None => MaterialLibrary::load_default(),
    };
    let library = match library {
        Ok(library) => library,
        Err(err) => {
            return CheckOutcome {
                lines,
                result: Err(err.into()),
            };
        }
    };

    // Semantic validation against the real material library and case
    // directory (no geometry is loaded, so `mesh_tags` stays `None`).
    let case_dir = loaded.dir.clone();
    let report = loaded.case.validate(&ValidationContext {
        library: &library,
        case_dir: Some(&case_dir),
        mesh_tags: None,
    });
    lines.extend(validation_lines(&report));

    // Geometry file existence (also a validation error; the checklist states
    // it explicitly).
    let geometry = loaded.geometry_path();
    lines.push(if geometry.exists() {
        CheckLine {
            kind: CheckLineKind::Pass,
            text: format!("geometry file found: {}", geometry.display()),
        }
    } else {
        CheckLine {
            kind: CheckLineKind::Fail,
            text: format!("geometry file missing: {}", geometry.display()),
        }
    });

    // Tool requirements: STEP/STL import shells out to gmsh; a pre-meshed
    // `.msh` needs no tool (decision D8); CFD analyses need OpenFOAM.
    let required = required_tools(&loaded.case);
    lines.extend(tool_lines(tools, &required));
    let missing_tool = required.iter().any(|&tool| tools.require(tool).is_err());

    // Validation errors outrank a missing tool in the exit code (both are
    // already visible in the checklist).
    let result = if report.has_errors() {
        Ok(CheckExit::Validation)
    } else if missing_tool {
        Ok(CheckExit::MissingTool)
    } else {
        Ok(CheckExit::Ok)
    };
    CheckOutcome { lines, result }
}

/// The external tools a case actually needs, in checklist order: gmsh for
/// STEP/STL geometry (a pre-meshed `.msh` and other formats need none), and
/// OpenFOAM for CFD analyses.
#[must_use]
pub fn required_tools(case: &Case) -> Vec<Tool> {
    let mut required = Vec::new();
    let extension = case
        .geometry
        .file
        .extension()
        .and_then(|ext| ext.to_str())
        .map(str::to_ascii_lowercase);
    if let Some("step" | "stp" | "stl") = extension.as_deref() {
        required.push(Tool::Gmsh);
    }
    if case.case.analysis.physics() == Physics::Cfd {
        required.push(Tool::OpenFoam);
    }
    required
}

/// The ✓/✗ lines for every required tool (version-probed; see
/// [`check_case`]). Shared with the GUI's dependency list.
pub fn tool_lines(tools: &ToolPaths, required: &[Tool]) -> Vec<CheckLine> {
    required
        .iter()
        .map(|&tool| tool_line(tools, tool))
        .collect()
}

/// The ✓/✗ line for one required tool; available tools get a version probe.
///
/// With a working version probe the text reads like
/// `gmsh 4.13.1 found at /usr/bin/gmsh`; without one it still names the
/// path. A missing tool prints the `ToolError` hint (config file / env var).
fn tool_line(tools: &ToolPaths, tool: Tool) -> CheckLine {
    let name = tool_display_name(tool);
    match tools.require(tool) {
        Ok(path) => {
            let text = match tools.version(tool) {
                Ok(version) if version.starts_with(name) => {
                    format!("{version} found at {}", path.display())
                }
                Ok(version) => format!("{name} {version} found at {}", path.display()),
                Err(_) => format!("{name} found at {} (version probe failed)", path.display()),
            };
            CheckLine {
                kind: CheckLineKind::Pass,
                text,
            }
        }
        Err(err) => CheckLine {
            kind: CheckLineKind::Fail,
            text: err.to_string(),
        },
    }
}

/// The validation part of the checklist: a ✓/✗/⚠ summary line with the
/// error/warning counts, every diagnostic as an indented line below it.
fn validation_lines(report: &ValidationReport) -> Vec<CheckLine> {
    if report.diagnostics.is_empty() {
        return vec![CheckLine {
            kind: CheckLineKind::Pass,
            text: "no validation problems".to_owned(),
        }];
    }
    let (errors, warnings) = counts(report);
    let mut lines = vec![if errors > 0 {
        CheckLine {
            kind: CheckLineKind::FailStrong,
            text: format!("{errors} errors, {warnings} warnings"),
        }
    } else {
        CheckLine {
            kind: CheckLineKind::Warn,
            text: format!("{errors} errors, {warnings} warnings"),
        }
    }];
    for diagnostic in &report.diagnostics {
        lines.push(CheckLine {
            kind: match diagnostic.severity {
                Severity::Error => CheckLineKind::DiagnosticError,
                Severity::Warning => CheckLineKind::DiagnosticWarning,
            },
            text: format!("{}: {}", diagnostic.path, diagnostic.message),
        });
    }
    lines
}

/// Error and warning counts of a validation report.
#[must_use]
pub fn counts(report: &ValidationReport) -> (usize, usize) {
    let errors = report.errors().count();
    (errors, report.diagnostics.len() - errors)
}

/// Display name of a tool for the checklist lines.
fn tool_display_name(tool: Tool) -> &'static str {
    match tool {
        Tool::Gmsh => "gmsh",
        Tool::OpenFoam => "OpenFOAM",
        Tool::CalculiX => "CalculiX",
        Tool::Elmer => "Elmer",
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::fs;
    use std::path::PathBuf;

    use tempfile::TempDir;

    /// Structurally valid, warning-free case: inline isotropic material (no
    /// material-library entry needed), pre-meshed `.msh` (no gmsh needed).
    const VALID_CASE: &str = r#"
[case]
name = "check-demo"
analysis = "structural.static"

[geometry]
file = "box.msh"

[mesh]
size = 0.01

[groups]
clamp = { faces = [1] }
tip = { faces = [2] }

[[material]]
name = "steel"
model = "isotropic"
youngs_modulus = 210.0e9
poisson_ratio = 0.3
density = 7850.0

[[bc]]
type = "fixed"
group = "clamp"

[[load]]
type = "force"
group = "tip"
vector = [0.0, 0.0, -100.0]
"#;

    /// Case whose `bc` references a non-existent group close to `tip`.
    const UNKNOWN_GROUP_CASE: &str = r#"
[case]
name = "typo-demo"
analysis = "structural.static"

[geometry]
file = "box.msh"

[mesh]
size = 0.01

[groups]
tip = { faces = [1] }

[[material]]
name = "steel"
model = "isotropic"
youngs_modulus = 210.0e9
poisson_ratio = 0.3

[[bc]]
type = "fixed"
group = "tipp"
"#;

    /// Valid case with `.step` geometry: needs gmsh (a `.msh` needs none).
    const STEP_CASE: &str = r#"
[case]
name = "step-demo"
analysis = "structural.static"

[geometry]
file = "part.step"

[mesh]
size = 0.01

[groups]
clamp = { faces = [1] }
tip = { faces = [2] }

[[material]]
name = "steel"
model = "isotropic"
youngs_modulus = 210.0e9
poisson_ratio = 0.3
density = 7850.0

[[bc]]
type = "fixed"
group = "clamp"

[[load]]
type = "force"
group = "tip"
vector = [0.0, 0.0, -100.0]
"#;

    /// Case whose `[[material]]` is a *library* reference (no inline
    /// properties): validation looks `Testium` up in the material library.
    const LIBRARY_MATERIAL_CASE: &str = r#"
[case]
name = "library-demo"
analysis = "structural.static"

[geometry]
file = "box.msh"

[mesh]
size = 0.01

[groups]
clamp = { faces = [1] }
tip = { faces = [2] }

[[material]]
name = "Testium"

[[bc]]
type = "fixed"
group = "clamp"

[[load]]
type = "force"
group = "tip"
vector = [0.0, 0.0, -100.0]
"#;

    /// Contents of a user material file defining `Testium` (exactly the
    /// `~/.config/fema/materials.toml` format, contracts §4.1).
    const USER_MATERIALS: &str = r#"
[[material]]
name = "Testium"
model = "isotropic"
youngs_modulus = 1.0e9
poisson_ratio = 0.3
density = 1000.0
"#;

    /// Placeholder `.msh` content; only its existence matters here.
    const DUMMY_MSH: &str = "$MeshFormat\n4.1 0 8\n$EndMeshFormat\n";

    /// Writes a fixture case (plus its dummy geometry) into a temp directory
    /// and returns the case path.
    fn write_case(dir: &TempDir, content: &str, with_geometry: bool) -> PathBuf {
        if with_geometry {
            fs::write(dir.path().join("box.msh"), DUMMY_MSH).expect("write dummy msh");
        }
        let path = dir.path().join("case.toml");
        fs::write(&path, content).expect("write case fixture");
        path
    }

    #[test]
    fn display_names_match_checklist_examples() {
        assert_eq!(tool_display_name(Tool::Gmsh), "gmsh");
        assert_eq!(tool_display_name(Tool::OpenFoam), "OpenFOAM");
    }

    #[test]
    fn required_tools_follow_geometry_and_analysis() {
        let mut case = Case::from_toml_str(VALID_CASE).expect("valid fixture case must parse");
        case.geometry.file = PathBuf::from("part.step");
        // `.step` geometry needs gmsh; the structural analysis needs nothing.
        assert_eq!(required_tools(&case), vec![Tool::Gmsh]);

        case.geometry.file = PathBuf::from("box.msh");
        assert_eq!(required_tools(&case), Vec::new());

        case.case.analysis = fema_core::case::AnalysisKind::CfdIncompressibleSteady;
        assert_eq!(required_tools(&case), vec![Tool::OpenFoam]);
    }

    #[test]
    fn missing_tools_render_the_not_found_hint() {
        let lines = tool_lines(&ToolPaths::default(), &[Tool::Gmsh]);
        assert_eq!(lines.len(), 1);
        assert_eq!(lines[0].kind, CheckLineKind::Fail);
        assert!(
            lines[0].text.contains("Gmsh not found"),
            "unexpected text: {}",
            lines[0].text
        );
        assert!(lines[0].text.contains("FEMA_GMSH"));
    }

    #[test]
    fn valid_case_checks_out_clean() {
        let dir = TempDir::new().expect("tempdir");
        let path = write_case(&dir, VALID_CASE, true);
        let outcome = check_case(&path, &ToolPaths::default());

        assert!(matches!(outcome.result, Ok(CheckExit::Ok)));
        assert_eq!(outcome.lines[0].kind, CheckLineKind::PassStrong);
        assert!(outcome.lines[0].text.contains("case file parsed"));
        assert!(
            outcome
                .lines
                .iter()
                .any(|line| line.text == "no validation problems")
        );
        assert!(
            outcome
                .lines
                .iter()
                .any(|line| line.text.contains("geometry file found"))
        );
    }

    #[test]
    fn unknown_group_yields_validation_exit_and_suggestion() {
        let dir = TempDir::new().expect("tempdir");
        let path = write_case(&dir, UNKNOWN_GROUP_CASE, true);
        let outcome = check_case(&path, &ToolPaths::default());

        assert!(matches!(outcome.result, Ok(CheckExit::Validation)));
        assert!(
            outcome
                .lines
                .iter()
                .any(|line| line.kind == CheckLineKind::DiagnosticError
                    && line.text.contains("bc[0].group")
                    && line.text.contains("did you mean")),
            "lines: {:?}",
            outcome.lines
        );
    }

    #[test]
    fn missing_geometry_file_is_reported() {
        let dir = TempDir::new().expect("tempdir");
        let path = write_case(&dir, VALID_CASE, false);
        let outcome = check_case(&path, &ToolPaths::default());

        assert!(matches!(outcome.result, Ok(CheckExit::Validation)));
        assert!(
            outcome
                .lines
                .iter()
                .any(|line| line.text.contains("geometry file missing")),
            "lines: {:?}",
            outcome.lines
        );
    }

    #[test]
    fn missing_case_file_aborts() {
        let dir = TempDir::new().expect("tempdir");
        let path = dir.path().join("does-not-exist.toml");
        let outcome = check_case(&path, &ToolPaths::default());

        assert_eq!(outcome.lines.len(), 1, "only the ✗ parse line");
        assert_eq!(outcome.lines[0].kind, CheckLineKind::FailStrong);
        assert!(matches!(
            outcome.result,
            Err(CheckAbort::Case(CaseError::Io { .. }))
        ));
    }

    /// Missing tool → `CheckExit::MissingTool` (the exit-3 branch, S8).
    ///
    /// Deterministic even on machines with gmsh installed: the configured
    /// gmsh path does not exist, and `ToolPaths::require` rejects paths that
    /// are not spawnable.
    #[test]
    fn missing_gmsh_for_step_geometry_is_missing_tool() {
        let dir = TempDir::new().expect("tempdir");
        // The geometry file must exist: a missing one is a validation error,
        // and validation errors outrank a missing tool in the exit code.
        fs::write(dir.path().join("part.step"), "").expect("write dummy step");
        let path = write_case(&dir, STEP_CASE, false);

        let tools = ToolPaths {
            gmsh: Some(PathBuf::from("/nonexistent/gmsh")),
            ..ToolPaths::default()
        };
        let outcome = check_case(&path, &tools);

        assert!(matches!(outcome.result, Ok(CheckExit::MissingTool)));
        assert!(
            outcome
                .lines
                .iter()
                .any(|line| line.kind == CheckLineKind::Fail
                    && line.text.contains("Gmsh not found")
                    && line.text.contains("FEMA_GMSH")),
            "lines: {:?}",
            outcome.lines
        );
    }

    /// The config root moves the user material file for the check too
    /// (`--config DIR` in the CLI): a `[[material]]` library reference that
    /// only `<dir>/fema/materials.toml` defines validates cleanly, while the
    /// built-ins-only library (an *empty* config root, deterministic on any
    /// machine) reports it as unknown.
    #[test]
    fn config_dir_supplies_the_material_library() {
        let dir = TempDir::new().expect("tempdir");
        let path = write_case(&dir, LIBRARY_MATERIAL_CASE, true);

        let config = TempDir::new().expect("tempdir");
        fs::create_dir_all(config.path().join("fema")).expect("create <config>/fema");
        fs::write(
            config.path().join("fema").join("materials.toml"),
            USER_MATERIALS,
        )
        .expect("write user materials");

        let outcome = check_case_with(&path, &ToolPaths::default(), Some(config.path()));
        assert!(
            matches!(outcome.result, Ok(CheckExit::Ok)),
            "{:?}",
            outcome.lines
        );
        assert!(
            !outcome
                .lines
                .iter()
                .any(|line| line.text.contains("unknown material")),
            "lines: {:?}",
            outcome.lines
        );

        // Without the user file the same case is a validation error.
        let empty = TempDir::new().expect("tempdir");
        let outcome = check_case_with(&path, &ToolPaths::default(), Some(empty.path()));
        assert!(matches!(outcome.result, Ok(CheckExit::Validation)));
        assert!(
            outcome
                .lines
                .iter()
                .any(|line| line.text.contains("material[0].name")
                    && line.text.contains("unknown material 'Testium'")),
            "lines: {:?}",
            outcome.lines
        );
    }

    /// A user material file under the config root that exists but is broken
    /// aborts the check with a `Library` error (like the default location
    /// would).
    #[test]
    fn broken_user_material_file_aborts_the_check() {
        let dir = TempDir::new().expect("tempdir");
        let path = write_case(&dir, LIBRARY_MATERIAL_CASE, true);

        let config = TempDir::new().expect("tempdir");
        fs::create_dir_all(config.path().join("fema")).expect("create <config>/fema");
        fs::write(
            config.path().join("fema").join("materials.toml"),
            "not [ valid toml",
        )
        .expect("write broken user materials");

        let outcome = check_case_with(&path, &ToolPaths::default(), Some(config.path()));
        assert!(matches!(outcome.result, Err(CheckAbort::Library(_))));
    }
}
