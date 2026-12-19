//! Integration tests for the `fema` binary (task M1-30, assert_cmd).

use std::fs;
use std::path::Path;

use assert_cmd::Command;
use predicates::prelude::*;
use tempfile::TempDir;

/// The binary under test.
fn fema() -> Command {
    Command::cargo_bin("fema").expect("fema binary must be buildable")
}

/// Placeholder `.msh` content: `fema check` never parses it (a pre-meshed
/// `.msh` skips the gmsh tool check), only its existence matters.
const DUMMY_MSH: &str = r#"$MeshFormat
4.1 0 8
$EndMeshFormat
"#;

/// A structurally valid, warning-free case (inline isotropic material, so no
/// material-library entry is needed; pre-meshed `.msh`, so no gmsh needed).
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

/// Case whose `[[material]]` is a library reference: validation looks
/// `Testium` up in the material library, so it only validates against a
/// config dir whose `fema/materials.toml` defines it.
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

/// User material file defining `Testium` (the `fema/materials.toml` format).
const USER_MATERIALS: &str = r#"
[[material]]
name = "Testium"
model = "isotropic"
youngs_modulus = 1.0e9
poisson_ratio = 0.3
density = 1000.0
"#;

/// Writes `content` to a file inside `dir`.
fn write(dir: &Path, name: &str, content: &str) -> std::path::PathBuf {
    let path = dir.join(name);
    fs::write(&path, content).expect("writing a test fixture must succeed");
    path
}

#[test]
fn help_lists_all_six_subcommands() {
    let output = fema().arg("--help").output().expect("help must run");
    assert!(output.status.success(), "--help must exit 0");
    let stdout = String::from_utf8_lossy(&output.stdout);
    for subcommand in ["run", "mesh", "check", "report", "materials", "gui"] {
        assert!(
            stdout.contains(subcommand),
            "--help must list '{subcommand}':\n{stdout}"
        );
    }
}

#[test]
fn check_valid_case_exits_zero() {
    let dir = TempDir::new().expect("tempdir");
    write(dir.path(), "box.msh", DUMMY_MSH);
    let case = write(dir.path(), "case.toml", VALID_CASE);
    fema().arg("check").arg(&case).assert().success().stdout(
        predicates::str::contains("case file parsed")
            .and(predicates::str::contains("geometry file found"))
            .and(predicates::str::contains("no validation problems")),
    );
}

#[test]
fn check_unknown_group_exits_two_with_suggestion() {
    let dir = TempDir::new().expect("tempdir");
    write(dir.path(), "box.msh", DUMMY_MSH);
    let case = write(dir.path(), "case.toml", UNKNOWN_GROUP_CASE);

    fema()
        .arg("check")
        .arg(&case)
        .assert()
        .failure()
        .code(2)
        .stdout(predicates::str::contains("did you mean"));
}

#[test]
fn check_nonexistent_case_file_exits_two() {
    let dir = TempDir::new().expect("tempdir");
    let case = dir.path().join("does-not-exist.toml");

    fema()
        .arg("check")
        .arg(&case)
        .assert()
        .failure()
        .code(2)
        .stderr(predicates::str::contains("does-not-exist.toml"));
}

#[test]
fn check_missing_geometry_file_exits_two() {
    let dir = TempDir::new().expect("tempdir");
    // The case file exists but `box.msh` is never written.
    let case = write(dir.path(), "case.toml", VALID_CASE);

    fema()
        .arg("check")
        .arg(&case)
        .assert()
        .failure()
        .code(2)
        .stdout(
            predicates::str::contains("geometry file missing")
                .and(predicates::str::contains("does not exist")),
        );
}

/// Missing required tool → exit 3 with the not-found hint (contracts §15).
///
/// Deterministic even on machines with gmsh installed: the global
/// `--config` flag points the tool config file at a tempdir whose
/// `fema/config.toml` pins gmsh to a nonexistent path, which
/// `ToolPaths::require` rejects (and a `FEMA_GMSH` env override is cleared,
/// since it would beat the config file).
#[test]
fn check_missing_gmsh_exits_three_with_hint() {
    let dir = TempDir::new().expect("tempdir");
    // The geometry file must exist: a missing one is a validation error and
    // validation errors outrank a missing tool in the exit code.
    write(dir.path(), "part.step", "");
    let case = write(dir.path(), "case.toml", STEP_CASE);

    let config = TempDir::new().expect("tempdir");
    std::fs::create_dir_all(config.path().join("fema")).expect("create <config>/fema");
    write(
        &config.path().join("fema"),
        "config.toml",
        "[tools]\ngmsh = \"/nonexistent/gmsh\"\n",
    );

    fema()
        .arg("--config")
        .arg(config.path())
        .arg("check")
        .arg(&case)
        .env("FEMA_GMSH", "")
        .assert()
        .failure()
        .code(3)
        .stdout(
            predicates::str::contains("Gmsh not found").and(predicates::str::contains("FEMA_GMSH")),
        );
}

/// `--config DIR` also moves the *material* file for `check`: a `[[material]]`
/// library reference only defined in `<DIR>/fema/materials.toml` validates.
#[test]
fn check_uses_materials_from_the_config_dir() {
    let dir = TempDir::new().expect("tempdir");
    write(dir.path(), "box.msh", DUMMY_MSH);
    let case = write(dir.path(), "case.toml", LIBRARY_MATERIAL_CASE);

    let config = TempDir::new().expect("tempdir");
    std::fs::create_dir_all(config.path().join("fema")).expect("create <config>/fema");
    write(
        &config.path().join("fema"),
        "materials.toml",
        USER_MATERIALS,
    );

    fema()
        .arg("--config")
        .arg(config.path())
        .arg("check")
        .arg(&case)
        .assert()
        .success()
        .stdout(predicates::str::contains("no validation problems"));
}

/// A broken user material file under `--config DIR` aborts the check with a
/// usage error (exit 2, `MaterialError`), naming the file.
#[test]
fn check_broken_config_dir_materials_exit_two() {
    let dir = TempDir::new().expect("tempdir");
    write(dir.path(), "box.msh", DUMMY_MSH);
    let case = write(dir.path(), "case.toml", LIBRARY_MATERIAL_CASE);

    let config = TempDir::new().expect("tempdir");
    std::fs::create_dir_all(config.path().join("fema")).expect("create <config>/fema");
    write(
        &config.path().join("fema"),
        "materials.toml",
        "not [ valid toml",
    );

    fema()
        .arg("--config")
        .arg(config.path())
        .arg("check")
        .arg(&case)
        .assert()
        .failure()
        .code(2)
        .stderr(predicates::str::contains("materials.toml"));
}

#[test]
fn report_missing_results_dir_fails_cleanly() {
    // `report` is implemented since task M2-17 (tests/cli_report.rs). A
    // nonexistent results directory is a runtime I/O error (exit 1), not a
    // validation/usage error.
    let dir = TempDir::new().expect("tempdir");
    let missing = dir.path().join("does-not-exist.results");
    fema()
        .arg("report")
        .arg(&missing)
        .assert()
        .failure()
        .code(1)
        .stderr(predicates::str::contains("does-not-exist.results"));

    // `gui` is implemented since task M4-26 (tests/gui.rs): it must NOT be
    // launched here — a run with a display would open a real window and
    // hang the test suite forever, and its failure paths are tested by
    // fema-gui unit tests headlessly.

    // `materials` is implemented since task M2-11 (tests/materials.rs);
    // with no subcommand clap reports a usage error (exit 2), not a stub.
}
