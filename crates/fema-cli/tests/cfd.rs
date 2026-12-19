//! Integration tests for the CFD pipeline through the `fema` CLI (task
//! M5-18): `fema run` (solve + VTK copy + summary + HTML report), `fema mesh`
//! (mesh-only stop after `checkMesh`, no solver log) and validation failure
//! injection (wrong/reserved inlet group name → exit 2).
//!
//! The fixture geometry is a unit-cube pre-meshed `box.msh` written with
//! `fema_geometry::write_msh_tet10` from the testkit box mesher (decision
//! D8): CFD only needs its surface for the STL export, so the tests are
//! independent of gmsh. The OpenFOAM-gated tests run the small external
//! laminar steady case (unit cube, air, 8³ background cells, 5 iterations)
//! and fail with `require_tool`'s message when the `test-openfoam` feature
//! is enabled without OpenFOAM installed.

use std::fs;
use std::os::unix::fs::PermissionsExt;
use std::path::{Path, PathBuf};

use assert_cmd::Command;
use fema_core::Tool;
use fema_geometry::write_msh_tet10;
use fema_post::ResultsDir;
use fema_post::Summary;
use fema_testkit::box_mesh::{BoxMeshSpec, box_mesh};
use predicates::prelude::*;
use tempfile::TempDir;

/// The binary under test, isolated from the host's XDG config directory.
fn fema(config_root: &Path) -> Command {
    let mut cmd = Command::cargo_bin("fema").expect("fema binary must be buildable");
    cmd.env("XDG_CONFIG_HOME", config_root);
    cmd
}

/// Writes the unit-cube `box.msh` geometry and the small external laminar
/// CFD case TOML (face tags 1–6 = the six unit-cube faces).
fn write_cfd_case(dir: &TempDir, name: &str) -> PathBuf {
    write_cfd_case_with_images(dir, name, false)
}

/// Like [`write_cfd_case`], with an explicit `[output] images` value.
fn write_cfd_case_with_images(dir: &TempDir, name: &str, images: bool) -> PathBuf {
    let mesh = box_mesh(&BoxMeshSpec {
        min: [0.0, 0.0, 0.0],
        max: [1.0, 1.0, 1.0],
        divisions: [1, 1, 1],
    });
    write_msh_tet10(&mesh, &dir.path().join("box.msh")).expect("write box.msh");

    let case_path = dir.path().join("case.toml");
    fs::write(
        &case_path,
        format!(
            r#"
[case]
name = "{name}"
analysis = "cfd.incompressible.steady"

[geometry]
file = "box.msh"

[groups]
body = {{ faces = [1, 2, 3, 4, 5, 6] }}

[cfd]
type = "external"
fluid = "air"
turbulence = "laminar"

[cfd.domain]
upstream = 0.5
downstream = 0.5
lateral = 0.5

[cfd.mesh]
background_size = 0.25
surface_level = [1, 1]

[solver]
iterations = 5

[output]
report = ["html"]
images = {images}

[[bc]]
type = "velocity_inlet"
velocity = [10.0, 0.0, 0.0]

[[bc]]
type = "pressure_outlet"
pressure = 0.0

[[bc]]
type = "wall"
group = "body"
"#
        ),
    )
    .expect("write case.toml");
    case_path
}

/// Single-quotes a path for a POSIX shell script.
fn shell_quote(path: &Path) -> String {
    format!("'{}'", path.display().to_string().replace('\'', "'\\''"))
}

/// Writes fake OpenFOAM commands + an `etc/bashrc` that puts them on PATH,
/// using the committed fema-cfd fixtures as canned command outputs. Returns
/// the bashrc path (for `FEMA_OPENFOAM_BASHRC`).
fn write_fake_openfoam(dir: &TempDir) -> PathBuf {
    let bin = dir.path().join("fake-openfoam-bin");
    fs::create_dir_all(&bin).expect("create fake bin dir");
    let fixtures = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("..")
        .join("fema-cfd")
        .join("tests")
        .join("fixtures");
    let fixture = |name: &str| shell_quote(&fixtures.join(name));

    let scripts: [(&str, String); 6] = [
        (
            "blockMesh",
            "#!/bin/sh\nmkdir -p constant/polyMesh\necho fake > constant/polyMesh/points\necho 'blockMesh: fake ok'\n".to_owned(),
        ),
        (
            "surfaceFeatureExtract",
            "#!/bin/sh\necho 'surfaceFeatureExtract: fake ok'\n".to_owned(),
        ),
        (
            "snappyHexMesh",
            "#!/bin/sh\necho 'snappyHexMesh: fake ok'\n".to_owned(),
        ),
        (
            "checkMesh",
            format!("#!/bin/sh\ncat {}\n", fixture("checkmesh-clean-v2312.txt")),
        ),
        (
            "simpleFoam",
            format!("#!/bin/sh\ncat {}\n", fixture("solver-log-simplefoam.txt")),
        ),
        (
            "foamToVTK",
            format!(
                "#!/bin/sh\n\
                 set -e\n\
                 case_dir=''\n\
                 legacy=''\n\
                 prev=''\n\
                 for arg in \"$@\"; do\n\
                   if [ \"$prev\" = '-case' ]; then case_dir=\"$arg\"; fi\n\
                   if [ \"$arg\" = '-legacy' ]; then legacy='1'; fi\n\
                   prev=\"$arg\"\n\
                 done\n\
                 if [ -z \"$case_dir\" ]; then echo 'foamToVTK: missing -case' >&2; exit 2; fi\n\
                 if [ -z \"$legacy\" ]; then echo 'foamToVTK: missing -legacy' >&2; exit 2; fi\n\
                 cd \"$case_dir\"\n\
                 mkdir -p VTK postProcessing/forces/0 postProcessing/forceCoeffs/0 postProcessing/yPlus/0\n\
                 cp {} VTK/box.vtk\n\
                 cp {} VTK/inlet.vtk\n\
                 cp {} VTK/outlet.vtk\n\
                 cp {} VTK/walls.vtk\n\
                 cp {} postProcessing/forces/0/forces.dat\n\
                 cp {} postProcessing/forceCoeffs/0/coefficients.dat\n\
                 cp {} postProcessing/yPlus/0/yPlus.dat\n\
                 echo 'foamToVTK: fake ok'\n",
                fixture("box.vtk"),
                fixture("inlet.vtk"),
                fixture("outlet.vtk"),
                fixture("walls.vtk"),
                fixture("forces-legacy.dat"),
                fixture("coefficients.dat"),
                fixture("yplus.dat"),
            ),
        ),
    ];
    for (name, body) in scripts {
        let path = bin.join(name);
        fs::write(&path, body).expect("write fake tool script");
        let mut permissions = fs::metadata(&path).expect("stat fake tool").permissions();
        permissions.set_mode(0o755);
        fs::set_permissions(&path, permissions).expect("chmod fake tool");
    }
    let bashrc = dir.path().join("fake-bashrc");
    fs::write(
        &bashrc,
        format!(
            "export PATH={}:\"$PATH\"\nexport WM_PROJECT_VERSION=v2312\n",
            shell_quote(&bin)
        ),
    )
    .expect("write fake bashrc");
    bashrc
}

/// Recursively collects `*.vtk` files under `dir`.
fn vtk_files(dir: &Path) -> Vec<PathBuf> {
    let mut files = Vec::new();
    let mut stack = vec![dir.to_path_buf()];
    while let Some(current) = stack.pop() {
        let Ok(entries) = fs::read_dir(&current) else {
            continue;
        };
        for entry in entries.flatten() {
            let path = entry.path();
            if path.is_dir() {
                stack.push(path);
            } else if path
                .extension()
                .is_some_and(|ext| ext.eq_ignore_ascii_case("vtk"))
            {
                files.push(path);
            }
        }
    }
    files.sort();
    files
}

/// End-to-end pipeline test with fake OpenFOAM shell commands (no real
/// OpenFOAM required): exercises geometry import → plan/write → command
/// sequence → log relocation → VTK copy → result import/store → HTML report.
#[test]
fn cfd_pipeline_works_end_to_end_with_fake_openfoam_commands() {
    let dir = TempDir::new().expect("tempdir");
    let config = TempDir::new().expect("tempdir");
    let openfoam = write_fake_openfoam(&dir);
    let case_path = write_cfd_case(&dir, "cfd-fake-run");

    let output = fema(config.path())
        .env("FEMA_OPENFOAM_BASHRC", &openfoam)
        .arg("run")
        .arg(&case_path)
        .output()
        .expect("fema run must start");
    let stdout = String::from_utf8_lossy(&output.stdout);
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert_eq!(
        output.status.code(),
        Some(0),
        "fema run with fake OpenFOAM must exit 0\nstdout:\n{stdout}\nstderr:\n{stderr}"
    );
    assert!(stdout.contains("CFD (simpleFoam)"), "stdout:\n{stdout}");

    let results = dir.path().join("cfd-fake-run.results");
    let results_dir = ResultsDir::open(&results).expect("open results dir");
    let summary = results_dir.read_summary().expect("read summary.json");
    let Summary::Cfd(cfd) = &summary else {
        panic!("summary.json must be a CfdSummary, got {summary:?}");
    };
    assert_eq!(cfd.solver, "simpleFoam");
    assert_eq!(cfd.drag_coefficient, Some(0.02468));
    assert_eq!(cfd.lift_coefficient, Some(-0.00246));
    assert!(cfd.force.is_some());
    assert!(!cfd.residual_history.is_empty());

    let result_set = results_dir.read_result_set().expect("read result set");
    assert!(matches!(
        result_set.mesh,
        fema_post::ResultMesh::Unstructured { .. }
    ));

    let manifest = results_dir.read_manifest().expect("read manifest");
    assert_eq!(manifest.mesh_kind, "unstructured");
    assert_eq!(
        manifest.vtk_files,
        vec![
            "vtk/cfd/box.vtk".to_owned(),
            "vtk/cfd/inlet.vtk".to_owned(),
            "vtk/cfd/outlet.vtk".to_owned(),
            "vtk/cfd/walls.vtk".to_owned(),
        ]
    );
    for relative in &manifest.vtk_files {
        assert!(results.join(relative).is_file(), "{relative} missing");
    }
    for log in [
        "logs/openfoam/blockMesh.log",
        "logs/openfoam/surfaceFeatureExtract.log",
        "logs/openfoam/snappyHexMesh.log",
        "logs/openfoam/checkMesh.log",
        "logs/openfoam/simpleFoam.log",
        "logs/openfoam/foamToVTK.log",
    ] {
        assert!(results.join(log).is_file(), "{log} missing");
    }
    assert!(
        !results.join("openfoam/logs").exists(),
        "tool logs move to <results>/logs/openfoam/"
    );
    assert!(
        results.join("mesh/geometry.json").is_file(),
        "geometry.json saved under mesh/"
    );

    let html =
        fs::read_to_string(results.join("report/report.html")).expect("read report/report.html");
    assert!(html.contains("Drag coefficient"), "report:\n{html}");
    assert!(html.contains("Residual summary"), "report:\n{html}");
    assert!(html.contains("Total force"), "report:\n{html}");
    assert!(html.contains("Converged"), "report:\n{html}");
    assert!(html.contains("Iterations"), "report:\n{html}");
}

/// Mesh-only CLI flow with fake OpenFOAM commands: stops after `checkMesh`,
/// prints its summary and writes no solver log.
#[test]
fn cfd_mesh_pipeline_works_with_fake_openfoam_commands() {
    let dir = TempDir::new().expect("tempdir");
    let config = TempDir::new().expect("tempdir");
    let openfoam = write_fake_openfoam(&dir);
    let case_path = write_cfd_case(&dir, "cfd-fake-mesh");

    let output = fema(config.path())
        .env("FEMA_OPENFOAM_BASHRC", &openfoam)
        .arg("mesh")
        .arg(&case_path)
        .output()
        .expect("fema mesh must start");
    let stdout = String::from_utf8_lossy(&output.stdout);
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert_eq!(
        output.status.code(),
        Some(0),
        "fema mesh with fake OpenFOAM must exit 0\nstdout:\n{stdout}\nstderr:\n{stderr}"
    );
    assert!(stdout.contains("CFD mesh (checkMesh)"), "stdout:\n{stdout}");
    assert!(stdout.contains("Cells: 88267"), "stdout:\n{stdout}");

    let results = dir.path().join("cfd-fake-mesh.results");
    let logs = results.join("logs/openfoam");
    for name in [
        "blockMesh.log",
        "surfaceFeatureExtract.log",
        "snappyHexMesh.log",
        "checkMesh.log",
    ] {
        assert!(logs.join(name).is_file(), "missing {name}");
    }
    assert!(!logs.join("simpleFoam.log").exists());
    assert!(!results.join("summary.json").exists());
    assert!(!results.join("openfoam/VTK").exists());
}

/// CFD report with the default/explicit `[output] images = true`: the
/// unstructured CFD result set is rasterized, PNGs land under
/// `report/images/`, and the HTML report embeds data URIs (wave-14 W14-12).
#[test]
fn cfd_report_with_images_true_renders_and_embeds_cfd_images() {
    let dir = TempDir::new().expect("tempdir");
    let config = TempDir::new().expect("tempdir");
    let openfoam = write_fake_openfoam(&dir);
    let case_path = write_cfd_case_with_images(&dir, "cfd-fake-images", true);

    let output = fema(config.path())
        .env("FEMA_OPENFOAM_BASHRC", &openfoam)
        .arg("run")
        .arg(&case_path)
        .output()
        .expect("fema run must start");
    let stdout = String::from_utf8_lossy(&output.stdout);
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert_eq!(
        output.status.code(),
        Some(0),
        "fema run with fake OpenFOAM and images=true must exit 0\nstdout:\n{stdout}\nstderr:\n{stderr}"
    );

    let results = dir.path().join("cfd-fake-images.results");
    let images_dir = results.join("report/images");
    let mut image_names: Vec<String> = fs::read_dir(&images_dir)
        .expect("report/images must exist")
        .filter_map(Result::ok)
        .map(|entry| entry.file_name().to_string_lossy().into_owned())
        .collect();
    image_names.sort();
    assert!(
        image_names.len() >= 2,
        "CFD pressure + velocity images must be rendered: {image_names:?}"
    );
    assert!(
        image_names.iter().any(|name| name == "final_p.png"),
        "pressure image missing: {image_names:?}"
    );
    assert!(
        image_names.iter().any(|name| name == "final_U.png"),
        "velocity image missing: {image_names:?}"
    );
    for name in &image_names {
        let png = fs::read(images_dir.join(name)).expect("read report PNG");
        assert!(
            png.starts_with(&[0x89, b'P', b'N', b'G']),
            "{name} must be a PNG file"
        );
    }

    let html =
        fs::read_to_string(results.join("report/report.html")).expect("read report/report.html");
    assert_eq!(
        html.matches("data:image/png;base64,").count(),
        image_names.len(),
        "every rendered CFD image must be embedded as a base64 data URI"
    );
    assert_eq!(
        html.matches("<figure>").count(),
        image_names.len(),
        "every rendered CFD image must have a figure element"
    );
    for caption in ["Pressure [Pa]", "Velocity magnitude [m&#x2f;s]"] {
        assert!(
            html.contains(caption),
            "HTML report missing CFD image caption '{caption}'"
        );
    }
}

/// A failing OpenFOAM step still relocates its per-tool logs to
/// `<results>/logs/openfoam/` and the error names the relocated contract
/// path (wave-14 W14-3).
#[test]
fn cfd_failure_relocates_logs_and_error_names_contract_path() {
    let dir = TempDir::new().expect("tempdir");
    let config = TempDir::new().expect("tempdir");
    let openfoam = write_fake_openfoam(&dir);
    // Replace snappyHexMesh with a failing fake tool.
    let snappy = dir.path().join("fake-openfoam-bin/snappyHexMesh");
    fs::write(
        &snappy,
        "#!/bin/sh\necho 'snappy failure: injected'\necho 'snappy failure: injected' >&2\nexit 1\n",
    )
    .expect("write failing snappy script");
    let mut permissions = fs::metadata(&snappy)
        .expect("stat failing snappy")
        .permissions();
    permissions.set_mode(0o755);
    fs::set_permissions(&snappy, permissions).expect("chmod failing snappy");

    let case_path = write_cfd_case(&dir, "cfd-fake-fail");
    let output = fema(config.path())
        .env("FEMA_OPENFOAM_BASHRC", &openfoam)
        .arg("run")
        .arg(&case_path)
        .output()
        .expect("fema run must start");
    let stdout = String::from_utf8_lossy(&output.stdout);
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert_eq!(
        output.status.code(),
        Some(1),
        "failing OpenFOAM step must exit 1\nstdout:\n{stdout}\nstderr:\n{stderr}"
    );

    let results = dir.path().join("cfd-fake-fail.results");
    let relocated = results.join("logs/openfoam");
    for name in [
        "blockMesh.log",
        "surfaceFeatureExtract.log",
        "snappyHexMesh.log",
    ] {
        assert!(
            relocated.join(name).is_file(),
            "missing relocated log {name} under {}",
            relocated.display()
        );
    }
    let snappy_text =
        fs::read_to_string(relocated.join("snappyHexMesh.log")).expect("read relocated snappy log");
    assert!(
        snappy_text.contains("snappy failure: injected"),
        "{snappy_text}"
    );
    assert!(
        !results.join("openfoam/logs").exists(),
        "temporary case-dir logs must be moved to <results>/logs/openfoam/"
    );
    let relocated_path = relocated.join("snappyHexMesh.log");
    assert!(
        stderr.contains(&relocated_path.display().to_string()),
        "error must name the relocated log path {}\nstderr:\n{stderr}",
        relocated_path.display()
    );
    assert!(
        !stderr.contains("openfoam/logs/openfoam"),
        "error must not name the old temporary log path:\n{stderr}"
    );
}

#[test]
#[cfg_attr(
    not(feature = "test-openfoam"),
    ignore = "requires openfoam: enable feature test-openfoam"
)]
fn fema_run_cfd_writes_summary_vtk_and_report_with_drag_coefficient() {
    let openfoam = fema_testkit::require_tool(Tool::OpenFoam);
    let dir = TempDir::new().expect("tempdir");
    let config = TempDir::new().expect("tempdir");
    let case_path = write_cfd_case(&dir, "cfd-cli-run");

    let output = fema(config.path())
        .env("FEMA_OPENFOAM_BASHRC", &openfoam)
        .arg("run")
        .arg(&case_path)
        .output()
        .expect("fema run must start");
    let stdout = String::from_utf8_lossy(&output.stdout);
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert_eq!(
        output.status.code(),
        Some(0),
        "fema run on the CFD case must exit 0\nstdout:\n{stdout}\nstderr:\n{stderr}"
    );
    assert!(stdout.contains("CFD (simpleFoam)"), "stdout:\n{stdout}");
    assert!(stdout.contains("iterations:"), "stdout:\n{stdout}");

    let results = dir.path().join("cfd-cli-run.results");
    let results_dir = ResultsDir::open(&results).expect("open results dir");
    let summary = results_dir.read_summary().expect("read summary.json");
    let Summary::Cfd(cfd) = &summary else {
        panic!("summary.json must be a CfdSummary, got {summary:?}");
    };
    assert_eq!(cfd.solver, "simpleFoam");
    assert!(cfd.iterations > 0, "solver iterations recorded");
    assert!(
        cfd.drag_coefficient.is_some(),
        "drag coefficient imported from the forceCoeffs output"
    );

    // Unstructured mesh + fields round-trip through the store.
    let result_set = results_dir.read_result_set().expect("read result set");
    assert!(
        matches!(result_set.mesh, fema_post::ResultMesh::Unstructured { .. }),
        "CFD results must store an unstructured mesh"
    );

    // vtk/cfd/ populated and listed in manifest.json with relative paths.
    let cfd_vtks = vtk_files(&results.join("vtk/cfd"));
    assert!(
        !cfd_vtks.is_empty(),
        "vtk/cfd/ must contain the foamToVTK output"
    );
    let manifest = results_dir.read_manifest().expect("read manifest");
    assert_eq!(manifest.mesh_kind, "unstructured");
    assert!(
        !manifest.vtk_files.is_empty(),
        "manifest.vtk_files must list the copied VTK files"
    );
    for relative in &manifest.vtk_files {
        assert!(
            results.join(relative).is_file(),
            "manifest vtk file {relative} must exist under {}",
            results.display()
        );
    }

    // Logs live under <results>/logs/openfoam/ (contracts §12.4).
    assert!(results.join("logs/openfoam/checkMesh.log").is_file());
    assert!(results.join("logs/openfoam/simpleFoam.log").is_file());
    assert!(results.join("logs/openfoam/foamToVTK.log").is_file());
    assert!(results.join("openfoam/system/controlDict").is_file());

    // Report section contains the drag coefficient row.
    let html =
        fs::read_to_string(results.join("report/report.html")).expect("read report/report.html");
    assert!(
        html.contains("Drag coefficient"),
        "report must contain the drag coefficient row"
    );
    assert!(html.contains("Residual summary"), "report:\n{html}");
}

#[test]
#[cfg_attr(
    not(feature = "test-openfoam"),
    ignore = "requires openfoam: enable feature test-openfoam"
)]
fn fema_mesh_cfd_stops_after_check_mesh_without_solver_log() {
    let openfoam = fema_testkit::require_tool(Tool::OpenFoam);
    let dir = TempDir::new().expect("tempdir");
    let config = TempDir::new().expect("tempdir");
    let case_path = write_cfd_case(&dir, "cfd-cli-mesh");

    let output = fema(config.path())
        .env("FEMA_OPENFOAM_BASHRC", &openfoam)
        .arg("mesh")
        .arg(&case_path)
        .output()
        .expect("fema mesh must start");
    let stdout = String::from_utf8_lossy(&output.stdout);
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert_eq!(
        output.status.code(),
        Some(0),
        "fema mesh on the CFD case must exit 0\nstdout:\n{stdout}\nstderr:\n{stderr}"
    );
    assert!(
        stdout.contains("CFD mesh (checkMesh)"),
        "mesh stdout must show the checkMesh summary:\n{stdout}"
    );
    assert!(stdout.contains("Cells:"), "mesh stdout:\n{stdout}");

    let results = dir.path().join("cfd-cli-mesh.results");
    assert!(results.join("openfoam/constant/polyMesh/points").is_file());
    let logs = results.join("logs/openfoam");
    for name in [
        "blockMesh.log",
        "surfaceFeatureExtract.log",
        "snappyHexMesh.log",
        "checkMesh.log",
    ] {
        assert!(logs.join(name).is_file(), "missing log {name}");
    }
    assert!(
        !logs.join("simpleFoam.log").exists(),
        "StopAfter::Mesh must not run the solver"
    );
    assert!(
        vtk_files(&results.join("openfoam")).is_empty(),
        "StopAfter::Mesh must not run foamToVTK"
    );
    assert!(
        !results.join("summary.json").exists(),
        "StopAfter::Mesh must not write summary.json"
    );
}

#[test]
fn wrong_inlet_group_name_exits_two_with_naming_error() {
    let dir = TempDir::new().expect("tempdir");
    fs::write(dir.path().join("part.step"), "").expect("write placeholder geometry");
    let case_path = dir.path().join("case.toml");
    fs::write(
        &case_path,
        r#"
[case]
name = "cfd-bad-inlet-group"
analysis = "cfd.incompressible.steady"

[geometry]
file = "part.step"

[groups]
body = { faces = [1] }

[cfd]
type = "external"
fluid = "air"
turbulence = "laminar"

[cfd.domain]
upstream = 0.5
downstream = 0.5
lateral = 0.5

[cfd.mesh]
background_size = 0.25
surface_level = [1, 1]

[[bc]]
type = "velocity_inlet"
group = "inlet_typo"
velocity = [10.0, 0.0, 0.0]

[[bc]]
type = "pressure_outlet"
pressure = 0.0

[[bc]]
type = "wall"
group = "body"
"#,
    )
    .expect("write case.toml");

    let config = TempDir::new().expect("tempdir");
    fema(config.path())
        .arg("run")
        .arg(&case_path)
        .assert()
        .failure()
        .code(2)
        .stderr(
            predicate::str::contains("inlet_typo")
                .and(predicate::str::contains("unknown group"))
                .and(predicate::str::contains("bc[0].group")),
        );
    assert!(
        !dir.path().join("cfd-bad-inlet-group.results").exists(),
        "validation failure must abort before creating the results directory"
    );
}

#[test]
fn reserved_inlet_group_name_exits_two_with_naming_error() {
    let dir = TempDir::new().expect("tempdir");
    let mesh = box_mesh(&BoxMeshSpec {
        min: [0.0, 0.0, 0.0],
        max: [1.0, 1.0, 1.0],
        divisions: [1, 1, 1],
    });
    write_msh_tet10(&mesh, &dir.path().join("box.msh")).expect("write box.msh");
    let case_path = dir.path().join("case.toml");
    fs::write(
        &case_path,
        r#"
[case]
name = "cfd-reserved-inlet"
analysis = "cfd.incompressible.steady"

[geometry]
file = "box.msh"

[groups]
inlet = { faces = [1, 2, 3, 4, 5, 6] }

[cfd]
type = "external"
fluid = "air"
turbulence = "laminar"

[cfd.domain]
upstream = 0.5
downstream = 0.5
lateral = 0.5

[cfd.mesh]
background_size = 0.25
surface_level = [1, 1]

[[bc]]
type = "velocity_inlet"
group = "inlet"
velocity = [10.0, 0.0, 0.0]

[[bc]]
type = "pressure_outlet"
pressure = 0.0
"#,
    )
    .expect("write case.toml");

    // This fails in `plan_case` (after geometry import), which the pipeline
    // maps to a validation error → exit 2 with the entry path in stderr.
    let config = TempDir::new().expect("tempdir");
    fema(config.path())
        .arg("run")
        .arg(&case_path)
        .assert()
        .failure()
        .code(2)
        .stderr(
            predicate::str::contains("error: bc[0].group:")
                .and(predicate::str::contains("inlet"))
                .and(predicate::str::contains("reserved")),
        );
    let results = dir.path().join("cfd-reserved-inlet.results");
    assert!(
        !results.join("mesh/geometry.json").exists(),
        "plan validation failure must not leave geometry.json"
    );
    assert!(
        !results.join("openfoam").exists(),
        "plan validation failure must not leave the OpenFOAM case directory"
    );
}
