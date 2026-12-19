//! Integration tests for `fema run` and `fema mesh` (task M1-31).
//!
//! All tests run without gmsh: the cases reference a pre-meshed Tet10 `.msh`
//! written with `fema_geometry::write_msh_tet10` from the testkit box mesher
//! (decision D8).

use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};

use assert_cmd::Command;
use predicates::prelude::*;
use tempfile::TempDir;

use fema_core::case::{BcSpec, Dof, LoadSpec, MaterialAssignment, ReportFormat};
use fema_core::material::MaterialRecord;
use fema_geometry::write_msh_tet10;
use fema_testkit::box_mesh::{BoxMeshSpec, box_mesh, face};
use fema_testkit::cases::{
    conductor_material, face_group, isotropic_material, structural_case, thermal_steady_case,
};

/// Name of the uniaxial bar case (determines `<name>.results/`).
const BAR_NAME: &str = "uniaxial-bar";
/// Elements produced by the uniaxial bar mesh ([20, 1, 1] cells × 6 tets).
const BAR_ELEMENTS: usize = 120;

/// The binary under test, isolated from the host's XDG config directory.
fn fema(config_root: &Path) -> Command {
    let mut cmd = Command::cargo_bin("fema").expect("fema binary must be buildable");
    cmd.env("XDG_CONFIG_HOME", config_root);
    cmd
}

/// Inline isotropic steel material for the uniaxial bar (E = 200 GPa,
/// ν = 0.3, ρ = 7850 kg/m³) with the given yield strength.
fn inline_steel(yield_strength: f64) -> MaterialAssignment {
    const YOUNGS: f64 = 200.0e9;
    const POISSON: f64 = 0.3;
    const DENSITY: f64 = 7850.0;

    let mut material = isotropic_material("steel", Vec::new(), YOUNGS, POISSON, DENSITY);
    material.properties.yield_strength = Some(yield_strength);
    material
}

/// Writes `bar.msh` and the uniaxial `structural.static` case TOML from
/// task M1-29: 1 m × 2 mm × 2 mm bar, roller supports on XMIN/YMIN/ZMIN,
/// +x force on XMAX, using `material` and `min_safety_factor`.
fn write_uniaxial_case_with_material(
    dir: &TempDir,
    material: MaterialAssignment,
    min_safety_factor: f64,
) -> PathBuf {
    const BAR_LENGTH: f64 = 1.0;
    const BAR_SIDE: f64 = 0.002;
    const BAR_FORCE: f64 = 0.4;

    let mesh = box_mesh(&BoxMeshSpec {
        min: [0.0, 0.0, 0.0],
        max: [BAR_LENGTH, BAR_SIDE, BAR_SIDE],
        divisions: [20, 1, 1],
    });
    write_msh_tet10(&mesh, &dir.path().join("bar.msh")).expect("write bar.msh");

    let groups = BTreeMap::from([
        ("xmin".to_owned(), face_group(&[face::XMIN])),
        ("xmax".to_owned(), face_group(&[face::XMAX])),
        ("ymin".to_owned(), face_group(&[face::YMIN])),
        ("zmin".to_owned(), face_group(&[face::ZMIN])),
    ]);
    let mut case = structural_case(
        BAR_NAME,
        groups,
        vec![material],
        vec![
            BcSpec::Pinned {
                group: "xmin".to_owned(),
                dofs: vec![Dof::X],
            },
            BcSpec::Pinned {
                group: "ymin".to_owned(),
                dofs: vec![Dof::Y],
            },
            BcSpec::Pinned {
                group: "zmin".to_owned(),
                dofs: vec![Dof::Z],
            },
        ],
        vec![LoadSpec::Force {
            group: "xmax".to_owned(),
            vector: [BAR_FORCE, 0.0, 0.0],
        }],
    );
    case.geometry.file = PathBuf::from("bar.msh");
    case.output.min_safety_factor = min_safety_factor;

    let path = dir.path().join("case.toml");
    fs::write(&path, case.to_toml_string().expect("serialize case")).expect("write case.toml");
    path
}

/// Writes the uniaxial bar case with an inline steel material (yield
/// 250 MPa) and required safety factor 1.5, so the verdict is evaluated
/// and passes.
fn write_uniaxial_case(dir: &TempDir) -> PathBuf {
    write_uniaxial_case_with_material(dir, inline_steel(250.0e6), 1.5)
}

/// User material file defining `custom-steel` (the `<config>/fema/materials.toml`
/// format from contracts §4.1).
const USER_MATERIALS: &str = r#"
[[material]]
name = "custom-steel"
model = "isotropic"
youngs_modulus = 200.0e9
poisson_ratio = 0.3
density = 7850.0
yield_strength = 250.0e6
"#;

/// Writes the uniaxial bar case with a library material reference:
/// `[[material]] name = "custom-steel"` and no inline fields, so validation
/// and the solve look `custom-steel` up in the material library.
fn write_library_material_case(dir: &TempDir) -> PathBuf {
    let material = MaterialAssignment {
        name: "custom-steel".to_owned(),
        groups: Vec::new(),
        orientation: None,
        properties: MaterialRecord::default(),
    };
    write_uniaxial_case_with_material(dir, material, 1.5)
}

/// Writes `<config>/fema/materials.toml` defining `custom-steel`.
fn write_config_materials(config: &TempDir) {
    fs::create_dir_all(config.path().join("fema")).expect("create <config>/fema");
    fs::write(
        config.path().join("fema").join("materials.toml"),
        USER_MATERIALS,
    )
    .expect("write materials.toml");
}

#[test]
fn run_prints_summary_and_writes_results_dir() {
    let dir = TempDir::new().expect("tempdir");
    let case = write_uniaxial_case(&dir);

    fema(dir.path())
        .arg("run")
        .arg(&case)
        .assert()
        .success()
        .stdout(
            predicates::str::contains("max displacement").and(predicates::str::contains("PASS")),
        );

    let results = dir.path().join(format!("{BAR_NAME}.results"));
    assert!(
        results.is_dir(),
        "results dir must exist: {}",
        results.display()
    );
    assert!(
        results.join("summary.json").exists(),
        "summary.json must be written to {}",
        results.display()
    );
}

#[test]
fn mesh_prints_quality_report_with_node_and_element_counts() {
    let dir = TempDir::new().expect("tempdir");
    let case = write_uniaxial_case(&dir);

    let output = fema(dir.path())
        .arg("mesh")
        .arg(&case)
        .output()
        .expect("fema mesh must run");
    assert!(
        output.status.success(),
        "fema mesh must exit 0: status={:?}, stderr={}",
        output.status,
        String::from_utf8_lossy(&output.stderr)
    );
    let stdout = String::from_utf8_lossy(&output.stdout);
    assert!(
        stdout.contains("Elements"),
        "mesh stdout must contain 'Elements':\n{stdout}"
    );
    assert!(
        stdout.contains(&BAR_ELEMENTS.to_string()),
        "mesh stdout must contain the element count {BAR_ELEMENTS}:\n{stdout}"
    );
    assert!(
        stdout.contains("Min quality") && stdout.contains("Avg quality"),
        "mesh stdout must contain min/avg quality:\n{stdout}"
    );

    let results = dir.path().join(format!("{BAR_NAME}.results"));
    assert!(results.join("mesh/quality.json").exists());
    assert!(
        !results.join("summary.json").exists(),
        "StopAfter::Mesh must not produce an analysis summary"
    );
}

#[test]
fn run_honours_results_dir() {
    let dir = TempDir::new().expect("tempdir");
    let case = write_uniaxial_case(&dir);
    let custom = dir.path().join("custom-results");

    // `--threads` and `--no-report` are accepted here; their RunOptions
    // forwarding is asserted by the `run_options_*` unit tests in
    // commands/run.rs, and the `--no-report` effect lands when the report
    // stage (M2-17) consumes `report: Some(vec![])`.
    fema(dir.path())
        .arg("run")
        .arg(&case)
        .arg("--threads")
        .arg("2")
        .arg("--results-dir")
        .arg(&custom)
        .arg("--no-report")
        .assert()
        .success()
        .stdout(
            predicates::str::contains("max displacement").and(predicates::str::contains("PASS")),
        );

    assert!(
        custom.join("summary.json").exists(),
        "summary.json must be written to --results-dir {}",
        custom.display()
    );
    assert!(
        !dir.path().join(format!("{BAR_NAME}.results")).exists(),
        "the default results directory must not be created when --results-dir is set"
    );
}

#[test]
fn run_failing_safety_factor_verdict_exits_zero() {
    let dir = TempDir::new().expect("tempdir");
    // Nominal axial stress is ~0.1 MPa; yield 50 kPa gives a safety factor
    // of ~0.5, below the default required 1.0 → FAIL, but the run succeeds.
    let case = write_uniaxial_case_with_material(&dir, inline_steel(50.0e3), 1.0);

    fema(dir.path())
        .arg("run")
        .arg(&case)
        .assert()
        .success()
        .stdout(
            predicates::str::contains("max displacement")
                .and(predicates::str::contains("min safety factor"))
                .and(predicates::str::contains("FAIL")),
        );

    let results = dir.path().join(format!("{BAR_NAME}.results"));
    assert!(results.join("summary.json").exists());
}

// Library material tests use a separate empty XDG_CONFIG_HOME so the
// without-`--config` control fails validation as expected.

/// `--config DIR` moves the material file for `fema run`: a `[[material]]`
/// library reference only defined in `<DIR>/fema/materials.toml` runs
/// successfully (exit 0, summary + PASS); without `--config` validation
/// rejects the unknown material (exit 2).
#[test]
fn run_uses_materials_from_the_config_dir() {
    let dir = TempDir::new().expect("tempdir");
    let case = write_library_material_case(&dir);
    let config = TempDir::new().expect("tempdir");
    write_config_materials(&config);
    let empty_xdg = TempDir::new().expect("tempdir");

    fema(empty_xdg.path())
        .arg("run")
        .arg(&case)
        .assert()
        .failure()
        .code(2)
        .stderr(
            predicates::str::contains("unknown material")
                .and(predicates::str::contains("custom-steel")),
        );
    assert!(
        !dir.path().join(format!("{BAR_NAME}.results")).exists(),
        "a validation failure must not create the results directory"
    );

    fema(empty_xdg.path())
        .arg("--config")
        .arg(config.path())
        .arg("run")
        .arg(&case)
        .assert()
        .success()
        .stdout(
            predicates::str::contains("max displacement")
                .and(predicates::str::contains("PASS"))
                .and(predicates::str::contains("min safety factor")),
        );

    let results = dir.path().join(format!("{BAR_NAME}.results"));
    assert!(
        results.join("summary.json").exists(),
        "summary.json must be written to {}",
        results.display()
    );
}

/// `--config DIR` also moves the material file for `fema mesh`.
#[test]
fn mesh_uses_materials_from_the_config_dir() {
    let dir = TempDir::new().expect("tempdir");
    let case = write_library_material_case(&dir);
    let config = TempDir::new().expect("tempdir");
    write_config_materials(&config);
    let empty_xdg = TempDir::new().expect("tempdir");

    fema(empty_xdg.path())
        .arg("mesh")
        .arg(&case)
        .assert()
        .failure()
        .code(2)
        .stderr(predicates::str::contains("unknown material"));

    let output = fema(empty_xdg.path())
        .arg("--config")
        .arg(config.path())
        .arg("mesh")
        .arg(&case)
        .output()
        .expect("fema mesh must run");
    assert!(
        output.status.success(),
        "fema mesh with --config must exit 0: status={:?}, stderr={}",
        output.status,
        String::from_utf8_lossy(&output.stderr)
    );
    let stdout = String::from_utf8_lossy(&output.stdout);
    assert!(stdout.contains("Elements"), "mesh stdout:\n{stdout}");
    assert!(
        stdout.contains(&BAR_ELEMENTS.to_string()),
        "mesh stdout must contain {BAR_ELEMENTS}:\n{stdout}"
    );

    let results = dir.path().join(format!("{BAR_NAME}.results"));
    assert!(results.join("mesh/quality.json").exists());
}

#[test]
fn run_thermal_steady_exits_zero_and_writes_report_with_max_temperature() {
    const THERMAL_NAME: &str = "thermal-cli";
    let dir = TempDir::new().expect("tempdir");

    let mesh = box_mesh(&BoxMeshSpec {
        min: [0.0; 3],
        max: [0.1; 3],
        divisions: [1, 1, 1],
    });
    write_msh_tet10(&mesh, &dir.path().join("box.msh")).expect("write box.msh");
    let groups = BTreeMap::from([
        ("hot".to_owned(), face_group(&[face::XMIN])),
        (
            "cooled".to_owned(),
            face_group(&[face::XMAX, face::YMIN, face::YMAX, face::ZMIN, face::ZMAX]),
        ),
    ]);
    let mut case = thermal_steady_case(
        THERMAL_NAME,
        groups,
        vec![conductor_material("steel", Vec::new(), 50.0, 450.0, 7850.0)],
        vec![
            BcSpec::Temperature {
                group: "hot".to_owned(),
                value: 400.0,
            },
            BcSpec::Convection {
                group: "cooled".to_owned(),
                h: 15.0,
                ambient: 300.0,
            },
        ],
        Vec::new(),
    );
    case.geometry.file = PathBuf::from("box.msh");
    case.output.report = vec![ReportFormat::Html];
    case.output.images = false;
    let case_path = dir.path().join("case.toml");
    fs::write(
        &case_path,
        case.to_toml_string().expect("serialize thermal case"),
    )
    .expect("write case.toml");

    let output = fema(dir.path())
        .arg("run")
        .arg(&case_path)
        .output()
        .expect("fema run must start");
    assert_eq!(
        output.status.code(),
        Some(0),
        "fema run on thermal.steady must exit 0; stderr={}",
        String::from_utf8_lossy(&output.stderr)
    );
    let stdout = String::from_utf8_lossy(&output.stdout);
    assert!(stdout.contains("Thermal (steady)"), "stdout:\n{stdout}");
    assert!(
        stdout.contains("max temperature: 400.000 K"),
        "stdout:\n{stdout}"
    );
    assert!(stdout.contains("heat flows"), "stdout:\n{stdout}");

    let results = dir.path().join(format!("{THERMAL_NAME}.results"));
    assert!(results.join("vtk/final.vtu").is_file());
    assert!(!results.join("vtk/thermal.pvd").exists());
    let html = fs::read_to_string(results.join("report/report.html")).expect("read report.html");
    assert!(
        html.contains("Max temperature"),
        "report must contain the max temperature key result"
    );
    assert!(
        html.contains("400 K"),
        "report must show the temperature value"
    );
}

#[test]
fn run_invalid_case_exits_two() {
    let dir = TempDir::new().expect("tempdir");
    let case = dir.path().join("broken.toml");
    fs::write(&case, "not [ valid toml").expect("write broken case");

    fema(dir.path())
        .arg("run")
        .arg(&case)
        .assert()
        .failure()
        .code(2)
        .stderr(predicates::str::contains("error:"));
}

#[test]
fn run_rejects_zero_threads_as_usage_error() {
    let dir = TempDir::new().expect("tempdir");
    fema(dir.path())
        .arg("run")
        .arg("case.toml")
        .arg("--threads")
        .arg("0")
        .assert()
        .failure()
        .code(2)
        .stderr(predicates::str::contains("at least 1"));
}
