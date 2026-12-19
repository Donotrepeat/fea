//! Integration tests for the CFD pipeline stage (task M5-18).
//!
//! The fixture geometry is a pre-meshed unit-cube `box.msh` written with
//! `fema_geometry::write_msh_tet10` from the testkit box mesher (decision
//! D8): CFD only needs the surface for STL export, so the pipeline tests do
//! not depend on gmsh. The end-to-end tests run the small external laminar
//! steady case (M5-15's unit-cube case: air, 8³ background cells, 5
//! iterations) against a real OpenFOAM installation and are gated behind the
//! `test-openfoam` feature.

use std::fs;
use std::path::{Path, PathBuf};
use std::sync::Arc;

use fema_core::Tool;
use fema_core::progress::{CancelToken, NullSink, RunContext, Stage};
use fema_core::tools::ToolPaths;
use fema_geometry::write_msh_tet10;
use fema_pipeline::{RunOptions, StopAfter, run};
use fema_post::{ResultsDir, Summary};
use fema_testkit::box_mesh::{BoxMeshSpec, box_mesh};
use tempfile::TempDir;

/// Writes the unit-cube `box.msh` geometry and the external laminar CFD case
/// (requesting an HTML report so the report section is exercised).
fn write_cfd_case(dir: &TempDir, name: &str) -> PathBuf {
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
images = false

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

/// A silent run context whose OpenFOAM bashrc is the required tool path.
fn openfoam_context(openfoam_bashrc: &Path) -> RunContext {
    RunContext {
        progress: Arc::new(NullSink),
        cancel: CancelToken::new(),
        tools: ToolPaths {
            openfoam_bashrc: Some(openfoam_bashrc.to_path_buf()),
            ..ToolPaths::default()
        },
    }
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

#[test]
#[cfg_attr(
    not(feature = "test-openfoam"),
    ignore = "requires openfoam: enable feature test-openfoam"
)]
fn cfd_full_run_writes_unstructured_results_vtk_summary_and_report() {
    let openfoam = fema_testkit::require_tool(Tool::OpenFoam);
    let dir = TempDir::new().expect("tempdir");
    let case_path = write_cfd_case(&dir, "cfd-pipeline");

    let outcome = run(
        &case_path,
        &RunOptions::default(),
        &openfoam_context(&openfoam),
    )
    .expect("full CFD pipeline run");

    let results = dir.path().join("cfd-pipeline.results");
    assert_eq!(outcome.results_dir, results);
    assert!(
        outcome.quality.is_none(),
        "CFD analyses never produce a Tet10 quality report"
    );
    assert!(
        outcome.check_mesh.is_some(),
        "full CFD runs expose the typed checkMesh summary"
    );
    let Some(Summary::Cfd(cfd)) = &outcome.summary else {
        panic!("expected a CfdSummary, got {:?}", outcome.summary);
    };
    assert_eq!(cfd.solver, "simpleFoam");
    assert!(cfd.iterations > 0);
    assert!(
        cfd.drag_coefficient.is_some(),
        "drag coefficient must be imported from the forceCoeffs output"
    );

    let results_dir = ResultsDir::open(&results).expect("open results dir");
    let stored = results_dir.read_summary().expect("read summary.json");
    assert!(matches!(stored, Summary::Cfd(_)));
    let result_set = results_dir.read_result_set().expect("read result set");
    assert!(matches!(
        result_set.mesh,
        fema_post::ResultMesh::Unstructured { .. }
    ));

    let cfd_vtks = vtk_files(&results.join("vtk/cfd"));
    assert!(
        !cfd_vtks.is_empty(),
        "vtk/cfd/ must be populated by the foamToVTK copy"
    );
    let manifest = results_dir.read_manifest().expect("read manifest");
    assert_eq!(manifest.mesh_kind, "unstructured");
    assert!(!manifest.vtk_files.is_empty());
    for relative in &manifest.vtk_files {
        assert!(
            results.join(relative).is_file(),
            "manifest vtk file {relative} missing"
        );
    }

    assert!(results.join("openfoam/system/controlDict").is_file());
    for log in [
        "logs/openfoam/checkMesh.log",
        "logs/openfoam/simpleFoam.log",
        "logs/openfoam/foamToVTK.log",
    ] {
        assert!(results.join(log).is_file(), "missing {log}");
    }

    let html =
        fs::read_to_string(results.join("report/report.html")).expect("read report/report.html");
    assert!(
        html.contains("Drag coefficient"),
        "report must contain the drag coefficient row"
    );
    assert!(html.contains("Residual summary"), "report:\n{html}");

    let stages: Vec<Stage> = outcome
        .stage_times
        .iter()
        .map(|&(stage, _)| stage)
        .collect();
    for expected in [
        Stage::LoadCase,
        Stage::Geometry,
        Stage::CfdSetup,
        Stage::CfdMesh,
        Stage::CfdSolve,
        Stage::CfdExport,
        Stage::WriteResults,
        Stage::Report,
    ] {
        assert!(
            stages.contains(&expected),
            "stage_times must record {expected:?}: {stages:?}"
        );
    }
}

#[test]
#[cfg_attr(
    not(feature = "test-openfoam"),
    ignore = "requires openfoam: enable feature test-openfoam"
)]
fn cfd_mesh_only_stops_after_check_mesh() {
    let openfoam = fema_testkit::require_tool(Tool::OpenFoam);
    let dir = TempDir::new().expect("tempdir");
    let case_path = write_cfd_case(&dir, "cfd-pipeline-mesh");
    let opts = RunOptions {
        stop_after: StopAfter::Mesh,
        ..RunOptions::default()
    };

    let outcome =
        run(&case_path, &opts, &openfoam_context(&openfoam)).expect("mesh-only CFD pipeline run");

    let results = dir.path().join("cfd-pipeline-mesh.results");
    assert_eq!(outcome.results_dir, results);
    assert!(outcome.summary.is_none());
    assert!(outcome.quality.is_none());
    let check_mesh = outcome
        .check_mesh
        .as_ref()
        .expect("mesh-only CFD runs expose the typed checkMesh summary");
    assert!(check_mesh.cells > 0 && check_mesh.faces > 0);

    assert!(results.join("openfoam/constant/polyMesh/points").is_file());
    let logs = results.join("logs/openfoam");
    for name in [
        "blockMesh.log",
        "surfaceFeatureExtract.log",
        "snappyHexMesh.log",
        "checkMesh.log",
    ] {
        assert!(logs.join(name).is_file(), "missing {name}");
    }
    assert!(
        !logs.join("simpleFoam.log").exists(),
        "StopAfter::Mesh must stop before the solver"
    );
    assert!(!results.join("summary.json").exists());
    assert!(
        vtk_files(&results.join("openfoam")).is_empty(),
        "StopAfter::Mesh must not run foamToVTK"
    );
}
