//! Integration tests for the pipeline skeleton & mesh stage (task M1-28).
//!
//! All tests run without gmsh: the case references a pre-meshed `box.msh`
//! (decision D8) written with `fema_geometry::write_msh_tet10` from the
//! testkit's structured box mesher.

use std::collections::BTreeMap;
use std::fs;
use std::path::PathBuf;

use fema_core::case::{BcSpec, LoadSpec};
use fema_core::groups::GroupDef;
use fema_core::progress::{RunContext, Stage};
use fema_geometry::write_msh_tet10;
use fema_pipeline::options::{RunOptions, StopAfter};
use fema_pipeline::{PipelineError, run};
use fema_testkit::box_mesh::{BoxMeshSpec, box_mesh, face};
use fema_testkit::cases::{face_group, isotropic_material, structural_case};
use tempfile::TempDir;

/// Case name of every fixture (determines `<name>.results/`).
const NAME: &str = "box-demo";

/// Writes `box.msh` (unit box, one cell per axis) and a `structural.static`
/// case TOML referencing it: inline steel, `clamp`/`tip` groups, fixed BC
/// and a tip force. Returns the case file path.
fn write_case(dir: &TempDir, groups: BTreeMap<String, GroupDef>) -> PathBuf {
    let mut case = structural_case(
        NAME,
        groups,
        vec![isotropic_material(
            "steel",
            Vec::new(),
            210.0e9,
            0.3,
            7850.0,
        )],
        vec![BcSpec::Fixed {
            group: "clamp".to_owned(),
        }],
        vec![LoadSpec::Force {
            group: "tip".to_owned(),
            vector: [0.0, 0.0, -100.0],
        }],
    );
    case.geometry.file = PathBuf::from("box.msh");

    let mesh = box_mesh(&BoxMeshSpec {
        min: [0.0, 0.0, 0.0],
        max: [1.0, 1.0, 1.0],
        divisions: [1, 1, 1],
    });
    write_msh_tet10(&mesh, &dir.path().join("box.msh")).expect("write box.msh");

    let path = dir.path().join("case.toml");
    fs::write(&path, case.to_toml_string().expect("serialize case")).expect("write case.toml");
    path
}

/// The default groups: `clamp` = x-min face (tag 1), `tip` = x-max face
/// (tag 2).
fn clamp_tip_groups() -> BTreeMap<String, GroupDef> {
    BTreeMap::from([
        ("clamp".to_owned(), face_group(&[face::XMIN])),
        ("tip".to_owned(), face_group(&[face::XMAX])),
    ])
}

fn mesh_options() -> RunOptions {
    RunOptions {
        stop_after: StopAfter::Mesh,
        ..RunOptions::default()
    }
}

#[test]
fn stop_after_mesh_writes_the_results_directory() {
    let dir = TempDir::new().expect("tempdir");
    let case_path = write_case(&dir, clamp_tip_groups());
    let ctx = RunContext::new_silent();

    let outcome = run(&case_path, &mesh_options(), &ctx).expect("run to Mesh");

    let results = dir.path().join(format!("{NAME}.results"));
    assert_eq!(outcome.results_dir, results);
    assert_eq!(
        fs::read_to_string(results.join("case.toml")).expect("read case.toml"),
        fs::read_to_string(&case_path).expect("read input case"),
        "case.toml must be a verbatim copy of the input case"
    );
    assert!(results.join("mesh/nodes.f64").exists());
    assert!(results.join("mesh/quality.json").exists());

    // fema.log exists and carries mesh-stage lines in the documented
    // `[<seconds>s] [mesh] message` format.
    let log = fs::read_to_string(results.join("logs/fema.log")).expect("read fema.log");
    assert!(
        log.lines().any(|line| line.contains("] [mesh] ")),
        "fema.log must contain [mesh] lines: {log}"
    );

    let quality = outcome
        .quality
        .expect("RunOutcome.quality must be Some after StopAfter::Mesh");
    assert_eq!(quality.n_tets, 6, "one box cell = 6 Kuhn tets");
    assert!(
        quality.min_quality > 0.0 && quality.min_quality <= 1.0,
        "min_quality = {} must be in (0, 1]",
        quality.min_quality
    );
    assert_eq!(quality.n_inverted, 0);
    assert_eq!(outcome.summary, None);
    assert!(
        outcome
            .stage_times
            .iter()
            .any(|&(stage, _)| stage == Stage::LoadCase),
        "stage_times must record Load case: {:?}",
        outcome.stage_times
    );
    assert!(
        outcome
            .stage_times
            .iter()
            .any(|&(stage, _)| stage == Stage::Mesh),
        "stage_times must record Mesh: {:?}",
        outcome.stage_times
    );
}

#[test]
fn stored_quality_json_matches_run_outcome() {
    let dir = TempDir::new().expect("tempdir");
    let case_path = write_case(&dir, clamp_tip_groups());
    let ctx = RunContext::new_silent();

    let outcome = run(&case_path, &mesh_options(), &ctx).expect("run to Mesh");
    let quality = outcome.quality.expect("quality after Mesh");

    let stored: fema_mesh::MeshQualityReport = serde_json::from_str(
        &fs::read_to_string(outcome.results_dir.join("mesh/quality.json"))
            .expect("read quality.json"),
    )
    .expect("parse quality.json");
    assert_eq!(stored.n_nodes, quality.n_nodes);
    assert_eq!(stored.n_tets, quality.n_tets);
    assert_eq!(stored.min_quality, quality.min_quality);
}

#[test]
fn unknown_group_is_a_validation_error_before_meshing() {
    let dir = TempDir::new().expect("tempdir");
    // No `clamp` group defined, but the BC references it.
    let case_path = write_case(
        &dir,
        BTreeMap::from([("tip".to_owned(), face_group(&[face::XMAX]))]),
    );

    let err = run(
        &case_path,
        &RunOptions::default(),
        &RunContext::new_silent(),
    )
    .expect_err("run must fail validation");

    assert!(matches!(err, PipelineError::Validation(_)), "{err:?}");
    assert!(
        err.to_string().contains("clamp"),
        "Display must name the group: {err}"
    );
    // Validation aborts before the results directory is created.
    assert!(!dir.path().join(format!("{NAME}.results")).exists());
}

#[test]
fn face_tag_missing_from_mesh_is_a_validation_error_after_meshing() {
    let dir = TempDir::new().expect("tempdir");
    // Face tag 99 exists in no mesh: the pre-mesh validation cannot check
    // tags, the re-validation after meshing must catch it.
    let case_path = write_case(
        &dir,
        BTreeMap::from([
            ("clamp".to_owned(), face_group(&[99])),
            ("tip".to_owned(), face_group(&[face::XMAX])),
        ]),
    );

    let err = run(&case_path, &mesh_options(), &RunContext::new_silent())
        .expect_err("run must fail the tag re-validation");

    assert!(matches!(err, PipelineError::Validation(_)), "{err:?}");
    assert!(
        err.to_string().contains("99"),
        "Display must name the missing tag: {err}"
    );

    // The mesh stage itself completed before re-validation, so its
    // artifacts exist.
    let results = dir.path().join(format!("{NAME}.results"));
    assert!(results.join("mesh/nodes.f64").exists());
    assert!(results.join("mesh/quality.json").exists());
}

/// Writes the unit-cube `box.msh` geometry (pre-meshed, no gmsh needed) and
/// an external laminar steady CFD case TOML referencing it (task M5-18).
///
/// `extra_groups` is spliced into `[groups]`; `inlet_group` adds
/// `group = "<name>"` to the `velocity_inlet` BC.
fn write_cfd_case(
    dir: &TempDir,
    name: &str,
    extra_groups: &str,
    inlet_group: Option<&str>,
) -> PathBuf {
    let mesh = box_mesh(&BoxMeshSpec {
        min: [0.0, 0.0, 0.0],
        max: [1.0, 1.0, 1.0],
        divisions: [1, 1, 1],
    });
    write_msh_tet10(&mesh, &dir.path().join("box.msh")).expect("write box.msh");
    let inlet_group = inlet_group
        .map(|group| format!("group = \"{group}\"\n"))
        .unwrap_or_default();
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
{extra_groups}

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

[[bc]]
type = "velocity_inlet"
{inlet_group}velocity = [10.0, 0.0, 0.0]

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

/// A silent context with no external tools configured: geometry `.msh`
/// import needs none, so the CFD stage runs through geometry + `plan_case` +
/// `write_case` and then fails cleanly on the missing OpenFOAM tool.
fn no_tools_context() -> RunContext {
    use fema_core::progress::{CancelToken, NullSink};
    use fema_core::tools::ToolPaths;
    use std::sync::Arc;

    RunContext {
        progress: Arc::new(NullSink),
        cancel: CancelToken::new(),
        tools: ToolPaths::default(),
    }
}

#[test]
fn cfd_setup_runs_then_reports_missing_openfoam_tool() {
    let dir = TempDir::new().expect("tempdir");
    let case_path = write_cfd_case(&dir, "cfd-no-tool", "", None);

    let err = run(&case_path, &RunOptions::default(), &no_tools_context())
        .expect_err("CFD without OpenFOAM must fail on the missing tool");

    assert!(
        matches!(
            &err,
            PipelineError::Tool(fema_core::ToolError::NotFound {
                tool: "OpenFOAM",
                ..
            })
        ),
        "expected PipelineError::Tool(NotFound OpenFOAM), got {err:?}"
    );
    assert!(err.to_string().contains("OpenFOAM"), "{err}");

    // Geometry import + plan_case + write_case completed before the solve.
    let results = dir.path().join("cfd-no-tool.results");
    assert!(results.join("mesh/geometry.json").is_file());
    assert!(results.join("openfoam/system/controlDict").is_file());
    assert!(
        results
            .join("openfoam/constant/triSurface/geometry.stl")
            .is_file()
    );
    assert!(
        results.join("openfoam/case.toml").is_file(),
        "write_case writes the provenance copy"
    );
    assert!(
        !results.join("summary.json").exists(),
        "a failed solve must not write a summary"
    );
}

#[test]
fn cfd_mesh_only_without_openfoam_reports_missing_tool() {
    let dir = TempDir::new().expect("tempdir");
    let case_path = write_cfd_case(&dir, "cfd-mesh-no-tool", "", None);
    let opts = RunOptions {
        stop_after: StopAfter::Mesh,
        ..RunOptions::default()
    };

    let err = run(&case_path, &opts, &no_tools_context())
        .expect_err("CFD mesh-only without OpenFOAM must fail on the missing tool");
    assert!(
        matches!(&err, PipelineError::Tool(_)),
        "expected PipelineError::Tool, got {err:?}"
    );
}

#[test]
fn cfd_plan_validation_gap_maps_to_validation_error() {
    let dir = TempDir::new().expect("tempdir");
    // `inlet` is a reserved external OpenFOAM patch name: case validation
    // accepts the group reference, plan_case rejects it with the entry path.
    let case_path = write_cfd_case(
        &dir,
        "cfd-reserved-group",
        "inlet = { faces = [1, 2, 3, 4, 5, 6] }",
        Some("inlet"),
    );

    let err = run(&case_path, &RunOptions::default(), &no_tools_context())
        .expect_err("reserved inlet group name must fail plan validation");

    assert!(matches!(err, PipelineError::Validation(_)), "{err:?}");
    let message = err.to_string();
    assert!(message.contains("bc[0].group"), "{message}");
    assert!(message.contains("inlet"), "{message}");
    assert!(message.contains("reserved"), "{message}");
    if let PipelineError::Validation(report) = &err {
        assert_eq!(report.diagnostics.len(), 1);
        assert_eq!(report.diagnostics[0].path, "bc[0].group");
        assert!(
            !report.diagnostics[0].message.contains("cfd:"),
            "diagnostic must not use the generic 'cfd' path: {:?}",
            report.diagnostics[0]
        );
    }

    // plan_case rejected the case before geometry.json or any OpenFOAM case
    // file was written (geometry import itself already wrote box.msh preview
    // artifacts under mesh/).
    let results = dir.path().join("cfd-reserved-group.results");
    assert!(
        !results.join("mesh/geometry.json").exists(),
        "geometry.json must only be saved after plan_case succeeds"
    );
    assert!(
        !results.join("openfoam").exists(),
        "an invalid plan must not create the OpenFOAM case directory"
    );
}

#[test]
fn cfd_geometry_load_error_is_attributed_to_geometry_stage() {
    let dir = TempDir::new().expect("tempdir");
    let case_path = write_cfd_case(&dir, "cfd-bad-geometry", "", None);
    // Corrupt the pre-meshed geometry after writing the case so case
    // validation passes and geometry import is the failing stage.
    fs::write(dir.path().join("box.msh"), "this is not an MSH file").expect("corrupt box.msh");

    let err = run(&case_path, &RunOptions::default(), &no_tools_context())
        .expect_err("corrupt geometry must fail geometry import");
    let PipelineError::Stage { stage, .. } = &err else {
        panic!("expected PipelineError::Stage, got {err:?}");
    };
    assert_eq!(
        *stage,
        Stage::Geometry,
        "geometry import failures must be attributed to Stage::Geometry: {err}"
    );
    let results = dir.path().join("cfd-bad-geometry.results");
    assert!(!results.join("mesh/geometry.json").exists());
    assert!(!results.join("openfoam").exists());
}

#[test]
fn a_rerun_reuses_the_results_dir_without_wiping_it() {
    let dir = TempDir::new().expect("tempdir");
    let case_path = write_case(&dir, clamp_tip_groups());
    let ctx = RunContext::new_silent();

    run(&case_path, &mesh_options(), &ctx).expect("first run");

    let results = dir.path().join(format!("{NAME}.results"));
    fs::write(results.join("marker.txt"), "keep me").expect("write marker");

    run(&case_path, &mesh_options(), &ctx).expect("second run");

    assert!(
        results.join("marker.txt").exists(),
        "an existing results directory must not be wiped"
    );
    assert!(results.join("mesh/nodes.f64").exists());
    assert!(results.join("case.toml").exists());
}

#[test]
fn results_dir_override_is_respected() {
    let dir = TempDir::new().expect("tempdir");
    let case_path = write_case(&dir, clamp_tip_groups());
    let ctx = RunContext::new_silent();

    let override_dir = dir.path().join("custom-results");
    let opts = RunOptions {
        stop_after: StopAfter::Mesh,
        results_dir: Some(override_dir.clone()),
        ..RunOptions::default()
    };
    let outcome = run(&case_path, &opts, &ctx).expect("run to Mesh");

    assert_eq!(outcome.results_dir, override_dir);
    assert!(override_dir.join("mesh/nodes.f64").exists());
    assert!(override_dir.join("logs/fema.log").exists());
}

#[test]
fn pre_cancelled_context_returns_cancelled() {
    let dir = TempDir::new().expect("tempdir");
    let case_path = write_case(&dir, clamp_tip_groups());
    let ctx = RunContext::new_silent();
    ctx.cancel();

    let err = run(&case_path, &mesh_options(), &ctx).expect_err("run must be cancelled");
    assert!(matches!(err, PipelineError::Cancelled(_)), "{err:?}");
}
