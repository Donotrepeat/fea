//! Integration tests for the structural static pipeline arm (task M1-29).
//!
//! All tests run without gmsh: each case references a pre-meshed Tet10 `.msh`
//! written with `fema_geometry::write_msh_tet10` from the testkit box mesher
//! (decision D8).

use std::collections::BTreeMap;
use std::fs;
use std::path::PathBuf;

use approx::assert_relative_eq;
use fema_core::case::{AnalysisKind, BcSpec, Dof, LoadSpec, MaterialAssignment};
use fema_core::constants::STANDARD_GRAVITY;
use fema_core::material::MaterialRecord;
use fema_core::progress::{RunContext, Stage};
use fema_geometry::write_msh_tet10;
use fema_pipeline::options::{RunOptions, StopAfter};
use fema_pipeline::{PipelineError, run};
use fema_post::ResultsDir;
use fema_post::names::{
    DISPLACEMENT, DISPLACEMENT_MAG, ELEMENT_QUALITY, EQUIVALENT_STRAIN, MATERIAL_ID,
    PRINCIPAL_STRESS, STRAIN, STRESS, VON_MISES,
};
use fema_post::summary::Summary;
use fema_testkit::box_mesh::{BoxMeshSpec, box_mesh, face};
use fema_testkit::cases::{face_group, isotropic_material, structural_case};
use tempfile::TempDir;

/// Name of the uniaxial bar case (determines `<name>.results/`).
const BAR_NAME: &str = "uniaxial-bar";
/// Name of the gravity cantilever case.
const CANTILEVER_NAME: &str = "gravity-cantilever";

/// Uniaxial bar: 1 m long, 2 mm × 2 mm cross-section, E = 200 GPa, ν = 0.3.
///
/// With σ = F/A = 0.4 N / (2 mm)² = 1e5 Pa, the exact axial displacement at
/// x = L is σ·L/E = 5e-7 m. The lateral Poisson contraction at the loaded end
/// contributes (ν·side/L)² = 3.6e-7 relative to the displacement magnitude,
/// safely inside the 1e-6 relative acceptance tolerance for 5e-7 m.
const BAR_LENGTH: f64 = 1.0;
const BAR_SIDE: f64 = 0.002;
const YOUNGS: f64 = 200.0e9;
const POISSON: f64 = 0.3;
const DENSITY: f64 = 7850.0;
const BAR_FORCE: f64 = 0.4;

/// Writes `bar.msh` and the uniaxial `structural.static` case TOML (inline
/// steel, roller supports on XMIN/YMIN/ZMIN, +x force on XMAX).
fn write_bar_case(dir: &TempDir, vtk: bool) -> PathBuf {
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
        vec![isotropic_material(
            "steel",
            Vec::new(),
            YOUNGS,
            POISSON,
            DENSITY,
        )],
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
    case.output.vtk = vtk;

    let path = dir.path().join("case.toml");
    fs::write(&path, case.to_toml_string().expect("serialize case")).expect("write case.toml");
    path
}

#[test]
fn uniaxial_bar_runs_end_to_end_and_writes_summary_fields_and_vtk() {
    let dir = TempDir::new().expect("tempdir");
    let case_path = write_bar_case(&dir, true);
    let opts = RunOptions {
        stop_after: StopAfter::All,
        ..RunOptions::default()
    };

    let outcome =
        run(&case_path, &opts, &RunContext::new_silent()).expect("structural static pipeline run");

    let results = dir.path().join(format!("{BAR_NAME}.results"));
    assert_eq!(outcome.results_dir, results);
    assert!(results.join("summary.json").exists());
    assert!(results.join("manifest.json").exists());

    let results_dir = ResultsDir::open(&results).expect("open results dir");
    let stored = results_dir.read_summary().expect("read summary.json");

    let Summary::StructuralStatic(summary) = &stored else {
        panic!("expected StructuralStatic summary, got {stored:?}");
    };
    let outcome_summary = outcome
        .summary
        .as_ref()
        .expect("RunOutcome.summary must carry the structural summary");
    let Summary::StructuralStatic(outcome_summary) = outcome_summary else {
        panic!("expected StructuralStatic outcome summary, got {outcome_summary:?}");
    };
    // The JSON parse may differ in the last ulp; 1e-12 relative compares the
    // stored and returned summaries without depending on float formatting.
    assert_relative_eq!(
        outcome_summary.max_displacement.value,
        summary.max_displacement.value,
        max_relative = 1.0e-12
    );
    assert_eq!(outcome_summary.solve.n_eq, summary.solve.n_eq);
    // Acceptance tolerance: 5e-7 m with 1e-6 relative; see `BAR_SIDE`.
    assert_relative_eq!(
        summary.max_displacement.value,
        5.0e-7,
        max_relative = 1.0e-6
    );
    assert_relative_eq!(
        summary.max_displacement.location[0],
        BAR_LENGTH,
        epsilon = 1.0e-12
    );

    // The solver's Assemble/Solve stages and the pipeline's PostProcess/
    // WriteResults stages are recorded in execution order.
    let stages: Vec<Stage> = outcome
        .stage_times
        .iter()
        .map(|&(stage, _)| stage)
        .collect();
    for expected in [
        Stage::Assemble,
        Stage::Solve,
        Stage::PostProcess,
        Stage::WriteResults,
    ] {
        assert!(
            stages.contains(&expected),
            "stage_times must record {expected:?}: {stages:?}"
        );
    }
    let position = |stage: Stage| {
        stages
            .iter()
            .position(|&candidate| candidate == stage)
            .expect("stage presence asserted above")
    };
    assert!(position(Stage::Assemble) < position(Stage::Solve));
    assert!(position(Stage::Solve) < position(Stage::PostProcess));
    assert!(position(Stage::PostProcess) < position(Stage::WriteResults));

    // Result set manifest: static step with the standard structural fields.
    assert!(results.join("vtk/static.vtu").exists());
    let manifest = results_dir.read_manifest().expect("read manifest.json");
    assert_eq!(manifest.analysis, AnalysisKind::StructuralStatic);
    assert_eq!(manifest.case_name, BAR_NAME);
    assert_eq!(manifest.steps.len(), 1);
    let step = &manifest.steps[0];
    assert_eq!(step.id, "static");
    assert_eq!(step.label, "Static");
    let field_names: Vec<&str> = step.fields.iter().map(|f| f.name.as_str()).collect();
    for expected in [
        DISPLACEMENT,
        DISPLACEMENT_MAG,
        STRESS,
        STRAIN,
        VON_MISES,
        PRINCIPAL_STRESS,
        EQUIVALENT_STRAIN,
        MATERIAL_ID,
        ELEMENT_QUALITY,
    ] {
        assert!(
            field_names.contains(&expected),
            "manifest step is missing field '{expected}': {field_names:?}"
        );
    }
    for field in &step.fields {
        assert!(
            results.join(&field.file).exists(),
            "manifest field file '{}' must exist",
            field.file
        );
    }
    assert_eq!(manifest.vtk_files, vec!["vtk/static.vtu".to_owned()]);

    let vtu = fs::read_to_string(results.join("vtk/static.vtu")).expect("read vtk/static.vtu");
    assert!(vtu.contains("<VTKFile"));
    assert!(vtu.contains("Name=\"displacement\""));
    assert!(vtu.contains("Name=\"von_mises\""));
}

#[test]
fn stop_after_solve_skips_post_processing_and_writes_no_results() {
    let dir = TempDir::new().expect("tempdir");
    let case_path = write_bar_case(&dir, true);
    let opts = RunOptions {
        stop_after: StopAfter::Solve,
        ..RunOptions::default()
    };

    let outcome = run(&case_path, &opts, &RunContext::new_silent())
        .expect("structural static pipeline run to Solve");

    let results = dir.path().join(format!("{BAR_NAME}.results"));
    assert_eq!(outcome.results_dir, results);
    assert!(
        outcome.summary.is_none(),
        "StopAfter::Solve must not produce a summary: {:?}",
        outcome.summary
    );
    assert!(
        outcome.quality.is_some(),
        "the mesh stage must still report quality for StopAfter::Solve"
    );

    // Only the load/mesh stages and the solver's Assemble/Solve stages run;
    // no PostProcess or WriteResults stage is entered.
    let stages: Vec<Stage> = outcome
        .stage_times
        .iter()
        .map(|&(stage, _)| stage)
        .collect();
    assert_eq!(
        stages,
        vec![Stage::LoadCase, Stage::Mesh, Stage::Assemble, Stage::Solve,],
        "StopAfter::Solve must record only LoadCase/Mesh/Assemble/Solve stages"
    );

    // The results directory is initialized with the case copy, log and mesh
    // artifacts, but no result set, summary, manifest or VTK.
    assert_eq!(
        fs::read_to_string(results.join("case.toml")).expect("read case.toml"),
        fs::read_to_string(&case_path).expect("read input case"),
        "case.toml must be a verbatim copy of the input case"
    );
    assert!(results.join("logs/fema.log").exists());
    assert!(results.join("mesh/nodes.f64").exists());
    assert!(results.join("mesh/quality.json").exists());
    assert!(!results.join("summary.json").exists());
    assert!(!results.join("manifest.json").exists());
    assert!(!results.join("vtk/static.vtu").exists());
    assert_eq!(
        fs::read_dir(results.join("fields"))
            .expect("fields directory exists")
            .count(),
        0,
        "StopAfter::Solve must not write result fields"
    );
}

#[test]
fn vtk_output_is_skipped_when_disabled() {
    let dir = TempDir::new().expect("tempdir");
    let case_path = write_bar_case(&dir, false);

    let outcome = run(
        &case_path,
        &RunOptions::default(),
        &RunContext::new_silent(),
    )
    .expect("run with [output] vtk = false");

    let results = outcome.results_dir.clone();
    assert!(results.join("summary.json").exists());
    assert!(!results.join("vtk/static.vtu").exists());
    let manifest = ResultsDir::open(&results)
        .expect("open results dir")
        .read_manifest()
        .expect("read manifest.json");
    assert!(manifest.vtk_files.is_empty());
    assert_eq!(manifest.steps.len(), 1);
}

/// `RunOptions::config_dir` supplies the user material file
/// `<config-root>/fema/materials.toml` (the CLI's global `--config DIR`),
/// matching `fema check` and `fema materials`: a case referencing a library
/// material defined only there fails validation against an empty config root
/// and runs (using that material's density) when that root is supplied.
#[test]
fn config_dir_supplies_user_materials_to_a_pipeline_run() {
    const NAME: &str = "config-materials";
    let dir = TempDir::new().expect("tempdir");
    let mesh = box_mesh(&BoxMeshSpec {
        min: [0.0, 0.0, 0.0],
        max: [0.2, 0.02, 0.02],
        divisions: [2, 1, 1],
    });
    write_msh_tet10(&mesh, &dir.path().join("bar.msh")).expect("write bar.msh");
    let groups = BTreeMap::from([
        ("clamp".to_owned(), face_group(&[face::XMIN])),
        ("tip".to_owned(), face_group(&[face::XMAX])),
    ]);
    // A library reference (no inline `model`): validation and material
    // resolution look up `ConfigTestium` in the material library.
    let mut case = structural_case(
        NAME,
        groups,
        vec![MaterialAssignment {
            name: "ConfigTestium".to_owned(),
            groups: Vec::new(),
            orientation: None,
            properties: MaterialRecord::default(),
        }],
        vec![BcSpec::Fixed {
            group: "clamp".to_owned(),
        }],
        vec![LoadSpec::Force {
            group: "tip".to_owned(),
            vector: [100.0, 0.0, 0.0],
        }],
    );
    case.geometry.file = PathBuf::from("bar.msh");
    let case_path = dir.path().join("case.toml");
    fs::write(&case_path, case.to_toml_string().expect("serialize case")).expect("write case.toml");

    // Without the user file (empty config root), the material is unknown and
    // validation aborts before creating the results directory.
    let empty_config = TempDir::new().expect("empty config dir");
    let empty_opts = RunOptions {
        config_dir: Some(empty_config.path().to_path_buf()),
        ..RunOptions::default()
    };
    let err = run(&case_path, &empty_opts, &RunContext::new_silent())
        .expect_err("unknown material must fail validation with an empty config root");
    assert!(matches!(err, PipelineError::Validation(_)), "{err:?}");
    assert!(
        err.to_string().contains("ConfigTestium"),
        "validation error must name the unknown material: {err}"
    );
    assert!(
        !dir.path().join(format!("{NAME}.results")).exists(),
        "validation must abort before creating the results directory"
    );

    // The supplied config root defines the material; the run succeeds and
    // the summary reports the mass from the user-supplied density.
    let config = TempDir::new().expect("config dir");
    fs::create_dir_all(config.path().join("fema")).expect("create <config>/fema");
    fs::write(
        config.path().join("fema").join("materials.toml"),
        r#"
[[material]]
name = "ConfigTestium"
model = "isotropic"
youngs_modulus = 100.0e9
poisson_ratio = 0.3
density = 4321.0
"#,
    )
    .expect("write user materials");
    let opts = RunOptions {
        config_dir: Some(config.path().to_path_buf()),
        ..RunOptions::default()
    };
    let outcome = run(&case_path, &opts, &RunContext::new_silent())
        .expect("pipeline run with config-dir user material");
    let Summary::StructuralStatic(summary) = outcome.summary.expect("static summary") else {
        panic!("expected StructuralStatic summary");
    };
    // Constant-density mass is quadrature-exact; 1e-9 relative leaves room
    // for f64 summation round-off while rejecting a wrong density/volume.
    let expected_mass = 4321.0 * 0.2 * 0.02 * 0.02;
    assert_relative_eq!(
        summary.total_mass.expect("density known"),
        expected_mass,
        max_relative = 1.0e-9
    );
    assert!(summary.max_displacement.value.is_finite() && summary.max_displacement.value > 0.0);
}

#[test]
fn cantilever_with_gravity_reactions_balance_weight() {
    const MIN: [f64; 3] = [0.0, 0.0, 0.0];
    const MAX: [f64; 3] = [1.0, 0.2, 0.1];

    let dir = TempDir::new().expect("tempdir");
    let mesh = box_mesh(&BoxMeshSpec {
        min: MIN,
        max: MAX,
        divisions: [2, 1, 1],
    });
    write_msh_tet10(&mesh, &dir.path().join("cantilever.msh")).expect("write cantilever.msh");

    let groups = BTreeMap::from([("clamp".to_owned(), face_group(&[face::XMIN]))]);
    let mut case = structural_case(
        CANTILEVER_NAME,
        groups,
        vec![isotropic_material(
            "steel",
            Vec::new(),
            210.0e9,
            0.3,
            DENSITY,
        )],
        vec![BcSpec::Fixed {
            group: "clamp".to_owned(),
        }],
        vec![LoadSpec::Gravity {
            vector: [0.0, 0.0, -STANDARD_GRAVITY],
        }],
    );
    case.geometry.file = PathBuf::from("cantilever.msh");
    let case_path = dir.path().join("case.toml");
    fs::write(&case_path, case.to_toml_string().expect("serialize case")).expect("write case.toml");

    let outcome = run(
        &case_path,
        &RunOptions::default(),
        &RunContext::new_silent(),
    )
    .expect("gravity cantilever run");
    let Summary::StructuralStatic(summary) = outcome.summary.expect("analysis summary") else {
        panic!("expected StructuralStatic summary");
    };

    let volume = (MAX[0] - MIN[0]) * (MAX[1] - MIN[1]) * (MAX[2] - MIN[2]);
    let mass = DENSITY * volume;
    let weight = mass * STANDARD_GRAVITY;
    assert_relative_eq!(
        summary.total_mass.expect("density known"),
        mass,
        max_relative = 1.0e-9
    );

    assert!(!summary.reactions.is_empty());
    let mut total_reaction = [0.0; 3];
    for reaction in &summary.reactions {
        for (sum, component) in total_reaction.iter_mut().zip(&reaction.force) {
            *sum += *component;
        }
    }

    // Gravity vector is (0, 0, −weight); equilibrium requires the reaction sum
    // to be −weight = (0, 0, +weight). Tolerance: constant body force is
    // integrated exactly, so 1e-8 relative leaves room for direct-solve f64
    // round-off while rejecting a wrong density, volume or sign.
    assert_relative_eq!(total_reaction[2], weight, max_relative = 1.0e-8);
    assert_relative_eq!(total_reaction[0], 0.0, epsilon = weight * 1.0e-8);
    assert_relative_eq!(total_reaction[1], 0.0, epsilon = weight * 1.0e-8);
}
