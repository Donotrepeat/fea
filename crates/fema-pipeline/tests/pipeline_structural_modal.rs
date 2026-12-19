//! Integration tests for the modal structural pipeline arm, plus the
//! orthotropic/remote-load static path (task M2-18).
//!
//! All tests run without gmsh: the cases reference pre-meshed Tet10 `.msh`
//! files written with `fema_geometry::write_msh_tet10` from the testkit box
//! mesher (decision D8).

use std::collections::BTreeMap;
use std::fs;
use std::path::PathBuf;

use approx::assert_relative_eq;
use fema_core::case::{AnalysisKind, BcSpec, Case, Coupling, LoadSpec, MaterialAssignment};
use fema_core::material::{ElasticModel, MaterialRecord, Orientation};
use fema_core::progress::{RunContext, Stage};
use fema_geometry::write_msh_tet10;
use fema_pipeline::options::{RunOptions, StopAfter};
use fema_pipeline::{PipelineError, run};
use fema_post::summary::Summary;
use fema_post::{MODE_SHAPE, MODE_SHAPE_MAG, ResultsDir};
use fema_testkit::box_mesh::{BoxMeshSpec, box_mesh, face};
use fema_testkit::cases::{face_group, isotropic_material, modal_case, structural_case};
use tempfile::TempDir;

/// The 1×1×4 rod mesh from the M2-03 modal acceptance test: length 0.2 m,
/// 10 mm × 10 mm square section, four cells along x.
fn rod_mesh() -> fema_core::mesh::Mesh {
    box_mesh(&BoxMeshSpec {
        min: [0.0, 0.0, 0.0],
        max: [0.2, 0.01, 0.01],
        divisions: [4, 1, 1],
    })
}

/// Fixed-free steel rod case with `modes` requested modes.
fn modal_rod_case(name: &str, modes: usize) -> Case {
    let groups = BTreeMap::from([("fixed".to_owned(), face_group(&[face::XMIN]))]);
    let mut case = modal_case(
        name,
        groups,
        vec![isotropic_material(
            "steel",
            Vec::new(),
            210.0e9,
            0.3,
            7850.0,
        )],
        vec![BcSpec::Fixed {
            group: "fixed".to_owned(),
        }],
    );
    case.modal.as_mut().expect("modal table").modes = modes;
    case.geometry.file = PathBuf::from("rod.msh");
    case
}

/// Serializes `case` to `case.toml` in `dir` and returns its path.
fn write_case(dir: &TempDir, case: &Case) -> PathBuf {
    let path = dir.path().join("case.toml");
    fs::write(
        &path,
        case.to_toml_string().expect("case must serialize to TOML"),
    )
    .expect("write case.toml");
    path
}

/// Inline orthotropic material assignment with a local orientation (mirrors
/// the M2-24 benchmark fixture).
fn orthotropic_material(name: &str, orientation: Orientation) -> MaterialAssignment {
    let e1 = 150.0e9;
    let e2 = 10.0e9;
    let e3 = 10.0e9;
    let nu = 0.3;
    let g = e2 / (2.0 * (1.0 + nu));
    MaterialAssignment {
        name: name.to_owned(),
        groups: Vec::new(),
        orientation: Some(orientation),
        properties: MaterialRecord {
            model: Some(ElasticModel::Orthotropic),
            density: Some(2700.0),
            e1: Some(e1),
            e2: Some(e2),
            e3: Some(e3),
            g12: Some(g),
            g23: Some(g),
            g13: Some(g),
            nu12: Some(nu),
            nu23: Some(nu),
            nu13: Some(nu),
            ..MaterialRecord::default()
        },
    }
}

/// Remote point, force and moment of the orthotropic cantilever fixture.
const ORTHO_POINT: [f64; 3] = [0.25, 0.03, 0.04];
const ORTHO_FORCE: [f64; 3] = [20.0, -30.0, -100.0];
const ORTHO_MOMENT: [f64; 3] = [10.0, -5.0, 20.0];

/// Builds the clamped orthotropic cantilever case with a rigid remote tip
/// load and the supplied local material orientation.
fn ortho_remote_case(name: &str, orientation: Orientation) -> Case {
    let groups = BTreeMap::from([
        ("clamp".to_owned(), face_group(&[face::XMIN])),
        ("tip".to_owned(), face_group(&[face::XMAX])),
    ]);
    let mut case = structural_case(
        name,
        groups,
        vec![orthotropic_material("ortho", orientation)],
        vec![BcSpec::Fixed {
            group: "clamp".to_owned(),
        }],
        vec![LoadSpec::Remote {
            group: "tip".to_owned(),
            point: ORTHO_POINT,
            force: ORTHO_FORCE,
            moment: ORTHO_MOMENT,
            coupling: Coupling::Rigid,
        }],
    );
    case.geometry.file = PathBuf::from("ortho.msh");
    case
}

/// End-to-end modal run: 6-mode fixed-base rod with `[geometry] file =
/// "rod.msh"` produces per-mode VTUs, a 6-mode modal summary with ascending
/// positive frequencies, matching fields/manifest and nested stage timings.
#[test]
fn modal_pipeline_writes_six_modes_summary_and_per_mode_vtu() {
    const NAME: &str = "modal-rod-six";
    const MODES: usize = 6;

    let dir = TempDir::new().expect("tempdir");
    let mesh = rod_mesh();
    let n_nodes = mesh.n_nodes();
    let n_tets = mesh.n_tets();
    write_msh_tet10(&mesh, &dir.path().join("rod.msh")).expect("write rod.msh");
    let case = modal_rod_case(NAME, MODES);
    let case_path = write_case(&dir, &case);

    let outcome = run(
        &case_path,
        &RunOptions::default(),
        &RunContext::new_silent(),
    )
    .expect("modal pipeline run");

    let results = dir.path().join(format!("{NAME}.results"));
    assert_eq!(outcome.results_dir, results);
    let results_dir = ResultsDir::open(&results).expect("open results dir");
    let stored = results_dir.read_summary().expect("read summary.json");
    let Summary::StructuralModal(summary) = &stored else {
        panic!("expected StructuralModal summary, got {stored:?}");
    };
    let outcome_summary = outcome
        .summary
        .as_ref()
        .expect("RunOutcome.summary must carry the modal summary");
    let Summary::StructuralModal(outcome_modal) = outcome_summary else {
        panic!("expected StructuralModal outcome summary, got {outcome_summary:?}");
    };

    assert_eq!(summary.modes.len(), MODES);
    assert_eq!(outcome_modal.modes.len(), MODES);
    for (index, (mode, outcome_mode)) in summary.modes.iter().zip(&outcome_modal.modes).enumerate()
    {
        assert_eq!(mode.index, index + 1);
        assert_eq!(outcome_mode.index, index + 1);
        // Stored summary came through summary.json: the JSON float round-trip
        // may differ in the last ULP, so 1e-12 relative compares stored and
        // returned values without depending on formatting.
        assert_relative_eq!(
            mode.frequency_hz,
            outcome_mode.frequency_hz,
            max_relative = 1.0e-12
        );
        assert!(
            mode.frequency_hz.is_finite() && mode.frequency_hz > 0.0,
            "mode {index} frequency must be positive and finite: {}",
            mode.frequency_hz
        );
        assert!(
            !mode.rigid,
            "fixed-base rod mode {} must be elastic",
            index + 1
        );
    }
    for pair in summary.modes.windows(2) {
        assert!(
            pair[0].frequency_hz < pair[1].frequency_hz,
            "frequencies must be strictly ascending: {} then {}",
            pair[0].frequency_hz,
            pair[1].frequency_hz
        );
    }
    assert_eq!(summary.mesh.n_nodes, n_nodes);
    assert_eq!(summary.mesh.n_elements, n_tets);
    // Real model statistics: 3 translation DOFs per node, some equations
    // constrained by the fixed base, nonempty sparsity pattern.
    assert_eq!(summary.solve.n_dofs, 3 * n_nodes);
    assert!(summary.solve.n_eq > 0 && summary.solve.n_eq <= summary.solve.n_dofs);
    assert!(summary.solve.nnz > 0);
    // Real measured timings from the single modal model build: the assembly
    // includes the model build and K/M assembly (strictly positive elapsed
    // wall time), and the eigen solve includes the Lanczos work.
    assert!(
        summary.solve.assemble_s.is_finite() && summary.solve.assemble_s > 0.0,
        "assemble_s must be a measured positive time: {}",
        summary.solve.assemble_s
    );
    // The shift-invert factorization runs inside the Lanczos solve and is
    // folded into solve_s; factor_s is documented as 0.0 (contracts §10).
    assert_eq!(
        summary.solve.factor_s, 0.0,
        "modal eigen factorization time is folded into solve_s"
    );
    assert!(
        summary.solve.solve_s.is_finite() && summary.solve.solve_s > 0.0,
        "solve_s must be a measured positive time: {}",
        summary.solve.solve_s
    );

    // summary.json is tagged structural_modal with one entry per mode.
    let summary_value: serde_json::Value = serde_json::from_str(
        &fs::read_to_string(results.join("summary.json")).expect("read summary.json"),
    )
    .expect("parse summary.json");
    assert_eq!(summary_value["kind"], "structural_modal");
    assert_eq!(summary_value["modes"].as_array().map(Vec::len), Some(MODES));
    assert_eq!(
        summary_value["solve"]["n_dofs"].as_u64(),
        Some((3 * n_nodes) as u64)
    );

    // One VTU per mode, named mode_001.vtu..., plus the modal PVD.
    let vtk_dir = results.join("vtk");
    for index in 1..=MODES {
        let name = format!("mode_{index:03}.vtu");
        let path = vtk_dir.join(&name);
        assert!(path.exists(), "missing {}", path.display());
        let text = fs::read_to_string(&path).expect("read per-mode VTU");
        assert!(text.contains("<VTKFile"), "{name}: missing VTKFile root");
        assert!(
            text.contains(r#"Name="mode_shape""#),
            "{name}: missing mode_shape field"
        );
        assert!(
            text.contains(r#"Name="mode_shape_mag""#),
            "{name}: missing mode_shape_mag field"
        );
    }
    assert!(
        vtk_dir.join("modal.pvd").exists(),
        "multi-step modal runs write vtk/modal.pvd"
    );

    // Manifest: six mode steps with mode fields, and all VTU paths recorded.
    let manifest = results_dir.read_manifest().expect("read manifest.json");
    assert_eq!(manifest.analysis, AnalysisKind::StructuralModal);
    assert_eq!(manifest.case_name, NAME);
    assert_eq!(manifest.steps.len(), MODES);
    for (index, step) in manifest.steps.iter().enumerate() {
        assert_eq!(step.id, format!("mode_{:03}", index + 1));
        assert!(
            step.label.starts_with(&format!("Mode {} — ", index + 1)),
            "unexpected label: {}",
            step.label
        );
        assert!(step.frequency_hz.is_some());
        let field_names: Vec<&str> = step.fields.iter().map(|f| f.name.as_str()).collect();
        assert_eq!(field_names, vec![MODE_SHAPE, MODE_SHAPE_MAG]);
        for field in &step.fields {
            assert!(
                results.join(&field.file).exists(),
                "manifest field file '{}' must exist",
                field.file
            );
        }
    }
    let mut expected_vtk: Vec<String> = (1..=MODES)
        .map(|index| format!("vtk/mode_{index:03}.vtu"))
        .collect();
    expected_vtk.push("vtk/modal.pvd".to_owned());
    assert_eq!(manifest.vtk_files, expected_vtk);

    // Stage order: solver Assemble/Solve, then pipeline PostProcess/WriteResults.
    let stages: Vec<Stage> = outcome
        .stage_times
        .iter()
        .map(|&(stage, _)| stage)
        .collect();
    for expected in [
        Stage::LoadCase,
        Stage::Mesh,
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
    // The modal solve reports both the eigen Solve stage and the post-solve
    // participation Solve stage through the pipeline's stage-timing sink.
    let solve_stages: Vec<usize> = stages
        .iter()
        .enumerate()
        .filter_map(|(index, &stage)| (stage == Stage::Solve).then_some(index))
        .collect();
    assert!(
        solve_stages.len() >= 2,
        "stage_times must include eigen and participation Solve stages: {stages:?}"
    );
    assert!(
        solve_stages
            .last()
            .copied()
            .expect("at least two Solve stages")
            < position(Stage::PostProcess),
        "all solver Solve stages must precede pipeline PostProcess: {stages:?}"
    );
}

/// Modal runs with `[output] vtk = false` skip every VTK artifact (no
/// `vtk/mode_*.vtu`, no `vtk/modal.pvd`) and record an empty
/// `manifest.vtk_files`, while still writing the summary and manifest.
#[test]
fn modal_vtk_output_is_skipped_when_disabled() {
    const NAME: &str = "modal-no-vtk";
    const MODES: usize = 2;

    let dir = TempDir::new().expect("tempdir");
    let mesh = rod_mesh();
    write_msh_tet10(&mesh, &dir.path().join("rod.msh")).expect("write rod.msh");
    let mut case = modal_rod_case(NAME, MODES);
    case.output.vtk = false;
    let case_path = write_case(&dir, &case);

    let outcome = run(
        &case_path,
        &RunOptions::default(),
        &RunContext::new_silent(),
    )
    .expect("modal pipeline run with vtk disabled");

    let results = dir.path().join(format!("{NAME}.results"));
    assert_eq!(outcome.results_dir, results);
    assert!(results.join("summary.json").exists());

    let results_dir = ResultsDir::open(&results).expect("open results dir");
    let stored = results_dir.read_summary().expect("read summary.json");
    let Summary::StructuralModal(summary) = stored else {
        panic!("expected StructuralModal summary, got {stored:?}");
    };
    assert_eq!(summary.modes.len(), MODES);

    assert!(!results.join("vtk/modal.pvd").exists());
    for index in 1..=MODES {
        assert!(
            !results.join(format!("vtk/mode_{index:03}.vtu")).exists(),
            "mode_{index:03}.vtu must not be written when vtk = false"
        );
    }
    let vtk_dir = results.join("vtk");
    if vtk_dir.exists() {
        for entry in fs::read_dir(&vtk_dir).expect("read vtk directory") {
            let path = entry.expect("vtk directory entry").path();
            let ext = path.extension().and_then(|ext| ext.to_str());
            assert!(
                !matches!(ext, Some("vtu" | "pvd")),
                "unexpected VTK artifact when vtk = false: {}",
                path.display()
            );
        }
    }

    let manifest = results_dir.read_manifest().expect("read manifest.json");
    assert!(manifest.vtk_files.is_empty());
    assert_eq!(manifest.steps.len(), MODES);
}

/// The M2-03 fixed-free rod check through the full pipeline: 24 requested
/// modes on the 1×1×4 rod mesh, axial-dominated modes selected via their
/// effective-mass participation factors, within 5 % of bar theory
/// `f_n = (2n−1)/(4L)·√(E/ρ)`.
#[test]
fn modal_pipeline_rod_axial_frequencies_match_bar_theory_within_five_percent() {
    let dir = TempDir::new().expect("tempdir");
    let mesh = rod_mesh();
    write_msh_tet10(&mesh, &dir.path().join("rod.msh")).expect("write rod.msh");
    let case = modal_rod_case("modal-rod-axial", 24);
    let case_path = write_case(&dir, &case);

    let outcome = run(
        &case_path,
        &RunOptions::default(),
        &RunContext::new_silent(),
    )
    .expect("rod modal pipeline run");
    let Summary::StructuralModal(summary) = outcome.summary.expect("modal summary") else {
        panic!("expected StructuralModal summary");
    };
    assert_eq!(summary.modes.len(), 24);
    for pair in summary.modes.windows(2) {
        assert!(
            pair[0].frequency_hz < pair[1].frequency_hz,
            "frequencies must be ascending: {} then {}",
            pair[0].frequency_hz,
            pair[1].frequency_hz
        );
    }

    // Axial-dominated modes have a participation factor in x orders of
    // magnitude above the lateral directions; bending/torsion modes are
    // dominated by y or z.
    let axial: Vec<f64> = summary
        .modes
        .iter()
        .filter(|mode| {
            let [fx, fy, fz] = mode.participation.factor;
            // The first axial mode is essentially pure x; on the Kuhn box
            // mesh higher axial modes pick up a little transverse
            // participation, so require a 10× dominance over x rather than
            // an exact zero.
            fx.abs() > 0.0 && fx.abs() > 10.0 * fy.abs().max(fz.abs())
        })
        .map(|mode| mode.frequency_hz)
        .collect();
    assert!(
        axial.len() >= 2,
        "expected at least two axial-dominated modes among 24, got {axial:?}"
    );

    // Bar theory axial frequencies: f_n = (2n−1)/(4L)·√(E/ρ).
    let c = (210.0e9_f64 / 7850.0).sqrt();
    let l = 0.2;
    for n in 1..=2 {
        let f_theory = (2 * n - 1) as f64 / (4.0 * l) * c;
        let fe = axial[n - 1];
        assert!(
            (fe - f_theory).abs() / f_theory < 0.05,
            "axial mode {n}: FE {fe} Hz vs bar theory {f_theory} Hz"
        );
    }
}

/// `StopAfter::Solve` for modal stops after the solve stage (including the
/// participation part of the modal solve): no packaging, no writes, and no
/// summary; the mesh stage artifacts remain.
#[test]
fn modal_stop_after_solve_skips_packaging_and_writes() {
    const NAME: &str = "modal-solve-only";

    let dir = TempDir::new().expect("tempdir");
    let mesh = rod_mesh();
    write_msh_tet10(&mesh, &dir.path().join("rod.msh")).expect("write rod.msh");
    let case = modal_rod_case(NAME, 2);
    let case_path = write_case(&dir, &case);

    let opts = RunOptions {
        stop_after: StopAfter::Solve,
        ..RunOptions::default()
    };
    let outcome =
        run(&case_path, &opts, &RunContext::new_silent()).expect("modal pipeline run to Solve");

    let results = dir.path().join(format!("{NAME}.results"));
    assert_eq!(outcome.results_dir, results);
    assert!(
        outcome.summary.is_none(),
        "StopAfter::Solve must not produce a modal summary: {:?}",
        outcome.summary
    );
    assert!(
        outcome.quality.is_some(),
        "the mesh stage must still report quality for StopAfter::Solve"
    );

    let stages: Vec<Stage> = outcome
        .stage_times
        .iter()
        .map(|&(stage, _)| stage)
        .collect();
    assert_eq!(stages.first(), Some(&Stage::LoadCase));
    assert_eq!(stages.get(1), Some(&Stage::Mesh));
    assert!(stages.contains(&Stage::Assemble), "{stages:?}");
    assert!(stages.contains(&Stage::Solve), "{stages:?}");
    assert!(
        !stages.contains(&Stage::PostProcess) && !stages.contains(&Stage::WriteResults),
        "StopAfter::Solve must not enter PostProcess/WriteResults: {stages:?}"
    );

    assert!(results.join("logs/fema.log").exists());
    assert!(results.join("mesh/nodes.f64").exists());
    assert!(results.join("mesh/quality.json").exists());
    assert!(!results.join("summary.json").exists());
    assert!(!results.join("manifest.json").exists());
    assert_eq!(
        fs::read_dir(results.join("fields"))
            .expect("fields directory exists")
            .count(),
        0,
        "StopAfter::Solve must not write result fields"
    );
    assert_eq!(
        fs::read_dir(results.join("vtk"))
            .expect("vtk directory exists")
            .filter_map(Result::ok)
            .filter(|entry| entry.path().extension().and_then(|ext| ext.to_str()) == Some("vtu"))
            .count(),
        0,
        "StopAfter::Solve must not write mode VTUs"
    );
}

/// Early validation: `[modal] modes = 0` and `shift_hz <= 0` fail in the
/// validation stage (exit-code-2 class) before the results directory exists.
#[test]
fn modal_validation_rejects_zero_modes_and_nonpositive_shift() {
    let dir = TempDir::new().expect("tempdir");
    let mesh = rod_mesh();
    write_msh_tet10(&mesh, &dir.path().join("rod.msh")).expect("write rod.msh");

    let mut zero_modes = modal_rod_case("modal-invalid-modes", 6);
    zero_modes.modal.as_mut().expect("modal table").modes = 0;
    let path = write_case(&dir, &zero_modes);
    let err = run(&path, &RunOptions::default(), &RunContext::new_silent())
        .expect_err("modes = 0 must fail validation");
    let PipelineError::Validation(report) = &err else {
        panic!("expected PipelineError::Validation, got {err:?}");
    };
    assert!(
        report
            .diagnostics
            .iter()
            .any(|d| d.path == "modal.modes" && d.message.contains("must be >= 1")),
        "expected modal.modes error, got:\n{report}"
    );
    assert!(
        !dir.path().join("modal-invalid-modes.results").exists(),
        "validation must abort before creating the results directory"
    );

    for (index, shift_hz) in [0.0, -5.0].into_iter().enumerate() {
        let name = format!("modal-invalid-shift-{index}");
        let mut case = modal_rod_case(&name, 6);
        case.modal.as_mut().expect("modal table").shift_hz = Some(shift_hz);
        let path = write_case(&dir, &case);
        let err = run(&path, &RunOptions::default(), &RunContext::new_silent())
            .expect_err("non-positive shift_hz must fail validation");
        let PipelineError::Validation(report) = &err else {
            panic!("expected PipelineError::Validation, got {err:?}");
        };
        assert!(
            report
                .diagnostics
                .iter()
                .any(|d| d.path == "modal.shift_hz" && d.message.contains("must be > 0")),
            "expected modal.shift_hz error for {shift_hz}, got:\n{report}"
        );
        assert!(
            !dir.path().join(format!("{name}.results")).exists(),
            "validation must abort before creating the results directory"
        );
    }
}

/// Static case with an orthotropic material + orientation and a rigid remote
/// load runs end-to-end through the pipeline; its summary (and summary.json)
/// carries the remote point result.
#[test]
fn static_orthotropic_material_with_rigid_remote_load_reports_remote_points() {
    const NAME: &str = "ortho-remote";

    let dir = TempDir::new().expect("tempdir");
    let mesh = box_mesh(&BoxMeshSpec {
        min: [0.0, 0.0, 0.0],
        max: [0.2, 0.02, 0.02],
        divisions: [4, 1, 1],
    });
    let n_nodes = mesh.n_nodes();
    let n_tets = mesh.n_tets();
    write_msh_tet10(&mesh, &dir.path().join("ortho.msh")).expect("write ortho.msh");

    // Rotate the local material axes 30° about z to exercise the orientation
    // plumbing through the case-file schema as well as the orthotropic D.
    let angle = 30.0_f64.to_radians();
    let orientation = Orientation {
        axis1: [angle.cos(), angle.sin(), 0.0],
        axis2: [-angle.sin(), angle.cos(), 0.0],
    };
    let case = ortho_remote_case(NAME, orientation);
    let case_path = write_case(&dir, &case);

    let outcome = run(
        &case_path,
        &RunOptions::default(),
        &RunContext::new_silent(),
    )
    .expect("orthotropic + remote static pipeline run");

    let results = dir.path().join(format!("{NAME}.results"));
    assert_eq!(outcome.results_dir, results);
    let summary_ref = outcome.summary.as_ref().expect("static summary");
    let Summary::StructuralStatic(summary) = summary_ref else {
        panic!("expected StructuralStatic summary, got {summary_ref:?}");
    };
    assert_eq!(
        summary.remote_points.len(),
        1,
        "rigid remote load must report one remote point"
    );
    let remote = &summary.remote_points[0];
    assert_eq!(remote.load_index, 0);
    assert_eq!(remote.point, ORTHO_POINT);
    assert!(
        remote
            .displacement
            .iter()
            .chain(remote.rotation.iter())
            .all(|value| value.is_finite()),
        "remote point result must be finite: {remote:?}"
    );
    assert!(
        remote.rotation.iter().any(|&r| r.abs() > 1.0e-12),
        "offset force/moment must produce a visible remote rotation: {remote:?}"
    );
    assert!(summary.max_displacement.value.is_finite() && summary.max_displacement.value > 0.0);
    assert_eq!(summary.mesh.n_nodes, n_nodes);
    assert_eq!(summary.mesh.n_elements, n_tets);
    assert_eq!(summary.solve.n_dofs, 3 * n_nodes);
    assert!(summary.solve.n_eq > 0);
    assert!(summary.solve.nnz > 0);
    // Volume 0.2 × 0.02 × 0.02 = 8e-5 m³ at ρ = 2700 kg/m³ → 0.216 kg.
    // The mass integral is quadrature-exact for constant density on straight
    // tets; 1e-9 relative leaves room for f64 summation round-off while
    // rejecting a wrong density or volume.
    assert_relative_eq!(
        summary.total_mass.expect("density known"),
        2700.0 * 0.2 * 0.02 * 0.02,
        max_relative = 1.0e-9
    );

    // Control: the same mesh/loads with local material axes aligned to global
    // (identity orientation). With the 30° orientation ignored both runs
    // would be identical, so a clear relative difference proves the
    // orientation is applied through the pipeline.
    let identity = Orientation {
        axis1: [1.0, 0.0, 0.0],
        axis2: [0.0, 1.0, 0.0],
    };
    let unrotated_case = ortho_remote_case("ortho-remote-unrotated", identity);
    let unrotated_case_path = write_case(&dir, &unrotated_case);
    let unrotated_outcome = run(
        &unrotated_case_path,
        &RunOptions::default(),
        &RunContext::new_silent(),
    )
    .expect("unrotated orthotropic control run");
    let unrotated_summary = unrotated_outcome
        .summary
        .as_ref()
        .expect("unrotated control summary");
    let Summary::StructuralStatic(unrotated) = unrotated_summary else {
        panic!("expected StructuralStatic control summary, got {unrotated_summary:?}");
    };
    let rotated_disp = remote.displacement;
    let unrotated_disp = unrotated.remote_points[0].displacement;
    let diff = (0..3)
        .map(|c| rotated_disp[c] - unrotated_disp[c])
        .map(|d| d * d)
        .sum::<f64>()
        .sqrt();
    let scale = (0..3)
        .map(|c| unrotated_disp[c] * unrotated_disp[c])
        .sum::<f64>()
        .sqrt()
        .max(1.0e-12);
    assert!(
        diff / scale > 1.0e-2,
        "30° material orientation must change the response by > 1 % \
         (rotated {rotated_disp:?} vs unrotated {unrotated_disp:?})"
    );
    assert!(
        (summary.max_displacement.value - unrotated.max_displacement.value).abs()
            / unrotated.max_displacement.value
            > 1.0e-2,
        "30° material orientation must change max displacement by > 1 % \
         (rotated {} vs unrotated {})",
        summary.max_displacement.value,
        unrotated.max_displacement.value
    );

    // summary.json round-trips the same remote point result.
    let results_dir = ResultsDir::open(&results).expect("open results dir");
    let stored = results_dir.read_summary().expect("read summary.json");
    let Summary::StructuralStatic(stored_summary) = &stored else {
        panic!("expected StructuralStatic summary in summary.json, got {stored:?}");
    };
    assert_eq!(
        stored_summary.remote_points.len(),
        summary.remote_points.len()
    );
    for (stored_remote, remote) in stored_summary
        .remote_points
        .iter()
        .zip(&summary.remote_points)
    {
        assert_eq!(stored_remote.load_index, remote.load_index);
        assert_eq!(stored_remote.point, remote.point);
        for component in 0..3 {
            // The JSON round-trip may differ in the last ulp; 1e-12 relative
            // compares the stored and returned values without depending on
            // float formatting.
            assert_relative_eq!(
                stored_remote.displacement[component],
                remote.displacement[component],
                max_relative = 1.0e-12,
                epsilon = 1.0e-15
            );
            assert_relative_eq!(
                stored_remote.rotation[component],
                remote.rotation[component],
                max_relative = 1.0e-12,
                epsilon = 1.0e-15
            );
        }
    }
    // summary.json float round-trip: 1e-12 relative absorbs the last-ULP
    // decimal serialization difference without masking a real change.
    assert_relative_eq!(
        stored_summary.max_displacement.value,
        summary.max_displacement.value,
        max_relative = 1.0e-12
    );

    let manifest = results_dir.read_manifest().expect("read manifest.json");
    assert_eq!(manifest.analysis, AnalysisKind::StructuralStatic);
    assert_eq!(manifest.steps.len(), 1);
    assert_eq!(manifest.steps[0].id, "static");
    assert_eq!(manifest.vtk_files, vec!["vtk/static.vtu".to_owned()]);
    assert!(results.join("vtk/static.vtu").exists());

    let stages: Vec<Stage> = outcome
        .stage_times
        .iter()
        .map(|&(stage, _)| stage)
        .collect();
    let position = |stage: Stage| {
        stages
            .iter()
            .position(|&candidate| candidate == stage)
            .unwrap_or_else(|| panic!("stage_times missing {stage:?}: {stages:?}"))
    };
    assert!(position(Stage::Assemble) < position(Stage::Solve));
    assert!(position(Stage::Solve) < position(Stage::PostProcess));
    assert!(position(Stage::PostProcess) < position(Stage::WriteResults));
}
