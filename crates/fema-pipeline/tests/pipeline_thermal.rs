//! Integration tests for the thermal pipeline stages (task M3-12).
//!
//! All tests run without gmsh: each case references a pre-meshed Tet10
//! `box.msh` written with `fema_geometry::write_msh_tet10` from the testkit
//! box mesher (decision D8).

use std::collections::BTreeMap;
use std::fs;
use std::path::PathBuf;

use approx::assert_relative_eq;
use fema_core::case::{AnalysisKind, BcSpec, Case, ProbeSpec, ReportFormat, TimeScheme, TimeSpec};
use fema_core::progress::{RunContext, Stage};
use fema_geometry::write_msh_tet10;
use fema_pipeline::options::{RunOptions, StopAfter};
use fema_pipeline::{PipelineError, run};
use fema_post::ResultsDir;
use fema_post::summary::Summary;
use fema_testkit::box_mesh::{BoxMeshSpec, box_mesh, face};
use fema_testkit::cases::{
    conductor_material, face_group, thermal_steady_case, thermal_transient_case,
};
use tempfile::TempDir;

/// Side length [m] of the steady box fixture.
const STEADY_SIDE: f64 = 0.1;
/// Side length [m] of the transient box fixture.
const TRANSIENT_SIDE: f64 = 0.02;

/// Writes `box.msh` and `case.toml` into `dir`, returning the case path.
fn write_case(dir: &TempDir, mesh: &fema_core::mesh::Mesh, case: &Case) -> PathBuf {
    write_msh_tet10(mesh, &dir.path().join("box.msh")).expect("write box.msh");
    let path = dir.path().join("case.toml");
    fs::write(&path, case.to_toml_string().expect("serialize case")).expect("write case.toml");
    path
}

/// Steady box: fixed hot x-min face (400 K), convection on the other five
/// faces (h = 15 W/(m²·K), ambient 300 K), k = 50 W/(m·K).
fn steady_case(name: &str, report: Vec<ReportFormat>) -> (Case, fema_core::mesh::Mesh) {
    let mesh = box_mesh(&BoxMeshSpec {
        min: [0.0; 3],
        max: [STEADY_SIDE; 3],
        divisions: [2, 2, 2],
    });
    let groups = BTreeMap::from([
        ("hot".to_owned(), face_group(&[face::XMIN])),
        (
            "cooled".to_owned(),
            face_group(&[face::XMAX, face::YMIN, face::YMAX, face::ZMIN, face::ZMAX]),
        ),
    ]);
    let mut case = thermal_steady_case(
        name,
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
    case.output.report = report;
    (case, mesh)
}

/// Transient cooling box: all six faces convect to 300 K (h = 10), initial
/// temperature 400 K, `end = 30 s`, `step = 10 s`, `output_times = [10, 30]`
/// (so snapshots are recorded at 0, 10 and 30 s).
fn transient_case(name: &str, probes: Vec<ProbeSpec>) -> (Case, fema_core::mesh::Mesh) {
    let mesh = box_mesh(&BoxMeshSpec {
        min: [0.0; 3],
        max: [TRANSIENT_SIDE; 3],
        divisions: [1, 1, 1],
    });
    let groups = BTreeMap::from([(
        "walls".to_owned(),
        face_group(&[
            face::XMIN,
            face::XMAX,
            face::YMIN,
            face::YMAX,
            face::ZMIN,
            face::ZMAX,
        ]),
    )]);
    let time = TimeSpec {
        initial_temperature: Some(400.0),
        end: 30.0,
        step: 10.0,
        scheme: TimeScheme::BackwardEuler,
        output_times: vec![10.0, 30.0],
        output_every: None,
        write_interval: None,
        max_courant: None,
    };
    let mut case = thermal_transient_case(
        name,
        time,
        groups,
        vec![conductor_material(
            "steel",
            Vec::new(),
            200.0,
            450.0,
            7850.0,
        )],
        vec![BcSpec::Convection {
            group: "walls".to_owned(),
            h: 10.0,
            ambient: 300.0,
        }],
        Vec::new(),
    );
    case.geometry.file = PathBuf::from("box.msh");
    case.probes = probes;
    (case, mesh)
}

/// The standard transient probes: cube center and a box vertex.
fn transient_probes() -> Vec<ProbeSpec> {
    vec![
        ProbeSpec {
            name: "center".to_owned(),
            point: [0.5 * TRANSIENT_SIDE; 3],
        },
        ProbeSpec {
            name: "corner".to_owned(),
            point: [0.0; 3],
        },
    ]
}

#[test]
fn steady_thermal_runs_end_to_end_with_heat_flows_vtk_and_report() {
    let dir = TempDir::new().expect("tempdir");
    let (case, mesh) = steady_case("thermal-steady", vec![ReportFormat::Html]);
    let case_path = write_case(&dir, &mesh, &case);

    let outcome = run(
        &case_path,
        &RunOptions::default(),
        &RunContext::new_silent(),
    )
    .expect("steady thermal pipeline run");

    let results = dir.path().join("thermal-steady.results");
    assert_eq!(outcome.results_dir, results);

    // VTK: steady writes `final.vtu` only, never a PVD collection.
    assert!(results.join("vtk/final.vtu").is_file());
    assert!(
        !results.join("vtk/thermal.pvd").exists(),
        "steady state must not write thermal.pvd"
    );
    let vtk_names: Vec<String> = fs::read_dir(results.join("vtk"))
        .expect("read vtk dir")
        .filter_map(Result::ok)
        .map(|entry| entry.file_name().to_string_lossy().into_owned())
        .collect();
    assert_eq!(vtk_names, vec!["final.vtu".to_owned()]);

    let results_dir = ResultsDir::open(&results).expect("open results dir");
    let manifest = results_dir.read_manifest().expect("read manifest.json");
    assert_eq!(manifest.analysis, AnalysisKind::ThermalSteady);
    assert_eq!(manifest.vtk_files, vec!["vtk/final.vtu".to_owned()]);
    assert_eq!(manifest.steps.len(), 1);
    assert_eq!(manifest.steps[0].id, "final");
    assert_eq!(manifest.steps[0].label, "Steady state");
    assert_eq!(manifest.steps[0].time, None);
    let field_names: Vec<&str> = manifest.steps[0]
        .fields
        .iter()
        .map(|field| field.name.as_str())
        .collect();
    assert_eq!(field_names, vec!["temperature", "heat_flux"]);
    for field in &manifest.steps[0].fields {
        assert!(
            results.join(&field.file).is_file(),
            "manifest field '{}' must exist",
            field.file
        );
    }

    // Summary: thermal steady, mesh counts, temperature extrema and an
    // energy-balanced heat-flow table (fixed-T inflow = convection outflow).
    let stored = results_dir.read_summary().expect("read summary.json");
    let Summary::Thermal(summary) = &stored else {
        panic!("expected Thermal summary, got {stored:?}");
    };
    assert!(!summary.transient);
    assert_eq!(summary.mesh.n_nodes, mesh.n_nodes());
    assert_eq!(summary.mesh.n_elements, mesh.n_tets());
    assert_relative_eq!(summary.max_temperature.value, 400.0, epsilon = 1.0e-6);
    assert!(
        summary.min_temperature.value > 300.0 && summary.min_temperature.value < 400.0,
        "min temperature {} K should sit between ambient and the hot face",
        summary.min_temperature.value
    );
    assert_eq!(summary.heat_flows.len(), 2);
    let fixed = summary
        .heat_flows
        .iter()
        .find(|flow| flow.bc_type == "fixed_temperature")
        .expect("fixed-temperature heat-flow row");
    assert_eq!(fixed.group, "hot");
    let convection = summary
        .heat_flows
        .iter()
        .find(|flow| flow.bc_type == "convection")
        .expect("convection heat-flow row");
    assert_eq!(convection.group, "cooled");
    assert!(
        fixed.watts < 0.0,
        "heat enters the body through the fixed hot face, leaving flow is negative: {}",
        fixed.watts
    );
    assert!(
        convection.watts > 0.0,
        "convection removes heat (positive leaving flow): {}",
        convection.watts
    );
    let net: f64 = summary.heat_flows.iter().map(|flow| flow.watts).sum();
    let scale = fixed.watts.abs().max(convection.watts.abs()).max(1.0);
    assert!(
        net.abs() <= 1.0e-6 * scale,
        "boundary heat flows must balance (energy balance row: net = {net} W, fixed = {} W, convection = {} W)",
        fixed.watts,
        convection.watts
    );
    let retained_balance = summary
        .energy_balance_w
        .expect("summary carries the net energy balance row");
    assert!(
        retained_balance.abs() <= 1.0e-6 * scale,
        "retained energy balance {retained_balance} W must match the heat-flow sum {net} W"
    );
    assert_relative_eq!(retained_balance, net, epsilon = 1.0e-12);
    assert!(summary.probes.is_empty(), "steady state carries no probes");

    // Raw summary.json carries the tagged thermal kind and heat_flows rows.
    let json: serde_json::Value = serde_json::from_str(
        &fs::read_to_string(results.join("summary.json")).expect("read summary.json"),
    )
    .expect("valid summary.json");
    assert_eq!(json["kind"], "thermal");
    assert_eq!(json["transient"], false);
    assert_eq!(
        json["heat_flows"]
            .as_array()
            .expect("heat_flows array")
            .len(),
        2
    );
    let json_balance = json["energy_balance_w"]
        .as_f64()
        .expect("summary.json must carry energy_balance_w");
    assert!(
        json_balance.abs() <= 1.0e-6 * scale,
        "summary.json energy balance {json_balance} W must be near zero"
    );

    // Returned summary matches the stored one.
    let outcome_summary = outcome
        .summary
        .as_ref()
        .expect("RunOutcome.summary must carry the thermal summary");
    let Summary::Thermal(outcome_summary) = outcome_summary else {
        panic!("expected Thermal outcome summary, got {outcome_summary:?}");
    };
    assert_relative_eq!(
        outcome_summary.max_temperature.value,
        summary.max_temperature.value,
        epsilon = 1.0e-12
    );
    assert_eq!(outcome_summary.heat_flows, summary.heat_flows);

    // Report: generated in the same run and contains the temperature key
    // results and heat-flow table.
    let report_path = results.join("report/report.html");
    assert!(report_path.is_file(), "report.html must be written");
    let html = fs::read_to_string(&report_path).expect("read report.html");
    assert!(html.contains("Max temperature"), "missing max temperature");
    assert!(html.contains("Min temperature"), "missing min temperature");
    assert!(html.contains("400 K"), "missing max temperature value");
    assert!(
        html.contains("Boundary heat flows (+ = leaving the body)"),
        "missing heat-flow table"
    );
    assert!(html.contains("fixed_temperature") && html.contains("convection"));

    // Stage ordering: solver Assemble/Solve, packaging PostProcess, writes
    // WriteResults, then the pipeline's Report stage.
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
        Stage::Report,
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
    assert!(position(Stage::WriteResults) < position(Stage::Report));
}

#[test]
fn transient_thermal_writes_pvd_snapshots_and_probe_histories() {
    let dir = TempDir::new().expect("tempdir");
    let (case, mesh) = transient_case("thermal-transient", transient_probes());
    let case_path = write_case(&dir, &mesh, &case);

    let outcome = run(
        &case_path,
        &RunOptions::default(),
        &RunContext::new_silent(),
    )
    .expect("transient thermal pipeline run");

    let results = dir.path().join("thermal-transient.results");
    assert_eq!(outcome.results_dir, results);

    // Exact stage list: probe resolution is reported as progress inside the
    // solver's own stage events — a probed run must record exactly the same
    // stages as an unprobed one, with no nested/duplicated `Solve` entry
    // (which would double-count the solve time in `stage_times`).
    let stages: Vec<Stage> = outcome
        .stage_times
        .iter()
        .map(|&(stage, _)| stage)
        .collect();
    assert_eq!(
        stages,
        vec![
            Stage::LoadCase,
            Stage::Mesh,
            Stage::Assemble,
            Stage::Solve,
            Stage::PostProcess,
            Stage::WriteResults,
        ],
        "probed transient runs record the unprobed stage list exactly"
    );

    // Snapshots at t = 0 plus the two explicit output times (10 s, 30 s).
    assert!(!results.join("vtk/final.vtu").exists());
    for index in 0..3 {
        assert!(
            results
                .join(format!("vtk/thermal_{index:06}.vtu"))
                .is_file(),
            "snapshot {index} VTU must exist"
        );
    }
    assert!(!results.join("vtk/thermal_000003.vtu").exists());
    let pvd = fs::read_to_string(results.join("vtk/thermal.pvd")).expect("read thermal.pvd");
    assert_eq!(
        pvd.matches("<DataSet").count(),
        3,
        "PVD must contain one DataSet per snapshot: {pvd}"
    );
    for (timestep, file) in [
        ("0", "thermal_000000.vtu"),
        ("10", "thermal_000001.vtu"),
        ("30", "thermal_000002.vtu"),
    ] {
        assert!(
            pvd.contains(&format!("timestep=\"{timestep}\"")),
            "PVD missing timestep {timestep}: {pvd}"
        );
        assert!(pvd.contains(file), "PVD missing file {file}: {pvd}");
    }

    let results_dir = ResultsDir::open(&results).expect("open results dir");
    let manifest = results_dir.read_manifest().expect("read manifest.json");
    assert_eq!(manifest.analysis, AnalysisKind::ThermalTransient);
    assert_eq!(
        manifest.vtk_files,
        vec![
            "vtk/thermal_000000.vtu".to_owned(),
            "vtk/thermal_000001.vtu".to_owned(),
            "vtk/thermal_000002.vtu".to_owned(),
            "vtk/thermal.pvd".to_owned(),
        ]
    );
    let step_ids: Vec<&str> = manifest.steps.iter().map(|step| step.id.as_str()).collect();
    assert_eq!(step_ids, vec!["t_000000", "t_000010", "t_000030"]);
    let step_times: Vec<Option<f64>> = manifest.steps.iter().map(|step| step.time).collect();
    assert_eq!(step_times, vec![Some(0.0), Some(10.0), Some(30.0)]);

    // Summary: transient with both probe histories (one sample per step
    // including t = 0).
    let stored = results_dir.read_summary().expect("read summary.json");
    let Summary::Thermal(summary) = &stored else {
        panic!("expected Thermal summary, got {stored:?}");
    };
    assert!(summary.transient);
    assert_eq!(summary.heat_flows.len(), 1);
    assert_eq!(summary.heat_flows[0].group, "walls");
    assert_eq!(summary.heat_flows[0].bc_type, "convection");
    assert!(summary.heat_flows[0].watts > 0.0);

    assert_eq!(summary.probes.len(), 2);
    let expected_times = vec![0.0, 10.0, 20.0, 30.0];
    for (probe, expected_name) in summary.probes.iter().zip(["center", "corner"]) {
        assert_eq!(probe.name, expected_name);
        assert_eq!(probe.times.len(), 4);
        for (got, expected) in probe.times.iter().zip(&expected_times) {
            assert_relative_eq!(got, expected, epsilon = 1.0e-12);
        }
        assert_eq!(probe.values.len(), 4);
        assert_relative_eq!(probe.values[0], 400.0, epsilon = 1.0e-12);
        for &value in &probe.values {
            assert!(
                (300.0..=400.0).contains(&value),
                "probe {expected_name} temperature {value} K leaves [300, 400]"
            );
        }
        assert!(
            probe.values[3] < probe.values[0],
            "probe {expected_name} must cool from the 400 K initial state"
        );
    }
    assert_eq!(summary.probes[0].point, [0.5 * TRANSIENT_SIDE; 3]);
    assert_eq!(summary.probes[1].point, [0.0; 3]);

    // The summary returned to the caller matches what was stored.
    let outcome_summary = outcome.summary.expect("outcome thermal summary");
    let Summary::Thermal(outcome_summary) = outcome_summary else {
        panic!("expected Thermal outcome summary, got {outcome_summary:?}");
    };
    // The summary returned to the caller matches what was stored. The
    // comparison allows a 1-ULP difference per value: the summary.json
    // *text* is written exactly (serde's f64 serializer emits the
    // shortest round-trip repr), but serde_json's *parser* can land one
    // ULP off the correctly-rounded value for some 17-digit decimals
    // (std's parser is exact — verified against
    // `"…".parse::<f64>()`), so a bit-exact read-back is not guaranteed.
    assert_eq!(outcome_summary.probes.len(), summary.probes.len());
    for (a, b) in outcome_summary.probes.iter().zip(&summary.probes) {
        assert_eq!(a.name, b.name);
        assert_eq!(a.point, b.point);
        assert_eq!(a.times, b.times);
        assert_eq!(a.values.len(), b.values.len());
        for (x, y) in a.values.iter().zip(&b.values) {
            assert!(
                x.to_bits().abs_diff(y.to_bits()) <= 1,
                "probe '{}' value {x} vs stored {y}: more than one ULP apart",
                a.name
            );
        }
    }
    assert_eq!(outcome_summary.transient, summary.transient);
}

#[test]
fn probe_outside_the_body_fails_fast_before_solving() {
    let dir = TempDir::new().expect("tempdir");
    let probes = vec![ProbeSpec {
        name: "outside_probe".to_owned(),
        point: [5.0, 5.0, 5.0],
    }];
    let (case, mesh) = transient_case("thermal-outside-probe", probes);
    let case_path = write_case(&dir, &mesh, &case);

    let err = run(
        &case_path,
        &RunOptions::default(),
        &RunContext::new_silent(),
    )
    .expect_err("a probe outside the mesh must fail the run");

    let PipelineError::Stage { stage, source } = err else {
        panic!("expected PipelineError::Stage, got {err:?}");
    };
    assert_eq!(stage, Stage::Solve);
    let message = source.to_string();
    assert!(
        message.contains(&case_path.display().to_string()),
        "error must name the case file: {message}"
    );
    assert!(
        message.contains("probe[0].point"),
        "error must carry the probe entry path: {message}"
    );
    assert!(
        message.contains("outside_probe"),
        "error must name the probe: {message}"
    );
    assert!(
        message.contains("[5.0, 5.0, 5.0]"),
        "error must carry the probe point: {message}"
    );

    // The mesh stage ran, but no solve, post-processing or result writes did.
    let results = dir.path().join("thermal-outside-probe.results");
    assert!(results.join("mesh/nodes.f64").exists());
    assert!(!results.join("summary.json").exists());
    assert!(!results.join("manifest.json").exists());
    assert!(!results.join("vtk/thermal.pvd").exists());
    assert_eq!(
        fs::read_dir(results.join("fields"))
            .expect("fields directory exists")
            .count(),
        0,
        "no result fields may be written when probe resolution fails"
    );
}

#[test]
fn stop_after_solve_skips_thermal_post_processing_and_writes() {
    let dir = TempDir::new().expect("tempdir");
    let (case, mesh) = steady_case("thermal-solve-only", Vec::new());
    let case_path = write_case(&dir, &mesh, &case);
    let opts = RunOptions {
        stop_after: StopAfter::Solve,
        ..RunOptions::default()
    };

    let outcome =
        run(&case_path, &opts, &RunContext::new_silent()).expect("steady thermal run to Solve");

    let results = dir.path().join("thermal-solve-only.results");
    assert_eq!(outcome.results_dir, results);
    assert!(
        outcome.summary.is_none(),
        "StopAfter::Solve must not produce a summary: {:?}",
        outcome.summary
    );
    assert!(outcome.quality.is_some());

    let stages: Vec<Stage> = outcome
        .stage_times
        .iter()
        .map(|&(stage, _)| stage)
        .collect();
    assert_eq!(
        stages,
        vec![Stage::LoadCase, Stage::Mesh, Stage::Assemble, Stage::Solve],
        "StopAfter::Solve must record only LoadCase/Mesh/Assemble/Solve stages"
    );

    assert!(results.join("mesh/nodes.f64").exists());
    assert!(!results.join("summary.json").exists());
    assert!(!results.join("manifest.json").exists());
    assert!(!results.join("vtk/final.vtu").exists());
    assert_eq!(
        fs::read_dir(results.join("fields"))
            .expect("fields directory exists")
            .count(),
        0
    );
}

#[test]
fn thermal_vtk_output_is_skipped_when_disabled() {
    let dir = TempDir::new().expect("tempdir");
    let (mut case, mesh) = steady_case("thermal-no-vtk", Vec::new());
    case.output.vtk = false;
    let case_path = write_case(&dir, &mesh, &case);

    let outcome = run(
        &case_path,
        &RunOptions::default(),
        &RunContext::new_silent(),
    )
    .expect("steady thermal run with vtk disabled");

    let results = outcome.results_dir.clone();
    assert!(results.join("summary.json").is_file());
    assert!(!results.join("vtk/final.vtu").exists());
    let manifest = ResultsDir::open(&results)
        .expect("open results dir")
        .read_manifest()
        .expect("read manifest.json");
    assert!(manifest.vtk_files.is_empty());
    assert_eq!(manifest.steps.len(), 1);
}
