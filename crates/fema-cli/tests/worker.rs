//! End-to-end tests of the isolated pipeline worker protocol (`fema` binary
//! in `FEMA_PIPELINE_WORKER=1` mode) on a pre-meshed structural case.

use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

use fema_core::case::{BcSpec, Dof, LoadSpec, SolverMethod};
use fema_core::progress::Stage;
use fema_geometry::write_msh_tet10;
use fema_pipeline::RunOptions;
use fema_pipeline::worker::{
    PROTOCOL_VERSION, REQUEST_ENV, WORKER_ENV, WorkerMessage, WorkerRequest, write_request,
};
use fema_testkit::box_mesh::{BoxMeshSpec, box_mesh, face};
use fema_testkit::cases::{face_group, isotropic_material, structural_case};
use tempfile::TempDir;

/// Writes the uniaxial bar mesh + case + worker request into `dir`.
fn write_fixture(dir: &TempDir) -> (PathBuf, PathBuf) {
    let mesh = box_mesh(&BoxMeshSpec {
        min: [0.0, 0.0, 0.0],
        max: [1.0, 0.1, 0.1],
        divisions: [4, 1, 1],
    });
    write_msh_tet10(&mesh, &dir.path().join("bar.msh")).expect("write bar.msh");
    let groups = BTreeMap::from([
        ("xmin".to_owned(), face_group(&[face::XMIN])),
        ("xmax".to_owned(), face_group(&[face::XMAX])),
        ("ymin".to_owned(), face_group(&[face::YMIN])),
        ("zmin".to_owned(), face_group(&[face::ZMIN])),
    ]);
    let mut case = structural_case(
        "worker-bar",
        groups,
        vec![isotropic_material(
            "steel",
            Vec::new(),
            200.0e9,
            0.3,
            7850.0,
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
            vector: [1000.0, 0.0, 0.0],
        }],
    );
    case.geometry.file = PathBuf::from("bar.msh");
    case.solver.method = Some(SolverMethod::Pcg);
    case.solver.pcg_tolerance = Some(1.0e-10);
    let case_path = dir.path().join("case.toml");
    fs::write(&case_path, case.to_toml_string().expect("serialize case")).expect("write case");
    let request = WorkerRequest {
        protocol: PROTOCOL_VERSION,
        case_path,
        options: RunOptions::default(),
    };
    let request_path = dir.path().join("request.json");
    write_request(&request_path, &request).expect("write request");
    (dir.path().join("case.toml"), request_path)
}

fn assert_worker_succeeded(output: &std::process::Output) {
    assert!(
        output.status.success(),
        "worker failed: status={:?}\nstderr:\n{}",
        output.status,
        String::from_utf8_lossy(&output.stderr)
    );
    let stdout = String::from_utf8_lossy(&output.stdout);
    let messages: Vec<WorkerMessage> = stdout
        .lines()
        .map(|line| serde_json::from_str(line).expect("valid worker NDJSON"))
        .collect();
    assert!(
        messages.iter().any(|m| matches!(
            m,
            WorkerMessage::StageStarted {
                stage: Stage::Solve
            }
        )),
        "expected Solve stage started in {messages:?}"
    );
    let last = messages.last().expect("at least the result message");
    match last {
        WorkerMessage::Result {
            ok,
            results_dir,
            summary,
            ..
        } => {
            assert!(*ok, "worker result must be ok");
            let results_dir = results_dir.as_ref().expect("results dir");
            assert!(results_dir.join("summary.json").exists());
            assert!(summary.is_some());
        }
        other => panic!("last message must be Result, got {other:?}"),
    }
}

#[test]
fn fema_binary_runs_worker_protocol_with_pcg() {
    let dir = TempDir::new().expect("tempdir");
    let (_, request_path) = write_fixture(&dir);
    let output = Command::new(env!("CARGO_BIN_EXE_fema"))
        .env(WORKER_ENV, "1")
        .env(REQUEST_ENV, &request_path)
        .output()
        .expect("spawn fema worker");
    assert_worker_succeeded(&output);
}

/// Runs the worker in a systemd user scope with `MemoryMax`/`MemorySwapMax=0`
/// exactly like the GUI launcher does. Skipped when a user systemd scope
/// cannot be created (containers / CI without systemd).
#[test]
fn worker_runs_inside_isolated_systemd_scope_when_available() {
    let probe = Command::new("systemd-run")
        .args([
            "--user",
            "--scope",
            "--quiet",
            "--collect",
            "--slice=app.slice",
            "--",
            "true",
        ])
        .status();
    if !matches!(probe, Ok(status) if status.success()) {
        eprintln!("skipping: user systemd scopes are unavailable");
        return;
    }
    let dir = TempDir::new().expect("tempdir");
    let (_, request_path) = write_fixture(&dir);
    let nanos = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(0, |d| d.as_nanos());
    let unit = format!("fema-worker-test-{}-{nanos}.scope", std::process::id());
    let exe = Path::new(env!("CARGO_BIN_EXE_fema"));
    let output = Command::new("systemd-run")
        .args([
            "--user",
            "--scope",
            "--quiet",
            "--collect",
            "--slice=app.slice",
            &format!("--unit={unit}"),
            "-p",
            "MemoryMax=1073741824",
            "-p",
            "MemorySwapMax=0",
            "--",
        ])
        .arg(exe)
        .env(WORKER_ENV, "1")
        .env(REQUEST_ENV, &request_path)
        .output()
        .expect("spawn systemd-run worker");
    assert_worker_succeeded(&output);
}
