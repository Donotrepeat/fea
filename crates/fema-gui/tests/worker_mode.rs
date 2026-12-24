//! The standalone `fema-gui` binary must honour worker mode before creating a
//! window, so the GUI's isolated-job launcher can self-exec even when the user
//! launched `fema-gui` directly.

use std::collections::BTreeMap;
use std::fs;
use std::path::PathBuf;
use std::process::Command;

use fema_core::case::{BcSpec, Dof, LoadSpec};
use fema_geometry::write_msh_tet10;
use fema_pipeline::RunOptions;
use fema_pipeline::worker::{
    PROTOCOL_VERSION, REQUEST_ENV, WORKER_ENV, WorkerMessage, WorkerRequest, write_request,
};
use fema_testkit::box_mesh::{BoxMeshSpec, box_mesh, face};
use fema_testkit::cases::{face_group, isotropic_material, structural_case};
use tempfile::TempDir;

#[test]
fn fema_gui_binary_runs_as_pipeline_worker_without_display() {
    let dir = TempDir::new().expect("tempdir");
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
        "gui-worker-bar",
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
    let case_path = dir.path().join("case.toml");
    fs::write(&case_path, case.to_toml_string().expect("serialize case")).expect("write case");
    let request_path = dir.path().join("request.json");
    write_request(
        &request_path,
        &WorkerRequest {
            protocol: PROTOCOL_VERSION,
            case_path,
            options: RunOptions::default(),
        },
    )
    .expect("write request");

    let output = Command::new(env!("CARGO_BIN_EXE_fema-gui"))
        .env(WORKER_ENV, "1")
        .env(REQUEST_ENV, &request_path)
        .env_remove("DISPLAY")
        .env_remove("WAYLAND_DISPLAY")
        .output()
        .expect("spawn fema-gui worker");
    assert!(
        output.status.success(),
        "worker failed: {:?}\nstderr:\n{}",
        output.status,
        String::from_utf8_lossy(&output.stderr)
    );
    let stdout = String::from_utf8(output.stdout).expect("utf8 stdout");
    let last = stdout
        .lines()
        .last()
        .map(|line| serde_json::from_str::<WorkerMessage>(line).expect("NDJSON"))
        .expect("result line");
    assert!(
        matches!(last, WorkerMessage::Result { ok: true, .. }),
        "expected ok Result, got {last:?}"
    );
}
