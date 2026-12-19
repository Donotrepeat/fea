//! Integration tests for modal results packaging and per-mode VTU output
//! (task M2-05, contracts §10, §12.1–§12.4).

use std::collections::BTreeMap;
use std::sync::Arc;

use approx::assert_relative_eq;
use fema_core::assign::resolve_materials;
use fema_core::case::{AnalysisKind, BcSpec};
use fema_core::fem_input::FemInput;
use fema_core::groups::{GroupDef, resolve_groups};
use fema_core::ids::Vec3;
use fema_core::material::MaterialLibrary;
use fema_post::names::{MODE_SHAPE, MODE_SHAPE_MAG};
use fema_post::results::{Location, ResultMesh};
use fema_post::store::ResultsDir;
use fema_post::summary::{
    MeshStats, ModalSummary, ModeInfo, ModeParticipation, SolveStats, Summary,
};
use fema_post::{VtuEncoding, write_result_set_vtk};
use fema_structural::{ModalSolution, modal_result_set, modal_summary};
use fema_testkit::box_mesh::{BoxMeshSpec, box_mesh, face};
use fema_testkit::cases::{face_group, modal_case, steel};
use tempfile::TempDir;

fn modal_solution(n_nodes: usize) -> ModalSolution {
    let frequencies_hz = vec![417.8, 912.3];
    let eigenvalues = frequencies_hz
        .iter()
        .map(|f| (2.0 * std::f64::consts::PI * f).powi(2))
        .collect();
    // Tiny raw mass-normalized shapes: packaging must normalize them for
    // display so the maximum nodal magnitude is 1.
    let mode_one: Vec<Vec3> = (0..n_nodes)
        .map(|i| [1.0e-5 * (i as f64 + 1.0), 0.0, 0.0])
        .collect();
    let mode_two: Vec<Vec3> = (0..n_nodes)
        .map(|i| [0.0, 2.0e-6 * (i as f64 + 1.0), -1.0e-6 * i as f64])
        .collect();
    let participation = vec![
        ModeParticipation {
            factor: [0.25, 0.0, 0.0],
            effective_mass: [0.5, 0.0, 0.0],
            fraction: [0.2, 0.0, 0.0],
            cumulative: [0.2, 0.0, 0.0],
        },
        ModeParticipation {
            factor: [0.0, 0.5, 0.0],
            effective_mass: [0.0, 1.25, 0.0],
            fraction: [0.0, 0.5, 0.0],
            cumulative: [0.2, 0.5, 0.0],
        },
    ];
    ModalSolution {
        frequencies_hz,
        eigenvalues,
        modes: vec![mode_one, mode_two],
        participation,
        total_mass: 78.5,
        rigid: vec![false, false],
    }
}

#[test]
fn modal_results_package_two_modes_and_write_one_vtu_per_mode() {
    let mesh = Arc::new(box_mesh(&BoxMeshSpec {
        min: [0.0, 0.0, 0.0],
        max: [0.2, 0.01, 0.01],
        divisions: [2, 1, 1],
    }));
    let defs: BTreeMap<String, GroupDef> = [("fixed".to_owned(), face_group(&[face::XMIN]))].into();
    let case = modal_case(
        "modal_fixture",
        defs,
        vec![steel(Vec::new())],
        vec![BcSpec::Fixed {
            group: "fixed".to_owned(),
        }],
    );
    let groups = resolve_groups(&mesh, &case.groups).expect("groups resolve");
    let materials = resolve_materials(&case, &mesh, &groups, &MaterialLibrary::empty())
        .expect("materials resolve");
    let input = FemInput::new(&case, mesh.as_ref(), &groups, &materials);

    let n_nodes = mesh.n_nodes();
    let sol = modal_solution(n_nodes);
    let mesh_stats = MeshStats {
        n_nodes,
        n_elements: mesh.n_tets(),
        min_quality: Some(0.6),
        avg_quality: Some(0.85),
    };
    let solve = SolveStats {
        n_dofs: 3 * n_nodes,
        n_eq: 18,
        nnz: 123,
        assemble_s: 0.1,
        factor_s: 0.2,
        solve_s: 0.3,
    };

    let rs = modal_result_set(&input, &sol, Arc::clone(&mesh), &mesh_stats, &solve)
        .expect("modal result set");
    assert_eq!(rs.analysis, AnalysisKind::StructuralModal);
    match &rs.mesh {
        ResultMesh::Tet10(m) => {
            assert!(
                Arc::ptr_eq(m, &mesh),
                "modal_result_set must share the supplied Arc<Mesh>"
            );
            assert_eq!(m.nodes, mesh.nodes);
            assert_eq!(m.tets, mesh.tets);
        }
        other => panic!("expected Tet10 mesh, got {other:?}"),
    }
    assert_eq!(rs.steps.len(), sol.frequencies_hz.len());
    assert_eq!(rs.steps.len(), 2);

    let expected = [
        ("mode_001", "Mode 1 — 417.8 Hz", 417.8),
        ("mode_002", "Mode 2 — 912.3 Hz", 912.3),
    ];
    for (step, (id, label, frequency_hz)) in rs.steps.iter().zip(expected) {
        assert_eq!(step.id, id);
        assert_eq!(step.label, label);
        assert_eq!(step.time, None);
        assert_eq!(step.frequency_hz, Some(frequency_hz));

        let names: Vec<&str> = step.fields.iter().map(|f| f.name.as_str()).collect();
        assert_eq!(names, vec![MODE_SHAPE, MODE_SHAPE_MAG]);

        let shape = &step.fields[0];
        assert_eq!(shape.location, Location::Node);
        assert_eq!(shape.components, 3);
        assert_eq!(shape.data.len(), 3 * n_nodes);
        let magnitude = &step.fields[1];
        assert_eq!(magnitude.location, Location::Node);
        assert_eq!(magnitude.components, 1);
        assert_eq!(magnitude.data.len(), n_nodes);
        // Display normalization: max nodal magnitude = 1 to round-off; 1e-12
        // relative leaves ample margin for f64 scaling.
        let max_magnitude = magnitude.data.iter().copied().fold(0.0_f64, f64::max);
        assert_relative_eq!(max_magnitude, 1.0, max_relative = 1.0e-12);
        assert_eq!(shape.magnitude(), magnitude.data);
    }

    let Summary::StructuralModal(summary) = &rs.summary else {
        panic!("expected StructuralModal summary, got {:?}", rs.summary);
    };
    assert_eq!(summary.modes.len(), 2);
    assert_eq!(summary.modes[0].index, 1);
    assert_eq!(summary.modes[0].frequency_hz, 417.8);
    assert_eq!(summary.modes[1].index, 2);
    assert_eq!(summary.modes[1].frequency_hz, 912.3);
    assert_eq!(summary.modes[0].participation, sol.participation[0]);
    assert_eq!(summary.modes[1].participation, sol.participation[1]);
    assert_eq!(summary.total_mass, 78.5);
    assert_eq!(summary.mesh, mesh_stats);
    assert_eq!(summary.solve, solve);

    // Summary JSON round-trips through serde_json; the standalone
    // modal_summary helper carries the same explicit solve stats.
    let explicit = modal_summary(&sol, &mesh_stats, &solve).expect("modal summary");
    assert_eq!(explicit.solve, solve);
    assert_eq!(
        explicit.modes,
        vec![
            ModeInfo {
                index: 1,
                frequency_hz: 417.8,
                rigid: false,
                participation: sol.participation[0].clone(),
            },
            ModeInfo {
                index: 2,
                frequency_hz: 912.3,
                rigid: false,
                participation: sol.participation[1].clone(),
            },
        ]
    );
    let wrapped = Summary::StructuralModal(explicit);
    let json = serde_json::to_string(&wrapped).expect("serialize modal summary");
    let back: Summary = serde_json::from_str(&json).expect("deserialize modal summary");
    assert_eq!(back, wrapped);
    let direct_back: ModalSummary =
        serde_json::from_str(&serde_json::to_string(&summary).expect("serialize ModalSummary"))
            .expect("deserialize ModalSummary");
    assert_eq!(&direct_back, summary);

    // ResultsDir (M0-15) + M1-19 writer: one `.vtu` per mode in vtk/.
    let tmp = TempDir::new().expect("tempdir");
    let dir =
        ResultsDir::create(&tmp.path().join("modal.results")).expect("create results directory");
    dir.write_mesh(&mesh).expect("write mesh");
    dir.write_result_set(&rs, "modal_fixture")
        .expect("write result set");
    assert_eq!(
        dir.read_summary().expect("read summary"),
        rs.summary,
        "summary.json round-trips through the store"
    );
    let summary_json =
        std::fs::read_to_string(dir.path("summary.json")).expect("read summary.json");
    let summary_value: serde_json::Value =
        serde_json::from_str(&summary_json).expect("parse summary.json");
    assert_eq!(summary_value["kind"], "structural_modal");
    assert_eq!(summary_value["total_mass"].as_f64(), Some(78.5));
    assert_eq!(
        summary_value["mesh"]["n_nodes"].as_u64(),
        Some(n_nodes as u64)
    );
    assert_eq!(
        summary_value["mesh"]["n_elements"].as_u64(),
        Some(mesh.n_tets() as u64)
    );
    assert_eq!(summary_value["mesh"]["min_quality"].as_f64(), Some(0.6));
    assert_eq!(summary_value["mesh"]["avg_quality"].as_f64(), Some(0.85));
    assert_eq!(
        summary_value["solve"]["n_dofs"].as_u64(),
        Some((3 * n_nodes) as u64)
    );
    assert_eq!(summary_value["solve"]["n_eq"].as_u64(), Some(18));
    assert_eq!(summary_value["solve"]["nnz"].as_u64(), Some(123));
    assert_eq!(summary_value["solve"]["assemble_s"].as_f64(), Some(0.1));
    assert_eq!(summary_value["solve"]["factor_s"].as_f64(), Some(0.2));
    assert_eq!(summary_value["solve"]["solve_s"].as_f64(), Some(0.3));
    let stored = dir.read_result_set().expect("read result set");
    assert_eq!(stored.steps.len(), rs.steps.len());
    let Summary::StructuralModal(stored_summary) = &stored.summary else {
        panic!("expected StructuralModal summary, got {:?}", stored.summary);
    };
    assert_eq!(stored_summary.mesh, mesh_stats);
    assert_eq!(stored_summary.solve, solve);

    let paths =
        write_result_set_vtk(&dir, &rs, VtuEncoding::Ascii).expect("write per-mode VTK files");
    let vtu_paths: Vec<&String> = paths.iter().filter(|p| p.ends_with(".vtu")).collect();
    assert_eq!(vtu_paths.len(), sol.frequencies_hz.len());
    assert_eq!(vtu_paths, vec!["vtk/mode_001.vtu", "vtk/mode_002.vtu"]);
    let vtu_count_on_disk = std::fs::read_dir(dir.path("vtk"))
        .expect("list vtk directory")
        .filter_map(Result::ok)
        .filter(|entry| entry.path().extension().and_then(|ext| ext.to_str()) == Some("vtu"))
        .count();
    assert_eq!(
        vtu_count_on_disk,
        sol.frequencies_hz.len(),
        "VTU file count must equal the mode count"
    );
    for name in ["mode_001.vtu", "mode_002.vtu"] {
        let text =
            std::fs::read_to_string(dir.path(&format!("vtk/{name}"))).expect("read per-mode VTU");
        assert!(text.contains(r#"Name="mode_shape""#), "{name}: {text}");
        assert!(text.contains(r#"Name="mode_shape_mag""#), "{name}: {text}");
    }
}
