//! Integration tests for the results-directory store (task M0-15,
//! contracts §12.1–§12.4): round-trips of a Tet10 `ResultSet`, an
//! unstructured mesh with patches, and truncated-file error handling.

use std::collections::BTreeSet;
use std::sync::Arc;

use fema_core::case::AnalysisKind;
use fema_core::ids::Vec3;
use fema_core::mesh::Mesh;
use fema_post::results::{
    Field, Location, ResultMesh, ResultSet, ResultStep, SurfacePatch, UnstructuredMesh,
};
use fema_post::store::{FieldEntry, ResultsDir};
use fema_post::summary::{
    CfdSummary, Extremum, GroupReaction, MeshStats, RemotePointResult, SolveStats, StaticSummary,
    Summary,
};
use tempfile::TempDir;

/// A 1-tet Tet10 reference mesh: 4 corners + 6 mid-edge nodes, internal
/// ordering, positive orientation.
fn one_tet_mesh() -> Mesh {
    Mesh {
        nodes: vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            [0.5, 0.0, 0.0],
            [0.5, 0.5, 0.0],
            [0.0, 0.5, 0.0],
            [0.0, 0.0, 0.5],
            [0.5, 0.0, 0.5],
            [0.0, 0.5, 0.5],
        ],
        tets: vec![[0, 1, 2, 3, 4, 5, 6, 7, 8, 9]],
        tet_volume: vec![1],
        ..Mesh::default()
    }
}

/// `one_tet_mesh` plus one linked boundary triangle (the face spanned by
/// corners 1-2-3), so the store's linkage arrays are non-empty.
fn linked_one_tet_mesh() -> Mesh {
    let mut mesh = one_tet_mesh();
    mesh.tris = vec![[1, 2, 3, 5, 9, 8]];
    mesh.tri_face = vec![0];
    mesh.tri_parent = vec![fema_core::mesh::TriParent {
        tet: 0,
        local_face: 0,
    }];
    mesh
}

fn node_positions(n: usize, offset: f64) -> Vec<Vec3> {
    (0..n)
        .map(|i| {
            let i = i as f64;
            [i + offset, 2.0 * i + offset, 3.0 * i + offset]
        })
        .collect()
}

/// A result set with two steps whose fields cover 1, 3 and 6 components on
/// both `Node` and `Element` locations, including a `NaN` (which must
/// round-trip bitwise through the raw f64 files).
fn sample_result_set(mesh: Mesh) -> ResultSet {
    let internal = Arc::new(mesh);
    let displacement = Field::vector(
        fema_post::DISPLACEMENT,
        Location::Node,
        &node_positions(internal.n_nodes(), 0.0),
    );
    let mut von_mises = Vec::new();
    for i in 0..internal.n_nodes() {
        von_mises.push(1.0e6 + i as f64);
    }
    let mut stress_data = Vec::new();
    for i in 0..6 * internal.n_nodes() {
        stress_data.push(i as f64 * 0.5);
    }
    let stress = Field {
        name: fema_post::STRESS.to_owned(),
        location: Location::Node,
        components: 6,
        data: stress_data,
    };

    let quality = Field::scalar(fema_post::ELEMENT_QUALITY, Location::Element, vec![0.8]);
    let element_gradient = Field::vector("element_gradient", Location::Element, &[[1.0, 2.0, 3.0]]);
    let element_strain = Field {
        name: "element_strain".to_owned(),
        location: Location::Element,
        components: 6,
        data: vec![f64::NAN, 1.0, 2.0, 3.0, 4.0, 5.0],
    };

    let mode_shape = Field {
        name: fema_post::MODE_SHAPE.to_owned(),
        location: Location::Node,
        components: 3,
        data: (0..3 * internal.n_nodes())
            .map(|i| if i == 4 { f64::NAN } else { -(i as f64) })
            .collect(),
    };
    let modal_stress = Field {
        name: fema_post::STRESS.to_owned(),
        location: Location::Element,
        components: 6,
        data: (0..6).map(|i| 2.0 * i as f64).collect(),
    };

    let steps = vec![
        ResultStep {
            id: "static".to_owned(),
            label: "Load case 1".to_owned(),
            time: None,
            frequency_hz: None,
            fields: vec![
                Field::scalar(fema_post::VON_MISES, Location::Node, von_mises),
                displacement,
                stress,
                quality,
                element_gradient,
                element_strain,
            ],
        },
        ResultStep {
            id: "mode_001".to_owned(),
            label: "Mode 1 — 417.8 Hz".to_owned(),
            time: None,
            frequency_hz: Some(417.8),
            fields: vec![mode_shape, modal_stress],
        },
    ];

    let summary = Summary::StructuralStatic(StaticSummary {
        max_displacement: Extremum {
            value: 2.5,
            location: [0.5, 0.5, 0.0],
            entity: 5,
        },
        max_von_mises: Extremum {
            value: 1.0e7,
            location: [0.0, 0.0, 0.0],
            entity: 0,
        },
        max_von_mises_gauss: 1.2e7,
        min_safety_factor: Some(Extremum {
            value: 2.3,
            location: [0.5, 0.5, 0.0],
            entity: 5,
        }),
        required_safety_factor: 1.0,
        pass: Some(true),
        reactions: vec![GroupReaction {
            group: "fixed".to_owned(),
            force: [0.0, 0.0, -1000.0],
            moment: [0.0, 0.0, 0.0],
            about: [0.25, 0.25, 0.25],
        }],
        remote_points: vec![RemotePointResult {
            load_index: 0,
            point: [1.0, 1.0, 1.0],
            displacement: [0.001, 0.0, 0.0],
            rotation: [0.0, 0.0, 0.0],
        }],
        total_mass: Some(12.5),
        mesh: MeshStats {
            n_nodes: internal.n_nodes(),
            n_elements: internal.n_tets(),
            min_quality: Some(1.0),
            avg_quality: Some(1.0),
        },
        solve: SolveStats {
            n_dofs: 30,
            n_eq: 12,
            nnz: 400,
            assemble_s: 0.01,
            factor_s: 0.02,
            solve_s: 0.03,
        },
    });

    ResultSet {
        analysis: AnalysisKind::StructuralStatic,
        mesh: ResultMesh::Tet10(internal),
        steps,
        summary,
    }
}

/// Asserts that two fields are equal down to the last bit (NaN included).
fn assert_fields_bitwise_eq(a: &Field, b: &Field) {
    assert_eq!(a.name, b.name);
    assert_eq!(a.location, b.location);
    assert_eq!(a.components, b.components);
    assert_eq!(
        a.data.len(),
        b.data.len(),
        "field {} length differs",
        a.name
    );
    for (index, (x, y)) in a.data.iter().zip(b.data.iter()).enumerate() {
        assert_eq!(
            x.to_bits(),
            y.to_bits(),
            "field {} value {} differs bitwise: {x} vs {y}",
            a.name,
            index
        );
    }
}

#[test]
fn create_makes_the_required_subdirectories_without_wiping() {
    let tmp = TempDir::new().expect("tempdir");
    let root = tmp.path().join("case.results");
    let dir = ResultsDir::create(&root).expect("create");
    assert_eq!(dir.root, root);
    for sub in ["mesh", "fields", "vtk", "logs", "report"] {
        assert!(root.join(sub).is_dir(), "missing subdirectory {sub}");
    }

    std::fs::write(root.join("report/keep.txt"), b"data").expect("write report file");
    ResultsDir::create(&root).expect("re-create");
    assert!(
        root.join("report/keep.txt").exists(),
        "re-creating must not wipe report/"
    );
}

#[test]
fn open_rejects_a_missing_directory() {
    let tmp = TempDir::new().expect("tempdir");
    let missing = tmp.path().join("does-not-exist.results");
    assert!(ResultsDir::open(&missing).is_err());
}

#[test]
fn tet10_result_set_round_trips_bitwise() {
    let tmp = TempDir::new().expect("tempdir");
    let dir = ResultsDir::create(&tmp.path().join("demo.results")).expect("create");

    let mesh = one_tet_mesh();
    dir.write_mesh(&mesh).expect("write mesh");

    let rs = sample_result_set(mesh.clone());
    let manifest = dir.write_result_set(&rs, "demo").expect("write result set");

    // Manifest sanity.
    assert_eq!(manifest.format_version, 1);
    assert_eq!(manifest.fema_version, env!("CARGO_PKG_VERSION"));
    assert_eq!(manifest.case_name, "demo");
    assert_eq!(manifest.analysis, AnalysisKind::StructuralStatic);
    assert_eq!(manifest.mesh_kind, "tet10");
    assert!(!manifest.created_utc.is_empty());

    // Every field file is listed in the manifest and exists on disk.
    let listed: usize = manifest.steps.iter().map(|s| s.fields.len()).sum();
    let expected: usize = rs.steps.iter().map(|s| s.fields.len()).sum();
    assert_eq!(listed, expected, "manifest must list every field");
    for step in &manifest.steps {
        for entry in &step.fields {
            let path = dir.path(&entry.file);
            assert!(path.is_file(), "field file {} must exist", entry.file);
            let expected_name = format!("fields/{}/{}.f64", step.id, entry.name);
            assert_eq!(entry.file, expected_name, "unexpected file path layout");
        }
    }
    assert!(dir.path("summary.json").is_file());

    // Round-trip.
    let back = dir.read_result_set().expect("read result set");
    assert_eq!(back.analysis, rs.analysis);
    match (&back.mesh, &rs.mesh) {
        (ResultMesh::Tet10(a), ResultMesh::Tet10(b)) => {
            assert_eq!(a.n_nodes(), b.n_nodes());
            assert_eq!(**a, **b);
        }
        _ => panic!("mesh kind changed in round-trip"),
    }
    assert_eq!(back.summary, rs.summary);
    assert_eq!(back.steps.len(), rs.steps.len());
    for (back_step, step) in back.steps.iter().zip(rs.steps.iter()) {
        assert_eq!(back_step.id, step.id);
        assert_eq!(back_step.label, step.label);
        assert_eq!(back_step.time, step.time);
        assert_eq!(back_step.frequency_hz, step.frequency_hz);
        assert_eq!(back_step.fields.len(), step.fields.len());
        for (back_field, field) in back_step.fields.iter().zip(step.fields.iter()) {
            assert_fields_bitwise_eq(back_field, field);
        }
    }

    // The mesh round-trips on its own as well.
    let mesh_back = dir.read_mesh().expect("read mesh");
    assert_eq!(mesh_back, mesh);
}

#[test]
fn update_manifest_round_trips_extras() {
    let tmp = TempDir::new().expect("tempdir");
    let dir = ResultsDir::create(&tmp.path().join("demo.results")).expect("create");
    let mesh = one_tet_mesh();
    dir.write_mesh(&mesh).expect("write mesh");
    let rs = sample_result_set(mesh);
    dir.write_result_set(&rs, "demo").expect("write result set");

    dir.update_manifest(|m| {
        m.vtk_files = vec!["vtk/static.vtu".to_owned()];
    })
    .expect("update manifest");

    let manifest = dir.read_manifest().expect("read manifest");
    assert_eq!(manifest.vtk_files, vec!["vtk/static.vtu"]);
    // The rest of the manifest survived.
    assert_eq!(manifest.steps.len(), 2);
    assert_eq!(manifest.steps[0].id, "static");
    for FieldEntry { file, .. } in &manifest.steps[0].fields {
        assert!(dir.path(file).is_file(), "{file} must still exist");
    }
}

#[test]
fn truncated_field_file_is_a_format_error_naming_the_file() {
    let tmp = TempDir::new().expect("tempdir");
    let dir = ResultsDir::create(&tmp.path().join("demo.results")).expect("create");
    let mesh = one_tet_mesh();
    dir.write_mesh(&mesh).expect("write mesh");
    let rs = sample_result_set(mesh);
    dir.write_result_set(&rs, "demo").expect("write result set");

    // Case 1: truncate to a length that is not a multiple of 8.
    let file = dir.path("fields/static/displacement.f64");
    let bytes = std::fs::read(&file).expect("read field file");
    std::fs::write(&file, &bytes[..bytes.len() - 4]).expect("truncate field file");

    let err = dir
        .read_result_set()
        .expect_err("a truncated field file must fail");
    let message = err.to_string();
    assert!(
        message.contains("fields/static/displacement.f64"),
        "error must name the file, got: {message}"
    );
    assert!(matches!(err, fema_post::StoreError::Format(_)));

    // Case 2: truncate by a whole f64 so the byte length stays valid but the
    // value count no longer matches the mesh.
    let file = dir.path("fields/static/von_mises.f64");
    let bytes = std::fs::read(&file).expect("read field file");
    std::fs::write(&file, &bytes[..bytes.len() - 8]).expect("truncate field file");

    let err = dir
        .read_result_set()
        .expect_err("a short field file must fail");
    let message = err.to_string();
    assert!(
        message.contains("fields/static/von_mises.f64"),
        "error must name the file, got: {message}"
    );
    assert!(matches!(err, fema_post::StoreError::Format(_)));
}

#[test]
fn tri_parent_referencing_a_missing_tet_is_a_format_error() {
    // A corrupt or mesh-mismatched tri_parent.u32 must be rejected at read
    // time, not panic later when a consumer indexes mesh.tets by parent.
    let tmp = TempDir::new().expect("tempdir");
    let dir = ResultsDir::create(&tmp.path().join("demo.results")).expect("create");
    let mesh = linked_one_tet_mesh();
    dir.write_mesh(&mesh).expect("write mesh");

    let file = dir.path("mesh/tri_parent.u32");
    let bytes = std::fs::read(&file).expect("read tri_parent");
    assert!(bytes.len() >= 4, "one tet ⇒ at least one tri parent pair");
    // Overwrite the first parent's tet index with an out-of-range value
    // (little-endian u32 = 999).
    let mut corrupted = bytes;
    corrupted[0..4].copy_from_slice(&999u32.to_le_bytes());
    std::fs::write(&file, &corrupted).expect("corrupt tri_parent");

    let err = dir
        .read_mesh()
        .expect_err("an out-of-range parent must fail");
    let message = err.to_string();
    assert!(
        message.contains("mesh/tri_parent.u32"),
        "error must name the file, got: {message}"
    );
    assert!(matches!(err, fema_post::StoreError::Format(_)));
}

#[test]
fn unlinked_mesh_is_rejected_at_write_time() {
    // A mesh with boundary triangles but no tri_parent linkage cannot be
    // read back; the store must refuse to write it instead of producing an
    // unreadable directory.
    let tmp = TempDir::new().expect("tempdir");
    let dir = ResultsDir::create(&tmp.path().join("demo.results")).expect("create");
    let mut mesh = linked_one_tet_mesh();
    mesh.tri_parent.clear();

    let err = dir
        .write_mesh(&mesh)
        .expect_err("an unlinked mesh must fail");
    let message = err.to_string();
    assert!(
        message.contains("tri_parent") && message.contains("normalize"),
        "error must name the array and the remedy, got: {message}"
    );
    assert!(matches!(err, fema_post::StoreError::Format(_)));
}

#[test]
fn unstructured_mesh_with_patch_round_trips() {
    let tmp = TempDir::new().expect("tempdir");
    let dir = ResultsDir::create(&tmp.path().join("cfd.results")).expect("create");

    let internal = UnstructuredMesh {
        points: vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
        ],
        connectivity: vec![0, 1, 2, 2, 1, 3],
        offsets: vec![0, 3, 6],
        cell_types: vec![5, 5],
    };
    let patch = SurfacePatch {
        name: "inlet".to_owned(),
        mesh: UnstructuredMesh {
            points: vec![internal.points[0], internal.points[1], internal.points[2]],
            connectivity: vec![0, 1, 2],
            offsets: vec![0, 3],
            cell_types: vec![5],
        },
        point_fields: vec![Field::vector(
            fema_post::VELOCITY,
            Location::Point,
            &[[0.1, 0.0, 0.0], [0.2, 0.0, 0.0], [0.3, 0.0, 0.0]],
        )],
        cell_fields: vec![Field::scalar(
            fema_post::PRESSURE,
            Location::Cell,
            vec![101_325.0],
        )],
    };

    let step = ResultStep {
        id: "final".to_owned(),
        label: "t = 10 s".to_owned(),
        time: Some(10.0),
        frequency_hz: None,
        fields: vec![
            Field::vector(
                fema_post::VELOCITY,
                Location::Point,
                &[
                    [0.0, 0.0, 0.1],
                    [0.0, 0.0, 0.2],
                    [0.0, 0.0, 0.3],
                    [0.0, 0.0, 0.4],
                    [0.0, 0.0, 0.5],
                ],
            ),
            Field::scalar(fema_post::PRESSURE, Location::Cell, vec![0.0, -12.5]),
        ],
    };
    let summary = Summary::Cfd(CfdSummary {
        solver: "simpleFoam".to_owned(),
        iterations: 1000,
        converged: true,
        force: None,
        drag_coefficient: Some(0.31),
        lift_coefficient: Some(0.02),
        pressure_drop: Some(15.5),
        y_plus: Vec::new(),
        residual_history: Vec::new(),
        force_history: Vec::new(),
        check_mesh: None,
        mesh: MeshStats {
            n_nodes: internal.points.len(),
            n_elements: internal.n_cells(),
            min_quality: None,
            avg_quality: None,
        },
    });
    let rs = ResultSet {
        analysis: AnalysisKind::CfdIncompressibleSteady,
        mesh: ResultMesh::Unstructured {
            internal: Arc::new(internal.clone()),
            patches: vec![patch.clone()],
        },
        steps: vec![step],
        summary,
    };

    dir.write_unstructured(&internal, std::slice::from_ref(&patch))
        .expect("write unstructured mesh");
    let manifest = dir.write_result_set(&rs, "cfd").expect("write result set");
    assert_eq!(manifest.mesh_kind, "unstructured");
    assert!(dir.path("mesh/patches.json").is_file());

    let back = dir.read_result_set().expect("read result set");
    match (&back.mesh, &rs.mesh) {
        (
            ResultMesh::Unstructured {
                internal: a,
                patches: a_patches,
            },
            ResultMesh::Unstructured {
                internal: b,
                patches: b_patches,
            },
        ) => {
            assert_eq!(**a, **b);
            assert_eq!(a_patches, b_patches);
        }
        _ => panic!("mesh kind changed in round-trip"),
    }
    assert_eq!(back.summary, rs.summary);
    assert_eq!(back.steps.len(), rs.steps.len());
    for (back_step, step) in back.steps.iter().zip(rs.steps.iter()) {
        for (back_field, field) in back_step.fields.iter().zip(step.fields.iter()) {
            assert_fields_bitwise_eq(back_field, field);
        }
    }

    // Patch fields are not listed in manifest.json (they belong to the mesh);
    // verify they round-tripped through patches.json.
    let patches = match &back.mesh {
        ResultMesh::Unstructured { patches, .. } => patches,
        ResultMesh::Tet10(_) => panic!("expected unstructured mesh"),
    };
    assert_eq!(patches.len(), 1);
    assert_eq!(patches[0].name, "inlet");
    assert_eq!(patches[0].point_fields.len(), 1);
    assert_eq!(patches[0].cell_fields.len(), 1);
    assert_fields_bitwise_eq(&patches[0].point_fields[0], &patch.point_fields[0]);
    assert_fields_bitwise_eq(&patches[0].cell_fields[0], &patch.cell_fields[0]);
}

#[test]
fn field_length_mismatch_is_rejected_on_write() {
    let tmp = TempDir::new().expect("tempdir");
    let dir = ResultsDir::create(&tmp.path().join("demo.results")).expect("create");
    let mesh = one_tet_mesh();
    dir.write_mesh(&mesh).expect("write mesh");

    let too_short = Field::scalar(fema_post::VON_MISES, Location::Node, vec![1.0, 2.0]);
    let rs = ResultSet {
        analysis: AnalysisKind::StructuralStatic,
        mesh: ResultMesh::Tet10(Arc::new(mesh)),
        steps: vec![ResultStep {
            id: "static".to_owned(),
            label: "s".to_owned(),
            time: None,
            frequency_hz: None,
            fields: vec![too_short],
        }],
        summary: Summary::StructuralStatic(StaticSummary::default()),
    };

    let err = dir
        .write_result_set(&rs, "demo")
        .expect_err("length mismatch must be rejected on write");
    let message = err.to_string();
    assert!(
        message.contains("von_mises") && message.contains("10 entities"),
        "error must name the field and the expected size, got: {message}"
    );
}

#[test]
fn wrong_format_version_is_rejected_on_read() {
    let tmp = TempDir::new().expect("tempdir");
    let dir = ResultsDir::create(&tmp.path().join("demo.results")).expect("create");
    let mesh = one_tet_mesh();
    dir.write_mesh(&mesh).expect("write mesh");
    let rs = sample_result_set(mesh);
    dir.write_result_set(&rs, "demo").expect("write result set");

    // Simulate a results directory written by an incompatible fema version.
    let manifest_path = dir.path("manifest.json");
    let text = std::fs::read_to_string(&manifest_path).expect("read manifest");
    let patched = text.replace("\"format_version\": 1", "\"format_version\": 999");
    assert_ne!(text, patched, "test relies on format_version being present");
    std::fs::write(&manifest_path, patched).expect("write patched manifest");

    // Both read_manifest and read_result_set validate the version.
    let err = dir
        .read_manifest()
        .expect_err("a wrong format version must be rejected");
    let message = err.to_string();
    assert!(
        matches!(err, fema_post::StoreError::Format(_)),
        "read_manifest must yield a Format error, got: {message}"
    );
    assert!(
        message.contains("999") && message.contains("expects 1"),
        "error must name found and expected versions, got: {message}"
    );

    let err = dir
        .read_result_set()
        .expect_err("a wrong format version must be rejected");
    let message = err.to_string();
    assert!(
        matches!(err, fema_post::StoreError::Format(_)),
        "read_result_set must yield a Format error, got: {message}"
    );
    assert!(
        message.contains("999") && message.contains("expects 1"),
        "error must name found and expected versions, got: {message}"
    );
}

#[test]
fn colliding_field_names_are_rejected_on_write() {
    let tmp = TempDir::new().expect("tempdir");
    let dir = ResultsDir::create(&tmp.path().join("demo.results")).expect("create");
    let mesh = one_tet_mesh();
    dir.write_mesh(&mesh).expect("write mesh");

    // `p_` and `p?` both sanitize to `p_`, so both would write p_.f64.
    let make_field = |name: &str| Field {
        name: name.to_owned(),
        location: Location::Node,
        components: 1,
        data: vec![1.0; 10],
    };
    let rs = |fields: Vec<Field>| ResultSet {
        analysis: AnalysisKind::StructuralStatic,
        mesh: ResultMesh::Tet10(Arc::new(one_tet_mesh())),
        steps: vec![ResultStep {
            id: "static".to_owned(),
            label: "s".to_owned(),
            time: None,
            frequency_hz: None,
            fields,
        }],
        summary: Summary::StructuralStatic(StaticSummary::default()),
    };

    // Case 1: distinct names that sanitize identically.
    let err = dir
        .write_result_set(&rs(vec![make_field("p_"), make_field("p?")]), "demo")
        .expect_err("sanitized name collisions must be rejected");
    let message = err.to_string();
    assert!(
        message.contains("p_") && message.contains("p?"),
        "error must name both colliding names, got: {message}"
    );
    assert!(
        message.contains("fields/static"),
        "error must say where the collision is, got: {message}"
    );

    // Case 2: an exact duplicate name (a superset of case 1).
    let err = dir
        .write_result_set(&rs(vec![make_field("p"), make_field("p")]), "demo")
        .expect_err("duplicate field names must be rejected");
    assert!(matches!(err, fema_post::StoreError::Format(_)));
}

#[test]
fn manifest_listing_a_field_file_twice_is_rejected_on_read() {
    let tmp = TempDir::new().expect("tempdir");
    let dir = ResultsDir::create(&tmp.path().join("demo.results")).expect("create");
    let mesh = one_tet_mesh();
    dir.write_mesh(&mesh).expect("write mesh");
    let rs = sample_result_set(mesh);
    dir.write_result_set(&rs, "demo").expect("write result set");

    // Hand-edit the manifest: a second field entry pointing at the same file.
    let manifest_path = dir.path("manifest.json");
    let text = std::fs::read_to_string(&manifest_path).expect("read manifest");
    let mut value: serde_json::Value = serde_json::from_str(&text).expect("parse manifest");
    let fields = value["steps"][0]["fields"]
        .as_array_mut()
        .expect("fields array");
    let mut duplicate = fields[0].clone();
    duplicate["name"] = serde_json::json!("alias");
    fields.push(duplicate);
    std::fs::write(
        &manifest_path,
        serde_json::to_string_pretty(&value).expect("serialize"),
    )
    .expect("write patched manifest");

    let err = dir
        .read_result_set()
        .expect_err("a duplicated field file must be rejected");
    let message = err.to_string();
    assert!(
        matches!(err, fema_post::StoreError::Format(_)),
        "must be a Format error, got: {message}"
    );
    assert!(
        message.contains("manifest.json") && message.contains(".f64"),
        "error must name the manifest and the file listed twice, got: {message}"
    );
}

#[test]
fn non_monotonic_offsets_are_rejected_on_read() {
    let tmp = TempDir::new().expect("tempdir");
    let dir = ResultsDir::create(&tmp.path().join("cfd.results")).expect("create");

    let mesh = UnstructuredMesh {
        points: vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [1.0, 1.0, 0.0],
        ],
        connectivity: vec![0, 1, 2, 2, 1, 3],
        offsets: vec![0, 3, 6],
        cell_types: vec![5, 5],
    };
    dir.write_unstructured(&mesh, &[]).expect("write mesh");
    // A minimal manifest so read_result_set reaches the mesh read.
    let rs = ResultSet {
        analysis: AnalysisKind::CfdIncompressibleSteady,
        mesh: ResultMesh::Unstructured {
            internal: Arc::new(mesh),
            patches: Vec::new(),
        },
        steps: Vec::new(),
        summary: Summary::Cfd(CfdSummary {
            mesh: MeshStats {
                n_nodes: 4,
                n_elements: 2,
                min_quality: None,
                avg_quality: None,
            },
            ..CfdSummary::default()
        }),
    };
    dir.write_result_set(&rs, "cfd").expect("write result set");

    // Corrupt the offsets so they go backwards after offsets[1] = 6 while
    // the last offset still matches the connectivity length (3 cells).
    let mut bytes = Vec::new();
    for offset in [0_u32, 6, 3, 6] {
        bytes.extend_from_slice(&offset.to_le_bytes());
    }
    std::fs::write(dir.path("mesh/offsets.u32"), &bytes).expect("write offsets");
    std::fs::write(dir.path("mesh/cell_types.u8"), [5_u8, 5, 5]).expect("write cell types");

    let err = dir
        .read_result_set()
        .expect_err("non-monotonic offsets must be rejected");
    let message = err.to_string();
    assert!(
        matches!(err, fema_post::StoreError::Format(_)),
        "must be a Format error, got: {message}"
    );
    assert!(
        message.contains("mesh/offsets.u32") && message.contains("monotonic"),
        "error must name the file and say why, got: {message}"
    );
}

/// A Point-location field on a Tet10 mesh means point/node data (contracts
/// §12.1): the store must size it by mesh nodes — the same mapping the VTU
/// writer uses — not by the CAD vertex point elements (`Mesh::points`, §2.2),
/// which is a semantically different array.
#[test]
fn point_location_field_on_tet10_is_sized_by_nodes() {
    let tmp = TempDir::new().expect("tempdir");
    let dir = ResultsDir::create(&tmp.path().join("demo.results")).expect("create");
    let mesh = one_tet_mesh();
    dir.write_mesh(&mesh).expect("write mesh");

    // 10 nodes on the one-tet reference mesh.
    let make_rs = |data: Vec<f64>| ResultSet {
        analysis: AnalysisKind::StructuralStatic,
        mesh: ResultMesh::Tet10(Arc::new(mesh.clone())),
        steps: vec![ResultStep {
            id: "static".to_owned(),
            label: "s".to_owned(),
            time: None,
            frequency_hz: None,
            fields: vec![Field::scalar("probe_values", Location::Point, data)],
        }],
        summary: Summary::StructuralStatic(StaticSummary::default()),
    };

    // Case 1: a correctly sized Point field (n_nodes values) round-trips.
    let data: Vec<f64> = (0..mesh.n_nodes()).map(|i| 7.5 + i as f64).collect();
    let rs = make_rs(data.clone());
    let manifest = dir.write_result_set(&rs, "demo").expect("write result set");
    assert_eq!(manifest.steps[0].fields[0].location, Location::Point);
    assert!(dir.path(&manifest.steps[0].fields[0].file).is_file());

    let back = dir.read_result_set().expect("read result set");
    assert_eq!(back.steps[0].fields[0].location, Location::Point);
    assert_fields_bitwise_eq(&back.steps[0].fields[0], &rs.steps[0].fields[0]);

    // Case 2: a wrong length is rejected with the same "n_nodes entities"
    // message a Node-location field gets, instead of expecting the CAD
    // vertex point count.
    let err = dir
        .write_result_set(&make_rs(vec![0.0; mesh.n_nodes() + 3]), "demo")
        .expect_err("a Point field not sized by n_nodes must be rejected");
    let message = err.to_string();
    assert!(
        message.contains("probe_values") && message.contains("10 entities"),
        "error must name the field and expect 10 nodes, got: {message}"
    );
}

/// Two step ids whose sanitized names collide (e.g. "a/b" and "a?b" both map
/// to "a_b") must get distinct `fields/<dir>` directories, so their field
/// files cannot silently overwrite each other; readers resolve fields by the
/// manifest-declared paths, so both steps must read back correctly.
#[test]
fn colliding_step_ids_get_distinct_directories_and_round_trip() {
    let tmp = TempDir::new().expect("tempdir");
    let dir = ResultsDir::create(&tmp.path().join("demo.results")).expect("create");
    let mesh = one_tet_mesh();
    dir.write_mesh(&mesh).expect("write mesh");

    let make_step = |id: &str, name: &str, value: f64| ResultStep {
        id: id.to_owned(),
        label: id.to_owned(),
        time: None,
        frequency_hz: None,
        fields: vec![Field {
            name: name.to_owned(),
            location: Location::Node,
            components: 1,
            data: vec![value; 10],
        }],
    };
    let rs = ResultSet {
        analysis: AnalysisKind::StructuralStatic,
        mesh: ResultMesh::Tet10(Arc::new(mesh)),
        steps: vec![
            make_step("a/b", "first", 1.0),
            make_step("a?b", "second", 2.0),
        ],
        summary: Summary::StructuralStatic(StaticSummary::default()),
    };

    let manifest = dir.write_result_set(&rs, "demo").expect("write result set");

    // Two distinct field directories, both present on disk.
    let files: BTreeSet<&str> = manifest
        .steps
        .iter()
        .map(|s| s.fields[0].file.as_str())
        .collect();
    assert_eq!(
        files,
        BTreeSet::from(["fields/a_b/first.f64", "fields/a_b_2/second.f64"]),
        "colliding step ids must land in distinct suffixed directories"
    );
    for file in &files {
        assert!(dir.path(file).is_file(), "{file} must exist");
    }

    // Both steps read back with their own data.
    let back = dir.read_result_set().expect("read result set");
    assert_eq!(back.steps.len(), 2);
    assert_eq!(back.steps[0].id, "a/b");
    assert_fields_bitwise_eq(&back.steps[0].fields[0], &rs.steps[0].fields[0]);
    assert_eq!(back.steps[1].id, "a?b");
    assert_fields_bitwise_eq(&back.steps[1].fields[0], &rs.steps[1].fields[0]);
}
