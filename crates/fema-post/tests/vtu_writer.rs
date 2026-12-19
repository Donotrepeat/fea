//! Integration tests for the VTU writer (task M1-19, contracts §12.4
//! `vtk/`): ASCII structure of a 1-tet file, base64 decoding round-trips,
//! `.pvd` collections, and per-step output of a whole result set.

use std::sync::Arc;

use base64::Engine as _;
use base64::engine::general_purpose::STANDARD as BASE64_STANDARD;
use fema_core::case::AnalysisKind;
use fema_core::ids::Vec3;
use fema_core::mesh::Mesh;
use fema_post::results::{
    Field, Location, ResultMesh, ResultSet, ResultStep, SurfacePatch, UnstructuredMesh,
};
use fema_post::store::ResultsDir;
use fema_post::summary::{MeshStats, SolveStats, StaticSummary, Summary};
use fema_post::{
    VtuEncoding, write_pvd, write_result_set_vtk, write_vtu_tet10, write_vtu_unstructured,
};
use tempfile::TempDir;

/// A 1-tet Tet10 reference mesh: 4 corners + 6 mid-edge nodes, internal
/// (= VTK) ordering, positive orientation.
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

fn node_positions(n: usize, offset: f64) -> Vec<Vec3> {
    (0..n)
        .map(|i| {
            let i = i as f64;
            [i + offset, 2.0 * i + offset, 3.0 * i + offset]
        })
        .collect()
}

/// Returns the text content of the `<DataArray Name="...">` element with the
/// given name.
fn data_array_content(xml: &str, name: &str) -> String {
    let needle = format!("Name=\"{name}\"");
    let attribute = xml.find(&needle).expect("DataArray must be present");
    let tag_end = attribute + xml[attribute..].find('>').expect("DataArray tag end");
    let content_start = tag_end + 1;
    let content_end = content_start
        + xml[content_start..]
            .find("</DataArray>")
            .expect("closing tag");
    xml[content_start..content_end].to_owned()
}

/// Collapses all whitespace runs into single spaces (VTK XML treats them the
/// same way).
fn whitespace_normalized(text: &str) -> String {
    text.split_whitespace().collect::<Vec<_>>().join(" ")
}

fn static_summary(n_nodes: usize, n_elements: usize) -> Summary {
    Summary::StructuralStatic(StaticSummary {
        mesh: MeshStats {
            n_nodes,
            n_elements,
            min_quality: None,
            avg_quality: None,
        },
        solve: SolveStats::default(),
        ..StaticSummary::default()
    })
}

#[test]
fn ascii_tet10_file_has_the_documented_structure() {
    let tmp = TempDir::new().expect("tempdir");
    let path = tmp.path().join("one_tet.vtu");
    let mesh = one_tet_mesh();
    let field = Field::vector(
        fema_post::DISPLACEMENT,
        Location::Node,
        &node_positions(mesh.n_nodes(), 0.0),
    );

    write_vtu_tet10(&path, &mesh, &[&field], &[], VtuEncoding::Ascii).expect("write vtu");
    let text = std::fs::read_to_string(&path).expect("read vtu");

    // Header declares byte order and header type.
    assert!(
        text.contains(
            r#"<VTKFile type="UnstructuredGrid" version="0.1" byte_order="LittleEndian" header_type="UInt32">"#
        ),
        "unexpected VTKFile header: {text}"
    );
    assert!(text.contains(r#"format="ascii""#));
    assert!(text.contains(r#"NumberOfPoints="10" NumberOfCells="1""#));

    // Connectivity: the 10 node indices in internal (VTK) order.
    let connectivity = data_array_content(&text, "connectivity");
    assert_eq!(
        whitespace_normalized(&connectivity),
        "0 1 2 3 4 5 6 7 8 9",
        "connectivity must list the tet nodes in order"
    );
    // Offsets: cumulative, 10 nodes for the single tet.
    let offsets = data_array_content(&text, "offsets");
    assert_eq!(whitespace_normalized(&offsets), "10");
    // Types: 24 = quadratic tetrahedron.
    let types = data_array_content(&text, "types");
    assert_eq!(whitespace_normalized(&types), "24");

    // Points: 10 nodes × 3 components as ASCII Float64.
    let points = data_array_content(&text, "Points");
    let values: Vec<f64> = whitespace_normalized(&points)
        .split(' ')
        .map(|v| v.parse::<f64>().expect("valid float"))
        .collect();
    assert_eq!(values.len(), 30);
    for (index, expected) in mesh.nodes.iter().enumerate() {
        for component in 0..3 {
            // ASCII Display of f64 round-trips exactly.
            assert_eq!(
                values[index * 3 + component],
                expected[component],
                "point {index} component {component}"
            );
        }
    }
    // The vector field carries NumberOfComponents="3".
    assert!(text.contains(r#"Name="displacement""#));
    assert!(text.contains(r#"NumberOfComponents="3""#));
}

#[test]
fn base64_points_decode_back_to_the_exact_coordinates() {
    let tmp = TempDir::new().expect("tempdir");
    let path = tmp.path().join("one_tet.vtu");
    let mesh = one_tet_mesh();

    write_vtu_tet10(&path, &mesh, &[], &[], VtuEncoding::Base64).expect("write vtu");
    let text = std::fs::read_to_string(&path).expect("read vtu");
    assert!(text.contains(r#"format="binary""#));

    let content = data_array_content(&text, "Points");
    let compact: String = content.chars().filter(|c| !c.is_whitespace()).collect();
    let bytes = BASE64_STANDARD.decode(compact).expect("valid base64");

    // UInt32 little-endian byte-count header: 10 points × 3 comps × 8 bytes.
    let count = u32::from_le_bytes(bytes[..4].try_into().expect("header"));
    assert_eq!(count, 240);
    let coords: Vec<f64> = bytes[4..]
        .as_chunks::<8>()
        .0
        .iter()
        .map(|chunk| f64::from_le_bytes(*chunk))
        .collect();
    assert_eq!(coords.len(), 30);
    // Little-endian f64 round-trips bitwise.
    let expected: Vec<f64> = mesh.nodes.iter().flat_map(|p| p.iter()).copied().collect();
    assert_eq!(coords, expected, "coordinates must round-trip exactly");

    // Connectivity decodes as Int64 (8 bytes per index), values 0..9.
    let content = data_array_content(&text, "connectivity");
    let compact: String = content.chars().filter(|c| !c.is_whitespace()).collect();
    let bytes = BASE64_STANDARD.decode(compact).expect("valid base64");
    let count = u32::from_le_bytes(bytes[..4].try_into().expect("header"));
    assert_eq!(count, 80, "10 Int64 indices = 80 bytes");
    let indices: Vec<i64> = bytes[4..]
        .as_chunks::<8>()
        .0
        .iter()
        .map(|chunk| i64::from_le_bytes(*chunk))
        .collect();
    assert_eq!(indices, vec![0, 1, 2, 3, 4, 5, 6, 7, 8, 9]);
}

#[test]
fn base64_field_values_decode_back_exactly() {
    let tmp = TempDir::new().expect("tempdir");
    let path = tmp.path().join("one_tet.vtu");
    let mesh = one_tet_mesh();
    let data: Vec<f64> = (0..mesh.n_nodes()).map(|i| 1.0e6 + i as f64).collect();
    let von_mises = Field::scalar(fema_post::VON_MISES, Location::Node, data.clone());

    write_vtu_tet10(&path, &mesh, &[&von_mises], &[], VtuEncoding::Base64).expect("write vtu");
    let text = std::fs::read_to_string(&path).expect("read vtu");

    // The PointData element advertises von_mises as the default scalars.
    assert!(text.contains(r#"<PointData Scalars="von_mises">"#));

    let content = data_array_content(&text, fema_post::VON_MISES);
    let compact: String = content.chars().filter(|c| !c.is_whitespace()).collect();
    let bytes = BASE64_STANDARD.decode(compact).expect("valid base64");
    let count = u32::from_le_bytes(bytes[..4].try_into().expect("header"));
    assert_eq!(count, 80);
    let values: Vec<f64> = bytes[4..]
        .as_chunks::<8>()
        .0
        .iter()
        .map(|chunk| f64::from_le_bytes(*chunk))
        .collect();
    assert_eq!(values, data);
}

#[test]
fn field_names_are_xml_escaped() {
    let tmp = TempDir::new().expect("tempdir");
    let path = tmp.path().join("one_tet.vtu");
    let mesh = one_tet_mesh();
    let field = Field::scalar("p<ressure&\"x\">", Location::Node, vec![0.0; 10]);

    write_vtu_tet10(&path, &mesh, &[&field], &[], VtuEncoding::Ascii).expect("write vtu");
    let text = std::fs::read_to_string(&path).expect("read vtu");
    assert!(
        text.contains(r#"Name="p&lt;ressure&amp;&quot;x&quot;&gt;""#),
        "field name must be XML-escaped: {text}"
    );
}

#[test]
fn pvd_has_the_dataset_entries_in_order() {
    let tmp = TempDir::new().expect("tempdir");
    let path = tmp.path().join("out.pvd");

    write_pvd(
        &path,
        &[(0.0, "a.vtu".to_owned()), (1.5, "b.vtu".to_owned())],
    )
    .expect("write pvd");
    let text = std::fs::read_to_string(&path).expect("read pvd");
    assert!(text.contains(r#"<VTKFile type="Collection" version="0.1">"#));
    assert!(text.contains(r#"<DataSet timestep="0" part="0" file="a.vtu"/>"#));
    assert!(text.contains(r#"<DataSet timestep="1.5" part="1" file="b.vtu"/>"#));
}

#[test]
fn single_step_result_set_writes_static_vtu_without_pvd() {
    let tmp = TempDir::new().expect("tempdir");
    let dir = ResultsDir::create(&tmp.path().join("demo.results")).expect("create");
    let mesh = one_tet_mesh();
    let step = ResultStep {
        id: "static".to_owned(),
        label: "Load case 1".to_owned(),
        time: None,
        frequency_hz: None,
        fields: vec![
            Field::vector(
                fema_post::DISPLACEMENT,
                Location::Node,
                &node_positions(mesh.n_nodes(), 0.0),
            ),
            Field::scalar(
                fema_post::ELEMENT_QUALITY,
                Location::Element,
                vec![0.9; mesh.n_tets()],
            ),
        ],
    };
    let rs = ResultSet {
        analysis: AnalysisKind::StructuralStatic,
        mesh: ResultMesh::Tet10(Arc::new(mesh)),
        steps: vec![step],
        summary: static_summary(10, 1),
    };

    let paths = write_result_set_vtk(&dir, &rs, VtuEncoding::Base64).expect("write vtk");
    assert_eq!(paths, vec!["vtk/static.vtu"], "no pvd for a single step");
    assert!(!dir.path("vtk/static.pvd").exists());
    assert!(dir.path("vtk/static.vtu").is_file());
    let text = std::fs::read_to_string(dir.path("vtk/static.vtu")).expect("read vtu");
    assert!(text.contains(r#"NumberOfPoints="10" NumberOfCells="1""#));
    assert!(
        text.contains(r#"Name="element_quality""#),
        "cell field in CellData"
    );
}

#[test]
fn two_step_result_set_writes_two_vtu_and_one_pvd() {
    let tmp = TempDir::new().expect("tempdir");
    let dir = ResultsDir::create(&tmp.path().join("demo.results")).expect("create");
    let mesh = one_tet_mesh();
    let (n_nodes, n_tets) = (mesh.n_nodes(), mesh.n_tets());

    let make_step = |id: &str, index: usize| ResultStep {
        id: id.to_owned(),
        label: format!("Mode {index}"),
        time: None,
        frequency_hz: Some(417.8 + index as f64),
        fields: vec![
            Field {
                name: fema_post::MODE_SHAPE.to_owned(),
                location: Location::Node,
                components: 3,
                data: vec![index as f64; 3 * n_nodes],
            },
            Field {
                name: fema_post::STRESS.to_owned(),
                location: Location::Element,
                components: 6,
                data: vec![0.0; 6 * n_tets],
            },
        ],
    };
    let rs = ResultSet {
        analysis: AnalysisKind::StructuralModal,
        mesh: ResultMesh::Tet10(Arc::new(mesh)),
        steps: vec![make_step("mode_001", 1), make_step("mode_002", 2)],
        summary: static_summary(10, 1),
    };

    let paths = write_result_set_vtk(&dir, &rs, VtuEncoding::Base64).expect("write vtk");
    assert_eq!(
        paths,
        vec!["vtk/mode_001.vtu", "vtk/mode_002.vtu", "vtk/modal.pvd"]
    );
    assert!(dir.path("vtk/mode_001.vtu").is_file());
    assert!(dir.path("vtk/mode_002.vtu").is_file());
    assert!(dir.path("vtk/modal.pvd").is_file());

    // Steps without a physical time fall back to their index as timestep.
    // The `file` attribute is relative to the `.pvd`'s own directory
    // (`vtk/`), so it must be the bare file name — ParaView would otherwise
    // look for `vtk/vtk/mode_001.vtu`.
    let pvd = std::fs::read_to_string(dir.path("vtk/modal.pvd")).expect("read pvd");
    assert!(pvd.contains(r#"<DataSet timestep="0" part="0" file="mode_001.vtu"/>"#));
    assert!(pvd.contains(r#"<DataSet timestep="1" part="1" file="mode_002.vtu"/>"#));
}

#[test]
fn physical_step_times_become_pvd_timesteps() {
    let tmp = TempDir::new().expect("tempdir");
    let dir = ResultsDir::create(&tmp.path().join("thermal.results")).expect("create");
    let mesh = one_tet_mesh();
    let n_nodes = mesh.n_nodes();

    let make_step = |id: &str, time: f64| ResultStep {
        id: id.to_owned(),
        label: format!("t = {time} s"),
        time: Some(time),
        frequency_hz: None,
        fields: vec![Field {
            name: fema_post::TEMPERATURE.to_owned(),
            location: Location::Node,
            components: 1,
            data: vec![300.0 + time; n_nodes],
        }],
    };
    let rs = ResultSet {
        analysis: AnalysisKind::ThermalTransient,
        mesh: ResultMesh::Tet10(Arc::new(mesh)),
        steps: vec![make_step("t_000000", 0.0), make_step("t_000010", 10.0)],
        summary: static_summary(10, 1),
    };

    let paths = write_result_set_vtk(&dir, &rs, VtuEncoding::Ascii).expect("write vtk");
    assert_eq!(
        paths,
        vec!["vtk/t_000000.vtu", "vtk/t_000010.vtu", "vtk/thermal.pvd"]
    );
    let pvd = std::fs::read_to_string(dir.path("vtk/thermal.pvd")).expect("read pvd");
    assert!(pvd.contains(r#"timestep="0""#));
    assert!(pvd.contains(r#"timestep="10""#));
}

#[test]
fn duplicate_step_ids_get_unique_file_names() {
    let tmp = TempDir::new().expect("tempdir");
    let dir = ResultsDir::create(&tmp.path().join("demo.results")).expect("create");
    let mesh = one_tet_mesh();
    let n_nodes = mesh.n_nodes();

    let make_step = |id: &str| ResultStep {
        id: id.to_owned(),
        label: id.to_owned(),
        time: None,
        frequency_hz: None,
        fields: vec![Field {
            name: fema_post::TEMPERATURE.to_owned(),
            location: Location::Node,
            components: 1,
            data: vec![300.0; n_nodes],
        }],
    };
    let rs = ResultSet {
        analysis: AnalysisKind::StructuralStatic,
        mesh: ResultMesh::Tet10(Arc::new(mesh)),
        steps: vec![make_step("t_0"), make_step("t_0")],
        summary: static_summary(10, 1),
    };

    let paths = write_result_set_vtk(&dir, &rs, VtuEncoding::Ascii).expect("write vtk");
    assert_eq!(
        paths,
        vec!["vtk/t_0.vtu", "vtk/t_0_2.vtu", "vtk/static.pvd"]
    );
    assert!(dir.path("vtk/t_0_2.vtu").is_file());
}

#[test]
fn unstructured_result_set_writes_internal_and_patch_files() {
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
    let rs = ResultSet {
        analysis: AnalysisKind::CfdIncompressibleSteady,
        mesh: ResultMesh::Unstructured {
            internal: Arc::new(internal.clone()),
            patches: vec![patch.clone()],
        },
        steps: vec![step],
        summary: static_summary(5, 2),
    };

    let paths = write_result_set_vtk(&dir, &rs, VtuEncoding::Ascii).expect("write vtk");
    // Single step → no pvd; the patch gets one extra file.
    assert_eq!(paths, vec!["vtk/final.vtu", "vtk/patch_inlet.vtu"]);

    let text = std::fs::read_to_string(dir.path("vtk/final.vtu")).expect("read vtu");
    assert!(text.contains(r#"NumberOfPoints="5" NumberOfCells="2""#));
    // Point/Cell locations map to PointData/CellData on unstructured meshes.
    let points = data_array_content(&text, fema_post::VELOCITY);
    assert_eq!(
        whitespace_normalized(&points),
        "0 0 0.1 0 0 0.2 0 0 0.3 0 0 0.4 0 0 0.5"
    );
    let pressure = data_array_content(&text, fema_post::PRESSURE);
    assert_eq!(whitespace_normalized(&pressure), "0 -12.5");

    let patch_text =
        std::fs::read_to_string(dir.path("vtk/patch_inlet.vtu")).expect("read patch vtu");
    assert!(patch_text.contains(r#"NumberOfPoints="3" NumberOfCells="1""#));
    let patch_u = data_array_content(&patch_text, fema_post::VELOCITY);
    assert_eq!(whitespace_normalized(&patch_u), "0.1 0 0 0.2 0 0 0.3 0 0");
}

#[test]
fn step_and_patch_stems_share_one_namespace() {
    // A step id `patch_inlet` and a patch named `inlet` would both map to
    // `vtk/patch_inlet.vtu`; the second write must not silently truncate
    // the first.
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
        point_fields: vec![],
        cell_fields: vec![],
    };
    let step = ResultStep {
        id: "patch_inlet".to_owned(),
        label: "final".to_owned(),
        time: Some(10.0),
        frequency_hz: None,
        fields: vec![Field::scalar(
            fema_post::PRESSURE,
            Location::Cell,
            vec![0.0, -12.5],
        )],
    };
    let rs = ResultSet {
        analysis: AnalysisKind::CfdIncompressibleSteady,
        mesh: ResultMesh::Unstructured {
            internal: Arc::new(internal),
            patches: vec![patch],
        },
        steps: vec![step],
        summary: static_summary(5, 2),
    };

    let paths = write_result_set_vtk(&dir, &rs, VtuEncoding::Ascii).expect("write vtk");
    assert_eq!(paths, vec!["vtk/patch_inlet.vtu", "vtk/patch_inlet_2.vtu"]);
    assert!(dir.path("vtk/patch_inlet.vtu").is_file());
    assert!(dir.path("vtk/patch_inlet_2.vtu").is_file());
}

#[test]
fn field_length_mismatch_is_rejected_naming_the_field() {
    let tmp = TempDir::new().expect("tempdir");
    let dir = ResultsDir::create(&tmp.path().join("demo.results")).expect("create");
    let mesh = one_tet_mesh();

    let step = ResultStep {
        id: "static".to_owned(),
        label: "s".to_owned(),
        time: None,
        frequency_hz: None,
        fields: vec![Field::scalar(
            fema_post::VON_MISES,
            Location::Node,
            vec![1.0, 2.0], // too short: 10 nodes expected
        )],
    };
    let rs = ResultSet {
        analysis: AnalysisKind::StructuralStatic,
        mesh: ResultMesh::Tet10(Arc::new(mesh)),
        steps: vec![step],
        summary: static_summary(10, 1),
    };

    let err = write_result_set_vtk(&dir, &rs, VtuEncoding::Ascii)
        .expect_err("length mismatch must be rejected");
    let message = err.to_string();
    assert!(
        message.contains("von_mises") && message.contains("10 entities"),
        "error must name the field and expected size, got: {message}"
    );
}

#[test]
fn cell_location_is_rejected_on_a_tet10_mesh() {
    let tmp = TempDir::new().expect("tempdir");
    let dir = ResultsDir::create(&tmp.path().join("demo.results")).expect("create");
    let mesh = one_tet_mesh();

    let step = ResultStep {
        id: "static".to_owned(),
        label: "s".to_owned(),
        time: None,
        frequency_hz: None,
        fields: vec![Field::scalar("p", Location::Cell, vec![0.0; 1])],
    };
    let rs = ResultSet {
        analysis: AnalysisKind::StructuralStatic,
        mesh: ResultMesh::Tet10(Arc::new(mesh)),
        steps: vec![step],
        summary: static_summary(10, 1),
    };

    let err = write_result_set_vtk(&dir, &rs, VtuEncoding::Ascii)
        .expect_err("cell location is invalid on Tet10");
    let message = err.to_string();
    assert!(
        message.contains("\"p\"") && message.contains("cell"),
        "error must name the field and reason, got: {message}"
    );
}

#[test]
fn unstructured_writer_rejects_inconsistent_offsets() {
    let tmp = TempDir::new().expect("tempdir");
    let path = tmp.path().join("broken.vtu");
    let mesh = UnstructuredMesh {
        points: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
        connectivity: vec![0, 1, 2],
        // Last offset (2) does not match the connectivity length (3).
        offsets: vec![0, 2],
        cell_types: vec![5],
    };
    let err = write_vtu_unstructured(&path, &mesh, &[], &[], VtuEncoding::Ascii)
        .expect_err("inconsistent offsets must be rejected");
    let message = err.to_string();
    assert!(
        message.contains("offset 2") && message.contains("connectivity length 3"),
        "error must say what is wrong, got: {message}"
    );
}
