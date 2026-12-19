//! GeometryModel acceptance tests — task M1-23 (contracts §8.2).
//!
//! * The hand-written `fixtures/two_faces.msh` (two surface entities with two
//!   triangles each, one volume bounding both) gives 2 faces with the right
//!   areas and `adjacent_volumes = [1]`.
//! * JSON round-trip equality.
//! * A pre-meshed (decision D8) box mesh read through `write_msh_tet10`
//!   builds 6 faces of area 1 m² each from Tri6 splits.
//! * `test-gmsh`-gated: the STEP box 0.1×0.02×0.02 → 6 faces, total area
//!   0.0088 m², correct bbox (proves `Geometry.OCCTargetUnit = "M"`).

use std::path::Path;

use approx::assert_relative_eq;
use fema_core::progress::{CancelToken, NullSink, RunContext};
use fema_core::tools::ToolPaths;
use fema_core::{Tool, case::GeometrySpec};
use fema_testkit::box_mesh::{BoxMeshSpec, box_mesh};
use tempfile::TempDir;

use fema_geometry::msh::{MshFile, element_type, read_msh, write_msh_tet10};
use fema_geometry::{GeometryModel, model_from_msh};

/// The hand-written two-face fixture.
const TWO_FACES: &str = include_str!("fixtures/two_faces.msh");

/// A silent run context with fresh cancellation.
fn ctx() -> RunContext {
    RunContext {
        progress: std::sync::Arc::new(NullSink),
        cancel: CancelToken::new(),
        tools: ToolPaths::default(),
    }
}

#[test]
fn fixture_gives_two_faces_with_right_areas_and_adjacency() {
    let dir = TempDir::new().expect("tempdir");
    let case = dir.path().join("two_faces.msh");
    std::fs::write(&case, TWO_FACES).expect("write fixture");

    let spec = GeometrySpec {
        file: case.clone(),
        stl_scale: None,
        stl_feature_angle: None,
    };
    let model = fema_geometry::load_geometry(&spec, dir.path(), &dir.path().join("work"), &ctx())
        .expect("the .msh loads directly (decision D8, no gmsh)");

    assert_eq!(model.faces.len(), 2, "2 surface entities → 2 faces");
    assert_eq!(model.volumes, vec![1]);

    for (i, face) in model.faces.iter().enumerate() {
        assert_eq!(face.id, (i + 1) as u32, "face id = entity tag, sorted");
        // Each face is a unit square made of two half-unit triangles; the
        // 1e-12 tolerance is exact triangulation arithmetic.
        assert_relative_eq!(face.area, 1.0, epsilon = 1e-12);
        assert_eq!(face.adjacent_volumes, vec![1], "the volume bounds both");
        assert_eq!(face.triangles.len(), 2);
    }
}

#[test]
fn json_round_trip_is_equal() {
    let msh = fema_geometry::parse_msh(TWO_FACES).expect("the fixture parses");
    let model = model_from_msh(&msh, Path::new("two_faces.msh"));

    let dir = TempDir::new().expect("tempdir");
    let path = dir.path().join("geometry.json");
    model.save_json(&path).expect("save_json succeeds");
    let loaded = GeometryModel::load_json(&path).expect("load_json succeeds");
    assert_eq!(loaded, model, "the JSON round-trip must be exactly equal");
}

/// A pre-meshed box (decision D8): the model is built from the Tet10 mesh's
/// Tri6 tris, each split into 4 linear triangles.
#[test]
fn pre_meshed_box_builds_six_faces_from_tri6() {
    let mesh = box_mesh(&BoxMeshSpec {
        min: [0.0, 0.0, 0.0],
        max: [1.0, 1.0, 1.0],
        divisions: [1, 1, 1],
    });
    let dir = TempDir::new().expect("tempdir");
    let path = dir.path().join("box.msh");
    write_msh_tet10(&mesh, &path).expect("the writer succeeds");

    let msh: MshFile = read_msh(&path).expect("the written file parses");
    assert!(
        msh.blocks
            .iter()
            .any(|b| b.entity_dim == 2 && b.element_type == element_type::TRI6),
        "the pre-meshed file carries Tri6 surface blocks"
    );

    let model = model_from_msh(&msh, &path);
    assert_eq!(model.faces.len(), 6, "one face per box side");
    assert_eq!(model.volumes, vec![1]);
    // Six unit-square sides of a 1 m cube; exact triangulation arithmetic.
    let total: f64 = model.faces.iter().map(|f| f.area).sum();
    assert_relative_eq!(total, 6.0, epsilon = 1e-12);
    for face in &model.faces {
        assert_eq!(face.adjacent_volumes, vec![1]);
        // Two Tri6 per side, split into 4 sub-triangles each.
        assert_eq!(face.triangles.len(), 8);
    }
    assert_eq!(model.bbox.min, [0.0, 0.0, 0.0]);
    assert_eq!(model.bbox.max, [1.0, 1.0, 1.0]);
}

// ------------------------------------------------- test-gmsh STEP box test ---

/// The full `load_geometry` path on a gmsh-generated STEP box 0.1×0.02×0.02:
/// 6 faces, total area 0.0088 m², bbox in metres (proves
/// `Geometry.OCCTargetUnit = "M"` converts the mm-unit STEP).
#[test]
#[cfg_attr(
    not(feature = "test-gmsh"),
    ignore = "requires gmsh: enable feature test-gmsh"
)]
fn step_box_loads_with_six_faces_and_exact_area() {
    let gmsh = fema_testkit::require_tool(Tool::Gmsh);
    let temp = fema_testkit::temp_dir();

    // Generate the STEP box with gmsh's OpenCASCADE kernel (M1-35 pattern).
    let gen_geo = temp.path().join("box.geo");
    std::fs::write(
        &gen_geo,
        "SetFactory(\"OpenCASCADE\");\nBox(1) = {0,0,0, 0.1,0.02,0.02};\nSave \"box.step\";\n",
    )
    .expect("write box.geo");
    let spec = fema_core::process::ProcessSpec {
        program: gmsh,
        args: vec![
            gen_geo.to_string_lossy().into_owned(),
            "-0".to_owned(),
            "-nopopup".to_owned(),
            "-nt".to_owned(),
            "1".to_owned(),
        ],
        cwd: Some(temp.path().to_path_buf()),
        env: Vec::new(),
        log_file: None,
        source_label: "gmsh".to_owned(),
    };
    fema_core::process::run_streaming(&spec, &ctx(), &mut |_, _| {})
        .expect("gmsh box.step generation failed");

    let geometry = GeometrySpec {
        file: std::path::PathBuf::from("box.step"),
        stl_scale: None,
        stl_feature_angle: None,
    };
    let work = temp.path().join("work");
    let model = fema_geometry::load_geometry(&geometry, temp.path(), &work, &ctx())
        .expect("the STEP box loads");

    assert_eq!(model.faces.len(), 6, "a box has six CAD faces");
    assert!(
        model.faces.windows(2).all(|w| w[0].id < w[1].id),
        "faces are sorted by id"
    );
    assert_eq!(model.volumes, vec![1]);

    // 2·(0.1·0.02·2 + 0.02·0.02) = 0.0088 m²; 1e-6 relative per the task
    // (the triangulated preview area converges to the exact face area).
    let total: f64 = model.faces.iter().map(|f| f.area).sum();
    assert_relative_eq!(total, 0.0088, max_relative = 1e-6);
    for face in &model.faces {
        assert_eq!(face.adjacent_volumes, vec![1], "single volume box");
    }

    // The bbox must be the 0.1×0.02×0.02 box in metres, not millimetres.
    assert_relative_eq!(model.bbox.min[0], 0.0, epsilon = 1e-9);
    assert_relative_eq!(model.bbox.min[1], 0.0, epsilon = 1e-9);
    assert_relative_eq!(model.bbox.min[2], 0.0, epsilon = 1e-9);
    assert_relative_eq!(model.bbox.max[0], 0.1, epsilon = 1e-9);
    assert_relative_eq!(model.bbox.max[1], 0.02, epsilon = 1e-9);
    assert_relative_eq!(model.bbox.max[2], 0.02, epsilon = 1e-9);

    // The JSON round-trip through the saved model keeps everything equal.
    let json = work.join("geometry.json");
    model.save_json(&json).expect("save_json succeeds");
    let loaded = GeometryModel::load_json(&json).expect("load_json succeeds");
    assert_eq!(loaded, model);
}
