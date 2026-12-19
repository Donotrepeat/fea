//! `generate_mesh` acceptance tests — task M1-25 (contracts §8.3).
//!
//! * The no-tool path (decision D8): a pre-meshed `.msh` geometry is read
//!   directly — no gmsh, and no `[mesh]` table needed. The testkit box mesh
//!   written with `write_msh_tet10` comes back normalized and valid.
//! * `test-gmsh`-gated: the STEP box 0.1×0.02×0.02 (volume 4e-5 m³) meshed
//!   with size 0.005 and an STL box with `stl_scale` (decision D12).

use std::path::Path;
use std::sync::Arc;

use approx::assert_relative_eq;
use fema_core::case::LoadedCase;
use fema_core::progress::{CancelToken, NullSink, RunContext};
use fema_core::tools::ToolPaths;
use fema_core::{Tool, process::ProcessSpec, process::run_streaming};
use fema_geometry::stl::write_binary_stl;
use fema_testkit::box_mesh::{BoxMeshSpec, box_mesh};
use fema_testkit::{require_tool, temp_dir};

use fema_mesh::generate_mesh;

/// A run context with the given tool paths.
fn ctx(tools: ToolPaths) -> RunContext {
    RunContext {
        progress: Arc::new(NullSink),
        cancel: CancelToken::new(),
        tools,
    }
}

/// Writes a minimal case TOML into `dir` and loads it.
fn load_case(dir: &Path, geometry: &str) -> LoadedCase {
    let path = dir.join("case.toml");
    std::fs::write(
        &path,
        format!(
            "[case]\nname = \"box\"\nanalysis = \"structural.static\"\n\n[geometry]\n{geometry}\n"
        ),
    )
    .expect("write case.toml");
    LoadedCase::load(&path).expect("the case loads")
}

/// Shared assertions of a generated box mesh: all tets positively oriented,
/// every tri linked, face tags 1..6, total volume `volume`.
fn assert_valid_box_mesh(mesh: &fema_core::mesh::Mesh, volume: f64) {
    mesh.validate().expect("the mesh validates");

    for e in 0..mesh.n_tets() {
        assert!(
            mesh.tet_corner_volume(e as u32) > 0.0,
            "tet {e} must be positively oriented"
        );
    }
    assert!(
        !mesh.tris.is_empty() && mesh.tri_parent.len() == mesh.tris.len(),
        "every boundary tri must be linked to its owning tet"
    );
    assert_eq!(
        mesh.face_tags(),
        (1..=6).collect::<Vec<_>>(),
        "a box must have the 6 face tags 1..6"
    );

    // The corner-corner linear volumes telescope to the enclosed volume for
    // a conformal mesh (the box's mid-side nodes lie on its flat faces).
    let total: f64 = (0..mesh.n_tets())
        .map(|e| mesh.tet_corner_volume(e as u32))
        .sum();
    // Tolerance: relative 1e-6 per the acceptance criterion (the box is
    // flat-faced, so the sum is exact up to fp rounding).
    assert_relative_eq!(total, volume, max_relative = 1e-6);
}

// --------------------------------------------------- pre-meshed (D8) ---

#[test]
fn pre_meshed_msh_input_skips_gmsh() {
    let temp = temp_dir();

    let original = box_mesh(&BoxMeshSpec {
        min: [0.0, 0.0, 0.0],
        max: [0.02, 0.02, 0.02],
        divisions: [1, 1, 1],
    });
    let path = temp.path().join("box.msh");
    fema_geometry::write_msh_tet10(&original, &path).expect("write box.msh");

    // No [mesh] table: a pre-meshed input needs no meshing settings.
    let loaded = load_case(temp.path(), "file = \"box.msh\"");
    let work = temp.path().join("mesh");
    let mesh = generate_mesh(&loaded, &work, &ctx(ToolPaths::default()))
        .expect("a pre-meshed .msh input needs no gmsh");

    assert_eq!(mesh.n_tets(), original.n_tets(), "the same tets come back");
    assert_valid_box_mesh(&mesh, 0.02 * 0.02 * 0.02);
}

// ------------------------------------------- test-gmsh STEP/STL boxes ---

/// Generates a STEP box 0.1×0.02×0.02 with gmsh itself (the M1-35 generator
/// approach) into `dir` and returns its path.
fn generate_step_box(gmsh: &Path, dir: &Path) -> std::path::PathBuf {
    let gen_geo = dir.join("box.geo");
    std::fs::write(
        &gen_geo,
        "SetFactory(\"OpenCASCADE\");\nBox(1) = {0,0,0, 0.1,0.02,0.02};\nSave \"box.step\";\n",
    )
    .expect("write box.geo");
    let spec = ProcessSpec {
        program: gmsh.to_path_buf(),
        args: vec![
            gen_geo.to_string_lossy().into_owned(),
            "-0".to_owned(),
            "-nopopup".to_owned(),
            "-nt".to_owned(),
            "1".to_owned(),
        ],
        cwd: Some(dir.to_path_buf()),
        env: Vec::new(),
        log_file: None,
        source_label: "gmsh".to_owned(),
    };
    run_streaming(&spec, &ctx(ToolPaths::detect()), &mut |_, _| {})
        .unwrap_or_else(|e| panic!("gmsh box.step generation failed: {e}"));
    let step = dir.join("box.step");
    assert!(step.is_file(), "gmsh must have written box.step");
    step
}

/// A watertight, consistently oriented mm box 100×20×20 as binary STL.
fn write_mm_box_stl(path: &Path) {
    let vertices: Vec<[f64; 3]> = vec![
        [0.0, 0.0, 0.0],
        [100.0, 0.0, 0.0],
        [100.0, 20.0, 0.0],
        [0.0, 20.0, 0.0],
        [0.0, 0.0, 20.0],
        [100.0, 0.0, 20.0],
        [100.0, 20.0, 20.0],
        [0.0, 20.0, 20.0],
    ];
    // Every face CCW seen from outside (outward normals).
    let tris: Vec<[u32; 3]> = vec![
        [0, 2, 1],
        [0, 3, 2], // z = 0
        [4, 5, 6],
        [4, 6, 7], // z = 20
        [0, 1, 5],
        [0, 5, 4], // y = 0
        [3, 7, 6],
        [3, 6, 2], // y = 20
        [0, 4, 7],
        [0, 7, 3], // x = 0
        [1, 2, 6],
        [1, 6, 5], // x = 100
    ];
    write_binary_stl(path, &vertices, &tris).expect("write box_mm.stl");
}

#[test]
#[cfg_attr(
    not(feature = "test-gmsh"),
    ignore = "requires gmsh: enable feature test-gmsh"
)]
fn meshes_the_step_box() {
    let gmsh = require_tool(Tool::Gmsh);
    let temp = temp_dir();

    generate_step_box(&gmsh, temp.path());

    let loaded = load_case(temp.path(), "file = \"box.step\"\n\n[mesh]\nsize = 0.005\n");
    let work = temp.path().join("mesh");
    let mesh =
        generate_mesh(&loaded, &work, &ctx(ToolPaths::detect())).expect("the STEP box meshes");

    assert_valid_box_mesh(&mesh, 0.1 * 0.02 * 0.02); // 4e-5 m³

    // The meshing artifacts stay in work_dir for the pipeline / report.
    assert!(work.join("mesh.geo").is_file(), "mesh.geo must stay");
    assert!(work.join("mesh.msh").is_file(), "mesh.msh must stay");
    assert!(work.join("gmsh.log").is_file(), "gmsh.log must stay");
}

#[test]
#[cfg_attr(
    not(feature = "test-gmsh"),
    ignore = "requires gmsh: enable feature test-gmsh"
)]
fn meshes_an_stl_cube() {
    // Called for its panic side effect: fails with a readable message when
    // gmsh is missing (the meshing itself is driven through ctx.tools).
    let _gmsh = require_tool(Tool::Gmsh);
    let temp = temp_dir();

    // mm box, scaled to metres by [geometry] stl_scale (decision D12).
    write_mm_box_stl(&temp.path().join("box_mm.stl"));
    let loaded = load_case(
        temp.path(),
        "file = \"box_mm.stl\"\nstl_scale = 0.001\n\n[mesh]\nsize = 0.005\n",
    );
    let work = temp.path().join("mesh");
    let mesh =
        generate_mesh(&loaded, &work, &ctx(ToolPaths::detect())).expect("the STL box meshes");

    assert_valid_box_mesh(&mesh, 0.1 * 0.02 * 0.02); // 4e-5 m³
}
