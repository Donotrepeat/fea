//! Tests for the gmsh import snippets, preview script and runner — task M1-21.
//!
//! * Snapshots of the generated `.geo` scripts (generated text → insta,
//!   conventions "Testing").
//! * Unit checks of `run_gmsh`'s failure handling against a stub program.
//! * `test-gmsh`-gated end-to-end test: a gmsh-generated STEP box produces a
//!   surface MSH with 6 surface entities.

use std::path::Path;
use std::sync::Arc;

use fema_core::case::GeometrySpec;
use fema_core::process::ProcessSpec;
use fema_core::progress::{CancelToken, NullSink, RunContext};
use fema_core::{Tool, ToolPaths};
use fema_geometry::error::GeometryError;
use fema_geometry::gmsh::GmshRun;
use fema_geometry::{
    GeometryKind, import_snippet, prepare_geometry_file, run_gmsh, surface_preview_script,
};
use tempfile::TempDir;

/// A silent run context with fresh cancellation.
fn ctx() -> RunContext {
    RunContext {
        progress: Arc::new(NullSink),
        cancel: CancelToken::new(),
        tools: ToolPaths::default(),
    }
}

#[test]
fn step_import_snippet_snapshot() {
    let snippet = import_snippet(GeometryKind::Step, Path::new("/abs/path/part.step"), 40.0);
    insta::assert_snapshot!(snippet, @r###"
    SetFactory("OpenCASCADE");
    Geometry.OCCTargetUnit = "M";
    Merge "/abs/path/part.step";
    v() = Volume{:};
    If (#v() > 1)
      BooleanFragments{ Volume{:}; Delete; }{}
    EndIf
    "###);
}

#[test]
fn stl_import_snippet_default_angle_snapshot() {
    let snippet = import_snippet(GeometryKind::Stl, Path::new("/work/scaled.stl"), 40.0);
    insta::assert_snapshot!(snippet, @r###"
    Merge "/work/scaled.stl";
    ClassifySurfaces{40 * Pi / 180, 1, 1, Pi};
    CreateGeometry;
    Surface Loop(1) = Surface{:};
    Volume(1) = {1};
    "###);
}

#[test]
fn stl_import_snippet_custom_angle_snapshot() {
    let snippet = import_snippet(GeometryKind::Stl, Path::new("/work/scaled.stl"), 37.5);
    insta::assert_snapshot!(snippet, @r###"
    Merge "/work/scaled.stl";
    ClassifySurfaces{37.5 * Pi / 180, 1, 1, Pi};
    CreateGeometry;
    Surface Loop(1) = Surface{:};
    Volume(1) = {1};
    "###);
}

#[test]
fn msh_import_snippet_snapshot() {
    let snippet = import_snippet(GeometryKind::Msh, Path::new("/case/pre.msh"), 40.0);
    // Single-line snippet, so a single-line inline literal (insta's modern
    // format; a multiline literal here is read as the legacy format).
    insta::assert_snapshot!(snippet, @r#"Merge "/case/pre.msh";"#);
}

#[test]
fn preview_script_computes_diagonal_in_script_snapshot() {
    let snippet = import_snippet(GeometryKind::Step, Path::new("/abs/path/part.step"), 40.0);
    let script = surface_preview_script(&snippet, None);
    insta::assert_snapshot!(script, @r###"
    SetFactory("OpenCASCADE");
    Geometry.OCCTargetUnit = "M";
    Merge "/abs/path/part.step";
    v() = Volume{:};
    If (#v() > 1)
      BooleanFragments{ Volume{:}; Delete; }{}
    EndIf
    Mesh.MeshSizeFromCurvature = 20;
    Mesh.ElementOrder = 1;
    bb() = BoundingBox Volume{:};
    diag = Sqrt((bb(3)-bb(0))^2+(bb(4)-bb(1))^2+(bb(5)-bb(2))^2);
    Mesh.MeshSizeMax = diag/40;
    "###);
}

#[test]
fn preview_script_uses_rust_computed_fallback_snapshot() {
    let snippet = import_snippet(GeometryKind::Stl, Path::new("/work/scaled.stl"), 40.0);
    // STL bbox diagonal of the M1-22 report, written in directly.
    let script = surface_preview_script(&snippet, Some(173.205_080_756_9));
    insta::assert_snapshot!(script, @r###"
    Merge "/work/scaled.stl";
    ClassifySurfaces{40 * Pi / 180, 1, 1, Pi};
    CreateGeometry;
    Surface Loop(1) = Surface{:};
    Volume(1) = {1};
    Mesh.MeshSizeFromCurvature = 20;
    Mesh.ElementOrder = 1;
    Mesh.MeshSizeMax = 4.3301270189225;
    "###);
}

// ------------------------------------------------- run_gmsh failure logic ---

/// Writes a `program.sh` that behaves like a (failing) gmsh: prints the given
/// sample output to stdout and exits with `status`, without touching the
/// `-o` file.
fn stub_gmsh(script: &Path, stdout: &str, status: u32) -> std::path::PathBuf {
    let path = script.to_path_buf();
    let text = format!("#!/bin/sh\ncat <<'EOF'\n{stdout}EOF\nexit {status}\n");
    std::fs::write(&path, text).unwrap_or_else(|e| panic!("write stub: {e}"));
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        let mut perm = std::fs::metadata(&path)
            .unwrap_or_else(|e| panic!("stub metadata: {e}"))
            .permissions();
        perm.set_mode(0o755);
        std::fs::set_permissions(&path, perm).unwrap_or_else(|e| panic!("stub chmod: {e}"));
    }
    path
}

/// Runs `run_gmsh` against a stub executable configured as gmsh.
fn run_with_stub(temp: &TempDir, stdout: &str, status: u32) -> Result<GmshRun, GeometryError> {
    let script = temp.path().join("preview.geo");
    std::fs::write(&script, "Merge \"x\";\n").unwrap_or_else(|e| panic!("write script: {e}"));
    let out = temp.path().join("out.msh");
    let log = temp.path().join("gmsh.log");

    let tools = ToolPaths {
        gmsh: Some(stub_gmsh(&temp.path().join("gmsh-stub.sh"), stdout, status)),
        ..ToolPaths::default()
    };
    let ctx = RunContext {
        progress: Arc::new(NullSink),
        cancel: CancelToken::new(),
        tools,
    };
    run_gmsh(&script, &[], &out, &log, &ctx)
}

#[test]
fn error_line_fails_even_with_exit_zero() {
    let temp = TempDir::new().unwrap_or_else(|e| panic!("tempdir: {e}"));
    let stdout = "\
Info    : Reading '/x/part.step'...
Error   : Could not open file '/x/part.step'
Info    : Done reading '/x/part.step'
Warning : something trivial
";
    let err = run_with_stub(&temp, stdout, 0).expect_err("Error line must fail the run");
    match err {
        GeometryError::Gmsh { message, log_tail } => {
            assert!(message.contains("Could not open file"), "{message}");
            assert!(
                !message.contains("something trivial"),
                "warnings stay warnings: {message}"
            );
            assert!(
                log_tail.contains("Done reading"),
                "tail has the last lines: {log_tail}"
            );
        }
        other => panic!("unexpected error: {other}"),
    }
}

#[test]
fn warning_lines_are_collected_not_errors() {
    let temp = TempDir::new().unwrap_or_else(|e| panic!("tempdir: {e}"));
    let stdout = "Info    : meshing\nWarning : poor quality\n";
    let out = temp.path().join("out.msh");
    std::fs::write(&out, "$MeshFormat\n4.1\n$EndMeshFormat\n")
        .unwrap_or_else(|e| panic!("fake output: {e}"));
    let run = run_with_stub(&temp, stdout, 0).expect("warnings must not fail");
    assert_eq!(
        run.warnings,
        vec!["Warning : poor quality".to_owned()],
        "warnings are collected verbatim (prefix trimmed)"
    );
    assert_eq!(
        run.log_path,
        temp.path().join("gmsh.log"),
        "the log path is echoed back"
    );
}

#[test]
fn missing_output_file_is_an_error() {
    let temp = TempDir::new().unwrap_or_else(|e| panic!("tempdir: {e}"));
    let err =
        run_with_stub(&temp, "Info    : all good\n", 0).expect_err("missing output file must fail");
    match err {
        GeometryError::Gmsh { message, .. } => {
            assert!(message.contains("did not write"), "{message}");
        }
        other => panic!("unexpected error: {other}"),
    }
}

#[test]
fn nonzero_exit_is_a_process_error() {
    let temp = TempDir::new().unwrap_or_else(|e| panic!("tempdir: {e}"));
    let err =
        run_with_stub(&temp, "Error   : nothing meshed\n", 2).expect_err("non-zero exit must fail");
    assert!(
        matches!(err, GeometryError::Process(_)),
        "exit-code failures surface as Process: {err}"
    );
}

#[test]
fn no_volume_report_becomes_friendly_error() {
    let temp = TempDir::new().unwrap_or_else(|e| panic!("tempdir: {e}"));
    let out = temp.path().join("out.msh");
    std::fs::write(&out, "$MeshFormat\n4.1\n$EndMeshFormat\n")
        .unwrap_or_else(|e| panic!("fake output: {e}"));
    let err = run_with_stub(&temp, "Info    : no volume in geometry\n", 0)
        .expect_err("no-volume must fail");
    match err {
        GeometryError::Gmsh { message, .. } => {
            assert!(
                message.contains("the geometry contains no closed volume"),
                "{message}"
            );
            assert!(message.contains("STL must be watertight"), "{message}");
            assert!(message.contains("STEP must contain a solid"), "{message}");
        }
        other => panic!("unexpected error: {other}"),
    }
}

// --------------------------------------------- prepare_geometry_file logic ---

#[test]
fn unsupported_format_is_rejected() {
    let temp = TempDir::new().unwrap_or_else(|e| panic!("tempdir: {e}"));
    let file = temp.path().join("part.brep");
    std::fs::write(&file, b"").unwrap_or_else(|e| panic!("write: {e}"));
    let spec = GeometrySpec {
        file: file.clone(),
        stl_scale: None,
        stl_feature_angle: None,
    };
    let err =
        prepare_geometry_file(&spec, temp.path(), temp.path()).expect_err("brep must be rejected");
    assert!(
        matches!(err, GeometryError::UnsupportedFormat(ref ext) if ext == "brep"),
        "{err}"
    );
}

#[test]
fn missing_step_file_reports_the_path() {
    let spec = GeometrySpec {
        file: std::path::PathBuf::from("no-such-thing.step"),
        stl_scale: None,
        stl_feature_angle: None,
    };
    let temp = TempDir::new().unwrap_or_else(|e| panic!("tempdir: {e}"));
    let err =
        prepare_geometry_file(&spec, temp.path(), temp.path()).expect_err("missing file must fail");
    assert!(
        matches!(err, GeometryError::FileNotFound(ref p) if p.ends_with("no-such-thing.step")),
        "{err}"
    );
}

#[test]
fn msh_files_pass_through_without_work_dir() {
    let temp = TempDir::new().unwrap_or_else(|e| panic!("tempdir: {e}"));
    let file = temp.path().join("pre.msh");
    std::fs::write(&file, b"$MeshFormat\n4.1 0 8\n$EndMeshFormat\n")
        .unwrap_or_else(|e| panic!("write: {e}"));
    let spec = GeometrySpec {
        file: file.clone(),
        stl_scale: None,
        stl_feature_angle: None,
    };
    let work = temp.path().join("nonexistent-work-dir");
    let (kind, path) = prepare_geometry_file(&spec, temp.path(), &work)
        .unwrap_or_else(|e| panic!("msh must pass through: {e}"));
    assert_eq!(kind, GeometryKind::Msh);
    // No `scaled.stl` machinery, no directory creation for pass-through kinds.
    assert!(!work.exists(), "work dir must not be created for MSH input");
    assert_eq!(
        std::fs::canonicalize(&file).unwrap_or_else(|e| panic!("canonicalize: {e}")),
        path,
        "the snippet must embed the absolute path"
    );
}

// --------------------------------------------- test-gmsh end-to-end test ---

/// Generates a STEP box with the M1-35 generator script and runs the surface
/// preview pipeline on it: 6 surface entities must come out.
#[test]
#[cfg_attr(
    not(feature = "test-gmsh"),
    ignore = "requires gmsh: enable feature test-gmsh"
)]
fn step_box_yields_six_surface_entities() {
    let gmsh = fema_testkit::require_tool(Tool::Gmsh);

    let temp = TempDir::new().unwrap_or_else(|e| panic!("tempdir: {e}"));
    let gen_geo = temp.path().join("box.geo");
    std::fs::write(
        &gen_geo,
        "SetFactory(\"OpenCASCADE\");\nBox(1) = {0,0,0, 0.1,0.02,0.02};\nSave \"box.step\";\n",
    )
    .unwrap_or_else(|e| panic!("write box.geo: {e}"));
    let spec = ProcessSpec {
        program: gmsh.clone(),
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
    let ctx = ctx();
    fema_core::process::run_streaming(&spec, &ctx, &mut |_, _| {})
        .unwrap_or_else(|e| panic!("gmsh box.step generation failed: {e}"));
    let box_step = temp.path().join("box.step");
    assert!(
        box_step.is_file(),
        "gmsh must have written box.step in {:?}",
        temp.path()
    );

    // Import snippet + preview script + run — the pipeline under test.
    let snippet = import_snippet(GeometryKind::Step, &box_step, 40.0);
    let script = surface_preview_script(&snippet, None);
    let preview_geo = temp.path().join("preview.geo");
    std::fs::write(&preview_geo, &script).unwrap_or_else(|e| panic!("write preview.geo: {e}"));
    let out = temp.path().join("preview.msh");
    let log = temp.path().join("gmsh.log");
    let run = run_gmsh(&preview_geo, &[], &out, &log, &ctx)
        .unwrap_or_else(|e| panic!("surface preview run failed: {e}"));
    assert!(log.is_file(), "the log file must exist");
    let _ = run.warnings;

    let msh =
        fema_geometry::read_msh(&out).unwrap_or_else(|e| panic!("preview.msh must parse: {e}"));
    let surface_tags: std::collections::BTreeSet<i32> = msh
        .blocks
        .iter()
        .filter(|b| b.entity_dim == 2)
        .map(|b| b.entity_tag)
        .collect();
    assert_eq!(
        surface_tags.len(),
        6,
        "a box STEP must give 6 surface entities, got {surface_tags:?}"
    );
}

/// Same pipeline for the STL path: `prepare_geometry_file` pre-scales a
/// millimetre STL (`stl_scale = 0.001`) and the runner meshes it.
#[test]
#[cfg_attr(
    not(feature = "test-gmsh"),
    ignore = "requires gmsh: enable feature test-gmsh"
)]
fn scaled_stl_box_yields_six_surface_entities() {
    let gmsh = fema_testkit::require_tool(Tool::Gmsh);

    let temp = TempDir::new().unwrap_or_else(|e| panic!("tempdir: {e}"));
    // mm box: 100 × 20 × 20 (→ 0.1 m after stl_scale = 0.001).
    let gen_geo = temp.path().join("box_mm.geo");
    std::fs::write(
        &gen_geo,
        "SetFactory(\"OpenCASCADE\");\nBox(1) = {0,0,0, 100,20,20};\nMesh.MeshSizeMax = 5;\nMesh 2;\nSave \"box_mm.stl\";\n",
    )
    .unwrap_or_else(|e| panic!("write box_mm.geo: {e}"));
    let spec = ProcessSpec {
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
    let ctx = ctx();
    fema_core::process::run_streaming(&spec, &ctx, &mut |_, _| {})
        .unwrap_or_else(|e| panic!("gmsh box_mm.stl generation failed: {e}"));

    let case_dir = temp.path();
    let spec = GeometrySpec {
        file: std::path::PathBuf::from("box_mm.stl"),
        stl_scale: Some(0.001),
        stl_feature_angle: None,
    };
    let work = temp.path().join("work");
    let (kind, scaled) = prepare_geometry_file(&spec, case_dir, &work)
        .unwrap_or_else(|e| panic!("prepare stl: {e}"));
    assert_eq!(kind, GeometryKind::Stl);
    assert!(scaled.is_file(), "scaled.stl must exist: {scaled:?}");

    // The STL bbox diagonal (in metres) drives the preview size directly.
    let m =
        fema_geometry::stl::read_stl(&scaled).unwrap_or_else(|e| panic!("read scaled.stl: {e}"));
    let bbox = fema_core::math::Aabb::from_points(m.0.iter());
    let diag = bbox.diagonal();
    // √(0.1² + 0.02² + 0.02²) ≈ 0.103923 m; the STL stores f32, hence the
    // 1e-5 tolerance (approx: why — f32 round-trip of the mm coordinates).
    approx::assert_relative_eq!(diag, 0.103_923_05, epsilon = 1e-5);

    let snippet = import_snippet(kind, &scaled, 40.0);
    let script = surface_preview_script(&snippet, Some(diag));
    let preview_geo = temp.path().join("preview.geo");
    std::fs::write(&preview_geo, &script).unwrap_or_else(|e| panic!("write preview.geo: {e}"));
    let out = temp.path().join("preview.msh");
    let log = temp.path().join("gmsh.log");
    run_gmsh(&preview_geo, &[], &out, &log, &ctx)
        .unwrap_or_else(|e| panic!("surface preview run failed: {e}"));

    let msh =
        fema_geometry::read_msh(&out).unwrap_or_else(|e| panic!("preview.msh must parse: {e}"));
    let surface_tags: std::collections::BTreeSet<i32> = msh
        .blocks
        .iter()
        .filter(|b| b.entity_dim == 2)
        .map(|b| b.entity_tag)
        .collect();
    assert_eq!(
        surface_tags.len(),
        6,
        "the classified box STL must give 6 surface entities, got {surface_tags:?}"
    );
}
