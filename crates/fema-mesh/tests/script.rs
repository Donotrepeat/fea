//! Tests for `mesh_script` — task M1-24.
//!
//! Generated text (`.geo`) → insta snapshots with inline literals, matching
//! the conventions used by `fema-geometry`'s script tests (M1-21). The cases
//! are parsed from TOML with `Case::from_toml_str` so the tests exercise the
//! real case schema ([mesh] / [[mesh.refine]] / [groups]).
//!
//! Error tests assert on the full `Spec` messages (they must name the
//! case-file path like `mesh.refine[0].group` and give a hint).

use fema_core::case::Case;
use fema_geometry::{GeometryKind, import_snippet};
use fema_mesh::error::MeshGenError;
use fema_mesh::mesh_script;

/// A STEP import snippet for an absolute geometry path, as the pipeline
/// would hand it to `mesh_script`.
fn step_snippet() -> String {
    import_snippet(
        GeometryKind::Step,
        std::path::Path::new("/abs/case/bracket.step"),
        40.0,
    )
}

/// The structural example: a fillet group (face 9) refined locally.
fn structural_case() -> Case {
    Case::from_toml_str(
        r#"
        [case]
        name = "bracket"
        analysis = "structural.static"

        [geometry]
        file = "bracket.step"

        [groups.fillet]
        faces = [9]

        [mesh]
        size = 0.004

        [[mesh.refine]]
        group = "fillet"
        size = 0.001
        "#,
    )
    .expect("valid structural example case")
}

#[test]
fn structural_example_with_fillet_refine_snapshot() {
    let script = mesh_script(&structural_case(), &step_snippet(), 8)
        .expect("refine group 'fillet' has face 9");

    // Default min size = min(size, refine sizes)/10 = 0.001/10;
    // default transition = 3 * size = 0.012.
    insta::assert_snapshot!(script, @r###"
    SetFactory("OpenCASCADE");
    Geometry.OCCTargetUnit = "M";
    Merge "/abs/case/bracket.step";
    v() = Volume{:};
    If (#v() > 1)
      BooleanFragments{ Volume{:}; Delete; }{}
    EndIf
    Mesh.ElementOrder = 2;
    Mesh.SecondOrderLinear = 0;
    Mesh.HighOrderOptimize = 2;
    Mesh.Optimize = 1;
    Mesh.Algorithm3D = 1;
    Mesh.MeshSizeMax = 0.004;
    Mesh.MeshSizeMin = 0.0001;
    Mesh.MshFileVersion = 4.1;
    Mesh.Binary = 0;
    General.NumThreads = 8;
    Field[1] = Distance;
    Field[1].SurfacesList = {9};
    Field[1].Sampling = 30;
    Field[2] = Threshold;
    Field[2].InField = 1;
    Field[2].SizeMin = 0.001;
    Field[2].SizeMax = 0.004;
    Field[2].DistMin = 0;
    Field[2].DistMax = 0.012;
    Field[100] = Min;
    Field[100].FieldsList = {2};
    Background Field = 100;
    Mesh.MeshSizeExtendFromBoundary = 0;
    Mesh.MeshSizeFromPoints = 0;
    "###);
}

#[test]
fn without_refine_and_with_curvature_snapshot() {
    let case = Case::from_toml_str(
        r#"
        [case]
        name = "bracket"
        analysis = "structural.static"

        [geometry]
        file = "bracket.step"

        [mesh]
        size = 0.005
        min_size = 0.0008
        curvature = 12
        "#,
    )
    .expect("valid case");
    let script = mesh_script(&case, &step_snippet(), 4).expect("no refine groups to resolve");

    // No refine fields; explicit min_size and curvature are used.
    insta::assert_snapshot!(script, @r###"
    SetFactory("OpenCASCADE");
    Geometry.OCCTargetUnit = "M";
    Merge "/abs/case/bracket.step";
    v() = Volume{:};
    If (#v() > 1)
      BooleanFragments{ Volume{:}; Delete; }{}
    EndIf
    Mesh.ElementOrder = 2;
    Mesh.SecondOrderLinear = 0;
    Mesh.HighOrderOptimize = 2;
    Mesh.Optimize = 1;
    Mesh.Algorithm3D = 1;
    Mesh.MeshSizeMax = 0.005;
    Mesh.MeshSizeMin = 0.0008;
    Mesh.MeshSizeFromCurvature = 12;
    Mesh.MshFileVersion = 4.1;
    Mesh.Binary = 0;
    General.NumThreads = 4;
    "###);
}

#[test]
fn optimize_false_sets_high_order_optimize_zero_snapshot() {
    let case = Case::from_toml_str(
        r#"
        [case]
        name = "bracket"
        analysis = "structural.static"

        [geometry]
        file = "bracket.step"

        [mesh]
        size = 0.004
        optimize = false
        "#,
    )
    .expect("valid case");
    let script = mesh_script(&case, &step_snippet(), 8).expect("no refine groups to resolve");

    // HighOrderOptimize = 0; no curvature line (None) and
    // default min size = size/10.
    insta::assert_snapshot!(script, @r###"
    SetFactory("OpenCASCADE");
    Geometry.OCCTargetUnit = "M";
    Merge "/abs/case/bracket.step";
    v() = Volume{:};
    If (#v() > 1)
      BooleanFragments{ Volume{:}; Delete; }{}
    EndIf
    Mesh.ElementOrder = 2;
    Mesh.SecondOrderLinear = 0;
    Mesh.HighOrderOptimize = 0;
    Mesh.Optimize = 1;
    Mesh.Algorithm3D = 1;
    Mesh.MeshSizeMax = 0.004;
    Mesh.MeshSizeMin = 0.0004;
    Mesh.MshFileVersion = 4.1;
    Mesh.Binary = 0;
    General.NumThreads = 8;
    "###);
}

#[test]
fn explicit_transition_and_sorted_multi_tag_group_snapshot() {
    let case = Case::from_toml_str(
        r#"
        [case]
        name = "bracket"
        analysis = "structural.static"

        [geometry]
        file = "bracket.step"

        [groups.fillet]
        faces = [9]
        [groups.boss]
        faces = [3, 2]

        [mesh]
        size = 0.004
        min_size = 0.0005

        [[mesh.refine]]
        group = "fillet"
        size = 0.001

        [[mesh.refine]]
        group = "boss"
        size = 0.0015
        transition = 0.02
        "#,
    )
    .expect("valid case");
    let script = mesh_script(&case, &step_snippet(), 8).expect("both refine groups define faces");

    // Fields 1/2 (fillet, default transition 0.012) and 3/4 (boss, faces
    // sorted {2, 3}, explicit transition 0.02); FieldsList = {2, 4}.
    // Explicit min_size 0.0005 wins over the smallest refine size.
    insta::assert_snapshot!(script, @r###"
    SetFactory("OpenCASCADE");
    Geometry.OCCTargetUnit = "M";
    Merge "/abs/case/bracket.step";
    v() = Volume{:};
    If (#v() > 1)
      BooleanFragments{ Volume{:}; Delete; }{}
    EndIf
    Mesh.ElementOrder = 2;
    Mesh.SecondOrderLinear = 0;
    Mesh.HighOrderOptimize = 2;
    Mesh.Optimize = 1;
    Mesh.Algorithm3D = 1;
    Mesh.MeshSizeMax = 0.004;
    Mesh.MeshSizeMin = 0.0005;
    Mesh.MshFileVersion = 4.1;
    Mesh.Binary = 0;
    General.NumThreads = 8;
    Field[1] = Distance;
    Field[1].SurfacesList = {9};
    Field[1].Sampling = 30;
    Field[2] = Threshold;
    Field[2].InField = 1;
    Field[2].SizeMin = 0.001;
    Field[2].SizeMax = 0.004;
    Field[2].DistMin = 0;
    Field[2].DistMax = 0.012;
    Field[3] = Distance;
    Field[3].SurfacesList = {2, 3};
    Field[3].Sampling = 30;
    Field[4] = Threshold;
    Field[4].InField = 3;
    Field[4].SizeMin = 0.0015;
    Field[4].SizeMax = 0.004;
    Field[4].DistMin = 0;
    Field[4].DistMax = 0.02;
    Field[100] = Min;
    Field[100].FieldsList = {2, 4};
    Background Field = 100;
    Mesh.MeshSizeExtendFromBoundary = 0;
    Mesh.MeshSizeFromPoints = 0;
    "###);
}

#[test]
fn unknown_refine_group_names_the_case_path() {
    let case = Case::from_toml_str(
        r#"
        [case]
        name = "bracket"
        analysis = "structural.static"

        [geometry]
        file = "bracket.step"

        [groups.fillets]
        faces = [9]

        [mesh]
        size = 0.004

        [[mesh.refine]]
        group = "fillet"
        size = 0.001
        "#,
    )
    .expect("schema-valid case (semantic refine error is caught here)");
    let error = mesh_script(&case, &step_snippet(), 8).expect_err("unknown refine group");

    assert!(
        matches!(error, MeshGenError::Spec(_)),
        "expected Spec, got {error:?}"
    );
    assert_eq!(
        error.to_string(),
        "mesh.refine[0].group: unknown group 'fillet' (did you mean 'fillets'?) — \
         defined groups: fillets"
    );
}

#[test]
fn unknown_refine_group_without_any_groups_lists_that() {
    let case = Case::from_toml_str(
        r#"
        [case]
        name = "bracket"
        analysis = "structural.static"

        [geometry]
        file = "bracket.step"

        [mesh]
        size = 0.004

        [[mesh.refine]]
        group = "fillet"
        size = 0.001
        "#,
    )
    .expect("schema-valid case");
    let error = mesh_script(&case, &step_snippet(), 8).expect_err("no groups defined at all");

    assert_eq!(
        error.to_string(),
        "mesh.refine[0].group: unknown group 'fillet' — no groups are defined"
    );
}

#[test]
fn refine_group_without_faces_names_the_case_path() {
    let case = Case::from_toml_str(
        r#"
        [case]
        name = "bracket"
        analysis = "structural.static"

        [geometry]
        file = "bracket.step"

        [groups.boss]
        volumes = [1]

        [mesh]
        size = 0.004

        [[mesh.refine]]
        group = "boss"
        size = 0.001
        "#,
    )
    .expect("schema-valid case");
    let error = mesh_script(&case, &step_snippet(), 8).expect_err("group has no faces");

    assert_eq!(
        error.to_string(),
        "mesh.refine[0].group: group 'boss' defines no faces — only face groups can be \
         refined (add faces = [<surface tag>] to [groups.boss])"
    );
}

#[test]
fn missing_mesh_table_is_a_spec_error() {
    let case = Case::from_toml_str(
        r#"
        [case]
        name = "bracket"
        analysis = "structural.static"

        [geometry]
        file = "bracket.step"
        "#,
    )
    .expect("valid case");
    let error = mesh_script(&case, &step_snippet(), 8).expect_err("no [mesh] table");

    assert_eq!(
        error.to_string(),
        "the case has no [mesh] table — add [mesh] with size = <max element size in m>"
    );
}
