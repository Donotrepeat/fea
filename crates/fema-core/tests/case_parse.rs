//! Case-file parse tests — task M0-06 acceptance criteria (contracts §5).
//!
//! All three documented example cases must parse exactly as written; plus
//! spot checks of values, defaults and error messages.

use std::path::{Path, PathBuf};

use fema_core::case::LoadedCase;
use fema_core::case::{
    AnalysisKind, BcSpec, Case, CfdSpec, Coupling, FlowType, LoadSpec, ModalSpec, OutputSpec,
    Physics, TimeScheme,
};

const FIXTURES: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/fixtures");

fn load(name: &str) -> Case {
    let text = std::fs::read_to_string(Path::new(FIXTURES).join(name)).unwrap();
    Case::from_toml_str(&text).unwrap()
}

// --- fixtures ---

#[test]
fn structural_fixture_parses() {
    let case = load("structural.toml");

    assert_eq!(case.case.name, "bracket_static");
    assert_eq!(case.case.analysis, AnalysisKind::StructuralStatic);
    assert_eq!(case.case.analysis.physics(), Physics::Structural);
    assert!(!case.case.analysis.is_transient());
    assert_eq!(case.geometry.file, PathBuf::from("bracket.step"));

    let mesh = case.mesh.as_ref().unwrap();
    assert_eq!(mesh.size, 0.002);
    assert_eq!(mesh.order, 2);
    assert_eq!(mesh.refine.len(), 1);
    assert_eq!(mesh.refine[0].group, "fillet");
    assert_eq!(mesh.refine[0].size, 0.0005);

    assert_eq!(case.groups.len(), 5);
    assert_eq!(case.groups["mount_holes"].faces, vec![12, 13]);
    assert_eq!(case.groups["body"].volumes, vec![1]);

    assert_eq!(case.materials.len(), 1);
    assert_eq!(case.materials[0].name, "Al6061-T6");
    assert_eq!(case.materials[0].groups, vec!["body"]);
    assert_eq!(case.materials[0].properties.model, None);

    assert_eq!(case.bcs.len(), 1);
    assert!(matches!(&case.bcs[0], BcSpec::Fixed { group } if group == "mount_holes"));

    assert_eq!(case.loads.len(), 3);
    assert!(matches!(&case.loads[0], LoadSpec::Force { group, vector }
            if group == "top_face" && *vector == [0.0, 0.0, -500.0]));
    assert!(
        matches!(&case.loads[1], LoadSpec::Remote { group, point, force, moment, coupling }
            if group == "bolt_face"
                && *point == [0.05, 0.0, 0.02]
                && *force == [100.0, 0.0, 0.0]
                && *moment == [0.0, 5.0, 0.0]
                && *coupling == Coupling::Distributing)
    );
    assert!(matches!(&case.loads[2], LoadSpec::Gravity { vector }
        if *vector == [0.0, 0.0, -9.81]));

    assert!(case.output.vtk);
    assert_eq!(case.output.report.len(), 2);
    assert!(case.modal.is_none());
    assert!(case.time.is_none());
    assert!(case.cfd.is_none());
}

#[test]
fn thermal_fixture_parses() {
    let case = load("thermal.toml");

    assert_eq!(case.case.name, "heatsink_transient");
    assert_eq!(case.case.analysis, AnalysisKind::ThermalTransient);
    assert!(case.case.analysis.is_transient());
    assert_eq!(case.mesh.as_ref().unwrap().size, 0.001);

    assert_eq!(case.bcs.len(), 2);
    assert!(
        matches!(&case.bcs[0], BcSpec::Convection { group, h, ambient }
            if group == "fins" && *h == 15.0 && *ambient == 293.15)
    );
    assert!(
        matches!(&case.bcs[1], BcSpec::Radiation { group, emissivity, ambient }
            if group == "fins_rad" && *emissivity == Some(0.85) && *ambient == 293.15)
    );

    assert!(
        matches!(&case.loads[0], LoadSpec::SurfaceHeat { group, power }
            if group == "chip_contact" && *power == 10.0)
    );

    let time = case.time.as_ref().unwrap();
    assert_eq!(time.initial_temperature, Some(293.15));
    assert_eq!(time.end, 600.0);
    assert_eq!(time.step, 1.0);
    assert_eq!(time.scheme, TimeScheme::BackwardEuler);

    assert_eq!(case.probes.len(), 1);
    assert_eq!(case.probes[0].name, "fin_tip");
    assert_eq!(case.probes[0].point, [0.0, 0.0, 0.04]);
}

#[test]
fn cfd_fixture_parses() {
    let case = load("cfd.toml");

    assert_eq!(case.case.name, "enclosure_drag");
    assert_eq!(case.case.analysis, AnalysisKind::CfdIncompressibleSteady);
    assert_eq!(case.case.analysis.physics(), Physics::Cfd);
    assert!(case.mesh.is_none());

    let cfd = case.cfd.as_ref().unwrap();
    assert_eq!(cfd.flow, FlowType::External);
    assert_eq!(cfd.domain.as_ref().unwrap().downstream, 3.0);
    assert_eq!(cfd.mesh.surface_level, [3, 4]);
    assert_eq!(cfd.mesh.layers, 5);
    assert_eq!(cfd.mesh.expansion_ratio, 1.2);

    assert_eq!(case.bcs.len(), 2);
    assert!(
        matches!(&case.bcs[0], BcSpec::VelocityInlet { group, velocity, .. }
            if group.is_none() && *velocity == [10.0, 0.0, 0.0])
    );
    assert!(
        matches!(&case.bcs[1], BcSpec::PressureOutlet { group, pressure }
            if group.is_none() && *pressure == 0.0)
    );

    assert_eq!(case.solver.iterations, Some(1000));
    assert_eq!(case.solver.processes, Some(8));
}

// --- defaults ---

#[test]
fn output_defaults() {
    let out = OutputSpec::default();
    assert!(out.vtk);
    assert_eq!(out.min_safety_factor, 1.0);
    assert!(out.report.is_empty());
    assert!(out.images);
}

#[test]
fn mesh_order_defaults_to_2() {
    let case = Case::from_toml_str(
        "[case]\nname = \"t\"\nanalysis = \"structural.static\"\n\
         [geometry]\nfile = \"b.step\"\n[mesh]\nsize = 0.01\n",
    )
    .unwrap();
    assert_eq!(case.mesh.as_ref().unwrap().order, 2);
    assert!(case.mesh.as_ref().unwrap().optimize);
}

#[test]
fn modal_modes_default_to_6() {
    let case = Case::from_toml_str(
        "[case]\nname = \"t\"\nanalysis = \"structural.modal\"\n\
         [geometry]\nfile = \"b.step\"\n[modal]\n",
    )
    .unwrap();
    let modal = case.modal.as_ref().unwrap();
    assert_eq!(modal.modes, 6);
    assert_eq!(modal.tolerance, 1.0e-8);
    assert_eq!(
        modal,
        &ModalSpec {
            modes: 6,
            shift_hz: None,
            tolerance: 1.0e-8,
            free_free: false,
        }
    );
}

// --- aliases ---

#[test]
fn partial_alias_parses_to_pinned() {
    let case = Case::from_toml_str(
        "[case]\nname = \"t\"\nanalysis = \"structural.static\"\n\
         [geometry]\nfile = \"b.step\"\n[[bc]]\ntype = \"partial\"\ngroup = \"g\"\ndofs = [\"z\"]\n",
    )
    .unwrap();
    assert!(matches!(
        &case.bcs[0],
        BcSpec::Pinned { group, dofs } if group == "g" && dofs.len() == 1
    ));
    assert_eq!(case.bcs[0].type_name(), "pinned");
}

// --- errors ---

#[test]
fn unknown_bc_key_is_rejected_with_the_key_named() {
    let err = Case::from_toml_str(
        "[case]\nname = \"t\"\nanalysis = \"structural.static\"\n\
         [geometry]\nfile = \"b.step\"\n[[bc]]\ntype = \"fixed\"\ngroup = \"a\"\nfoo = 1\n",
    )
    .unwrap_err();
    let msg = err.to_string();
    assert!(msg.contains("foo"), "message should mention 'foo': {msg}");
}

#[test]
fn unknown_analysis_lists_valid_variants() {
    let err = Case::from_toml_str(
        "[case]\nname = \"t\"\nanalysis = \"structural.statik\"\n\
         [geometry]\nfile = \"b.step\"\n",
    )
    .unwrap_err();
    let msg = err.to_string();
    assert!(
        msg.contains("structural.static") && msg.contains("thermal.transient"),
        "message should list valid variants: {msg}"
    );
}

#[test]
fn misspelled_material_group_key_is_rejected() {
    // `group` instead of `groups` used to be dropped silently: the material
    // then had an empty `groups` list, i.e. the implicit "all" volume group,
    // and was applied to every volume.
    let err = Case::from_toml_str(
        "[case]\nname = \"t\"\nanalysis = \"structural.static\"\n\
         [geometry]\nfile = \"b.step\"\n\
         [[material]]\nname = \"Al6061-T6\"\ngroup = [\"body\"]\n",
    )
    .unwrap_err();
    let msg = err.to_string();
    assert!(
        msg.contains("group"),
        "message should mention the key: {msg}"
    );
    assert!(
        msg.contains("Al6061-T6"),
        "message should name the material: {msg}"
    );
}

#[test]
fn misspelled_material_orientation_key_is_rejected() {
    let err = Case::from_toml_str(
        "[case]\nname = \"t\"\nanalysis = \"structural.static\"\n\
         [geometry]\nfile = \"b.step\"\n\
         [[material]]\nname = \"Al6061-T6\"\n\
         orientaton = { axis1 = [1.0, 0.0, 0.0], axis2 = [0.0, 1.0, 0.0] }\n",
    )
    .unwrap_err();
    let msg = err.to_string();
    assert!(
        msg.contains("orientaton"),
        "message should mention the key: {msg}"
    );
    assert!(
        msg.contains("Al6061-T6"),
        "message should name the material: {msg}"
    );
}

#[test]
fn inline_material_definition_still_parses() {
    // A valid inline definition (model + properties) must keep working.
    let case = Case::from_toml_str(
        "[case]\nname = \"t\"\nanalysis = \"structural.static\"\n\
         [geometry]\nfile = \"b.step\"\n\
         [[material]]\nname = \"Inline\"\nmodel = \"isotropic\"\n\
         youngs_modulus = 210e9\npoisson_ratio = 0.3\ndensity = 7850.0\n",
    )
    .expect("a valid inline material must parse");
    assert_eq!(case.materials.len(), 1);
    assert_eq!(case.materials[0].name, "Inline");
    assert_eq!(case.materials[0].properties.youngs_modulus, Some(210e9));
    assert_eq!(case.materials[0].properties.poisson_ratio, Some(0.3));
}

// --- LoadedCase ---

#[test]
fn loaded_case_resolves_dir_and_paths() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("case.toml");
    let text = std::fs::read_to_string(Path::new(FIXTURES).join("structural.toml")).unwrap();
    std::fs::write(&path, text).unwrap();

    let loaded = LoadedCase::load(&path).unwrap();
    assert_eq!(
        loaded.dir,
        dir.path().canonicalize().unwrap(),
        "dir is the canonicalized parent directory"
    );
    assert_eq!(loaded.path, path);
    assert_eq!(
        loaded.geometry_path(),
        dir.path().canonicalize().unwrap().join("bracket.step")
    );
}

#[test]
fn results_dir_is_dir_slash_name_dot_results() {
    let text = std::fs::read_to_string(Path::new(FIXTURES).join("structural.toml")).unwrap();
    let case = Case::from_toml_str(&text).unwrap();
    let loaded = LoadedCase {
        case,
        path: PathBuf::from("/x/y/case.toml"),
        dir: PathBuf::from("/x/y"),
    };
    assert_eq!(
        loaded.results_dir(),
        PathBuf::from("/x/y/bracket_static.results")
    );
}

#[test]
fn absolute_geometry_path_passes_through() {
    let text = std::fs::read_to_string(Path::new(FIXTURES).join("structural.toml")).unwrap();
    let mut case = Case::from_toml_str(&text).unwrap();
    case.geometry.file = PathBuf::from("/abs/bracket.step");
    let loaded = LoadedCase {
        case,
        path: PathBuf::from("/x/y/case.toml"),
        dir: PathBuf::from("/x/y"),
    };
    assert_eq!(loaded.geometry_path(), PathBuf::from("/abs/bracket.step"));
}

#[test]
fn missing_case_file_is_an_io_error() {
    let err = LoadedCase::load(Path::new("/nonexistent/case.toml")).unwrap_err();
    assert!(err.to_string().contains("io error"), "{err}");
}

// --- CFD spec type-level checks ---

#[test]
fn cfd_spec_parses_dotted_tables() {
    let text = std::fs::read_to_string(Path::new(FIXTURES).join("cfd.toml")).unwrap();
    let case = Case::from_toml_str(&text).unwrap();
    let cfd: &CfdSpec = case.cfd.as_ref().unwrap();
    assert_eq!(cfd.mesh.background_size, 0.05);
    assert_eq!(cfd.mesh.feature_level, None);
    assert!(cfd.reference.is_none());
    assert!(cfd.location_in_mesh.is_none());
}

#[test]
fn solver_method_and_pcg_keys_parse() {
    let text = r#"
[case]
name = "c"
analysis = "structural.static"
[geometry]
file = "part.step"
[mesh]
size = 1.0
[solver]
method = "pcg"
max_memory_mb = 2048
pcg_tolerance = 1e-9
pcg_max_iterations = 250
"#;
    let case = fema_core::case::Case::from_toml_str(text).expect("parse case");
    assert_eq!(case.solver.method, Some(fema_core::case::SolverMethod::Pcg));
    assert_eq!(case.solver.max_memory_mb, Some(2048));
    assert_eq!(case.solver.pcg_tolerance, Some(1e-9));
    assert_eq!(case.solver.pcg_max_iterations, Some(250));
    let written = case.to_toml_string().expect("serialize");
    assert!(written.contains("method = \"pcg\""), "{written}");
    assert!(written.contains("max_memory_mb = 2048"), "{written}");
    let reparsed = fema_core::case::Case::from_toml_str(&written).expect("reparse");
    assert_eq!(reparsed, case);
}
