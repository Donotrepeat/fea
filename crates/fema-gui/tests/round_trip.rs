//! Case round-trip regression battery — task M4-24.
//!
//! Goal (spec §2): anything set up in the GUI can be re-run from the CLI.
//! For every fixture the **GUI save path** (M4-01: `app::save_case_to` →
//! `Case::save` → `to_toml_string`) and the **CLI parse path** (M0-06:
//! `LoadedCase::load`) must agree: re-parsing the GUI-written file yields a
//! `Case` equal to the original (serde `PartialEq` on every table).
//!
//! Fixtures: one per analysis kind (structural static, structural modal,
//! thermal steady, thermal transient, CFD incompressible, CFD compressible)
//! built through the panels'/testkit's pure case builders, plus a
//! hand-written weird-but-legal TOML (comments, reordered tables,
//! E-notation floats).

use std::collections::BTreeMap;
use std::path::PathBuf;

use fema_core::case::{
    AnalysisKind, BcSpec, Case, CfdMeshSpec, CfdSpec, DomainSpec, FlowType, LoadSpec, LoadedCase,
    TimeSpec,
};
use fema_core::groups::GroupDef;
use fema_testkit::cases::{
    assert_valid, conductor_material, face_group, modal_case, structural_case, thermal_steady_case,
    thermal_transient_case, volume_group,
};
use tempfile::TempDir;

use fema_gui::app::save_case_to;
use fema_gui::state::AppState;

/// The weird-but-legal fixture shipped as a real file (the CLI and GUI
/// consume the exact same bytes).
const WEIRD_BUT_LEGAL: &str = include_str!("fixtures/weird_but_legal.toml");

/// Groups matching the testkit box mesh conventions: clamp face, tip face,
/// body volume.
fn clamped_tip_groups() -> BTreeMap<String, GroupDef> {
    BTreeMap::from([
        ("clamp".to_owned(), face_group(&[1])),
        ("tip".to_owned(), face_group(&[2])),
        ("body".to_owned(), volume_group(&[1])),
    ])
}

/// Saves `case` through the GUI save path into a temp dir and re-loads it
/// through the CLI parse path, asserting both agree.
fn save_and_reload(name: &str, case: &Case) -> (TempDir, PathBuf) {
    let dir = TempDir::new().expect("tempdir");
    let path = dir.path().join(format!("{name}.toml"));

    let mut state = AppState::for_tests(); // hermetic: no ~/.config/fema reads
    state.case = case.clone();
    state.dirty = true;
    save_case_to(&mut state, &path).expect("the GUI save path must succeed");
    assert!(!state.dirty, "saving clears the dirty flag");
    assert_eq!(state.case_path.as_deref(), Some(path.as_path()));

    // The CLI parse path must produce the identical case.
    let loaded = LoadedCase::load(&path).expect("the CLI parse path must succeed");
    assert_eq!(&loaded.case, case, "GUI save == CLI parse for {name}");
    (dir, path)
}

#[test]
fn structural_static_round_trips() {
    let case = structural_case(
        "battery_static",
        clamped_tip_groups(),
        vec![fema_testkit::cases::steel(Vec::new())],
        vec![BcSpec::Fixed {
            group: "clamp".to_owned(),
        }],
        vec![
            LoadSpec::Force {
                group: "tip".to_owned(),
                vector: [0.0, 0.0, -1000.0],
            },
            LoadSpec::Gravity {
                vector: [0.0, 0.0, -9.81],
            },
        ],
    );
    assert_valid(&case);
    let (_dir, _path) = save_and_reload("battery_static", &case);
}

#[test]
fn structural_modal_round_trips() {
    let case = modal_case(
        "battery_modal",
        clamped_tip_groups(),
        vec![fema_testkit::cases::steel(Vec::new())],
        vec![BcSpec::Fixed {
            group: "clamp".to_owned(),
        }],
    );
    assert_valid(&case);
    assert!(case.loads.is_empty(), "modal analyses need no loads");
    let (_dir, _path) = save_and_reload("battery_modal", &case);
}

#[test]
fn thermal_steady_round_trips() {
    let groups = BTreeMap::from([
        ("hot".to_owned(), face_group(&[1])),
        ("cold".to_owned(), face_group(&[2])),
        ("body".to_owned(), volume_group(&[1])),
    ]);
    let case = thermal_steady_case(
        "battery_thermal_steady",
        groups,
        vec![conductor_material("alu", Vec::new(), 167.0, 896.0, 2700.0)],
        vec![
            BcSpec::Temperature {
                group: "hot".to_owned(),
                value: 373.15,
            },
            BcSpec::Convection {
                group: "cold".to_owned(),
                h: 25.0,
                ambient: 293.15,
            },
        ],
        vec![LoadSpec::VolumeHeat {
            group: "body".to_owned(),
            power_density: 1.0e6,
        }],
    );
    assert_valid(&case);
    let (_dir, _path) = save_and_reload("battery_thermal_steady", &case);
}

#[test]
fn thermal_transient_round_trips() {
    let groups = BTreeMap::from([
        ("cold".to_owned(), face_group(&[2])),
        ("body".to_owned(), volume_group(&[1])),
    ]);
    let case = thermal_transient_case(
        "battery_thermal_transient",
        TimeSpec {
            initial_temperature: Some(500.0),
            end: 60.0,
            step: 0.5,
            scheme: fema_core::case::TimeScheme::CrankNicolson,
            output_times: vec![1.0, 10.0, 60.0],
            output_every: None,
            write_interval: None,
            max_courant: None,
        },
        groups,
        vec![conductor_material("steel", Vec::new(), 45.0, 460.0, 7850.0)],
        vec![BcSpec::Convection {
            group: "cold".to_owned(),
            h: 500.0,
            ambient: 293.15,
        }],
        Vec::new(),
    );
    assert_valid(&case);
    let (_dir, _path) = save_and_reload("battery_thermal_transient", &case);
}

/// CFD cases start from the testkit structural scaffolding; only the
/// analysis kind, BCs and `[cfd]` table differ.
fn cfd_case(name: &str, analysis: AnalysisKind, bcs: Vec<BcSpec>, cfd: CfdSpec) -> Case {
    let mut case = structural_case(name, clamped_tip_groups(), Vec::new(), bcs, Vec::new());
    case.case.analysis = analysis;
    case.mesh = None; // CFD uses the `[cfd.mesh]` table, not `[mesh]`
    case.cfd = Some(cfd);
    case
}

fn external_domain() -> DomainSpec {
    DomainSpec {
        upstream: 1.0,
        downstream: 2.0,
        lateral: 1.0,
    }
}

fn background_mesh() -> CfdMeshSpec {
    CfdMeshSpec {
        background_size: 0.05,
        surface_level: [0, 2],
        feature_level: None,
        layers: 0,
        expansion_ratio: 1.2,
        first_layer_thickness: None,
        regions: Vec::new(),
    }
}

#[test]
fn cfd_incompressible_steady_round_trips() {
    let case = cfd_case(
        "battery_cfd_incompressible",
        AnalysisKind::CfdIncompressibleSteady,
        vec![
            BcSpec::VelocityInlet {
                group: None, // external flow may omit the group
                velocity: [1.0, 0.0, 0.0],
                temperature: None,
                turbulence_intensity: None,
                length_scale: None,
            },
            BcSpec::PressureOutlet {
                group: None,
                pressure: 0.0,
            },
        ],
        CfdSpec {
            flow: FlowType::External,
            turbulence: fema_core::case::TurbulenceModel::default(),
            fluid: "air".to_owned(),
            fluid_properties: None,
            location_in_mesh: None,
            domain: Some(external_domain()),
            mesh: background_mesh(),
            reference: None,
        },
    );
    assert_valid(&case);
    let (_dir, _path) = save_and_reload("battery_cfd_incompressible", &case);
}

#[test]
fn cfd_compressible_steady_round_trips() {
    let case = cfd_case(
        "battery_cfd_compressible",
        AnalysisKind::CfdCompressibleSteady,
        vec![
            BcSpec::FarField {
                group: None,
                velocity: [1.0, 0.0, 0.0],
                pressure: 101325.0,
                temperature: 300.0,
            },
            BcSpec::PressureOutlet {
                group: None,
                pressure: 0.0,
            },
        ],
        CfdSpec {
            flow: FlowType::External,
            turbulence: fema_core::case::TurbulenceModel::KEpsilon,
            fluid: "air".to_owned(),
            fluid_properties: None,
            location_in_mesh: None,
            domain: Some(external_domain()),
            mesh: background_mesh(),
            reference: None,
        },
    );
    assert_valid(&case);
    let (_dir, _path) = save_and_reload("battery_cfd_compressible", &case);
}

/// The weird-but-legal fixture: comments, reordered top-level tables,
/// E-notation floats and spread inline tables must survive the GUI save
/// path *and* the CLI parse path unchanged in value.
#[test]
fn weird_but_legal_round_trips() {
    // CLI parse path first: the exact fixture bytes must parse.
    let case = Case::from_toml_str(WEIRD_BUT_LEGAL).expect("fixture must parse");
    assert_valid(&case);

    // The E-notation floats and reordered tables really were parsed.
    assert_eq!(case.case.name, "weird-but-legal");
    assert_eq!(case.case.analysis, AnalysisKind::StructuralStatic);
    let material = &case.materials[0].properties;
    assert_eq!(material.youngs_modulus, Some(2.1e11));
    assert_eq!(material.poisson_ratio, Some(0.3));
    assert_eq!(material.density, Some(7850.0));
    assert_eq!(case.mesh.as_ref().map(|m| m.size), Some(0.01));
    assert_eq!(
        case.loads[0],
        LoadSpec::Force {
            group: "tip".to_owned(),
            vector: [0.0, 0.0, -100.0],
        }
    );
    assert_eq!(
        case.groups.get("clamp").map(|g| g.faces.clone()),
        Some(vec![1, 2])
    );
    assert_eq!(case.solver.threads, Some(4));

    // GUI format == CLI parse: serialize (Case::save's format) and re-parse.
    let resaved = case.to_toml_string().expect("fixture must serialize");
    let reparsed = Case::from_toml_str(&resaved).expect("GUI-format TOML must re-parse");
    assert_eq!(
        case, reparsed,
        "GUI save == CLI parse for the weird fixture"
    );

    // And through the real GUI save path + CLI load path.
    let (_dir, _path) = save_and_reload("weird-but-legal", &case);
}
