//! Builders for valid [`Case`] values in Rust test code (task M0-14).
//!
//! Writing a structurally sound case file by hand in every test is noisy, so
//! these builders fill the required sections (`[case]`, `[geometry]`,
//! `[mesh]`, one inline `[[material]]`, ...) with sensible defaults and let
//! the test override the parts it cares about (groups, BCs, loads). Every
//! builder output is guaranteed to pass [`Case::validate`] with an empty
//! material library (the material assignments are inline definitions) —
//! [`assert_valid`] checks that with the real validator.
//!
//! The geometry file name is a placeholder (`"geometry.step"`): validation
//! only checks file existence when a `case_dir` is supplied, which
//! [`assert_valid`] deliberately omits.

use std::collections::BTreeMap;

use fema_core::case::schema::MaterialAssignment;
use fema_core::case::{
    AnalysisKind, BcSpec, Case, CaseMeta, Dof, GeometrySpec, LoadSpec, MeshSpec, ModalSpec,
    ReportFormat, TimeSpec, ValidationContext,
};
use fema_core::constants::ZERO_CELSIUS;
use fema_core::groups::GroupDef;
use fema_core::ids::EntityTag;
use fema_core::material::{Conductivity, ElasticModel, MaterialLibrary, MaterialRecord};

/// Placeholder geometry file name used by every builder (validation with no
/// `case_dir` does not check existence).
const GEOMETRY_FILE: &str = "geometry.step";

/// Default FEM mesh size [m] used by the builders (fine enough for a
/// millimetre-scale test part, coarse enough to stay fast).
const DEFAULT_MESH_SIZE: f64 = 0.01;

/// Builds a `structural.static` case.
///
/// `groups` are the named entity selectors, `materials` the (typically
/// inline) `[[material]]` assignments, `bcs` and `loads` the physics tables.
/// See [`isotropic_material`] and [`steel`] for ready-made assignments.
#[must_use]
pub fn structural_case(
    name: &str,
    groups: BTreeMap<String, GroupDef>,
    materials: Vec<MaterialAssignment>,
    bcs: Vec<BcSpec>,
    loads: Vec<LoadSpec>,
) -> Case {
    base_case(
        name,
        AnalysisKind::StructuralStatic,
        groups,
        materials,
        bcs,
        loads,
        None,
        None,
    )
}

/// The unit-box Tet10 mesh used by [`report_case`] (one division per axis;
/// face tags match the groups built by [`report_case`]).
#[must_use]
pub fn report_case_mesh() -> fema_core::mesh::Mesh {
    crate::box_mesh::box_mesh(&crate::box_mesh::BoxMeshSpec {
        min: [0.0, 0.0, 0.0],
        max: [1.0, 1.0, 1.0],
        divisions: [1, 1, 1],
    })
}

/// Builds a small `structural.static` cantilever case on
/// [`report_case_mesh`] (pre-meshed `x.msh`) shared by report integration
/// tests in `fema-pipeline` and `fema-cli`.
///
/// The inline steel material (E = 200 GPa, ν = 0.3, ρ = 7850 kg/m³, yield
/// 250 MPa) and required safety factor 1.5 produce a PASS verdict. Callers
/// can adjust the returned case before serializing it (for example
/// `output.images`, `output.report`, the material assignment or the required
/// safety factor).
#[must_use]
pub fn report_case(name: &str, report: Vec<ReportFormat>) -> Case {
    use crate::box_mesh::face;

    let groups = BTreeMap::from([
        ("xmin".to_owned(), face_group(&[face::XMIN])),
        ("xmax".to_owned(), face_group(&[face::XMAX])),
        ("ymin".to_owned(), face_group(&[face::YMIN])),
        ("zmin".to_owned(), face_group(&[face::ZMIN])),
    ]);
    let mut material = isotropic_material("steel", Vec::new(), 200.0e9, 0.3, 7850.0);
    material.properties.yield_strength = Some(250.0e6);
    let mut case = structural_case(
        name,
        groups,
        vec![material],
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
            vector: [0.4, 0.0, 0.0],
        }],
    );
    case.geometry.file = "x.msh".into();
    case.output.min_safety_factor = 1.5;
    case.output.report = report;
    case
}

/// Builds a `structural.modal` case (eigenvalue analysis, no loads needed).
#[must_use]
pub fn modal_case(
    name: &str,
    groups: BTreeMap<String, GroupDef>,
    materials: Vec<MaterialAssignment>,
    bcs: Vec<BcSpec>,
) -> Case {
    base_case(
        name,
        AnalysisKind::StructuralModal,
        groups,
        materials,
        bcs,
        Vec::new(),
        Some(ModalSpec {
            modes: 6,
            shift_hz: None,
            tolerance: 1.0e-8,
            free_free: false,
        }),
        None,
    )
}

/// Builds a `thermal.steady` case.
#[must_use]
pub fn thermal_steady_case(
    name: &str,
    groups: BTreeMap<String, GroupDef>,
    materials: Vec<MaterialAssignment>,
    bcs: Vec<BcSpec>,
    loads: Vec<LoadSpec>,
) -> Case {
    base_case(
        name,
        AnalysisKind::ThermalSteady,
        groups,
        materials,
        bcs,
        loads,
        None,
        None,
    )
}

/// Builds a `thermal.transient` case with the required `[time]` table.
#[must_use]
pub fn thermal_transient_case(
    name: &str,
    time: TimeSpec,
    groups: BTreeMap<String, GroupDef>,
    materials: Vec<MaterialAssignment>,
    bcs: Vec<BcSpec>,
    loads: Vec<LoadSpec>,
) -> Case {
    base_case(
        name,
        AnalysisKind::ThermalTransient,
        groups,
        materials,
        bcs,
        loads,
        None,
        Some(time),
    )
}

/// Shared `[case]`/`[geometry]`/`[mesh]` scaffolding of every builder.
#[allow(clippy::too_many_arguments)]
fn base_case(
    name: &str,
    analysis: AnalysisKind,
    groups: BTreeMap<String, GroupDef>,
    materials: Vec<MaterialAssignment>,
    bcs: Vec<BcSpec>,
    loads: Vec<LoadSpec>,
    modal: Option<ModalSpec>,
    time: Option<TimeSpec>,
) -> Case {
    Case {
        case: CaseMeta {
            name: name.to_owned(),
            analysis,
            description: Some("testkit-generated case".to_owned()),
        },
        geometry: GeometrySpec {
            file: GEOMETRY_FILE.into(),
            stl_scale: None,
            stl_feature_angle: None,
        },
        mesh: Some(MeshSpec {
            size: DEFAULT_MESH_SIZE,
            order: 2,
            min_size: None,
            curvature: None,
            optimize: true,
            refine: Vec::new(),
        }),
        groups,
        materials,
        bcs,
        loads,
        modal,
        time,
        probes: Vec::new(),
        cfd: None,
        solver: fema_core::case::SolverSpec::default(),
        output: fema_core::case::OutputSpec::default(),
    }
}

/// An inline isotropic structural material assignment.
///
/// Inline definitions (a `model` key) need no material library, so the built
/// case validates against [`MaterialLibrary::empty`]. All values are
/// validated positive by [`Case::validate`].
#[must_use]
pub fn isotropic_material(
    name: &str,
    groups: Vec<String>,
    youngs_modulus: f64,
    poisson_ratio: f64,
    density: f64,
) -> MaterialAssignment {
    MaterialAssignment {
        name: name.to_owned(),
        groups,
        orientation: None,
        properties: MaterialRecord {
            model: Some(ElasticModel::Isotropic),
            density: Some(density),
            youngs_modulus: Some(youngs_modulus),
            poisson_ratio: Some(poisson_ratio),
            ..MaterialRecord::default()
        },
    }
}

/// An inline heat-conducting material assignment (also structurally sound:
/// inline definitions require the isotropic elastic keys).
#[must_use]
pub fn conductor_material(
    name: &str,
    groups: Vec<String>,
    conductivity: f64,
    specific_heat: f64,
    density: f64,
) -> MaterialAssignment {
    let mut material = isotropic_material(name, groups, 210.0e9, 0.3, density);
    material.properties.conductivity = Some(Conductivity::Isotropic(conductivity));
    material.properties.specific_heat = Some(specific_heat);
    material
}

/// A plain structural-steel inline assignment (E = 210 GPa, ν = 0.3,
/// ρ = 7850 kg/m³) assigned to `groups` (empty = all volumes).
#[must_use]
pub fn steel(groups: Vec<String>) -> MaterialAssignment {
    isotropic_material("steel", groups, 210.0e9, 0.3, 7850.0)
}

/// A face-entity group definition (the common case: BC/load target groups).
#[must_use]
pub fn face_group(faces: &[EntityTag]) -> GroupDef {
    GroupDef {
        faces: faces.to_vec(),
        volumes: Vec::new(),
        edges: Vec::new(),
        vertices: Vec::new(),
    }
}

/// A volume-entity group definition (material assignment targets).
#[must_use]
pub fn volume_group(volumes: &[EntityTag]) -> GroupDef {
    GroupDef {
        faces: Vec::new(),
        volumes: volumes.to_vec(),
        edges: Vec::new(),
        vertices: Vec::new(),
    }
}

/// Asserts that `case` passes [`Case::validate`] with an empty material
/// library, no case directory and no mesh tags — the context the testkit
/// builders are designed for.
///
/// # Panics
///
/// With the full [`fema_core::case::ValidationReport`] (errors *and*
/// warnings) when the case has any error-severity diagnostic.
#[track_caller]
pub fn assert_valid(case: &Case) {
    let library = MaterialLibrary::empty();
    let ctx = ValidationContext {
        library: &library,
        case_dir: None,
        mesh_tags: None,
    };
    let report = case.validate(&ctx);
    assert!(
        !report.has_errors(),
        "case '{}' failed validation:\n{report}",
        case.case.name
    );
}

/// Ambient reference temperature for tests: 25 °C in kelvin.
#[must_use]
pub fn ambient_temperature() -> f64 {
    ZERO_CELSIUS + 25.0
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeMap;

    use approx::assert_relative_eq;
    use fema_core::case::{BcSpec, Case, LoadSpec, TimeSpec};
    use fema_core::groups::GroupDef;

    use super::{
        ambient_temperature, assert_valid, conductor_material, face_group, modal_case, steel,
        structural_case, thermal_steady_case, thermal_transient_case, volume_group,
    };

    /// Groups matching the box mesh of `fema_testkit::box_mesh`:
    /// face 5 = z-min (a clamping face), face 6 = z-max (a loaded tip face).
    fn clamped_tip_groups() -> BTreeMap<String, GroupDef> {
        BTreeMap::from([
            ("clamp".to_owned(), face_group(&[5])),
            ("tip".to_owned(), face_group(&[6])),
            ("body".to_owned(), volume_group(&[1])),
        ])
    }

    #[test]
    fn structural_case_with_steel_passes_validation() {
        let case = structural_case(
            "cantilever_static",
            clamped_tip_groups(),
            vec![steel(Vec::new())],
            vec![BcSpec::Fixed {
                group: "clamp".to_owned(),
            }],
            vec![LoadSpec::Force {
                group: "tip".to_owned(),
                vector: [0.0, 0.0, -1000.0],
            }],
        );
        assert_valid(&case);
        assert_eq!(case.case.analysis.as_str(), "structural.static");
        assert_eq!(case.case.name, "cantilever_static");
    }

    #[test]
    fn structural_case_round_trips_through_toml() {
        let case = structural_case(
            "round_trip",
            clamped_tip_groups(),
            vec![steel(Vec::new())],
            vec![BcSpec::Fixed {
                group: "clamp".to_owned(),
            }],
            vec![LoadSpec::Pressure {
                group: "tip".to_owned(),
                value: 1.0e6,
            }],
        );
        assert_valid(&case);
        let toml = case.to_toml_string().expect("case must serialize");
        let parsed = Case::from_toml_str(&toml).expect("generated TOML must re-parse");
        assert_eq!(parsed, case, "TOML round trip must preserve the case");
    }

    #[test]
    fn modal_case_with_no_loads_passes_validation() {
        let case = modal_case(
            "cantilever_modal",
            clamped_tip_groups(),
            vec![steel(Vec::new())],
            vec![BcSpec::Fixed {
                group: "clamp".to_owned(),
            }],
        );
        assert_valid(&case);
        assert_eq!(case.case.analysis.as_str(), "structural.modal");
        assert_eq!(case.modal.as_ref().map(|m| m.modes), Some(6));
    }

    #[test]
    fn thermal_steady_case_passes_validation() {
        let groups = BTreeMap::from([
            ("hot".to_owned(), face_group(&[1])),
            ("cold".to_owned(), face_group(&[2])),
            ("body".to_owned(), volume_group(&[1])),
        ]);
        let case = thermal_steady_case(
            "plate_steady",
            groups,
            vec![conductor_material("alu", Vec::new(), 167.0, 896.0, 2700.0)],
            vec![
                BcSpec::Temperature {
                    group: "hot".to_owned(),
                    value: ambient_temperature() + 50.0,
                },
                BcSpec::Convection {
                    group: "cold".to_owned(),
                    h: 25.0,
                    ambient: ambient_temperature(),
                },
            ],
            vec![LoadSpec::VolumeHeat {
                group: "body".to_owned(),
                power_density: 1.0e6,
            }],
        );
        assert_valid(&case);
        assert_eq!(case.case.analysis.as_str(), "thermal.steady");
    }

    #[test]
    fn thermal_transient_case_passes_validation() {
        let groups = BTreeMap::from([
            ("cold".to_owned(), face_group(&[2])),
            ("body".to_owned(), volume_group(&[1])),
        ]);
        let case = thermal_transient_case(
            "quench_transient",
            TimeSpec {
                initial_temperature: Some(500.0),
                end: 60.0,
                step: 0.5,
                scheme: fema_core::case::TimeScheme::default(),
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
                ambient: ambient_temperature(),
            }],
            Vec::new(),
        );
        assert_valid(&case);
        assert_eq!(case.case.analysis.as_str(), "thermal.transient");
        assert_relative_eq!(case.time.as_ref().map(|t| t.end).unwrap_or(f64::NAN), 60.0);
    }

    #[test]
    fn inline_materials_carry_their_properties() {
        let steel = steel(Vec::new());
        let record = &steel.properties;
        assert!(record.model.is_some(), "inline definition needs a model");
        assert_relative_eq!(record.youngs_modulus.unwrap_or(f64::NAN), 210.0e9);
        assert!(steel.groups.is_empty(), "empty groups means all volumes");

        let alu = conductor_material("alu", vec!["body".to_owned()], 167.0, 896.0, 2700.0);
        assert!(alu.properties.conductivity.is_some());
        assert!(alu.properties.specific_heat.is_some());
    }

    #[test]
    fn group_helpers_produce_non_empty_definitions() {
        let faces = face_group(&[1, 2]);
        assert_eq!(faces.faces, vec![1, 2]);
        assert!(!faces.is_empty());
        let volumes = volume_group(&[1]);
        assert_eq!(volumes.volumes, vec![1]);
        assert!(!volumes.is_empty());
    }
}
