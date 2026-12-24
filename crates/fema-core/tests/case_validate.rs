//! Case semantic validation tests — task M0-07 acceptance criteria
//! (contracts §5).
//!
//! Every fixture-based test starts from the M0-06 case fixtures and mutates
//! the parsed [`Case`] in place, so each test isolates exactly one rule (or a
//! deliberate bundle, for the accumulate/ordering test).

use std::path::Path;

use fema_core::case::{
    AnalysisKind, BcSpec, Case, FluidProperties, LoadSpec, MeshTags, ModalSpec, Severity,
    TimeScheme, TimeSpec, ValidationContext, ValidationReport,
};
use fema_core::groups::GroupDef;
use fema_core::material::{ElasticModel, MaterialLibrary, MaterialRecord, MaterialSource};

const FIXTURES: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/fixtures");

// --- helpers ---

fn load(name: &str) -> Case {
    let text = std::fs::read_to_string(Path::new(FIXTURES).join(name)).unwrap();
    Case::from_toml_str(&text).unwrap()
}

/// The M0-06 structural fixture (valid against the built-in library).
fn structural() -> Case {
    load("structural.toml")
}

/// The M0-06 thermal fixture plus the groups its BCs/loads reference (the
/// fixture itself does not define them; validation needs them to be clean).
fn thermal() -> Case {
    let mut case = load("thermal.toml");
    case.groups.insert("fins".to_owned(), face_group(&[2]));
    case.groups.insert("fins_rad".to_owned(), face_group(&[3]));
    case.groups
        .insert("chip_contact".to_owned(), face_group(&[8]));
    case.groups.insert("body".to_owned(), volume_group(&[1]));
    case
}

/// The M0-06 CFD fixture (already self-contained: external flow, group-less
/// inlet/outlet patches).
fn cfd() -> Case {
    load("cfd.toml")
}

/// Validates against the built-in material library, no case dir, no mesh tags.
fn validate(case: &Case) -> ValidationReport {
    let library = MaterialLibrary::builtin();
    let ctx = ValidationContext {
        library: &library,
        case_dir: None,
        mesh_tags: None,
    };
    case.validate(&ctx)
}

/// Validates with an explicitly built context.
fn validate_with(case: &Case, ctx: &ValidationContext<'_>) -> ValidationReport {
    case.validate(ctx)
}

/// A face-only group definition.
fn face_group(faces: &[u32]) -> GroupDef {
    GroupDef {
        faces: faces.to_vec(),
        ..GroupDef::default()
    }
}

/// A volume-only group definition.
fn volume_group(volumes: &[u32]) -> GroupDef {
    GroupDef {
        volumes: volumes.to_vec(),
        ..GroupDef::default()
    }
}

/// All diagnostic paths, in report order.
fn paths(report: &ValidationReport) -> Vec<String> {
    report.diagnostics.iter().map(|d| d.path.clone()).collect()
}

/// The diagnostic at `path`, panicking with the full report otherwise.
fn at<'a>(report: &'a ValidationReport, path: &str) -> &'a fema_core::case::Diagnostic {
    report
        .diagnostics
        .iter()
        .find(|d| d.path == path)
        .unwrap_or_else(|| panic!("no diagnostic at '{path}' in:\n{report}"))
}

/// A minimal library built from a TOML string (the suggestion path that does
/// not rely on the built-in library).
fn library_from(entries: &str) -> MaterialLibrary {
    MaterialLibrary::from_toml_str(entries, MaterialSource::User).unwrap()
}

const STEEL_ONLY_LIBRARY: &str = r#"
    [[material]]
    name = "Steel"
    model = "isotropic"
    youngs_modulus = 200e9
    poisson_ratio = 0.3
"#;

// --- fixtures are valid ---

#[test]
fn structural_fixture_is_valid() {
    let report = validate(&structural());
    assert!(
        report.diagnostics.is_empty(),
        "expected a clean report, got:\n{report}"
    );
}

#[test]
fn thermal_fixture_is_valid_once_groups_exist() {
    let report = validate(&thermal());
    assert!(
        report.diagnostics.is_empty(),
        "expected a clean report, got:\n{report}"
    );
}

#[test]
fn cfd_fixture_is_valid() {
    let report = validate(&cfd());
    assert!(
        report.diagnostics.is_empty(),
        "expected a clean report, got:\n{report}"
    );
}

// --- 1. [case] ---

#[test]
fn case_name_must_match_allowed_characters() {
    let mut case = structural();
    case.case.name = "my case".to_owned();
    let report = validate(&case);
    assert_eq!(paths(&report), vec!["case.name".to_owned()]);
    assert!(report.has_errors());

    let mut case = structural();
    case.case.name = String::new();
    let report = validate(&case);
    assert_eq!(paths(&report), vec!["case.name".to_owned()]);

    // Allowed characters pass.
    let mut case = structural();
    case.case.name = "bracket-2.test_1".to_owned();
    assert!(validate(&case).diagnostics.is_empty());
}

// --- 2. [geometry] ---

/// Builds a validation context with a case dir (or none).
fn ctx_dir<'a>(library: &'a MaterialLibrary, dir: Option<&'a Path>) -> ValidationContext<'a> {
    ValidationContext {
        library,
        case_dir: dir,
        mesh_tags: None,
    }
}

#[test]
fn geometry_file_must_exist_when_case_dir_is_given() {
    let dir = tempfile::tempdir().unwrap();
    let library = MaterialLibrary::builtin();

    let report = validate_with(&structural(), &ctx_dir(&library, Some(dir.path())));
    let diagnostic = at(&report, "geometry.file");
    assert_eq!(diagnostic.severity, Severity::Error);
    assert!(
        diagnostic.message.contains("does not exist"),
        "message: {}",
        diagnostic.message
    );
    assert_eq!(report.diagnostics.len(), 1);

    // With the file present the case validates cleanly.
    std::fs::write(dir.path().join("bracket.step"), b"ISO-10303-21;").unwrap();
    let report = validate_with(&structural(), &ctx_dir(&library, Some(dir.path())));
    assert!(report.diagnostics.is_empty(), "{report}");
}

#[test]
fn geometry_extension_must_be_supported_case_insensitively() {
    let mut case = structural();
    case.geometry.file = "bracket.iges".into();
    let report = validate(&case);
    let diagnostic = at(&report, "geometry.file");
    assert!(
        diagnostic.message.contains("expected one of"),
        "{diagnostic:?}"
    );

    // Upper-case extensions are fine.
    let mut case = structural();
    case.geometry.file = "bracket.STEP".into();
    assert!(validate(&case).diagnostics.is_empty());
}

#[test]
fn stl_scale_must_be_positive_and_stl_only() {
    let mut case = structural();
    case.geometry.file = "part.stl".into();
    case.geometry.stl_scale = Some(0.0);
    let report = validate(&case);
    assert_eq!(paths(&report), vec!["geometry.stl_scale".to_owned()]);
    assert_eq!(report.diagnostics[0].severity, Severity::Error);

    // Positive scale on an STL file is fine.
    let mut case = structural();
    case.geometry.file = "part.stl".into();
    case.geometry.stl_scale = Some(0.001);
    assert!(validate(&case).diagnostics.is_empty());

    // stl_scale on a non-STL geometry only warns.
    let mut case = structural();
    case.geometry.stl_scale = Some(0.001);
    let report = validate(&case);
    assert_eq!(paths(&report), vec!["geometry.stl_scale".to_owned()]);
    assert_eq!(report.diagnostics[0].severity, Severity::Warning);
}

// --- 3. [mesh] ---

#[test]
fn structural_and_thermal_need_a_mesh() {
    let mut case = structural();
    case.mesh = None;
    let report = validate(&case);
    assert_eq!(paths(&report), vec!["mesh".to_owned()]);
    assert!(
        report.diagnostics[0]
            .message
            .contains("requires a [mesh] table")
    );

    // CFD cases legitimately have no [mesh].
    let case = cfd();
    assert!(case.mesh.is_none());
    assert!(validate(&case).diagnostics.is_empty());
}

#[test]
fn mesh_size_order_and_min_size_rules() {
    let mut case = structural();
    case.mesh.as_mut().unwrap().size = 0.0;
    let report = validate(&case);
    assert_eq!(paths(&report), vec!["mesh.size".to_owned()]);

    let mut case = structural();
    case.mesh.as_mut().unwrap().order = 1;
    let report = validate(&case);
    let diagnostic = at(&report, "mesh.order");
    assert_eq!(
        diagnostic.message, "only order = 2 (Tet10) is supported (got order = 1)",
        "message must match contracts wording"
    );

    let mut case = structural();
    case.mesh.as_mut().unwrap().min_size = Some(0.003);
    let report = validate(&case);
    assert_eq!(paths(&report), vec!["mesh.min_size".to_owned()]);
    assert!(report.diagnostics[0].message.contains("must be < size"));

    // min_size < size is fine.
    let mut case = structural();
    case.mesh.as_mut().unwrap().min_size = Some(0.001);
    assert!(validate(&case).diagnostics.is_empty());
}

#[test]
fn mesh_refine_rules() {
    // Refine size must be positive.
    let mut case = structural();
    case.mesh.as_mut().unwrap().refine[0].size = 0.0;
    let report = validate(&case);
    assert_eq!(paths(&report), vec!["mesh.refine[0].size".to_owned()]);

    // Refine group must have faces.
    let mut case = structural();
    case.mesh.as_mut().unwrap().refine[0].group = "body".to_owned();
    let report = validate(&case);
    assert_eq!(paths(&report), vec!["mesh.refine[0].group".to_owned()]);
    assert!(report.diagnostics[0].message.contains("has no faces"));

    // Unknown refine groups get the suggestion treatment too.
    let mut case = structural();
    case.mesh.as_mut().unwrap().refine[0].group = "filletx".to_owned();
    let report = validate(&case);
    assert_eq!(paths(&report), vec!["mesh.refine[0].group".to_owned()]);
    assert!(
        report.diagnostics[0]
            .message
            .contains("did you mean 'fillet'?"),
        "{report}"
    );
}

// --- 4. [groups] ---

#[test]
fn group_all_is_reserved() {
    let mut case = structural();
    case.groups.insert("all".to_owned(), volume_group(&[1]));
    let report = validate(&case);
    assert_eq!(paths(&report), vec!["groups.all".to_owned()]);
    assert!(report.diagnostics[0].message.contains("reserved"));
}

#[test]
fn empty_group_is_an_error() {
    let mut case = structural();
    case.groups.insert("void".to_owned(), GroupDef::default());
    let report = validate(&case);
    assert_eq!(paths(&report), vec!["groups.void".to_owned()]);
    assert!(
        report.diagnostics[0]
            .message
            .contains("group 'void' is empty")
    );
}

#[test]
fn group_tags_are_checked_against_mesh_tags() {
    let tags = MeshTags {
        faces: vec![4, 7, 9, 12, 13],
        volumes: vec![1],
        edges: vec![],
        vertices: vec![],
    };
    let library = MaterialLibrary::builtin();
    let ctx = ValidationContext {
        library: &library,
        case_dir: None,
        mesh_tags: Some(tags),
    };

    // All fixture tags are known: clean.
    let report = validate_with(&structural(), &ctx);
    assert!(report.diagnostics.is_empty(), "{report}");

    // An unknown tag is reported at its exact path.
    let mut case = structural();
    case.groups.insert("bad".to_owned(), face_group(&[99]));
    case.groups.insert("badvol".to_owned(), volume_group(&[7]));
    let report = validate_with(&case, &ctx);
    assert_eq!(
        paths(&report),
        vec![
            "groups.bad.faces[0]".to_owned(),
            "groups.badvol.volumes[0]".to_owned()
        ]
    );
    assert!(report.diagnostics[0].message.contains("tag 99"));
}

// --- 5. group references ---

#[test]
fn removing_a_group_reports_every_reference_with_a_suggestion() {
    let mut case = structural();
    case.groups.remove("top_face");
    // Add two more references so bc- and load-side paths are both covered.
    case.bcs.push(BcSpec::Fixed {
        group: "top_face".to_owned(),
    });
    case.loads.push(LoadSpec::Pressure {
        group: "top_face".to_owned(),
        value: -1.0e5,
    });

    let report = validate(&case);

    // Exactly three diagnostics, bc before load, each at the right path, each
    // carrying the "did you mean" suggestion for the closest group.
    assert_eq!(
        paths(&report),
        vec![
            "bc[1].group".to_owned(),
            "load[0].group".to_owned(),
            "load[3].group".to_owned(),
        ]
    );
    for diagnostic in &report.diagnostics {
        assert_eq!(diagnostic.severity, Severity::Error);
        assert!(
            diagnostic
                .message
                .contains("unknown group 'top_face' (did you mean 'bolt_face'?)"),
            "{diagnostic:?}"
        );
    }
    assert!(report.has_errors());
}

#[test]
fn unknown_group_without_a_close_match_has_no_suggestion() {
    let mut case = structural();
    case.bcs[0] = BcSpec::Fixed {
        group: "zzz".to_owned(),
    };
    let report = validate(&case);
    assert_eq!(paths(&report), vec!["bc[0].group".to_owned()]);
    assert_eq!(report.diagnostics[0].message, "unknown group 'zzz'");
}

// --- 6. physics applicability ---

#[test]
fn thermal_bc_and_load_on_structural_are_physics_errors() {
    let mut case = structural();
    case.bcs.push(BcSpec::Convection {
        group: "top_face".to_owned(),
        h: 10.0,
        ambient: 293.15,
    });
    case.loads.push(LoadSpec::VolumeHeat {
        group: "body".to_owned(),
        power_density: 1.0e3,
    });
    let report = validate(&case);

    assert_eq!(
        paths(&report),
        vec!["bc[1]".to_owned(), "load[3]".to_owned()]
    );
    assert_eq!(
        report.diagnostics[0].message,
        "'convection' is a thermal boundary condition but analysis is structural.static"
    );
    assert_eq!(
        report.diagnostics[1].message,
        "'volume_heat' is a thermal load but analysis is structural.static"
    );
}

#[test]
fn structural_bc_on_thermal_is_a_physics_error() {
    let mut case = thermal();
    case.bcs.push(BcSpec::Fixed {
        group: "fins".to_owned(),
    });
    let report = validate(&case);
    assert_eq!(paths(&report), vec!["bc[2]".to_owned()]);
    assert!(
        report.diagnostics[0]
            .message
            .contains("is a structural boundary condition but analysis is thermal.transient"),
        "{report}"
    );
}

// --- 7. structural ---

#[test]
fn structural_needs_a_material() {
    let mut case = structural();
    case.materials.clear();
    let report = validate(&case);
    assert_eq!(paths(&report), vec!["material".to_owned()]);
    assert!(
        report.diagnostics[0]
            .message
            .contains("at least one [[material]]")
    );
}

#[test]
fn static_without_loads_warns_but_validates() {
    let mut case = structural();
    case.loads.clear();
    let report = validate(&case);
    assert_eq!(paths(&report), vec!["load".to_owned()]);
    assert_eq!(report.diagnostics[0].severity, Severity::Warning);
    assert!(!report.has_errors(), "a warning must not fail validation");
}

#[test]
fn modal_ignores_loads_with_a_warning_per_load() {
    let mut case = structural();
    case.case.analysis = AnalysisKind::StructuralModal;
    let report = validate(&case);
    // Supports are optional in modal; each load is reported as ignored.
    assert_eq!(
        paths(&report),
        vec![
            "load[0]".to_owned(),
            "load[1]".to_owned(),
            "load[2]".to_owned()
        ]
    );
    assert!(
        report
            .diagnostics
            .iter()
            .all(|d| d.severity == Severity::Warning)
    );
    assert!(!report.has_errors());

    // Without loads there are no warnings at all.
    let mut case = structural();
    case.case.analysis = AnalysisKind::StructuralModal;
    case.loads.clear();
    assert!(validate(&case).diagnostics.is_empty());
}

/// M2-18: `[modal]` options are validated early — zero modes and a
/// non-positive shift are errors at their case-file paths.
#[test]
fn modal_options_reject_zero_modes_and_nonpositive_shift() {
    let modal_base = || {
        let mut case = structural();
        case.case.analysis = AnalysisKind::StructuralModal;
        case.loads.clear();
        case.modal = Some(ModalSpec {
            modes: 6,
            shift_hz: None,
            tolerance: 1.0e-8,
            free_free: false,
        });
        case
    };

    let mut case = modal_base();
    assert!(validate(&case).diagnostics.is_empty());

    case.modal.as_mut().expect("modal table").modes = 0;
    let report = validate(&case);
    assert_eq!(paths(&report), vec!["modal.modes".to_owned()]);
    assert_eq!(report.diagnostics[0].severity, Severity::Error);
    assert_eq!(report.diagnostics[0].message, "modes = 0 must be >= 1");
    assert!(report.has_errors());

    for shift_hz in [0.0, -5.0] {
        let mut case = modal_base();
        case.modal.as_mut().expect("modal table").shift_hz = Some(shift_hz);
        let report = validate(&case);
        assert_eq!(paths(&report), vec!["modal.shift_hz".to_owned()]);
        assert_eq!(report.diagnostics[0].severity, Severity::Error);
        assert!(
            report.diagnostics[0].message.contains("must be > 0"),
            "unexpected message: {}",
            report.diagnostics[0].message
        );
    }

    // Positive shift_hz and a nonzero mode count validate cleanly.
    let mut case = modal_base();
    {
        let modal = case.modal.as_mut().expect("modal table");
        modal.modes = 12;
        modal.shift_hz = Some(10.0);
    }
    assert!(validate(&case).diagnostics.is_empty());
}

#[test]
fn pinned_dofs_must_be_non_empty_and_unique() {
    let mut case = structural();
    case.bcs[0] = BcSpec::Pinned {
        group: "mount_holes".to_owned(),
        dofs: vec![],
    };
    let report = validate(&case);
    assert_eq!(paths(&report), vec!["bc[0].dofs".to_owned()]);
    assert!(report.diagnostics[0].message.contains("at least one"));

    let mut case = structural();
    case.bcs[0] = BcSpec::Pinned {
        group: "mount_holes".to_owned(),
        dofs: vec![
            fema_core::case::Dof::X,
            fema_core::case::Dof::X,
            fema_core::case::Dof::Z,
        ],
    };
    let report = validate(&case);
    assert_eq!(paths(&report), vec!["bc[0].dofs".to_owned()]);
    assert!(report.diagnostics[0].message.contains("'x' more than once"));

    // Unique dofs are fine.
    let mut case = structural();
    case.bcs[0] = BcSpec::Pinned {
        group: "mount_holes".to_owned(),
        dofs: vec![fema_core::case::Dof::X, fema_core::case::Dof::Z],
    };
    assert!(validate(&case).diagnostics.is_empty());
}

#[test]
fn remote_with_zero_force_and_moment_warns() {
    let mut case = structural();
    case.loads[1] = LoadSpec::Remote {
        group: "bolt_face".to_owned(),
        point: [0.05, 0.0, 0.02],
        force: [0.0, 0.0, 0.0],
        moment: [0.0, 0.0, 0.0],
        coupling: fema_core::case::Coupling::Distributing,
    };
    let report = validate(&case);
    assert_eq!(paths(&report), vec!["load[1].force".to_owned()]);
    assert_eq!(report.diagnostics[0].severity, Severity::Warning);
}

// --- 8. thermal ---

#[test]
fn thermal_transient_requires_a_time_table() {
    let mut case = thermal();
    case.time = None;
    let report = validate(&case);
    assert_eq!(paths(&report), vec!["time".to_owned()]);
    assert!(
        report.diagnostics[0]
            .message
            .contains("requires a [time] table")
    );
}

#[test]
fn thermal_transient_requires_initial_temperature() {
    let mut case = thermal();
    case.time.as_mut().unwrap().initial_temperature = None;
    let report = validate(&case);
    assert_eq!(paths(&report), vec!["time.initial_temperature".to_owned()]);
}

#[test]
fn thermal_time_end_must_be_positive() {
    let mut case = thermal();
    let time = case.time.as_mut().unwrap();
    time.end = -5.0;
    time.step = 0.5;
    let report = validate(&case);
    assert!(paths(&report).contains(&"time.end".to_owned()), "{report}");
}

#[test]
fn thermal_time_step_must_lie_in_zero_to_end() {
    // step > end
    let mut case = thermal();
    case.time.as_mut().unwrap().step = 700.0;
    let report = validate(&case);
    assert_eq!(paths(&report), vec!["time.step".to_owned()]);
    assert!(report.diagnostics[0].message.contains("0 < step <= end"));

    // step == 0
    let mut case = thermal();
    case.time.as_mut().unwrap().step = 0.0;
    let report = validate(&case);
    assert_eq!(paths(&report), vec!["time.step".to_owned()]);

    // step == end is allowed.
    let mut case = thermal();
    let time = case.time.as_mut().unwrap();
    time.end = 600.0;
    time.step = 600.0;
    assert!(validate(&case).diagnostics.is_empty());
}

#[test]
fn thermal_output_times_must_lie_in_zero_exclusive_end_inclusive() {
    let mut case = thermal();
    case.time.as_mut().unwrap().output_times = vec![0.5, 700.0, -1.0, 600.0];
    let report = validate(&case);
    assert_eq!(
        paths(&report),
        vec![
            "time.output_times[1]".to_owned(),
            "time.output_times[2]".to_owned()
        ]
    );
}

#[test]
fn convection_h_must_be_positive() {
    let mut case = thermal();
    case.bcs[0] = BcSpec::Convection {
        group: "fins".to_owned(),
        h: 0.0,
        ambient: 293.15,
    };
    let report = validate(&case);
    assert_eq!(paths(&report), vec!["bc[0].h".to_owned()]);
    assert!(report.diagnostics[0].message.contains("must be > 0"));
}

#[test]
fn radiation_emissivity_must_lie_in_unit_interval() {
    let mut case = thermal();
    case.bcs[1] = BcSpec::Radiation {
        group: "fins_rad".to_owned(),
        emissivity: Some(1.5),
        ambient: 293.15,
    };
    let report = validate(&case);
    assert_eq!(paths(&report), vec!["bc[1].emissivity".to_owned()]);
}

#[test]
fn overlapping_thermal_face_bcs_are_rejected() {
    // Same face group referenced by two thermal BCs (different types).
    let mut case = thermal();
    case.groups.insert("fins_rad".to_owned(), face_group(&[2]));
    let report = validate(&case);
    assert_eq!(paths(&report), vec!["bc[1].group".to_owned()]);
    assert_eq!(report.diagnostics[0].severity, Severity::Error);
    let message = &report.diagnostics[0].message;
    assert!(
        message.contains("overlaps")
            && message.contains("bc[0].group")
            && message.contains("temperature, heat_flux, convection or radiation"),
        "unexpected overlap diagnostic: {message}"
    );

    // Distinct group names whose face tag sets overlap are detected too.
    let mut case = thermal();
    case.groups.insert("fins_b".to_owned(), face_group(&[2, 4]));
    case.bcs[1] = BcSpec::Radiation {
        group: "fins_b".to_owned(),
        emissivity: Some(0.85),
        ambient: 293.15,
    };
    let report = validate(&case);
    assert_eq!(paths(&report), vec!["bc[1].group".to_owned()]);
    assert!(
        report.diagnostics[0].message.contains("face tag(s) 2"),
        "{report}"
    );

    // A fixed temperature and a convection BC on the same face are a user
    // error as well (M3-09 note).
    let mut case = thermal();
    case.bcs.push(BcSpec::Temperature {
        group: "fins".to_owned(),
        value: 300.0,
    });
    let report = validate(&case);
    assert_eq!(paths(&report), vec!["bc[2].group".to_owned()]);
    assert!(report.diagnostics[0].message.contains("bc[0].group"));
}

#[test]
fn thermal_steady_needs_a_temperature_determining_bc() {
    let case = Case::from_toml_str(
        r#"
        [case]
        name = "steady_bad"
        analysis = "thermal.steady"
        [geometry]
        file = "block.step"
        [mesh]
        size = 0.01
        [groups]
        body = { volumes = [1] }
        surf = { faces = [3] }
        [[material]]
        name = "Al6061-T6"
        groups = ["body"]
        [[bc]]
        type = "heat_flux"
        group = "surf"
        flux = 100.0
        "#,
    )
    .unwrap();
    let report = validate(&case);
    assert_eq!(paths(&report), vec!["bc".to_owned()]);
    assert_eq!(
        report.diagnostics[0].message,
        "temperature field is not determined: add a temperature, convection or \
         radiation boundary condition"
    );

    // Adding a Dirichlet BC on a different face determines the field.
    let case = Case::from_toml_str(
        r#"
        [case]
        name = "steady_good"
        analysis = "thermal.steady"
        [geometry]
        file = "block.step"
        [mesh]
        size = 0.01
        [groups]
        body = { volumes = [1] }
        surf = { faces = [3] }
        hot = { faces = [4] }
        [[material]]
        name = "Al6061-T6"
        groups = ["body"]
        [[bc]]
        type = "heat_flux"
        group = "surf"
        flux = 100.0
        [[bc]]
        type = "temperature"
        group = "hot"
        value = 300.0
        "#,
    )
    .unwrap();
    assert!(validate(&case).diagnostics.is_empty());
}

// --- 9. materials ---

#[test]
fn unknown_material_name_gets_a_library_suggestion() {
    let mut case = structural();
    case.materials[0].name = "Al6061-T5".to_owned();
    let report = validate(&case);
    assert_eq!(paths(&report), vec!["material[0].name".to_owned()]);
    assert_eq!(
        report.diagnostics[0].message,
        "unknown material 'Al6061-T5' (did you mean 'Al6061-T6'?)"
    );
}

#[test]
fn material_suggestion_works_with_a_custom_library() {
    let mut case = structural();
    case.materials[0].name = "Steeel".to_owned();
    let library = library_from(STEEL_ONLY_LIBRARY);
    let ctx = ValidationContext {
        library: &library,
        case_dir: None,
        mesh_tags: None,
    };
    let report = validate_with(&case, &ctx);
    assert_eq!(paths(&report), vec!["material[0].name".to_owned()]);
    assert!(
        report.diagnostics[0]
            .message
            .contains("did you mean 'Steel'?"),
        "{report}"
    );

    // No near-name entry: no suggestion offered.
    case.materials[0].name = "Zzzzzz".to_owned();
    let report = validate_with(&case, &ctx);
    assert_eq!(report.diagnostics[0].message, "unknown material 'Zzzzzz'");
}

#[test]
fn inline_material_records_are_validated_at_their_index() {
    // A valid inline definition is fine.
    let mut case = structural();
    case.materials[0].properties = MaterialRecord {
        model: Some(ElasticModel::Isotropic),
        youngs_modulus: Some(68.9e9),
        poisson_ratio: Some(0.33),
        ..MaterialRecord::default()
    };
    assert!(validate(&case).diagnostics.is_empty());

    // An invalid one reports the record error at `material[i]`.
    let mut case = structural();
    case.materials[0].properties = MaterialRecord {
        model: Some(ElasticModel::Isotropic),
        poisson_ratio: Some(0.33),
        ..MaterialRecord::default()
    };
    let report = validate(&case);
    assert_eq!(paths(&report), vec!["material[0]".to_owned()]);
    assert!(
        report.diagnostics[0]
            .message
            .contains("missing property 'youngs_modulus'"),
        "{report}"
    );
}

#[test]
fn material_groups_must_be_volume_groups_or_all() {
    let mut case = structural();
    case.materials[0].groups = vec!["mount_holes".to_owned()];
    let report = validate(&case);
    assert_eq!(paths(&report), vec!["material[0].groups[0]".to_owned()]);
    assert!(
        report.diagnostics[0]
            .message
            .contains("must be a volume group"),
        "{report}"
    );

    // `all` is accepted without being defined.
    let mut case = structural();
    case.materials[0].groups = vec!["all".to_owned()];
    assert!(validate(&case).diagnostics.is_empty());

    // Empty groups = all.
    let mut case = structural();
    case.materials[0].groups.clear();
    assert!(validate(&case).diagnostics.is_empty());
}

// --- 10. CFD ---

#[test]
fn cfd_analysis_requires_a_cfd_table() {
    let mut case = cfd();
    case.cfd = None;
    let report = validate(&case);
    assert_eq!(paths(&report), vec!["cfd".to_owned()]);
    assert!(
        report.diagnostics[0]
            .message
            .contains("requires a [cfd] table")
    );
}

#[test]
fn cfd_table_on_a_non_cfd_analysis_warns() {
    let case = Case::from_toml_str(
        r#"
        [case]
        name = "mixed"
        analysis = "structural.static"
        [geometry]
        file = "b.step"
        [mesh]
        size = 0.01
        [[material]]
        name = "Steel"
        [[load]]
        type = "gravity"
        vector = [0.0, 0.0, -9.81]
        [cfd]
        type = "external"
        [cfd.domain]
        upstream = 1.0
        downstream = 1.0
        lateral = 1.0
        [cfd.mesh]
        background_size = 0.1
        surface_level = [1, 2]
        "#,
    )
    .unwrap();
    let report = validate(&case);
    assert_eq!(paths(&report), vec!["cfd".to_owned()]);
    assert_eq!(report.diagnostics[0].severity, Severity::Warning);
    assert!(
        report.diagnostics[0]
            .message
            .contains("only used by cfd analyses")
    );
}

#[test]
fn external_flow_needs_positive_domain_padding() {
    let mut case = cfd();
    case.cfd.as_mut().unwrap().domain = None;
    let report = validate(&case);
    assert_eq!(paths(&report), vec!["cfd.domain".to_owned()]);
    assert!(
        report.diagnostics[0]
            .message
            .contains("external flow requires")
    );

    let mut case = cfd();
    case.cfd.as_mut().unwrap().domain.as_mut().unwrap().upstream = 0.0;
    let report = validate(&case);
    assert_eq!(paths(&report), vec!["cfd.domain.upstream".to_owned()]);
}

#[test]
fn internal_flow_needs_location_in_mesh_and_groups() {
    let mut case = cfd();
    let cfd_spec = case.cfd.as_mut().unwrap();
    cfd_spec.flow = fema_core::case::FlowType::Internal;
    let report = validate(&case);

    // Missing location AND both group-less patches.
    assert_eq!(
        paths(&report),
        vec![
            "cfd.location_in_mesh".to_owned(),
            "bc[0].group".to_owned(),
            "bc[1].group".to_owned(),
        ]
    );

    // Internal flow with a location and grouped patches is clean.
    let mut case = cfd();
    let cfd_spec = case.cfd.as_mut().unwrap();
    cfd_spec.flow = fema_core::case::FlowType::Internal;
    cfd_spec.location_in_mesh = Some([0.0, 0.0, 0.0]);
    case.bcs = vec![
        BcSpec::VelocityInlet {
            group: Some("in".to_owned()),
            velocity: [10.0, 0.0, 0.0],
            temperature: None,
            turbulence_intensity: None,
            length_scale: None,
        },
        BcSpec::PressureOutlet {
            group: Some("out".to_owned()),
            pressure: 0.0,
        },
    ];
    case.groups.insert("in".to_owned(), face_group(&[1]));
    case.groups.insert("out".to_owned(), face_group(&[2]));
    let report = validate(&case);
    assert!(report.diagnostics.is_empty(), "{report}");
}

#[test]
fn cfd_mesh_rules() {
    let mut case = cfd();
    case.cfd.as_mut().unwrap().mesh.background_size = 0.0;
    let report = validate(&case);
    assert_eq!(paths(&report), vec!["cfd.mesh.background_size".to_owned()]);

    let mut case = cfd();
    case.cfd.as_mut().unwrap().mesh.surface_level = [4, 3];
    let report = validate(&case);
    assert_eq!(paths(&report), vec!["cfd.mesh.surface_level".to_owned()]);

    let mut case = cfd();
    case.cfd.as_mut().unwrap().mesh.expansion_ratio = 0.9;
    let report = validate(&case);
    assert_eq!(paths(&report), vec!["cfd.mesh.expansion_ratio".to_owned()]);
}

#[test]
fn cfd_needs_exactly_one_inlet_and_at_least_one_outlet() {
    // No inlet at all.
    let mut case = cfd();
    case.bcs = vec![BcSpec::PressureOutlet {
        group: None,
        pressure: 0.0,
    }];
    let report = validate(&case);
    assert_eq!(paths(&report), vec!["bc".to_owned()]);
    assert!(report.diagnostics[0].message.contains("exactly one inlet"));

    // No outlet.
    let mut case = cfd();
    case.bcs = vec![BcSpec::VelocityInlet {
        group: None,
        velocity: [10.0, 0.0, 0.0],
        temperature: None,
        turbulence_intensity: None,
        length_scale: None,
    }];
    let report = validate(&case);
    assert_eq!(paths(&report), vec!["bc".to_owned()]);
    assert!(
        report.diagnostics[0]
            .message
            .contains("at least one outlet")
    );

    // Two inlets.
    let mut case = cfd();
    case.bcs = vec![
        BcSpec::VelocityInlet {
            group: None,
            velocity: [10.0, 0.0, 0.0],
            temperature: None,
            turbulence_intensity: None,
            length_scale: None,
        },
        BcSpec::VelocityInlet {
            group: None,
            velocity: [5.0, 0.0, 0.0],
            temperature: None,
            turbulence_intensity: None,
            length_scale: None,
        },
        BcSpec::PressureOutlet {
            group: None,
            pressure: 0.0,
        },
    ];
    let report = validate(&case);
    assert_eq!(paths(&report), vec!["bc".to_owned()]);
    assert!(report.diagnostics[0].message.contains("found 2"));
}

#[test]
fn mass_flow_inlet_and_far_field_are_compressible_only() {
    let mut case = cfd();
    case.bcs = vec![
        BcSpec::MassFlowInlet {
            group: "in".to_owned(),
            mass_flow: 1.0,
            temperature: None,
            turbulence_intensity: None,
            length_scale: None,
        },
        BcSpec::PressureOutlet {
            group: None,
            pressure: 0.0,
        },
    ];
    case.groups.insert("in".to_owned(), face_group(&[1]));
    let report = validate(&case);
    assert_eq!(paths(&report), vec!["bc[0].type".to_owned()]);
    assert!(report.diagnostics[0].message.contains("compressible"));

    let mut case = cfd();
    case.bcs = vec![BcSpec::FarField {
        group: None,
        velocity: [10.0, 0.0, 0.0],
        pressure: 0.0,
        temperature: 300.0,
    }];
    let report = validate(&case);
    assert_eq!(paths(&report), vec!["bc[0].type".to_owned()]);

    // On a compressible analysis both are accepted.
    let mut case = cfd();
    case.case.analysis = AnalysisKind::CfdCompressibleSteady;
    case.bcs = vec![BcSpec::FarField {
        group: None,
        velocity: [10.0, 0.0, 0.0],
        pressure: 0.0,
        temperature: 300.0,
    }];
    assert!(validate(&case).diagnostics.is_empty(), "{report}");
}

#[test]
fn external_inlet_velocity_must_be_axis_aligned() {
    let mut case = cfd();
    case.bcs[0] = BcSpec::VelocityInlet {
        group: None,
        velocity: [10.0, 1.0, 0.0],
        temperature: None,
        turbulence_intensity: None,
        length_scale: None,
    };
    let report = validate(&case);
    assert_eq!(paths(&report), vec!["bc[0].velocity".to_owned()]);
    assert!(report.diagnostics[0].message.contains("principal axis"));

    // Axis-aligned velocities (any of x/y/z, either sign) pass.
    for velocity in [[10.0, 0.0, 0.0], [0.0, -25.0, 0.0], [0.0, 0.0, 3.0]] {
        let mut case = cfd();
        case.bcs[0] = BcSpec::VelocityInlet {
            group: None,
            velocity,
            temperature: None,
            turbulence_intensity: None,
            length_scale: None,
        };
        assert!(
            validate(&case).diagnostics.is_empty(),
            "velocity {velocity:?} should pass"
        );
    }
}

#[test]
fn cfd_fluid_must_be_a_known_preset_and_custom_needs_properties() {
    let mut case = cfd();
    case.cfd.as_mut().unwrap().fluid = "helium".to_owned();
    let report = validate(&case);
    assert_eq!(paths(&report), vec!["cfd.fluid".to_owned()]);

    let mut case = cfd();
    case.cfd.as_mut().unwrap().fluid = "custom".to_owned();
    let report = validate(&case);
    assert_eq!(paths(&report), vec!["cfd.fluid_properties".to_owned()]);

    // With properties it is fine.
    case.cfd.as_mut().unwrap().fluid_properties = Some(FluidProperties {
        density: 1.2,
        kinematic_viscosity: 1.5e-5,
        specific_heat: None,
        prandtl: None,
        molar_mass: None,
    });
    assert!(validate(&case).diagnostics.is_empty());
}

#[test]
fn transient_cfd_requires_a_time_table() {
    let mut case = cfd();
    case.case.analysis = AnalysisKind::CfdIncompressibleTransient;
    let report = validate(&case);
    assert_eq!(paths(&report), vec!["time".to_owned()]);
    assert!(
        report.diagnostics[0]
            .message
            .contains("transient CFD requires")
    );

    // With [time] it validates (CFD needs no initial_temperature).
    case.time = Some(TimeSpec {
        initial_temperature: None,
        end: 1.0,
        step: 0.001,
        scheme: TimeScheme::BackwardEuler,
        output_times: vec![],
        output_every: None,
        write_interval: None,
        max_courant: None,
    });
    assert!(validate(&case).diagnostics.is_empty());
}

#[test]
fn transient_cfd_time_contents_are_validated_like_thermal() {
    // The shared [time] rules must apply to CFD too, not only thermal.
    let mut case = cfd();
    case.case.analysis = AnalysisKind::CfdIncompressibleTransient;
    case.time = Some(TimeSpec {
        initial_temperature: None,
        end: 0.0,
        step: -1.0,
        scheme: TimeScheme::BackwardEuler,
        output_times: vec![0.0],
        output_every: None,
        write_interval: Some(0.0),
        max_courant: Some(-1.0),
    });
    let report = validate(&case);
    assert_eq!(
        paths(&report),
        vec![
            "time.end".to_owned(),
            "time.step".to_owned(),
            "time.output_times[0]".to_owned(),
            "time.write_interval".to_owned(),
            "time.max_courant".to_owned(),
        ]
    );
}

#[test]
fn compressible_inlets_need_a_temperature() {
    let mut case = cfd();
    case.case.analysis = AnalysisKind::CfdCompressibleSteady;
    let report = validate(&case);
    assert_eq!(paths(&report), vec!["bc[0].temperature".to_owned()]);
    assert!(report.diagnostics[0].message.contains("temperature"));

    case.bcs[0] = BcSpec::VelocityInlet {
        group: None,
        velocity: [10.0, 0.0, 0.0],
        temperature: Some(300.0),
        turbulence_intensity: None,
        length_scale: None,
    };
    assert!(validate(&case).diagnostics.is_empty());
}

// --- 11. [solver] ---

#[test]
fn solver_processes_and_threads_must_be_at_least_one() {
    let mut case = structural();
    case.solver.processes = Some(0);
    case.solver.threads = Some(0);
    let report = validate(&case);
    assert_eq!(
        paths(&report),
        vec!["solver.processes".to_owned(), "solver.threads".to_owned()]
    );
    assert!(report.has_errors());
}

#[test]
fn solver_memory_and_pcg_settings_are_validated() {
    let mut case = structural();
    case.solver.max_memory_mb = Some(8);
    case.solver.pcg_tolerance = Some(0.0);
    case.solver.pcg_max_iterations = Some(0);
    let report = validate(&case);
    assert_eq!(
        paths(&report),
        vec![
            "solver.max_memory_mb".to_owned(),
            "solver.pcg_tolerance".to_owned(),
            "solver.pcg_max_iterations".to_owned(),
        ]
    );
    assert!(report.has_errors());

    let mut valid = structural();
    valid.solver.method = Some(fema_core::case::SolverMethod::Pcg);
    valid.solver.max_memory_mb = Some(1024);
    valid.solver.pcg_tolerance = Some(1.0e-8);
    valid.solver.pcg_max_iterations = Some(500);
    assert!(validate(&valid).diagnostics.is_empty());
}

// --- accumulation & ordering ---

#[test]
fn errors_accumulate_across_all_checks_in_fixed_order() {
    let mut case = structural();
    case.case.name = "bad name".to_owned();
    case.geometry.file = "part.obj".into();
    case.mesh.as_mut().unwrap().size = 0.0;
    case.groups.insert("void".to_owned(), GroupDef::default());
    case.bcs[0] = BcSpec::Fixed {
        group: "nope".to_owned(),
    };
    case.loads = vec![LoadSpec::Force {
        group: "nope2".to_owned(),
        vector: [0.0, 0.0, -1.0],
    }];
    case.materials[0].name = "Zzzzzz".to_owned();

    let report = validate(&case);

    // Every independent violation is reported once, in check order.
    assert_eq!(
        paths(&report),
        vec![
            "case.name".to_owned(),
            "geometry.file".to_owned(),
            "mesh.size".to_owned(),
            "groups.void".to_owned(),
            "bc[0].group".to_owned(),
            "load[0].group".to_owned(),
            "material[0].name".to_owned(),
        ]
    );
    assert!(
        report
            .diagnostics
            .iter()
            .all(|d| d.severity == Severity::Error)
    );
    assert!(report.has_errors());
    assert_eq!(report.errors().count(), 7);

    // Display: one "error: path: message" line per diagnostic.
    let display = report.to_string();
    assert!(display.starts_with("error: case.name: "), "{display}");
    assert_eq!(display.lines().count(), 7);
}

#[test]
fn warnings_and_errors_are_returned_together() {
    let mut case = structural();
    case.loads.clear();
    case.materials[0].name = "Zzzzzz".to_owned();
    let report = validate(&case);
    assert_eq!(
        paths(&report),
        vec!["load".to_owned(), "material[0].name".to_owned()]
    );
    assert_eq!(report.diagnostics[0].severity, Severity::Warning);
    assert_eq!(report.diagnostics[1].severity, Severity::Error);
    assert!(report.has_errors());
    assert_eq!(report.errors().count(), 1);
}
