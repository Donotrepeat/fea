//! Material resolution per element — task M0-17 acceptance criteria
//! (contracts §4.3, §4.4).
//!
//! A two-tetrahedron mesh (volume tags 1 and 2) plus a boundary tri is
//! resolved against a case file with a library assignment ("A" → v1) and an
//! inline definition ("B" → v2), then against the error cases of §4.3.

use fema_core::case::{Case, MaterialAssignment};
use fema_core::groups::GroupError;
use fema_core::material::{Elastic, ElasticModel, MaterialError, MaterialLibrary, MaterialSource};
use fema_core::{FemInput, Mesh, resolve_groups, resolve_materials};

/// Library with two isotropic materials: "A" (assigned in the tests) and
/// "Steel" (used as the suggestion target for the unknown-name test).
const LIBRARY_TOML: &str = r#"
    [[material]]
    name = "A"
    model = "isotropic"
    youngs_modulus = 210e9
    poisson_ratio = 0.3

    [[material]]
    name = "Steel"
    model = "isotropic"
    youngs_modulus = 200e9
    poisson_ratio = 0.3
"#;

/// Case with groups v1/v2/skin and two `[[material]]` assignments:
/// "A" from the library → v1, and the inline isotropic "B" → v2.
const CASE_TOML: &str = r#"
    [case]
    name = "assign"
    analysis = "structural.static"

    [geometry]
    file = "two_tets.msh"

    [groups.v1]
    volumes = [1]

    [groups.v2]
    volumes = [2]

    [groups.skin]
    faces = [10]

    [[material]]
    name = "A"
    groups = ["v1"]

    [[material]]
    name = "B"
    groups = ["v2"]
    model = "isotropic"
    youngs_modulus = 200e9
    poisson_ratio = 0.3
"#;

/// The ten nodes of one positively oriented tetrahedron at the reference
/// position, translated by `offset`, with node indices starting at `base`.
fn tet_nodes(offset: [f64; 3], base: u32) -> ([[f64; 3]; 10], [u32; 10]) {
    let local: [[f64; 3]; 10] = [
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
        [0.5, 0.0, 0.0], // 4 = mid (0,1)
        [0.5, 0.5, 0.0], // 5 = mid (1,2)
        [0.0, 0.5, 0.0], // 6 = mid (0,2)
        [0.0, 0.0, 0.5], // 7 = mid (0,3)
        [0.5, 0.0, 0.5], // 8 = mid (1,3)
        [0.0, 0.5, 0.5], // 9 = mid (2,3)
    ];
    (
        local.map(|p| [p[0] + offset[0], p[1] + offset[1], p[2] + offset[2]]),
        std::array::from_fn(|i| base + i as u32),
    )
}

/// A mesh with two tets (volume tags 1 and 2) and one boundary tri on tet 0
/// (face tag 10, used by the `skin` face group).
fn two_tet_mesh() -> Mesh {
    let (nodes_a, tets_a) = tet_nodes([0.0, 0.0, 0.0], 0);
    let (nodes_b, tets_b) = tet_nodes([2.0, 0.0, 0.0], 10);
    Mesh {
        nodes: [nodes_a, nodes_b].concat(),
        tets: vec![tets_a, tets_b],
        tet_volume: vec![1, 2],
        tris: vec![[0, 2, 1, 6, 5, 4]], // local face 0 of tet 0
        tri_face: vec![10],
        ..Mesh::default()
    }
}

fn library() -> MaterialLibrary {
    MaterialLibrary::from_toml_str(LIBRARY_TOML, MaterialSource::User).expect("valid library")
}

fn case() -> Case {
    Case::from_toml_str(CASE_TOML).expect("valid case")
}

/// Resolves groups and materials, returning the resolution result.
fn try_resolve(
    case: &Case,
    mesh: &Mesh,
    library: &MaterialLibrary,
) -> Result<fema_core::ElementMaterials, fema_core::AssignError> {
    let groups = resolve_groups(mesh, &case.groups).expect("valid groups");
    resolve_materials(case, mesh, &groups, library)
}

// --- acceptance criteria ---

#[test]
fn library_and_inline_assignments_resolve_per_volume() {
    let case = case();
    let mesh = two_tet_mesh();
    let resolved = try_resolve(&case, &mesh, &library()).expect("valid assignments");

    // Tet 0 (volume tag 1) → assignment 0 ("A"), tet 1 (volume tag 2) →
    // assignment 1 (inline "B").
    assert_eq!(resolved.tet_material, vec![0, 1]);
    assert_eq!(resolved.materials.len(), 2);

    let a = &resolved.materials[0];
    assert_eq!(a.material.name, "A");
    assert_eq!(a.source, MaterialSource::User);
    assert_eq!(a.assignment_index, 0);
    assert!(a.orientation.is_none());
    assert_eq!(
        a.material.elastic,
        Some(Elastic::Isotropic {
            youngs_modulus: 210e9,
            poisson_ratio: 0.3,
        })
    );

    let b = &resolved.materials[1];
    assert_eq!(b.material.name, "B");
    assert_eq!(b.source, MaterialSource::Inline);
    assert_eq!(b.assignment_index, 1);
    assert_eq!(
        b.material.elastic,
        Some(Elastic::Isotropic {
            youngs_modulus: 200e9,
            poisson_ratio: 0.3,
        })
    );

    // All values in this test are exact in binary floating point, so no
    // tolerance is needed beyond the exact-equality assertions above.
}

#[test]
fn leaving_out_v2_leaves_one_tet_unassigned() {
    let mut case = case();
    case.materials.truncate(1); // only "A" → v1; tet 1 (v2) gets nothing

    let err = try_resolve(&case, &two_tet_mesh(), &library()).unwrap_err();
    assert!(matches!(
        err,
        fema_core::AssignError::Unassigned {
            count: 1,
            example_tet: 1
        }
    ));
}

#[test]
fn assigning_all_and_v2_overlaps_on_tet_1() {
    let mut case = case();
    case.materials[0].groups.clear(); // empty = all: "A" covers tets 0 and 1

    let err = try_resolve(&case, &two_tet_mesh(), &library()).unwrap_err();
    assert!(matches!(
        err,
        fema_core::AssignError::Overlap {
            tet: 1,
            first: 0,
            second: 1
        }
    ));
}

#[test]
fn unknown_library_name_suggests_a_match() {
    let mut case = case();
    case.materials[0].name = "steeel".to_owned(); // typo of library "Steel"

    let err = try_resolve(&case, &two_tet_mesh(), &library()).unwrap_err();
    assert!(matches!(
        err,
        fema_core::AssignError::Material(MaterialError::Unknown { name, suggestion: Some(suggestion) })
            if name == "steeel" && suggestion == "Steel"
    ));
}

// --- further contract rules ---

#[test]
fn a_group_without_volumes_is_rejected() {
    let mut case = case();
    case.materials[0].groups = vec!["skin".to_owned()]; // face group, no tets

    let err = try_resolve(&case, &two_tet_mesh(), &library()).unwrap_err();
    assert!(matches!(
        err,
        fema_core::AssignError::NotAVolumeGroup { index: 0, group } if group == "skin"
    ));
}

#[test]
fn an_unknown_group_is_wrapped_in_the_group_error() {
    let mut case = case();
    case.materials[0].groups = vec!["nope".to_owned()];

    let err = try_resolve(&case, &two_tet_mesh(), &library()).unwrap_err();
    assert!(matches!(
        err,
        fema_core::AssignError::Group(GroupError::Unknown { name, .. }) if name == "nope"
    ));
}

#[test]
fn more_than_u16_max_assignments_are_rejected() {
    let mut case = case();
    let template = case.materials[0].clone();
    // 65536 + 1 > u16::MAX assignments.
    case.materials = (0..=u16::MAX as usize)
        .map(|i| MaterialAssignment {
            name: format!("M{i}"),
            ..template.clone()
        })
        .collect();

    let err = try_resolve(&case, &two_tet_mesh(), &library()).unwrap_err();
    assert!(matches!(err, fema_core::AssignError::TooMany));
}

#[test]
fn inline_definition_overrides_library_material_of_the_same_name() {
    let mut case = case();
    // Turn assignment 0 ("A", a library name) into a full inline definition.
    case.materials[0].properties.model = Some(ElasticModel::Isotropic);
    case.materials[0].properties.youngs_modulus = Some(300e9);
    case.materials[0].properties.poisson_ratio = Some(0.3);

    let resolved = try_resolve(&case, &two_tet_mesh(), &library()).expect("inline wins");
    let a = &resolved.materials[0];
    assert_eq!(a.source, MaterialSource::Inline);
    // The inline value (300e9), not the library value (210e9) — exact in
    // binary floating point, so no tolerance is needed.
    assert_eq!(
        a.material.elastic,
        Some(Elastic::Isotropic {
            youngs_modulus: 300e9,
            poisson_ratio: 0.3,
        })
    );
    assert_eq!(resolved.tet_material, vec![0, 1]);
}

#[test]
fn invalid_inline_definition_is_a_material_error() {
    let mut case = case();
    // Inline "B" without youngs_modulus: model-specific key missing.
    case.materials[1].properties.youngs_modulus = None;

    let err = try_resolve(&case, &two_tet_mesh(), &library()).unwrap_err();
    assert!(matches!(
        err,
        fema_core::AssignError::Material(MaterialError::Missing { name, prop })
            if name == "B" && prop == "youngs_modulus"
    ));
}

#[test]
fn a_repeated_group_is_not_an_overlap_with_itself() {
    let mut case = case();
    case.materials[1].groups = vec!["v2".to_owned(), "v2".to_owned()];

    let resolved =
        try_resolve(&case, &two_tet_mesh(), &library()).expect("duplicate group is fine");
    assert_eq!(resolved.tet_material, vec![0, 1]);
}

#[test]
fn orientation_is_carried_into_the_resolved_material() {
    let mut case = case();
    case.materials[1].orientation = Some(fema_core::Orientation {
        axis1: [0.0, 1.0, 0.0],
        axis2: [1.0, 0.0, 0.0],
    });

    let resolved = try_resolve(&case, &two_tet_mesh(), &library()).expect("valid orientation");
    let orientation = resolved.materials[1].orientation.expect("set above");
    // Exact in binary floating point (90-degree rotation on unit axes).
    assert_eq!(
        orientation.rotation().expect("valid axes"),
        [[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]]
    );
}

// --- §4.4 FemInput bundle ---

#[test]
fn fem_input_bundles_the_resolved_references() {
    let case = case();
    let mesh = two_tet_mesh();
    let groups = resolve_groups(&mesh, &case.groups).expect("valid groups");
    let library = library();
    let materials = resolve_materials(&case, &mesh, &groups, &library).expect("valid materials");

    let input = FemInput::new(&case, &mesh, &groups, &materials);
    assert_eq!(input.case.case.name, "assign");
    assert_eq!(input.mesh.n_tets(), 2);
    assert_eq!(input.groups.groups.len(), 4); // v1, v2, skin + implicit "all"
    assert_eq!(input.materials.tet_material, vec![0, 1]);
}
