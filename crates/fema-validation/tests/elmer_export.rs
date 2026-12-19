//! Integration tests for the Elmer exporters (task M3-18).
//!
//! Pairs the `tests/fixtures/box_thermal.toml` case with the pure-Rust
//! `fema_testkit::box_mesh` Tet10 mesher (no external tools needed), writes
//! the Elmer mesh files and the SIF into a temporary directory, and checks
//! that the mesh files are consistent with their header and that the SIF
//! carries one BC section per case BC with the expected keys.

use std::path::Path;

use fema_core::assign::ElementMaterials;
use fema_core::case::Case;
use fema_core::fem_input::FemInput;
use fema_core::groups::ResolvedGroups;
use fema_core::material::MaterialLibrary;
use fema_core::{resolve_groups, resolve_materials};
use fema_testkit::box_mesh::{self, BoxMeshSpec};
use fema_validation::{write_elmer_mesh, write_sif};

const FIXTURE: &str = include_str!("fixtures/box_thermal.toml");

/// Case + mesh + resolved groups/materials, kept alive together so a
/// [`FemInput`] can borrow from all of them.
struct Fixture {
    case: Case,
    mesh: fema_core::mesh::Mesh,
    groups: ResolvedGroups,
    materials: ElementMaterials,
}

impl Fixture {
    /// Builds the `FemInput` sources for the fixture case on a 2×1×1-cell
    /// unit box (45 nodes, 12 tets, 20 boundary tris).
    fn new() -> Self {
        let case = Case::from_toml_str(FIXTURE).expect("fixture case must parse");
        let mesh = box_mesh::box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 1.0, 1.0],
            divisions: [2, 1, 1],
        });
        let groups = resolve_groups(&mesh, &case.groups).expect("fixture groups must resolve");
        let materials = resolve_materials(&case, &mesh, &groups, &MaterialLibrary::empty())
            .expect("fixture inline material must resolve");
        Self {
            case,
            mesh,
            groups,
            materials,
        }
    }

    fn input(&self) -> FemInput<'_> {
        FemInput::new(&self.case, &self.mesh, &self.groups, &self.materials)
    }
}

#[test]
fn fixture_case_and_mesh_round_trip_through_the_exporters() {
    let fixture = Fixture::new();
    let dir = tempfile::tempdir().expect("tempdir");

    write_elmer_mesh(&fixture.input(), dir.path()).expect("mesh export");
    write_sif(&fixture.input(), dir.path()).expect("sif export");

    // Header counts vs. actual line counts (acceptance criterion).
    let header = std::fs::read_to_string(dir.path().join("mesh.header")).expect("mesh.header");
    let counts: Vec<usize> = header
        .lines()
        .next()
        .expect("header line 1")
        .split_whitespace()
        .map(|v| v.parse().expect("integer count"))
        .collect();
    assert_eq!(
        counts,
        vec![45, 12, 20],
        "nodes, bulk elements, boundary elements"
    );

    let type_lines: Vec<String> = header.lines().skip(2).map(str::to_owned).collect();
    assert_eq!(
        type_lines,
        vec!["306 20", "510 12"],
        "element codes ascending"
    );

    let count_lines = |name: &str, path: &Path| -> usize {
        std::fs::read_to_string(path.join(name))
            .unwrap_or_else(|e| panic!("cannot read {name}: {e}"))
            .lines()
            .count()
    };
    assert_eq!(count_lines("mesh.nodes", dir.path()), counts[0]);
    assert_eq!(count_lines("mesh.elements", dir.path()), counts[1]);
    assert_eq!(count_lines("mesh.boundary", dir.path()), counts[2]);

    // 1-based ids in the element files.
    let first_element = std::fs::read_to_string(dir.path().join("mesh.elements"))
        .expect("mesh.elements")
        .lines()
        .next()
        .expect("first element")
        .to_owned();
    assert!(
        first_element.starts_with("1 2 510 "),
        "first bulk element (body 2: the volume-heat load claims every tet): {first_element}"
    );
    // Boundary element line: `<id> <bc> <parent1> <parent2> 306 <6 nodes>`;
    // faces covered by no BC carry bc 0 (insulated).
    let first_boundary = std::fs::read_to_string(dir.path().join("mesh.boundary"))
        .expect("mesh.boundary")
        .lines()
        .next()
        .expect("first boundary element")
        .to_owned();
    let fields: Vec<u32> = first_boundary
        .split_whitespace()
        .map(|v| v.parse().expect("integer field"))
        .collect();
    assert_eq!(fields[0], 1, "1-based boundary id");
    assert!(
        fields[1] <= 2,
        "bc number within the case's two BCs: {first_boundary}"
    );
    assert!(
        (1..=12).contains(&fields[2]),
        "parent bulk element in range"
    );
    assert_eq!(fields[3], 0, "exterior face has a single parent");
    assert_eq!(fields[4], 306, "6-node triangle boundary type");
    assert_eq!(fields.len(), 11, "id + bc + 2 parents + type + 6 nodes");

    // SIF: one BC section per case BC (here 2) with the right keys.
    let sif = std::fs::read_to_string(dir.path().join("case.sif")).expect("case.sif");
    assert!(sif.contains("Simulation Type = Steady state"));
    assert!(sif.contains("Boundary Condition 1"));
    assert!(sif.contains("Target Boundaries(1) = 1"));
    assert!(sif.contains("Temperature = 348.15"));
    assert!(sif.contains("Boundary Condition 2"));
    assert!(sif.contains("Heat Transfer Coefficient = 25.0"));
    assert!(sif.contains("External Temperature = 298.15"));
    assert!(
        !sif.contains("Boundary Condition 3"),
        "no BC beyond the case's two"
    );
    assert!(sif.contains("Body Force 1"));
    assert!(sif.contains("Heat Source = 1000000.0"));
    assert!(sif.contains("Heat Conductivity = 167.0"));
    assert!(sif.contains("Heat Capacity = 896.0"));
    assert!(sif.contains("Density = 2700.0"));
}

#[test]
fn mesh_export_rejects_an_empty_mesh() {
    let mut fixture = Fixture::new();
    fixture.mesh.tets.clear();
    fixture.mesh.tet_volume.clear();
    let dir = tempfile::tempdir().expect("tempdir");
    let err = write_elmer_mesh(&fixture.input(), dir.path()).expect_err("empty mesh");
    assert!(
        err.to_string().contains("no tetrahedra"),
        "unexpected: {err}"
    );
}
