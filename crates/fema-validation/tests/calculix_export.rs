//! Integration tests for the CalculiX exporter (task M2-19).
//!
//! Pairs the `tests/fixtures/box_structural.toml` case with the pure-Rust
//! `fema_testkit::box_mesh` Tet10 mesher (no external tools needed), writes
//! the input deck with [`fema_validation::write_inp`] into a temporary
//! directory, and checks acceptance criterion (3): the deck parses back with
//! node/element counts matching the mesh (45 nodes, 12 tets), plus the
//! expected keyword blocks for BCs, loads and materials.
//!
//! The deck-generation details (C3D10 ordering, S# face mapping, pressure
//! sign, CLOAD/GRAV exports) are covered by the in-module unit tests and the
//! `test-calculix`-gated ccx runs in `calculix_ccx.rs`.

use fema_core::assign::ElementMaterials;
use fema_core::case::Case;
use fema_core::fem_input::FemInput;
use fema_core::groups::ResolvedGroups;
use fema_core::material::MaterialLibrary;
use fema_core::{resolve_groups, resolve_materials};
use fema_testkit::box_mesh::{self, BoxMeshSpec};
use fema_validation::{CalculixError, write_inp};

const FIXTURE: &str = include_str!("fixtures/box_structural.toml");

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

/// Counts the data lines between two keyword headers of the deck (blank
/// lines and comments skipped).
fn count_section(deck: &str, starts: &str, ends: &str) -> usize {
    let mut lines = deck.lines().skip_while(|l| !l.starts_with(starts));
    assert!(
        lines.next().is_some(),
        "deck has no section starting with {starts}"
    );
    lines
        .take_while(|l| !l.starts_with(ends))
        .filter(|l| !l.trim().is_empty() && !l.starts_with("**"))
        .count()
}

#[test]
fn fixture_deck_parses_back_with_mesh_counts() {
    let fixture = Fixture::new();
    let dir = tempfile::tempdir().expect("tempdir");
    let path = dir.path().join("box_structural.inp");

    write_inp(&fixture.input(), &path).expect("deck export");
    let deck = std::fs::read_to_string(&path).expect("deck file");

    // Acceptance criterion (3): the deck parses back with node/element
    // counts matching the mesh.
    assert_eq!(
        count_section(&deck, "*NODE", "*ELEMENT"),
        45,
        "*NODE data lines (2×1×1 box)"
    );
    assert_eq!(
        count_section(&deck, "*ELEMENT", "*NSET"),
        12,
        "*ELEMENT data lines (2×1×1 box)"
    );

    // 1-based ids in mesh order.
    let first_node = deck
        .lines()
        .skip_while(|l| !l.starts_with("*NODE"))
        .nth(1)
        .expect("first node line");
    assert!(
        first_node.starts_with("1, "),
        "nodes are 1-based: {first_node}"
    );
    let first_element = deck
        .lines()
        .skip_while(|l| !l.starts_with("*ELEMENT"))
        .nth(1)
        .expect("first element line");
    assert!(
        first_element.starts_with("1, "),
        "elements are 1-based: {first_element}"
    );
}

#[test]
fn fixture_deck_carries_the_expected_blocks() {
    let fixture = Fixture::new();
    let dir = tempfile::tempdir().expect("tempdir");
    let path = dir.path().join("box_structural.inp");
    write_inp(&fixture.input(), &path).expect("deck export");
    let deck = std::fs::read_to_string(&path).expect("deck file");

    // Element type and sets.
    assert!(deck.contains("*ELEMENT, TYPE=C3D10, ELSET=Eall"));
    assert!(deck.contains("*NSET, NSET=clamp"));
    assert!(deck.contains("*NSET, NSET=pins"));
    assert!(deck.contains("*ELSET, ELSET=steel"));

    // Material and section.
    assert!(deck.contains("*MATERIAL, NAME=steel"));
    assert!(deck.contains("*ELASTIC, TYPE=ISO"));
    assert!(
        deck.contains("210000000000.0, 0.3"),
        "E, ν data line: {deck}"
    );
    assert!(deck.contains("*DENSITY"));
    assert!(deck.contains("7850.0"));
    assert!(deck.contains("*SOLID SECTION, ELSET=steel, MATERIAL=steel"));

    // BCs: fixed = DOFs 1–3, pinned z = DOF 3 only.
    assert!(deck.contains("*BOUNDARY"));
    assert!(deck.contains("clamp, 1, 3"));
    assert!(deck.contains("pins, 3, 3"));

    // Loads: pressure per element face (S# = local face + 1), GRAV with a
    // normalized direction, CLOAD per node.
    assert!(deck.contains("*DLOAD"));
    assert!(deck.contains("Eall, GRAV, 9.80665, 0.0, 0.0, -1.0"));
    assert!(
        deck.contains(", P"),
        "pressure lines use the P<face> labels"
    );
    assert!(deck.contains("*CLOAD"));

    // Step and output requests for the M2-20 parser.
    assert!(deck.contains("*STEP"));
    assert!(deck.contains("*STATIC"));
    assert!(deck.contains("*NODE FILE"));
    assert!(deck.contains("*EL FILE"));
    assert!(deck.contains("*NODE PRINT, NSET=Nall"));
    assert!(deck.contains("*EL PRINT, ELSET=Eall"));
    assert!(deck.contains("*NODE PRINT, NSET=clamp"));
    assert!(deck.contains("RF"));
    assert!(deck.trim_end().ends_with("*END STEP"));
}

#[test]
fn write_inp_rejects_an_unknown_group_with_the_case_path() {
    let fixture = Fixture::new();
    // Point bc[0] at a typo'd group name.
    let mut case = fixture.case.clone();
    case.bcs[0] = fema_core::case::BcSpec::Fixed {
        group: "clmap".to_owned(),
    };
    let mesh = fixture.mesh.clone();
    let groups = resolve_groups(&mesh, &case.groups).expect("groups");
    let materials =
        resolve_materials(&case, &mesh, &groups, &MaterialLibrary::empty()).expect("materials");
    let input = FemInput::new(&case, &mesh, &groups, &materials);

    let dir = tempfile::tempdir().expect("tempdir");
    let err = write_inp(&input, &dir.path().join("job.inp")).expect_err("unknown group");
    let msg = err.to_string();
    assert!(
        msg.contains("bc[0].group") && msg.contains("did you mean 'clamp'?"),
        "unexpected: {msg}"
    );
    assert!(matches!(err, CalculixError::UnknownGroup { .. }), "{err:?}");
}

#[test]
fn deck_is_stable_across_two_writes() {
    let fixture = Fixture::new();
    let dir = tempfile::tempdir().expect("tempdir");
    let a = dir.path().join("a.inp");
    let b = dir.path().join("b.inp");
    write_inp(&fixture.input(), &a).expect("deck a");
    write_inp(&fixture.input(), &b).expect("deck b");
    let da = std::fs::read_to_string(&a).expect("a");
    let db = std::fs::read_to_string(&b).expect("b");
    assert_eq!(da, db, "the deck must not carry timestamps or randomness");
}
