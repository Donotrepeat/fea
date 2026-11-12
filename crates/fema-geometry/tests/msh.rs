//! MSH 4.1 parse / write acceptance tests (task M1-20, contracts §8.1).
//!
//! The hand-written `fixtures/one_tet10.msh` file holds the reference tet:
//! node 0 at (0,0,0), 1 at (1,0,0), 2 at (0,1,0), 3 at (0,0,1), with the six
//! mid-edge nodes in internal order. The Gmsh Tet10 element row therefore
//! lists tags `1 … 8 10 9` (Gmsh nodes 8↔9 are swapped, contracts §2.1).

use std::collections::BTreeMap;

use fema_core::ids::EntityTag;
use fema_core::mesh::Mesh;
use fema_core::topology::GMSH_TET10_TO_FEMA;
use fema_testkit::box_mesh::{BoxMeshSpec, box_mesh};
use tempfile::TempDir;

use fema_geometry::msh::{
    MshError, MshFile, element_type, nodes_per_element, parse_msh, read_msh, write_msh_tet10,
};

/// The hand-written reference file: 10 nodes, 4 tri6 surface blocks and one
/// tet10 volume block, all in Gmsh node order.
const ONE_TET10: &str = include_str!("fixtures/one_tet10.msh");

/// Reads the hand-written fixture.
fn one_tet10() -> MshFile {
    parse_msh(ONE_TET10).expect("the fixture parses")
}

#[test]
fn fixture_has_ten_nodes_with_correct_positions() {
    let file = one_tet10();
    assert_eq!(file.nodes.len(), 10);
    assert_eq!(file.node_tags, (1..=10).collect::<Vec<_>>());

    let position = |tag: u64| file.nodes[(tag - 1) as usize];
    assert_eq!(position(1), [0.0, 0.0, 0.0]);
    assert_eq!(position(2), [1.0, 0.0, 0.0]);
    assert_eq!(position(3), [0.0, 1.0, 0.0]);
    assert_eq!(position(4), [0.0, 0.0, 1.0]);
    assert_eq!(position(5), [0.5, 0.0, 0.0]); // mid of corner 0–1
    assert_eq!(position(6), [0.5, 0.5, 0.0]); // mid of corner 1–2
    assert_eq!(position(8), [0.0, 0.0, 0.5]); // mid of corner 0–3
    assert_eq!(position(10), [0.0, 0.5, 0.5]); // mid of corner 2–3
}

#[test]
fn fixture_has_five_blocks_with_expected_connectivity() {
    let file = one_tet10();

    assert_eq!(file.blocks.len(), 5);
    let (tri_blocks, tet_blocks): (Vec<_>, Vec<_>) = file
        .blocks
        .iter()
        .partition(|b| b.element_type == element_type::TRI6);
    assert_eq!(tri_blocks.len(), 4);
    assert_eq!(tet_blocks.len(), 1);

    for (i, block) in tri_blocks.iter().enumerate() {
        assert_eq!(block.entity_dim, 2);
        assert_eq!(block.entity_tag, (i + 1) as i32);
        assert_eq!(block.element_tags, vec![u64::try_from(i).unwrap_or(0) + 1]);
        assert_eq!(block.connectivity.len(), 6);
    }
    // Surface entity 3 ("sloped face") tri6: tags 2 3 4 / 6 10 9 → indices
    // 1 2 3 / 5 9 8. Mid-edge ordering equals ours (contracts §2.1).
    assert_eq!(tri_blocks[2].connectivity, vec![1, 2, 3, 5, 9, 8]);
    // Surface entity 2 ("y=0 face") tri6: tags 1 2 4 5 9 8 → indices
    // 0 1 3 4 8 7.
    assert_eq!(tri_blocks[1].connectivity, vec![0, 1, 3, 4, 8, 7]);

    let tet = &tet_blocks[0];
    assert_eq!(tet.entity_dim, 3);
    assert_eq!(tet.entity_tag, 1);
    assert_eq!(tet.element_tags, vec![5]);
    // Gmsh Tet10 order: indices 0..8, then Gmsh position 8 = our node 9 and
    // position 9 = our node 8 (tags 10 and 9).
    assert_eq!(
        tet.connectivity,
        (0..8).chain([9, 8]).collect::<Vec<usize>>()
    );
}

#[test]
fn fixture_stores_entities_and_physical_names() {
    let file = one_tet10();

    assert!(file.entities.points.is_empty());
    assert!(file.entities.curves.is_empty());
    assert_eq!(
        file.entities.surfaces,
        [(1, vec![]), (2, vec![]), (3, vec![]), (4, vec![])]
    );
    // The volume bounds all four surface tags, positive (orientation given).
    assert_eq!(file.entities.volumes, [(1, vec![1, 2, 3, 4])]);

    assert_eq!(
        file.physical_names,
        vec![
            (3_u8, 1_i32, "volume".to_owned()),
            (2_u8, 1_i32, "x=0 face".to_owned()),
            (2_u8, 2_i32, "y=0 face".to_owned()),
            (2_u8, 3_i32, "sloped face".to_owned()),
            (2_u8, 4_i32, "z=0 face".to_owned()),
        ]
    );
}

#[test]
fn binary_and_foreign_versions_are_rejected() {
    let binary = "$MeshFormat\n4.1 1 8\n$EndMeshFormat\n";
    assert!(matches!(
        parse_msh(binary).expect_err("binary must be rejected"),
        MshError::BinaryNotSupported
    ));

    let old = "$MeshFormat\n4.0 0 8\n$EndMeshFormat\n";
    assert!(
        matches!(
            parse_msh(old).expect_err("only 4.1 is supported"),
            MshError::UnsupportedVersion { version } if version == "4.0"
        ),
        "the error must name the offending version"
    );
}

#[test]
fn read_msh_loads_the_fixture() {
    let dir = TempDir::new().expect("tempdir");
    let path = dir.path().join("one_tet10.msh");
    std::fs::write(&path, ONE_TET10).expect("write fixture");

    let from_disk = read_msh(&path).expect("read_msh succeeds");
    assert_eq!(from_disk, one_tet10());

    let missing = dir.path().join("missing.msh");
    assert!(read_msh(&missing).is_err(), "missing files error out");
}

#[test]
fn nodes_per_element_is_known_for_stored_types() {
    assert_eq!(nodes_per_element(element_type::POINT), Some(1));
    assert_eq!(nodes_per_element(element_type::LINE2), Some(2));
    assert_eq!(nodes_per_element(element_type::TRI3), Some(3));
    assert_eq!(nodes_per_element(element_type::TET4), Some(4));
    assert_eq!(nodes_per_element(element_type::LINE3), Some(3));
    assert_eq!(nodes_per_element(element_type::TRI6), Some(6));
    assert_eq!(nodes_per_element(element_type::TET10), Some(10));
    assert_eq!(nodes_per_element(999), None);
}

/// Per `(dimension, entity tag, element type)` element counts of a parsed file.
fn element_counts(file: &MshFile) -> BTreeMap<(u8, i32, u32), usize> {
    let mut counts = BTreeMap::new();
    for block in &file.blocks {
        *counts
            .entry((block.entity_dim, block.entity_tag, block.element_type))
            .or_default() += block.element_tags.len();
    }
    counts
}

/// The counts the writer must produce for `mesh`: elements grouped by their
/// entity tag everywhere (tet10 tets, tri6 tris, line3 lines, point points).
fn expected_counts(mesh: &Mesh) -> BTreeMap<(u8, i32, u32), usize> {
    let mut counts = BTreeMap::new();
    let bump = |counts: &mut BTreeMap<(u8, i32, u32), usize>, dim: u8, tag: EntityTag, ty: u32| {
        *counts
            .entry((dim, i32::try_from(tag).unwrap_or(0), ty))
            .or_default() += 1;
    };
    for &tag in &mesh.point_vertex {
        bump(&mut counts, 0, tag, element_type::POINT);
    }
    for &tag in &mesh.line_curve {
        bump(&mut counts, 1, tag, element_type::LINE3);
    }
    for &tag in &mesh.tri_face {
        bump(&mut counts, 2, tag, element_type::TRI6);
    }
    for &tag in &mesh.tet_volume {
        bump(&mut counts, 3, tag, element_type::TET10);
    }
    counts
}

/// A small box mesh: 1×1×1 cells → 27 nodes, 6 tets, 12 boundary tris.
fn small_box() -> Mesh {
    box_mesh(&BoxMeshSpec {
        min: [0.0, 0.0, 0.0],
        max: [1.0, 1.0, 1.0],
        divisions: [1, 1, 1],
    })
}

#[test]
fn box_mesh_round_trips_through_the_writer() {
    let mesh = small_box();
    let dir = TempDir::new().expect("tempdir");
    let path = dir.path().join("box.msh");

    write_msh_tet10(&mesh, &path).expect("the writer succeeds");
    let parsed = read_msh(&path).expect("the written file parses back");

    assert_eq!(parsed.nodes.len(), mesh.nodes.len(), "same node count");
    let expected_tags: Vec<u64> = (1..=u64::try_from(mesh.nodes.len()).unwrap_or(0)).collect();
    assert_eq!(parsed.node_tags, expected_tags, "node tags are 1..N");
    assert_eq!(
        element_counts(&parsed),
        expected_counts(&mesh),
        "same number of point/line/tri/tet elements per entity tag"
    );
}

#[test]
fn writer_converts_tet10_back_to_gmsh_order() {
    let mesh = box_mesh(&BoxMeshSpec {
        min: [0.0, 0.0, 0.0],
        max: [1.0, 1.0, 1.0],
        divisions: [1, 2, 1],
    });
    let dir = TempDir::new().expect("tempdir");
    let path = dir.path().join("box.msh");
    write_msh_tet10(&mesh, &path).expect("write");

    let parsed = read_msh(&path).expect("parse back");
    let tet_blocks: Vec<_> = parsed
        .blocks
        .iter()
        .filter(|b| b.element_type == element_type::TET10)
        .collect();
    assert_eq!(tet_blocks.len(), 1, "one volume tag → one tet10 block");
    let connectivity = &tet_blocks[0].connectivity;
    assert_eq!(connectivity.len(), 10 * mesh.tets.len());

    for (e, tet) in mesh.tets.iter().enumerate() {
        let row = &connectivity[e * 10..(e + 1) * 10];
        let written_tag = |slot: usize| u64::try_from(row[slot] + 1).unwrap_or(0);
        // Position 8 carries our node 9 and position 9 our node 8
        // (contracts §2.1); all other slots are identity.
        for (slot, &fem_slot) in GMSH_TET10_TO_FEMA.iter().enumerate() {
            assert_eq!(
                written_tag(slot),
                u64::from(tet[fem_slot]) + 1,
                "tet {e} slot {slot} must be our node {}",
                tet[fem_slot]
            );
        }
    }
}
