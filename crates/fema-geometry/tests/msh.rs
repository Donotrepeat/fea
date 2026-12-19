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
    let mut written_tags = parsed.node_tags.clone();
    written_tags.sort_unstable();
    assert_eq!(
        written_tags, expected_tags,
        "the node tags are 1..N (their order follows the entity blocks)"
    );
    assert_eq!(
        element_counts(&parsed),
        expected_counts(&mesh),
        "same number of point/line/tri/tet elements per entity tag"
    );
}

/// Two-volume mesh: each volume's `$Entities` line lists only the faces that
/// actually bound it (from the tri→tet linkage), not every face tag —
/// otherwise `model_from_msh` would report every face adjacent to every
/// volume.
#[test]
fn writer_lists_only_the_faces_bounding_each_volume() {
    // Split a 2×1×1 box into two volumes at x = 0.5 by relabelling
    // `tet_volume` by tet centroid.
    let mut mesh = box_mesh(&BoxMeshSpec {
        min: [0.0, 0.0, 0.0],
        max: [1.0, 1.0, 1.0],
        divisions: [2, 1, 1],
    });
    for (i, tet) in mesh.tets.iter().enumerate() {
        let centroid_x = tet.iter().map(|&n| mesh.nodes[n as usize][0]).sum::<f64>() / 10.0;
        mesh.tet_volume[i] = if centroid_x < 0.5 { 1 } else { 2 };
    }
    // Face classification by tri centroid x: the x=0 face belongs to the
    // left volume only, the x=1 face to the right volume only, the four
    // side faces to both.
    let face_tags = mesh.face_tags();
    let face_x = |tag: EntityTag| {
        let xs: Vec<f64> = mesh
            .tris
            .iter()
            .zip(&mesh.tri_face)
            .filter(|&(_, t)| *t == tag)
            .flat_map(|(tri, _)| tri.iter().map(|&n| mesh.nodes[n as usize][0]))
            .collect::<Vec<f64>>();
        xs.iter().sum::<f64>() / xs.len() as f64
    };
    let left_face = face_tags
        .iter()
        .copied()
        .find(|&t| face_x(t) < 0.1)
        .unwrap();
    let right_face = face_tags
        .iter()
        .copied()
        .find(|&t| face_x(t) > 0.9)
        .unwrap();

    let dir = TempDir::new().expect("tempdir");
    let path = dir.path().join("two-volumes.msh");
    write_msh_tet10(&mesh, &path).expect("the writer succeeds");
    let text = std::fs::read_to_string(&path).expect("read back");

    // Volume lines are the last two lines of the $Entities body.
    let body = text
        .split("$Entities")
        .nth(1)
        .expect("$Entities section")
        .split("$EndEntities")
        .next()
        .expect("section end");
    let lines: Vec<&str> = body
        .lines()
        .map(str::trim)
        .filter(|l| !l.is_empty())
        .collect();
    let volume_lines: Vec<(EntityTag, Vec<EntityTag>)> = lines[lines.len() - 2..]
        .iter()
        .map(|line| {
            let fields: Vec<&str> = line.split_whitespace().collect();
            let tag: EntityTag = fields[0].parse().expect("volume tag");
            // [tag, 6 bbox numbers, "0", count, tags…]
            let faces: Vec<EntityTag> = fields[9..]
                .iter()
                .map(|f| f.parse().expect("face tag"))
                .collect();
            assert_eq!(
                fields[8].parse::<usize>().expect("face count"),
                faces.len(),
                "the declared face count matches the listed tags"
            );
            (tag, faces)
        })
        .collect();
    assert_eq!(volume_lines.len(), 2, "two volume entities");

    let volume_one = volume_lines
        .iter()
        .find(|(tag, _)| *tag == 1)
        .expect("volume 1 line");
    let volume_two = volume_lines
        .iter()
        .find(|(tag, _)| *tag == 2)
        .expect("volume 2 line");
    assert!(
        volume_one.1.contains(&left_face) && !volume_one.1.contains(&right_face),
        "volume 1 must list the x=0 face and not the x=1 face"
    );
    assert!(
        volume_two.1.contains(&right_face) && !volume_two.1.contains(&left_face),
        "volume 2 must list the x=1 face and not the x=0 face"
    );
    let side_tags: Vec<EntityTag> = face_tags
        .iter()
        .copied()
        .filter(|&t| t != left_face && t != right_face)
        .collect();
    for side in side_tags {
        assert!(volume_one.1.contains(&side) && volume_two.1.contains(&side));
    }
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

/// The `$Nodes` block headers of an MSH file: `(dimension, entity tag, node
/// count)` per block.
///
/// A block consists of its header line, one line per node tag and one line
/// per node coordinate; the helper skips the latter.
fn node_blocks(text: &str) -> Vec<(u8, i32, usize)> {
    let mut lines = text.lines().skip_while(|line| line.trim() != "$Nodes");
    lines.next();
    let header = lines.next().expect("a $Nodes header line");
    let n_blocks: usize = header
        .split_ascii_whitespace()
        .next()
        .expect("the block count")
        .parse()
        .expect("a numeric block count");
    let mut blocks = Vec::with_capacity(n_blocks);
    for _ in 0..n_blocks {
        let parts: Vec<&str> = lines
            .next()
            .expect("a node block header")
            .split_ascii_whitespace()
            .collect();
        let count: usize = parts[3].parse().expect("a numeric node count");
        // The node tags and the node coordinates follow the header.
        for _ in 0..2 * count {
            lines.next();
        }
        blocks.push((
            parts[0].parse().expect("a numeric dimension"),
            parts[1].parse().expect("a numeric entity tag"),
            count,
        ));
    }
    blocks
}

/// A box mesh without any volume elements: only the boundary triangles.
fn surface_only_mesh() -> Mesh {
    let mesh = small_box();
    Mesh {
        nodes: mesh.nodes,
        tris: mesh.tris,
        tri_face: mesh.tri_face,
        ..Mesh::default()
    }
}

#[test]
fn a_surface_only_mesh_never_uses_the_reserved_entity_tag_zero() {
    let mesh = surface_only_mesh();
    let dir = TempDir::new().expect("tempdir");
    let path = dir.path().join("surface.msh");

    write_msh_tet10(&mesh, &path).expect("the writer succeeds");
    let text = std::fs::read_to_string(&path).expect("read the written file");

    let blocks = node_blocks(&text);
    assert!(!blocks.is_empty(), "the nodes are written in blocks");
    for (dim, tag, count) in &blocks {
        assert_ne!(*tag, 0, "the entity tag 0 is reserved in MSH 4.1");
        assert_eq!(*dim, 2, "a surface-only mesh owns its nodes on surfaces");
        assert!(*count > 0, "a node block is never empty");
    }

    let parsed = read_msh(&path).expect("the written file parses back");
    assert_eq!(parsed.nodes.len(), mesh.nodes.len(), "same node count");
}

#[test]
fn a_multi_volume_mesh_spreads_its_nodes_over_the_volumes() {
    let mut mesh = box_mesh(&BoxMeshSpec {
        min: [0.0, 0.0, 0.0],
        max: [2.0, 1.0, 1.0],
        divisions: [2, 1, 1],
    });
    // The second cell becomes a volume of its own.
    let half = mesh.tets.len() / 2;
    for tag in mesh.tet_volume.iter_mut().skip(half) {
        *tag = 2;
    }

    let dir = TempDir::new().expect("tempdir");
    let path = dir.path().join("two_volumes.msh");
    write_msh_tet10(&mesh, &path).expect("the writer succeeds");
    let text = std::fs::read_to_string(&path).expect("read the written file");

    let blocks = node_blocks(&text);
    let volumes: Vec<_> = blocks.iter().filter(|(dim, _, _)| *dim == 3).collect();
    assert_eq!(volumes.len(), 2, "one node block per volume");
    let mut tags: Vec<i32> = volumes.iter().map(|(_, tag, _)| *tag).collect();
    tags.sort_unstable();
    assert_eq!(
        tags,
        vec![1, 2],
        "the blocks sit on the two volume entities"
    );
    for (_, _, count) in &volumes {
        assert!(*count > 0, "both volumes own nodes");
    }
    let total: usize = blocks.iter().map(|(_, _, count)| count).sum();
    assert_eq!(total, mesh.nodes.len(), "every node is written once");

    let parsed = read_msh(&path).expect("the written file parses back");
    assert_eq!(parsed.nodes.len(), mesh.nodes.len(), "same node count");
}

#[test]
fn a_huge_element_count_is_an_error_and_not_a_panic() {
    let text = concat!(
        "$MeshFormat\n4.1 0 8\n$EndMeshFormat\n",
        "$Nodes\n1 1 1 1\n3 1 0 1\n1\n0 0 0\n$EndNodes\n",
        "$Elements\n2 1 1 1\n",
        "3 1 15 1\n1 1\n",
        "3 1 15 18446744073709551615\n",
        "$EndElements\n",
    );
    let err = parse_msh(text).expect_err("the element count must not overflow");
    assert!(matches!(err, MshError::Syntax { .. }), "{err:?}");
}

#[test]
fn an_element_type_beyond_u32_is_rejected() {
    let text = concat!(
        "$MeshFormat\n4.1 0 8\n$EndMeshFormat\n",
        "$Nodes\n1 1 1 1\n3 1 0 1\n1\n0 0 0\n$EndNodes\n",
        "$Elements\n1 1 1 1\n3 1 4294967298 1\n1 1\n$EndElements\n",
    );
    let err = parse_msh(text).expect_err("4294967298 must not alias to TRI3");
    assert!(
        matches!(
            err,
            MshError::UnknownElementType {
                element_type: 4_294_967_298,
                ..
            }
        ),
        "{err:?}"
    );
}

#[test]
fn a_point_entity_has_no_parametric_coordinates() {
    let text = concat!(
        "$MeshFormat\n4.1 0 8\n$EndMeshFormat\n",
        "$Nodes\n1 1 1 1\n0 1 1 1\n1\n0 0 0\n$EndNodes\n",
        "$Elements\n0 0 1 0\n$EndElements\n",
    );
    let file = parse_msh(text).expect("a dim-0 parametric node block parses");
    assert_eq!(file.nodes, vec![[0.0, 0.0, 0.0]]);
    assert_eq!(file.node_tags, vec![1]);
}

#[test]
fn an_empty_file_is_not_an_empty_mesh() {
    let err = parse_msh("").expect_err("an empty file must be rejected");
    assert!(matches!(err, MshError::Syntax { .. }), "{err:?}");
    assert!(
        err.to_string().contains("$MeshFormat"),
        "the error names the missing section: {err}"
    );
}

#[test]
fn a_header_only_file_names_the_missing_sections() {
    let text = "$MeshFormat\n4.1 0 8\n$EndMeshFormat\n";
    let err = parse_msh(text).expect_err("a file without nodes and elements is broken");
    let message = err.to_string();
    assert!(message.contains("$Nodes"), "{message}");
    assert!(message.contains("$Elements"), "{message}");
}

#[test]
fn a_binary_file_is_reported_as_binary_and_not_as_an_io_error() {
    let dir = TempDir::new().expect("tempdir");
    let path = dir.path().join("binary.msh");

    // A header that announces a binary file, followed by bytes that are not
    // valid UTF-8 (as in a real binary MSH file).
    let mut bytes = b"$MeshFormat\n4.1 1 8\n$EndMeshFormat\n".to_vec();
    bytes.extend_from_slice(&[0x00, 0x9f, 0x92, 0x96]);
    std::fs::write(&path, &bytes).expect("write the file");

    let err = read_msh(&path).expect_err("binary files must be rejected");
    assert!(matches!(err, MshError::BinaryNotSupported), "{err:?}");
}

#[test]
fn a_binary_msh_preamble_is_recognised() {
    let dir = TempDir::new().expect("tempdir");
    let path = dir.path().join("binary_preamble.msh");

    // The MSH 4.1 binary preamble: int one; int numTags; char tag[numTags];
    // int fileType; int dataSize.
    let mut bytes = Vec::new();
    bytes.extend_from_slice(&1u32.to_le_bytes());
    bytes.extend_from_slice(&11u32.to_le_bytes());
    bytes.extend_from_slice(b"$MeshFormat");
    bytes.extend_from_slice(&1i32.to_le_bytes());
    bytes.extend_from_slice(&8i32.to_le_bytes());
    bytes.extend_from_slice(&[0x00, 0x9f, 0x92, 0x96]);
    std::fs::write(&path, &bytes).expect("write the file");

    let err = read_msh(&path).expect_err("binary files must be rejected");
    assert!(matches!(err, MshError::BinaryNotSupported), "{err:?}");
}

#[test]
fn read_msh_names_the_file_in_its_errors() {
    let dir = TempDir::new().expect("tempdir");
    let path = dir.path().join("broken.msh");
    std::fs::write(&path, "$MeshFormat\n4.1 0 8\nnot a section\n").expect("write the file");

    let err = read_msh(&path).expect_err("the file is malformed");
    assert!(
        err.to_string().contains(&path.display().to_string()),
        "the error names the file: {err}"
    );
}
