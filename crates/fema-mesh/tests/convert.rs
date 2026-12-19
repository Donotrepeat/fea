//! MSH → Mesh conversion acceptance tests — task M1-25 (contracts §8.3).
//!
//! * The hand-written `fixtures/one_tet10.msh` (same file as fema-geometry's
//!   M1-20 fixture) converts to 1 tet whose nodes 8/9 are swapped relative to
//!   the Gmsh file order (contracts §2.1) and 4 linked tris.
//! * Round trip: testkit box → `write_msh_tet10` → `mesh_from_msh` →
//!   `normalize` → same node coordinates and connectivity as the original.
//! * First-order-only (Tet4 / tri3) files are rejected with `FirstOrder`;
//!   files without volume elements with `Empty`; unreferenced nodes are
//!   pruned and renumbered.

use std::collections::HashSet;

use fema_core::ids::{EntityTag, NodeIdx, Vec3};
use fema_core::mesh::Mesh;
use fema_geometry::msh::{
    MshElementBlock, MshFile, element_type, parse_msh, read_msh, write_msh_tet10,
};
use fema_testkit::box_mesh::{BoxMeshSpec, box_mesh};
use tempfile::TempDir;

use fema_mesh::MeshGenError;
use fema_mesh::mesh_from_msh;

/// The hand-written reference file: 10 nodes, 4 tri6 surface blocks and one
/// tet10 volume block, all in Gmsh node order (Gmsh nodes 8↔9 swapped
/// relative to our internal order, contracts §2.1).
const ONE_TET10: &str = include_str!("fixtures/one_tet10.msh");

/// Builds one element block with sequential element tags.
fn block(
    entity_dim: u8,
    entity_tag: i32,
    element_type_id: u32,
    nodes_per: usize,
    connectivity: &[usize],
) -> MshElementBlock {
    let n_elements = connectivity.len() / nodes_per;
    MshElementBlock {
        entity_dim,
        entity_tag,
        element_type: element_type_id,
        element_tags: (1..=n_elements as u64).collect(),
        connectivity: connectivity.to_vec(),
    }
}

/// A minimal `MshFile` with `nodes` tagged 1..=n.
fn msh_with(nodes: &[Vec3], blocks: Vec<MshElementBlock>) -> MshFile {
    MshFile {
        nodes: nodes.to_vec(),
        node_tags: (1..=nodes.len() as u64).collect(),
        blocks,
        ..MshFile::default()
    }
}

// ---------------------------------------------------- one_tet10 fixture ---

#[test]
fn one_tet10_converts_with_swapped_nodes_and_four_tris() {
    let file = parse_msh(ONE_TET10).expect("the fixture parses");

    let mut mesh = mesh_from_msh(&file).expect("the fixture converts");

    // 1 tet: the file lists Gmsh order (tags 1..8, 10, 9 → indices
    // 0..8, 9, 8); the fema permutation swaps the last two mid-edge nodes
    // back, so nodes 8/9 are swapped relative to the file (contracts §2.1).
    assert_eq!(mesh.n_tets(), 1);
    assert_eq!(mesh.tets[0], [0, 1, 2, 3, 4, 5, 6, 7, 8, 9]);
    assert_eq!(mesh.tet_volume, vec![1]);
    assert_eq!(mesh.n_nodes(), 10, "all 10 nodes are referenced");
    assert_eq!(mesh.nodes[0], [0.0, 0.0, 0.0]);
    assert_eq!(mesh.nodes[9], [0.0, 0.5, 0.5], "mid(2,3)");

    // The 4 tri6 blocks become 4 tris with their surface entity tags
    // 1..4 ("x=0 face", "y=0 face", "sloped face", "z=0 face").
    assert_eq!(mesh.tris.len(), 4);
    assert_eq!(mesh.tri_face, vec![1, 2, 3, 4]);
    assert!(mesh.lines.is_empty() && mesh.points.is_empty());

    // All 4 tris link to tet faces (mid-node sets match, contracts §2.2).
    mesh.normalize().expect("the fixture mesh normalizes");
    assert_eq!(mesh.tri_parent.len(), 4, "all four tris are linked");
    mesh.validate().expect("the fixture mesh validates");
}

// ---------------------------------------------------------- round trip ---

/// Sorted `(node coordinates, entity tag)` pairs of every element, the
/// round-trip comparison key: identical coordinates (in element order, which
/// also pins the orientation) and identical tags.
fn element_keys<const N: usize>(
    mesh: &Mesh,
    elems: &[[NodeIdx; N]],
    tags: &[EntityTag],
) -> Vec<([Vec3; N], EntityTag)> {
    let mut keys: Vec<([Vec3; N], EntityTag)> = elems
        .iter()
        .zip(tags)
        .map(|(elem, tag)| (elem.map(|n| mesh.nodes[n as usize]), *tag))
        .collect();
    keys.sort_by(|a, b| {
        for (pa, pb) in a.0.iter().zip(b.0.iter()) {
            for axis in 0..3 {
                // `f64` has no `Ord`; `total_cmp` gives the total order
                // needed for a deterministic sort key.
                let ord = pa[axis].total_cmp(&pb[axis]);
                if ord != std::cmp::Ordering::Equal {
                    return ord;
                }
            }
        }
        a.1.cmp(&b.1)
    });
    keys
}

/// Same key type for the one-node point elements.
fn point_keys(mesh: &Mesh) -> Vec<(Vec3, EntityTag)> {
    let mut keys: Vec<(Vec3, EntityTag)> = mesh
        .points
        .iter()
        .zip(&mesh.point_vertex)
        .map(|(&node, &vertex)| (mesh.nodes[node as usize], vertex))
        .collect();
    keys.sort_by(|a, b| {
        for (ca, cb) in a.0.iter().zip(b.0.iter()) {
            let ord = ca.total_cmp(cb);
            if ord != std::cmp::Ordering::Equal {
                return ord;
            }
        }
        a.1.cmp(&b.1)
    });
    keys
}

#[test]
fn box_mesh_round_trips_through_msh() {
    let original = box_mesh(&BoxMeshSpec {
        min: [0.0, 0.0, 0.0],
        max: [0.02, 0.02, 0.02],
        divisions: [1, 1, 1],
    });

    let dir = TempDir::new().expect("tempdir");
    let path = dir.path().join("box.msh");
    write_msh_tet10(&original, &path).expect("the box mesh writes");

    let msh = read_msh(&path).expect("the written file parses");
    let mut converted = mesh_from_msh(&msh).expect("the written file converts");
    converted
        .normalize()
        .expect("the converted mesh normalizes");

    // Same node coordinates: the writer groups nodes per owning entity, so
    // the read-back node *order* differs; the set must match the nodes the
    // original elements reference (the box's centre node is referenced by no
    // element and is pruned).
    let referenced: HashSet<usize> = original
        .tets
        .iter()
        .flatten()
        .chain(original.tris.iter().flatten())
        .chain(original.lines.iter().flatten())
        .copied()
        .chain(original.points.iter().copied())
        .map(|n| n as usize)
        .collect();
    assert_eq!(
        converted.n_nodes(),
        referenced.len(),
        "unreferenced nodes are pruned, referenced ones stay"
    );
    for position in &converted.nodes {
        assert!(
            original.nodes.contains(position),
            "converted node {position:?} must exist in the original mesh"
        );
    }

    // Same connectivity and tags (compared through node coordinates, sorted;
    // element order is preserved for tets but the writer regroups tris/lines
    // by entity tag, so element order is not pinned).
    assert_eq!(
        element_keys(&converted, &converted.tets, &converted.tet_volume),
        element_keys(&original, &original.tets, &original.tet_volume),
        "tets must survive the round trip"
    );
    assert_eq!(
        element_keys(&converted, &converted.tris, &converted.tri_face),
        element_keys(&original, &original.tris, &original.tri_face),
        "tris must survive the round trip"
    );
    assert_eq!(
        element_keys(&converted, &converted.lines, &converted.line_curve),
        element_keys(&original, &original.lines, &original.line_curve),
        "lines must survive the round trip"
    );
    assert_eq!(
        point_keys(&converted),
        point_keys(&original),
        "points must survive the round trip"
    );

    // normalize() linked every boundary triangle on both sides.
    assert_eq!(converted.tri_parent.len(), converted.tris.len());
    assert!(converted.validate().is_ok());
}

// -------------------------------------------------------- error paths ---

#[test]
fn tet4_only_is_first_order_error() {
    let msh = msh_with(
        &[
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
        ],
        vec![block(3, 1, element_type::TET4, 4, &[0, 1, 2, 3])],
    );

    let err = mesh_from_msh(&msh).expect_err("Tet4-only must be rejected");
    assert!(matches!(err, MeshGenError::FirstOrder), "{err}");
    assert!(
        err.to_string().contains("first-order"),
        "the message must say what is wrong: {err}"
    );
}

#[test]
fn tri3_only_is_first_order_error() {
    let msh = msh_with(
        &[[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
        vec![block(2, 1, element_type::TRI3, 3, &[0, 1, 2])],
    );

    let err = mesh_from_msh(&msh).expect_err("tri3-only must be rejected");
    assert!(matches!(err, MeshGenError::FirstOrder), "{err}");
}

#[test]
fn no_tets_is_empty_error() {
    // A file with nodes and a point element but no volume element.
    let msh = msh_with(
        &[[0.0, 0.0, 0.0]],
        vec![block(0, 1, element_type::POINT, 1, &[0])],
    );

    let err = mesh_from_msh(&msh).expect_err("no volume elements must be rejected");
    assert!(matches!(err, MeshGenError::Empty), "{err}");
    assert!(
        err.to_string().contains("no volume elements"),
        "the message must say what is wrong: {err}"
    );
}

#[test]
fn first_order_blocks_alongside_tet10_are_skipped() {
    // A Tet4 block next to a proper Tet10 block: the Tet4 is skipped with a
    // warning (the mesh is quadratic), the Tet10 converts.
    let nodes: Vec<Vec3> = vec![
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
        [0.5, 0.0, 0.0],
        [0.5, 0.5, 0.0],
        [0.0, 0.5, 0.0],
        [0.0, 0.0, 0.5],
        [0.5, 0.0, 0.5],
        [0.0, 0.5, 0.5],
    ];
    let msh = msh_with(
        &nodes,
        vec![
            block(3, 1, element_type::TET4, 4, &[0, 1, 2, 3]),
            // Gmsh Tet10 order for the reference tet: corners 0..3, mids
            // 4..9 with gmsh nodes 8/9 = our 9/8 → indices 0..8, 9, 8.
            block(
                3,
                1,
                element_type::TET10,
                10,
                &(0..8).chain([9, 8]).collect::<Vec<_>>(),
            ),
        ],
    );

    let mesh = mesh_from_msh(&msh).expect("the Tet10 block converts");
    assert_eq!(mesh.n_tets(), 1, "the Tet4 block is skipped");
    assert_eq!(mesh.tets[0], [0, 1, 2, 3, 4, 5, 6, 7, 8, 9]);
}

#[test]
fn unreferenced_nodes_are_pruned_and_renumbered() {
    // 12 nodes, of which the first two are referenced by no element: they
    // must disappear and the remaining ones renumber to 0..9.
    let nodes: Vec<Vec3> = (0..12).map(|i| [i as f64, 0.0, 0.0]).collect();
    let msh = msh_with(
        &nodes,
        vec![
            block(0, 1, element_type::POINT, 1, &[5]),
            // The tet uses old nodes 2..11 (fema slots 0..9 in internal
            // order); Gmsh order swaps the last two mid-edge nodes, so the
            // file lists … old 11, old 10 in slots 8/9.
            block(
                3,
                2,
                element_type::TET10,
                10,
                &[2, 3, 4, 5, 6, 7, 8, 9, 11, 10],
            ),
        ],
    );

    let mesh = mesh_from_msh(&msh).expect("converts");
    assert_eq!(mesh.n_nodes(), 10, "nodes 0 and 1 are pruned");
    assert_eq!(mesh.nodes, &nodes[2..], "remaining nodes keep file order");
    // Old indices 2..11 renumber to 0..9; the gmsh-order swap is undone, so
    // the internal order is exactly the ascending old-index order.
    assert_eq!(mesh.tets[0], [0, 1, 2, 3, 4, 5, 6, 7, 8, 9]);
    assert_eq!(mesh.tet_volume, vec![2]);
    assert_eq!(mesh.points, vec![3], "the point node renumbers too");
    assert_eq!(mesh.point_vertex, vec![1]);
}

#[test]
fn malformed_block_shape_is_rejected() {
    // 11 node indices in a Tet10 block: not a multiple of 10.
    let nodes: Vec<Vec3> = (0..11).map(|i| [i as f64, 0.0, 0.0]).collect();
    let msh = msh_with(
        &nodes,
        vec![block(
            3,
            1,
            element_type::TET10,
            10,
            &(0..11).collect::<Vec<_>>(),
        )],
    );

    let err = mesh_from_msh(&msh).expect_err("a ragged block must be rejected");
    assert!(matches!(err, MeshGenError::Mesh(_)), "{err}");
    assert!(
        err.to_string().contains("multiple of 10"),
        "the message must name the block shape: {err}"
    );
}
