//! MSH to mesh conversion — task M1-25 (contracts §8.3).
//!
//! [`mesh_from_msh`] turns a parsed Gmsh MSH 4.1 file ([`MshFile`], M1-20)
//! into a [`Mesh`]:
//!
//! * type 11 (Tet10) blocks become `tets` with
//!   `fema[i] = gmsh[GMSH_TET10_TO_FEMA[i]]` and `tet_volume = entity_tag`.
//!   The permutation is needed because Gmsh orders the last two mid-edge
//!   nodes differently from us (contracts §2.1: Gmsh node 8 = mid(2,3) and
//!   node 9 = mid(1,3); ours is the reverse);
//! * type 9 (Tri6) → `tris` / `tri_face`, type 8 (Line3) → `lines` /
//!   `line_curve`, type 15 (point) → `points` / `point_vertex`. These element
//!   types share our node order, so the connectivity is copied verbatim;
//! * first-order blocks (Tet4, type 4; tri3, type 2) are skipped with a
//!   warning; if no Tet10 block is present at all the conversion fails with
//!   [`MeshGenError::FirstOrder`] — quadratic Tet10 elements are required
//!   (contracts §2.1, decision D8);
//! * nodes that no element references are removed and the connectivity is
//!   renumbered: gmsh keeps geometry-only nodes in `$Nodes` that the FEM
//!   mesh does not need;
//! * a mesh without any Tet10 fails with [`MeshGenError::Empty`] ("gmsh
//!   produced no volume elements …").
//!
//! The caller runs `normalize()` + `validate()` afterwards (the pipeline in
//! [`crate::mesher`] does both, contracts §8.3): conversion preserves the
//! file's node ordering and element orientation untouched.

use tracing::{info, warn};

use fema_core::ids::{EntityTag, NodeIdx};
use fema_core::mesh::{Mesh, MeshError};
use fema_core::topology::GMSH_TET10_TO_FEMA;
use fema_geometry::msh::{MshFile, element_type};

use crate::error::MeshGenError;

/// Converts a parsed MSH 4.1 file into a [`Mesh`] (contracts §8.3).
///
/// Tet10 connectivity is re-ordered from Gmsh to internal node order
/// (contracts §2.1); Tri6, Line3 and point connectivity is copied verbatim.
/// The volume/face/curve/vertex entity tag of each element is taken from its
/// block's entity tag. Nodes not referenced by any element are dropped and
/// the remaining nodes are renumbered 0..N in file order.
///
/// # Errors
/// * [`MeshGenError::FirstOrder`] when the file has Tet4 or tri3 elements but
///   no Tet10 (a second-order mesh is required, contracts §2.1);
/// * [`MeshGenError::Empty`] when there are no volume elements ("gmsh
///   produced no volume elements …");
/// * [`MeshGenError::Mesh`] when a block's connectivity does not divide into
///   whole elements or references a node outside `$Nodes`.
pub fn mesh_from_msh(msh: &MshFile) -> Result<Mesh, MeshGenError> {
    let mut mesh = Mesh::default();
    let mut has_tet10 = false;
    let mut has_first_order = false;

    for block in &msh.blocks {
        let tag = entity_tag(block.entity_tag);
        match block.element_type {
            element_type::TET10 => {
                has_tet10 = true;
                check_block_shape(block, 10, "Tet10")?;
                for node in block.connectivity.as_chunks::<10>().0 {
                    // Gmsh → internal mid-edge node order (contracts §2.1).
                    mesh.tets.push(std::array::from_fn(|i| {
                        node[GMSH_TET10_TO_FEMA[i]] as NodeIdx
                    }));
                    mesh.tet_volume.push(tag);
                }
            }
            element_type::TRI6 => {
                check_block_shape(block, 6, "Tri6")?;
                for node in block.connectivity.as_chunks::<6>().0 {
                    // Tri6 node order is identical to ours (contracts §2.1).
                    mesh.tris.push(std::array::from_fn(|i| node[i] as NodeIdx));
                    mesh.tri_face.push(tag);
                }
            }
            element_type::LINE3 => {
                check_block_shape(block, 3, "Line3")?;
                for node in block.connectivity.as_chunks::<3>().0 {
                    mesh.lines
                        .push([node[0] as NodeIdx, node[1] as NodeIdx, node[2] as NodeIdx]);
                    mesh.line_curve.push(tag);
                }
            }
            element_type::POINT => {
                for &node in &block.connectivity {
                    mesh.points.push(node as NodeIdx);
                    mesh.point_vertex.push(tag);
                }
            }
            // First-order volume/surface elements cannot be upgraded: Tet10
            // mid-edge nodes carry the geometry curvature and simply do not
            // exist in the file.
            element_type::TET4 | element_type::TRI3 => {
                has_first_order = true;
                warn!(
                    element_type = block.element_type,
                    entity_tag = block.entity_tag,
                    "skipping first-order element block; second-order Tet10 elements are required"
                );
            }
            element_type::LINE2 => {
                warn!(
                    element_type = block.element_type,
                    entity_tag = block.entity_tag,
                    "skipping first-order line element block; Line3 elements are required"
                );
            }
            other => {
                warn!(
                    element_type = other,
                    entity_tag = block.entity_tag,
                    "skipping unexpected MSH element block"
                );
            }
        }
    }

    if has_first_order && !has_tet10 {
        return Err(MeshGenError::FirstOrder);
    }
    if mesh.tets.is_empty() {
        return Err(MeshGenError::Empty);
    }

    check_node_indices(&mesh, msh)?;
    prune_unreferenced_nodes(&mut mesh, msh);

    info!(
        nodes = mesh.n_nodes(),
        tets = mesh.tets.len(),
        tris = mesh.tris.len(),
        lines = mesh.lines.len(),
        points = mesh.points.len(),
        "converted MSH file to FEM mesh"
    );
    Ok(mesh)
}

/// An `MshFile` entity tag as an [`EntityTag`].
///
/// MSH element-block entity tags are positive (contracts §8.1); a
/// non-positive tag cannot be represented as an `EntityTag` and maps to 0,
/// which stays visible as an invalid tag downstream instead of wrapping.
fn entity_tag(tag: i32) -> EntityTag {
    u32::try_from(tag).unwrap_or(0)
}

/// Checks that a block's connectivity divides into whole `nodes_per`-node
/// elements.
///
/// # Errors
/// [`MeshError::Inconsistent`] naming the entity and element type otherwise.
fn check_block_shape(
    block: &fema_geometry::msh::MshElementBlock,
    nodes_per: usize,
    name: &str,
) -> Result<(), MeshGenError> {
    if !block.connectivity.len().is_multiple_of(nodes_per) {
        return Err(MeshError::Inconsistent(format!(
            "{name} element block (entity {}) has {} node indices, which is not a \
             multiple of {nodes_per} nodes per element",
            block.entity_tag,
            block.connectivity.len()
        ))
        .into());
    }
    Ok(())
}

/// Checks that every element node index is inside `$Nodes`.
///
/// The M1-20 parser only produces in-range indices, but `MshFile` is a plain
/// public struct, so a hand-built file must not make the conversion panic.
///
/// # Errors
/// [`MeshError::IndexOutOfRange`] for the first out-of-range index.
fn check_node_indices(mesh: &Mesh, msh: &MshFile) -> Result<(), MeshGenError> {
    let mut nodes = mesh
        .tets
        .iter()
        .flatten()
        .chain(mesh.tris.iter().flatten())
        .chain(mesh.lines.iter().flatten())
        .copied()
        .chain(mesh.points.iter().copied());
    for index in nodes.by_ref() {
        if index as usize >= msh.nodes.len() {
            return Err(MeshError::IndexOutOfRange {
                index,
                n_nodes: msh.nodes.len(),
                what: "msh element",
            }
            .into());
        }
    }
    Ok(())
}

/// Removes nodes that no element references and renumbers the connectivity.
///
/// Gmsh keeps geometry-only nodes in `$Nodes` (e.g. interior grid points of
/// the geometry entities) that the FEM mesh does not use; keeping them would
/// waste DOFs and break the "every node belongs to an element" assumption of
/// the pipeline. Remaining nodes keep their relative file order.
///
/// # Panics
/// Never: [`check_node_indices`] established that every element index is in
/// range before this runs.
fn prune_unreferenced_nodes(mesh: &mut Mesh, msh: &MshFile) {
    let mut used = vec![false; msh.nodes.len()];
    let mut mark = |conn: &[NodeIdx]| {
        for &node in conn {
            used[node as usize] = true;
        }
    };
    for tet in &mesh.tets {
        mark(tet);
    }
    for tri in &mesh.tris {
        mark(tri);
    }
    for line in &mesh.lines {
        mark(line);
    }
    mark(&mesh.points);

    let mut renumber = vec![NodeIdx::MAX; msh.nodes.len()];
    let mut nodes = Vec::with_capacity(used.iter().filter(|&&u| u).count());
    for (index, &is_used) in used.iter().enumerate() {
        if is_used {
            renumber[index] = nodes.len() as NodeIdx;
            nodes.push(msh.nodes[index]);
        }
    }

    let remap = |conn: &mut [NodeIdx]| {
        for node in conn {
            *node = renumber[*node as usize];
        }
    };
    for tet in &mut mesh.tets {
        remap(tet);
    }
    for tri in &mut mesh.tris {
        remap(tri);
    }
    for line in &mut mesh.lines {
        remap(line);
    }
    remap(&mut mesh.points);

    mesh.nodes = nodes;
}
