//! MSH 4.1 ASCII writer — task M1-20 (contracts §8.1).
//!
//! [`write_msh_tet10`] writes a [`Mesh`] as MSH 4.1 ASCII: one `$Entities`
//! entry per entity tag (points at their node position, curves/surfaces/
//! volumes with bounding boxes; volumes list the tags of the faces that
//! actually bound them, derived from the tri→tet linkage), `$Nodes` in one
//! block per owning entity, and `$Elements` with
//! one block per (dimension, tag, type) group. Element tags are renumbered
//! 1..N; node tags are index + 1.
//!
//! A node belongs to the highest-dimensional entity that uses it: a node of
//! a tetrahedron is written in the block of its volume, a node that only
//! occurs in a boundary triangle in the block of its surface, and so on. The
//! entity tag 0 is reserved in MSH 4.1 and is never written.
//!
//! Tet10 connectivity is converted back to Gmsh node order (contracts §2.1:
//! `GMSH_TET10_TO_FEMA` is its own inverse, so the same permutation applies in
//! both directions). Tri6, Line3 and point elements share our ordering.

use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::fs::File;
use std::io::{BufWriter, Write};
use std::path::Path;

use fema_core::ids::{EntityTag, NodeIdx, Vec3};
use fema_core::math::Aabb;
use fema_core::mesh::Mesh;
use fema_core::topology::GMSH_TET10_TO_FEMA;

use super::{MshError, element_type};

/// Writes `mesh` to `path` as MSH 4.1 ASCII, converting Tet10 node order back
/// to Gmsh (contracts §8.1).
///
/// # Errors
/// [`MshError::Io`] if the file cannot be created or written.
pub fn write_msh_tet10(mesh: &Mesh, path: &Path) -> Result<(), MshError> {
    let file = File::create(path).map_err(|source| MshError::Io {
        path: path.to_owned(),
        source,
    })?;
    let mut out = BufWriter::new(file);
    write_all(mesh, &mut out).map_err(|source| MshError::Io {
        path: path.to_owned(),
        source,
    })?;
    out.flush().map_err(|source| MshError::Io {
        path: path.to_owned(),
        source,
    })
}

/// Writes the whole document into `out` as raw I/O.
fn write_all(mesh: &Mesh, out: &mut impl Write) -> std::io::Result<()> {
    let layout = node_layout(mesh);
    write_mesh_format(out)?;
    write_entities(mesh, layout.fallback_point, out)?;
    write_nodes(mesh, &layout, out)?;
    write_elements(mesh, out)
}

/// Writes the `$MeshFormat` header: version 4.1, ASCII, 8-byte doubles.
fn write_mesh_format(out: &mut impl Write) -> std::io::Result<()> {
    writeln!(out, "$MeshFormat")?;
    writeln!(out, "4.1 0 8")?;
    writeln!(out, "$EndMeshFormat")
}

/// Writes one entity bounding box `min_x … max_z`; falling back to six zeros
/// when the entity carries no element geometry.
fn write_bbox(out: &mut impl Write, bbox: Option<Aabb>) -> std::io::Result<()> {
    match bbox {
        Some(bbox) => write!(
            out,
            "{} {} {} {} {} {}",
            bbox.min[0], bbox.min[1], bbox.min[2], bbox.max[0], bbox.max[1], bbox.max[2]
        )?,
        None => write!(out, "0 0 0 0 0 0")?,
    }
    Ok(())
}

/// Grouped element indices by entity tag, in first-appearance order.
type TagGroups = Vec<(EntityTag, Vec<usize>)>;

/// Groups element indices by entity tag in first-appearance order.
fn group_by_tag(tags: &[EntityTag]) -> TagGroups {
    let mut groups: TagGroups = Vec::new();
    let mut slot_of_tag: HashMap<EntityTag, usize> = HashMap::new();
    for (index, &tag) in tags.iter().enumerate() {
        match slot_of_tag.get(&tag) {
            Some(&group) => groups[group].1.push(index),
            None => {
                slot_of_tag.insert(tag, groups.len());
                groups.push((tag, vec![index]));
            }
        }
    }
    groups
}

/// Bounding box of the node positions that `nodes` refers to.
fn node_bbox(mesh: &Mesh, nodes: &[NodeIdx]) -> Option<Aabb> {
    if nodes.is_empty() {
        return None;
    }
    let points: Vec<Vec3> = nodes.iter().map(|&n| mesh.nodes[n as usize]).collect();
    Some(Aabb::from_points(&points))
}

/// Writes the `$Entities` section: one entity per distinct element tag.
///
/// Points sit at their node position; curves and surfaces carry their node
/// bounding box; volumes carry the bounding box of their tetrahedra plus the
/// tags of the faces actually bounding them, derived from the tri→tet
/// linkage (no physical tags anywhere; per contracts §8.1). `fallback_point`
/// is the point entity that owns the nodes no element refers to; it is only
/// needed for a mesh without any element. A mesh without tri→tet linkage
/// (`Mesh::validate` allows that state) falls back to listing every face
/// tag on every volume — correct only for single-volume meshes, and warned
/// about.
fn write_entities(
    mesh: &Mesh,
    fallback_point: Option<(i32, Vec3)>,
    out: &mut impl Write,
) -> std::io::Result<()> {
    let vertex_groups = group_by_tag(&mesh.point_vertex);
    let curve_groups = group_by_tag(&mesh.line_curve);
    let face_groups = group_by_tag(&mesh.tri_face);
    let face_tags = mesh.face_tags();
    let volume_groups = group_by_tag(&mesh.tet_volume);
    let bounding = bounding_faces_by_volume(mesh);
    if bounding.is_none() {
        tracing::warn!(
            "mesh carries no tri-to-tet linkage; every volume lists all face tags as \
             bounding surfaces (correct only for single-volume meshes)"
        );
    }

    writeln!(out, "$Entities")?;
    writeln!(
        out,
        "{} {} {} {}",
        vertex_groups.len() + usize::from(fallback_point.is_some()),
        curve_groups.len(),
        face_groups.len(),
        volume_groups.len()
    )?;

    for (tag, indices) in &vertex_groups {
        // A point element holds a single node; position [m].
        let node = mesh.points[indices.first().copied().expect("groups are never empty")];
        let position = mesh.nodes[node as usize];
        writeln!(
            out,
            "{} {} {} {} 0",
            tag, position[0], position[1], position[2]
        )?;
    }

    if let Some((tag, position)) = fallback_point {
        writeln!(
            out,
            "{} {} {} {} 0",
            tag, position[0], position[1], position[2]
        )?;
    }

    for (tag, indices) in &curve_groups {
        write!(out, "{tag} ")?;
        let nodes = indices
            .iter()
            .flat_map(|&line| mesh.lines[line])
            .collect::<Vec<NodeIdx>>();
        write_bbox(out, node_bbox(mesh, &nodes))?;
        writeln!(out, " 0 0")?;
    }

    for (tag, indices) in &face_groups {
        write!(out, "{tag} ")?;
        let nodes = indices
            .iter()
            .flat_map(|&tri| mesh.tris[tri])
            .collect::<Vec<NodeIdx>>();
        write_bbox(out, node_bbox(mesh, &nodes))?;
        writeln!(out, " 0 0")?;
    }

    for (tag, indices) in &volume_groups {
        write!(out, "{tag} ")?;
        let nodes = indices
            .iter()
            .flat_map(|&tet| mesh.tets[tet])
            .collect::<Vec<NodeIdx>>();
        write_bbox(out, node_bbox(mesh, &nodes))?;
        // Bounding faces of *this* volume: the tags of the boundary
        // triangles whose parent tet belongs to it. With no linkage the
        // fallback lists every face tag (single-volume correctness).
        let faces: Vec<EntityTag> = match &bounding {
            Some(map) => map
                .get(tag)
                .cloned()
                .unwrap_or_default()
                .into_iter()
                .collect(),
            None => face_tags.clone(),
        };
        write!(out, " 0 {}", faces.len())?;
        for face in &faces {
            write!(out, " {face}")?;
        }
        writeln!(out)?;
    }

    writeln!(out, "$EndEntities")
}

/// Bounding face tags per volume tag, derived from the tri→tet linkage: a
/// boundary triangle bounds the volume of its parent tet. `None` when the
/// mesh carries no linkage — the caller then falls back to listing every
/// face tag on every volume.
fn bounding_faces_by_volume(mesh: &Mesh) -> Option<HashMap<EntityTag, BTreeSet<EntityTag>>> {
    if mesh.tri_parent.len() != mesh.tris.len() {
        return None;
    }
    let mut map: HashMap<EntityTag, BTreeSet<EntityTag>> = HashMap::new();
    for (tri, parent) in mesh.tri_parent.iter().enumerate() {
        let volume = mesh.tet_volume[parent.tet as usize];
        map.entry(volume).or_default().insert(mesh.tri_face[tri]);
    }
    Some(map)
}

/// One `$Nodes` block: the nodes owned by one entity.
struct NodeBlock {
    /// Entity dimension (0 point, 1 curve, 2 surface, 3 volume).
    dim: u8,
    /// Entity tag of the block (never 0 — that tag is reserved).
    tag: i32,
    /// The nodes of the block, in ascending node index order.
    nodes: Vec<NodeIdx>,
}

/// The node blocks of a mesh and the point entity they may need.
struct NodeLayout {
    /// One block per owning entity, ordered by (dimension, tag).
    blocks: Vec<NodeBlock>,
    /// A point entity that owns the nodes no element refers to; `None` when
    /// every node belongs to an element.
    fallback_point: Option<(i32, Vec3)>,
}

/// Assigns every node of the mesh to the entity that owns it.
///
/// A node is owned by the highest-dimensional element that uses it: a
/// tetrahedron node belongs to its volume, a node that only occurs in a
/// boundary triangle belongs to its surface, and so on. Nodes that no
/// element uses (e.g. the centre node of a box mesh) fall back to the
/// highest-dimensional entity of the mesh; a mesh without any element gets a
/// synthetic point entity, because the reserved entity tag 0 must never be
/// written.
fn node_layout(mesh: &Mesh) -> NodeLayout {
    let mut owners: Vec<Option<(u8, i32)>> = vec![None; mesh.nodes.len()];

    for (tet, &tag) in mesh.tets.iter().zip(&mesh.tet_volume) {
        for &node in tet {
            claim_node(&mut owners, node, 3, entity_tag(tag));
        }
    }
    for (triangle, &tag) in mesh.tris.iter().zip(&mesh.tri_face) {
        for &node in triangle {
            claim_node(&mut owners, node, 2, entity_tag(tag));
        }
    }
    for (line, &tag) in mesh.lines.iter().zip(&mesh.line_curve) {
        for &node in line {
            claim_node(&mut owners, node, 1, entity_tag(tag));
        }
    }
    for (&node, &tag) in mesh.points.iter().zip(&mesh.point_vertex) {
        claim_node(&mut owners, node, 0, entity_tag(tag));
    }

    let mut groups: BTreeMap<(u8, i32), Vec<NodeIdx>> = BTreeMap::new();
    let mut orphans: Vec<NodeIdx> = Vec::new();
    for (index, owner) in owners.iter().enumerate() {
        match owner {
            Some(key) => groups.entry(*key).or_default().push(index as NodeIdx),
            None => orphans.push(index as NodeIdx),
        }
    }

    let mut fallback_point = None;
    if !orphans.is_empty() {
        // Prefer the highest-dimensional entity (the orphans usually lie
        // inside a volume); the reserved tag 0 is never used, so a mesh
        // without any element gets a synthetic point entity.
        let owner = match highest_dimension_key(&groups) {
            Some(key) => key,
            None => {
                fallback_point = Some((1, mesh.nodes.first().copied().unwrap_or([0.0; 3])));
                (0, 1)
            }
        };
        groups.entry(owner).or_default().extend(orphans);
    }

    let blocks = groups
        .into_iter()
        .map(|((dim, tag), nodes)| NodeBlock { dim, tag, nodes })
        .collect();
    NodeLayout {
        blocks,
        fallback_point,
    }
}

/// Records `owner` for `node` unless the node already has an owner.
///
/// Out-of-range node indices are ignored: a malformed mesh must not make the
/// writer panic.
fn claim_node(owners: &mut [Option<(u8, i32)>], node: NodeIdx, dim: u8, tag: i32) {
    if let Some(slot) = owners.get_mut(node as usize)
        && slot.is_none()
    {
        *slot = Some((dim, tag));
    }
}

/// Returns the key of the highest-dimensional group (the smallest tag of
/// that dimension), or `None` when there is no group at all.
fn highest_dimension_key(groups: &BTreeMap<(u8, i32), Vec<NodeIdx>>) -> Option<(u8, i32)> {
    let max_dim = groups.keys().map(|(dim, _)| *dim).max()?;
    groups.keys().find(|(dim, _)| *dim == max_dim).copied()
}

/// Converts an entity tag into the `i32` of the MSH file format.
fn entity_tag(tag: EntityTag) -> i32 {
    i32::try_from(tag).unwrap_or(i32::MAX)
}

/// Writes the `$Nodes` section as one block per owning entity.
fn write_nodes(mesh: &Mesh, layout: &NodeLayout, out: &mut impl Write) -> std::io::Result<()> {
    let n_nodes = mesh.nodes.len();
    writeln!(out, "$Nodes")?;
    if n_nodes == 0 {
        writeln!(out, "0 0 0 0")?;
        writeln!(out, "$EndNodes")?;
        return Ok(());
    }

    let n_blocks = layout.blocks.len();
    let max_node_tag = u64::try_from(n_nodes).unwrap_or(0);
    writeln!(out, "{n_blocks} {n_nodes} 1 {max_node_tag}")?;
    for block in &layout.blocks {
        writeln!(out, "{} {} 0 {}", block.dim, block.tag, block.nodes.len())?;
        for &node in &block.nodes {
            // Node tags are index + 1 (writer convention, contracts §8.1).
            writeln!(out, "{}", u64::from(node) + 1)?;
        }
        for &node in &block.nodes {
            let position = mesh.nodes[node as usize];
            writeln!(out, "{} {} {}", position[0], position[1], position[2])?;
        }
    }
    writeln!(out, "$EndNodes")
}

/// Writes the `$Elements` section: one block per (dimension, tag, type).
///
/// Block order is ascending dimension starting from points (15, dim 0),
/// lines (8, dim 1), triangles (9, dim 2) — all in our node order — and
/// finally tetrahedra (11, dim 3) with the inverse Gmsh permutation applied.
fn write_elements(mesh: &Mesh, out: &mut impl Write) -> std::io::Result<()> {
    let vertex_groups = group_by_tag(&mesh.point_vertex);
    let curve_groups = group_by_tag(&mesh.line_curve);
    let face_groups = group_by_tag(&mesh.tri_face);
    let volume_groups = group_by_tag(&mesh.tet_volume);
    let n_blocks =
        vertex_groups.len() + curve_groups.len() + face_groups.len() + volume_groups.len();
    let n_elements = mesh.points.len() + mesh.lines.len() + mesh.tris.len() + mesh.tets.len();
    // With elements present the largest tag equals the element count;
    // otherwise the header convention is "0".
    let max_tag = u64::try_from(n_elements).unwrap_or(0);

    writeln!(out, "$Elements")?;
    writeln!(out, "{} {} 1 {max_tag}", n_blocks, n_elements)?;

    let mut element_tag: u64 = 1;

    for (tag, indices) in vertex_groups {
        writeln!(out, "0 {tag} {} {}", element_type::POINT, indices.len())?;
        for index in indices {
            // Node tags are index + 1 (writer convention, contracts §8.1).
            let node = u64::from(mesh.points[index]) + 1;
            writeln!(out, "{} {node}", element_tag)?;
            element_tag += 1;
        }
    }

    for (tag, indices) in curve_groups {
        writeln!(out, "1 {tag} {} {}", element_type::LINE3, indices.len())?;
        for line_index in indices {
            write!(out, "{element_tag}")?;
            for node in mesh.lines[line_index] {
                write!(out, " {}", u64::from(node) + 1)?;
            }
            writeln!(out)?;
            element_tag += 1;
        }
    }

    for (tag, indices) in face_groups {
        writeln!(out, "2 {tag} {} {}", element_type::TRI6, indices.len())?;
        for tri_index in indices {
            write!(out, "{element_tag}")?;
            for node in mesh.tris[tri_index] {
                write!(out, " {}", u64::from(node) + 1)?;
            }
            writeln!(out)?;
            element_tag += 1;
        }
    }

    for (tag, indices) in volume_groups {
        writeln!(out, "3 {tag} {} {}", element_type::TET10, indices.len())?;
        for tet_index in indices {
            let tet = mesh.tets[tet_index];
            write!(out, "{element_tag}")?;
            // Gmsh order = our order with positions 8 and 9 swapped
            // (contracts §2.1); the permutation applies in both directions.
            // Node tags are index + 1.
            for &fem_slot in GMSH_TET10_TO_FEMA.iter() {
                write!(out, " {}", u64::from(tet[fem_slot]) + 1)?;
            }
            writeln!(out)?;
            element_tag += 1;
        }
    }

    writeln!(out, "$EndElements")
}
