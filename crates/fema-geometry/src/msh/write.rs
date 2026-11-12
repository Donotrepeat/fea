//! MSH 4.1 ASCII writer — task M1-20 (contracts §8.1).
//!
//! [`write_msh_tet10`] writes a [`Mesh`] as MSH 4.1 ASCII: one `$Entities`
//! entry per entity tag (points at their node position, curves/surfaces/
//! volumes with bounding boxes; volumes list all face tags as bounding
//! surfaces), `$Nodes` in a single block on the first volume entity, and
//! `$Elements` with one block per (dimension, tag, type) group. Element tags
//! are renumbered 1..N; node tags are index + 1.
//!
//! Tet10 connectivity is converted back to Gmsh node order (contracts §2.1:
//! `GMSH_TET10_TO_FEMA` is its own inverse, so the same permutation applies in
//! both directions). Tri6, Line3 and point elements share our ordering.

use std::collections::HashMap;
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
    write_mesh_format(out)?;
    write_entities(mesh, out)?;
    write_nodes(mesh, out)?;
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
/// bounding box; volumes carry the bounding box of their tetrahedra plus all
/// face tags as bounding surfaces (no physical tags anywhere; per contracts
/// §8.1).
fn write_entities(mesh: &Mesh, out: &mut impl Write) -> std::io::Result<()> {
    let vertex_groups = group_by_tag(&mesh.point_vertex);
    let curve_groups = group_by_tag(&mesh.line_curve);
    let face_groups = group_by_tag(&mesh.tri_face);
    let face_tags = mesh.face_tags();
    let volume_groups = group_by_tag(&mesh.tet_volume);

    writeln!(out, "$Entities")?;
    writeln!(
        out,
        "{} {} {} {}",
        vertex_groups.len(),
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
        write!(out, " 0 {}", face_tags.len())?;
        for &face in &face_tags {
            write!(out, " {face}")?;
        }
        writeln!(out)?;
    }

    writeln!(out, "$EndEntities")
}

/// Writes the `$Nodes` section as one block on the first volume entity.
fn write_nodes(mesh: &Mesh, out: &mut impl Write) -> std::io::Result<()> {
    let n_nodes = mesh.nodes.len();
    writeln!(out, "$Nodes")?;
    if n_nodes == 0 {
        writeln!(out, "0 0 0 0")?;
        writeln!(out, "$EndNodes")?;
        return Ok(());
    }

    // Entity tag of the block: the first (smallest) volume entity, 0 if the
    // mesh has no volume elements at all.
    let entity_tag = mesh
        .volume_tags()
        .into_iter()
        .next()
        .map_or(0_i64, i64::from);
    let max_node_tag = u64::try_from(n_nodes).unwrap_or(0);
    writeln!(out, "1 {} 1 {}", n_nodes, n_nodes)?;
    writeln!(out, "3 {entity_tag} 0 {n_nodes}")?;
    for tag in 1..=max_node_tag {
        writeln!(out, "{tag}")?;
    }
    for node in &mesh.nodes {
        writeln!(out, "{} {} {}", node[0], node[1], node[2])?;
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
