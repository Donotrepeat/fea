//! Boundary skin extraction — task M2-12.
//!
//! Implements contracts §12.6: [`extract_skin`] builds a linear-triangle
//! surface ([`SkinMesh`]) from the external boundary of a quadratic Tet10
//! mesh. A `Mesh::tris` entry is on the skin iff its face is not shared by a
//! second tetrahedron (interface faces owned by two tets are skipped), each
//! Tri6 is split into [`TRI6_SUBTRIS`] = 4 linear triangles, and every
//! triangle is oriented so its normal points away from its parent tet's
//! centroid.

use std::collections::HashMap;

use fema_core::ids::{ElemIdx, EntityTag, NodeIdx, Vec3};
use fema_core::math::{cross, dot, sub};
use fema_core::mesh::{Mesh, TriParent};
use fema_core::topology::{TET10_FACES, TRI6_SUBTRIS};
use tracing::warn;

/// A linear-triangle skin surface over a Tet10 mesh (contracts §12.6).
#[derive(Debug, Clone)]
pub struct SkinMesh {
    /// Skin vertex -> mesh node index (shared vertices are deduplicated).
    pub node_of_vertex: Vec<NodeIdx>,
    /// Vertex positions, parallel to `node_of_vertex` [m].
    pub positions: Vec<Vec3>,
    /// Linear triangles (each boundary Tri6 split into `TRI6_SUBTRIS`), each
    /// oriented outward from its parent tetrahedron.
    pub triangles: Vec<[u32; 3]>,
    /// CAD face tag (`Mesh::tri_face` of the source triangle) of each triangle.
    pub tri_face: Vec<EntityTag>,
    /// Owning tetrahedron of each triangle (the skin side's parent).
    pub tri_parent_tet: Vec<ElemIdx>,
}

impl SkinMesh {
    /// Returns the number of linear triangles.
    #[inline]
    pub fn n_triangles(&self) -> usize {
        self.triangles.len()
    }
}

/// Extracts the external boundary surface of a Tet10 mesh as linear triangles.
///
/// A boundary Tri6 is one whose corner triple matches exactly one tetrahedron
/// face (this agrees with `Mesh::tri_parent` for single-owner faces; interface
/// faces shared by two tets and triangles without any owning tet are skipped).
/// Each Tri6 contributes `TRI6_SUBTRIS` = 4 linear triangles, oriented so that
/// the normal points away from the parent tet's centroid (zero-area
/// degenerate triangles keep the parent's orientation).
///
/// # Malformed meshes
///
/// The function has no error channel and never panics: a mesh that does not
/// satisfy [`Mesh::validate`] is processed on a best-effort basis and the
/// affected parts are skipped, so the returned skin can describe only a subset
/// of the true boundary (or be empty):
///
/// * triangles without a CAD face tag (a `Mesh::tri_face` shorter than
///   `Mesh::tris`) are skipped,
/// * triangles whose node indices fall outside `Mesh::nodes` are skipped,
/// * tetrahedra whose corner node indices fall outside `Mesh::nodes` cannot
///   be oriented and the triangles they own are skipped.
///
/// Every skipped part is reported through [`tracing::warn!`]. Callers that
/// need a complete skin should validate the mesh first and treat a failed
/// validation as an error.
pub fn extract_skin(mesh: &Mesh) -> SkinMesh {
    let n_nodes = mesh.nodes.len();

    // `Mesh::tri_face` is parallel to `Mesh::tris`; without a face tag a
    // triangle cannot be reported on the skin.
    let n_tagged = mesh.tris.len().min(mesh.tri_face.len());
    if n_tagged < mesh.tris.len() {
        warn!(
            triangles = mesh.tris.len(),
            tags = mesh.tri_face.len(),
            "mesh tri_face is shorter than tris; untagged triangles are skipped"
        );
    }

    // Corner triple -> (number of owning tets, first usable owner). Counting
    // over tet faces directly identifies external boundary faces without
    // requiring `Mesh::tri_parent` to be filled. A tet whose corner nodes are
    // out of range still takes part in the count (so that a shared face is
    // not mistaken for a boundary face) but cannot own an oriented triangle.
    let mut faces: HashMap<[NodeIdx; 3], (u32, Option<TriParent>)> =
        HashMap::with_capacity(mesh.tets.len() * 4);
    for (tet_index, tet) in mesh.tets.iter().enumerate() {
        let usable = tet[..4].iter().all(|&node| (node as usize) < n_nodes);
        for (local_face, face) in TET10_FACES.iter().enumerate() {
            let key = sorted_corners([tet[face[0]], tet[face[1]], tet[face[2]]]);
            let owner = TriParent {
                tet: tet_index as ElemIdx,
                local_face: local_face as u8,
            };
            match faces.entry(key) {
                std::collections::hash_map::Entry::Vacant(entry) => {
                    entry.insert((1, usable.then_some(owner)));
                }
                std::collections::hash_map::Entry::Occupied(mut entry) => {
                    let slot = entry.get_mut();
                    slot.0 += 1;
                    if slot.1.is_none() && usable {
                        slot.1 = Some(owner);
                    }
                }
            }
        }
    }

    let mut skin = SkinMesh {
        node_of_vertex: Vec::new(),
        positions: Vec::new(),
        triangles: Vec::new(),
        tri_face: Vec::new(),
        tri_parent_tet: Vec::new(),
    };
    let mut vertex_of_node: HashMap<NodeIdx, u32> = HashMap::with_capacity(n_tagged * 6);

    for (tri_index, tri) in mesh.tris.iter().take(n_tagged).enumerate() {
        if tri.iter().any(|&node| (node as usize) >= n_nodes) {
            warn!(
                triangle = tri_index,
                nodes = n_nodes,
                "boundary triangle refers to a node outside the mesh; skipping it"
            );
            continue;
        }
        let key = sorted_corners([tri[0], tri[1], tri[2]]);
        let Some((count, parent)) = faces.get(&key).copied() else {
            continue;
        };
        if count != 1 {
            continue; // interface face (shared) or orphan triangle
        }
        let Some(parent) = parent else {
            warn!(
                triangle = tri_index,
                "parent tetrahedron of the boundary triangle is unusable; skipping it"
            );
            continue;
        };
        let tet = &mesh.tets[parent.tet as usize];
        let tet_centroid = std::array::from_fn(|axis| {
            (0..4)
                .map(|c| mesh.nodes[tet[c] as usize][axis])
                .sum::<f64>()
                / 4.0
        });

        let mut vertex_of = [0u32; 6];
        for (slot, &node) in tri.iter().enumerate() {
            vertex_of[slot] = *vertex_of_node.entry(node).or_insert_with(|| {
                let index = skin.node_of_vertex.len() as u32;
                skin.node_of_vertex.push(node);
                skin.positions.push(mesh.nodes[node as usize]);
                index
            });
        }
        for slots in TRI6_SUBTRIS {
            let mut triangle = [
                vertex_of[slots[0]],
                vertex_of[slots[1]],
                vertex_of[slots[2]],
            ];
            let p0 = skin.positions[triangle[0] as usize];
            let p1 = skin.positions[triangle[1] as usize];
            let p2 = skin.positions[triangle[2] as usize];
            let normal = cross(sub(p1, p0), sub(p2, p0));
            if dot(normal, sub(p0, tet_centroid)) < 0.0 {
                triangle.swap(1, 2);
            }
            skin.triangles.push(triangle);
            skin.tri_face.push(mesh.tri_face[tri_index]);
            skin.tri_parent_tet.push(parent.tet);
        }
    }

    skin
}

/// Sorts three node indices so that tet/tri face corner sets compare equal
/// regardless of local orientation.
fn sorted_corners(mut corners: [NodeIdx; 3]) -> [NodeIdx; 3] {
    corners.sort_unstable();
    corners
}

#[cfg(test)]
mod tests {
    use std::collections::HashSet;

    use approx::assert_relative_eq;
    use fema_core::math::{cross, dot, norm, sub};
    use fema_testkit::box_mesh::{self, BoxMeshSpec};

    use super::*;

    /// Builds the unit box mesh with the given divisions.
    fn unit_box(divisions: [usize; 3]) -> fema_core::mesh::Mesh {
        box_mesh::box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 1.0, 1.0],
            divisions,
        })
    }

    /// Number of distinct nodes appearing in the mesh's boundary triangles.
    fn boundary_node_count(mesh: &fema_core::mesh::Mesh) -> usize {
        mesh.tris
            .iter()
            .flat_map(|tri| tri.iter())
            .collect::<HashSet<_>>()
            .len()
    }

    #[test]
    fn box_skin_has_all_boundary_faces_split_into_linear_tris() {
        // The box is a single volume, so every Mesh::tri is on the skin.
        for divisions in [[1, 1, 1], [2, 1, 1], [2, 2, 2], [3, 2, 1]] {
            let mesh = unit_box(divisions);
            let skin = extract_skin(&mesh);

            assert_eq!(skin.triangles.len(), 4 * mesh.tris.len());
            assert_eq!(skin.tri_face.len(), skin.triangles.len());
            assert_eq!(skin.tri_parent_tet.len(), skin.triangles.len());
            assert_eq!(skin.node_of_vertex.len(), boundary_node_count(&mesh));
            assert_eq!(skin.positions.len(), skin.node_of_vertex.len());
        }

        // Exact counts for the 2x2x2 box: 48 boundary Tri6 -> 192 linear
        // triangles over 98 unique vertices, 32 per CAD face.
        let mesh = unit_box([2, 2, 2]);
        let skin = extract_skin(&mesh);
        assert_eq!(mesh.tris.len(), 48);
        assert_eq!(skin.triangles.len(), 192);
        assert_eq!(skin.node_of_vertex.len(), 98);
        for tag in 1..=6u32 {
            let per_face = skin
                .triangles
                .iter()
                .zip(&skin.tri_face)
                .filter(|&(_, face)| *face == tag)
                .count();
            assert_eq!(per_face, 32, "face tag {tag}");
        }
    }

    #[test]
    fn skin_vertices_map_to_real_mesh_nodes() {
        let mesh = unit_box([2, 2, 2]);
        let skin = extract_skin(&mesh);

        assert!(
            skin.node_of_vertex
                .iter()
                .all(|&n| (n as usize) < mesh.nodes.len())
        );
        for (vertex, &node) in skin.node_of_vertex.iter().enumerate() {
            assert_relative_eq!(
                skin.positions[vertex].as_slice(),
                mesh.nodes[node as usize].as_slice(),
                epsilon = 1e-15,
            );
        }
        // Vertices are unique.
        assert_eq!(
            skin.node_of_vertex.iter().collect::<HashSet<_>>().len(),
            skin.node_of_vertex.len()
        );
    }

    #[test]
    fn every_triangle_points_away_from_its_parent_tet() {
        for divisions in [[1, 1, 1], [2, 2, 2], [3, 1, 2]] {
            let mesh = unit_box(divisions);
            let skin = extract_skin(&mesh);
            for (triangle, &tet) in skin.triangles.iter().zip(&skin.tri_parent_tet) {
                let p = [
                    skin.positions[triangle[0] as usize],
                    skin.positions[triangle[1] as usize],
                    skin.positions[triangle[2] as usize],
                ];
                let normal = cross(sub(p[1], p[0]), sub(p[2], p[0]));
                assert!(norm(normal) > 0.0, "zero-area triangle");
                let centroid = std::array::from_fn(|axis| {
                    (0..4)
                        .map(|c| mesh.nodes[mesh.tets[tet as usize][c] as usize][axis])
                        .sum::<f64>()
                        / 4.0
                });
                assert!(
                    dot(normal, sub(p[0], centroid)) > 0.0,
                    "triangle {triangle:?} faces its parent tet {tet}"
                );
            }
        }
    }

    #[test]
    fn linear_tris_tile_the_parent_tri6() {
        // The four linear triangles of each Tri6 cover the quadratic face.
        let mesh = unit_box([2, 2, 2]);
        let skin = extract_skin(&mesh);

        let tri6_area: f64 = mesh.tris.iter().map(|tri| tri6_area(&mesh, tri)).sum();
        let skin_area: f64 = skin
            .triangles
            .iter()
            .map(|t| {
                let p = [
                    skin.positions[t[0] as usize],
                    skin.positions[t[1] as usize],
                    skin.positions[t[2] as usize],
                ];
                norm(cross(sub(p[1], p[0]), sub(p[2], p[0]))) / 2.0
            })
            .sum();
        assert_relative_eq!(skin_area, tri6_area, max_relative = 1e-12);
        assert_relative_eq!(skin_area, 6.0, max_relative = 1e-12); // unit box surface
    }

    #[test]
    fn interface_faces_are_not_skin() {
        // Two tets glued along face (0, 1, 2): the shared face must be
        // excluded, the six outer faces included.
        let nodes = vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            [0.0, 0.0, 2.0],
        ];
        let tets = vec![
            [0, 1, 2, 3, 0, 0, 0, 0, 0, 0],
            [0, 1, 2, 4, 0, 0, 0, 0, 0, 0],
        ];
        // Boundary faces plus the shared interface face.
        let tris = vec![
            [0, 1, 3, 0, 0, 0],
            [0, 2, 3, 0, 0, 0],
            [1, 2, 3, 0, 0, 0],
            [0, 1, 4, 0, 0, 0],
            [0, 2, 4, 0, 0, 0],
            [1, 2, 4, 0, 0, 0],
            [0, 1, 2, 0, 0, 0],
        ];
        let mut mesh = fema_core::mesh::Mesh {
            nodes,
            tets,
            tet_volume: vec![1, 1],
            tris,
            tri_face: vec![1, 2, 3, 4, 5, 6, 7],
            ..fema_core::mesh::Mesh::default()
        };
        mesh.normalize().expect("hand-built mesh must link");

        let skin = extract_skin(&mesh);
        assert_eq!(mesh.tris.len(), 7);
        assert_eq!(skin.triangles.len(), 24); // 6 boundary Tri6 x 4
        // The interface face (tag 7) contributes no triangle.
        assert!(!skin.tri_face.contains(&7));
        for tag in 1..=6u32 {
            assert_eq!(skin.tri_face.iter().filter(|&&f| f == tag).count(), 4);
        }
    }

    #[test]
    fn empty_mesh_yields_empty_skin() {
        let skin = extract_skin(&fema_core::mesh::Mesh::default());
        assert!(skin.node_of_vertex.is_empty());
        assert!(skin.positions.is_empty());
        assert!(skin.triangles.is_empty());
        assert!(skin.tri_face.is_empty());
        assert!(skin.tri_parent_tet.is_empty());
    }

    #[test]
    fn short_tri_face_does_not_panic() {
        // `Mesh::tri_face` shorter than `Mesh::tris`: the untagged triangles
        // are skipped instead of panicking on an out-of-range tag index.
        let mut mesh = unit_box([1, 1, 1]);
        let n_tris = mesh.tris.len();
        assert!(n_tris > 1);
        mesh.tri_face.truncate(1);

        let skin = extract_skin(&mesh);
        // Only the first (tagged) triangle contributes; it is on the skin.
        assert_eq!(skin.triangles.len(), 4);
        assert_eq!(skin.tri_face.len(), skin.triangles.len());
        assert_eq!(skin.tri_parent_tet.len(), skin.triangles.len());
        assert!(
            skin.triangles
                .iter()
                .all(|t| t.iter().all(|&v| (v as usize) < skin.positions.len()))
        );
    }

    #[test]
    fn out_of_range_tri_node_does_not_panic() {
        // A triangle referring to a node outside `Mesh::nodes` is skipped
        // instead of panicking on the node lookup.
        let mut mesh = unit_box([1, 1, 1]);
        let n_tris = mesh.tris.len();
        let out_of_range = mesh.nodes.len() as u32 + 10;
        // Slot 3 is a mid-side node; the corner triple still matches a tet
        // face, so the invalid node is only caught by the bounds check.
        mesh.tris[0][3] = out_of_range;

        let skin = extract_skin(&mesh);
        // The offending triangle is dropped, the rest of the skin survives.
        assert_eq!(skin.triangles.len(), 4 * (n_tris - 1));
        assert_eq!(skin.tri_face.len(), skin.triangles.len());
        assert!(
            skin.node_of_vertex
                .iter()
                .all(|&n| (n as usize) < mesh.nodes.len())
        );
    }

    #[test]
    fn out_of_range_tet_node_does_not_panic() {
        // A tetrahedron whose corner node is out of range cannot be oriented;
        // the triangles it owns are skipped instead of panicking.
        let mut mesh = unit_box([1, 1, 1]);
        let out_of_range = mesh.nodes.len() as u32 + 10;
        mesh.tets[0][3] = out_of_range;

        let skin = extract_skin(&mesh);
        assert_eq!(skin.tri_face.len(), skin.triangles.len());
        // The triangles owned by the broken tet are dropped, the rest of the
        // boundary is still extracted.
        assert!(!skin.triangles.is_empty());
        assert!(skin.triangles.len() < 4 * mesh.tris.len());
        assert!(
            skin.triangles
                .iter()
                .all(|t| t.iter().all(|&v| (v as usize) < skin.positions.len()))
        );
    }

    /// Area of a Tri6 as the sum of its four linear sub-triangles.
    fn tri6_area(mesh: &fema_core::mesh::Mesh, tri: &[NodeIdx; 6]) -> f64 {
        fema_core::topology::TRI6_SUBTRIS
            .iter()
            .map(|s| {
                let p = [
                    mesh.nodes[tri[s[0]] as usize],
                    mesh.nodes[tri[s[1]] as usize],
                    mesh.nodes[tri[s[2]] as usize],
                ];
                norm(cross(sub(p[1], p[0]), sub(p[2], p[0]))) / 2.0
            })
            .sum()
    }
}
